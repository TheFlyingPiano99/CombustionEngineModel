#pragma once
#include "engine/engine_workers.hpp"
#include <cmath>
#include <tuple>

namespace SimulatorSandbox {

namespace cycle {
// A request represents one independent engine or one whole coupled group.
// The owner retains its history with that assembly across host frames.
class EngineScheduler {
public:
    enum class Mode { full, average, passive, adaptive, traffic };
    struct History {
        std::optional<Mode> last;
        Time changed{};
        // Elapsed worker time per unit of simulation time for this group.
        std::array<double,4> rates{};
        void observe(Mode mode, Time cost, Time interval) {
            if (mode == Mode::traffic || cost < Time{} || interval <= Time{})
                throw std::invalid_argument("Invalid engine cost observation");
            auto& rate = rates[std::size_t(mode)];
            const double sample = double(std::max(Time{1},cost).count())/interval.count();
            rate = rate ? std::lerp(rate,sample,.25) : sample;
        }
        double rate(Mode mode) const { return mode == Mode::traffic ? 0 : rates[std::size_t(mode)]; }
    };
    struct Request {
        History history;
        double distance_m{};
        bool controlled{}, stand{}, coupled{}, traffic{};
        bool inactive{}, stopped{}, isolated{}, averageReady{};
        bool adaptive{true};
        bool required() const { return controlled || stand || coupled; }
    };
    struct Plan {
        std::vector<Mode> modes;
        std::vector<std::size_t> order;
        std::size_t protectedCount{}, awaitingSample{};
        Time predictedProtected{}, predictedTotal{};
    };
    struct Report {
        Plan plan;
        std::vector<Time> costs;
        Time elapsed{}, protectedElapsed{}, deficit{}, protectedDeficit{};
    };
    struct Counters {
        std::uint64_t missed{}, protectedMissed{}, changes{};
        Time backlog{}, protectedBacklog{};
    } counters;

    EngineScheduler(double enter_m, double leave_m, Time dwell)
        : enter(enter_m), leave(leave_m), hold(dwell) {
        if (!(enter >= 0 && leave > enter && std::isfinite(leave)) || hold < Time{})
            throw std::invalid_argument("Invalid fidelity thresholds");
    }

    // Use this for a running individual shaft. Inactive groups cool
    // separately and mechanically coupled groups always use full steps.
    template<class T>
    static Exchange runMotor(TimedShaft<T>& motor, Lease lease, Mode mode, Time target, Time budget = {}) {
        if (mode == Mode::adaptive) {
            using Clock = std::chrono::steady_clock;
            const auto start = Clock::now();
            motor.adaptive(lease);
            auto result = motor.advanceTo(lease,target);
            // Only completed physical intervals contribute to the dwell.
            // The next tick applies any change after its input events.
            if (result.elapsed > Time{} && motor.simulated() == target) {
                const auto cost = std::chrono::duration_cast<Time>(Clock::now()-start);
                motor.meshBudget(lease,cost,budget == Time{} ? result.elapsed : budget,result.elapsed);
            }
            return result;
        }
        if (mode != Mode::full && mode != Mode::average)
            throw std::invalid_argument("Expected a running engine");
        if (!motor.selectAverage(lease,mode == Mode::average) && mode == Mode::average)
            throw std::logic_error("Unqualified phase history");
        return motor.advanceTo(lease,target);
    }

    Plan plan(std::span<const Request> requests, Time at, Time interval, Time budget, std::size_t workers) const {
        if (at < Time{} || interval <= Time{} || budget <= Time{} || !workers)
            throw std::invalid_argument("Invalid engine scheduling window");
        Plan result;
        result.modes.resize(requests.size(),Mode::average);
        std::vector<std::size_t> sampling, optional;
        std::vector<Time> lanes(workers);
        const auto cost = [&](std::size_t i, Mode mode) {
            return Time{std::llround(interval.count()*requests[i].history.rate(mode))};
        };
        const auto reserve = [&](Time work) { *std::ranges::min_element(lanes) += work; };
        Time backgroundCost{};
        for (std::size_t i = 0; i < requests.size(); ++i) {
            const auto& r = requests[i];
            const auto& h = r.history;
            if (!(r.distance_m >= 0 && std::isfinite(r.distance_m)) || (h.last && at < h.changed))
                throw std::invalid_argument("Invalid distance or scheduling history");
            auto& mode = result.modes[i];
            if (r.required()) {
                mode = r.adaptive && !r.coupled ? Mode::adaptive : Mode::full;
                result.order.push_back(i);
                reserve(h.rate(mode) ? cost(i,mode) : budget);
            } else if (r.traffic) {
                mode = Mode::traffic; // stays on the traffic host
            } else if (r.inactive && r.stopped && r.isolated) {
                mode = Mode::passive;
            } else if (!r.averageReady) {
                mode = Mode::full; // never invent a rate for a new assembly
                sampling.push_back(i);
            } else {
                const bool wasFull = h.last == Mode::full;
                const bool waiting = h.last && at-h.changed < hold;
                if (h.rate(Mode::full) && (waiting ? wasFull : r.distance_m <= (wasFull ? leave : enter)))
                    optional.push_back(i);
            }
            if (mode == Mode::average || mode == Mode::passive) backgroundCost += cost(i,mode);
        }
        result.protectedCount = result.order.size();
        result.predictedProtected = std::ranges::max(lanes);
        result.awaitingSample = sampling.size();
        for (auto i : sampling) {
            result.order.push_back(i);
            reserve(requests[i].history.rate(Mode::full) ? cost(i,Mode::full) : budget);
        }
        const auto priority = [&](std::size_t i) {
            const auto& r = requests[i];
            const bool held = r.history.last == Mode::full && at-r.history.changed < hold;
            return std::tuple{!held,r.distance_m,cost(i,Mode::full),i};
        };
        std::ranges::sort(optional,{},priority);
        Time remaining = budget*Time::rep(workers)-backgroundCost;
        for (Time work : lanes) remaining -= work;
        for (auto i : optional) {
            const auto work = cost(i,Mode::full);
            const auto extra = work-cost(i,Mode::average);
            if (result.predictedProtected > budget || remaining < extra || std::ranges::min(lanes)+work > budget)
                continue;
            remaining -= extra;
            reserve(work);
            result.modes[i] = Mode::full;
            result.order.push_back(i);
        }
        for (std::size_t i = 0; i < requests.size(); ++i) {
            const auto mode = result.modes[i];
            if (mode == Mode::average || mode == Mode::passive) {
                reserve(cost(i,mode));
                result.order.push_back(i);
            }
        }
        result.predictedTotal = std::ranges::max(lanes);
        return result;
    }

    // One submitting host. The callback owns one assembly or coupled
    // group through this interval and must not resubmit to the same pool.
    template<class T, class Advance>
    Report advance(EngineWorkers<T>& pool, std::span<Request> requests, Time at,
                   Time interval, Time budget, Advance&& advanceGroup) {
        using Clock = std::chrono::steady_clock;
        const auto start = Clock::now();
        Report report;
        auto& p = report.plan;
        p = plan(requests,at,interval,budget,pool.capacity());
        report.costs.resize(requests.size());
        std::vector<Time> protectedEnds(p.protectedCount);
        pool.dispatch(p.order.size(),[&](std::size_t job) {
            const auto i = p.order[job];
            const auto begin = Clock::now();
            advanceGroup(i,p.modes[i]);
            const auto end = Clock::now();
            report.costs[i] = std::chrono::duration_cast<Time>(end-begin);
            if (job < protectedEnds.size()) protectedEnds[job] = std::chrono::duration_cast<Time>(end-start);
        });
        for (std::size_t i = 0; i < requests.size(); ++i) {
            auto& history = requests[i].history;
            const auto mode = p.modes[i];
            if (history.last != mode) {
                if (history.last) ++counters.changes;
                history.changed = at;
                history.last = mode;
            }
            if (mode != Mode::traffic) history.observe(mode,report.costs[i],interval);
        }
        report.elapsed = std::chrono::duration_cast<Time>(Clock::now()-start);
        if (!protectedEnds.empty()) report.protectedElapsed = std::ranges::max(protectedEnds);
        report.deficit = std::max(Time{},report.elapsed-budget);
        report.protectedDeficit = std::max(Time{},report.protectedElapsed-budget);
        counters.missed += report.deficit > Time{};
        counters.protectedMissed += report.protectedDeficit > Time{};
        counters.backlog = std::max(Time{},counters.backlog+report.elapsed-budget);
        counters.protectedBacklog = std::max(Time{},counters.protectedBacklog+report.protectedElapsed-budget);
        return report;
    }
private:
    double enter, leave;
    Time hold;
};
}

} // namespace SimulatorSandbox
