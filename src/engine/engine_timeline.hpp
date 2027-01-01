#pragma once
#include <algorithm>
#include <array>
#include <chrono>
#include <cstdint>
#include <deque>
#include <stdexcept>
#include <utility>

namespace SimulatorSandbox {

namespace cycle {
enum class Owner { stand, vehicle, replay };
using Time = std::chrono::nanoseconds;
struct Lease {
    Owner owner;
    std::uint64_t generation;
    bool operator==(const Lease&) const = default;
};

// Exchange integrated loads, including a signed moment about each mount
// axis. The host can divide by the covered time to apply a mean force.
struct Exchange {
    Time elapsed{};
    std::uint64_t steps{};
    std::array<double,3> force_Ns{}, moment_Nms{};
    double crank_Nms{}, shaft_Nms{}, propeller_Nms{}, thrust_Ns{}, work_J{};
    Time longestTick{}, scaledTime{};
    std::uint64_t scaledSteps{};
    void add(const Exchange& b) {
        elapsed += b.elapsed;
        steps += b.steps;
        longestTick = std::max(longestTick,b.longestTick);
        scaledTime += b.scaledTime;
        scaledSteps += b.scaledSteps;
        for (int i = 0; i < 3; ++i) {
            force_Ns[i] += b.force_Ns[i];
            moment_Nms[i] += b.moment_Nms[i];
        }
        crank_Nms += b.crank_Nms;
        shaft_Nms += b.shaft_Nms;
        propeller_Nms += b.propeller_Nms;
        thrust_Ns += b.thrust_Ns;
        work_J += b.work_J;
    }
};

// One timeline lives with each engine. Clients serialize access with
// the engine state lock. No wall, renderer or audio clock inside the solver.
template<class Input>
class Timeline {
    struct Event { Time time; Input input; };
    std::deque<Event> pending;
    Time time{}, horizon{}, next{}, period{};
    Lease current{Owner::replay,0};

    void require(Lease lease) const {
        if (lease != current) throw std::logic_error("Stale engine owner");
    }
public:
    explicit Timeline(Time tick = Time{20000}) : next(tick), period(tick) {
        if (tick <= Time{}) throw std::invalid_argument("Invalid physics interval");
    }
    Time simulated() const { return time; }
    Time requested() const { return horizon; }
    Time interval() const { return period; }
    Lease owner() const { return current; }

    // Explicit, single-step laboratory tools may choose an arbitrary dt.
    // Rejoin a fixed grid only at a stopped, fully consumed boundary.
    void synchronize(Lease lease, Time at, Time tick) {
        require(lease);
        if (at < time || horizon != time || !pending.empty() || tick <= Time{})
            throw std::invalid_argument("Cannot reset an active physics interval");
        time = horizon = at;
        period = tick;
        next = time+period;
    }

    Lease handoff(Lease previous, Owner to) {
        require(previous);
        current = {to,current.generation+1};
        return current;
    }
    void submit(Lease lease, Time at, Input input) {
        require(lease);
        if (at < horizon || (!pending.empty() && at < pending.back().time))
            throw std::invalid_argument("Out-of-order engine input");
        pending.push_back({at,std::move(input)});
    }

    // Only physical input changes can split a tick. The unsimulated
    // fraction survives calls and handoffs, including a return to the
    // original owner. Equal timestamps preserve submission order.
    template<class Apply, class Step>
    Exchange advanceTo(Lease lease, Time target, Apply&& apply, Step&& step) {
        return advanceTo(lease,target,apply,step,[]{return 1;});
    }

    // Interactive engines may combine whole grid intervals. Keep the
    // original grid anchor when an event cuts through a longer step.
    template<class Apply, class Step, class Stride>
    Exchange advanceTo(Lease lease, Time target, Apply&& apply, Step&& step, Stride&& stride) {
        require(lease);
        if (target < horizon) throw std::invalid_argument("Engine time moved backwards");
        Exchange result;
        for (;;) {
            while (!pending.empty() && pending.front().time == time) {
                auto input = std::move(pending.front().input);
                pending.pop_front();
                apply(input);
            }
            auto limit = next;
            if (next-time == period && next <= target) {
                const int count = stride();
                if (count < 1) throw std::invalid_argument("Invalid physics stride");
                if (count > 1)
                    limit = time+period*std::min<Time::rep>(count,(target-time)/period);
            }
            const auto finish = pending.empty() ? limit : std::min(limit,pending.front().time);
            if (finish > target) break;
            const auto span = finish-time;
            step(std::chrono::duration<double>(span).count(),result);
            time = finish;
            if (time >= next) next = time == limit ? time+period : next+period*(1+(time-next)/period);
            result.elapsed += span;
            ++result.steps;
            result.longestTick = std::max(result.longestTick,span);
            if (span > period) {
                result.scaledTime += span;
                ++result.scaledSteps;
            }
        }
        horizon = target;
        return result;
    }
};
}

} // namespace SimulatorSandbox
