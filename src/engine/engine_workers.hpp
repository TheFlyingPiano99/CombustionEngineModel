#pragma once
#include "engine/timed_shaft.hpp"
#include <condition_variable>
#include <exception>
#include <functional>
#include <mutex>
#include <span>
#include <thread>
#include <unordered_set>

namespace SimulatorSandbox {

namespace cycle {
// A job is one synchronization group for one host request. Single engines
// run to the target without waiting for unrelated engines at each gas step.
template<class T>
class EngineWorkers {
public:
    struct Member {
        TimedShaft<T>* motor;
        Lease lease;
    };
    struct Group {
        std::vector<Member> members;
        Time interval{};
        // All speeds are from the same boundary. Return resisting torques
        // in member order. The load function belongs to this group alone.
        std::function<void(Time,std::span<const double>,std::span<double>)> couple;
    };
    using Results = std::vector<std::vector<Exchange>>;

    explicit EngineWorkers(unsigned count) {
        if (!count) throw std::invalid_argument("Empty engine worker pool");
        workers.reserve(count);
        for (unsigned i = 0; i < count; ++i)
            workers.emplace_back([this](std::stop_token stop) { worker(stop); });
    }

    std::size_t capacity() const { return workers.size(); }

    // Each index is one independent job or one whole coupled group.
    // Run in priority order, retaining the caller's indices for results.
    template<class Job>
    void dispatch(std::size_t count, Job&& job) {
        std::scoped_lock dispatchLock(submission);
        std::unique_lock lock(queue);
        error = {};
        run = [&](std::size_t i) { job(i); };
        next = 0;
        pending = size = count;
        ready.notify_all();
        finished.wait(lock,[&] { return pending == 0; });
        run = {};
        if (error) std::rethrow_exception(error);
    }

    // One submitting host. It must own the engines until this call returns.
    // Validate every lease and every coupling grid before dispatching work.
    Results advance(std::span<const Group> groups, Time target) {
        std::unordered_set<TimedShaft<T>*> unique;
        Results results(groups.size());
        for (std::size_t i = 0; i < groups.size(); ++i) {
            const auto& group = groups[i];
            if (group.members.empty() || (group.members.size() > 1 && !group.couple))
                throw std::invalid_argument("Missing engine or coupling law");
            results[i].resize(group.members.size());
            for (const auto& member : group.members) {
                const auto* motor = member.motor;
                if (!motor || !unique.insert(member.motor).second || motor->owner() != member.lease)
                    throw std::logic_error("Invalid or repeated engine owner");
                if (motor->requested() > target)
                    throw std::invalid_argument("Engine time moved backwards");
                if (group.couple && (group.interval <= Time{} || group.interval % motor->interval() != Time{} ||
                    motor->simulated() != group.members.front().motor->simulated() ||
                    motor->requested() != motor->simulated() || (target-motor->simulated())%group.interval != Time{}))
                    throw std::invalid_argument("Misaligned coupling boundary");
            }
        }
        dispatch(groups.size(),[&](std::size_t i) { process(groups[i],target,results[i]); });
        return results;
    }
private:
    static void process(const Group& group, Time target, std::vector<Exchange>& results) {
        const auto& first = group.members.front();
        if (!group.couple) {
            results.front() = first.motor->advanceTo(first.lease,target);
            return;
        }
        for (const auto& member : group.members) member.motor->selectAverage(member.lease,false);
        std::vector<double> speed(results.size()), load(results.size());
        for (auto at = first.motor->simulated(); at < target; at += group.interval) {
            for (std::size_t j = 0; j < results.size(); ++j)
                speed[j] = group.members[j].motor->state().outputSpeed_rad_s();
            std::ranges::fill(load,0.);
            group.couple(at,speed,load);
            for (std::size_t j = 0; j < results.size(); ++j) {
                const auto& member = group.members[j];
                results[j].add(member.motor->advanceTo(member.lease,at+group.interval,load[j]));
            }
        }
    }

    void worker(std::stop_token stop) {
        std::unique_lock lock(queue);
        while (ready.wait(lock,stop,[&] { return next < size; })) {
            const auto id = next++;
            lock.unlock();
            std::exception_ptr failure;
            try { run(id); } catch (...) { failure = std::current_exception(); }
            lock.lock();
            if (failure && !error) error = failure;
            if (--pending == 0) finished.notify_one();
        }
    }

    std::mutex submission, queue;
    std::condition_variable_any ready;
    std::condition_variable finished;
    std::function<void(std::size_t)> run;
    std::exception_ptr error;
    std::size_t next{}, size{}, pending{};
    std::vector<std::jthread> workers; // stop and join before releasing the queue
};
}

} // namespace SimulatorSandbox
