#pragma once
#include <atomic>
#include <condition_variable>
#include <mutex>
#include <deque>
#include <chrono>
#include <memory>
#include <thread>
#include <utility>
#include <cmath>

namespace SimulatorSandbox::trains {
// One owner advances the railway clock. Coalesce obsolete camera samples
// without dropping elapsed time. The renderer never owns a simulation lock.
template<class Simulation> class Worker {
public:
    using Input=typename Simulation::Input;
    using Safety=typename Simulation::Safety;
    using Visual=typename Simulation::Visual;
    static constexpr double tick=1./120;
private:
    std::mutex mutex;
    std::condition_variable_any wake;
    Input pending{};
    double elapsed=0;
    std::atomic<std::shared_ptr<const Safety>> safety;
    std::atomic<std::shared_ptr<const Visual>> visual;
    std::jthread thread;

    void run(std::stop_token stop) {
        Simulation simulation;
        // Hold the staging leases until the transfer fence retires, even
        // when a newer revision has already superseded the camera sample.
        std::deque<std::shared_ptr<const Visual>> uploading;
        auto publish=[&] {
            while(!uploading.empty()) {
                auto& frame=uploading.front();
                if constexpr(requires {frame->ready();})
                    if(!frame->ready()) break;
                visual.store(std::move(frame));
                uploading.pop_front();
            }
        };
        while(!stop.stop_requested()) {
            publish();
            Input input;
            unsigned steps;
            {
                std::unique_lock lock(mutex);
                auto due=[&]{return elapsed>=tick;};
                if(uploading.empty()) {
                    if(!wake.wait(lock,stop,due)) break;
                } else if(!wake.wait_for(lock,stop,std::chrono::milliseconds(1),due)) continue;
                steps=unsigned(std::min(120.,std::floor(elapsed/tick)));
                elapsed-=steps*tick;
                input=pending;
            }
            using Clock=std::chrono::steady_clock;
            auto start=Clock::now();
            auto state=simulation.advance(input,steps,tick);
            if(stop.stop_requested()) break;
            safety.store(std::move(state));
            auto advanced=Clock::now();
            auto frame=simulation.draw(input);
            if(frame) {
                if constexpr(requires {frame->simulationMs;frame->geometryMs;}) {
                    using Ms=std::chrono::duration<double,std::milli>;
                    frame->simulationMs=Ms(advanced-start).count();
                    frame->geometryMs=Ms(Clock::now()-advanced).count();
                }
                // A frame without a transfer (e.g. a point) can supersede
                // queued work. Never publish an older result after it.
                if constexpr(requires {frame->ready();})
                    if(!uploading.empty() && uploading.back()->ready()) uploading.pop_back();
                uploading.push_back(std::move(frame));
                publish();
            }
        }
    }
public:
    Worker():thread([this](std::stop_token token){run(token);}) {}
    void submit(Input input,double dt) {
        if(!std::isfinite(dt) || dt<0) return;
        {
            std::lock_guard lock(mutex);
            if(input.revision<pending.revision) return;
            elapsed+=dt;
            pending=std::move(input);
        }
        wake.notify_one();
    }
    auto control() const { return safety.load(); }
    std::shared_ptr<const Safety> control(uint64_t revision) const {
        auto p=control();
        return p && p->revision==revision?p:nullptr;
    }
    std::shared_ptr<const Visual> frame(uint64_t revision) const {
        auto p=visual.load();
        return p && p->revision==revision?p:nullptr;
    }
};
}
