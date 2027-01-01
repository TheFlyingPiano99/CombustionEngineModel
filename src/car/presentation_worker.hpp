#pragma once
#include <chrono>
#include <condition_variable>
#include <exception>
#include <functional>
#include <mutex>
#include <thread>
#include <utility>

namespace SimulatorSandbox {

namespace truck_view {
// The submitted command buffer owns an immutable picture of the world.
// Transfer the live world to one worker until the next CPU scene access.
class PresentationWorker {
    using Clock=std::chrono::steady_clock;
    std::mutex mutex;
    std::condition_variable changed;
    std::function<void(float,bool)> step;
    std::exception_ptr failure;
    bool stopping=false, presenting=false;
    float span=0, extra=0;
    Clock::time_point submitted;
    std::thread thread;

    void run() {
        std::unique_lock lock(mutex);
        for(;;) {
            changed.wait(lock,[&]{return stopping || bool(step);});
            if(stopping) return;
            try {
                lock.unlock();
                step(span,true);
                lock.lock();
                // Continue held controls during slow presents. A long driver
                // outage must not drive the vehicle indefinitely unattended.
                for(int i=1;i<=10 && presenting;++i) {
                    if(changed.wait_until(lock,submitted+std::chrono::milliseconds(i*10),
                                          [&]{return !presenting;})) break;
                    lock.unlock();
                    step(.010f,false);
                    lock.lock();
                    extra+=.010f;
                }
            } catch(...) {
                if(!lock.owns_lock()) lock.lock();
                failure=std::current_exception();
            }
            step={};
            changed.notify_all();
        }
    }
public:
    ~PresentationWorker() {
        if(!thread.joinable()) return;
        {
            std::lock_guard lock(mutex);
            stopping=true;
            presenting=false;
        }
        changed.notify_all();
        thread.join();
    }
    void begin(float dt,std::function<void(float,bool)> advance) {
        std::lock_guard lock(mutex);
        if(!thread.joinable()) thread=std::thread([this]{run();});
        submitted=Clock::now();
        span=dt;
        extra=0;
        failure=nullptr;
        presenting=true;
        step=std::move(advance);
        changed.notify_all();
    }
    float finish() {
        std::unique_lock lock(mutex);
        presenting=false;
        changed.notify_all();
        changed.wait(lock,[&]{return !step;});
        if(failure) std::rethrow_exception(failure);
        return extra;
    }
};
}

} // namespace SimulatorSandbox
