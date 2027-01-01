#pragma once
#include <chrono>
#include <cstdio>
#include <cstdlib>

namespace SimulatorSandbox {

namespace world::routes {
// Optional worker timings. Each lap measures only the preceding stage.
struct RouteTimer {
    using Clock=std::chrono::steady_clock;
    bool enabled=std::getenv("ENGINE_TEST_ROUTE_TIMINGS")!=nullptr;
    Clock::time_point start=Clock::now(),last=start;
    void lap(const char* stage) {
        if(!enabled) return;
        const auto now=Clock::now();
        std::fprintf(stderr,"[route-ms] %s %.3f\n",stage,
                     std::chrono::duration<double,std::milli>(now-last).count());
        last=now;
    }
    void total(double radius) const {
        if(enabled) std::fprintf(stderr,"[route-ms] total-%.0fm %.3f\n",radius,
            std::chrono::duration<double,std::milli>(Clock::now()-start).count());
    }
};
}

} // namespace SimulatorSandbox
