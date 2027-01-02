#pragma once
#include "engine/engine_timeline.hpp"
#include <cmath>

namespace SimulatorSandbox {

namespace cycle {
// The stock workshop V12 uses a 40 us grid. Keep the fine grid for
// cranking, fast RPM changes and overspeed. In the governed band use
// the measured cost of recent batches, with a longer dwell to restore.
class StandBudget {
    Time elapsed{}, busy{}, spare{}, stable{};
    double previousRpm=0;
    int scale=1;
public:
    int stride() const { return scale; }

    void observe(Time span,Time cost,double rpm) {
        using namespace std::chrono_literals;
        elapsed+=span;
        busy+=cost;
        if(elapsed<20ms) return;
        const bool settled=rpm>=1200 && rpm<=3050 && std::abs(previousRpm-rpm)<20;
        previousRpm=rpm;
        stable=settled ? stable+elapsed : Time{};
        if(stable<100ms) {
            scale=1;
            spare={};
        } else if(busy*10>=elapsed*8 && scale<3) {
            ++scale;
            spare={};
        } else if(scale>1 && busy*scale*10<elapsed*(scale-1)*6) {
            spare+=elapsed;
            if(spare>=500ms) {
                --scale;
                spare={};
            }
        } else spare={};
        elapsed=busy={};
    }
};
}

} // namespace SimulatorSandbox
