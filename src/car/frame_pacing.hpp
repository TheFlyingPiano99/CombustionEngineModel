#pragma once
#include <algorithm>

namespace truck_view {
// Feeding a presentation stall directly into the next frame multiplies
// its engine work (16 combustion ticks per 2 ms chassis step). Distribute
// the elapsed time over a few frames. This is a presentation policy only:
// Car::advance still owns fixed-step integration and fractional remainders.
struct FramePacing {
    float average=0, deferred=0;

    float advance(float elapsed) {
        if(!(elapsed>0)) return 0;
        elapsed=std::min(elapsed,.065f);
        if(average==0) average=std::min(elapsed,1.f/40);
        average+=.12f*(elapsed-average);
        const float available=elapsed+deferred;
        // Never borrow time. Repay outstanding work even after a switch
        // to a lower sustained frame rate, bounded by the car catch-up cap.
        const float budget=std::min(.065f,average*1.10f+.12f*deferred);
        const float result=std::min(budget,available);
        deferred=available-result;
        return result;
    }
};
}
