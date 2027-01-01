#pragma once
#include <algorithm>

namespace SimulatorSandbox {

namespace truck_view {
// Feeding a presentation stall directly into the next frame multiplies
// its engine work (many combustion ticks per 2 ms chassis step). Distribute
// the elapsed time over a few frames. This is a presentation policy only:
// Car::advance still owns fixed-step integration and fractional remainders.
struct FramePacing {
    float average=0, deferred=0;
    double skipped_s=0;
    float liveLimit=.012f;
    double spare_s=0;

    // Interactive only. Allow more work when presentation itself is
    // slow, but never let a long frame grant unlimited catch-up work.
    // Drop excess wall time before the chassis, never an engine substep.
    float live(float elapsed) {
        if (!(elapsed>0)) return 0;
        const double available=double(elapsed)+deferred;
        const float span=std::min(float(available),liveLimit);
        // A healthy solver can repay a short scheduling hiccup. Bound
        // the debt even if a driver or window stalls for seconds.
        const double left=std::max(0.,available-span);
        deferred=float(std::min(left,liveLimit>=.04f ? .05 : 0.));
        skipped_s+=std::max(0.,left-deferred);
        return span;
    }
    void observe(float span,double busy,float frame,bool cranking=false) {
        if (!(span>0 && busy>0)) return;
        // While the driver holds the starter, let the predictive
        // solver use more of a slow frame. Keep the same chassis cap.
        const float budget=cranking ? std::clamp(frame*.65f,.012f,.080f)
                                    : std::clamp(frame/3,.012f,.040f);
        // When an exchange costs substantially less than its duration,
        // permit a whole presentation interval even on a slow renderer.
        // A single descheduled frame used to cut the next grant and
        // discard its delay. Require sustained overload before cutting
        // back, bounded by 30 ms of recently unused solver time.
        const double balance=spare_s+.8*span-busy;
        const bool healthy=balance>=0;
        spare_s=std::clamp(balance,0.,.030);
        const float target=healthy ? .065f : float(budget*span/busy);
        liveLimit=std::clamp(target,.002f,std::min(.065f,(healthy ? 2.f : 1.25f)*liveLimit));
    }

    // Protected diagnostics retain the entire debt, including stalls.
    float advance(float elapsed) {
        if(!(elapsed>0)) return 0;
        const float available=elapsed+deferred;
        elapsed=std::min(elapsed,.065f);
        if(average==0) average=std::min(elapsed,1.f/40);
        average+=.12f*(elapsed-average);
        // Never borrow time. Repay outstanding work even after a switch
        // to a lower sustained frame rate, bounded by the car catch-up cap.
        const float budget=std::min(.065f,average*1.10f+.12f*deferred);
        const float result=std::min(budget,available);
        deferred=available-result;
        return result;
    }
};
}

} // namespace SimulatorSandbox
