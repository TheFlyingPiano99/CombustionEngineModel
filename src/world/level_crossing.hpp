#pragma once
#include <algorithm>

namespace SimulatorSandbox {

namespace world {
// A train dispatcher can hold a crossing closed independently of the
// renderer. Warn before descending; reverse smoothly if the block clears.
struct CrossingGate {
    static constexpr float warningSeconds=2, travelSeconds=4;
    float warning=0,travel=0;
    bool requested=false;
    bool active() const { return requested || travel>0; }
    bool closed() const { return travel>=1; }
    float closure() const { return travel*travel*(3-2*travel); }
    void request(bool close) {
        if(close && !active()) warning=warningSeconds;
        if(!close) warning=0;
        requested=close;
    }
    void advance(float dt,bool obstructed) {
        if(dt<=0) return;
        const float waiting=std::min(warning,dt);
        warning-=waiting;
        dt-=waiting;
        if(requested && obstructed) return;
        travel=std::clamp(travel+(requested ? dt : -dt)/travelSeconds,0.f,1.f);
    }
};
}

} // namespace SimulatorSandbox
