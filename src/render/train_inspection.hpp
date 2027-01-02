#pragma once
#include "railway/atlas.hpp"
#include "render/camera_motion.hpp"
#include "workshop/scene_units.hpp"

namespace SimulatorSandbox::workshop {
// A detached observer consumes only immutable positions. Keep the same
// three-quarter view of the engine when the service backs out of a station.
class TrainInspection {
    std::uint64_t service;
    CameraPose start;
    float elapsed=0,duration=0,lift=0,missing=0;
    static constexpr float u=test_stand::unitsPerMeter;
public:
    TrainInspection(std::uint64_t id,Vector3 eye,Vector3 forward):service(id),
        start{eye,Vector3Add(eye,Vector3Scale(forward,12*u))} {}

    void translate(Vector3 shift) {
        start.eye=Vector3Add(start.eye,shift);
        start.focus=Vector3Add(start.focus,shift);
    }

    // A missing revision may be transient during a rebase. An authoritative
    // snapshot without this service ends the inspection immediately.
    bool advance(const std::optional<trains::Atlas>& atlas,float seconds,CameraPose& pose) {
        const float dt=std::clamp(seconds,0.f,.1f);
        if(!atlas) return (missing+=dt)<2.f;
        missing=0;
        if(!atlas->train || atlas->train->service!=service) return false;
        const auto& engine=*atlas->train;
        const auto focus=Vector3Scale(Vector3Add(engine.position,{0,0,2.1f}),u);
        const float x=std::cos(engine.heading),y=std::sin(engine.heading);
        const Vector3 offset{10*x+14*y,10*y-14*x,5.4f};
        const CameraPose goal{Vector3Add(focus,Vector3Scale(offset,u)),focus};
        if(!duration) {
            const float distance=Vector3Distance(start.eye,goal.eye)/u;
            duration=std::clamp(1.4f+distance*.002f,1.4f,5.f);
            lift=std::clamp(distance*.13f,2.f,400.f)*u;
        }
        elapsed=std::min(duration,elapsed+dt);
        const float t=elapsed/duration;
        const float ease=t*t*(3-2*t);
        pose=start.toward(goal,ease);
        pose.eye.z+=4*lift*ease*(1-ease);
        return true;
    }
};
}
