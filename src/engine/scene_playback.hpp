#pragma once
#include "engine/scene_state.hpp"
#include <cmath>
#include <numbers>
#include <optional>

namespace SimulatorSandbox {

namespace cycle {
// Retain only the last native pose. The editor and instruments continue
// to read the current physics snapshot. Only the rendered links move to
// the frame's requested instant, bounded by two observed states.
template<class T>
class ScenePlayback {
    struct Pose {
        std::shared_ptr<const EngineLayout<T>> layout;
        double time, angle, cycle, speed, prop, propSpeed;
    };
    std::optional<Pose> previous;
    static constexpr double turn = 2*std::numbers::pi;
    static T wrap(double angle, double period) {
        const double value = std::fmod(angle,period);
        return T(value < 0 ? value+period : value);
    }
public:
    void present(SceneState<T>& scene, double requested_s) {
        const Pose now{scene.layout,scene.time_s,scene.crankshaftAngle_rad,scene.crankCycleAngle_rad,
                       scene.crankshaftSpeed_rad_s,scene.propellerAngle_rad,scene.propellerSpeed_rad_s};
        const auto old = previous;
        previous = now;
        if (!old || !now.layout || now.layout != old->layout || now.layout->incomplete ||
            requested_s < old->time || requested_s >= now.time) return;
        const double dt = now.time-old->time;
        const double f = (requested_s-old->time)/dt;
        const auto travel = [&](double a, double b, double va, double vb, double period) {
            // Recover complete turns using observed angular velocities, then
            // use the two speeds as endpoint derivatives of the interpolant.
            const double estimate = .5*(va+vb)*dt;
            const double distance = estimate+std::remainder(b-a-estimate,period);
            return f*((1-f)*(1-f)*va*dt+f*((3-2*f)*distance-(1-f)*vb*dt));
        };
        const auto& valves = now.layout->valves;
        const double period = valves.empty() ? turn : valves.front().cycleLength_rad();
        const double crank = travel(old->cycle,now.cycle,old->speed,now.speed,period);
        scene.crankshaftAngle_rad = wrap(old->angle+crank,turn);
        scene.crankCycleAngle_rad = wrap(old->cycle+crank,period);
        scene.propellerAngle_rad = wrap(old->prop+
            travel(old->prop,now.prop,old->propSpeed,now.propSpeed,turn),turn);
        for (std::size_t i = 0; i < valves.size() && i < scene.valveLift_m.size(); ++i)
            scene.valveLift_m[i] = valves[i].lift_m(scene.crankCycleAngle_rad);
        const auto& cylinders = now.layout->cylinders;
        for (std::size_t i = 0; i < cylinders.size() && i < scene.pistonDrop.size(); ++i) {
            const auto& c = cylinders[i];
            scene.pistonDrop[i] = T(.5)+(c.rodLength_m-c.pistonPinDistance_m(scene.crankshaftAngle_rad))/c.stroke_m;
        }
    }
};
}

} // namespace SimulatorSandbox
