#pragma once
#include "wheel.hpp"
#include "shock_absorber.hpp"
#include <array>
#include <cmath>

namespace SimulatorSandbox {

struct Axle {
    static constexpr float trackWidth_m=1.69f, mass_kg=118;
    static constexpr float transverse=mass_kg*trackWidth_m*trackWidth_m/12;
    linearalgebra::Mat3 inertiaTensor{{transverse,0,0,0,.37f,0,0,0,transverse}};
    std::array<Wheel,2> wheels;
    std::array<ShockAbsorber,2> shocks;
    float steeringAngle_rad=0;
    float track=trackWidth_m,massScale=1;

    // Wheel-end losses, before reflection through the final drive. NTN
    // 9013E table 1.2: tapered roller bearings, mu = 0.0017..0.0025.
    // Seal preload and oil shear are lumped estimates per hub, separate
    // from the existing prop shaft bearing and tire rolling resistance.
    static float resistedTorque(const Wheel& w,float torque,float dt) {
        constexpr float mu=.002f,journalRadius_m=.035f;
        constexpr float seal_Nm=.85f,oil_Nms=.045f;
        const float resistance=seal_Nm+mu*journalRadius_m*w.tire.normal+oil_Nms*std::abs(w.omega);
        // Static friction holds below breakaway. A stopping impulse
        // cannot reverse the wheel or start an oscillation at rest.
        const float stop=torque+w.inertia()*w.omega/dt;
        return torque-std::clamp(stop,-resistance,resistance);
    }

    // Track is the physical length, not the horizontal projection. Limit
    // articulation relative to the frame, never the attitude of the vehicle.
    static constexpr float maxRoll=.60f;
    float roll() const {
        return std::asin(std::clamp((wheels[0].hubZ-wheels[1].hubZ)/track,
                                    -std::sin(maxRoll),std::sin(maxRoll)));
    }
    float halfSpan() const { return .5f*track*std::cos(roll()); }
    float lateral(int i) const { return i ? -halfSpan() : halfSpan(); }
    float heightAt(float y) const {
        return .5f*(wheels[0].hubZ+wheels[1].hubZ)+y*std::tan(roll());
    }
    void integrate(float dt,float heaveAcceleration,float angularAcceleration) {
        const float angle=roll();
        const float speed=.5f*(wheels[0].hubRate+wheels[1].hubRate)+dt*heaveAcceleration;
        const float centre=.5f*(wheels[0].hubZ+wheels[1].hubZ)+dt*speed;
        float rate=(wheels[0].hubRate-wheels[1].hubRate)/(track*std::cos(angle))+dt*angularAcceleration;
        const float next=std::clamp(angle+dt*rate,-maxRoll,maxRoll);
        if(std::abs(next)>=maxRoll && rate*next>0) rate=0;
        const float rise=.5f*track*std::sin(next);
        const float vertical=.5f*track*std::cos(next)*rate;
        wheels[0].hubZ=centre+rise;
        wheels[1].hubZ=centre-rise;
        wheels[0].hubRate=speed+vertical;
        wheels[1].hubRate=speed-vertical;
    }

    struct WheelFrame {
        linearalgebra::Vec3 forward, axis, up;
    };
    WheelFrame wheelFrame(int i) const {
        const float angle=roll();
        const linearalgebra::Vec3 beam{0,std::cos(angle),std::sin(angle)};
        // Steering pivots about the tilted kingpin, then the wheel spins
        // about its own spindle. Both wheels use the same positive axis.
        const float c=std::cos(wheels[i].steer), s=std::sin(wheels[i].steer);
        return {{c,s*beam.y,s*beam.z},{-s,c*beam.y,c*beam.z},{0,-beam.z,beam.y}};
    }
};

} // namespace SimulatorSandbox
