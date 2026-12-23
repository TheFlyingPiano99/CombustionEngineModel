#pragma once
#include "wheel.hpp"
#include "shock_absorber.hpp"
#include <array>
#include <cmath>

struct Axle {
    static constexpr float trackWidth_m=1.69f, mass_kg=118;
    static constexpr float transverse=mass_kg*trackWidth_m*trackWidth_m/12;
    linearalgebra::Mat3 inertiaTensor{{transverse,0,0,0,.37f,0,0,0,transverse}};
    std::array<Wheel,2> wheels;
    std::array<ShockAbsorber,2> shocks;
    float steeringAngle_rad=0;

    // Track is the physical length, not the horizontal projection. Limit
    // articulation before the beam can go vertical on a bad height sample.
    static constexpr float maxRoll=.60f;
    float roll() const {
        return std::asin(std::clamp((wheels[0].z-wheels[1].z)/trackWidth_m,
                                    -std::sin(maxRoll),std::sin(maxRoll)));
    }
    float halfSpan() const { return .5f*trackWidth_m*std::cos(roll()); }
    float lateral(int i) const { return i ? -halfSpan() : halfSpan(); }
    float heightAt(float y) const {
        return .5f*(wheels[0].z+wheels[1].z)+y*std::tan(roll());
    }
    void integrate(float dt,float heaveAcceleration,float angularAcceleration) {
        const float angle=roll();
        const float speed=.5f*(wheels[0].vz+wheels[1].vz)+dt*heaveAcceleration;
        const float centre=.5f*(wheels[0].z+wheels[1].z)+dt*speed;
        float rate=(wheels[0].vz-wheels[1].vz)/(trackWidth_m*std::cos(angle))+dt*angularAcceleration;
        const float next=std::clamp(angle+dt*rate,-maxRoll,maxRoll);
        if(std::abs(next)>=maxRoll && rate*next>0) rate=0;
        const float rise=.5f*trackWidth_m*std::sin(next);
        const float vertical=.5f*trackWidth_m*std::cos(next)*rate;
        wheels[0].z=centre+rise;
        wheels[1].z=centre-rise;
        wheels[0].vz=speed+vertical;
        wheels[1].vz=speed-vertical;
    }

    // At full tire crush, resolve overlap as position error, never as
    // upward velocity. A correction at one end must still respect the
    // rigid beam's articulation limit.
    void stopAtGround() {
        constexpr float radius=Tire::outerRadius_m-Tire::maxCompression_m;
        if(wheels[0].z>=wheels[0].groundZ+radius && wheels[1].z>=wheels[1].groundZ+radius) return;
        for(auto& wheel:wheels) {
            const float floor=wheel.groundZ+radius;
            if(wheel.z>=floor) continue;
            wheel.z=floor;
            wheel.vz=std::max(0.f,wheel.vz);
        }
        const int high=wheels[0].z>wheels[1].z?0:1;
        auto& upper=wheels[high];
        auto& low=wheels[1-high];
        const float limit=upper.z-trackWidth_m*std::sin(maxRoll);
        if(low.z<limit) {
            low.z=limit;
            if(low.vz<upper.vz) low.vz=upper.vz=std::max(0.f,.5f*(low.vz+upper.vz));
        }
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
