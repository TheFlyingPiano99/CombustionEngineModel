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

    // Hub heights are solved independently of the sprung body's roll.
    // In the truck heading frame, +Y runs from the right hub to the left.
    float heightAt(float lateral) const {
        return std::lerp(wheels[1].z,wheels[0].z,.5f+lateral/trackWidth_m);
    }

    struct WheelFrame {
        linearalgebra::Vec3 forward, axis, up;
    };
    WheelFrame wheelFrame(int i) const {
        const auto beam=linearalgebra::normalize(linearalgebra::Vec3{0,trackWidth_m,wheels[0].z-wheels[1].z});
        // Steering pivots about the tilted kingpin, then the wheel spins
        // about its own spindle. Both wheels use the same positive axis.
        const float c=std::cos(wheels[i].steer), s=std::sin(wheels[i].steer);
        return {{c,s*beam.y,s*beam.z},{-s,c*beam.y,c*beam.z},{0,-beam.z,beam.y}};
    }
};
