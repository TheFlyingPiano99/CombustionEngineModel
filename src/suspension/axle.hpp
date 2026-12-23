#pragma once
#include "wheel.hpp"
#include "shock_absorber.hpp"
#include <array>

struct Axle {
    static constexpr float trackWidth_m=1.69f, mass_kg=118;
    static constexpr float transverse=mass_kg*trackWidth_m*trackWidth_m/12;
    linearalgebra::Mat3 inertiaTensor{{transverse,0,0,0,.37f,0,0,0,transverse}};
    std::array<Wheel,2> wheels;
    std::array<ShockAbsorber,2> shocks;
    float steeringAngle_rad=0;
};
