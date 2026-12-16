#pragma once
#include <array>
#include "engine_block.hpp"

template<class T>
struct EngineSceneState {
    struct Exhaust {
        T wallTemperature_K{};
        T gasTemperature_K{};
        T exhaustFraction{};
        double dischargedMass_kg{};
        double burnedFuel_kg{};
    };

    double time_s{};
    EngineBlockPose<T> block;
    T propellerAngle_rad{};
    std::array<Exhaust, 2> exhaust;
};
