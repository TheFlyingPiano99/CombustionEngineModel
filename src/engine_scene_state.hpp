#pragma once
#include <array>
#include "engine_block.hpp"

// 3D model the engine view draws for the engine.
enum class EngineSceneModel { v8, v12, singleTwoStroke };

template<class T>
struct EngineSceneState {
    struct Exhaust {
        T wallTemperature_K{};
        T gasTemperature_K{};
        T exhaustFraction{};
        double dischargedMass_kg{};
        double burnedFuel_kg{};
    };

    EngineSceneModel model = EngineSceneModel::v8;
    double time_s{};
    EngineBlockPose<T> block;
    T crankshaftAngle_rad{};
    T propellerAngle_rad{};
    T propellerSpeed_rad_s{};               // for the view's motion blur between frames
    T propellerDiameter_m{}; // zero without a propeller
    unsigned propellerBladeCount = 3;
    T propellerPitchToDiameter = T(0.8);    // design pitch of the blade twist
    T propellerChordScale = T(1);
    T propellerPitchOffset_rad{};           // pitch control angle, added to every blade section
    std::array<Exhaust, 2> exhaust;
};
