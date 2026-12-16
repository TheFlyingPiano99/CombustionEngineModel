#pragma once
#include <algorithm>
#include "CFD_simulation.hpp"
#include "engineer_girl.hpp"

/*
    Geometry of the test stand shared by the CFD, the engineer and the 3D view, in the engine block frame
    (metres, X forward along the thrust, Z up, origin at the block centre). The 3D view draws in scene units.
*/
namespace test_stand {
    // Scene units per metre: the 0.49 unit cylinder pitch is the V8's bore plus 25 mm.
    constexpr float unitsPerMeter = 0.49f / 0.1393f;
    constexpr float propellerHubX_m = 1.78f / unitsPerMeter;

    // The deck sits a quarter metre below the propeller disc, with room for the worst-case block offset.
    inline float deckHeight_m(float propellerDiameter_m) {
        return -(0.5f * propellerDiameter_m + 0.40f / unitsPerMeter + 0.25f);
    }

    // The engineer stands behind the engine in its slipstream, turned toward the default camera.
    inline EngineerGirl makeEngineer(float propellerDiameter_m) {
        return EngineerGirl({-1.05f, -0.28f, deckHeight_m(propellerDiameter_m)}, -0.52f);
    }

    inline CFD_simulation::Settings airflowSettings(float propellerDiameter_m, const EngineerGirl& engineer) {
        using Obstacle = CFD_simulation::Obstacle;
        const float radius = 0.5f * propellerDiameter_m;
        CFD_simulation::Settings settings;
        settings.domainMin_m = {-2.9f, -1.8f * radius, deckHeight_m(propellerDiameter_m)};
        settings.domainMax_m = {propellerHubX_m + 1.5f * radius, 1.8f * radius, 1.8f * radius};
        settings.targetCellCount = 100000;
        settings.blockCentre_m = {};
        const auto block = [&](CFD_simulation::Vec3 centre, CFD_simulation::Vec3 half) {
            settings.obstacles.push_back(Obstacle{Obstacle::Shape::box, centre, half, 0, true});
        };
        block({0, 0, -0.02f}, {0.29f, 0.114f, 0.077f});
        block({0, 0, -0.102f}, {0.23f, 0.085f, 0.04f});
        block({0, 0.171f, 0.128f}, {0.27f, 0.08f, 0.071f});
        block({0, -0.171f, 0.128f}, {0.27f, 0.08f, 0.071f});
        block({0, 0, 0.122f}, {0.242f, 0.06f, 0.045f});
        settings.obstacles.push_back(Obstacle{Obstacle::Shape::capsule, {0.28f, 0, 0},
                                              {std::min(0.66f, propellerHubX_m + 0.15f), 0, 0}, 0.15f, true});
        for (const auto& part : engineer.airflowObstacles()) {
            settings.obstacles.push_back(part);
        }
        return settings;
    }
}