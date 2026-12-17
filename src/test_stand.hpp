#pragma once
#include <algorithm>
#include "CFD_simulation.hpp"
#include "engine_scene_state.hpp"
#include "engineer_girl.hpp"

/*
    Geometry of the test stand shared by the CFD, the engineer and the 3D view, in the engine block frame
    (metres, X forward along the thrust, Z up, origin at the block centre). The 3D view draws in scene units.
    Each engine model has its own stand: the propeller hub, the engine mounts, the deck under the stand, where
    the engineer stands and the CFD domain around them all.
*/
namespace test_stand {
    // Scene units per metre: the 0.49 unit cylinder pitch is the V8's bore plus 25 mm.
    constexpr float unitsPerMeter = 0.49f / 0.1393f;
    constexpr float propellerHubX_m = 1.78f / unitsPerMeter;   // the V8's

    struct Layout {
        float propellerHubX_m;
        float size;                       // engine size relative to the V8: stand members, view exaggeration
        std::array<float, 3> mount_m;     // the +X, +Y engine bearer lug; the others are mirrored
        std::array<float, 2> engineer_m;  // where she stands on the deck
        float engineerHeading_rad;
        float domainAftX_m;               // aft end of the CFD domain, behind the engineer
        std::array<float, 2> deckX_m;     // deck extent along X; it is symmetric across
        float deckHalfWidth_m;
        std::array<float, 3> cameraTarget_m;
        float cameraDistance_m;
    };

    inline Layout layout(EngineSceneModel model) {
        constexpr float u = unitsPerMeter;
        switch (model) {
        case EngineSceneModel::v12:
            // A Merlin-sized V12 with its reduction gear nose; she stands behind it in the big slipstream, a little
            // off the crankshaft axis.
            return {0.85f, 1.6f, {0.40f, 0.24f, -0.20f}, {-2.0f, -0.6f}, -0.52f, -3.4f, {-2.7f, 1.5f}, 2.5f,
                    {-0.2f, -0.3f, -0.55f}, 6.6f};
        case EngineSceneModel::singleTwoStroke:
            // A 50 cc single on a small bench stand; she stands behind it, off to the side of the camera's view.
            return {0.12f, 0.27f, {0.03f, 0.05f, -0.055f}, {-0.9f, -0.7f}, -0.52f, -1.6f, {-1.3f, 0.45f}, 1.0f,
                    {-0.35f, -0.25f, -0.05f}, 2.6f};
        case EngineSceneModel::v8:
        default:
            return {propellerHubX_m, 1.0f, {0.68f / u, 0.44f / u, -0.30f / u}, {-1.05f, -0.28f}, -0.52f, -2.9f,
                    {-5.4f / u, 2.6f / u}, 2.1f / u, {0.3f / u, 0, -1.2f / u}, 13.0f / u};
        }
    }

    // The deck sits a quarter metre below the propeller disc, with room for the worst-case block offset.
    inline float deckHeight_m(float propellerDiameter_m, float size = 1) {
        return -(0.5f * propellerDiameter_m + 0.40f * size / unitsPerMeter + 0.25f);
    }

    inline float deckHeight_m(EngineSceneModel model, float propellerDiameter_m) {
        return deckHeight_m(propellerDiameter_m, layout(model).size);
    }

    // The engineer stands behind the engine in (or beside) its slipstream, turned toward the default camera.
    inline EngineerGirl makeEngineer(EngineSceneModel model, float propellerDiameter_m) {
        const auto stand = layout(model);
        return EngineerGirl({stand.engineer_m[0], stand.engineer_m[1], deckHeight_m(model, propellerDiameter_m)},
                            stand.engineerHeading_rad);
    }

    inline EngineerGirl makeEngineer(float propellerDiameter_m) {
        return makeEngineer(EngineSceneModel::v8, propellerDiameter_m);
    }

    /*
        A cutaway wing section in the slipstream behind the engine, on the side away from the engineer: its span
        runs along +Y from near the crankshaft axis, its leading edge faces the propeller and it sits at a few
        degrees of incidence, so the smoke lines part over and under it. The CFD voxelises the same section.
    */
    struct Wing {
        float leadingEdgeX_m;
        float z_m;                        // leading edge height
        std::array<float, 2> spanY_m;
        float chord_m;
        float incidence_rad;
        CFD_simulation::Airfoil airfoil;
    };

    inline Wing wing(EngineSceneModel model, float propellerDiameter_m) {
        const float radius = 0.5f * propellerDiameter_m;
        // Behind the aft end of the engine's airflow obstacles, well clear of its wake, so the smoke lines settle
        // before they reach it; a chord of at least seven CFD cells. It may reach past the engineer since it spans
        // the other side of the slipstream, and its post stays on the deck.
        float engineAftX_m, gap_m, chord_m;
        switch (model) {
        case EngineSceneModel::v12: engineAftX_m = -0.87f; gap_m = 1.0f; chord_m = 1.0f; break;
        case EngineSceneModel::singleTwoStroke: engineAftX_m = -0.30f; gap_m = 0.25f; chord_m = 0.32f; break;
        case EngineSceneModel::v8:
        default: engineAftX_m = -0.29f; gap_m = 0.75f; chord_m = 0.65f; break;
        }
        const float root = 0.1f * radius;
        return {engineAftX_m - gap_m, 0.04f * chord_m, {root, root + std::max(0.9f * radius, 2 * chord_m)},
                chord_m, 0.10f, {0.04f, 0.4f, 0.15f}};
    }

    // A vertical rake of smoke nozzles upstream of the propeller, blowing aft through the disc toward the wing.
    struct SmokeRake {
        float x_m, y_m;
        std::array<float, 2> z_m;
        int count;
    };

    inline SmokeRake smokeRake(EngineSceneModel model, float propellerDiameter_m) {
        const float radius = 0.5f * propellerDiameter_m;
        const auto stand = layout(model);
        const auto span = wing(model, propellerDiameter_m).spanY_m;
        return {stand.propellerHubX_m + 0.9f * radius, std::min(0.5f * radius, 0.5f * (span[0] + span[1])),
                {-0.65f * radius, 0.65f * radius}, 15};
    }

    inline CFD_simulation::Settings airflowSettings(EngineSceneModel model, float propellerDiameter_m,
                                                    const EngineerGirl& engineer) {
        using Obstacle = CFD_simulation::Obstacle;
        const auto stand = layout(model);
        const float radius = 0.5f * propellerDiameter_m;
        const float deck = deckHeight_m(model, propellerDiameter_m);
        // Wide and tall enough for the engineer as well as the slipstream.
        const float halfWidth = std::max(1.8f * radius, std::abs(stand.engineer_m[1]) + 0.5f);
        CFD_simulation::Settings settings;
        settings.domainMin_m = {stand.domainAftX_m, -halfWidth, deck};
        settings.domainMax_m = {stand.propellerHubX_m + 1.5f * radius, halfWidth,
                                std::max(1.8f * radius, deck + 1.9f)};
        settings.targetCellCount = 100000;
        settings.blockCentre_m = {};
        const auto block = [&](CFD_simulation::Vec3 centre, CFD_simulation::Vec3 half) {
            settings.obstacles.push_back(Obstacle{Obstacle::Shape::box, centre, half, 0, true});
        };
        const auto nose = [&](float from_m, float radius_m) {
            settings.obstacles.push_back(Obstacle{Obstacle::Shape::capsule, {from_m, 0, 0},
                                                  {stand.propellerHubX_m + 0.15f * stand.size, 0, 0}, radius_m,
                                                  true});
        };
        switch (model) {
        case EngineSceneModel::v12:
            block({0, 0, -0.06f}, {0.56f, 0.21f, 0.16f});
            block({0, 0, -0.27f}, {0.46f, 0.15f, 0.06f});
            block({0, 0.17f, 0.30f}, {0.52f, 0.13f, 0.15f});
            block({0, -0.17f, 0.30f}, {0.52f, 0.13f, 0.15f});
            block({-0.74f, 0, -0.05f}, {0.13f, 0.20f, 0.22f});
            nose(0.56f, 0.21f);
            break;
        case EngineSceneModel::singleTwoStroke:
            block({0, 0, 0}, {0.04f, 0.055f, 0.055f});
            block({0, 0, 0.085f}, {0.048f, 0.048f, 0.05f});
            block({-0.17f, -0.085f, -0.02f}, {0.13f, 0.03f, 0.03f});
            nose(0.04f, 0.03f);
            break;
        case EngineSceneModel::v8:
        default:
            block({0, 0, -0.02f}, {0.29f, 0.114f, 0.077f});
            block({0, 0, -0.102f}, {0.23f, 0.085f, 0.04f});
            block({0, 0.171f, 0.128f}, {0.27f, 0.08f, 0.071f});
            block({0, -0.171f, 0.128f}, {0.27f, 0.08f, 0.071f});
            block({0, 0, 0.122f}, {0.242f, 0.06f, 0.045f});
            settings.obstacles.push_back(Obstacle{Obstacle::Shape::capsule, {0.28f, 0, 0},
                                                  {std::min(0.66f, propellerHubX_m + 0.15f), 0, 0}, 0.15f, true});
            break;
        }
        for (const auto& part : engineer.airflowObstacles()) {
            settings.obstacles.push_back(part);
        }
        const auto section = wing(model, propellerDiameter_m);
        Obstacle wingObstacle{Obstacle::Shape::wing, {section.leadingEdgeX_m, section.spanY_m[0], section.z_m},
                              {section.leadingEdgeX_m, section.spanY_m[1], section.z_m}};
        wingObstacle.chord_m = section.chord_m;
        wingObstacle.incidence_rad = section.incidence_rad;
        wingObstacle.airfoil = section.airfoil;
        wingObstacle.switchable = true;
        settings.obstacles.push_back(wingObstacle);
        return settings;
    }

    inline CFD_simulation::Settings airflowSettings(float propellerDiameter_m, const EngineerGirl& engineer) {
        return airflowSettings(EngineSceneModel::v8, propellerDiameter_m, engineer);
    }
}