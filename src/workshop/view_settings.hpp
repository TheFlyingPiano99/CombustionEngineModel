#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <string>
#include <vector>

// The 3D view's settings the dashboard's configuration dialogs edit.
namespace view_settings {
    // The camera's shutter. Each image row is exposed for exposure_s (motion blur; 0 freezes the propeller); the
    // rows are read out one after another from the top over readout_s (the rolling shutter; 0 reads them all at
    // once). definition sharpens the exposure windows' edges: at 0 every pixel's window wanders at random over a
    // wide range, smearing the bent blades into a soft haze, at 1 they hold still and the bands are crisp.
    struct Camera {
        float exposure_s = 0.004f;
        float readout_s = 0.010f;
        float definition = 0.5f;

        // A blade is still resolved if it sweeps less than half its width during a row's
        // exposure. Also retain rolling-shutter distortion for fast motion at short exposures.
        bool resolvesBlade(float speed_rad_s, float width_rad) const {
            const float speed = std::abs(speed_rad_s);
            return speed * exposure_s <= .5f * width_rad && speed * readout_s <= 2.f * width_rad;
        }
    };
    constexpr float maxExposure_s = 0.030f;
    constexpr float maxReadout_s = 0.050f;

    // Position is the lateral fraction of workshop travel; height is the centre above the floor.
    struct SmokeRake {
        bool enabled = true;
        float position = 0;
        bool horizontal = false;
        float diffusion = 0;
        float spacing = 1;
        float height_m = 1.35f;
    };
    constexpr float minSmokeSpacing = 0.25f;   // test_stand::minSmokeNozzleSpacing
    constexpr float maxSmokeSpacing = 2.5f;

    // Where the engineer stands in the workshop (metres) and the way she faces (radians about the vertical, 0 along
    // +X toward the propeller).
    struct Engineer {
        bool enabled = true;
        std::array<float, 2> feet_m{};
        float heading_rad = 0;
    };

    // The flow obstacle behind the engine: its type (an index into Ranges::obstacleNames), a shift from its
    // default place (metres) and its yaw, pitch and roll about its centre.
    struct FlowObstacle {
        bool enabled = true;
        int type = 0;
        std::array<float, 3> offset_m{};
        float yaw_rad = 0;
        float pitch_rad = 0;
        float roll_rad = 0;
    };

    enum class XRayGroup { crank, valves, drive, gas, fuel, oil, coolant, electrics, count };
    inline constexpr std::array xrayGroupNames{
        "PISTONS / CRANK", "VALVE TRAIN", "DRIVE / STARTER", "INTAKE / EXHAUST",
        "FUEL SUPPLY", "LUBRICATION", "COOLING", "ELECTRICS"};
    struct XRayGroups {
        std::array<bool, std::size_t(XRayGroup::count)> visible{
            true, true, true, true, true, true, true, true};

        bool operator[](XRayGroup group) const { return visible[std::size_t(group)]; }
        bool& operator[](XRayGroup group) { return visible[std::size_t(group)]; }
    };

    struct Scenery {
        static constexpr float detailedBuilding_m = 1350;
        static constexpr float midBuilding_m = 4950;
        static constexpr float buildingCard_m = 7200;
        static constexpr float maxBuilding_m = 28000;
        float trees_m = 9600;
        float treeMesh_m = 300;
        float buildings_m = 14400;
        bool operator==(const Scenery&) const = default;
    };

    struct Settings {
        Camera camera;
        SmokeRake smoke;
        Engineer engineer;
        FlowObstacle obstacle;
        // The engine internals without the casing, with optional component groups.
        bool xray = false;
        XRayGroups xrayGroups;
        Scenery scenery;
    };

    // What the current test stand allows.
    struct Ranges {
        std::array<std::array<float, 2>, 2> engineerArea_m{};      // x and y
        std::array<float, 2> engineerDefaultFeet_m{};
        float engineerDefaultHeading_rad = 0;
        std::array<std::array<float, 2>, 3> obstacleOffset_m{};    // x, y and z
        std::vector<std::string> obstacleNames;
    };
}
