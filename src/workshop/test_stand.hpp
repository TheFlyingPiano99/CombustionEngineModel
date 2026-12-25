#pragma once
#include <algorithm>
#include <cmath>
#include <optional>
#include "airflow/CFD_simulation.hpp"
#include "workshop/breeze.hpp"
#include "engine/engine_scene_state.hpp"
#include "character/engineer_girl.hpp"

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
        float domainAftX_m;               // behind the engineer; the CFD domain reaches a propeller radius further
        std::array<float, 2> deckX_m;     // deck extent along X; it is symmetric across
        float deckHalfWidth_m;
        float cameraDistance_m;
    };

    inline Layout layout(EngineSceneModel model) {
        constexpr float u = unitsPerMeter;
        switch (model) {
        case EngineSceneModel::inlineFour:
            return {.4f, .72f, {.16f, .085f, -.06f}, {-.88f,-.35f}, -.52f, -2.6f,
                    {-1.35f,.7f},1.2f,3.2f};
        case EngineSceneModel::inlineSix:
            return {.62f, 1.f, {.28f, .11f, -.085f}, {-1.1f, -.36f}, -.52f, -2.9f,
                    {-1.55f, .8f}, 1.3f, 4.f};
        case EngineSceneModel::v12:
            // A Merlin-sized V12 with its reduction gear nose; she stands behind it in the big slipstream, a little
            // off the crankshaft axis.
            return {0.85f, 1.6f, {0.40f, 0.24f, -0.20f}, {-2.0f, -0.6f}, -0.52f, -3.4f, {-2.7f, 1.5f}, 2.5f,
                    6.6f};
        case EngineSceneModel::singleTwoStroke:
            // A 50 cc single on a small bench stand; she stands behind it, off to the side of the camera's view.
            return {0.12f, 0.27f, {0.03f, 0.05f, -0.055f}, {-0.9f, -0.7f}, -0.52f, -1.6f, {-1.3f, 0.45f}, 1.0f,
                    2.6f};
        case EngineSceneModel::v8:
        default:
            return {propellerHubX_m, 1.0f, {0.68f / u, 0.44f / u, -0.30f / u}, {-1.05f, -0.28f}, -0.52f, -2.9f,
                    {-5.4f / u, 2.6f / u}, 1.3f, 13.0f / u};
        }
    }

    struct RadialMount {
        float rearX_m;        // rear shoulder of the crankcase, behind the cylinder row
        float caseRadius_m;
        float clearance_m;    // keep the transverse beam below the lower heads
    };

    // The stand size is shared by several engines. Fit the adapter to the actual
    // crankcase instead: a radial has cylinders above AND below a common drum.
    inline std::optional<RadialMount> radialMount(const EngineLayout<float>& layout) {
        if (layout.cylinders.size() < 3) return {};
        float rearRow = layout.cylinders.front().axialPosition_m;
        float above = 0, below = 0, clearance = 0;
        for (const auto& c : layout.cylinders) {
            const float up = std::cos(c.bankAngle_rad);
            above = std::max(above, up);
            below = std::max(below, -up);
            rearRow = std::min(rearRow, c.axialPosition_m);
            clearance = std::max(clearance, -up * c.headDistance_m() + 1.5f * c.bore_m);
        }
        if (above < .1f || below < .1f) return {};
        std::optional<RadialMount> mount;
        for (const auto& part : layout.shell) {
            if (part.mount != ShellMount::block || part.shape != ShellShape::cylinder) continue;
            const auto& a = part.a_m;
            const auto& b = part.b_m;
            if (std::min(a[0], b[0]) >= rearRow || std::max(a[0], b[0]) <= rearRow) continue;
            if (std::hypot(a[1], a[2]) > 1e-4f || std::hypot(b[1], b[2]) > 1e-4f) continue;
            const float radius = a[0] < b[0] ? part.radiusA_m : part.radiusB_m;
            if (radius > 0 && (!mount || radius > mount->caseRadius_m))
                mount = RadialMount{std::min(a[0], b[0]), radius, clearance};
        }
        return mount;
    }

    // Centre of the block casting envelope in its own frame, not the stand, accessories or prop.
    inline LayoutPoint<float> blockCentre_m(const EngineLayout<float>& layout) {
        LayoutPoint<float> low{}, high{};
        bool first = true;
        for (const auto& part : layout.shell) {
            if (part.mount != ShellMount::block) continue;
            const auto& a = part.a_m;
            const auto& b = part.b_m;
            const bool box = part.shape == ShellShape::box;
            const float c = std::abs(std::cos(part.roll_rad)), s = std::abs(std::sin(part.roll_rad));
            const float length = std::hypot(b[0]-a[0], b[1]-a[1], b[2]-a[2]);
            for (int k = 0; k < 3; ++k) {
                float lo, hi;
                if (box) {
                    const float extent = k == 0 ? b[0] : c * b[k] + s * b[3-k];
                    lo = a[k] - extent;
                    hi = a[k] + extent;
                } else {
                    const float axial = length > 0 ? (b[k] - a[k]) / length : 0;
                    const float radial = std::sqrt(std::max(0.f, 1 - axial * axial));
                    lo = std::min(a[k] - radial * part.radiusA_m, b[k] - radial * part.radiusB_m);
                    hi = std::max(a[k] + radial * part.radiusA_m, b[k] + radial * part.radiusB_m);
                }
                low[k] = first ? lo : std::min(low[k], lo);
                high[k] = first ? hi : std::max(high[k], hi);
            }
            first = false;
        }
        return {(low[0]+high[0])*.5f, (low[1]+high[1])*.5f, (low[2]+high[2])*.5f};
    }

    // The deck sits a quarter metre below the propeller disc, with room for the worst-case block offset.
    inline float deckHeight_m(float propellerDiameter_m, float size = 1) {
        return -(0.5f * propellerDiameter_m + 0.40f * size / unitsPerMeter + 0.25f);
    }

    inline float deckHeight_m(EngineSceneModel model, float propellerDiameter_m) {
        return deckHeight_m(propellerDiameter_m, layout(model).size);
    }

    // Obstacle groups the 3D view moves (or takes out of the flow) while the CFD runs.
    constexpr int engineerObstacleGroup = 1;
    constexpr int flowObstacleGroup = 2;
    constexpr int spinnerObstacleGroup = 3;

    // The CFD domain around the stand: wide, tall and long enough for the engineer and the flow obstacle as well
    // as the slipstream, with room around them all. The open faces hold the ambient pressure: too close, they
    // press back on the jet and on the obstacle's pressure field, and the reflected disturbances break up the
    // laminar stream.
    struct Domain {
        std::array<float, 3> min_m, max_m;
    };

    inline Domain airflowDomain(EngineSceneModel model, float propellerDiameter_m) {
        const auto stand = layout(model);
        const float radius = 0.5f * propellerDiameter_m;
        const float deck = deckHeight_m(model, propellerDiameter_m);
        const float halfWidth = std::max(2.6f * radius, std::abs(stand.engineer_m[1]) + 0.5f);
        return {{stand.domainAftX_m - radius, -halfWidth, deck},
                {stand.propellerHubX_m + 2.5f * radius, halfWidth, std::max(2.6f * radius, deck + 1.9f)}};
    }

    // Shared floor limits for the engineer's feet and equipment centres, in metres.
    struct Area {
        std::array<float, 2> x_m, y_m;
    };

    inline constexpr Area movementArea{{-8.f, 8.f}, {-6.f, 6.f}};

    inline std::array<float, 2> clampToWorkshop(std::array<float, 2> point) {
        return {std::clamp(point[0], movementArea.x_m[0], movementArea.x_m[1]),
                std::clamp(point[1], movementArea.y_m[0], movementArea.y_m[1])};
    }

    inline float floorHeight_m(EngineSceneModel model, float diameter) {
        return deckHeight_m(model, diameter) - 0.16f / unitsPerMeter;
    }

    inline float groundHeight_m(EngineSceneModel model, float diameter, float x, float y) {
        const auto stand = layout(model);
        return x >= stand.deckX_m[0] && x <= stand.deckX_m[1] && std::abs(y) <= stand.deckHalfWidth_m
            ? deckHeight_m(model, diameter) : floorHeight_m(model, diameter);
    }

    // The engineer stands behind the engine in (or beside) its slipstream, turned toward the default camera;
    // feet_m and heading_rad place her elsewhere on the deck.
    inline EngineerGirl makeEngineer(EngineSceneModel model, float propellerDiameter_m,
                                     std::optional<std::array<float, 2>> feet_m = {},
                                     std::optional<float> heading_rad = {}) {
        const auto stand = layout(model);
        const auto spot = feet_m.value_or(stand.engineer_m);
        return EngineerGirl({spot[0], spot[1], groundHeight_m(model, propellerDiameter_m, spot[0], spot[1])},
                            heading_rad.value_or(stand.engineerHeading_rad));
    }

    inline EngineerGirl makeEngineer(float propellerDiameter_m) {
        return makeEngineer(EngineSceneModel::v8, propellerDiameter_m);
    }

    /*
        The flow obstacle behind the engine, on the side away from the engineer. By default it is a cutaway wing
        section: its span runs along +Y from near the crankshaft axis, its leading edge faces the propeller and it
        sits at a few degrees of incidence, so the smoke lines part over and under it. It can be swapped for other
        shapes, moved and turned; the CFD voxelises the same body the 3D view draws.
    */
    enum class FlowObstacleType { camberedWing, symmetricWing, flatPlate, cylinder, sphere, cube };
    constexpr int flowObstacleTypeCount = 6;

    inline const char* flowObstacleName(FlowObstacleType type) {
        switch (type) {
        case FlowObstacleType::camberedWing: return "CAMBERED WING";
        case FlowObstacleType::symmetricWing: return "SYMMETRIC WING";
        case FlowObstacleType::flatPlate: return "FLAT PLATE";
        case FlowObstacleType::cylinder: return "CYLINDER";
        case FlowObstacleType::sphere: return "SPHERE";
        case FlowObstacleType::cube: return "CUBE";
        }
        return "";
    }

    inline bool isWing(FlowObstacleType type) {
        return type == FlowObstacleType::camberedWing || type == FlowObstacleType::symmetricWing;
    }

    // Where the user put the obstacle: its type, a shift from its default place and turns about its centre -
    // yaw about the vertical, pitch raising its front (a wing's incidence) and roll about the flow direction.
    struct FlowObstaclePose {
        FlowObstacleType type = FlowObstacleType::camberedWing;
        std::array<float, 3> offset_m{};
        float yaw_rad = 0;
        float pitch_rad = 0;
        float roll_rad = 0;
    };

    struct FlowObstacle {
        using Vec3 = std::array<float, 3>;
        FlowObstacleType type;
        Vec3 centre_m;
        // Its frame: forward faces the propeller (along a wing's chord line, toward the leading edge), span runs
        // along its length and up is forward x span.
        Vec3 forward, span, up;
        float chord_m;      // along forward
        float span_m;       // along span
        float thickness_m;  // along up: plate and cube; the diameter of the cylinder and the sphere
        CFD_simulation::Airfoil airfoil;   // wings

        Vec3 at(float alongForward_m, float alongSpan_m, float alongUp_m) const {
            Vec3 p;
            for (int k = 0; k < 3; ++k) {
                p[k] = centre_m[k] + alongForward_m * forward[k] + alongSpan_m * span[k] + alongUp_m * up[k];
            }
            return p;
        }

        // A point of a wing x chords back from the leading edge and y chords above the chord line, at a fraction
        // of the span.
        Vec3 wingPoint(float x, float y, float spanFraction) const {
            return at(chord_m * (0.5f - x), span_m * (spanFraction - 0.5f), chord_m * y);
        }

        CFD_simulation::Obstacle airflowObstacle() const {
            using Obstacle = CFD_simulation::Obstacle;
            Obstacle obstacle;
            obstacle.switchable = true;
            obstacle.group = flowObstacleGroup;
            switch (type) {
            case FlowObstacleType::camberedWing:
            case FlowObstacleType::symmetricWing:
                obstacle.shape = Obstacle::Shape::wing;
                obstacle.a = wingPoint(0, 0, 0);
                obstacle.b = wingPoint(0, 0, 1);
                obstacle.chord_m = chord_m;
                obstacle.airfoil = airfoil;
                obstacle.forward = forward;
                break;
            case FlowObstacleType::cylinder:
            case FlowObstacleType::sphere: {
                obstacle.shape = Obstacle::Shape::capsule;
                obstacle.radius_m = 0.5f * thickness_m;
                const float half = type == FlowObstacleType::sphere ? 0 : std::max(0.5f * span_m - obstacle.radius_m, 0.0f);
                obstacle.a = at(0, -half, 0);
                obstacle.b = at(0, half, 0);
                break;
            }
            case FlowObstacleType::flatPlate:
            case FlowObstacleType::cube:
                obstacle.shape = Obstacle::Shape::orientedBox;
                obstacle.a = centre_m;
                obstacle.b = {0.5f * chord_m, 0.5f * span_m, 0.5f * thickness_m};
                obstacle.forward = forward;
                obstacle.side = span;
                break;
            }
            return obstacle;
        }
    };

    namespace detail {
        struct DefaultObstacle {
            float leadingEdgeX_m, z_m, root_m, span_m, chord_m;
        };

        inline DefaultObstacle defaultObstacle(EngineSceneModel model, float propellerDiameter_m) {
            const float radius = 0.5f * propellerDiameter_m;
            // Behind the aft end of the engine's airflow obstacles, well clear of its wake, so the smoke lines
            // settle before they reach it; a chord of at least seven CFD cells. It may reach past the engineer since
            // it spans the other side of the slipstream, and its post stays on the deck.
            float engineAftX_m, gap_m, chord_m;
            switch (model) {
            case EngineSceneModel::v12: engineAftX_m = -0.87f; gap_m = 1.0f; chord_m = 1.0f; break;
            case EngineSceneModel::singleTwoStroke: engineAftX_m = -0.30f; gap_m = 0.25f; chord_m = 0.32f; break;
            case EngineSceneModel::inlineFour: engineAftX_m = -.28f; gap_m = .65f; chord_m = .54f; break;
            case EngineSceneModel::inlineSix: engineAftX_m = -.47f; gap_m = .75f; chord_m = .65f; break;
            case EngineSceneModel::v8:
            default: engineAftX_m = -0.29f; gap_m = 0.75f; chord_m = 0.65f; break;
            }
            return {engineAftX_m - gap_m, 0.04f * chord_m, 0.1f * radius, std::max(0.9f * radius, 2 * chord_m), chord_m};
        }

        inline std::array<float, 3> rotateY(std::array<float, 3> v, float angle) {
            const float c = std::cos(angle), s = std::sin(angle);
            return {c * v[0] + s * v[2], v[1], -s * v[0] + c * v[2]};
        }

        inline std::array<float, 3> rotateX(std::array<float, 3> v, float angle) {
            const float c = std::cos(angle), s = std::sin(angle);
            return {v[0], c * v[1] - s * v[2], s * v[1] + c * v[2]};
        }

        inline std::array<float, 3> rotateZ(std::array<float, 3> v, float angle) {
            const float c = std::cos(angle), s = std::sin(angle);
            return {c * v[0] - s * v[1], s * v[0] + c * v[1], v[2]};
        }
    }

    // The wings and the plate meet the slipstream at a few degrees of incidence unless pitched.
    constexpr float defaultIncidence_rad = 0.10f;

    inline float baseIncidence_rad(FlowObstacleType type) {
        return type == FlowObstacleType::camberedWing || type == FlowObstacleType::symmetricWing
                       || type == FlowObstacleType::flatPlate
                   ? defaultIncidence_rad : 0.0f;
    }

    // The centre of the default wing's chord line at mid-span: every obstacle's default centre.
    inline std::array<float, 3> defaultObstacleCentre(EngineSceneModel model, float propellerDiameter_m) {
        const auto d = detail::defaultObstacle(model, propellerDiameter_m);
        return {d.leadingEdgeX_m - 0.5f * d.chord_m * std::cos(defaultIncidence_rad), d.root_m + 0.5f * d.span_m,
                d.z_m - 0.5f * d.chord_m * std::sin(defaultIncidence_rad)};
    }

    inline FlowObstacle flowObstacle(EngineSceneModel model, float propellerDiameter_m,
                                     const FlowObstaclePose& pose = {}) {
        const auto d = detail::defaultObstacle(model, propellerDiameter_m);
        const auto centre = defaultObstacleCentre(model, propellerDiameter_m);
        const auto turn = [&](std::array<float, 3> axis) {
            axis = detail::rotateY(axis, -(baseIncidence_rad(pose.type) + pose.pitch_rad));
            return detail::rotateZ(detail::rotateX(axis, pose.roll_rad), pose.yaw_rad);
        };
        FlowObstacle obstacle{pose.type,
                              {centre[0] + pose.offset_m[0], centre[1] + pose.offset_m[1], centre[2] + pose.offset_m[2]},
                              turn({1, 0, 0}), turn({0, 1, 0}), turn({0, 0, 1}), d.chord_m, d.span_m, 0, {}};
        switch (pose.type) {
        case FlowObstacleType::camberedWing: obstacle.airfoil = {0.04f, 0.4f, 0.15f}; break;
        case FlowObstacleType::symmetricWing: obstacle.airfoil = {0, 0.4f, 0.12f}; break;
        case FlowObstacleType::flatPlate: obstacle.thickness_m = 0.03f * d.chord_m; break;
        case FlowObstacleType::cylinder: obstacle.thickness_m = 0.45f * d.chord_m; break;
        case FlowObstacleType::sphere:
            obstacle.thickness_m = obstacle.span_m = obstacle.chord_m = d.chord_m;
            break;
        case FlowObstacleType::cube:
            obstacle.thickness_m = obstacle.span_m = obstacle.chord_m = 0.8f * d.chord_m;
            break;
        }
        return obstacle;
    }

    // Convert shared floor coordinates to offsets from this stand's default obstacle.
    // Vertical travel still respects the local airflow domain.
    inline std::array<std::array<float, 2>, 3> flowObstacleOffsetRange(EngineSceneModel model,
                                                                       float propellerDiameter_m) {
        const auto domain = airflowDomain(model, propellerDiameter_m);
        const auto centre = defaultObstacleCentre(model, propellerDiameter_m);
        const float margin = 0.5f * detail::defaultObstacle(model, propellerDiameter_m).chord_m;
        return {{{movementArea.x_m[0] - centre[0], movementArea.x_m[1] - centre[0]},
                 {movementArea.y_m[0] - centre[1], movementArea.y_m[1] - centre[1]},
                 {std::min(domain.min_m[2] + margin - centre[2], 0.f),
                  std::max(domain.max_m[2] - margin - centre[2], 0.f)}}};
    }

    // A rake of smoke nozzles upstream of the propeller, blowing aft through the disc toward the flow obstacle:
    // upright, moved from side to side, or turned through 90 degrees to lie level, moved up and down.
    struct SmokeRake {
        float x_m;
        std::array<float, 2> first_m, last_m;   // (y, z) of the nozzles at the ends
        int count;
        bool horizontal;

        std::array<float, 2> nozzle(int i) const {
            const float t = count > 1 ? float(i) / float(count - 1) : 0.5f;
            return {first_m[0] + (last_m[0] - first_m[0]) * t, first_m[1] + (last_m[1] - first_m[1]) * t};
        }
    };

    // A single workshop fixture. Only the conversion from floor height to
    // crankshaft coordinates changes when another engine is installed.
    constexpr float rakeRadius_m = .023f, rakeOverhang_m = .063f;
    constexpr float rakeTravel_m = movementArea.y_m[1];
    constexpr float rakeHomeX_m = 1.85f;
    constexpr float minSmokeNozzleSpacing = .25f, maxSmokeNozzleSpacing = 2.5f;
    constexpr float maxRakeHeight_m = 3.5f;

    inline float rakeHalfSpan_m(float spacing) {
        return .68f * std::clamp(spacing, minSmokeNozzleSpacing, maxSmokeNozzleSpacing);
    }

    inline float minRakeHeight_m(bool horizontal, float spacing) {
        return .12f + (horizontal ? 0.f : rakeHalfSpan_m(spacing));
    }

    inline SmokeRake smokeRake(EngineSceneModel model, float diameter, float height_m = 1.35f,
                               bool horizontal = false, float spacing = 1, std::array<float, 2> offset_m = {0, .52f}) {
        const auto [x, y] = clampToWorkshop({rakeHomeX_m + offset_m[0], offset_m[1]});
        const float half = rakeHalfSpan_m(spacing);
        const float z = floorHeight_m(model, diameter) +
                        std::clamp(height_m, minRakeHeight_m(horizontal, spacing), maxRakeHeight_m);
        if (!horizontal) return {x, {y, z - half}, {y, z + half}, 15, false};
        return {x, {y - half, z}, {y + half, z}, 15, true};
    }

    // Axisymmetric envelope of the rotating hub. Sockets are below the CFD cell scale.
    inline std::vector<CFD_simulation::Obstacle> spinnerObstacles(float hubX_m, float diameter_m,
                                                                  SpinnerShape shape, PropellerHub hub) {
        using Obstacle = CFD_simulation::Obstacle;
        std::vector<Obstacle> parts;
        const float tip = .5f * diameter_m;
        const float base = hubX_m + hub.halfWidth * tip;
        const float radius = hub.outerRadius(shape) * tip;
        const auto spinnerPart = [&](float from, float to, float r0, float r1) {
            Obstacle obstacle{Obstacle::Shape::cylinder, {from, 0, 0}, {to, 0, 0}, r0, true};
            obstacle.radiusB_m = r1;
            obstacle.margin_cells = .25f;
            obstacle.group = spinnerObstacleGroup;
            parts.push_back(obstacle);
        };
        spinnerPart(hubX_m - hub.rear * tip, base, radius, radius);
        if (shape == SpinnerShape::none) {
            // Resolve the mounting plate and exposed mechanism, not a phantom cone.
            const auto profile = hub.bareProfile();
            const float plate = base + profile.front().end * radius;
            spinnerPart(base, plate, radius, profile.front().radius * radius);
            spinnerPart(plate, base + profile.back().end * radius, profile[1].radius * radius,
                        profile.back().radius * radius);
            return parts;
        }
        const float cap = hub.integralWood ? .32f * radius : radius;
        const auto profile = spinnerProfile(shape);
        const float start = base + (hub.integralWood ? hub.bareProfile().front().end * radius : 0.f);
        if (hub.integralWood) spinnerPart(base, start, radius, hub.bareProfile().front().radius * radius);
        const float length = profile.aspect * cap;
        const float mid = start + .6f*length;
        spinnerPart(start, mid, cap, cap * profile.radius(.6f));
        spinnerPart(mid, start + length, cap * profile.radius(.6f), 0.f);
        return parts;
    }

    /*
        The air of the test stand. The engine's CFD body is its layout: every shell part, and the vessels hanging
        outside it (oil tank and cooler, carburettor, header tank, the electric devices) as engine block obstacles the air presses on.
        The radiators are porous cores the air flows through, losing pressure on the way. The spinner turns
        with the propeller but blocks the air like a part of the block.
    */
    template <class T>
    CFD_simulation::Settings airflowSettings(EngineSceneModel model, float propellerDiameter_m,
                                             const EngineerGirl& engineer, const EngineLayout<T>& engine,
                                             const FlowObstaclePose& obstaclePose = {},
                                             SpinnerShape shape = SpinnerShape::ogive,
                                             std::optional<float> hubX_m = {},
                                             PropellerHub hub = propellerHub(3, BladeType::standard, 1, BladeMaterial::aluminium, true)) {
        using Obstacle = CFD_simulation::Obstacle;
        using Vec3 = CFD_simulation::Vec3;
        const auto stand = layout(model);
        const float radius = 0.5f * propellerDiameter_m;
        const float deck = deckHeight_m(model, propellerDiameter_m);
        const auto domain = airflowDomain(model, propellerDiameter_m);
        CFD_simulation::Settings settings;
        settings.axialWind_m_s = workshop::Breeze::throughDoors;
        settings.domainMin_m = domain.min_m;
        settings.domainMax_m = domain.max_m;
        if (hubX_m) settings.domainMax_m[0] = std::max(domain.max_m[0], *hubX_m + 2.5f*radius);
        // The cells keep the size 100 000 of them had in the original, tighter box around the stand.
        const float coreHalfWidth = std::max(1.8f * radius, std::abs(stand.engineer_m[1]) + 0.5f);
        const float coreVolume = (stand.propellerHubX_m + 1.5f * radius - stand.domainAftX_m) * 2 * coreHalfWidth
                                 * (std::max(1.8f * radius, deck + 1.9f) - deck);
        const float volume = (settings.domainMax_m[0] - settings.domainMin_m[0])
                             * (settings.domainMax_m[1] - settings.domainMin_m[1])
                             * (settings.domainMax_m[2] - settings.domainMin_m[2]);
        settings.targetCellCount = std::min<std::size_t>(std::size_t(100000 * volume / coreVolume), 300000);
        settings.blockCentre_m = {};
        const auto vec = [](const LayoutPoint<T>& p) { return Vec3{float(p[0]), float(p[1]), float(p[2])}; };
        // A quarter cell of growth keeps parts thinner than a cell in the flow without fattening the block.
        constexpr float margin_cells = 0.25f;
        for (const auto& part : engine.shell) {
            Obstacle obstacle;
            obstacle.partOfEngineBlock = true;
            obstacle.margin_cells = margin_cells;
            obstacle.a = vec(part.a_m);
            obstacle.b = vec(part.b_m);
            if (part.shape == ShellShape::box) {
                const float roll = float(part.roll_rad);
                obstacle.shape = Obstacle::Shape::orientedBox;
                obstacle.forward = {1, 0, 0};
                obstacle.side = {0, std::cos(roll), -std::sin(roll)};
            } else {
                obstacle.shape = Obstacle::Shape::cylinder;
                obstacle.radius_m = float(part.radiusA_m);
                obstacle.radiusB_m = float(part.radiusB_m);
            }
            settings.obstacles.push_back(obstacle);
        }
        for (const auto& vessel : engine.vessels) {
            const bool outside = !shellContains(engine.shell, vessel.centre_m);
            if (vessel.role == VesselRole::radiator) {
                settings.radiators.push_back({vec(vessel.centre_m), vec(vessel.halfSize_m)});
            } else if (outside) {
                Obstacle obstacle{Obstacle::Shape::box, vec(vessel.centre_m), vec(vessel.halfSize_m), 0, true};
                obstacle.margin_cells = margin_cells;
                settings.obstacles.push_back(obstacle);
            }
        }
        for (const auto& device : engine.electricDevices) {
            if (!shellContains(engine.shell, device.centre_m)) {
                Obstacle obstacle{Obstacle::Shape::box, vec(device.centre_m), vec(device.halfSize_m), 0, true};
                obstacle.margin_cells = margin_cells;
                settings.obstacles.push_back(obstacle);
            }
        }
        // The CFD disc is centred at z=0. A raised output shaft lowers
        // the crank and its fittings, not the propeller or the workshop.
        if (engine.reductionGear && engine.reductionGear->pinionTeeth) {
            const float dz = float(engine.reductionGear->outputHeight_m());
            settings.blockCentre_m[2] -= dz;
            for (auto& o : settings.obstacles) {
                o.a[2] -= dz;
                if (o.shape == Obstacle::Shape::cylinder) o.b[2] -= dz;
            }
            for (auto& r : settings.radiators) r.centre_m[2] -= dz;
        }
        for (auto part : spinnerObstacles(hubX_m.value_or(stand.propellerHubX_m), propellerDiameter_m, shape, hub))
            settings.obstacles.push_back(part);
        for (auto part : engineer.airflowObstacles()) {
            part.group = engineerObstacleGroup;
            settings.obstacles.push_back(part);
        }
        settings.obstacles.push_back(flowObstacle(model, propellerDiameter_m, obstaclePose).airflowObstacle());
        return settings;
    }

}