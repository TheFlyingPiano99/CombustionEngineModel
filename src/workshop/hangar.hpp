#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <functional>
#include <optional>
#include <vector>
#include "airflow/CFD_simulation.hpp"
#include "workshop/breeze.hpp"
#include "workshop/test_stand.hpp"

namespace SimulatorSandbox {

/*
    The hangar around the test stand: an interwar seaplane works' dock, open at both ends so the slipstream
    leaves freely, big enough for a whole flying boat - corrugated iron walls on a timber frame under bowstring
    roof trusses, a slipway into the sea in front. Its moving things are simulated here, in the engine block
    frame (metres, x forward along the thrust, z up), so the 3D view and the tests share them:
    - a lamp on a long flex from the crane runway, a rigid pendulum the CFD's air blows about, its load summed
      over the flex's, the shade's and the bulb's elements;
    - the wall plates, each hung by its top edge and held by a nail that pulls out under a strong enough
      load, loaded element by element by the pressure across the wall in the hall's own coarse CFD, so in a
      strong slipstream the loose ones swing and open gaps;
    - cables from the engine lying across the floor, verlet ropes whose engine ends the shaking block drags.
*/
namespace hangar {
    using Vec3 = std::array<float, 3>;

    inline Vec3 add(Vec3 a, Vec3 b) { return {a[0] + b[0], a[1] + b[1], a[2] + b[2]}; }
    inline Vec3 sub(Vec3 a, Vec3 b) { return {a[0] - b[0], a[1] - b[1], a[2] - b[2]}; }
    inline Vec3 scale(Vec3 a, float s) { return {a[0] * s, a[1] * s, a[2] * s}; }
    inline float dot(Vec3 a, Vec3 b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
    inline float length(Vec3 a) { return std::sqrt(dot(a, a)); }

    constexpr float airDensity_kg_m3 = 1.2f;
    constexpr float gravity_m_s2 = 9.81f;

    struct Hall {
        float floor_m;          // the floor's height
        float aft_m, fore_m;    // the open ends along x
        float halfWidth_m;
        float eaves_m;          // the side walls' height above the floor, where the trusses' tie beams lie
        float ridge_m;          // the arched roof's crown above the floor
        float bay_m;            // between the roof trusses

        static constexpr float yardDrop_m=1.2f, rampHalfWidth_m=5.f;
        static constexpr float entryRun_m=14.f, slipRun_m=48.f;
        // The approach spans dry bank before the launching rails descend
        // into the channel. Distances are measured out from the front door.
        struct Slipway {
            float approach_m=0, grade=2.6f/16;
            bool operator==(const Slipway&) const = default;
        } slipway{};

        float yardHeight_m() const { return floor_m-yardDrop_m; }
        // The open leaves hang outside the end walls. Their lower edges
        // must agree for rendering and collisions over a descending bank.
        struct DoorLeaf { Vec3 centre,half; };
        DoorLeaf doorLeaf(float end,float side,int leaf) const {
            const float x=end>0 ? fore_m : aft_m;
            return {{x+end*(.5f+.14f*leaf),side*(halfWidth_m+3.95f+.15f*leaf),floor_m+.5f*eaves_m},
                    {.05f,3.5f,.5f*eaves_m-.05f}};
        }
        bool inside(float x,float y) const {
            return x>=aft_m && x<=fore_m && std::abs(y)<=halfWidth_m;
        }
        bool rampFootprint(float x,float y,float margin=0) const {
            return std::abs(y)<=rampHalfWidth_m+margin &&
                ((x>=aft_m-entryRun_m-margin && x<=aft_m+margin) ||
                 (x>=fore_m-margin && x<=fore_m+slipRun_m+margin));
        }
        float slipHeight_m(float run) const {
            if(slipway.approach_m>0) {
                const float end=yardHeight_m()+.06f;
                if(run<=slipway.approach_m) return std::lerp(floor_m,end,run/slipway.approach_m);
                return end-slipway.grade*(run-slipway.approach_m);
            }
            return floor_m-slipway.grade*run;
        }
        std::optional<float> rampHeight_m(float x,float y) const {
            if(!rampFootprint(x,y)) return {};
            if(x<=aft_m) return std::lerp(floor_m,yardHeight_m(),(aft_m-x)/entryRun_m);
            return slipHeight_m(x-fore_m);
        }

        // The roof's height above the floor across the hall: a segmental arch through the eaves and the ridge.
        float roofHeight_m(float y) const {
            const float rise = ridge_m - eaves_m;
            const float radius = (halfWidth_m * halfWidth_m + rise * rise) / (2 * rise);
            const float clamped = std::clamp(y, -halfWidth_m, halfWidth_m);
            return eaves_m + std::sqrt(radius * radius - clamped * clamped) - (radius - rise);
        }
    };

    // Three longitudinal rows of round piles, tied by a transverse cap
    // under each four-metre bay of the slipway. Lengths include embedment.
    struct Footings {
        static constexpr float spacing=4.f, capDrop=.32f, radius=.16f;
        static constexpr std::array<float,3> rows{-4.4f,0.f,4.4f};
        static constexpr int bays=int(Hall::slipRun_m/spacing);
        static constexpr float run(int bay) { return spacing*(bay+.5f); }
        float foundationDepth=1.6f;
        std::array<std::array<float,rows.size()>,bays> lengths{};
        bool operator==(const Footings&) const = default;
    };

    // The same hall for every engine, its floor under the stand's deck.
    inline Hall hall(SceneModel model, float propellerDiameter_m) {
        return {test_stand::floorHeight_m(model, propellerDiameter_m), -26, 16, 15, 8, 13, 6};
    }

    // The floor under a point: the stand's deck where it lies, else the hall's floor.
    inline float groundHeight_m(SceneModel model, float propellerDiameter_m, float x, float y) {
        return test_stand::groundHeight_m(model, propellerDiameter_m, x, y);
    }

    inline Vec3 cross(Vec3 a, Vec3 b) {
        return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]};
    }
    inline Vec3 normalised(Vec3 a) { return scale(a, 1 / std::max(length(a), 1e-9f)); }

    // ---------------------------------------------------------------------------------------------------------
    /*
        The hanging lamp: an enamel shade and a bulb on the end of a flex, swinging as a rigid pendulum about its
        hook. The air's load on it is summed element by element (blade element style): the flex in short
        segments with cross-flow drag, the conical shade as panels each pushed along its normal by the air
        crossing it (the leeward ones partly sheltered by the windward ones), and the bulb inside it.
    */
    class Lamp {
    public:
        static constexpr float mass_kg = 0.75f;          // the shade, the brass holder and the bulb
        static constexpr float flexMass_kg_m = 0.04f;
        static constexpr float flexDiameter_m = 0.008f;
        static constexpr float flexDrag = 1.1f;          // a cylinder across the flow
        static constexpr float shadeDrag = 2.0f;         // a concave shell panel, square to the flow
        static constexpr float shelteredShare = 0.6f;    // of a leeward panel's load
        static constexpr float bulbDrag = 0.47f;
        static constexpr float damping_1_s = 0.03f;      // the flex's and its hook's friction
        // Along the axis from the bulb: the shade's crown above it, its rim below; their radii.
        static constexpr float shadeTop_m = 0.13f, shadeRim_m = 0.05f;
        static constexpr float shadeTopRadius_m = 0.03f, shadeRimRadius_m = 0.22f;
        static constexpr int flexSegments = 6, shadePanels = 8;
        static constexpr int elementCount = flexSegments + shadePanels + 1;

        void reset(Vec3 anchor_m, float length_m) {
            anchor = anchor_m;
            cable_m = std::max(length_m, 0.4f);
            axis = {0, 0, -1};
            omega = {};
        }

        // The air's velocity at every element's place (flex segments, shade panels, bulb), for step.
        std::array<Vec3, elementCount> elementPositions() const {
            std::array<Vec3, elementCount> p{};
            for (int i = 0; i < elementCount; ++i) {
                p[std::size_t(i)] = element(i).position;
            }
            return p;
        }

        // Moves on by dt in the air whose velocity air gives (sampled once, at the elements' places).
        void step(float dt, const std::function<Vec3(Vec3)>& air, float density = airDensity_kg_m3) {
            std::array<Vec3, elementCount> wind{};
            if (air) {
                for (int i = 0; i < elementCount; ++i) {
                    wind[std::size_t(i)] = air(element(i).position);
                }
            }
            const float lamp = cable_m - 0.03f;
            const float inertia = mass_kg * lamp * lamp + flexMass_kg_m * cable_m * cable_m * cable_m / 3
                                  + 0.5f * mass_kg * 0.12f * 0.12f;
            const int substeps = std::max(1, int(std::ceil(dt / 0.002f)));
            const float h = dt / float(substeps);
            for (int k = 0; k < substeps; ++k) {
                Vec3 torque = cross(scale(axis, mass_kg * lamp + 0.5f * flexMass_kg_m * cable_m * cable_m),
                                    {0, 0, -gravity_m_s2});
                for (int i = 0; i < elementCount; ++i) {
                    const auto e = element(i);
                    const Vec3 arm = sub(e.position, anchor);
                    const Vec3 relative = sub(wind[std::size_t(i)], cross(omega, arm));
                    torque = add(torque, cross(arm, load(e, relative, density)));
                }
                torque = sub(torque, scale(axis, dot(torque, axis)));
                omega = add(omega, scale(torque, h / inertia));
                omega = scale(omega, 1 - std::min(damping_1_s * h, 1.0f));
                omega = sub(omega, scale(axis, dot(omega, axis)));
                axis = normalised(add(axis, scale(cross(omega, axis), h)));
            }
        }

        Vec3 getAnchor_m() const { return anchor; }
        Vec3 getBulb_m() const { return add(anchor, scale(axis, cable_m)); }
        Vec3 getVelocity_m_s() const { return cross(omega, scale(axis, cable_m)); }
        float getCableLength_m() const { return cable_m; }
        // Down the flex, the way the shade faces.
        Vec3 getAxis() const { return axis; }
        // How far the flex leans from the vertical.
        float getSwing_rad() const { return std::acos(std::clamp(-axis[2], -1.0f, 1.0f)); }

    private:
        enum class Kind { flex, panel, bulb };
        struct Element {
            Kind kind;
            Vec3 position;
            Vec3 normal;      // a panel's, out of the shade
            float area_m2;
        };

        Element element(int i) const {
            const float top = cable_m - shadeTop_m;
            if (i < flexSegments) {
                const float segment = (top - 0.05f) / flexSegments;
                return {Kind::flex, add(anchor, scale(axis, 0.05f + (float(i) + 0.5f) * segment)), {},
                        flexDiameter_m * segment};
            }
            if (i < flexSegments + shadePanels) {
                const Vec3 e1 = normalised(std::abs(axis[0]) < 0.9f ? cross(axis, {1, 0, 0}) : cross(axis, {0, 1, 0}));
                const Vec3 e2 = cross(axis, e1);
                const float angle = 6.2831853f * float(i - flexSegments) / shadePanels;
                const Vec3 radial = add(scale(e1, std::cos(angle)), scale(e2, std::sin(angle)));
                const float depth = shadeTop_m + shadeRim_m;
                const float flare = shadeRimRadius_m - shadeTopRadius_m;
                const float slant = std::hypot(depth, flare);
                const float meanRadius = 0.5f * (shadeTopRadius_m + shadeRimRadius_m);
                const Vec3 centre = add(add(anchor, scale(axis, top + 0.5f * depth)), scale(radial, meanRadius));
                const Vec3 normal = sub(scale(radial, depth / slant), scale(axis, flare / slant));
                return {Kind::panel, centre, normal, 6.2831853f * meanRadius * slant / shadePanels};
            }
            constexpr float bulbRadius = 0.045f;
            return {Kind::bulb, add(anchor, scale(axis, cable_m + 0.01f)), {}, 3.1415927f * bulbRadius * bulbRadius};
        }

        Vec3 load(const Element& e, Vec3 relative, float density) const {
            const float q = 0.5f * density * e.area_m2;
            if (e.kind == Kind::flex) {
                const Vec3 across = sub(relative, scale(axis, dot(relative, axis)));
                return scale(across, q * flexDrag * length(across));
            }
            if (e.kind == Kind::panel) {
                const float normal = dot(relative, e.normal);
                // Air flowing in against its outside (normal < 0) meets it square; the leeward panels lie in the
                // windward ones' wake.
                const float share = normal < 0 ? 1.0f : shelteredShare;
                return scale(e.normal, q * shadeDrag * share * normal * std::abs(normal));
            }
            return scale(relative, q * bulbDrag * 0.5f * length(relative));
        }

        Vec3 anchor{};
        Vec3 axis{0, 0, -1};
        Vec3 omega{};
        float cable_m = 1;
    };

    // ---------------------------------------------------------------------------------------------------------
    /*
        A corrugated iron wall plate hung by its top edge on the girt, its bottom held by a nail that gives way.
        The air loads it element by element: each element feels the hall CFD's pressure difference across the
        wall at its place and drags on the air crossing it as it swings.
    */
    struct WallPlate {
        Vec3 hinge_m{};         // the middle of its top edge
        Vec3 along{};           // the hinge's axis
        Vec3 inward{};          // the wall's normal into the hall
        float width_m = 2;
        float height_m = 2.7f;
        float angle_rad = 0;    // its bottom edge swung into the hall (+) or out (-)
        float rate_rad_s = 0;
        float holdScale = 1;    // how firmly its nail is driven: the loose plates go first
        float gustLag_s = 0;    // response time of this sheet and its fasteners
        float gustTorque_Nm = 0;

        static constexpr float massPerArea_kg_m2 = 3.9f;   // 0.5 mm corrugated iron
        static constexpr float dragCoefficient = 1.2f;     // a flat plate square to the flow
        static constexpr float nailStiffness_Nm_rad = 12000;
        static constexpr float nailHold_Nm_per_m2 = 60;    // the torque a firm nail holds, per square metre of plate
        static constexpr float maxSwing_rad = 0.5f;        // where it strikes the girt or the plate beside it
        static constexpr int elementsAcross = 2, elementsDown = 3;
        static constexpr int elementCount = elementsAcross * elementsDown;

        // The air at an element: the pressure outside the wall less that inside (pushing it in) - the air's
        // stagnation against the wall is in it - and the air's velocity beside it.
        struct ElementAir {
            float inwardPressure_Pa = 0;
            Vec3 air_m_s{};
        };
        using Air = std::array<ElementAir, elementCount>;

        static Air uniform(float inwardPressure_Pa) {
            Air air{};
            for (auto& e : air) {
                e.inwardPressure_Pa = inwardPressure_Pa;
            }
            return air;
        }

        // Its normal into the hall as it swings.
        Vec3 normal() const { return add(scale(inward, std::cos(angle_rad)), {0, 0, std::sin(angle_rad)}); }

        // A point on it: across from -0.5 to 0.5 of its width, down from its top edge (metres).
        Vec3 point_m(float across, float down_m) const {
            return add(add(hinge_m, scale(along, across * width_m)),
                       add(scale(inward, down_m * std::sin(angle_rad)), {0, 0, -down_m * std::cos(angle_rad)}));
        }

        // Element e's centre on the plate (its row from the top: e / elementsAcross).
        Vec3 elementCentre_m(int e) const {
            const float across = (float(e % elementsAcross) + 0.5f) / elementsAcross - 0.5f;
            const float down = (float(e / elementsAcross) + 0.5f) / elementsDown * height_m;
            return point_m(across, down);
        }

        Vec3 centre_m() const { return point_m(0, 0.5f * height_m); }

        float mass_kg() const { return massPerArea_kg_m2 * width_m * height_m; }

        /*
            Moves on by dt in the air at its elements: their normal loads turn it about the hinge, its weight
            swings it back below it, and the nail holds it until the torque on it passes the nail's hold - beyond
            that the plate swings loose and only the girt stops it.
        */
        void step(float dt, const Air& air, float density = airDensity_kg_m3) {
            const float area = width_m * height_m;
            const float elementArea = area / elementCount;
            const float arm = 0.5f * height_m;
            const float inertia = mass_kg() * height_m * height_m / 3;
            const float weight = mass_kg() * gravity_m_s2 * arm;
            const float hold = nailHold_Nm_per_m2 * holdScale * area;
            // Lightly damped: a loose plate rattles.
            const float damping = 0.3f * inertia * std::sqrt(weight / inertia);
            // Shut, the wall's air cannot cross it; swung open, the air beside it flows through the gap and
            // drags on it.
            const Vec3 n = normal();
            const float open = std::min(std::abs(angle_rad) / maxSwing_rad, 1.0f);
            std::array<float, elementCount> airNormal{};
            float pressureTorque = 0;
            for (int e = 0; e < elementCount; ++e) {
                const auto& element = air[std::size_t(e)];
                const float down = (float(e / elementsAcross) + 0.5f) / elementsDown * height_m;
                pressureTorque += element.inwardPressure_Pa * elementArea * down;
                airNormal[std::size_t(e)] = open * dot(element.air_m_s, n);
            }
            const int substeps = std::max(1, int(std::ceil(dt / 0.001f)));
            const float h = dt / float(substeps);
            const float gustResponse = gustLag_s > 0 ? -std::expm1(-h / gustLag_s) : 1.0f;
            for (int i = 0; i < substeps; ++i) {
                gustTorque_Nm = std::lerp(gustTorque_Nm, pressureTorque, gustResponse);
                float load = gustTorque_Nm;
                for (int e = 0; e < elementCount; ++e) {
                    const float down = (float(e / elementsAcross) + 0.5f) / elementsDown * height_m;
                    const float relative = airNormal[std::size_t(e)] - rate_rad_s * down;
                    const float force = elementArea * 0.5f * density * dragCoefficient
                                      * relative * std::abs(relative);
                    load += force * down;
                }
                const float nail = std::clamp(nailStiffness_Nm_rad * angle_rad, -hold, hold);
                const float torque = load - weight * std::sin(angle_rad) - nail - damping * rate_rad_s;
                rate_rad_s += torque / inertia * h;
                angle_rad += rate_rad_s * h;
                if (std::abs(angle_rad) > maxSwing_rad) {
                    angle_rad = std::copysign(maxSwing_rad, angle_rad);
                    rate_rad_s *= -0.3f;
                }
            }
        }
    };

    // The hall's wall plates: three rows along each side wall, and the gables above the open ends.
    inline std::vector<WallPlate> wallPlates(const Hall& hall) {
        std::vector<WallPlate> plates;
        std::uint32_t seed = 977;
        const auto add = [&](WallPlate plate) {
            // Most nails are driven home; a few plates hang on a loose one.
            seed = seed * 69069u + 1u;
            const float u = float(seed >> 8) / float(1u << 24);
            plate.holdScale = 0.35f + 1.25f * (1 - u * u * u);
            // An odd stride permutes the slots, giving adjacent sheets distinct, non-sequential response times.
            const auto slot = (977u + 40503u * std::uint32_t(plates.size())) & 0xffffu;
            plate.gustLag_s = 0.025f + 0.20f * (float(slot) / 65536.0f);
            plates.push_back(plate);
        };
        const int columns = int(std::round((hall.fore_m - hall.aft_m) / 2.1f));
        const float width = (hall.fore_m - hall.aft_m) / float(columns);
        constexpr int rows = 3;
        const float height = hall.eaves_m / rows;
        for (const float side : {-1.0f, 1.0f}) {
            for (int row = 0; row < rows; ++row) {
                for (int column = 0; column < columns; ++column) {
                    WallPlate plate;
                    plate.hinge_m = {hall.aft_m + (float(column) + 0.5f) * width, side * hall.halfWidth_m,
                                     hall.floor_m + float(row + 1) * height};
                    plate.along = {1, 0, 0};
                    plate.inward = {0, -side, 0};
                    plate.width_m = width * 1.01f;
                    plate.height_m = height * 1.02f;
                    add(plate);
                }
            }
        }
        // The gables over the open ends, from the door header up under the arch.
        const int gableColumns = int(std::round(2 * hall.halfWidth_m / 2.5f));
        const float gableWidth = 2 * hall.halfWidth_m / float(gableColumns);
        for (const float end : {-1.0f, 1.0f}) {
            for (int column = 0; column < gableColumns; ++column) {
                const float y0 = -hall.halfWidth_m + float(column) * gableWidth;
                const float y = y0 + 0.5f * gableWidth;
                const float top = std::min(hall.roofHeight_m(y0), hall.roofHeight_m(y0 + gableWidth));
                if (top - hall.eaves_m < 0.3f) {
                    continue;
                }
                WallPlate plate;
                plate.hinge_m = {end > 0 ? hall.fore_m : hall.aft_m, y, hall.floor_m + top};
                plate.along = {0, 1, 0};
                plate.inward = {-end, 0, 0};
                plate.width_m = gableWidth * 1.01f;
                plate.height_m = top - hall.eaves_m;
                add(plate);
            }
        }
        return plates;
    }

    /*
        The hall's own coarse airflow: the stand's fine CFD covers only the air around the engine, so a second
        solver, driven by the same propeller loads, takes in the whole hall and the open air around it - its
        clad side walls, its arched roof and its gables as thin solid sheets, its ends open below the door
        headers. The walls' pressure differences and the lamp's flex come from it.
    */
    inline CFD_simulation::Settings hallAirflowSettings(const Hall& hall, std::size_t cells = 48'000) {
        CFD_simulation::Settings s;
        constexpr float beyondEnds = 6, beyondSides = 2.5f, aboveRoof = 2.5f;
        s.domainMin_m = {hall.aft_m - beyondEnds, -hall.halfWidth_m - beyondSides, hall.floor_m};
        s.domainMax_m = {hall.fore_m + beyondEnds, hall.halfWidth_m + beyondSides, hall.floor_m + hall.ridge_m + aboveRoof};
        s.axialWind_m_s = workshop::Breeze::throughDoors;
        s.targetCellCount = cells;
        s.groundAtDomainFloor = true;
        s.maxStep_s = 1.0f / 20;
        s.pressureIterations = 30;
        s.maxLag_s = 0.3;
        s.publishesDiscFlow = false;
        s.maxLanes = 2;
        s.vorticityConfinement_per_s = 1.0f;
        constexpr float sheet = 0.05f;
        const float halfLength = 0.5f * (hall.fore_m - hall.aft_m);
        const float midX = 0.5f * (hall.aft_m + hall.fore_m);
        const auto sheetBox = [&](Vec3 centre, Vec3 forward, Vec3 side, Vec3 half) {
            CFD_simulation::Obstacle o;
            o.shape = CFD_simulation::Obstacle::Shape::orientedBox;
            o.a = centre;
            o.b = half;
            o.forward = forward;
            o.side = side;
            s.obstacles.push_back(o);
        };
        for (const float side : {-1.0f, 1.0f}) {
            sheetBox({midX, side * hall.halfWidth_m, hall.floor_m + 0.5f * hall.eaves_m}, {1, 0, 0}, {0, 1, 0},
                     {halfLength, sheet, 0.5f * hall.eaves_m});
        }
        constexpr int roofSegments = 14;
        const float segment = 2 * hall.halfWidth_m / roofSegments;
        for (int i = 0; i < roofSegments; ++i) {
            const float y0 = -hall.halfWidth_m + float(i) * segment, y1 = y0 + segment;
            const Vec3 a{midX, y0, hall.floor_m + hall.roofHeight_m(y0)};
            const Vec3 b{midX, y1, hall.floor_m + hall.roofHeight_m(y1)};
            const Vec3 tangent = normalised(sub(b, a));
            sheetBox(scale(add(a, b), 0.5f), {1, 0, 0}, tangent, {halfLength, 0.5f * length(sub(b, a)) + 0.1f, sheet});
        }
        for (const float x : {hall.aft_m, hall.fore_m}) {
            for (int i = 0; i < roofSegments; ++i) {
                const float y0 = -hall.halfWidth_m + float(i) * segment, y1 = y0 + segment;
                const float top = std::max(hall.roofHeight_m(y0), hall.roofHeight_m(y1));
                sheetBox({x, 0.5f * (y0 + y1), hall.floor_m + 0.5f * (hall.eaves_m + top)}, {0, 1, 0}, {0, 0, 1},
                         {0.5f * segment, 0.5f * (top - hall.eaves_m), sheet});
            }
        }
        return s;
    }

    /*
        The air at a point for the hangar's moving things: the stand's fine field inside its domain, blending
        over a couple of its cells at its open faces into the hall's coarse one, which holds the rest.
    */
    struct AirSampler {
        const AirflowField* stand = nullptr;
        const AirflowField* hall = nullptr;

        Vec3 velocity(Vec3 p) const {
            const bool haveStand = stand && !stand->empty();
            const bool haveHall = hall && !hall->empty();
            if (!haveHall) {
                return haveStand ? stand->sampleVelocity(p) : Vec3{};
            }
            if (!haveStand) {
                return hall->sampleVelocity(p);
            }
            const int n[3] = {stand->nx, stand->ny, stand->nz};
            float inside = 1e30f;
            for (int a = 0; a < 3; ++a) {
                const float low = stand->origin_m[a], high = low + float(n[a]) * stand->cell_m;
                // The stand's floor is the hall's: only its open faces hand over.
                if (a != 2) {
                    inside = std::min(inside, p[a] - low);
                }
                inside = std::min(inside, high - p[a]);
            }
            // Give both ends of the overlap zero blend slope. Tracers can then
            // cross the grid edge without a kink in position or velocity.
            const float t = std::clamp(inside / (2 * stand->cell_m) - 0.5f, 0.0f, 1.0f);
            const float w = t * t * (3 - 2 * t);
            if (w <= 0) {
                return hall->sampleVelocity(p);
            }
            const Vec3 fine = stand->sampleVelocity(p);
            return w >= 1 ? fine : add(scale(fine, w), scale(hall->sampleVelocity(p), 1 - w));
        }

        // Midpoint integration for passive tracers. Re-evaluate the step
        // length as the flow accelerates. Bound the work on a slow frame
        // without dropping a particle solely because the air moves quickly.
        template<class Open>
        bool advect(Vec3& p, float seconds, float& speed_m_s, const Open& open) const {
            if (!stand && !hall) return false;
            auto v = velocity(p);
            speed_m_s = length(v);
            const float step_m = .5f * (stand ? stand : hall)->cell_m;
            for (int remaining = 32; seconds > 0 && remaining > 0; --remaining) {
                const float h = std::clamp(step_m / std::max(.01f, speed_m_s), seconds / remaining, seconds);
                const auto half = add(p, scale(v, .5f * h));
                p = add(p, scale(velocity(half), h));
                if (!open(p)) return false;
                v = velocity(p);
                speed_m_s = length(v);
                seconds -= h;
            }
            return true;
        }
    };

    // The hall's air at a wall plate's elements, just outside and just inside the wall.
    inline WallPlate::Air plateAir(const WallPlate& plate, const AirflowField& hall) {
        WallPlate::Air air{};
        if (hall.empty()) {
            return air;
        }
        const float reach = 1.2f * hall.cell_m;
        WallPlate rest = plate;
        rest.angle_rad = 0;
        for (int e = 0; e < WallPlate::elementCount; ++e) {
            const Vec3 c = rest.elementCentre_m(e);
            const Vec3 outside = sub(c, scale(plate.inward, reach));
            const Vec3 inside = add(c, scale(plate.inward, reach));
            air[std::size_t(e)].inwardPressure_Pa = hall.samplePressure(outside) - hall.samplePressure(inside);
            air[std::size_t(e)].air_m_s = hall.sampleVelocity(inside);
        }
        return air;
    }
    // ---------------------------------------------------------------------------------------------------------
    // A cable as a verlet rope: its nodes fall, lie on the floor with friction, and keep their spacing; its
    // ends are pinned to the engine and to where it is led away.
    class Rope {
    public:
        void reset(Vec3 engineEnd_m, Vec3 farEnd_m, float length_m, const std::function<float(float, float)>& ground,
                   float radius_m) {
            radius = radius_m;
            constexpr int count = 44;
            segment_m = length_m / float(count - 1);
            nodes.assign(count, {});
            // Hanging straight down from the engine, then laid along the floor to the far end.
            const float drop = std::max(engineEnd_m[2] - ground(engineEnd_m[0], engineEnd_m[1]) - radius, 0.0f);
            for (int i = 0; i < count; ++i) {
                const float s = segment_m * float(i);
                Vec3 p;
                if (s <= drop) {
                    p = sub(engineEnd_m, {0, 0, s});
                } else {
                    const float t = std::min((s - drop) / std::max(length_m - drop, 1e-3f), 1.0f);
                    p = add(scale(engineEnd_m, 1 - t), scale(farEnd_m, t));
                    p[2] = ground(p[0], p[1]) + radius;
                }
                nodes[std::size_t(i)] = p;
            }
            nodes.front() = engineEnd_m;
            nodes.back() = farEnd_m;
            previous = nodes;
        }

        /*
            Moves on by dt with its ends at engineEnd_m and farEnd_m. ground gives the floor's height under a
            point; air (optional) the air's velocity there, which drags the hanging part a little.
        */
        void step(float dt, Vec3 engineEnd_m, Vec3 farEnd_m, const std::function<float(float, float)>& ground,
                  const std::function<Vec3(Vec3)>& air = {}, float density = airDensity_kg_m3) {
            if (nodes.size() < 2 || !(dt > 0)) {
                return;
            }
            const int substeps = std::clamp(int(std::ceil(dt / (1.0f / 240))), 1, 12);
            const float h = dt / float(substeps);
            const Vec3 startFrom = nodes.front(), endFrom = nodes.back();
            for (int k = 1; k <= substeps; ++k) {
                const float f = float(k) / float(substeps);
                const Vec3 start = add(scale(startFrom, 1 - f), scale(engineEnd_m, f));
                const Vec3 end = add(scale(endFrom, 1 - f), scale(farEnd_m, f));
                velocities.resize(nodes.size());
                for (std::size_t i = 0; i < nodes.size(); ++i) {
                    velocities[i] = scale(sub(nodes[i], previous[i]), 1 / h);
                }
                // A heavy rubber cable's own drag per unit mass, across it, in its relative wind.
                const float massPerLength = 0.5f * (radius / 0.012f) * (radius / 0.012f);
                const float dragPerMass = 0.5f * density * 1.1f * 2 * radius / massPerLength;
                for (std::size_t i = 1; i + 1 < nodes.size(); ++i) {
                    // Its sheath's internal friction evens out its nodes' speeds, and the air and the floor's
                    // dust damp it, so a sudden pull does not whip it about.
                    Vec3 velocity = add(velocities[i],
                                        scale(sub(scale(add(velocities[i - 1], velocities[i + 1]), 0.5f), velocities[i]),
                                              0.25f));
                    velocity = scale(velocity, 1 - std::min(2.5f * h, 1.0f));
                    const float speed = length(velocity);
                    if (speed > maxSpeed_m_s) {
                        velocity = scale(velocity, maxSpeed_m_s / speed);
                    }
                    Vec3 acceleration{0, 0, -gravity_m_s2};
                    if (air) {
                        const Vec3 tangent = normalised(sub(nodes[i + 1], nodes[i - 1]));
                        Vec3 relative = sub(air(nodes[i]), velocity);
                        relative = sub(relative, scale(tangent, dot(relative, tangent)));
                        acceleration = add(acceleration, scale(relative, dragPerMass * length(relative)));
                    }
                    previous[i] = nodes[i];
                    nodes[i] = add(nodes[i], add(scale(velocity, h), scale(acceleration, h * h)));
                }
                nodes.front() = previous.front() = start;
                nodes.back() = previous.back() = end;
                for (int iteration = 0; iteration < 24; ++iteration) {
                    for (std::size_t i = 0; i + 1 < nodes.size(); ++i) {
                        const Vec3 d = sub(nodes[i + 1], nodes[i]);
                        const float reach = std::max(length(d), 1e-6f);
                        const Vec3 correction = scale(d, (reach - segment_m) / reach);
                        const bool pinnedA = i == 0, pinnedB = i + 2 == nodes.size();
                        if (pinnedA && !pinnedB) {
                            nodes[i + 1] = sub(nodes[i + 1], correction);
                        } else if (pinnedB && !pinnedA) {
                            nodes[i] = add(nodes[i], correction);
                        } else if (!pinnedA && !pinnedB) {
                            nodes[i] = add(nodes[i], scale(correction, 0.5f));
                            nodes[i + 1] = sub(nodes[i + 1], scale(correction, 0.5f));
                        }
                    }
                    for (std::size_t i = 1; i + 1 < nodes.size(); ++i) {
                        const float floor = ground(nodes[i][0], nodes[i][1]) + radius;
                        if (nodes[i][2] < floor) {
                            nodes[i][2] = floor;
                        }
                    }
                }
                // Lying on the floor, a cable slides only reluctantly.
                for (std::size_t i = 1; i + 1 < nodes.size(); ++i) {
                    const float floor = ground(nodes[i][0], nodes[i][1]) + radius;
                    if (nodes[i][2] <= floor + 0.002f) {
                        previous[i][0] += 0.5f * (nodes[i][0] - previous[i][0]);
                        previous[i][1] += 0.5f * (nodes[i][1] - previous[i][1]);
                        previous[i][2] = nodes[i][2];
                    }
                }
            }
        }

        const std::vector<Vec3>& getNodes() const { return nodes; }
        float getRestLength_m() const { return segment_m * float(nodes.size() > 0 ? nodes.size() - 1 : 0); }
        float getLength_m() const {
            float total = 0;
            for (std::size_t i = 1; i < nodes.size(); ++i) {
                total += length(sub(nodes[i], nodes[i - 1]));
            }
            return total;
        }
        float getRadius_m() const { return radius; }

    private:
        static constexpr float maxSpeed_m_s = 8;
        std::vector<Vec3> nodes, previous, velocities;
        float segment_m = 0.1f;
        float radius = 0.01f;
    };
}

} // namespace SimulatorSandbox
