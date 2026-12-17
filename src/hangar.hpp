#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <functional>
#include <vector>
#include "CFD_simulation.hpp"
#include "test_stand.hpp"

/*
    The hangar around the test stand: an interwar seaplane works' dock, open at both ends so the slipstream
    leaves freely, big enough for a whole flying boat - corrugated iron walls on a timber frame under bowstring
    roof trusses, a slipway into the sea in front. Its moving things are simulated here, in the engine block
    frame (metres, x forward along the thrust, z up), so the 3D view and the tests share them:
    - a lamp on a long cable from the crane runway, a damped spherical pendulum the CFD's air blows about;
    - the wall plates, each hung by its top edge and held by a nail that pulls out under a strong enough
      load, buffeted by the airflow so they swing and open gaps in a strong wind;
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

        // The roof's height above the floor across the hall: a segmental arch through the eaves and the ridge.
        float roofHeight_m(float y) const {
            const float rise = ridge_m - eaves_m;
            const float radius = (halfWidth_m * halfWidth_m + rise * rise) / (2 * rise);
            const float clamped = std::clamp(y, -halfWidth_m, halfWidth_m);
            return eaves_m + std::sqrt(radius * radius - clamped * clamped) - (radius - rise);
        }
    };

    // The same hall for every engine, its floor under the stand's deck.
    inline Hall hall(EngineSceneModel model, float propellerDiameter_m) {
        const float deck = test_stand::deckHeight_m(model, propellerDiameter_m);
        return {deck - 0.16f / test_stand::unitsPerMeter, -26, 16, 15, 8, 13, 6};
    }

    // The floor under a point: the stand's deck where it lies, else the hall's floor.
    inline float groundHeight_m(EngineSceneModel model, float propellerDiameter_m, float x, float y) {
        const auto stand = test_stand::layout(model);
        if (x >= stand.deckX_m[0] && x <= stand.deckX_m[1] && std::abs(y) <= stand.deckHalfWidth_m) {
            return test_stand::deckHeight_m(model, propellerDiameter_m);
        }
        return hall(model, propellerDiameter_m).floor_m;
    }

    // ---------------------------------------------------------------------------------------------------------
    // The hanging lamp: an enamel shade and a bulb on the end of a cable.
    class Lamp {
    public:
        static constexpr float mass_kg = 1.6f;
        static constexpr float dragArea_m2 = 0.13f;     // drag coefficient times the shade's frontal area
        static constexpr float damping_1_s = 0.03f;     // the cable's and its hook's friction

        void reset(Vec3 anchor_m, float length_m) {
            anchor = anchor_m;
            cable_m = std::max(length_m, 0.2f);
            bulb = sub(anchor, {0, 0, cable_m});
            velocity = {};
        }

        // Moves on by dt in the air blowing past the shade (its velocity at the bulb).
        void step(float dt, Vec3 air_m_s) {
            const int substeps = std::max(1, int(std::ceil(dt / 0.002f)));
            const float h = dt / float(substeps);
            for (int i = 0; i < substeps; ++i) {
                const Vec3 relative = sub(air_m_s, velocity);
                const Vec3 drag = scale(relative, 0.5f * airDensity_kg_m3 * dragArea_m2 * length(relative) / mass_kg);
                Vec3 acceleration = sub(drag, scale(velocity, damping_1_s));
                acceleration[2] -= gravity_m_s2;
                velocity = add(velocity, scale(acceleration, h));
                bulb = add(bulb, scale(velocity, h));
                // The cable is taut: back onto its sphere, and no speed along it.
                const Vec3 hang = sub(bulb, anchor);
                const float reach = std::max(length(hang), 1e-6f);
                const Vec3 along = scale(hang, 1 / reach);
                bulb = add(anchor, scale(along, cable_m));
                velocity = sub(velocity, scale(along, dot(velocity, along)));
            }
        }

        Vec3 getAnchor_m() const { return anchor; }
        Vec3 getBulb_m() const { return bulb; }
        Vec3 getVelocity_m_s() const { return velocity; }
        float getCableLength_m() const { return cable_m; }
        // Down the cable, the way the shade faces.
        Vec3 getAxis() const { return scale(sub(bulb, anchor), 1 / cable_m); }
        // How far the cable leans from the vertical.
        float getSwing_rad() const { return std::acos(std::clamp(-getAxis()[2], -1.0f, 1.0f)); }

    private:
        Vec3 anchor{};
        Vec3 bulb{};
        Vec3 velocity{};
        float cable_m = 1;
    };

    // ---------------------------------------------------------------------------------------------------------
    // A corrugated iron wall plate hung by its top edge on the girt, its bottom held by a nail that gives way.
    struct WallPlate {
        Vec3 hinge_m{};         // the middle of its top edge
        Vec3 along{};           // the hinge's axis
        Vec3 inward{};          // the wall's normal into the hall
        float width_m = 2;
        float height_m = 2.7f;
        float angle_rad = 0;    // its bottom edge swung into the hall (+) or out (-)
        float rate_rad_s = 0;
        float gust = 0;         // the slipstream's buffeting here, a filtered random load
        std::uint32_t noise = 1;

        static constexpr float massPerArea_kg_m2 = 3.9f;   // 0.5 mm corrugated iron
        static constexpr float dragCoefficient = 1.2f;
        static constexpr float nailStiffness_Nm_rad = 4000;
        static constexpr float nailHold_Nm_per_m2 = 12;     // the torque a nail holds, per square metre of plate
        static constexpr float maxSwing_rad = 0.5f;        // where it strikes the girt or the plate beside it

        Vec3 centre_m() const {
            const float c = std::cos(angle_rad), s = std::sin(angle_rad);
            return add(hinge_m, add(scale(inward, 0.5f * height_m * s), {0, 0, -0.5f * height_m * c}));
        }

        float mass_kg() const { return massPerArea_kg_m2 * width_m * height_m; }

        /*
            Moves on by dt under a pressure difference (Pa, pushing it into the hall when positive): the load
            acts at mid-height, its weight swings it back below the hinge, and the nail holds it until the
            torque on it passes its hold - beyond that the plate swings loose and only the girt stops it.
        */
        void step(float dt, float inwardPressure_Pa) {
            const float area = width_m * height_m;
            const float arm = 0.5f * height_m;
            const float inertia = mass_kg() * height_m * height_m / 3;
            const float weight = mass_kg() * gravity_m_s2 * arm;
            const float hold = nailHold_Nm_per_m2 * area;
            // Lightly damped: a loose plate rattles.
            const float damping = 0.3f * inertia * std::sqrt(weight / inertia);
            const int substeps = std::max(1, int(std::ceil(dt / 0.001f)));
            const float h = dt / float(substeps);
            for (int i = 0; i < substeps; ++i) {
                const float nail = std::clamp(nailStiffness_Nm_rad * angle_rad, -hold, hold);
                const float torque = inwardPressure_Pa * area * arm * std::cos(angle_rad)
                                     - weight * std::sin(angle_rad) - nail - damping * rate_rad_s;
                rate_rad_s += torque / inertia * h;
                angle_rad += rate_rad_s * h;
                if (std::abs(angle_rad) > maxSwing_rad) {
                    angle_rad = std::copysign(maxSwing_rad, angle_rad);
                    rate_rad_s *= -0.3f;
                }
            }
        }

        // A unit random load filtered to about 0.3 s, standing for the slipstream's eddies.
        float nextGust(float dt) {
            noise = noise * 1664525u + 1013904223u;
            const float white = float(noise >> 8) / float(1u << 24) * 2 - 1;
            const float keep = std::exp(-dt / 0.3f);
            // White noise of unit variance in [-1, 1] has a variance of 1/3; the filter keeps the gust's at 1.
            gust = keep * gust + std::sqrt(3 * (1 - keep * keep)) * white;
            return gust;
        }
    };

    // The hall's wall plates: three rows along each side wall, and the gables above the open ends.
    inline std::vector<WallPlate> wallPlates(const Hall& hall) {
        std::vector<WallPlate> plates;
        std::uint32_t seed = 977;
        const auto add = [&](WallPlate plate) {
            plate.noise = seed = seed * 69069u + 1u;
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
        The slipstream's dynamic pressure behind the propeller in the CFD's airflow: the mean of the axial speed
        squared over the disc, a propeller radius and a half behind it.
    */
    inline float slipstreamPressure_Pa(const AirflowField& field, float propellerHubX_m, float radius_m) {
        if (field.empty()) {
            return 0;
        }
        float sum = 0;
        int count = 0;
        const float x = propellerHubX_m - 1.5f * radius_m;
        for (int ring = 0; ring <= 2; ++ring) {
            const int spokes = ring == 0 ? 1 : 6 * ring;
            for (int spoke = 0; spoke < spokes; ++spoke) {
                const float r = 0.4f * radius_m * float(ring);
                const float angle = 6.2831853f * float(spoke) / float(spokes);
                const auto v = field.sampleVelocity({x, r * std::cos(angle), r * std::sin(angle)});
                sum += v[0] * v[0];
                ++count;
            }
        }
        return 0.5f * airDensity_kg_m3 * sum / float(count);
    }

    /*
        The load on a wall plate from the airflow: the CFD's air at the nearest point of its domain, carried
        out to the wall and spread over the distance, pushing on the plate's face; and the slipstream's eddies
        (its dynamic pressure, spread over the distance to the jet behind the propeller), which on average suck
        the walls in as the jet draws the hall's air along with it.
    */
    inline float plateLoad_Pa(const WallPlate& plate, const AirflowField* field, float slipstream_Pa,
                              float propellerHubX_m, float radius_m) {
        const Vec3 centre = plate.centre_m();
        float load = 0;
        if (field && !field->empty()) {
            Vec3 inside = centre;
            float distance2 = 0;
            for (int a = 0; a < 3; ++a) {
                const float low = field->origin_m[a] + field->cell_m;
                const float high = field->origin_m[a] + float(a == 0 ? field->nx : a == 1 ? field->ny : field->nz) * field->cell_m
                                   - field->cell_m;
                inside[a] = std::clamp(centre[a], low, high);
                distance2 += (centre[a] - inside[a]) * (centre[a] - inside[a]);
            }
            const float spread = 2 * radius_m / (2 * radius_m + std::sqrt(distance2));
            const float normal = dot(field->sampleVelocity(inside), plate.inward) * spread;
            load += 0.5f * airDensity_kg_m3 * WallPlate::dragCoefficient * normal * std::abs(normal);
        }
        // The distance to the jet's axis behind the propeller.
        const float jetStart = propellerHubX_m - 1.5f * radius_m;
        const float dx = std::max(centre[0] - jetStart, 0.0f);
        const float distance = std::sqrt(dx * dx + centre[1] * centre[1] + centre[2] * centre[2]);
        const float reach = 2 * radius_m / (2 * radius_m + distance);
        load += slipstream_Pa * reach * reach * (0.35f + 0.9f * plate.gust);
        return load;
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
            previous = nodes;
        }

        /*
            Moves on by dt with its ends at engineEnd_m and farEnd_m. ground gives the floor's height under a
            point; air (optional) the air's velocity there, which drags the hanging part a little.
        */
        void step(float dt, Vec3 engineEnd_m, Vec3 farEnd_m, const std::function<float(float, float)>& ground,
                  const std::function<Vec3(Vec3)>& air = {}) {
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
                for (std::size_t i = 1; i + 1 < nodes.size(); ++i) {
                    Vec3 velocity = scale(sub(nodes[i], previous[i]), 1 / h);
                    Vec3 acceleration{0, 0, -gravity_m_s2};
                    if (air) {
                        // A thin cable's drag per unit mass, in its relative wind.
                        const Vec3 relative = sub(air(nodes[i]), velocity);
                        acceleration = add(acceleration, scale(relative, 0.06f * length(relative)));
                    }
                    velocity = scale(velocity, 1 - std::min(0.6f * h, 1.0f));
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
        std::vector<Vec3> nodes, previous;
        float segment_m = 0.1f;
        float radius = 0.01f;
    };
}
