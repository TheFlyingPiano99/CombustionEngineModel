#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <numbers>
#include <optional>
#include <vector>
#include "airflow/CFD_simulation.hpp"

namespace SimulatorSandbox {

/*
    The engineer standing on the test stand behind the engine, in the propeller's slipstream. Her pleated skirt
    and her twin tails are cloth and hair simulations blown by the CFD airflow:
    - the skirt is a ring of skirtColumns hanging cloth strips sewn to the waistband, skirtRows - 1 mass nodes
      each (position Verlet). Inextensible strips, pleats that open up to a nearly full circle and fold
      together, bending resistance between every other node, and collisions with the hips and legs. Each cloth
      quad takes the aerodynamic normal force 0.5 rho Cn A |u_n| u_n and a little skin friction from the air
      velocity relative to the cloth,
    - each twin tail is a chain of hair nodes with cylinder cross-flow drag, colliding with head and shoulders.
    The air forces are handed back to the CFD as body forces, so the skirt and hair also brake the slipstream.
    World frame: the CFD's (engine block frame, metres, Z up). Local frame: feet at the origin, facing +X.
    Under the skirt she wears bike shorts, as engineers on a windy test stand do.
*/
class EngineerGirl {
public:
    using Vec3 = std::array<float, 3>;
    using WindSampler = std::function<Vec3(const Vec3&)>;

    // An animated waistband in the world frame: the skirt's top ring is the ellipse
    // centre + forward forwardRadius cos(a) + left sideRadius sin(a).
    struct Waist {
        Vec3 centre, forward, left, up;
        float forwardRadius_m, sideRadius_m;
    };
    // A tapered capsule of the body the skirt hangs around, world frame.
    struct Capsule {
        Vec3 a, b;
        float radiusA_m, radiusB_m;
    };

    static constexpr int skirtColumns = 24;
    static constexpr int skirtRows = 4;           // the waistband ring and three rows of cloth nodes
    static constexpr int tailNodes = 9;
    static constexpr float waistHeight_m = 0.93f;
    static constexpr float waistRadius_m = 0.135f;
    static constexpr float skirtLength_m = 0.36f;
    static constexpr float headHeight_m = 1.47f;
    static constexpr float headRadius_m = 0.11f;
    static constexpr float tailLength_m = 0.52f;

    explicit EngineerGirl(Vec3 feet_m = {}, float heading_rad = 0) : feet(feet_m), heading(heading_rad) {
        constexpr float flare = 0.42f;
        for (int row = 0; row < skirtRows; ++row) {
            const float along = float(row) * segment();
            for (int column = 0; column < skirtColumns; ++column) {
                const float angle = 2 * std::numbers::pi_v<float> * float(column) / skirtColumns;
                const float radius = waistRadius_m + along * std::sin(flare);
                skirt[node(row, column)] = previousSkirt[node(row, column)] = toWorld(
                    {radius * std::cos(angle), radius * std::sin(angle), waistHeight_m - along * std::cos(flare)});
            }
        }
        for (int side = 0; side < 2; ++side) {
            for (int i = 0; i < tailNodes; ++i) {
                tails[side][i] = previousTails[side][i] = tailRest(side, i);
            }
        }
    }

    void setAirDensity(float density_kg_m3) { airDensity = density_kg_m3; }

    // Sews the skirt to an animated waistband from now on; the next advance carries the band there smoothly.
    // The first attachment (or a new length) re-hangs the skirt below the band.
    void attachWaist(const Waist& band, float length_m) {
        const bool rehang = !waist || std::abs(length_m - hangLength) > 1e-6f;
        targetWaist = band;
        if (rehang) {
            waist = band;
            hangLength = length_m;
            pleatRadius = std::sqrt(0.5f * (band.forwardRadius_m * band.forwardRadius_m +
                                            band.sideRadius_m * band.sideRadius_m));
            constexpr float flare = 0.3f;
            for (int row = 0; row < skirtRows; ++row) {
                const float along = float(row) * segment();
                for (int column = 0; column < skirtColumns; ++column) {
                    const float angle = 2 * std::numbers::pi_v<float> * float(column) / skirtColumns;
                    const Vec3 band0 = bandPoint(band, column);
                    const Vec3 radial = sub(band0, band.centre);
                    const float r = length(radial);
                    const Vec3 out = r > 1e-6f ? scale(radial, 1 / r)
                                               : add(scale(band.forward, std::cos(angle)), scale(band.left, std::sin(angle)));
                    skirt[node(row, column)] = previousSkirt[node(row, column)] = add(
                        band0, add(scale(out, along * std::sin(flare)), scale(band.up, -along * std::cos(flare))));
                }
            }
        }
    }

    // The body the skirt collides with, replacing the built-in hips and legs; empty restores them.
    void setBodyCapsules(std::vector<Capsule> capsules) { body = std::move(capsules); }
    // A body model with its own hair can switch the simulated twin tails off.
    void setTailsEnabled(bool enabled) { tailsEnabled = enabled; }
    bool getTailsEnabled() const { return tailsEnabled; }
    float getSkirtLength_m() const { return hangLength; }

    // Advances the cloth and hair by dt of simulated time in the wind the sampler returns at world points.
    void advance(float dt, const WindSampler& wind) {
        airForces.clear();
        if (!(dt > 0)) {
            return;
        }
        dt = std::min(dt, 0.05f);
        const int substeps = std::max(1, int(std::ceil(dt / maxSubstep_s)));
        const float h = dt / float(substeps);

        // The air moves slowly against the cloth, so one wind sample per quad and segment serves the frame.
        std::array<Vec3, quadCount> quadWind;
        for (int row = 0; row < skirtRows - 1; ++row) {
            for (int column = 0; column < skirtColumns; ++column) {
                const Vec3 c = quadCentre(row, column);
                // Slightly outside the cloth, clear of the body's voxels.
                const Vec3 outward = radialOutward(c);
                quadWind[quad(row, column)] = wind(add(c, scale(outward, 0.06f)));
            }
        }
        std::array<std::array<Vec3, tailNodes - 1>, 2> tailWind{};
        if (tailsEnabled) {
            for (int side = 0; side < 2; ++side) {
                for (int i = 0; i + 1 < tailNodes; ++i) {
                    tailWind[side][i] = wind(lerp(tails[side][i], tails[side][i + 1], 0.5f));
                }
            }
        }

        std::array<Vec3, quadCount> quadForceSum{};
        std::array<std::array<Vec3, tailNodes - 1>, 2> tailForceSum{};
        const std::optional<Waist> bandFrom = waist;
        for (int step = 0; step < substeps; ++step) {
            if (waist) {
                // The waistband is kinematic: it follows the animated hips through the substeps.
                const float t = float(step + 1) / float(substeps);
                const auto mix = [&](const Vec3& a, const Vec3& b) { return lerp(a, b, t); };
                waist = Waist{mix(bandFrom->centre, targetWaist.centre), mix(bandFrom->forward, targetWaist.forward),
                              mix(bandFrom->left, targetWaist.left), mix(bandFrom->up, targetWaist.up),
                              targetWaist.forwardRadius_m, targetWaist.sideRadius_m};
                for (int column = 0; column < skirtColumns; ++column) {
                    previousSkirt[node(0, column)] = skirt[node(0, column)];
                    skirt[node(0, column)] = bandPoint(*waist, column);
                }
            }
            stepSkirt(h, quadWind, quadForceSum);
            if (tailsEnabled) {
                stepTails(h, tailWind, tailForceSum);
            }
        }
        const float average = 1.0f / float(substeps);
        for (int row = 0; row < skirtRows - 1; ++row) {
            for (int column = 0; column < skirtColumns; ++column) {
                airForces.push_back({quadCentre(row, column), scale(quadForceSum[quad(row, column)], average)});
            }
        }
        for (int side = 0; tailsEnabled && side < 2; ++side) {
            for (int i = 0; i + 1 < tailNodes; ++i) {
                airForces.push_back({lerp(tails[side][i], tails[side][i + 1], 0.5f),
                                     scale(tailForceSum[side][i], average)});
            }
        }
    }

    // Mean forces of the air on the skirt quads and hair segments during the last advance.
    const std::vector<CFD_simulation::BodyForce>& getAirForces() const { return airForces; }

    Vec3 getTotalAirForce_N() const {
        Vec3 total{};
        for (const auto& force : airForces) {
            total = add(total, force.force_N);
        }
        return total;
    }

    const Vec3& getSkirtNode(int row, int column) const {
        return skirt[node(row, ((column % skirtColumns) + skirtColumns) % skirtColumns)];
    }
    const std::array<Vec3, tailNodes>& getTail(int side) const { return tails[side]; }
    Vec3 getFeet_m() const { return feet; }
    float getHeading_rad() const { return heading; }

    // Carries her with her cloth, hair and body capsules rigidly to stand at feet_m facing heading_rad; they keep
    // swinging as they were.
    void moveTo(const Vec3& feet_m, float heading_rad) {
        const float c = std::cos(heading_rad - heading), s = std::sin(heading_rad - heading);
        const Vec3 from = feet;
        const auto direction = [&](const Vec3& d) { return Vec3{c * d[0] - s * d[1], s * d[0] + c * d[1], d[2]}; };
        const auto place = [&](const Vec3& p) {
            const Vec3 turned = direction(sub(p, from));
            return add(feet_m, turned);
        };
        for (auto* nodes : {&skirt, &previousSkirt}) {
            for (auto& p : *nodes) {
                p = place(p);
            }
        }
        for (auto* chains : {&tails, &previousTails}) {
            for (auto& chain : *chains) {
                for (auto& p : chain) {
                    p = place(p);
                }
            }
        }
        const auto moveBand = [&](Waist& band) {
            band.centre = place(band.centre);
            band.forward = direction(band.forward);
            band.left = direction(band.left);
            band.up = direction(band.up);
        };
        if (waist) {
            moveBand(*waist);
        }
        moveBand(targetWaist);
        for (auto& capsule : body) {
            capsule.a = place(capsule.a);
            capsule.b = place(capsule.b);
        }
        feet = feet_m;
        heading = heading_rad;
    }

    // Exposure follows dynamic pressure (mean squared speed), sampled at
    // shoulders and hips just outside the voxelised body rather than inside it.
    template<class WindSampler>
    float windSpeed_m_s(const WindSampler& sample) const {
        float speedSquared = 0;
        for (float height : {.88f, 1.32f}) {
            for (float side : {-.26f, .26f}) {
                const auto velocity = sample(toWorld({0, side, height}));
                speedSquared += dot(velocity, velocity);
            }
        }
        return std::sqrt(speedSquared * .25f);
    }

    Vec3 toWorld(const Vec3& local) const {
        const float c = std::cos(heading), s = std::sin(heading);
        return {feet[0] + c * local[0] - s * local[1], feet[1] + s * local[0] + c * local[1], feet[2] + local[2]};
    }

    Vec3 toLocal(const Vec3& world) const {
        const float c = std::cos(heading), s = std::sin(heading);
        const float x = world[0] - feet[0], y = world[1] - feet[1];
        return {c * x + s * y, -s * x + c * y, world[2] - feet[2]};
    }

    // Her body as solid obstacles of the airflow: legs and hips, torso, head.
    std::vector<CFD_simulation::Obstacle> airflowObstacles() const {
        using Obstacle = CFD_simulation::Obstacle;
        return {Obstacle{Obstacle::Shape::capsule, toWorld({0, 0, 0.06f}), toWorld({0, 0, 0.88f}), 0.12f},
                Obstacle{Obstacle::Shape::capsule, toWorld({0, 0, 0.92f}), toWorld({0, 0, 1.30f}), 0.13f},
                Obstacle{Obstacle::Shape::capsule, toWorld({0, 0, headHeight_m}), toWorld({0, 0, headHeight_m}),
                         headRadius_m + 0.01f}};
    }

    /*
        A point on her pushed straight out of her airflow obstacles to clearance_m beyond their surface, where the
        air flowing past that side of her body is read (a point on her clothes lies inside the voxelised body).
    */
    Vec3 outsideAirflowObstacles(Vec3 world, float clearance_m) const {
        const auto obstacles = airflowObstacles();
        for (int pass = 0; pass < 2; ++pass) {
            for (const auto& obstacle : obstacles) {
                const Vec3 axis = sub(obstacle.b, obstacle.a);
                const float axisSquared = dot(axis, axis);
                const float t = axisSquared > 1e-12f
                                    ? std::clamp(dot(sub(world, obstacle.a), axis) / axisSquared, 0.0f, 1.0f)
                                    : 0.0f;
                const Vec3 closest = add(obstacle.a, scale(axis, t));
                Vec3 out = sub(world, closest);
                float distance = std::sqrt(dot(out, out));
                const float reach = obstacle.radius_m + clearance_m;
                if (distance >= reach) {
                    continue;
                }
                if (distance < 1e-4f) {
                    out = {std::cos(heading), std::sin(heading), 0};
                    distance = 1;
                }
                world = add(closest, scale(out, reach / distance));
            }
        }
        return world;
    }

private:
    static constexpr int quadCount = (skirtRows - 1) * skirtColumns;
    static constexpr float maxSubstep_s = 1.0f / 1500;
    static constexpr float skirtMass_kg = 0.2f;
    static constexpr float tailMass_kg = 0.05f;
    static constexpr float normalForceCoefficient = 1.2f;
    static constexpr float frictionCoefficient = 0.04f;
    static constexpr float hairDragCoefficient = 1.1f;
    static constexpr float gravity = 9.81f;

    float segment() const { return hangLength / float(skirtRows - 1); }
    static float tailSegment() { return tailLength_m / float(tailNodes - 1); }
    static int node(int row, int column) { return row * skirtColumns + column; }
    static int quad(int row, int column) { return row * skirtColumns + column; }

    static Vec3 bandPoint(const Waist& band, int column) {
        const float angle = 2 * std::numbers::pi_v<float> * float(column) / skirtColumns;
        return add(band.centre, add(scale(band.forward, band.forwardRadius_m * std::cos(angle)),
                                    scale(band.left, band.sideRadius_m * std::sin(angle))));
    }

    static Vec3 add(const Vec3& a, const Vec3& b) { return {a[0] + b[0], a[1] + b[1], a[2] + b[2]}; }
    static Vec3 sub(const Vec3& a, const Vec3& b) { return {a[0] - b[0], a[1] - b[1], a[2] - b[2]}; }
    static Vec3 scale(const Vec3& a, float s) { return {a[0] * s, a[1] * s, a[2] * s}; }
    static float dot(const Vec3& a, const Vec3& b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
    static Vec3 cross(const Vec3& a, const Vec3& b) {
        return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]};
    }
    static float length(const Vec3& a) { return std::sqrt(dot(a, a)); }
    static Vec3 lerp(const Vec3& a, const Vec3& b, float t) { return add(a, scale(sub(b, a), t)); }

    Vec3 radialOutward(const Vec3& world) const {
        const Vec3 axis = waist ? waist->centre : feet;
        Vec3 r{world[0] - axis[0], world[1] - axis[1], 0};
        const float l = length(r);
        return l > 1e-6f ? scale(r, 1 / l) : Vec3{std::cos(heading), std::sin(heading), 0};
    }

    Vec3 quadCentre(int row, int column) const {
        const int next = (column + 1) % skirtColumns;
        return scale(add(add(skirt[node(row, column)], skirt[node(row, next)]),
                         add(skirt[node(row + 1, column)], skirt[node(row + 1, next)])), 0.25f);
    }

    Vec3 tailRest(int side, int i) const {
        const float y = side == 0 ? 1.0f : -1.0f;
        const float along = float(i) * tailSegment();
        return toWorld({-0.03f - 0.04f * std::min(along, 0.1f), y * (0.10f + 0.04f * std::min(along, 0.12f)),
                        headHeight_m + 0.07f - along});
    }

    // Keeps a point outside her body: elliptic hips and legs, torso, shoulders and head.
    void pushOutside(Vec3& world, bool hair) const {
        if (!hair && !body.empty()) {
            for (const auto& capsule : body) {
                const Vec3 axis = sub(capsule.b, capsule.a);
                const float axisSquared = dot(axis, axis);
                const float t = axisSquared > 1e-12f ? std::clamp(dot(sub(world, capsule.a), axis) / axisSquared, 0.0f, 1.0f)
                                                     : 0.0f;
                const Vec3 closest = add(capsule.a, scale(axis, t));
                const float radius = capsule.radiusA_m + (capsule.radiusB_m - capsule.radiusA_m) * t;
                const Vec3 d = sub(world, closest);
                const float l = length(d);
                if (l < radius) {
                    world = l > 1e-6f ? add(closest, scale(d, radius / l)) : add(closest, {0, 0, radius});
                }
            }
            world[2] = std::max(world[2], feet[2] + 0.01f);
            return;
        }
        Vec3 p = toLocal(world);
        const auto ellipse = [&](float forward, float sideways) {
            const float q = std::hypot(p[0] / forward, p[1] / sideways);
            if (q < 1) {
                if (q < 1e-4f) {
                    p[0] = forward;
                } else {
                    p[0] /= q;
                    p[1] /= q;
                }
            }
        };
        if (p[2] > 0.45f && p[2] < 0.99f) {
            const float hip = std::clamp((p[2] - 0.55f) / 0.30f, 0.0f, 1.0f);
            ellipse(0.10f + 0.01f * hip, 0.125f + 0.035f * hip);
        } else if (p[2] >= 0.99f && p[2] < 1.37f) {
            const float shoulders = hair ? std::clamp((p[2] - 1.20f) / 0.08f, 0.0f, 1.0f) : 0.0f;
            ellipse(0.10f, 0.13f + 0.07f * shoulders);
        }
        if (hair) {
            const Vec3 head{-0.01f, 0, headHeight_m};
            const Vec3 d = sub(p, head);
            const float l = length(d);
            const float clearance = headRadius_m + 0.02f;
            if (l < clearance) {
                p = l > 1e-5f ? add(head, scale(d, clearance / l)) : add(head, {0, 0, clearance});
            }
        }
        p[2] = std::max(p[2], 0.01f);
        world = toWorld(p);
    }

    static void satisfyDistance(Vec3& a, Vec3& b, float minimum, float maximum, bool aFixed) {
        const Vec3 d = sub(b, a);
        const float l = length(d);
        if (l < 1e-7f) {
            return;
        }
        const float target = std::clamp(l, minimum, maximum);
        if (target == l) {
            return;
        }
        const Vec3 correction = scale(d, (l - target) / l);
        if (aFixed) {
            b = sub(b, correction);
        } else {
            a = add(a, scale(correction, 0.5f));
            b = sub(b, scale(correction, 0.5f));
        }
    }

    void stepSkirt(float h, const std::array<Vec3, quadCount>& quadWind, std::array<Vec3, quadCount>& forceSum) {
        constexpr int nodes = skirtRows * skirtColumns;
        const float nodeMass = skirtMass_kg / float((skirtRows - 1) * skirtColumns);
        std::array<Vec3, nodes> force{};
        for (int row = 0; row < skirtRows - 1; ++row) {
            for (int column = 0; column < skirtColumns; ++column) {
                const int next = (column + 1) % skirtColumns;
                const int corners[4] = {node(row, column), node(row, next), node(row + 1, next), node(row + 1, column)};
                Vec3 velocity{};
                for (const int c : corners) {
                    velocity = add(velocity, scale(sub(skirt[c], previousSkirt[c]), 0.25f / h));
                }
                const Vec3 normalArea = scale(cross(sub(skirt[corners[2]], skirt[corners[0]]),
                                                    sub(skirt[corners[3]], skirt[corners[1]])), 0.5f);
                const float area = length(normalArea);
                if (area < 1e-7f) {
                    continue;
                }
                const Vec3 n = scale(normalArea, 1 / area);
                const Vec3 relative = sub(quadWind[quad(row, column)], velocity);
                const float normalSpeed = dot(relative, n);
                const Vec3 tangential = sub(relative, scale(n, normalSpeed));
                const float q = 0.5f * airDensity * area;
                const Vec3 f = add(scale(n, q * normalForceCoefficient * std::abs(normalSpeed) * normalSpeed),
                                   scale(tangential, q * frictionCoefficient * length(tangential)));
                forceSum[quad(row, column)] = add(forceSum[quad(row, column)], f);
                for (const int c : corners) {
                    force[c] = add(force[c], scale(f, 0.25f));
                }
            }
        }
        constexpr float damping = 0.002f;
        const float maxMove = 0.02f;
        for (int row = 1; row < skirtRows; ++row) {
            for (int column = 0; column < skirtColumns; ++column) {
                const int c = node(row, column);
                const Vec3 acceleration = add(scale(force[c], 1 / nodeMass), {0, 0, -gravity});
                Vec3 move = add(scale(sub(skirt[c], previousSkirt[c]), 1 - damping), scale(acceleration, h * h));
                const float l = length(move);
                if (l > maxMove) {
                    move = scale(move, maxMove / l);
                }
                previousSkirt[c] = skirt[c];
                skirt[c] = add(skirt[c], move);
            }
        }
        const float pi2 = 2 * std::numbers::pi_v<float>;
        for (int iteration = 0; iteration < 4; ++iteration) {
            for (int row = 0; row < skirtRows; ++row) {
                const float along = float(row) * segment();
                const float open = pi2 * (pleatRadius + along * std::sin(1.15f)) / skirtColumns;
                const float folded = 0.3f * pi2 * pleatRadius / skirtColumns;
                for (int column = 0; column < skirtColumns; ++column) {
                    const int c = node(row, column);
                    if (row + 1 < skirtRows) {
                        satisfyDistance(skirt[c], skirt[node(row + 1, column)], segment(), segment(), row == 0);
                    }
                    if (row + 2 < skirtRows) {
                        satisfyDistance(skirt[c], skirt[node(row + 2, column)], 1.6f * segment(), 2 * segment(),
                                        row == 0);
                    }
                    if (row > 0) {
                        satisfyDistance(skirt[c], skirt[node(row, (column + 1) % skirtColumns)], folded, open, false);
                    }
                }
            }
            for (int row = 1; row < skirtRows; ++row) {
                for (int column = 0; column < skirtColumns; ++column) {
                    pushOutside(skirt[node(row, column)], false);
                }
            }
        }
    }

    void stepTails(float h, const std::array<std::array<Vec3, tailNodes - 1>, 2>& wind,
                   std::array<std::array<Vec3, tailNodes - 1>, 2>& forceSum) {
        const float nodeMass = tailMass_kg / float(tailNodes - 2);
        for (int side = 0; side < 2; ++side) {
            auto& tail = tails[side];
            auto& previous = previousTails[side];
            std::array<Vec3, tailNodes> force{};
            for (int i = 0; i + 1 < tailNodes; ++i) {
                const Vec3 axis = sub(tail[i + 1], tail[i]);
                const float l = length(axis);
                if (l < 1e-6f) {
                    continue;
                }
                const Vec3 t = scale(axis, 1 / l);
                const Vec3 velocity = scale(add(sub(tail[i], previous[i]), sub(tail[i + 1], previous[i + 1])),
                                            0.5f / h);
                const Vec3 relative = sub(wind[side][i], velocity);
                const Vec3 cross = sub(relative, scale(t, dot(relative, t)));
                const float diameter = 0.055f * (1 - 0.6f * float(i) / float(tailNodes - 1));
                const Vec3 f = scale(cross, 0.5f * airDensity * hairDragCoefficient * diameter * l * length(cross));
                forceSum[side][i] = add(forceSum[side][i], f);
                force[i] = add(force[i], scale(f, 0.5f));
                force[i + 1] = add(force[i + 1], scale(f, 0.5f));
            }
            for (int i = 2; i < tailNodes; ++i) {
                const Vec3 acceleration = add(scale(force[i], 1 / nodeMass), {0, 0, -gravity});
                Vec3 move = add(scale(sub(tail[i], previous[i]), 0.997f), scale(acceleration, h * h));
                const float l = length(move);
                if (l > 0.02f) {
                    move = scale(move, 0.02f / l);
                }
                previous[i] = tail[i];
                tail[i] = add(tail[i], move);
            }
            for (int iteration = 0; iteration < 4; ++iteration) {
                for (int i = 1; i + 1 < tailNodes; ++i) {
                    satisfyDistance(tail[i], tail[i + 1], tailSegment(), tailSegment(), i == 1);
                    if (i + 2 < tailNodes) {
                        satisfyDistance(tail[i], tail[i + 2], 1.75f * tailSegment(), 2 * tailSegment(), i == 1);
                    }
                }
                for (int i = 2; i < tailNodes; ++i) {
                    pushOutside(tail[i], true);
                }
            }
        }
    }

    Vec3 feet;
    float heading;
    float airDensity = 1.225f;
    float hangLength = skirtLength_m;
    float pleatRadius = waistRadius_m;
    bool tailsEnabled = true;
    std::optional<Waist> waist;
    Waist targetWaist{};
    std::vector<Capsule> body;
    std::array<Vec3, skirtRows * skirtColumns> skirt{};
    std::array<Vec3, skirtRows * skirtColumns> previousSkirt{};
    std::array<std::array<Vec3, tailNodes>, 2> tails{};
    std::array<std::array<Vec3, tailNodes>, 2> previousTails{};
    std::vector<CFD_simulation::BodyForce> airForces;
};

} // namespace SimulatorSandbox
