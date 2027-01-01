#pragma once
#include <algorithm>
#include <array>
#include <atomic>
#include "common/atmosphere.hpp"
#include <chrono>
#include <cmath>
#include <cstdint>
#include <execution>
#include <memory>
#include <mutex>
#include <numeric>
#include <stdexcept>
#include <thread>
#include <vector>
#include "mechanics/propeller.hpp"

namespace SimulatorSandbox {

// Snapshot of the computed airflow, sampled by the renderer and the cloth of the engineer girl.
struct AirflowField {
    using Vec3 = std::array<float, 3>;
    double time_s = -1;
    Vec3 origin_m{};                  // corner of cell (0, 0, 0)
    float cell_m = 1;
    int nx = 0, ny = 0, nz = 0;
    std::vector<Vec3> velocity_m_s;   // at the cell centres
    std::vector<float> pressure_Pa; // gauge, relative to the open boundaries
    float ambientPressure_Pa = 101325, density_kg_m3 = 1.225f;
    std::vector<std::uint8_t> solid;

    bool empty() const { return velocity_m_s.empty(); }

    // Trilinear between cell centres, clamped to the domain.
    Vec3 sampleVelocity(const Vec3& position_m) const {
        if (empty()) {
            return {};
        }
        int i0[3];
        float f[3];
        const int n[3] = {nx, ny, nz};
        for (int a = 0; a < 3; ++a) {
            const float g = std::clamp((position_m[a] - origin_m[a]) / cell_m - 0.5f, 0.0f, float(n[a] - 1));
            i0[a] = std::min(int(g), n[a] - 2);
            f[a] = g - float(i0[a]);
        }
        Vec3 result{};
        for (int corner = 0; corner < 8; ++corner) {
            const int dx = corner & 1, dy = (corner >> 1) & 1, dz = (corner >> 2) & 1;
            const float weight = (dx ? f[0] : 1 - f[0]) * (dy ? f[1] : 1 - f[1]) * (dz ? f[2] : 1 - f[2]);
            const auto& v = velocity_m_s[std::size_t(i0[0] + dx + nx * (i0[1] + dy + ny * (i0[2] + dz)))];
            for (int a = 0; a < 3; ++a) {
                result[a] += weight * v[a];
            }
        }
        return result;
    }

    /*
        The pressure (Pa, against the open boundaries' ambient) at a point: trilinear between the centres of the
        fluid cells around it only, as the cells inside an obstacle hold none; clamped to the domain.
    */
    float samplePressure(const Vec3& position_m) const {
        if (empty() || pressure_Pa.size() != velocity_m_s.size()) {
            return 0;
        }
        int i0[3];
        float f[3];
        const int n[3] = {nx, ny, nz};
        for (int a = 0; a < 3; ++a) {
            const float g = std::clamp((position_m[a] - origin_m[a]) / cell_m - 0.5f, 0.0f, float(n[a] - 1));
            i0[a] = std::min(int(g), n[a] - 2);
            f[a] = g - float(i0[a]);
        }
        float result = 0, total = 0;
        for (int corner = 0; corner < 8; ++corner) {
            const int dx = corner & 1, dy = (corner >> 1) & 1, dz = (corner >> 2) & 1;
            const auto index = std::size_t(i0[0] + dx + nx * (i0[1] + dy + ny * (i0[2] + dz)));
            if (solid.size() == pressure_Pa.size() && solid[index]) {
                continue;
            }
            const float weight = (dx ? f[0] : 1 - f[0]) * (dy ? f[1] : 1 - f[1]) * (dz ? f[2] : 1 - f[2]);
            result += weight * pressure_Pa[index];
            total += weight;
        }
        return total > 1e-4f ? result / total : 0.0f;
    }

    /*
        The air flowing past a point on a body's surface. The fluid cells touching a voxelised obstacle are its
        near-stagnant boundary layer, a whole cell thick (about 10 cm here, wider than the gap between her legs),
        so the sample is the trilinear blend of only the open cells around the point (fluid, with no solid
        neighbour), or where there are none, the mean of the nearest open cells within a few cells. A garment's
        sample point inside or on the body would otherwise read the obstacle's dead velocity.
    */
    Vec3 sampleAirVelocity(const Vec3& position_m) const {
        if (empty() || solid.size() != velocity_m_s.size()) {
            return sampleVelocity(position_m);
        }
        int i0[3];
        float f[3], g[3];
        const int n[3] = {nx, ny, nz};
        for (int a = 0; a < 3; ++a) {
            g[a] = std::clamp((position_m[a] - origin_m[a]) / cell_m - 0.5f, 0.0f, float(n[a] - 1));
            i0[a] = std::min(int(g[a]), n[a] - 2);
            f[a] = g[a] - float(i0[a]);
        }
        const auto index = [&](int i, int j, int k) { return std::size_t(i + nx * (j + ny * k)); };
        const auto open = [&](int i, int j, int k) {
            if (solid[index(i, j, k)]) {
                return false;
            }
            const int step[6][3] = {{1, 0, 0}, {-1, 0, 0}, {0, 1, 0}, {0, -1, 0}, {0, 0, 1}, {0, 0, -1}};
            for (const auto& s : step) {
                const int a = i + s[0], b = j + s[1], c = k + s[2];
                if (a >= 0 && a < nx && b >= 0 && b < ny && c >= 0 && c < nz && solid[index(a, b, c)]) {
                    return false;
                }
            }
            return true;
        };
        Vec3 result{};
        float total = 0;
        for (int corner = 0; corner < 8; ++corner) {
            const int dx = corner & 1, dy = (corner >> 1) & 1, dz = (corner >> 2) & 1;
            if (!open(i0[0] + dx, i0[1] + dy, i0[2] + dz)) {
                continue;
            }
            const float weight = (dx ? f[0] : 1 - f[0]) * (dy ? f[1] : 1 - f[1]) * (dz ? f[2] : 1 - f[2]);
            const auto& v = velocity_m_s[index(i0[0] + dx, i0[1] + dy, i0[2] + dz)];
            for (int a = 0; a < 3; ++a) {
                result[a] += weight * v[a];
            }
            total += weight;
        }
        if (total > 1e-3f) {
            for (float& v : result) {
                v /= total;
            }
            return result;
        }
        constexpr int searchCells = 5;
        float nearest = 1e30f;
        int found = 0;
        result = {};
        const int c0[3] = {int(std::lround(g[0])), int(std::lround(g[1])), int(std::lround(g[2]))};
        for (int k = std::max(c0[2] - searchCells, 0); k <= std::min(c0[2] + searchCells, nz - 1); ++k) {
            for (int j = std::max(c0[1] - searchCells, 0); j <= std::min(c0[1] + searchCells, ny - 1); ++j) {
                for (int i = std::max(c0[0] - searchCells, 0); i <= std::min(c0[0] + searchCells, nx - 1); ++i) {
                    const float d = (i - g[0]) * (i - g[0]) + (j - g[1]) * (j - g[1]) + (k - g[2]) * (k - g[2]);
                    if (d > nearest + 1e-4f || !open(i, j, k)) {
                        continue;
                    }
                    if (d < nearest - 1e-4f) {
                        nearest = d;
                        found = 0;
                        result = {};
                    }
                    const auto& v = velocity_m_s[index(i, j, k)];
                    for (int a = 0; a < 3; ++a) {
                        result[a] += v[a];
                    }
                    ++found;
                }
            }
        }
        if (found == 0) {
            return sampleVelocity(position_m);
        }
        for (float& v : result) {
            v /= float(found);
        }
        return result;
    }
};

/*
    Incompressible Navier-Stokes airflow around the engine test stand, solved on its own thread in step with the
    engine's simulated time. Staggered (MAC) grid of uniform cubic cells: semi-Lagrangian advection (second order
    backtrace), vorticity confinement against the numerical dissipation of the scheme, and a pressure projection
    by red-black successive over-relaxation, warm started from the previous step. Solid obstacles (engine block,
    spinner, the engineer girl's body, the switchable wing behind the engine) are voxelised; the domain floor is
    the stand's deck (free-slip wall) and the other faces are open to the atmosphere (zero pressure,
    zero-gradient velocity).
    The blade element propeller is coupled as an actuator disc: the annulus forces it publishes through the
    PropellerAirflowCoupling are spread over the cells of the disc, and the air velocity averaged over the same
    cells comes back as each annulus' inflow and swirl. The pressure on the engine block's surface gives the
    airflow force and torque on the block. Bodies in the flow (skirt, hair) add their reaction forces.
    Frame: the engine block's, in metres, X forward along the propeller axis, Z up.
*/
class CFD_simulation {
public:
    using Vec3 = std::array<float, 3>;

    // A NACA four-digit section; lengths in chords.
    struct Airfoil {
        float camber = 0.04f;
        float camberPosition = 0.4f;
        float thickness = 0.15f;

        float camberLine(float x) const {
            if (camber <= 0 || camberPosition <= 0 || camberPosition >= 1) {
                return 0;
            }
            const float p = camberPosition;
            return x < p ? camber / (p * p) * (2 * p * x - x * x)
                         : camber / ((1 - p) * (1 - p)) * (1 - 2 * p + 2 * p * x - x * x);
        }

        // Closed trailing edge.
        float halfThickness(float x) const {
            x = std::clamp(x, 0.0f, 1.0f);
            return 5 * thickness * (0.2969f * std::sqrt(x) - 0.126f * x - 0.3516f * x * x + 0.2843f * x * x * x
                                    - 0.1036f * x * x * x * x);
        }
    };

    struct Obstacle {
        enum class Shape { box, capsule, wing, orientedBox, cylinder };
        Shape shape = Shape::box;
        Vec3 a{};                     // box: centre; capsule: one end of the axis; wing: leading edge at one end
        Vec3 b{};                     // box: half extents; capsule, cylinder: other end; wing: leading edge at the other end
        float radius_m = 0;           // capsule; cylinder: the radius at a
        bool partOfEngineBlock = false;
        // Wing: the chord lies in the plane of forward and the up direction (forward x span), the leading edge
        // facing forward into the flow; a positive incidence raises the leading edge.
        float chord_m = 0;
        float incidence_rad = 0;
        Airfoil airfoil{};
        // Switched in and out of the flow together while the solver runs.
        bool switchable = false;
        // Obstacles of a nonzero group are replaced together while the solver runs (see setObstacleGroup).
        int group = 0;
        // Wing: the direction the leading edge faces (square to the span). Oriented box: its local x and y axes
        // (unit, square to each other); a is its centre and b its half extents along them.
        Vec3 forward{1, 0, 0};
        Vec3 side{0, 1, 0};
        float radiusB_m = 0;          // cylinder: the radius at b (a frustum with flat ends)
        // Growth all round in cells; negative: half a cell for wings and oriented boxes, none for the rest.
        float margin_cells = -1;

        // Wings and oriented boxes grow by margin_m all round, so a part thinner than a cell still blocks the flow.
        bool contains(const Vec3& p, float margin_m = 0) const {
            if (shape == Shape::cylinder) {
                const Vec3 axis{b[0] - a[0], b[1] - a[1], b[2] - a[2]};
                const float length = std::sqrt(axis[0] * axis[0] + axis[1] * axis[1] + axis[2] * axis[2]);
                if (!(length > 0)) {
                    return false;
                }
                const Vec3 r{p[0] - a[0], p[1] - a[1], p[2] - a[2]};
                const float along = (r[0] * axis[0] + r[1] * axis[1] + r[2] * axis[2]) / length;
                if (along < -margin_m || along > length + margin_m) {
                    return false;
                }
                const float t = std::clamp(along / length, 0.0f, 1.0f);
                const float r2 = r[0] * r[0] + r[1] * r[1] + r[2] * r[2] - along * along;
                const float reach = radius_m + (radiusB_m - radius_m) * t + margin_m;
                return r2 <= reach * reach;
            }
            if (shape == Shape::orientedBox) {
                const Vec3 r{p[0] - a[0], p[1] - a[1], p[2] - a[2]};
                const Vec3 up{forward[1] * side[2] - forward[2] * side[1], forward[2] * side[0] - forward[0] * side[2],
                              forward[0] * side[1] - forward[1] * side[0]};
                const auto along = [&](const Vec3& axis) { return r[0] * axis[0] + r[1] * axis[1] + r[2] * axis[2]; };
                return std::abs(along(forward)) <= b[0] + margin_m && std::abs(along(side)) <= b[1] + margin_m
                       && std::abs(along(up)) <= b[2] + margin_m;
            }
            if (shape == Shape::wing) {
                const Vec3 axis{b[0] - a[0], b[1] - a[1], b[2] - a[2]};
                const float length = std::sqrt(axis[0] * axis[0] + axis[1] * axis[1] + axis[2] * axis[2]);
                if (!(length > 0) || !(chord_m > 0)) {
                    return false;
                }
                const float along = ((p[0] - a[0]) * axis[0] + (p[1] - a[1]) * axis[1] + (p[2] - a[2]) * axis[2])
                                    / length;
                if (along < -margin_m || along > length + margin_m) {
                    return false;
                }
                const float t = std::clamp(along / length, 0.0f, 1.0f);
                const Vec3 r{p[0] - (a[0] + t * axis[0]), p[1] - (a[1] + t * axis[1]), p[2] - (a[2] + t * axis[2])};
                const Vec3 span{axis[0] / length, axis[1] / length, axis[2] / length};
                const Vec3 up{forward[1] * span[2] - forward[2] * span[1], forward[2] * span[0] - forward[0] * span[2],
                              forward[0] * span[1] - forward[1] * span[0]};
                const float rx = r[0] * forward[0] + r[1] * forward[1] + r[2] * forward[2];
                const float rz = r[0] * up[0] + r[1] * up[1] + r[2] * up[2];
                const float c = std::cos(incidence_rad), s = std::sin(incidence_rad);
                const float x = (-c * rx - s * rz) / chord_m;   // toward the trailing edge
                const float y = (-s * rx + c * rz) / chord_m;   // toward the upper surface
                const float margin = margin_m / chord_m;
                if (x < -margin || x > 1 + margin) {
                    return false;
                }
                const float xc = std::clamp(x, 0.0f, 1.0f);
                const float outside = std::max(0.0f, std::abs(y - airfoil.camberLine(xc)) - airfoil.halfThickness(xc));
                const float beyond = x - xc;
                return outside * outside + beyond * beyond <= margin * margin;
            }
            if (shape == Shape::box) {
                return std::abs(p[0] - a[0]) <= b[0] && std::abs(p[1] - a[1]) <= b[1] && std::abs(p[2] - a[2]) <= b[2];
            }
            const Vec3 axis{b[0] - a[0], b[1] - a[1], b[2] - a[2]};
            const float length2 = axis[0] * axis[0] + axis[1] * axis[1] + axis[2] * axis[2];
            float t = length2 > 0 ? ((p[0] - a[0]) * axis[0] + (p[1] - a[1]) * axis[1] + (p[2] - a[2]) * axis[2])
                                        / length2 : 0.0f;
            t = std::clamp(t, 0.0f, 1.0f);
            float distance2 = 0;
            for (int k = 0; k < 3; ++k) {
                const float d = p[k] - (a[k] + t * axis[k]);
                distance2 += d * d;
            }
            return distance2 <= radius_m * radius_m;
        }
    };

    struct Settings {
        Vec3 domainMin_m{-3, -2, -1.4f};
        Vec3 domainMax_m{2, 2, 2};
        std::size_t targetCellCount = 100'000;
        float airDensity_kg_m3 = 1.225f;
        bool groundAtDomainFloor = true;
        Vec3 blockCentre_m{};         // reference point of the block torque
        std::vector<Obstacle> obstacles;
        // Radiator cores the air passes through, losing lossCoefficient dynamic pressures of the through-flow
        // speed across the core; their drag goes on the block like the pressure on its walls.
        struct Radiator {
            Vec3 centre_m{};
            Vec3 half_m{};            // x: half the core depth along the flow
            float lossCoefficient = 4;
        };
        std::vector<Radiator> radiators;
        float vorticityConfinement_per_s = 2.0f;
        float maxCourant = 4.0f;      // semi-Lagrangian advection stays stable beyond 1
        float maxStep_s = 1.0f / 30;
        unsigned pressureIterations = 36;
        double maxLag_s = 0.15;       // behind the engine by more than this, the solver skips ahead
        // Whether it sends the flow through the disc back to the propeller: only one solver of a coupling may.
        bool publishesDiscFlow = true;
        // At most this many parallel lanes (0: as many as solverLaneCount allows).
        std::size_t maxLanes = 0;
        // Optional freestream normal to the X ends, sampled at solver time.
        float (*axialWind_m_s)(double) = nullptr;
    };

    // Force of the air on a body at a point; the air receives the reaction.
    struct BodyForce {
        Vec3 position_m{};
        Vec3 force_N{};
    };

    explicit CFD_simulation(Settings settings)
        : CFD_simulation(std::move(settings), std::make_shared<PropellerAirflowCoupling>()) {}

    // A solver driven by another one's propeller loads (a coarser one around it, say); it shares its coupling.
    CFD_simulation(Settings settings, std::shared_ptr<PropellerAirflowCoupling> sharedCoupling)
        : s(std::move(settings)), coupling(std::move(sharedCoupling)) {
        if (!coupling) {
            throw std::invalid_argument("CFD needs a propeller coupling");
        }
        const Vec3 size{s.domainMax_m[0] - s.domainMin_m[0], s.domainMax_m[1] - s.domainMin_m[1],
                        s.domainMax_m[2] - s.domainMin_m[2]};
        if (!(size[0] > 0 && size[1] > 0 && size[2] > 0) || s.targetCellCount < 512
            || !(s.airDensity_kg_m3 > 0) || !(s.maxStep_s > 0) || !(s.maxCourant > 0)
            || s.pressureIterations == 0) {
            throw std::invalid_argument("CFD needs a positive domain, density, step and enough cells");
        }
        dx = std::cbrt(size[0] * size[1] * size[2] / float(s.targetCellCount));
        nx = std::max(8, int(std::lround(size[0] / dx)));
        ny = std::max(8, int(std::lround(size[1] / dx)));
        nz = std::max(8, int(std::lround(size[2] / dx)));
        origin = s.domainMin_m;
        const std::size_t cells = std::size_t(nx) * ny * nz;
        lanes.resize(s.maxLanes > 0 ? std::min(s.maxLanes, solverLaneCount()) : solverLaneCount());
        voxelise();
        u.assign(std::size_t(nx + 1) * ny * nz, 0);
        v.assign(std::size_t(nx) * (ny + 1) * nz, 0);
        w.assign(std::size_t(nx) * ny * (nz + 1), 0);
        u0 = u;
        v0 = v;
        w0 = w;
        pressure.assign(cells, 0);
        divergence.assign(cells, 0);
        accel.assign(cells, Vec3{});
        centre.assign(cells, Vec3{});
        vorticity.assign(cells, Vec3{});
        vorticityMagnitude.assign(cells, 0);
    }

    CFD_simulation(const CFD_simulation&) = delete;
    CFD_simulation& operator=(const CFD_simulation&) = delete;
    ~CFD_simulation() { stop(); }

    std::shared_ptr<PropellerAirflowCoupling> getCoupling() const { return coupling; }

    // Runs the solver on its own thread, following the time of the loads the propeller publishes.
    void start() {
        stop();
        stopRequested = false;
        worker = std::thread([this] { run(); });
    }

    void stop() {
        stopRequested = true;
        if (worker.joinable()) {
            worker.join();
        }
    }

    void setAtmosphere(Atmosphere air) { requestedAir.store(air); }
    Atmosphere atmosphere() const { return requestedAir.load(); }

    bool isRunning() const { return worker.joinable(); }

    std::shared_ptr<const AirflowField> getField() const {
        const std::scoped_lock lock(fieldMutex);
        return field;
    }

    // Thread-safe; the solver puts the switchable obstacles (the wing) into the flow or takes them out before its
    // next step. They start in the flow.
    void setSwitchableObstaclesEnabled(bool enabled) { switchableRequested = enabled; }
    bool areSwitchableObstaclesEnabled() const { return switchableRequested; }

    // Thread-safe; before its next step the solver replaces every obstacle of the (nonzero) group with these and
    // voxelises the domain again. The air in the cells a moved obstacle now fills stops; the cells it left open
    // start from rest.
    void setObstacleGroup(int group, std::vector<Obstacle> obstacles) {
        if (group == 0) {
            throw std::invalid_argument("Group 0 holds the fixed obstacles");
        }
        for (auto& obstacle : obstacles) {
            obstacle.group = group;
        }
        const std::scoped_lock lock(obstacleMutex);
        std::erase_if(pendingGroups, [&](const auto& pending) { return pending.first == group; });
        pendingGroups.emplace_back(group, std::move(obstacles));
        groupsPending = true;
    }

    // Unique to this solver among all made in the process, unlike its address.
    std::uint64_t getInstanceId() const { return instanceId; }

    // Thread-safe; the forces stay applied until replaced.
    void setBodyForces(std::vector<BodyForce> forces) {
        const std::scoped_lock lock(bodyMutex);
        bodyForces = std::move(forces);
    }

    // Single-threaded step for tests and tools: advances by dt and publishes the flow at the loads' time.
    void step(const PropellerAirflowCoupling::DiscLoads& loads, float dt) {
        if (isRunning()) {
            throw std::logic_error("Stop the CFD thread before stepping it manually");
        }
        advance(loads, dt, loads.time_s);
        time_s = loads.time_s;
    }

    double getSimulatedTime_s() const { return publishedTime_s.load(); }
    float getStepRate_Hz() const { return stepRate_Hz.load(); }
    double getSkippedTime_s() const { return skippedTime_s.load(); }
    float getCellSize_m() const { return dx; }
    std::array<int, 3> getGridSize() const { return {nx, ny, nz}; }

    // Largest |div u| * dx over the fluid cells after the last projection (m/s).
    float getMaxDivergence_m_s() const {
        float largest = 0;
        for (int k = 0; k < nz; ++k) {
            for (int j = 0; j < ny; ++j) {
                for (int i = 0; i < nx; ++i) {
                    if (!solid[cell(i, j, k)]) {
                        largest = std::max(largest, std::abs(cellDivergence(i, j, k)) * dx);
                    }
                }
            }
        }
        return largest;
    }

private:
    std::size_t cell(int i, int j, int k) const { return std::size_t(i + nx * (j + ny * k)); }

    /*
        Runs body(k) for k in [first, last) on the standard parallel algorithms' worker threads. Only lanes
        tasks run at once, each pulling the next z-slice from a shared counter: the solver leaves CPU cores free
        for the engine's work thread and the audio, which must keep up with real time (an all-core solver
        starves them and the sound stutters).
    */
    template <class Body>
    void forSlices(int first, int last, Body&& body) const {
        if (last <= first) {
            return;
        }
        std::atomic<int> next{first};
        const auto laneCount = std::min<std::size_t>(lanes.size(), std::size_t(last - first));
        std::for_each(std::execution::par, lanes.begin(), lanes.begin() + std::ptrdiff_t(laneCount), [&](int) {
            for (int k = next++; k < last; k = next++) {
                body(k);
            }
        });
    }

    // Parallel lanes of the solver: the hardware threads minus about four for the engine, the audio, the GUI
    // and the 3D view, at least one.
    static std::size_t solverLaneCount() {
        const unsigned hardware = std::thread::hardware_concurrency();
        return hardware > 5 ? std::size_t(hardware - 4) : std::size_t(std::max(1u, hardware / 2));
    }
    std::size_t uIndex(int i, int j, int k) const { return std::size_t(i + (nx + 1) * (j + ny * k)); }
    std::size_t vIndex(int i, int j, int k) const { return std::size_t(i + nx * (j + (ny + 1) * k)); }
    std::size_t wIndex(int i, int j, int k) const { return std::size_t(i + nx * (j + ny * k)); }

    Vec3 cellCentre(int i, int j, int k) const {
        return {origin[0] + (float(i) + 0.5f) * dx, origin[1] + (float(j) + 0.5f) * dx,
                origin[2] + (float(k) + 0.5f) * dx};
    }

    bool isSolid(int i, int j, int k) const { return solid[cell(i, j, k)] != 0; }

    void voxelise() {
        solid.assign(std::size_t(nx) * ny * nz, 0);
        forSlices(0, nz, [&](int k) {
            for (int j = 0; j < ny; ++j) {
                for (int i = 0; i < nx; ++i) {
                    const Vec3 centre = cellCentre(i, j, k);
                    for (const auto& obstacle : s.obstacles) {
                        if (obstacle.switchable && !switchableApplied) {
                            continue;
                        }
                        const bool thin = obstacle.shape == Obstacle::Shape::wing
                                          || obstacle.shape == Obstacle::Shape::orientedBox;
                        const float margin = obstacle.margin_cells >= 0 ? obstacle.margin_cells
                                                                        : thin ? 0.5f : 0.0f;
                        if (obstacle.contains(centre, margin * dx)) {
                            auto& flag = solid[cell(i, j, k)];
                            flag = std::max<std::uint8_t>(flag, obstacle.partOfEngineBlock ? 2 : 1);
                        }
                    }
                }
            }
        });
        collectRadiatorFaces();
    }

    /*
        The faces inside each radiator core, at least one layer of u faces deep however thin the core. Its cells
        stay open to the air whatever obstacle overlaps them.
    */
    void collectRadiatorFaces() {
        radiatorFaces.clear();
        for (const auto& radiator : s.radiators) {
            RadiatorFaces faces;
            faces.depth_m = std::max(2 * radiator.half_m[0], dx);
            faces.lossCoefficient = radiator.lossCoefficient;
            const float reachX = std::max(radiator.half_m[0], 0.5f * dx);
            const auto inside = [&](float x, float y, float z) {
                return std::abs(x - radiator.centre_m[0]) <= reachX
                       && std::abs(y - radiator.centre_m[1]) <= radiator.half_m[1]
                       && std::abs(z - radiator.centre_m[2]) <= radiator.half_m[2];
            };
            for (int k = 0; k <= nz; ++k) {
                for (int j = 0; j <= ny; ++j) {
                    for (int i = 0; i <= nx; ++i) {
                        const float x = origin[0] + float(i) * dx, y = origin[1] + float(j) * dx;
                        const float z = origin[2] + float(k) * dx;
                        const float xc = x + 0.5f * dx, yc = y + 0.5f * dx, zc = z + 0.5f * dx;
                        if (i < nx && j < ny && k < nz && inside(xc, yc, zc)) {
                            solid[cell(i, j, k)] = 0;
                        }
                        if (j < ny && k < nz && inside(x, yc, zc)) {
                            faces.u.push_back(uIndex(i, j, k));
                            faces.uPosition.push_back({x, yc, zc});
                        }
                        if (i < nx && k < nz && inside(xc, y, zc)) {
                            faces.v.push_back(vIndex(i, j, k));
                        }
                        if (i < nx && j < ny && inside(xc, yc, z)) {
                            faces.w.push_back(wIndex(i, j, k));
                        }
                    }
                }
            }
            radiatorFaces.push_back(std::move(faces));
        }
    }

    /*
        The pressure loss of the radiator cores, implicit so it stays stable at any step: K dynamic pressures
        over the core depth D slow the air through it as du/dt = -K u |u| / (2 D). The fins also straighten the
        flow, damping the cross components harder. The momentum the air loses pushes on the block.
    */
    void applyRadiatorLoss(float dt) {
        radiatorForce = {};
        radiatorTorque = {};
        const float cellMass = s.airDensity_kg_m3 * dx * dx * dx;
        for (const auto& faces : radiatorFaces) {
            const float gain = dt * faces.lossCoefficient / (2 * faces.depth_m);
            for (std::size_t n = 0; n < faces.u.size(); ++n) {
                float& value = u[faces.u[n]];
                const float before = value;
                value /= 1 + gain * std::abs(value);
                const float force = cellMass * (before - value) / dt;
                const Vec3& p = faces.uPosition[n];
                radiatorForce[0] += force;
                radiatorTorque[1] += (p[2] - s.blockCentre_m[2]) * force;
                radiatorTorque[2] -= (p[1] - s.blockCentre_m[1]) * force;
            }
            for (const auto index : faces.v) {
                v[index] /= 1 + 4 * gain * (std::abs(v[index]) + 1);
            }
            for (const auto index : faces.w) {
                w[index] /= 1 + 4 * gain * (std::abs(w[index]) + 1);
            }
        }
    }

    // Mean air speed through the radiator cores (m/s), or -1 without radiators.
    float radiatorAirSpeed() const {
        double sum = 0;
        std::size_t count = 0;
        for (const auto& faces : radiatorFaces) {
            for (const auto index : faces.u) {
                sum += u[index];
            }
            count += faces.u.size();
        }
        return count > 0 ? float(std::abs(sum) / double(count)) : -1.0f;
    }

    // Trilinear sample of a staggered component on its lattice of sx * sy * sz nodes, in node coordinates.
    static float sampleLattice(const std::vector<float>& f, int sx, int sy, int sz, float gx, float gy, float gz) {
        gx = std::clamp(gx, 0.0f, float(sx - 1));
        gy = std::clamp(gy, 0.0f, float(sy - 1));
        gz = std::clamp(gz, 0.0f, float(sz - 1));
        const int i = std::min(int(gx), sx - 2), j = std::min(int(gy), sy - 2), k = std::min(int(gz), sz - 2);
        const float fx = gx - float(i), fy = gy - float(j), fz = gz - float(k);
        const std::size_t base = std::size_t(i + sx * (j + sy * k));
        const std::size_t sxy = std::size_t(sx) * sy;
        const auto lerp = [](float a, float b, float t) { return a + (b - a) * t; };
        const float c00 = lerp(f[base], f[base + 1], fx);
        const float c10 = lerp(f[base + sx], f[base + sx + 1], fx);
        const float c01 = lerp(f[base + sxy], f[base + sxy + 1], fx);
        const float c11 = lerp(f[base + sxy + sx], f[base + sxy + sx + 1], fx);
        return lerp(lerp(c00, c10, fy), lerp(c01, c11, fy), fz);
    }

    // Previous step's velocity in cells per second at a point in cell coordinates (cell corners on integers).
    Vec3 previousVelocity(float x, float y, float z) const {
        return {sampleLattice(u0, nx + 1, ny, nz, x, y - 0.5f, z - 0.5f),
                sampleLattice(v0, nx, ny + 1, nz, x - 0.5f, y, z - 0.5f),
                sampleLattice(w0, nx, ny, nz + 1, x - 0.5f, y - 0.5f, z)};
    }

    // Second order backtrace of the point (x, y, z), in cell coordinates, with velocities scaled to cells/s.
    Vec3 backtrace(float x, float y, float z, float dt) const {
        const float scale = dt / dx;
        const Vec3 first = previousVelocity(x, y, z);
        const Vec3 mid = previousVelocity(x - 0.5f * scale * first[0], y - 0.5f * scale * first[1],
                                          z - 0.5f * scale * first[2]);
        return {x - scale * mid[0], y - scale * mid[1], z - scale * mid[2]};
    }

    // A departure point beyond an open face (every face but the floor with ground) lies in ambient air.
    bool fromAmbientAir(const Vec3& p) const {
        return p[0] < 0 || p[0] > float(nx) || p[1] < 0 || p[1] > float(ny) || p[2] > float(nz)
               || (p[2] < 0 && !s.groundAtDomainFloor);
    }

    /*
        Semi-Lagrangian advection. Only air entering through the X ends brings in the axial breeze.
        Outflow carries the inner velocity out (zero gradient). Reusing old face speeds for inflow would let the inflow
        faces keep whatever speed they once had, so the propeller could keep accelerating the air it re-ingests.
    */
    void advect(float dt, float wind) {
        // Start in the existing breeze rather than waiting for still air
        // to backtrace outside the domain. Do not overwrite the wake later.
        if (previousStep_s == 0 && wind != 0) {
            std::fill(u.begin(), u.end(), wind);
            enforceWalls();
        }
        u0.swap(u);
        v0.swap(v);
        w0.swap(w);
        forSlices(0, nz, [&](int k) {
            for (int j = 0; j < ny; ++j) {
                for (int i = 0; i <= nx; ++i) {
                    const auto p = backtrace(float(i), float(j) + 0.5f, float(k) + 0.5f, dt);
                    u[uIndex(i, j, k)] = fromAmbientAir(p)
                        ? (p[0] < 0 || p[0] > float(nx) ? wind : 0.f)
                        : sampleLattice(u0, nx + 1, ny, nz, p[0], p[1] - 0.5f, p[2] - 0.5f);
                }
            }
        });
        forSlices(0, nz, [&](int k) {
            for (int j = 0; j <= ny; ++j) {
                for (int i = 0; i < nx; ++i) {
                    const auto p = backtrace(float(i) + 0.5f, float(j), float(k) + 0.5f, dt);
                    v[vIndex(i, j, k)] = fromAmbientAir(p) ? 0.0f
                        : sampleLattice(v0, nx, ny + 1, nz, p[0] - 0.5f, p[1], p[2] - 0.5f);
                }
            }
        });
        forSlices(0, nz + 1, [&](int k) {
            for (int j = 0; j < ny; ++j) {
                for (int i = 0; i < nx; ++i) {
                    const auto p = backtrace(float(i) + 0.5f, float(j) + 0.5f, float(k), dt);
                    w[wIndex(i, j, k)] = fromAmbientAir(p) ? 0.0f
                        : sampleLattice(w0, nx, ny, nz + 1, p[0] - 0.5f, p[1] - 0.5f, p[2]);
                }
            }
        });
    }

    void updateCentreVelocity() {
        forSlices(0, nz, [&](int k) {
            for (int j = 0; j < ny; ++j) {
                for (int i = 0; i < nx; ++i) {
                    centre[cell(i, j, k)] = {0.5f * (u[uIndex(i, j, k)] + u[uIndex(i + 1, j, k)]),
                                             0.5f * (v[vIndex(i, j, k)] + v[vIndex(i, j + 1, k)]),
                                             0.5f * (w[wIndex(i, j, k)] + w[wIndex(i, j, k + 1)])};
                }
            }
        });
    }

    // Fedkiw's vorticity confinement: pushes the flow around the vortex cores the advection smears out.
    void addVorticityConfinement() {
        if (s.vorticityConfinement_per_s <= 0) {
            return;
        }
        updateCentreVelocity();
        const float inverse = 0.5f / dx;
        std::fill(vorticityMagnitude.begin(), vorticityMagnitude.end(), 0.0f);
        forSlices(1, std::max(nz - 1, 1), [&](int k) {
            for (int j = 1; j < ny - 1; ++j) {
                for (int i = 1; i < nx - 1; ++i) {
                    const auto& xp = centre[cell(i + 1, j, k)];
                    const auto& xm = centre[cell(i - 1, j, k)];
                    const auto& yp = centre[cell(i, j + 1, k)];
                    const auto& ym = centre[cell(i, j - 1, k)];
                    const auto& zp = centre[cell(i, j, k + 1)];
                    const auto& zm = centre[cell(i, j, k - 1)];
                    const Vec3 omega{((yp[2] - ym[2]) - (zp[1] - zm[1])) * inverse,
                                     ((zp[0] - zm[0]) - (xp[2] - xm[2])) * inverse,
                                     ((xp[1] - xm[1]) - (yp[0] - ym[0])) * inverse};
                    vorticity[cell(i, j, k)] = omega;
                    vorticityMagnitude[cell(i, j, k)] = std::sqrt(omega[0] * omega[0] + omega[1] * omega[1]
                                                                  + omega[2] * omega[2]);
                }
            }
        });
        forSlices(2, std::max(nz - 2, 2), [&](int k) {
            for (int j = 2; j < ny - 2; ++j) {
                for (int i = 2; i < nx - 2; ++i) {
                    const std::size_t c = cell(i, j, k);
                    if (solid[c]) {
                        continue;
                    }
                    const Vec3 gradient{vorticityMagnitude[cell(i + 1, j, k)] - vorticityMagnitude[cell(i - 1, j, k)],
                                        vorticityMagnitude[cell(i, j + 1, k)] - vorticityMagnitude[cell(i, j - 1, k)],
                                        vorticityMagnitude[cell(i, j, k + 1)] - vorticityMagnitude[cell(i, j, k - 1)]};
                    const float length = std::sqrt(gradient[0] * gradient[0] + gradient[1] * gradient[1]
                                                   + gradient[2] * gradient[2]);
                    if (length < 1e-6f) {
                        continue;
                    }
                    const Vec3 n{gradient[0] / length, gradient[1] / length, gradient[2] / length};
                    const auto& o = vorticity[c];
                    const float strength = s.vorticityConfinement_per_s * dx;
                    accel[c][0] += strength * (n[1] * o[2] - n[2] * o[1]);
                    accel[c][1] += strength * (n[2] * o[0] - n[0] * o[2]);
                    accel[c][2] += strength * (n[0] * o[1] - n[1] * o[0]);
                }
            }
        });
    }

    // Disc cells and the tent weights that tie them to the propeller's annuli.
    struct DiscEntry {
        std::size_t cell;
        std::size_t station;
        float weight;
        float tangentY, tangentZ;     // e_theta at the cell
    };

    void prepareDisc(const PropellerAirflowCoupling::DiscLoads& loads) {
        if (loads.radius_m == discRadii && loads.hubX_m == discHubX_m) {
            return;
        }
        discRadii = loads.radius_m;
        discHubX_m = loads.hubX_m;
        disc.clear();
        stationWeight.assign(discRadii.size(), 0.0f);
        const std::size_t count = discRadii.size();
        if (count == 0) {
            return;
        }
        const float halfThickness = 1.5f * dx;
        const float inner = discRadii.front() - 0.5f * loads.width_m.front();
        const float outer = discRadii.back() + 0.5f * loads.width_m.back();
        for (int k = 0; k < nz; ++k) {
            for (int j = 0; j < ny; ++j) {
                for (int i = 0; i < nx; ++i) {
                    const Vec3 c = cellCentre(i, j, k);
                    const float axial = 1 - std::abs(c[0] - discHubX_m) / halfThickness;
                    const float r = std::hypot(c[1], c[2]);
                    if (axial <= 0 || r < inner || r > outer || r <= 0 || solid[cell(i, j, k)]) {
                        continue;
                    }
                    const auto add = [&](std::size_t station, float tent) {
                        if (tent > 0) {
                            disc.push_back({cell(i, j, k), station, tent * axial, -c[2] / r, c[1] / r});
                            stationWeight[station] += tent * axial;
                        }
                    };
                    if (r <= discRadii.front()) {
                        add(0, 1);
                    } else if (r >= discRadii.back()) {
                        add(count - 1, 1);
                    } else {
                        const auto upper = std::size_t(std::upper_bound(discRadii.begin(), discRadii.end(), r)
                                                       - discRadii.begin());
                        const float t = (r - discRadii[upper - 1]) / (discRadii[upper] - discRadii[upper - 1]);
                        add(upper - 1, 1 - t);
                        add(upper, t);
                    }
                }
            }
        }
        // On a coarse grid some annuli hold no cell centre: their loads go to the nearest annulus that does.
        stationTarget.assign(count, 0);
        for (std::size_t station = 0; station < count; ++station) {
            std::size_t best = station;
            float nearest = 1e30f;
            for (std::size_t other = 0; other < count; ++other) {
                const float d = std::abs(discRadii[other] - discRadii[station]);
                if (stationWeight[other] > 0 && d < nearest) {
                    nearest = d;
                    best = other;
                }
            }
            stationTarget[station] = best;
        }
    }

    void addDiscForces(const PropellerAirflowCoupling::DiscLoads& loads) {
        if (loads.axialForce_N.size() != discRadii.size() || loads.tangentialForce_N.size() != discRadii.size()) {
            return;
        }
        const float cellMass = s.airDensity_kg_m3 * dx * dx * dx;
        std::vector<float> axialForce(discRadii.size(), 0.0f), tangentialForce(discRadii.size(), 0.0f);
        for (std::size_t station = 0; station < discRadii.size(); ++station) {
            const std::size_t target = station < stationTarget.size() ? stationTarget[station] : station;
            axialForce[target] += loads.axialForce_N[station];
            tangentialForce[target] += loads.tangentialForce_N[station];
        }
        for (const auto& entry : disc) {
            const float total = stationWeight[entry.station];
            if (total <= 0) {
                continue;
            }
            const float share = entry.weight / total / cellMass;
            const float axial = axialForce[entry.station] * share;
            const float tangential = tangentialForce[entry.station] * share;
            auto& a = accel[entry.cell];
            a[0] += axial;
            a[1] += tangential * entry.tangentY;
            a[2] += tangential * entry.tangentZ;
        }
    }

    void addBodyForces() {
        std::vector<BodyForce> forces;
        {
            const std::scoped_lock lock(bodyMutex);
            forces = bodyForces;
        }
        const float cellMass = s.airDensity_kg_m3 * dx * dx * dx;
        for (const auto& force : forces) {
            const int i = int(std::floor((force.position_m[0] - origin[0]) / dx));
            const int j = int(std::floor((force.position_m[1] - origin[1]) / dx));
            const int k = int(std::floor((force.position_m[2] - origin[2]) / dx));
            if (i < 0 || j < 0 || k < 0 || i >= nx || j >= ny || k >= nz || isSolid(i, j, k)) {
                continue;
            }
            auto& a = accel[cell(i, j, k)];
            for (int axis = 0; axis < 3; ++axis) {
                a[axis] -= force.force_N[axis] / cellMass;
            }
        }
    }

    // Each cell's acceleration goes half to each of its two faces per axis; each face gathers from its two cells,
    // so the slices never write to the same face.
    void applyAccelerations(float dt) {
        const float h = 0.5f * dt;
        forSlices(0, nz + 1, [&](int k) {
            for (int j = 0; j <= ny; ++j) {
                for (int i = 0; i <= nx; ++i) {
                    const bool inX = i < nx, inY = j < ny, inZ = k < nz;
                    if (inY && inZ) {
                        u[uIndex(i, j, k)] += h * ((i > 0 ? accel[cell(i - 1, j, k)][0] : 0.0f)
                                                   + (inX ? accel[cell(i, j, k)][0] : 0.0f));
                    }
                    if (inX && inZ) {
                        v[vIndex(i, j, k)] += h * ((j > 0 ? accel[cell(i, j - 1, k)][1] : 0.0f)
                                                   + (inY ? accel[cell(i, j, k)][1] : 0.0f));
                    }
                    if (inX && inY) {
                        w[wIndex(i, j, k)] += h * ((k > 0 ? accel[cell(i, j, k - 1)][2] : 0.0f)
                                                   + (inZ ? accel[cell(i, j, k)][2] : 0.0f));
                    }
                }
            }
        });
    }

    // Faces touching a solid cell, and the floor, carry no flow.
    void enforceWalls() {
        for (int k = 0; k < nz; ++k) {
            for (int j = 0; j < ny; ++j) {
                for (int i = 0; i < nx; ++i) {
                    if (!isSolid(i, j, k)) {
                        continue;
                    }
                    u[uIndex(i, j, k)] = u[uIndex(i + 1, j, k)] = 0;
                    v[vIndex(i, j, k)] = v[vIndex(i, j + 1, k)] = 0;
                    w[wIndex(i, j, k)] = w[wIndex(i, j, k + 1)] = 0;
                }
            }
        }
        if (s.groundAtDomainFloor) {
            for (int j = 0; j < ny; ++j) {
                for (int i = 0; i < nx; ++i) {
                    w[wIndex(i, j, 0)] = 0;
                }
            }
        }
    }

    float cellDivergence(int i, int j, int k) const {
        return (u[uIndex(i + 1, j, k)] - u[uIndex(i, j, k)] + v[vIndex(i, j + 1, k)] - v[vIndex(i, j, k)]
                + w[wIndex(i, j, k + 1)] - w[wIndex(i, j, k)]) / dx;
    }

    /*
        Solves sum over the open faces of (p - p_neighbour) = -div * dx^2 for the kinematic pressure p (pressure
        * dt / density): neighbours outside an open boundary hold p = 0, solid neighbours and the floor are
        closed. Then subtracts the pressure gradient from every open face.
    */
    void project(float dt) {
        forSlices(0, nz, [&](int k) {
            for (int j = 0; j < ny; ++j) {
                for (int i = 0; i < nx; ++i) {
                    divergence[cell(i, j, k)] = isSolid(i, j, k) ? 0.0f : cellDivergence(i, j, k);
                }
            }
        });
        if (previousStep_s > 0) {
            const float scale = dt / previousStep_s;
            for (auto& p : pressure) {
                p *= scale;
            }
        }
        const float dx2 = dx * dx;
        constexpr float overRelaxation = 1.8f;
        // Red-black: a cell's neighbours all have the other colour, so one colour's slices update independently.
        for (unsigned iteration = 0; iteration < s.pressureIterations; ++iteration) {
            for (int colour = 0; colour < 2; ++colour) {
                forSlices(0, nz, [&](int k) {
                    for (int j = 0; j < ny; ++j) {
                        for (int i = (j + k + colour) & 1; i < nx; i += 2) {
                            const std::size_t c = cell(i, j, k);
                            if (solid[c]) {
                                continue;
                            }
                            float sum = 0;
                            int open = 0;
                            const auto neighbour = [&](bool inside, std::size_t n) {
                                if (!inside) {
                                    ++open;
                                } else if (!solid[n]) {
                                    sum += pressure[n];
                                    ++open;
                                }
                            };
                            neighbour(i > 0, c - 1);
                            neighbour(i < nx - 1, c + 1);
                            neighbour(j > 0, c - std::size_t(nx));
                            neighbour(j < ny - 1, c + std::size_t(nx));
                            if (k > 0) {
                                neighbour(true, c - std::size_t(nx) * ny);
                            } else if (!s.groundAtDomainFloor) {
                                ++open;
                            }
                            neighbour(k < nz - 1, c + std::size_t(nx) * ny);
                            if (open > 0) {
                                const float target = (sum - divergence[c] * dx2) / float(open);
                                pressure[c] += overRelaxation * (target - pressure[c]);
                            }
                        }
                    }
                });
            }
        }
        const auto p = [&](int i, int j, int k) { return pressure[cell(i, j, k)]; };
        forSlices(0, nz, [&](int k) {
            for (int j = 0; j < ny; ++j) {
                for (int i = 0; i <= nx; ++i) {
                    if ((i > 0 && isSolid(i - 1, j, k)) || (i < nx && isSolid(i, j, k))) {
                        continue;
                    }
                    u[uIndex(i, j, k)] -= ((i < nx ? p(i, j, k) : 0.0f) - (i > 0 ? p(i - 1, j, k) : 0.0f)) / dx;
                }
            }
        });
        forSlices(0, nz, [&](int k) {
            for (int j = 0; j <= ny; ++j) {
                for (int i = 0; i < nx; ++i) {
                    if ((j > 0 && isSolid(i, j - 1, k)) || (j < ny && isSolid(i, j, k))) {
                        continue;
                    }
                    v[vIndex(i, j, k)] -= ((j < ny ? p(i, j, k) : 0.0f) - (j > 0 ? p(i, j - 1, k) : 0.0f)) / dx;
                }
            }
        });
        forSlices(0, nz + 1, [&](int k) {
            for (int j = 0; j < ny; ++j) {
                for (int i = 0; i < nx; ++i) {
                    if ((k == 0 && s.groundAtDomainFloor) || (k > 0 && isSolid(i, j, k - 1))
                        || (k < nz && isSolid(i, j, k))) {
                        continue;
                    }
                    w[wIndex(i, j, k)] -= ((k < nz ? p(i, j, k) : 0.0f) - (k > 0 ? p(i, j, k - 1) : 0.0f)) / dx;
                }
            }
        });
        previousStep_s = dt;
    }

    float maxFaceSpeed() const {
        float largest = 0;
        for (const auto* f : {&u, &v, &w}) {
            for (const float value : *f) {
                largest = std::max(largest, std::abs(value));
            }
        }
        return largest;
    }

    void resetFlow() {
        std::fill(u.begin(), u.end(), 0.0f);
        std::fill(v.begin(), v.end(), 0.0f);
        std::fill(w.begin(), w.end(), 0.0f);
        std::fill(pressure.begin(), pressure.end(), 0.0f);
        previousStep_s = 0;
    }

    void publish(const PropellerAirflowCoupling::DiscLoads& loads, double flowTime_s, float dt) {
        updateCentreVelocity();
        PropellerAirflowCoupling::DiscFlow flow;
        flow.time_s = flowTime_s;
        const std::size_t count = discRadii.size();
        flow.axial_m_s.assign(count, 0.0f);
        flow.tangential_m_s.assign(count, 0.0f);
        for (const auto& entry : disc) {
            const auto& c = centre[entry.cell];
            flow.axial_m_s[entry.station] += entry.weight * c[0];
            flow.tangential_m_s[entry.station] += entry.weight * (c[1] * entry.tangentY + c[2] * entry.tangentZ);
        }
        for (std::size_t station = 0; station < count; ++station) {
            if (stationWeight[station] > 0) {
                flow.axial_m_s[station] /= stationWeight[station];
                flow.tangential_m_s[station] /= stationWeight[station];
            }
        }
        // Pressure on every face between an engine block cell and the air.
        const float toPascal = s.airDensity_kg_m3 / dt;
        const float area = dx * dx;
        for (int k = 0; k < nz; ++k) {
            for (int j = 0; j < ny; ++j) {
                for (int i = 0; i < nx; ++i) {
                    if (solid[cell(i, j, k)] != 2) {
                        continue;
                    }
                    const Vec3 c = cellCentre(i, j, k);
                    const int offsets[6][3] = {{1, 0, 0}, {-1, 0, 0}, {0, 1, 0}, {0, -1, 0}, {0, 0, 1}, {0, 0, -1}};
                    for (const auto& o : offsets) {
                        const int a = i + o[0], b = j + o[1], d = k + o[2];
                        if (a < 0 || b < 0 || d < 0 || a >= nx || b >= ny || d >= nz || isSolid(a, b, d)) {
                            continue;
                        }
                        const float pressure_Pa = pressure[cell(a, b, d)] * toPascal;
                        const Vec3 force{-pressure_Pa * area * float(o[0]), -pressure_Pa * area * float(o[1]),
                                         -pressure_Pa * area * float(o[2])};
                        const Vec3 arm{c[0] + 0.5f * dx * float(o[0]) - s.blockCentre_m[0],
                                       c[1] + 0.5f * dx * float(o[1]) - s.blockCentre_m[1],
                                       c[2] + 0.5f * dx * float(o[2]) - s.blockCentre_m[2]};
                        for (int axis = 0; axis < 3; ++axis) {
                            flow.blockForce_N[axis] += force[axis];
                        }
                        flow.blockTorque_Nm[0] += arm[1] * force[2] - arm[2] * force[1];
                        flow.blockTorque_Nm[1] += arm[2] * force[0] - arm[0] * force[2];
                        flow.blockTorque_Nm[2] += arm[0] * force[1] - arm[1] * force[0];
                    }
                }
            }
        }
        for (int axis = 0; axis < 3; ++axis) {
            flow.blockForce_N[axis] += radiatorForce[axis];
            flow.blockTorque_Nm[axis] += radiatorTorque[axis];
        }
        flow.radiatorAirSpeed_m_s = radiatorAirSpeed();
        if (count > 0 && loads.time_s >= 0 && s.publishesDiscFlow) {
            coupling->publishFlow(flow);
        }

        auto snapshot = std::make_shared<AirflowField>();
        snapshot->time_s = flowTime_s;
        snapshot->origin_m = origin;
        snapshot->cell_m = dx;
        snapshot->nx = nx;
        snapshot->ny = ny;
        snapshot->nz = nz;
        snapshot->velocity_m_s = centre;
        snapshot->ambientPressure_Pa = ambientPressure_Pa;
        snapshot->density_kg_m3 = s.airDensity_kg_m3;
        snapshot->pressure_Pa.resize(pressure.size());
        for (std::size_t c = 0; c < pressure.size(); ++c) {
            snapshot->pressure_Pa[c] = pressure[c] * toPascal;
        }
        snapshot->solid = solid;
        {
            const std::scoped_lock lock(fieldMutex);
            field = std::move(snapshot);
        }
        publishedTime_s = flowTime_s;
    }

    void advance(const PropellerAirflowCoupling::DiscLoads& loads, float dt, double flowTime_s) {
        bool revoxelise = false;
        if (const bool requested = switchableRequested; requested != switchableApplied) {
            // The walls enforced below stop the air in the cells the wing now fills.
            switchableApplied = requested;
            revoxelise = true;
        }
        if (groupsPending) {
            std::vector<std::pair<int, std::vector<Obstacle>>> groups;
            {
                const std::scoped_lock lock(obstacleMutex);
                groups = std::exchange(pendingGroups, {});
                groupsPending = false;
            }
            for (auto& [group, obstacles] : groups) {
                std::erase_if(s.obstacles, [group](const Obstacle& obstacle) { return obstacle.group == group; });
                s.obstacles.insert(s.obstacles.end(), obstacles.begin(), obstacles.end());
            }
            revoxelise = true;
        }
        if (revoxelise) {
            voxelise();
        }
        // Change density only between whole solver steps. Pressure projection
        // uses gauge pressure, never an absolute pressure gradient at the edge.
        if (const auto air = atmosphere(); air.pressure_kPa > 0) {
            s.airDensity_kg_m3 = air.density();
            ambientPressure_Pa = 1000 * air.pressure_kPa;
        }
        prepareDisc(loads);
        advect(dt, s.axialWind_m_s ? s.axialWind_m_s(flowTime_s) : 0.f);
        std::fill(accel.begin(), accel.end(), Vec3{});
        addVorticityConfinement();
        addDiscForces(loads);
        addBodyForces();
        applyAccelerations(dt);
        applyRadiatorLoss(dt);
        enforceWalls();
        project(dt);
        if (!std::isfinite(maxFaceSpeed())) {
            resetFlow();
        }
        publish(loads, flowTime_s, dt);
    }

    void run() {
        PropellerAirflowCoupling::DiscLoads loads;
        std::uint64_t version = 0;
        bool haveLoads = false;
        auto previousStep = std::chrono::steady_clock::now();
        while (!stopRequested) {
            if (coupling->readLoads(loads, version)) {
                // A new engine starts its clock again; discard the previous wake.
                if (haveLoads && loads.time_s + 1e-9 < time_s - s.maxLag_s) {
                    resetFlow();
                    time_s = loads.time_s;
                }
                haveLoads = true;
            }
            if (!haveLoads || loads.time_s < 0) {
                std::this_thread::sleep_for(std::chrono::milliseconds(2));
                continue;
            }
            if (time_s < 0) {
                time_s = loads.time_s;
            }
            double lag = loads.time_s - time_s;
            if (lag > s.maxLag_s) {
                skippedTime_s = skippedTime_s.load() + (lag - s.maxStep_s);
                time_s = loads.time_s - s.maxStep_s;
                lag = s.maxStep_s;
            }
            if (lag < 1e-4) {
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
                continue;
            }
            const float speed = maxFaceSpeed();
            float dt = std::min(float(lag), s.maxStep_s);
            if (speed > 0) {
                dt = std::min(dt, s.maxCourant * dx / speed);
            }
            advance(loads, dt, time_s + dt);
            time_s += dt;
            const auto now = std::chrono::steady_clock::now();
            const float elapsed = std::chrono::duration<float>(now - previousStep).count();
            previousStep = now;
            if (elapsed > 0) {
                const float rate = stepRate_Hz.load();
                stepRate_Hz = rate + 0.1f * (1 / elapsed - rate);
            }
        }
    }

    std::atomic<Atmosphere> requestedAir{Atmosphere{0, 15}};
    float ambientPressure_Pa = 101325;
    Settings s;
    std::shared_ptr<PropellerAirflowCoupling> coupling;
    float dx = 1;
    int nx = 0, ny = 0, nz = 0;
    Vec3 origin{};
    std::vector<std::uint8_t> solid;  // 0 air, 1 obstacle, 2 engine block
    std::vector<float> u, v, w, u0, v0, w0;
    std::vector<float> pressure;      // kinematic: pressure * dt / density
    std::vector<float> divergence;
    std::vector<Vec3> accel;
    std::vector<Vec3> centre;
    std::vector<Vec3> vorticity;
    std::vector<float> vorticityMagnitude;
    float previousStep_s = 0;

    struct RadiatorFaces {
        std::vector<std::size_t> u, v, w;
        std::vector<Vec3> uPosition;
        float depth_m = 0;
        float lossCoefficient = 0;
    };
    std::vector<RadiatorFaces> radiatorFaces;
    Vec3 radiatorForce{}, radiatorTorque{};

    std::vector<float> discRadii;
    float discHubX_m = 0;
    std::vector<DiscEntry> disc;
    std::vector<float> stationWeight;
    std::vector<std::size_t> stationTarget;

    double time_s = -1;
    std::atomic<double> publishedTime_s{-1};
    std::atomic<float> stepRate_Hz{0};
    std::atomic<double> skippedTime_s{0};
    std::atomic<bool> stopRequested{false};
    std::atomic<bool> switchableRequested{true};
    bool switchableApplied = true;
    std::atomic<bool> groupsPending{false};
    std::vector<std::pair<int, std::vector<Obstacle>>> pendingGroups;
    mutable std::mutex obstacleMutex;
    const std::uint64_t instanceId = [] {
        static std::atomic<std::uint64_t> made{0};
        return ++made;
    }();
    std::thread worker;
    std::vector<int> lanes;           // one element per parallel task of forSlices

    mutable std::mutex fieldMutex;
    std::shared_ptr<const AirflowField> field;
    mutable std::mutex bodyMutex;
    std::vector<BodyForce> bodyForces;
};

} // namespace SimulatorSandbox
