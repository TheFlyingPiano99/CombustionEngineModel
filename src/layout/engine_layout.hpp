#pragma once
#include <algorithm>
#include "mechanics/articulated_rod.hpp"
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <numbers>
#include <optional>
#include <utility>
#include <vector>
#include "layout/engine_components.hpp"

namespace SimulatorSandbox {

/*
    The 3D arrangement of an engine's parts, in metres in the engine block's frame: x along the crankshaft toward
    the propeller, y to the left seen from behind, z up, the origin on the crankshaft axis at the
    block's centre. Cylinders are not stored here: CombustionEngine::getEngineLayout derives them from the piston
    links that drive the physics (bank angle, axial position, bore, stroke, rod length, clearance), so the drawn
    pistons move exactly as the simulated ones. The factories add the rest - the pipes along which their gas
    volumes, oil and coolant flow, the shafts, the vessels, the inertia starter and the outer shell. The shell
    lives with the engine block and the radiators with the coolant system (their face area sets its heat
    rejection); the 3D view and the airflow simulation both use exactly these shapes.
*/
template<class T>
using LayoutPoint = std::array<T, 3>;

template<class T>
struct CylinderLayout {
    std::size_t chamberPipe = 0;      // the pipe component of the combustion chamber
    T axialPosition_m{};              // along the crankshaft
    T bankAngle_rad{};                // cylinder axis from vertical toward +y
    T bore_m{};
    T stroke_m{};
    T rodLength_m{};
    T crankOffset_rad{};              // cylinder angle = crank angle + offset; 0 is top dead centre
    T clearanceHeight_m{};            // clearance volume over the piston area
    unsigned number = 0;              // as stamped on the block (Cylinder::getNumber)

    T knuckleRadius_m{}; // zero for the master or a conventional rod
    ArticulatedRod<T> articulation(T crank) const {
        return ArticulatedRod<T>::solve(crank,crank+crankOffset_rad,rodLength_m/stroke_m,knuckleRadius_m/stroke_m);
    }
    T crankRadius_m() const { return stroke_m / T(2); }
    // Piston pin to crown.
    T crownHeight_m() const { return T(0.3) * bore_m; }
    T skirtLength_m() const { return T(0.75) * bore_m; }
    // The cylinder head's face, from the crankshaft axis.
    T headDistance_m() const { return rodLength_m + crankRadius_m() + crownHeight_m() + clearanceHeight_m; }

    LayoutPoint<T> axis() const { return {T(0), std::sin(bankAngle_rad), std::cos(bankAngle_rad)}; }
    // Across the cylinder axis, away from the vee (toward +y for an upright cylinder).
    LayoutPoint<T> outward() const {
        const T side = bankAngle_rad < T(0) ? T(-1) : T(1);
        return {T(0), side * std::cos(bankAngle_rad), -side * std::sin(bankAngle_rad)};
    }
    // A point `along` the cylinder axis from the crankshaft axis, `out` across it and `x` further along the crank.
    LayoutPoint<T> point(T along, T out = T(0), T x = T(0)) const {
        const auto a = axis();
        const auto o = outward();
        return {axialPosition_m + x, a[1] * along + o[1] * out, a[2] * along + o[2] * out};
    }

    // Slider-crank kinematics of the physics model (CrankshaftConnection).
    T pistonPinDistance_m(T crankAngle_rad) const {
        if (knuckleRadius_m != 0) return stroke_m*articulation(crankAngle_rad).wrist;
        const T angle = crankAngle_rad + crankOffset_rad;
        const T r = crankRadius_m();
        const T s = r * std::sin(angle);
        return r * std::cos(angle) + std::sqrt(rodLength_m * rodLength_m - s * s);
    }
    // The crank pin. The crankshaft turns right-handed about +x (its angular momentum and the propeller's, from
    // +z toward -y), so a cylinder's pin lies along its axis at top dead centre and then swings toward -y.
    LayoutPoint<T> crankPin(T crankAngle_rad) const {
        if (knuckleRadius_m != 0) {
            const auto pose = articulation(crankAngle_rad);
            return point(stroke_m*pose.axial,stroke_m*pose.lateral*(bankAngle_rad < 0 ? -1 : 1));
        }
        const T angle = bankAngle_rad - crankAngle_rad - crankOffset_rad;
        return {axialPosition_m, crankRadius_m() * std::sin(angle), crankRadius_m() * std::cos(angle)};
    }
};

enum class PipeRole {
    intake, airInlet, exhaust, transfer, fuelSupply,
    coolantJacket, coolantBypass, oil, coolant
};
enum class OilCasePort { gallery, drain };

constexpr engine_components::Symbol symbolOf(PipeRole role) {
    using enum engine_components::Symbol;
    switch (role) {
    case PipeRole::intake: case PipeRole::airInlet: return intake;
    case PipeRole::exhaust: return exhaust;
    case PipeRole::transfer: return passage;
    case PipeRole::oil: return oilPipe;
    case PipeRole::coolant:
    case PipeRole::coolantJacket: case PipeRole::coolantBypass: return coolantPipe;
    case PipeRole::fuelSupply: return fuelLine;
    }
    return none;
}

constexpr bool isCoolantPipe(PipeRole role) {
    return role == PipeRole::coolantJacket || role == PipeRole::coolantBypass || role == PipeRole::coolant;
}

constexpr bool isOilPipe(PipeRole role) {
    return role == PipeRole::oil;
}

constexpr bool isGasPipe(PipeRole role) {
    return role == PipeRole::intake || role == PipeRole::airInlet || role == PipeRole::exhaust
           || role == PipeRole::transfer;
}

template<class T>
struct PipeRoute {
    PipeRole role = PipeRole::intake;
    std::optional<std::size_t> pipeId;   // the gas volume whose contents flow along it
    std::vector<LayoutPoint<T>> path_m;
    T diameter_m{};
    std::vector<T> diameters_m;          // per path point where the bore changes, else empty
    bool exterior = false;               // part of the engine's outside (drawn with the shell)
    bool outlet = false;                 // its last point is open to the air (exhaust stubs and tailpipes)
    std::array<OilCasePort, 2> oilCasePorts{}; // which case socket each end lands on, if it touches the case
    T wallThickness_m{}; // assembled gas runner only, bore stays the flow diameter

    T outerDiameterAt_m(std::size_t point) const { return diameterAt_m(point) + 2*wallThickness_m; }

    T diameterAt_m(std::size_t point) const {
        return point < diameters_m.size() ? diameters_m[point] : diameter_m;
    }
    T diameterAtStation_m(T distance) const {
        for (std::size_t i = 1; i < path_m.size(); ++i) {
            const auto& a = path_m[i - 1];
            const auto& b = path_m[i];
            const T length = std::hypot(b[0] - a[0], b[1] - a[1], b[2] - a[2]);
            if (length > T(0) && distance <= length) {
                return std::lerp(diameterAt_m(i - 1), diameterAt_m(i), std::max(T(0), distance) / length);
            }
            distance -= length;
        }
        return path_m.empty() ? diameter_m : diameterAt_m(path_m.size() - 1);
    }
    T length_m() const {
        T length = T(0);
        for (std::size_t i = 1; i < path_m.size(); ++i) {
            const T dx = path_m[i][0] - path_m[i - 1][0];
            const T dy = path_m[i][1] - path_m[i - 1][1];
            const T dz = path_m[i][2] - path_m[i - 1][2];
            length += std::sqrt(dx * dx + dy * dy + dz * dz);
        }
        return length;
    }
    LayoutPoint<T> pointAt_m(T distance) const {
        for (std::size_t i = 1; i < path_m.size(); ++i) {
            const auto& a = path_m[i - 1];
            const auto& b = path_m[i];
            const T length = std::hypot(b[0] - a[0], b[1] - a[1], b[2] - a[2]);
            if (length > T(0) && distance <= length) {
                const T f = std::max(T(0), distance) / length;
                return {std::lerp(a[0], b[0], f), std::lerp(a[1], b[1], f), std::lerp(a[2], b[2], f)};
            }
            distance -= length;
        }
        return path_m.back();
    }
};

// What turns a shaft: the crankshaft itself, a camshaft at half its speed, the propeller (reduction) shaft,
// the inertia starter's jaw shaft or an accessory drive.
enum class ShaftRole { crankshaft, camshaft, propeller, starter, accessory };

constexpr engine_components::Symbol symbolOf(ShaftRole role) {
    using enum engine_components::Symbol;
    switch (role) {
    case ShaftRole::crankshaft: return crankshaft;
    case ShaftRole::camshaft: return camshaft;
    case ShaftRole::propeller: return propeller;
    case ShaftRole::starter: case ShaftRole::accessory: return shaft;
    }
    return none;
}

enum class CamRow { both, inlet, exhaust };

template<class T>
struct ShaftLayout {
    ShaftRole role = ShaftRole::crankshaft;
    LayoutPoint<T> from_m{};
    LayoutPoint<T> to_m{};
    T radius_m{};
    T speedRatio = T(1);                 // its speed over the crankshaft's (camshafts and accessories)
    CamRow camRow = CamRow::both;
};

// A plain bearing or rolling bearing around a shaft, along x.
template<class T>
struct BearingLayout {
    LayoutPoint<T> centre_m{};
    T radius_m{};
    T length_m{};
};

/*
    A coaxial epicyclic reduction gear along x: the sun on the crankshaft, a fixed ring and the planet carrier
    on the propeller shaft, so ring / sun = gear ratio - 1.
*/
template<class T>
struct ReductionGearLayout {
    T x_m{};
    T sunRadius_m{};
    T ringRadius_m{};
    T width_m{};
    unsigned planetCount = 3;
    // Nonzero pinion count selects an external spur pair. The two pitch
    // radii then describe the pinion and driven wheel rather than sun/ring.
    unsigned pinionTeeth = 0, drivenTeeth = 0;
    T outputHeight_m() const { return pinionTeeth ? sunRadius_m + ringRadius_m : T(0); }

    T planetRadius_m() const { return (ringRadius_m - sunRadius_m) / T(2); }
    T ratio() const { return pinionTeeth ? T(drivenTeeth) / pinionTeeth : T(1) + ringRadius_m / sunRadius_m; }
};

enum class VesselRole { oilTank, oilPump, oilCooler, coolantPump, radiator, headerTank, carburettor, fuelPump, injectionPump };

inline engine_components::Hardware hardwareOf(VesselRole role) {
    using namespace engine_components;
    switch (role) {
    case VesselRole::oilPump: return Pump{Pump::Drive::shaft, Pump::Fluid::oil};
    case VesselRole::coolantPump: return Pump{Pump::Drive::shaft, Pump::Fluid::coolant};
    case VesselRole::injectionPump: return Pump::symbol;
    case VesselRole::fuelPump: return Pump{Pump::Drive::shaft, Pump::Fluid::fuel};
    case VesselRole::oilTank: case VesselRole::headerTank: return Symbol::reservoir;
    case VesselRole::oilCooler: case VesselRole::radiator: return Symbol::exchanger;
    case VesselRole::carburettor: return Symbol::carburettor;
    }
    return Symbol::none;
}

template<class T>
struct VesselLayout {
    VesselRole role = VesselRole::oilTank;
    LayoutPoint<T> centre_m{};
    LayoutPoint<T> halfSize_m{};
};

// The inertia starter: its flywheel (axis along x) geared to the jaw on the crankshaft's rear end.
template<class T>
struct StarterLayout {
    LayoutPoint<T> flywheelCentre_m{};
    T flywheelRadius_m{};
    T flywheelWidth_m{};
    LayoutPoint<T> jaw_m{};
};

/*
    The two-stage supercharger (see Supercharger): both impellers on one shaft along x, each the shrouded disc
    of a centrifugal stage with its radial vanes, in the casing on the wheelcase.
*/
template<class T>
struct SuperchargerLayout {
    std::array<LayoutPoint<T>, 2> impellerCentre_m{};   // first and second stage
    std::array<T, 2> impellerRadius_m{};
    T impellerWidth_m{};
    unsigned bladeCount = 16;
    unsigned stageCount = 2;
    // Independent pumped loop, in traversal order from the pump through
    // the charge coolers, remote core and back to the pump.
    std::optional<PipeRoute<T>> coolingLoop;
};

// A spur gear of the timing train, its axis along x; its pitch circle meshes with its neighbours'.
template<class T>
struct GearLayout {
    LayoutPoint<T> centre_m{};
    T radius_m{};                        // pitch radius
    T width_m{};
    unsigned teeth = 20;
    T speedRatio = T(1);                 // signed, over the crankshaft's: each mesh reverses the direction
};

/*
    A cam-operated poppet valve as the physics times it (ValveConnection): CombustionEngine::getEngineLayout
    derives these from the valves it simulates, so the drawn cam lobes and valve lifts are the simulated ones.
*/
template<class T>
struct ValveLayout {
    static constexpr engine_components::Valve hardware{engine_components::Valve::Motion::poppet};
    std::size_t cylinder = 0;            // index into EngineLayout::cylinders
    bool exhaust = false;
    T diameter_m{};
    T maxLift_m{};
    T opening_rad{};                     // in valve-cycle crank radians
    T duration_rad{};
    T crankOffset_rad{};                 // cycle angle = crank angle + offset
    T camToCrankRatio = T(0.5);
    std::size_t source = 0; // stable cam connection, even after other valves are removed

    T cycleLength_rad() const { return T(2) * std::numbers::pi_v<T> / camToCrankRatio; }
    // The crank angle (within the cycle, see SceneState::crankCycleAngle_rad) of full lift.
    T peakCrankAngle_rad() const { return opening_rad + T(0.5) * duration_rad - crankOffset_rad; }
    // ValveConnection's sin^2 lift profile.
    T lift_m(T crankAngle_rad) const {
        const T period = cycleLength_rad();
        const auto wrap = [&](T angle) {
            angle = std::fmod(angle, period);
            return angle < T(0) ? angle + period : angle;
        };
        const T since = wrap(wrap(crankAngle_rad + crankOffset_rad) - opening_rad);
        if (since >= duration_rad) {
            return T(0);
        }
        const T s = std::sin(std::numbers::pi_v<T> * since / duration_rad);
        return maxLift_m * s * s;
    }
};

// A radiator's face area across the air flowing along x through it.
template<class T>
T radiatorFaceArea_m2(const VesselLayout<T>& radiator) {
    return T(4) * radiator.halfSize_m[1] * radiator.halfSize_m[2];
}

/*
    The engine's outer skin is a union of solid primitives: the crankcase, the cylinder banks, heads and cam
    covers, the nose and accessory housings, magnetos and brackets. The 3D view draws it (see-through in X-ray
    mode) and the CFD voxelises the same primitives as the engine block's body, so the air's pressure on it
    shakes the block. It must enclose every moving part drawn only in X-ray mode.
*/
enum class ShellShape { box, cylinder };
enum class ShellFinish { casting, dark, steel, brass, fins };
// What a shell part houses, so it moves with it: most of the shell is the block's own; a timing case goes with the
// timing gears, the starter's drum and drive casing with its flywheel, a drive pad with the generator.
enum class ShellMount { block, timingGears, starter, generatorDrive };

template<class T>
struct ShellPart {
    ShellShape shape = ShellShape::box;
    LayoutPoint<T> a_m{};     // box: centre; cylinder: the centre of one end
    LayoutPoint<T> b_m{};     // box: half extents along x and its rolled y and z; cylinder: the other end's centre
    T radiusA_m{};            // cylinder: radius at a (fins: the fin tips)
    T radiusB_m{};            // cylinder: radius at b
    T roll_rad{};             // box: turned about x like a cylinder bank, its z leaning toward +y
    ShellFinish finish = ShellFinish::casting;
    ShellMount mount = ShellMount::block;

    static ShellPart box(LayoutPoint<T> centre, LayoutPoint<T> half, ShellFinish finish = ShellFinish::casting,
                         T roll = T(0)) {
        return {ShellShape::box, centre, half, T(0), T(0), roll, finish, ShellMount::block};
    }
    static ShellPart cylinder(LayoutPoint<T> from, LayoutPoint<T> to, T radiusFrom, T radiusTo,
                              ShellFinish finish = ShellFinish::casting) {
        return {ShellShape::cylinder, from, to, radiusFrom, radiusTo, T(0), finish, ShellMount::block};
    }

    // Whether p lies inside, grown by margin_m all round.
    bool contains(const LayoutPoint<T>& p, T margin_m = T(0)) const {
        const T rx = p[0] - a_m[0], ry = p[1] - a_m[1], rz = p[2] - a_m[2];
        if (shape == ShellShape::box) {
            const T c = std::cos(roll_rad), s = std::sin(roll_rad);
            return std::abs(rx) <= b_m[0] + margin_m && std::abs(c * ry - s * rz) <= b_m[1] + margin_m
                   && std::abs(s * ry + c * rz) <= b_m[2] + margin_m;
        }
        const T ax = b_m[0] - a_m[0], ay = b_m[1] - a_m[1], az = b_m[2] - a_m[2];
        const T length = std::sqrt(ax * ax + ay * ay + az * az);
        if (!(length > T(0))) {
            return false;
        }
        const T along = (rx * ax + ry * ay + rz * az) / length;
        if (along < -margin_m || along > length + margin_m) {
            return false;
        }
        const T t = std::clamp(along / length, T(0), T(1));
        const T across2 = std::max(T(0), rx * rx + ry * ry + rz * rz - along * along);
        const T radius = radiusA_m + (radiusB_m - radiusA_m) * t + margin_m;
        return across2 <= radius * radius;
    }
};

template<class T>
bool shellContains(const std::vector<ShellPart<T>>& shell, const LayoutPoint<T>& p, T margin_m = T(0)) {
    return std::any_of(shell.begin(), shell.end(), [&](const ShellPart<T>& part) { return part.contains(p, margin_m); });
}

/*
    Electrical devices have separate positive and return terminals. The wires join those terminals,
    and their resistance follows from routed length and copper cross-section.
*/
// The pumps are electric auxiliaries: a fuel boost pump beside the engine-driven one, an oil priming pump that
// builds pressure before a start and an auxiliary coolant pump that circulates the glycol while the engine stands.
enum class ElectricDeviceRole {
    battery, groundPower, generator, bus, starterMotor, instruments, fuelPump, primingPump, coolantPump, accessoryLoad
};
inline engine_components::Hardware hardwareOf(ElectricDeviceRole role) {
    using namespace engine_components;
    switch (role) {
    case ElectricDeviceRole::generator: return Generator{};
    case ElectricDeviceRole::starterMotor: return Symbol::motor;
    case ElectricDeviceRole::battery: return Symbol::battery;
    case ElectricDeviceRole::groundPower: return Switch{};
    case ElectricDeviceRole::fuelPump: return Pump{Pump::Drive::electric, Pump::Fluid::fuel};
    case ElectricDeviceRole::primingPump: return Pump{Pump::Drive::electric, Pump::Fluid::oil};
    case ElectricDeviceRole::coolantPump: return Pump{Pump::Drive::electric, Pump::Fluid::coolant};
    case ElectricDeviceRole::bus: return Symbol::bus;
    case ElectricDeviceRole::instruments: return Symbol::instruments;
    case ElectricDeviceRole::accessoryLoad: return Symbol::resistor;
    }
    return Symbol::none;
}
inline constexpr std::size_t electricDeviceRoleCount = std::size_t(ElectricDeviceRole::accessoryLoad) + 1;

template<class T>
struct ElectricDeviceLayout {
    ElectricDeviceRole role = ElectricDeviceRole::bus;
    LayoutPoint<T> centre_m{};
    LayoutPoint<T> halfSize_m{};
};

enum class DevicePin { a, b };

template<class T>
struct WireLayout {
    std::size_t from = 0;                       // indices into EngineLayout::electricDevices
    std::size_t to = 0;
    std::vector<LayoutPoint<T>> path_m;         // from the first terminal to the second
    T crossSection_m2 = T(10e-6);
    DevicePin fromPin = DevicePin::a;
    DevicePin toPin = DevicePin::a;

    T length_m() const {
        T length = T(0);
        for (std::size_t i = 1; i < path_m.size(); ++i) {
            const T dx = path_m[i][0] - path_m[i - 1][0];
            const T dy = path_m[i][1] - path_m[i - 1][1];
            const T dz = path_m[i][2] - path_m[i - 1][2];
            length += std::sqrt(dx * dx + dy * dy + dz * dz);
        }
        return length;
    }
};

template<class T>
struct GovernorLayout {
    LayoutPoint<T> centre_m{}, drive_m{}, hub_m{};
    T radius_m{};
    std::optional<std::size_t> shaft;
    std::optional<std::size_t> oilPort;
    LayoutPoint<T> oilFeed_m{};
};

/*
    Where the parts are. The engine keeps each kind with the component it belongs to: the shell with the engine
    block, the radiators with the coolant system (their face area is the coolant system's), the cylinders with
    the piston links; CombustionEngine::getEngineLayout gathers them all.
*/
template<class T>
struct EngineLayout {
    std::vector<CylinderLayout<T>> cylinders;
    std::vector<PipeRoute<T>> pipes;
    std::vector<ShaftLayout<T>> shafts;
    std::vector<BearingLayout<T>> bearings;
    std::vector<VesselLayout<T>> vessels;
    struct IgnitionLead {
        unsigned magneto{}, cylinderNumber{};
        std::vector<LayoutPoint<T>> path_m;
    };
    std::vector<IgnitionLead> ignitionLeads;
    int forkBank{}; // sign of the bank with forked big ends, zero for conventional rods
    std::optional<ReductionGearLayout<T>> reductionGear;
    std::optional<StarterLayout<T>> starter;
    std::optional<SuperchargerLayout<T>> supercharger;
    std::vector<GearLayout<T>> gears;          // the timing train from the crankshaft to the camshafts
    std::vector<ValveLayout<T>> valves;        // derived from the simulated valves, like the cylinders
    std::vector<ShellPart<T>> shell;
    std::vector<ElectricDeviceLayout<T>> electricDevices;   // kept by the electrical system
    std::vector<WireLayout<T>> wires;
    // The castings' mass over the space the shell encloses: walls, webs and passages averaged (see layout_mass).
    T castingDensity_kg_m3 = T(900);
    // Outlet presentation is part of the assembly, independent of the test stand.
    T plumeSize = T(1);
    T exhaustFlowScale = T(1);
    bool separateEjectors = false;
    // A dismantled assembly is editable and serializable, but cannot drive the solver.
    bool incomplete = false;
    std::optional<GovernorLayout<T>> governor; // derived from the fitted hub, shaft and oil ports
};

// Common acoustic and visible origin in block coordinates, including edited layouts.
template<class T>
LayoutPoint<T> fluidEscapePoint(const EngineLayout<T>& layout, bool oil) {
    const auto roles = oil ? std::array{VesselRole::oilPump, VesselRole::oilCooler, VesselRole::oilTank}
                           : std::array{VesselRole::headerTank, VesselRole::radiator, VesselRole::coolantPump};
    for (auto role : roles) {
        const VesselLayout<T>* highest = nullptr;
        for (const auto& vessel : layout.vessels) {
            if (vessel.role != role) continue;
            if (!highest || vessel.centre_m[2] + vessel.halfSize_m[2] >
                            highest->centre_m[2] + highest->halfSize_m[2]) highest = &vessel;
        }
        if (!highest) continue;
        auto point = highest->centre_m;
        const auto& half = highest->halfSize_m;
        if (role == VesselRole::oilPump || role == VesselRole::coolantPump) {
            point[0] += T(.82) * half[0]; // rim of the pump cover
            point[2] += T(1.13) * std::min(half[1], half[2]);
        } else {
            point[2] += half[2];
            if (role == VesselRole::headerTank) point[2] += T(.14) * std::min(half[0], half[1]);
        }
        return point;
    }
    return {};
}

template<class T>
bool camDrivesValve(const EngineLayout<T>& layout, const ShaftLayout<T>& shaft, const ValveLayout<T>& valve) {
    if (shaft.role != ShaftRole::camshaft || valve.cylinder >= layout.cylinders.size()) return false;
    if (shaft.camRow != CamRow::both && valve.exhaust != (shaft.camRow == CamRow::exhaust)) return false;
    const auto& c = layout.cylinders[valve.cylinder];
    const T angle = std::atan2(shaft.from_m[1], shaft.from_m[2]);
    return std::cos(c.bankAngle_rad - angle) > std::cos(shaft.camRow == CamRow::both ? T(.05) : T(.16));
}

// A four-valve head has two rows across the bore, rather than four undersized discs in a line.
template<class T>
T valveRowOffset(const EngineLayout<T>& layout, std::size_t index) {
    const auto& v = layout.valves[index];
    if (std::ranges::count(layout.valves, v.cylinder, &ValveLayout<T>::cylinder) <= 2) return 0;
    return (v.exhaust ? T(.22) : T(-.22)) * layout.cylinders[v.cylinder].bore_m;
}

// Axial offset and drawn head diameter within a row.
template<class T>
std::pair<T, T> valveSpot(const EngineLayout<T>& layout, std::size_t index) {
    const auto& valve = layout.valves[index];
    const T bore = layout.cylinders[valve.cylinder].bore_m;
    const bool paired = valveRowOffset(layout, index) != 0;
    std::size_t before = 0, count = 0;
    for (std::size_t j = 0; j < layout.valves.size(); ++j) {
        const auto& other = layout.valves[j];
        if (other.cylinder == valve.cylinder && (!paired || other.exhaust == valve.exhaust)) {
            before += other.exhaust < valve.exhaust || (other.exhaust == valve.exhaust && j < index);
            ++count;
        }
    }
    const T span = (paired ? T(.8) : T(.88)) * bore;
    const T spacing = span / T(count);
    const T diameter = valve.diameter_m > 0 ? valve.diameter_m : T(0.4) * bore;
    return {spacing * (T(before) + T(0.5)) - span / 2,
            std::min({diameter, T(0.9) * spacing, T(0.42) * bore})};
}

// The liquid feed is a fixed topology: the pumps share an inlet and discharge into the same float bowl.
// Route endpoints follow their hardware when the editor moves it.
template<class T>
struct FuelSupplyRoutes {
    PipeRoute<T> mechanical;
    std::optional<PipeRoute<T>> boost;
    PipeRoute<T> delivery;
};

template<class T>
std::optional<FuelSupplyRoutes<T>> fuelSupplyRoutes(const EngineLayout<T>& layout) {
    const auto pump = std::ranges::find(layout.vessels, VesselRole::fuelPump, &VesselLayout<T>::role);
    const auto bowl = std::ranges::find_if(layout.vessels, [](const auto& vessel) {
        return vessel.role == VesselRole::carburettor || vessel.role == VesselRole::injectionPump;
    });
    if (pump == layout.vessels.end() || bowl == layout.vessels.end()) {
        return std::nullopt;
    }
    const auto boost = std::ranges::find(layout.electricDevices, ElectricDeviceRole::fuelPump,
                                         &ElectricDeviceLayout<T>::role);
    const T d = boost == layout.electricDevices.end() ? T(0.005) : T(0.012);
    auto inlet = pump->centre_m;
    auto outlet = pump->centre_m;
    inlet[0] -= pump->halfSize_m[0];
    outlet[0] += pump->halfSize_m[0];
    auto feed = inlet;
    auto merge = outlet;
    auto bowlPort = bowl->centre_m;
    feed[0] -= T(3) * d;
    merge[0] += T(3) * d;
    bowlPort[2] -= bowl->halfSize_m[2];
    auto elbow = bowlPort;
    elbow[2] = merge[2];
    const auto route = [d](std::vector<LayoutPoint<T>> path) {
        return PipeRoute<T>{PipeRole::fuelSupply, std::nullopt, std::move(path), d};
    };
    FuelSupplyRoutes<T> routes{route({feed, inlet, outlet, merge}), std::nullopt, route({merge, elbow, bowlPort})};
    if (boost != layout.electricDevices.end()) {
        auto in = boost->centre_m;
        auto out = boost->centre_m;
        in[0] -= boost->halfSize_m[0];
        out[0] += boost->halfSize_m[0];
        auto inBend = in;
        auto outBend = out;
        inBend[2] -= boost->halfSize_m[2] + d;
        outBend[2] = inBend[2];
        routes.boost = route({feed, inBend, in, out, outBend, merge});
    }
    return routes;
}

// The inertia starter's drum around its flywheel and the casing of its drive to the jaw on the crankshaft.
template<class T>
void addStarterHousing(EngineLayout<T>& layout) {
    if (!layout.starter) {
        return;
    }
    using P = LayoutPoint<T>;
    const auto& s = layout.starter.value();
    const P& c = s.flywheelCentre_m;
    const T half = T(0.5) * s.flywheelWidth_m;
    const std::size_t first = layout.shell.size();
    const T clearance = std::max(T(0.004), T(0.15) * s.flywheelRadius_m);
    layout.shell.push_back(ShellPart<T>::cylinder(P{c[0] - half - clearance, c[1], c[2]},
                                                  P{c[0] + half + clearance, c[1], c[2]},
                                                  s.flywheelRadius_m + clearance, s.flywheelRadius_m + clearance,
                                                  ShellFinish::dark));
    // The drive: along x to the jaw's station, across to the crankshaft axis and a socket over the jaw.
    const T shaft = std::max(T(0.08) * s.flywheelRadius_m, T(0.004));
    const T casing = T(2.5) * shaft + clearance;
    const T corner = s.jaw_m[0] - T(0.6) * half;
    layout.shell.push_back(ShellPart<T>::cylinder(c, P{corner, c[1], c[2]}, casing, casing, ShellFinish::dark));
    if (std::hypot(c[1] - s.jaw_m[1], c[2] - s.jaw_m[2]) > casing) {
        layout.shell.push_back(ShellPart<T>::cylinder(P{corner, c[1], c[2]}, P{corner, s.jaw_m[1], s.jaw_m[2]},
                                                      casing, casing, ShellFinish::dark));
    }
    layout.shell.push_back(ShellPart<T>::cylinder(P{s.jaw_m[0] - T(2) * half - clearance, s.jaw_m[1], s.jaw_m[2]},
                                                  P{s.jaw_m[0] + clearance, s.jaw_m[1], s.jaw_m[2]}, casing, casing,
                                                  ShellFinish::dark));
    for (std::size_t i = first; i < layout.shell.size(); ++i) {
        layout.shell[i].mount = ShellMount::starter;
    }
}

// Places an electric device and returns its index for wiring.
template<class T>
std::size_t addElectricDevice(EngineLayout<T>& layout, ElectricDeviceRole role, LayoutPoint<T> centre_m,
                              LayoutPoint<T> halfSize_m) {
    layout.electricDevices.push_back({role, centre_m, halfSize_m});
    return layout.electricDevices.size() - 1;
}

// A cable between two devices, clipped along x first, then across in y, then up or down in z, like a loom.
template<class T>
void addWire(EngineLayout<T>& layout, std::size_t from, std::size_t to, T crossSection_mm2,
             DevicePin fromPin = DevicePin::a, DevicePin toPin = DevicePin::a) {
    const auto pin = [](const ElectricDeviceLayout<T>& device, DevicePin pin) {
        auto point = device.centre_m;
        point[2] += (pin == DevicePin::a ? T(0.6) : T(-0.6)) * device.halfSize_m[2];
        return point;
    };
    const auto a = pin(layout.electricDevices.at(from), fromPin);
    const auto b = pin(layout.electricDevices.at(to), toPin);
    std::vector<LayoutPoint<T>> path{a};
    const T lane = a[2];
    for (const LayoutPoint<T>& corner : {LayoutPoint<T>{a[0], a[1], lane}, LayoutPoint<T>{b[0], a[1], lane},
                                        LayoutPoint<T>{b[0], b[1], lane}, b}) {
        const auto& last = path.back();
        if (corner[0] != last[0] || corner[1] != last[1] || corner[2] != last[2]) {
            path.push_back(corner);
        }
    }
    layout.wires.push_back({from, to, std::move(path), crossSection_mm2 * T(1e-6), fromPin, toPin});
}

// The crank throws' axial stations, ascending: cylinders within half a bore of each other share a throw.
template<class T>
std::vector<T> crankThrowStations(const std::vector<CylinderLayout<T>>& cylinders) {
    std::vector<T> throws;
    for (const auto& cylinder : cylinders) {
        bool shared = false;
        for (auto& station : throws) {
            if (std::abs(station - cylinder.axialPosition_m) < T(0.5) * cylinder.bore_m) {
                shared = true;
            }
        }
        if (!shared) {
            throws.push_back(cylinder.axialPosition_m);
        }
    }
    std::sort(throws.begin(), throws.end());
    // A throw shared by side-by-side rods sits between them.
    for (auto& station : throws) {
        T sum = T(0);
        T count = T(0);
        for (const auto& cylinder : cylinders) {
            if (std::abs(station - cylinder.axialPosition_m) < T(0.5) * cylinder.bore_m) {
                sum += cylinder.axialPosition_m;
                count += T(1);
            }
        }
        station = sum / count;
    }
    return throws;
}

// Gap maintained by the desk when moving the timing train along the crank.
constexpr double timingTrainGap_m = 0.004;

} // namespace SimulatorSandbox
