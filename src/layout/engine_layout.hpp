#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <numbers>
#include <optional>
#include <utility>
#include <vector>
#include "layout/engine_components.hpp"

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
        const T angle = crankAngle_rad + crankOffset_rad;
        const T r = crankRadius_m();
        const T s = r * std::sin(angle);
        return r * std::cos(angle) + std::sqrt(rodLength_m * rodLength_m - s * s);
    }
    // The crank pin. The crankshaft turns right-handed about +x (its angular momentum and the propeller's, from
    // +z toward -y), so a cylinder's pin lies along its axis at top dead centre and then swings toward -y.
    LayoutPoint<T> crankPin(T crankAngle_rad) const {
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

template<class T>
struct ShaftLayout {
    ShaftRole role = ShaftRole::crankshaft;
    LayoutPoint<T> from_m{};
    LayoutPoint<T> to_m{};
    T radius_m{};
    T speedRatio = T(1);                 // its speed over the crankshaft's (camshafts and accessories)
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

    T planetRadius_m() const { return (ringRadius_m - sunRadius_m) / T(2); }
    T ratio() const { return T(1) + ringRadius_m / sunRadius_m; }
};

enum class VesselRole { oilTank, oilPump, oilCooler, coolantPump, radiator, headerTank, carburettor, fuelPump };

inline engine_components::Hardware hardwareOf(VesselRole role) {
    using namespace engine_components;
    switch (role) {
    case VesselRole::oilPump: return Pump{Pump::Drive::shaft, Pump::Fluid::oil};
    case VesselRole::coolantPump: return Pump{Pump::Drive::shaft, Pump::Fluid::coolant};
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

    T cycleLength_rad() const { return T(2) * std::numbers::pi_v<T> / camToCrankRatio; }
    // The crank angle (within the cycle, see EngineSceneState::crankCycleAngle_rad) of full lift.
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

// Radius of a solid steel disc of the given width that has the given moment of inertia.
template<class T>
T steelDiscRadius_m(T momentOfInertia_kgm2, T width_m) {
    constexpr T steelDensity_kg_m3 = T(7850);
    return std::pow(T(2) * momentOfInertia_kgm2 / (std::numbers::pi_v<T> * steelDensity_kg_m3 * width_m), T(0.25));
}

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
    std::optional<GovernorLayout<T>> governor; // derived from the fitted hub, shaft and oil ports
};

template<class T>
bool camDrivesValve(const EngineLayout<T>& layout, const ShaftLayout<T>& shaft, const ValveLayout<T>& valve) {
    return shaft.role == ShaftRole::camshaft && valve.cylinder < layout.cylinders.size()
        && std::abs(layout.cylinders[valve.cylinder].bankAngle_rad - std::atan2(shaft.from_m[1], shaft.from_m[2])) < T(0.05);
}

// Axial offset and drawn head diameter; intake valves come before exhaust valves on each bore.
template<class T>
std::pair<T, T> valveSpot(const EngineLayout<T>& layout, std::size_t index) {
    const auto& valve = layout.valves[index];
    const T bore = layout.cylinders[valve.cylinder].bore_m;
    std::size_t before = 0, count = 0;
    for (std::size_t j = 0; j < layout.valves.size(); ++j) {
        const auto& other = layout.valves[j];
        if (other.cylinder == valve.cylinder) {
            before += other.exhaust < valve.exhaust || (other.exhaust == valve.exhaust && j < index);
            ++count;
        }
    }
    const T spacing = T(0.88) * bore / T(count);
    const T diameter = valve.diameter_m > 0 ? valve.diameter_m : T(0.4) * bore;
    return {spacing * (T(before) + T(0.5)) - T(0.44) * bore,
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
    const auto bowl = std::ranges::find(layout.vessels, VesselRole::carburettor, &VesselLayout<T>::role);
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

/*
    A box over every bank of cylinders (those sharing a bank angle), rolled onto their axes: from `from_m` up the
    axes to `to_m`, `halfWidth_m` across them and reaching `overhang_m` beyond the end cylinders' centres along
    the crankshaft.
*/
template<class T>
void addBankShell(std::vector<ShellPart<T>>& shell, const std::vector<CylinderLayout<T>>& cylinders, T from_m,
                  T to_m, T halfWidth_m, T overhang_m, ShellFinish finish = ShellFinish::casting) {
    std::vector<T> banks;
    for (const auto& cylinder : cylinders) {
        if (std::none_of(banks.begin(), banks.end(),
                         [&](T angle) { return std::abs(angle - cylinder.bankAngle_rad) < T(1e-6); })) {
            banks.push_back(cylinder.bankAngle_rad);
        }
    }
    for (const T angle : banks) {
        const CylinderLayout<T>* reference = nullptr;
        T rear = T(0), front = T(0);
        for (const auto& cylinder : cylinders) {
            if (std::abs(angle - cylinder.bankAngle_rad) < T(1e-6)) {
                if (!reference) {
                    reference = &cylinder;
                    rear = front = cylinder.axialPosition_m;
                }
                rear = std::min(rear, cylinder.axialPosition_m);
                front = std::max(front, cylinder.axialPosition_m);
            }
        }
        const T middle = T(0.5) * (rear + front);
        shell.push_back(ShellPart<T>::box(
            reference->point(T(0.5) * (from_m + to_m), T(0), middle - reference->axialPosition_m),
            {T(0.5) * (front - rear) + overhang_m, halfWidth_m, T(0.5) * (to_m - from_m)}, finish, angle));
    }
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

template<class T>
void addWirePair(EngineLayout<T>& layout, std::size_t from, std::size_t to, T crossSection_mm2) {
    addWire(layout, from, to, crossSection_mm2);
    addWire(layout, from, to, crossSection_mm2, DevicePin::b, DevicePin::b);
}

// Half the width of each of `count` radiator cores of this half height sharing a total face area.
template<class T>
T radiatorHalfWidth_m(T totalFaceArea_m2, std::size_t count, T halfHeight_m) {
    return totalFaceArea_m2 / T(count) / (T(4) * halfHeight_m);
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

// Main bearings between neighbouring throws and outside the end ones, `endGap_m` beyond them.
template<class T>
std::vector<BearingLayout<T>> mainBearingLayout(const std::vector<T>& throws, T endGap_m, T radius_m, T length_m) {
    std::vector<BearingLayout<T>> bearings;
    if (throws.empty()) {
        return bearings;
    }
    bearings.push_back({{throws.front() - endGap_m, T(0), T(0)}, radius_m, length_m});
    for (std::size_t i = 1; i < throws.size(); ++i) {
        bearings.push_back({{T(0.5) * (throws[i - 1] + throws[i]), T(0), T(0)}, radius_m, length_m});
    }
    bearings.push_back({{throws.back() + endGap_m, T(0), T(0)}, radius_m, length_m});
    return bearings;
}

/*
    One overhead camshaft per bank (cylinders sharing a bank angle), `along_m` up the cylinder axes over their
    centres and overhanging the end cylinders by `overhang_m`; its front end (toward +x) is `to_m`.
*/
template<class T>
void addBankCamshafts(EngineLayout<T>& layout, const std::vector<CylinderLayout<T>>& cylinders, T along_m,
                      T overhang_m, T radius_m, T speedRatio) {
    std::vector<T> banks;
    for (const auto& cylinder : cylinders) {
        if (std::none_of(banks.begin(), banks.end(),
                         [&](T angle) { return std::abs(angle - cylinder.bankAngle_rad) < T(1e-6); })) {
            banks.push_back(cylinder.bankAngle_rad);
        }
    }
    for (const T angle : banks) {
        const CylinderLayout<T>* reference = nullptr;
        T rear = T(0), front = T(0);
        for (const auto& cylinder : cylinders) {
            if (std::abs(angle - cylinder.bankAngle_rad) < T(1e-6)) {
                if (!reference) {
                    reference = &cylinder;
                    rear = front = cylinder.axialPosition_m;
                }
                rear = std::min(rear, cylinder.axialPosition_m);
                front = std::max(front, cylinder.axialPosition_m);
            }
        }
        const T x = reference->axialPosition_m;
        layout.shafts.push_back({ShaftRole::camshaft, reference->point(along_m, T(0), rear - overhang_m - x),
                                 reference->point(along_m, T(0), front + overhang_m - x), radius_m, speedRatio});
    }
}

/*
    The gear train at the camshafts' rear ends driving them off the crankshaft: one crank gear shared by the
    banks, then up each bank three idlers and the cam gear, all on one line, so the camshaft turns at its speed
    ratio in the crankshaft's direction. Pitch radii follow from the crank-to-camshaft distance; the teeth share
    one module. A cast timing case around each gear joins the shell. Call after the crankshaft and camshafts.
*/
constexpr double timingTrainGap_m = 0.004;

// The timing train's station: behind the rearmost bore and the rearmost main bearing on the crank axis.
template<class T>
T timingTrainX_m(const std::vector<CylinderLayout<T>>& cylinders, const std::vector<BearingLayout<T>>& bearings,
                 T width_m) {
    T x = std::numeric_limits<T>::infinity();
    for (const auto& cylinder : cylinders) {
        x = std::min(x, cylinder.axialPosition_m - T(0.5) * cylinder.bore_m);
    }
    for (const auto& bearing : bearings) {
        if (std::hypot(bearing.centre_m[1], bearing.centre_m[2]) < T(1e-6)) {
            x = std::min(x, bearing.centre_m[0] - T(0.5) * bearing.length_m);
        }
    }
    return x - T(0.5) * width_m - T(timingTrainGap_m);
}

// How far aft the crankshaft must reach to carry the timing train's gear.
template<class T>
T timingTrainTail_m(const std::vector<CylinderLayout<T>>& cylinders, const std::vector<BearingLayout<T>>& bearings,
                    T width_m) {
    return timingTrainX_m(cylinders, bearings, width_m) - T(0.5) * width_m - T(timingTrainGap_m);
}

template<class T>
void addTimingGears(EngineLayout<T>& layout, const std::vector<CylinderLayout<T>>& cylinders, T width_m) {
    using P = LayoutPoint<T>;
    ShaftLayout<T>* crank = nullptr;
    std::vector<ShaftLayout<T>*> cams;
    for (auto& shaft : layout.shafts) {
        if (shaft.role == ShaftRole::crankshaft) {
            crank = &shaft;
        } else if (shaft.role == ShaftRole::camshaft) {
            cams.push_back(&shaft);
        }
    }
    if (!crank || cams.empty() || cylinders.empty()) {
        return;
    }
    // Behind the rearmost bore and main bearing, so the idlers clear the cylinders; the shafts reach back to their gears.
    const T x = timingTrainX_m(cylinders, layout.bearings, width_m);
    const T tail = timingTrainTail_m(cylinders, layout.bearings, width_m);
    T crankRadius = std::numeric_limits<T>::infinity();
    for (auto* shaft : cams) {
        const T distance = std::hypot(shaft->from_m[1], shaft->from_m[2]);
        crankRadius = std::min(crankRadius, distance / (T(7) + T(1) / shaft->speedRatio));
    }
    cams.push_back(crank);
    for (auto* shaft : cams) {
        auto& rear = shaft->from_m[0] < shaft->to_m[0] ? shaft->from_m : shaft->to_m;
        rear[0] = std::min(rear[0], tail);
    }
    cams.pop_back();
    constexpr unsigned crankTeeth = 20;
    const T module = T(2) * crankRadius / T(crankTeeth);
    const auto teeth = [&](T radius) { return std::max(8u, unsigned(std::lround(T(2) * radius / module))); };
    layout.gears.push_back({P{x, T(0), T(0)}, crankRadius, width_m, crankTeeth, T(1)});
    for (const auto* cam : cams) {
        const T distance = std::hypot(cam->from_m[1], cam->from_m[2]);
        const T dy = cam->from_m[1] / distance, dz = cam->from_m[2] / distance;
        const T camRadius = crankRadius / cam->speedRatio;
        const T idlerRadius = (distance - crankRadius - camRadius) / T(6);
        T along = crankRadius + idlerRadius;
        for (int idler = 0; idler < 3; ++idler) {
            const T ratio = (idler % 2 == 0 ? T(-1) : T(1)) * crankRadius / idlerRadius;
            layout.gears.push_back({P{x, dy * along, dz * along}, idlerRadius, width_m, teeth(idlerRadius), ratio});
            along += T(2) * idlerRadius;
        }
        layout.gears.push_back({P{x, cam->from_m[1], cam->from_m[2]}, camRadius, width_m, teeth(camRadius),
                                cam->speedRatio});
    }
    const T clearance = T(0.006);
    for (std::size_t i = 0; i < layout.gears.size(); ++i) {
        const auto& gear = layout.gears[i];
        const T radius = gear.radius_m + T(2) * module + clearance;
        layout.shell.push_back(ShellPart<T>::cylinder(P{x - T(0.5) * width_m - clearance, gear.centre_m[1], gear.centre_m[2]},
                                                      P{x + T(0.5) * width_m + clearance, gear.centre_m[1], gear.centre_m[2]},
                                                      radius, radius));
        layout.shell.back().mount = ShellMount::timingGears;
    }
}