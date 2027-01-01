#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <numbers>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>
#include "layout/engine_layout.hpp"
#include "hydraulics/fluid_circuit.hpp"
#include "layout/layout_design.hpp"
#include "workshop/view_settings.hpp"

namespace SimulatorSandbox {

/*
    The engine editor: picking a part of an EngineLayout, naming it, finding it again after the layout was rebuilt,
    and the few changes a designer may reasonably make to it. Layout changes (moving a vessel or an electric device,
    resizing or turning a vessel, sliding a bearing, the timing train or the reduction gear along the crank axis,
    moving or swinging the starter flywheel round it, a pipe's bore, a wire's gauge, the castings' density) go back through
    CombustionEngine::setLayout, which checks the plumbing and re-derives the block's mass, inertia and shell. Design
    changes (bore, stroke, rod, vee angle, compression, piston mass) rebuild the engine from its document, so the
    physics and the layout follow them together.
*/
namespace engine_editor {
    enum class PartKind { none, cylinder, pipe, shaft, bearing, vessel, gear, starter, reductionGear, electricDevice, wire,
                          valve, supercharger, governor };

    struct PartRef {
        PartKind kind = PartKind::none;
        std::size_t index = 0;
        bool operator==(const PartRef&) const = default;
    };

    inline constexpr std::array partKinds{PartKind::cylinder, PartKind::pipe, PartKind::shaft, PartKind::bearing,
        PartKind::vessel, PartKind::gear, PartKind::starter, PartKind::reductionGear, PartKind::electricDevice,
        PartKind::wire, PartKind::valve, PartKind::supercharger, PartKind::governor};

    template<class T>
    view_settings::XRayGroup groupOf(const EngineLayout<T>& layout, PartRef part) {
        using G = view_settings::XRayGroup;
        switch (part.kind) {
        case PartKind::cylinder: case PartKind::bearing: return G::crank;
        case PartKind::gear: case PartKind::valve: return G::valves;
        case PartKind::supercharger: return G::gas;
        case PartKind::shaft:
            switch (layout.shafts[part.index].role) {
            case ShaftRole::crankshaft: return G::crank;
            case ShaftRole::camshaft: case ShaftRole::accessory: return G::valves;
            default: return G::drive;
            }
        case PartKind::pipe: {
            const auto role = layout.pipes[part.index].role;
            if (isGasPipe(role)) return G::gas;
            if (isCoolantPipe(role)) return G::coolant;
            return role == PipeRole::fuelSupply ? G::fuel : G::oil;
        }
        case PartKind::vessel: {
            const auto role = layout.vessels[part.index].role;
            if (fluid_circuit::inCircuit(role, fluid_circuit::Circuit::oil)) return G::oil;
            if (fluid_circuit::inCircuit(role, fluid_circuit::Circuit::coolant)) return G::coolant;
            return G::fuel;
        }
        case PartKind::electricDevice: case PartKind::wire: return G::electrics;
        default: return G::drive;
        }
    }

    // A part's identity that survives a rebuilt layout: its kind, its role and which of that role it is.
    struct PartKey {
        PartKind kind = PartKind::none;
        int role = 0;
        std::size_t ordinal = 0;
        bool operator==(const PartKey&) const = default;
    };

    // The shapes a part is picked by and highlighted with: capsules round segments and boxes along the axes.
    template<class T>
    struct Shape {
        bool box = false;
        LayoutPoint<T> a{};      // capsule: one end; box: centre
        LayoutPoint<T> b{};      // capsule: the other end; box: half extents
        T radius{};
    };

    namespace detail {
        template<class T>
        T dot(const LayoutPoint<T>& a, const LayoutPoint<T>& b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
        template<class T>
        LayoutPoint<T> sub(const LayoutPoint<T>& a, const LayoutPoint<T>& b) { return {a[0] - b[0], a[1] - b[1], a[2] - b[2]}; }
        template<class T>
        LayoutPoint<T> along(const LayoutPoint<T>& p, const LayoutPoint<T>& d, T t) {
            return {p[0] + d[0] * t, p[1] + d[1] * t, p[2] + d[2] * t};
        }

        // Where a ray (unit direction) first meets a capsule, approximately: at its closest approach, stepped back
        // by the chord. Empty when it misses.
        template<class T>
        std::optional<T> hitCapsule(const LayoutPoint<T>& origin, const LayoutPoint<T>& direction, const Shape<T>& shape) {
            // Exact entry into the side of the cylinder, else into one of the end spheres; direction is a unit vector.
            const T r2 = shape.radius * shape.radius;
            const auto ba = sub(shape.b, shape.a);
            const auto oa = sub(origin, shape.a);
            const T baba = dot(ba, ba), bard = dot(ba, direction), baoa = dot(ba, oa);
            {
                const T s = baba > T(0) ? std::clamp(baoa / baba, T(0), T(1)) : T(0);
                const auto gap = sub(origin, along(shape.a, ba, s));
                if (dot(gap, gap) <= r2) {
                    return T(0);
                }
            }
            std::optional<T> best;
            const auto keep = [&](T t) {
                if (t >= T(0) && (!best || t < *best)) {
                    best = t;
                }
            };
            const T a = baba - bard * bard;
            if (a > T(1e-12) * std::max(baba, T(1e-12))) {
                const T b = baba * dot(direction, oa) - baoa * bard;
                const T c = baba * dot(oa, oa) - baoa * baoa - r2 * baba;
                const T h = b * b - a * c;
                if (h >= T(0)) {
                    const T t = (-b - std::sqrt(h)) / a;
                    const T y = baoa + t * bard;
                    if (y > T(0) && y < baba) {
                        keep(t);
                    }
                }
            }
            for (const auto& end : {shape.a, shape.b}) {
                const auto oc = sub(origin, end);
                const T b = dot(direction, oc), h = b * b - (dot(oc, oc) - r2);
                if (h >= T(0)) {
                    keep(-b - std::sqrt(h));
                }
            }
            return best;
        }

        template<class T>
        std::optional<T> hitBox(const LayoutPoint<T>& origin, const LayoutPoint<T>& direction, const Shape<T>& shape) {
            T near = T(0), far = std::numeric_limits<T>::max();
            for (int k = 0; k < 3; ++k) {
                const T low = shape.a[k] - shape.b[k], high = shape.a[k] + shape.b[k];
                if (std::abs(direction[k]) < T(1e-12)) {
                    if (origin[k] < low || origin[k] > high) {
                        return std::nullopt;
                    }
                    continue;
                }
                T t0 = (low - origin[k]) / direction[k], t1 = (high - origin[k]) / direction[k];
                if (t0 > t1) {
                    std::swap(t0, t1);
                }
                near = std::max(near, t0);
                far = std::min(far, t1);
                if (near > far) {
                    return std::nullopt;
                }
            }
            return near;
        }

        template<class T>
        Shape<T> capsule(const LayoutPoint<T>& a, const LayoutPoint<T>& b, T radius) { return {false, a, b, radius}; }
        template<class T>
        Shape<T> axialDrum(const LayoutPoint<T>& centre, T halfLength, T radius) {
            return {false, {centre[0] - halfLength, centre[1], centre[2]}, {centre[0] + halfLength, centre[1], centre[2]},
                    radius};
        }
    }

    // How many parts of each kind the layout has.
    template<class T>
    std::size_t count(const EngineLayout<T>& layout, PartKind kind) {
        switch (kind) {
        case PartKind::cylinder: return layout.cylinders.size();
        case PartKind::pipe: return layout.pipes.size();
        case PartKind::shaft: return layout.shafts.size();
        case PartKind::bearing: return layout.bearings.size();
        case PartKind::vessel: return layout.vessels.size();
        case PartKind::gear: return layout.gears.size();
        case PartKind::starter: return layout.starter ? 1 : 0;
        case PartKind::reductionGear: return layout.reductionGear ? 1 : 0;
        case PartKind::electricDevice: return layout.electricDevices.size();
        case PartKind::wire: return layout.wires.size();
        case PartKind::valve: return layout.valves.size();
        case PartKind::supercharger: return layout.supercharger ? 1 : 0;
        case PartKind::governor: return layout.governor ? 1 : 0;
        case PartKind::none: return 0;
        }
        return 0;
    }

    template<class T>
    bool exists(const EngineLayout<T>& layout, PartRef part) {
        return part.kind != PartKind::none && part.index < count(layout, part.kind);
    }

    // The shapes of a part; empty for none or a part that is not there.
    template<class T>
    std::vector<Shape<T>> shapes(const EngineLayout<T>& layout, PartRef part) {
        std::vector<Shape<T>> result;
        if (!exists(layout, part)) {
            return result;
        }
        const std::size_t i = part.index;
        constexpr T minimumRadius = T(0.008);   // thin pipes and wires stay pickable
        switch (part.kind) {
        case PartKind::cylinder: {
            const auto& c = layout.cylinders[i];
            result.push_back(detail::capsule(c.point(c.crankRadius_m() + T(0.5) * c.rodLength_m),
                                             c.point(c.headDistance_m() + T(0.02)), T(0.5) * c.bore_m + T(0.008)));
            break;
        }
        case PartKind::pipe: {
            const auto& route = layout.pipes[i];
            for (std::size_t s = 0; s + 1 < route.path_m.size(); ++s) {
                const T radius = T(0.5) * std::max(route.diameterAt_m(s), route.diameterAt_m(s + 1));
                result.push_back(detail::capsule(route.path_m[s], route.path_m[s + 1], std::max(radius, minimumRadius)));
            }
            break;
        }
        case PartKind::shaft: {
            const auto& shaft = layout.shafts[i];
            result.push_back(detail::capsule(shaft.from_m, shaft.to_m, std::max(shaft.radius_m, minimumRadius)));
            break;
        }
        case PartKind::bearing: {
            const auto& bearing = layout.bearings[i];
            result.push_back(detail::axialDrum(bearing.centre_m, T(0.5) * bearing.length_m, bearing.radius_m + T(0.006)));
            break;
        }
        case PartKind::vessel:
            result.push_back({true, layout.vessels[i].centre_m, layout.vessels[i].halfSize_m, T(0)});
            break;
        case PartKind::gear: {
            const auto& gear = layout.gears[i];
            result.push_back(detail::axialDrum(gear.centre_m, T(0.5) * gear.width_m, gear.radius_m + T(0.004)));
            break;
        }
        case PartKind::starter: {
            const auto& starter = *layout.starter;
            result.push_back(detail::axialDrum(starter.flywheelCentre_m, T(0.5) * starter.flywheelWidth_m,
                                               starter.flywheelRadius_m));
            break;
        }
        case PartKind::reductionGear: {
            const auto& gear = *layout.reductionGear;
            if (gear.pinionTeeth)
                result.push_back(detail::axialDrum(LayoutPoint<T>{gear.x_m, T(0), T(0)}, T(.5)*gear.width_m, gear.sunRadius_m));
            result.push_back(detail::axialDrum(LayoutPoint<T>{gear.x_m, T(0), gear.outputHeight_m()}, T(0.5) * gear.width_m,
                                               gear.ringRadius_m + T(0.006)));
            break;
        }
        case PartKind::electricDevice:
            result.push_back({true, layout.electricDevices[i].centre_m, layout.electricDevices[i].halfSize_m, T(0)});
            break;
        case PartKind::wire: {
            const auto& wire = layout.wires[i];
            for (std::size_t s = 0; s + 1 < wire.path_m.size(); ++s) {
                result.push_back(detail::capsule(wire.path_m[s], wire.path_m[s + 1], minimumRadius));
            }
            break;
        }
        case PartKind::valve: {
            const auto& valve = layout.valves[i];
            const auto& cylinder = layout.cylinders[valve.cylinder];
            const auto [x, d] = valveSpot(layout, i);
            const auto head = cylinder.headDistance_m();
            const auto out = valveRowOffset(layout, i);
            result.push_back(detail::capsule(cylinder.point(head, out, x),
                cylinder.point(head + T(2) * d, out, x), T(0.45) * d));
            break;
        }
        case PartKind::governor: {
            const auto& g = *layout.governor;
            const T r = g.radius_m;
            result.push_back({true, g.centre_m, {r, r, T(1.5)*r}, T(0)});
            result.push_back(detail::capsule(g.centre_m, g.drive_m, T(.22)*r));
            break;
        }
        case PartKind::supercharger: {
            const auto& blower = *layout.supercharger;
            for (std::size_t stage = 0; stage < blower.stageCount; ++stage) {
                result.push_back(detail::axialDrum(blower.impellerCentre_m[stage],
                    T(0.5) * blower.impellerWidth_m, blower.impellerRadius_m[stage]));
            }
            break;
        }
        case PartKind::none:
            break;
        }
        return result;
    }

    struct Pick {
        PartRef part;
        double distance_m = 0;
    };

    // The part a ray from origin along direction (both in the block's frame, metres) meets first.
    template<class T>
    std::optional<Pick> pick(const EngineLayout<T>& layout, const LayoutPoint<T>& origin, LayoutPoint<T> direction,
                             const view_settings::XRayGroups& groups = {}) {
        const T length = std::sqrt(detail::dot(direction, direction));
        if (!(length > T(0))) {
            return std::nullopt;
        }
        for (auto& k : direction) {
            k /= length;
        }
        std::optional<Pick> best;
        for (const auto kind : partKinds) {
            for (std::size_t i = 0; i < count(layout, kind); ++i) {
                if (!groups[groupOf(layout, {kind, i})]) {
                    continue;
                }
                for (const auto& shape : shapes(layout, PartRef{kind, i})) {
                    const auto t = shape.box ? detail::hitBox(origin, direction, shape)
                                             : detail::hitCapsule(origin, direction, shape);
                    if (t && (!best || double(*t) < best->distance_m)) {
                        best = Pick{{kind, i}, double(*t)};
                    }
                }
            }
        }
        return best;
    }

    template<class T>
    int roleOf(const EngineLayout<T>& layout, PartRef part) {
        if (!exists(layout, part)) {
            return 0;
        }
        switch (part.kind) {
        case PartKind::pipe: return int(layout.pipes[part.index].role);
        case PartKind::shaft: return int(layout.shafts[part.index].role);
        case PartKind::vessel: return int(layout.vessels[part.index].role);
        case PartKind::electricDevice: return int(layout.electricDevices[part.index].role);
        default: return 0;
        }
    }

    template<class T>
    PartKey keyOf(const EngineLayout<T>& layout, PartRef part) {
        if (!exists(layout, part)) {
            return {};
        }
        const int role = roleOf(layout, part);
        std::size_t ordinal = 0;
        for (std::size_t i = 0; i < part.index; ++i) {
            ordinal += roleOf(layout, PartRef{part.kind, i}) == role ? 1 : 0;
        }
        return {part.kind, role, ordinal};
    }

    template<class T>
    std::optional<PartRef> resolve(const EngineLayout<T>& layout, const PartKey& key) {
        std::size_t ordinal = 0;
        for (std::size_t i = 0; i < count(layout, key.kind); ++i) {
            if (roleOf(layout, PartRef{key.kind, i}) == key.role && ordinal++ == key.ordinal) {
                return PartRef{key.kind, i};
            }
        }
        return std::nullopt;
    }

    inline const char* name(PipeRole role) {
        switch (role) {
        case PipeRole::intake: return "INTAKE PIPE";
        case PipeRole::airInlet: return "AIR INLET";
        case PipeRole::exhaust: return "EXHAUST PIPE";
        case PipeRole::transfer: return "TRANSFER PORT";
        case PipeRole::oil: return "OIL PIPE";
        case PipeRole::coolant: return "COOLANT PIPE";
        case PipeRole::coolantJacket: return "COOLANT JACKET";
        case PipeRole::coolantBypass: return "COOLANT BYPASS";
        case PipeRole::fuelSupply: return "FUEL SUPPLY";
        }
        return "PIPE";
    }

    inline const char* name(ShaftRole role) {
        switch (role) {
        case ShaftRole::crankshaft: return "CRANKSHAFT";
        case ShaftRole::camshaft: return "CAMSHAFT";
        case ShaftRole::propeller: return "PROPELLER SHAFT";
        case ShaftRole::starter: return "STARTER SHAFT";
        case ShaftRole::accessory: return "ACCESSORY SHAFT";
        }
        return "SHAFT";
    }

    inline const char* name(VesselRole role) {
        switch (role) {
        case VesselRole::oilTank: return "OIL TANK";
        case VesselRole::oilPump: return "OIL PUMP";
        case VesselRole::oilCooler: return "OIL COOLER";
        case VesselRole::coolantPump: return "COOLANT PUMP";
        case VesselRole::radiator: return "RADIATOR";
        case VesselRole::headerTank: return "HEADER TANK";
        case VesselRole::carburettor: return "CARBURETTOR";
        case VesselRole::injectionPump: return "INJECTION PUMP";
        case VesselRole::fuelPump: return "ENGINE FUEL PUMP";
        }
        return "VESSEL";
    }

    inline const char* name(ElectricDeviceRole role) {
        switch (role) {
        case ElectricDeviceRole::battery: return "BATTERY";
        case ElectricDeviceRole::groundPower: return "GROUND POWER";
        case ElectricDeviceRole::generator: return "GENERATOR";
        case ElectricDeviceRole::bus: return "BUS BAR";
        case ElectricDeviceRole::starterMotor: return "STARTER MOTOR";
        case ElectricDeviceRole::instruments: return "INSTRUMENTS";
        case ElectricDeviceRole::accessoryLoad: return "ACCESSORY LOAD";
        case ElectricDeviceRole::fuelPump: return "FUEL BOOST PUMP";
        case ElectricDeviceRole::primingPump: return "OIL PRIMING PUMP";
        case ElectricDeviceRole::coolantPump: return "AUX COOLANT PUMP";
        }
        return "DEVICE";
    }

    // A part's name as shown, numbered among its kind and role ("OIL FEED 2"); a cylinder by its stamped number.
    template<class T>
    std::string partName(const EngineLayout<T>& layout, PartRef part) {
        if (!exists(layout, part)) {
            return "ENGINE BLOCK";
        }
        const auto key = keyOf(layout, part);
        std::size_t sameRole = 0;
        for (std::size_t i = 0; i < count(layout, part.kind); ++i) {
            sameRole += roleOf(layout, PartRef{part.kind, i}) == key.role ? 1 : 0;
        }
        const auto numbered = [&](std::string text) {
            return sameRole > 1 ? text + " " + std::to_string(key.ordinal + 1) : text;
        };
        switch (part.kind) {
        case PartKind::cylinder: return "CYLINDER " + std::to_string(layout.cylinders[part.index].number);
        case PartKind::pipe: return numbered(name(layout.pipes[part.index].role));
        case PartKind::shaft: return numbered(name(layout.shafts[part.index].role));
        case PartKind::bearing: return numbered("MAIN BEARING");
        case PartKind::vessel: return numbered(name(layout.vessels[part.index].role));
        case PartKind::gear: return numbered("TIMING GEAR");
        case PartKind::starter: return "STARTER FLYWHEEL";
        case PartKind::reductionGear: return "REDUCTION GEAR";
        case PartKind::supercharger: return "SUPERCHARGER";
        case PartKind::governor: return "PROP GOVERNOR";
        case PartKind::valve:
            return numbered(layout.valves[part.index].exhaust ? "EXHAUST VALVE" : "INTAKE VALVE");
        case PartKind::electricDevice: return numbered(name(layout.electricDevices[part.index].role));
        case PartKind::wire: {
            const auto& wire = layout.wires[part.index];
            const auto end = [&](std::size_t device) -> std::string {
                return device < layout.electricDevices.size() ? name(layout.electricDevices[device].role) : "?";
            };
            return "WIRE " + end(wire.from) + " - " + end(wire.to);
        }
        case PartKind::none: break;
        }
        return "PART";
    }

    // ---- Layout changes ----

    struct DeleteEdit { PartKey part; };

    // The volume ID alone cannot identify a runner: a whole bank may share
    // one gas volume. Match only a port at an end, never a passing segment.
    template<class T>
    bool attachedRoute(const EngineLayout<T>& layout, PartRef part, const PipeRoute<T>& route) {
        if (route.path_m.size() < 2) return false;
        using enum PartKind;
        const auto i = part.index;
        const auto at = [&](const LayoutPoint<T>& p, T radius) {
            const T fit = fluid_circuit::joinTolerance_m(route);
            if (part.kind == vessel) {
                const auto& v = layout.vessels[i];
                return (v.role == VesselRole::carburettor || v.role == VesselRole::fuelPump || v.role == VesselRole::injectionPump)
                    && (route.role == PipeRole::fuelSupply || (v.role == VesselRole::carburettor &&
                        (route.role == PipeRole::airInlet || route.role == PipeRole::intake)))
                    && fluid_circuit::detail::insideBox(p,v.centre_m,v.halfSize_m,fit);
            }
            if (part.kind == electricDevice && route.role == PipeRole::fuelSupply) {
                const auto& d = layout.electricDevices[i];
                return d.role == ElectricDeviceRole::fuelPump &&
                    fluid_circuit::detail::insideBox(p,d.centre_m,d.halfSize_m,fit);
            }
            const auto drum = [&](const LayoutPoint<T>& centre, T width, T r) {
                return std::abs(p[0]-centre[0]) <= width/2+fit &&
                       std::hypot(p[1]-centre[1],p[2]-centre[2]) <= r+fit;
            };
            if (part.kind == supercharger && (route.role == PipeRole::intake || route.role == PipeRole::airInlet)) {
                const auto& blower = *layout.supercharger;
                for (std::size_t s = 0; s < blower.stageCount; ++s)
                    if (drum(blower.impellerCentre_m[s],blower.impellerWidth_m,blower.impellerRadius_m[s])) return true;
            }
            if (part.kind == bearing && isOilPipe(route.role)) {
                const auto& b = layout.bearings[i];
                return drum(b.centre_m,b.length_m,b.radius_m);
            }
            if (part.kind == reductionGear && isOilPipe(route.role)) {
                const auto& g = *layout.reductionGear;
                return drum({g.x_m,0,0},g.width_m,g.ringRadius_m);
            }
            if (part.kind == shaft && isOilPipe(route.role)) {
                const auto& s = layout.shafts[i];
                return fluid_circuit::detail::distanceToSegment(p,s.from_m,s.to_m) <= radius;
            }
            if ((part.kind == cylinder || part.kind == valve) && isGasPipe(route.role)) {
                const auto& c = layout.cylinders[part.kind == cylinder ? i : layout.valves[i].cylinder];
                if (part.kind == valve) {
                    const auto& v = layout.valves[i];
                    if (route.role != (v.exhaust ? PipeRole::exhaust : PipeRole::intake)) return false;
                    // A shared port remains until its last valve is removed.
                    if (std::ranges::any_of(layout.valves,[&](const auto& other) {
                        return &other != &v && other.cylinder == v.cylinder && other.exhaust == v.exhaust;
                    })) return false;
                }
                if (route.pipeId == c.chamberPipe) return true;
                const T head = c.headDistance_m();
                // Piston-controlled ports sit in the liner, below the head.
                const bool sidePort = route.role == PipeRole::transfer ||
                    (route.role == PipeRole::exhaust && layout.valves.empty());
                const T start = sidePort ? head - c.stroke_m : head;
                return std::abs(p[0]-c.axialPosition_m) <= c.bore_m/2 &&
                    fluid_circuit::detail::distanceToSegment(p,c.point(start),c.point(head)) <= c.bore_m/2 + radius;
            }
            return false;
        };
        return at(route.path_m.front(),route.diameterAt_m(0)/2) ||
            (!route.outlet && at(route.path_m.back(),route.diameterAt_m(route.path_m.size()-1)/2));
    }

    template<class T>
    void detachRoutes(EngineLayout<T>& layout, PartRef part, std::vector<PartRef>& removed) {
        using namespace fluid_circuit;
        std::vector<bool> drop(layout.pipes.size());
        for (std::size_t i = 0; i < drop.size(); ++i)
            drop[i] = part == PartRef{PartKind::pipe,i} || attachedRoute(layout,part,layout.pipes[i]);
        // Removing a manifold also removes its branch runners. Only the branch
        // endpoint has to land on the header, never the other way round. A
        // runner removed from a cylinder must not take the whole bank with it.
        if (part.kind == PartKind::pipe && isGasPipe(layout.pipes[part.index].role)) {
            const auto& header = layout.pipes[part.index];
            for (std::size_t i = 0; i < layout.pipes.size(); ++i) {
                const auto& branch = layout.pipes[i];
                if (drop[i] || branch.role != header.role || !branch.pipeId || branch.pipeId != header.pipeId)
                    continue;
                const auto joins = [&](const LayoutPoint<T>& p) {
                    const auto& path = header.path_m;
                    // Coincident ends are unions, not tees: neither line owns the other.
                    const T tolerance = T(.0001);
                    for (auto end : {path.front(), path.back()})
                        if (std::hypot(p[0]-end[0], p[1]-end[1], p[2]-end[2]) <= tolerance) return false;
                    for (std::size_t j = 1; j < path.size(); ++j)
                        if (fluid_circuit::detail::distanceToSegment(p, path[j-1], path[j]) <= tolerance) return true;
                    return false;
                };
                drop[i] = joins(branch.path_m.front()) || (!branch.outlet && joins(branch.path_m.back()));
            }
        }
        for (auto circuit : {Circuit::oil, Circuit::coolant}) {
            bool affected = part.kind == PartKind::vessel && inCircuit(layout.vessels[part.index].role, circuit);
            for (std::size_t i = 0; !affected && i < drop.size(); ++i)
                affected = drop[i] && inCircuit(layout.pipes[i].role, circuit);
            if (!affected) continue;
            const auto report = analyse(layout,circuit);
            for (std::size_t n=0; n<report.pipes.size(); ++n)
                for (auto port : report.ports[n])
                    if (port.kind == Port::Kind::vessel && part == PartRef{PartKind::vessel,port.index})
                        drop[report.pipes[n]] = true;
            // A tee on a deleted hose loses its support too, unless another
            // line or the engine itself still seats that end.
            bool changed;
            do {
                changed = false;
                for (std::size_t n=0; n<report.pipes.size(); ++n) {
                    const auto id = report.pipes[n];
                    if (drop[id]) continue;
                    for (int end : {0,1}) {
                        const auto port = report.ports[n][end];
                        if (port.kind != Port::Kind::pipe || !drop[port.index]) continue;
                        const auto& path = layout.pipes[id].path_m;
                        const auto& point = end ? path.back() : path.front();
                        if (circuit == Circuit::oil && shellContains(layout.shell,point)) continue;
                        bool supported = false;
                        for (auto j : report.pipes) if (j != id && !drop[j]) {
                            const auto& other = layout.pipes[j];
                            for (std::size_t k=1; k<other.path_m.size(); ++k)
                                if (fluid_circuit::detail::distanceToSegment(point,other.path_m[k-1],other.path_m[k])
                                    <= teeTolerance_m(circuit, point, layout.pipes[id], other)) supported = true;
                        }
                        if (!supported) { drop[id] = changed = true; break; }
                    }
                }
            } while (changed);
        }
        for (std::size_t i=drop.size(); i-- > 0;) if (drop[i]) {
            if (part != PartRef{PartKind::pipe,i}) removed.push_back({PartKind::pipe,i});
            layout.pipes.erase(layout.pipes.begin()+i);
        }
    }

    // Returns every removed part in the old layout's index space.
    template<class T>
    std::vector<PartRef> apply(EngineLayout<T>& layout, const DeleteEdit& edit) {
        const auto part = resolve(layout, edit.part);
        if (!part) {
            throw std::invalid_argument("The selected component no longer exists");
        }
        std::vector<PartRef> removed{*part};
        if (part->kind == PartKind::wire) {
            layout.wires.erase(layout.wires.begin() + part->index);
        } else if (part->kind == PartKind::electricDevice) {
            for (std::size_t i = 0; i < layout.wires.size(); ++i) {
                auto& wire = layout.wires[i];
                if (wire.from == part->index || wire.to == part->index) {
                    removed.push_back({PartKind::wire, i});
                } else {
                    if (wire.from > part->index) --wire.from;
                    if (wire.to > part->index) --wire.to;
                }
            }
            for (std::size_t i = removed.size(); i-- > 1;) {
                layout.wires.erase(layout.wires.begin() + removed[i].index);
            }
            const auto before = layout.pipes.size();
            detachRoutes(layout,*part,removed);
            if (layout.pipes.size() != before) layout.incomplete = true;
            layout.electricDevices.erase(layout.electricDevices.begin() + part->index);
        } else {
            using fluid_circuit::Circuit;
            using enum PartKind;
            const auto index = part->index;
            const auto erase = [index](auto& items) { items.erase(items.begin() + index); };
            std::optional<Circuit> circuit;
            if (part->kind == pipe) {
                const auto& route = layout.pipes[index];
                if (!route.pipeId && isOilPipe(route.role)) circuit = Circuit::oil;
                if (!route.pipeId && isCoolantPipe(route.role)) circuit = Circuit::coolant;
            }
            detachRoutes(layout,*part,removed);
            switch (part->kind) {
            case cylinder:
                for (std::size_t v = layout.valves.size(); v-- > 0;) {
                    auto& owner = layout.valves[v].cylinder;
                    if (owner == index) {
                        removed.push_back({valve, v});
                        layout.valves.erase(layout.valves.begin() + v);
                    } else if (owner > index) --owner;
                }
                std::erase_if(layout.ignitionLeads, [&](const auto& lead) {
                    return lead.cylinderNumber == layout.cylinders[index].number;
                });
                erase(layout.cylinders);
                break;
            case valve: erase(layout.valves); break;
            case shaft:
                if (layout.governor && layout.governor->shaft) {
                    auto& drive = layout.governor->shaft;
                    if (*drive == index) drive.reset();
                    else if (*drive > index) --*drive;
                }
                erase(layout.shafts);
                break;
            case bearing: erase(layout.bearings); break;
            case gear: erase(layout.gears); break;
            case starter:
                layout.starter.reset();
                std::erase_if(layout.shell, [](const auto& casting) { return casting.mount == ShellMount::starter; });
                break;
            case reductionGear: layout.reductionGear.reset(); break;
            case supercharger: layout.supercharger.reset(); break;
            case governor: layout.governor.reset(); break;
            case vessel: {
                const auto role = layout.vessels[index].role;
                for (auto c : {Circuit::oil, Circuit::coolant}) {
                    if (!fluid_circuit::inCircuit(role, c)) continue;
                    circuit = c;
                }
                erase(layout.vessels);
                break;
            }
            case pipe: break; // removed with its branches above
            case wire: case electricDevice: case none: break; // handled above
            }
            // Live plumbing changes can keep running. Never silently put a deleted
            // solver-owned part back, or simulate a disconnected hydraulic circuit.
            if (!circuit || !fluid_circuit::analyse(layout, *circuit).sound()) layout.incomplete = true;
            if (layout.incomplete && layout.governor && circuit == Circuit::oil)
                layout.governor->oilPort.reset();
        }
        return removed;
    }

    enum class Adjustment { moveX, moveY, moveZ, size, turn, diameter, crossSection, castingDensity };

    struct LayoutEdit {
        PartKey part;                // kind none: the whole block (casting density)
        Adjustment adjustment = Adjustment::moveX;
        int steps = 0;
    };

    constexpr double moveStep_m = 0.01;
    constexpr double interiorStep_m = 0.002;      // bearings and gears inside the castings move by millimetres
    constexpr double swingStep_rad = std::numbers::pi / 12;   // the starter swings 15 degrees round the crank axis
    constexpr double sizeStep = 1.05;
    constexpr double diameterStep_m = 0.001;
    constexpr double crossSectionStep = 1.25;
    constexpr double densityStep = 1.02;
    constexpr double minimumHalfSize_m = 0.01, maximumHalfSize_m = 0.45;
    constexpr double minimumDiameter_m = 0.006, maximumDiameter_m = 0.06;
    constexpr double minimumCrossSection_m2 = 0.5e-6, maximumCrossSection_m2 = 70e-6;
    constexpr double minimumCastingDensity = 400, maximumCastingDensity = 3000;
    constexpr double placementReach_m = 0.3;      // how far beyond the shell a vessel or device may stand
    constexpr double runningClearance_m = 0.002;  // between a turning drum and its neighbours or the crank's sweep
    constexpr double driveReach_m = 0.06;         // how far from the castings a generator's drive pad may stand
    constexpr double minimumShaftLength_m = 0.02;

    // What may be changed on a part; for none, on the whole block. Parts on the crank axis (bearings, the timing
    // train, the reduction gear) only slide along it; the starter flywheel moves and swings round it; the
    // starter motor is geared to the flywheel and the generator to its drive, so neither turns on its own.
    template<class T>
    std::vector<Adjustment> adjustments(const EngineLayout<T>& layout, PartRef part) {
        if (!exists(layout, part)) {
            return {Adjustment::castingDensity};
        }
        switch (part.kind) {
        case PartKind::vessel:
            if (layout.vessels[part.index].role == VesselRole::radiator) {
                // A radiator stays square to the slipstream.
                return {Adjustment::moveX, Adjustment::moveY, Adjustment::moveZ, Adjustment::size};
            }
            return {Adjustment::moveX, Adjustment::moveY, Adjustment::moveZ, Adjustment::size, Adjustment::turn};
        case PartKind::electricDevice:
            switch (layout.electricDevices[part.index].role) {
            case ElectricDeviceRole::starterMotor: return {};
            case ElectricDeviceRole::generator: return {Adjustment::moveX, Adjustment::moveY, Adjustment::moveZ};
            default: return {Adjustment::moveX, Adjustment::moveY, Adjustment::moveZ, Adjustment::turn};
            }
        case PartKind::bearing:
        case PartKind::gear:
        case PartKind::reductionGear:
            return {Adjustment::moveX};
        case PartKind::starter: {
            const auto& c = layout.starter->flywheelCentre_m;
            if (std::hypot(c[1], c[2]) > T(1e-6)) {
                return {Adjustment::moveX, Adjustment::moveY, Adjustment::moveZ, Adjustment::turn};
            }
            return {Adjustment::moveX, Adjustment::moveY, Adjustment::moveZ};
        }
        case PartKind::pipe:
            if (!isGasPipe(layout.pipes[part.index].role)) {
                return {Adjustment::diameter};   // a gas pipe's bore is its gas volume's, set by the design
            }
            return {};
        case PartKind::wire:
            return {Adjustment::crossSection};
        default:
            return {};
        }
    }

    // Where a placed part stands: a box's centre or a drum's centre on its axis; none for the parts the design
    // or their ends place (cylinders, shafts, pipes, wires).
    template<class T>
    std::optional<LayoutPoint<T>> placement(const EngineLayout<T>& layout, PartRef part) {
        if (!exists(layout, part)) {
            return std::nullopt;
        }
        switch (part.kind) {
        case PartKind::vessel: return layout.vessels[part.index].centre_m;
        case PartKind::electricDevice: return layout.electricDevices[part.index].centre_m;
        case PartKind::bearing: return layout.bearings[part.index].centre_m;
        case PartKind::gear: return layout.gears[part.index].centre_m;
        case PartKind::reductionGear: return LayoutPoint<T>{layout.reductionGear->x_m, T(0), T(0)};
        case PartKind::starter: return layout.starter->flywheelCentre_m;
        default: return std::nullopt;
        }
    }

    // How a part is placed, for the dialog: what fixes it, or how it may move.
    template<class T>
    const char* placementNote(const EngineLayout<T>& layout, PartRef part) {
        if (!exists(layout, part)) {
            return nullptr;
        }
        switch (part.kind) {
        case PartKind::cylinder: return "SET BY THE DESIGN";
        case PartKind::pipe: return isGasPipe(layout.pipes[part.index].role) ? "FOLLOWS ITS PORTS" : "FOLLOWS ITS ENDS";
        case PartKind::shaft:
            switch (layout.shafts[part.index].role) {
            case ShaftRole::crankshaft: return "ON THE CYLINDERS' THROWS";
            case ShaftRole::camshaft: return "OVER THE VALVES";
            case ShaftRole::propeller: return "FROM ITS GEAR TO THE HUB";
            case ShaftRole::starter: return "TO THE STARTER JAW";
            case ShaftRole::accessory: return "FOLLOWS ITS GENERATOR";
            }
            return nullptr;
        case PartKind::bearing: return "SLIDES ALONG ITS SHAFT";
        case PartKind::gear: return "THE TRAIN SLIDES AS ONE";
        case PartKind::reductionGear: return "SLIDES ON THE CRANK AXIS";
        case PartKind::starter: return "MOVES, SWINGS ROUND THE CRANK";
        case PartKind::electricDevice:
            switch (layout.electricDevices[part.index].role) {
            case ElectricDeviceRole::starterMotor: return "GEARED TO THE FLYWHEEL";
            case ElectricDeviceRole::generator: return "CARRIES ITS DRIVE SHAFT";
            default: return nullptr;
            }
        case PartKind::wire: return "FOLLOWS ITS DEVICES";
        default: return nullptr;
        }
    }

    // The box the shell spans, grown by margin.
    template<class T>
    std::array<LayoutPoint<T>, 2> shellBounds(const EngineLayout<T>& layout, T margin) {
        LayoutPoint<T> low{}, high{};
        bool any = false;
        const auto grow = [&](const LayoutPoint<T>& p, T r) {
            for (int k = 0; k < 3; ++k) {
                low[k] = any ? std::min(low[k], p[k] - r) : p[k] - r;
                high[k] = any ? std::max(high[k], p[k] + r) : p[k] + r;
            }
            any = true;
        };
        for (const auto& part : layout.shell) {
            if (part.shape == ShellShape::box) {
                const T across = std::hypot(part.b_m[1], part.b_m[2]);
                grow({part.a_m[0] - part.b_m[0], part.a_m[1], part.a_m[2]}, across);
                grow({part.a_m[0] + part.b_m[0], part.a_m[1], part.a_m[2]}, across);
            } else {
                grow(part.a_m, part.radiusA_m);
                grow(part.b_m, part.radiusB_m);
            }
        }
        for (int k = 0; k < 3; ++k) {
            low[k] -= margin;
            high[k] += margin;
        }
        return {low, high};
    }

    namespace detail {
        // A turning drum along x: a bearing, a gear, the reduction gear or the starter's flywheel.
        template<class T>
        struct Drum {
            LayoutPoint<T> centre{};
            T halfLength{};
            T radius{};
            bool contains(const LayoutPoint<T>& p, T margin) const {
                return std::abs(p[0] - centre[0]) <= halfLength + margin
                       && std::hypot(p[1] - centre[1], p[2] - centre[2]) <= radius + margin;
            }
            // Closer than the margin; a gap of exactly the margin (to rounding) is clear.
            bool overlaps(const Drum& other, T margin) const {
                // XML coordinates come from the single-precision desk. Subtracting
                // two metre-scale positions can lose about 0.1 micrometres.
                const T fit = margin - T(1e-7);
                return std::abs(centre[0] - other.centre[0]) < halfLength + other.halfLength + fit
                       && std::hypot(centre[1] - other.centre[1], centre[2] - other.centre[2])
                              < radius + other.radius + fit;
            }
        };

        enum class DrumGroup { bearing, timingGears, reductionGear, starter };

        template<class T>
        struct PlacedDrum {
            DrumGroup group;
            std::size_t index;
            Drum<T> drum;
        };

        template<class T>
        Drum<T> bearingDrum(const BearingLayout<T>& b) { return {b.centre_m, T(0.5) * b.length_m, T(1.18) * b.radius_m}; }
        template<class T>
        Drum<T> gearDrum(const GearLayout<T>& g) { return {g.centre_m, T(0.5) * g.width_m, layout_design::gearTip_m(g)}; }
        template<class T>
        Drum<T> reductionDrum(const ReductionGearLayout<T>& g) {
            return {{g.x_m, T(0), T(0)}, T(0.5) * g.width_m, T(1.12) * g.ringRadius_m};
        }
        template<class T>
        Drum<T> starterDrum(const StarterLayout<T>& s) {
            return {s.flywheelCentre_m, T(0.5) * s.flywheelWidth_m, s.flywheelRadius_m};
        }

        template<class T>
        std::vector<PlacedDrum<T>> drums(const EngineLayout<T>& layout) {
            std::vector<PlacedDrum<T>> result;
            for (std::size_t i = 0; i < layout.bearings.size(); ++i) {
                result.push_back({DrumGroup::bearing, i, bearingDrum(layout.bearings[i])});
            }
            for (std::size_t i = 0; i < layout.gears.size(); ++i) {
                result.push_back({DrumGroup::timingGears, i, gearDrum(layout.gears[i])});
            }
            if (layout.reductionGear) {
                result.push_back({DrumGroup::reductionGear, 0, reductionDrum(*layout.reductionGear)});
            }
            if (layout.starter) {
                result.push_back({DrumGroup::starter, 0, starterDrum(*layout.starter)});
            }
            return result;
        }

        /*
            Throws unless the drum keeps the running clearance from the crank's, rods' and pistons' sweep, from
            the other drums (all of its own group, or only itself when `index` is given) and, for a part off
            the shafts (the starter flywheel), from the crankshaft and camshafts.
        */
        template<class T>
        void requireClear(const EngineLayout<T>& layout, const Drum<T>& drum, DrumGroup group,
                          std::optional<std::size_t> index, bool offTheShafts, const std::string& what) {
            const T margin = T(runningClearance_m);
            bool hit = false;
            const layout_design::Visit<T> visit = [&](const LayoutPoint<T>& p) { hit = hit || drum.contains(p, margin); };
            for (const auto& cylinder : layout.cylinders) {
                layout_design::cylinderSamples(cylinder, visit);
            }
            if (hit) {
                throw std::invalid_argument(what + " would foul the crank, a rod or a piston");
            }
            if (offTheShafts) {
                for (const auto& shaft : layout.shafts) {
                    if (shaft.role == ShaftRole::crankshaft || shaft.role == ShaftRole::camshaft) {
                        layout_design::shaftSamples(shaft, visit);
                    }
                }
                if (hit) {
                    throw std::invalid_argument(what + " would foul a shaft");
                }
            }
            for (const auto& other : drums(layout)) {
                const bool own = other.group == group && (!index || other.index == *index);
                if (!own && drum.overlaps(other.drum, margin)) {
                    throw std::invalid_argument(what + " would foul a bearing or gear beside it");
                }
            }
        }

        template<class T>
        bool onAxisOf(const LayoutPoint<T>& p, const LayoutPoint<T>& axisPoint) {
            return std::abs(p[1] - axisPoint[1]) < T(1e-6) && std::abs(p[2] - axisPoint[2]) < T(1e-6);
        }

        // Moves (and turns a quarter turn per step about z) the ends of whatever is attached to a box.
        template<class T>
        void carryAttached(EngineLayout<T>& layout, PartRef part, const LayoutPoint<T>& centre,
                           const LayoutPoint<T>& half, const LayoutPoint<T>& shift, int quarterTurns) {
            const auto carry = [&](LayoutPoint<T>& p) {
                LayoutPoint<T> r = sub(p, centre);
                for (int q = 0; q < ((quarterTurns % 4) + 4) % 4; ++q) {
                    r = {-r[1], r[0], r[2]};
                }
                p = {centre[0] + r[0] + shift[0], centre[1] + r[1] + shift[1], centre[2] + r[2] + shift[2]};
            };
            if (part.kind == PartKind::vessel) {
                for (auto& pipe : layout.pipes) {
                    if (pipe.path_m.size() < 2) {
                        continue;
                    }
                    const T tolerance = fluid_circuit::joinTolerance_m(pipe);
                    for (auto* end : {&pipe.path_m.front(), &pipe.path_m.back()}) {
                        if (fluid_circuit::detail::insideBox(*end, centre, half, tolerance)) {
                            carry(*end);
                        }
                    }
                }
            } else {
                for (auto& wire : layout.wires) {
                    if (wire.path_m.empty()) {
                        continue;
                    }
                    if (wire.from == part.index) {
                        carry(wire.path_m.front());
                    }
                    if (wire.to == part.index) {
                        carry(wire.path_m.back());
                    }
                }
            }
        }

        /*
            A generator is driven along x by its accessory shaft from a pad on the castings: moving it across
            carries the shaft and pad along, moving it fore or aft stretches the shaft. The pad must stay on the
            castings and the shaft must keep some length.
        */
        template<class T>
        void carryGeneratorDrive(EngineLayout<T>& layout, const LayoutPoint<T>& centre, const LayoutPoint<T>& half,
                                 const LayoutPoint<T>& shift) {
            constexpr T tolerance = T(0.005);
            const auto carry = [&](LayoutPoint<T>& p) {
                const bool atGenerator = fluid_circuit::detail::insideBox(p, centre, half, tolerance);
                p[0] += atGenerator ? shift[0] : T(0);
                p[1] += shift[1];
                p[2] += shift[2];
            };
            for (auto& shaft : layout.shafts) {
                if (shaft.role != ShaftRole::accessory) {
                    continue;
                }
                const bool fromAt = fluid_circuit::detail::insideBox(shaft.from_m, centre, half, tolerance);
                const bool toAt = fluid_circuit::detail::insideBox(shaft.to_m, centre, half, tolerance);
                if (fromAt == toAt) {
                    continue;
                }
                carry(shaft.from_m);
                carry(shaft.to_m);
                if (std::sqrt(dot(sub(shaft.to_m, shaft.from_m), sub(shaft.to_m, shaft.from_m)))
                    < T(minimumShaftLength_m)) {
                    throw std::invalid_argument("The generator would leave no room for its drive shaft");
                }
                const auto& pad = fromAt ? shaft.to_m : shaft.from_m;
                const bool onCastings = std::ranges::any_of(layout.shell, [&](const ShellPart<T>& casting) {
                    return casting.mount == ShellMount::block && casting.contains(pad, T(driveReach_m));
                });
                if (!onCastings) {
                    throw std::invalid_argument("The generator's drive pad would leave the castings");
                }
            }
            for (auto& casting : layout.shell) {
                if (casting.mount == ShellMount::generatorDrive) {
                    carry(casting.a_m);
                    if (casting.shape == ShellShape::cylinder) {
                        carry(casting.b_m);
                    }
                }
            }
        }

        template<class T>
        void requireWithin(T value, double low, double high, const char* what) {
            if (!(value >= T(low) * T(0.9999) && value <= T(high) * T(1.0001))) {
                throw std::invalid_argument(std::string(what) + " out of the reasonable range");
            }
        }

        template<class T>
        void requireNearTheEngine(const EngineLayout<T>& layout, const LayoutPoint<T>& centre, const std::string& what) {
            const auto [low, high] = shellBounds(layout, T(placementReach_m));
            for (int k = 0; k < 3; ++k) {
                if (!layout.shell.empty() && (centre[k] < low[k] || centre[k] > high[k])) {
                    throw std::invalid_argument(what + " would stand too far from the engine");
                }
            }
        }

        // A main or propeller bearing slides along its shaft, its oil feeds with it.
        template<class T>
        void slideBearing(EngineLayout<T>& layout, std::size_t index, int steps, const std::string& what) {
            auto& bearing = layout.bearings[index];
            const auto old = bearing;
            const T dx = T(interiorStep_m) * T(steps);
            bearing.centre_m[0] += dx;
            const auto carried = [&](T x) {
                return std::ranges::any_of(layout.shafts, [&](const ShaftLayout<T>& shaft) {
                    return (shaft.role == ShaftRole::crankshaft || shaft.role == ShaftRole::propeller)
                           && onAxisOf(shaft.from_m, bearing.centre_m) && onAxisOf(shaft.to_m, bearing.centre_m)
                           && x >= std::min(shaft.from_m[0], shaft.to_m[0]) - T(1e-9)
                           && x <= std::max(shaft.from_m[0], shaft.to_m[0]) + T(1e-9);
                });
            };
            if (!carried(bearing.centre_m[0] - T(0.5) * bearing.length_m)
                || !carried(bearing.centre_m[0] + T(0.5) * bearing.length_m)) {
                throw std::invalid_argument(what + " would run off its shaft");
            }
            requireClear(layout, bearingDrum(bearing), DrumGroup::bearing, index, false, what);
            for (auto& pipe : layout.pipes) {
                if (isGasPipe(pipe.role) || pipe.path_m.size() < 2) {
                    continue;
                }
                const T tolerance = fluid_circuit::joinTolerance_m(pipe);
                for (auto* end : {&pipe.path_m.front(), &pipe.path_m.back()}) {
                    const auto& p = *end;
                    if (std::hypot(p[1] - old.centre_m[1], p[2] - old.centre_m[2]) <= old.radius_m + tolerance
                        && std::abs(p[0] - old.centre_m[0]) <= T(0.5) * old.length_m + tolerance) {
                        (*end)[0] += dx;
                    }
                }
            }
        }

        /*
            The timing train slides along x as one, its cases and the camshafts' tails with it; the crankshaft
            must still reach back to carry its gear.
        */
        template<class T>
        void slideTimingTrain(EngineLayout<T>& layout, int steps) {
            const T dx = T(interiorStep_m) * T(steps);
            const auto& first = layout.gears.front();
            const T oldTail = first.centre_m[0] - T(0.5) * first.width_m - T(timingTrainGap_m);
            for (auto& gear : layout.gears) {
                gear.centre_m[0] += dx;
            }
            for (auto& casting : layout.shell) {
                if (casting.mount == ShellMount::timingGears) {
                    casting.a_m[0] += dx;
                    casting.b_m[0] += dx;
                }
            }
            for (auto& shaft : layout.shafts) {
                auto& tail = shaft.from_m[0] < shaft.to_m[0] ? shaft.from_m : shaft.to_m;
                if (shaft.role == ShaftRole::camshaft && std::abs(tail[0] - oldTail) < T(1e-6)) {
                    // Carry the oil gallery connections seated on the moving cam end.
                    for (auto& pipe : layout.pipes) {
                        if (!isOilPipe(pipe.role) || pipe.path_m.size() < 2) continue;
                        for (auto* end : {&pipe.path_m.front(), &pipe.path_m.back()}) {
                            if (onAxisOf(*end, tail) && std::abs((*end)[0] - tail[0]) < T(1e-6))
                                (*end)[0] += dx;
                        }
                    }
                    tail[0] += dx;
                } else if (shaft.role == ShaftRole::crankshaft && tail[0] > oldTail + dx + T(1e-9)) {
                    throw std::invalid_argument("The crankshaft would not reach the crank gear there");
                }
            }
            for (std::size_t i = 0; i < layout.gears.size(); ++i) {
                requireClear(layout, gearDrum(layout.gears[i]), DrumGroup::timingGears, std::nullopt, false,
                             std::string("The timing train"));
            }
        }

        // The reduction gear slides along the crank axis; the crankshaft and propeller shaft meet it there.
        template<class T>
        void slideReductionGear(EngineLayout<T>& layout, int steps) {
            auto& gear = *layout.reductionGear;
            const T old = gear.x_m;
            const T dx = T(interiorStep_m) * T(steps);
            gear.x_m += dx;
            const LayoutPoint<T> axis{};
            for (auto& shaft : layout.shafts) {
                if (!onAxisOf(shaft.from_m, axis) || !onAxisOf(shaft.to_m, axis)) {
                    continue;
                }
                bool moved = false;
                for (auto* end : {&shaft.from_m, &shaft.to_m}) {
                    if (std::abs((*end)[0] - old) < T(1e-6)) {
                        (*end)[0] += dx;
                        moved = true;
                    }
                }
                if (moved && std::abs(shaft.to_m[0] - shaft.from_m[0]) < T(minimumShaftLength_m)) {
                    throw std::invalid_argument("The reduction gear would leave no shaft beside it");
                }
            }
            requireClear(layout, reductionDrum(gear), DrumGroup::reductionGear, std::nullopt, false,
                         std::string("The reduction gear"));
        }

        /*
            The inertia starter's flywheel moves, or swings round the crank axis; its drum and the drive casing
            to the jaw on the crankshaft are rebuilt round it, and the winding motor behind it and its cable
            follow it.
        */
        template<class T>
        void moveStarter(EngineLayout<T>& layout, Adjustment adjustment, int steps) {
            auto& starter = *layout.starter;
            const T angle = adjustment == Adjustment::turn ? T(swingStep_rad) * T(steps) : T(0);
            const T c = std::cos(angle), s = std::sin(angle);
            LayoutPoint<T> shift{};
            if (adjustment == Adjustment::moveX || adjustment == Adjustment::moveY || adjustment == Adjustment::moveZ) {
                shift[adjustment == Adjustment::moveX ? 0 : adjustment == Adjustment::moveY ? 1 : 2] =
                    T(moveStep_m) * T(steps);
            }
            const auto carry = [&](LayoutPoint<T>& p) {
                p = {p[0] + shift[0], c * p[1] - s * p[2] + shift[1], s * p[1] + c * p[2] + shift[2]};
            };
            carry(starter.flywheelCentre_m);
            std::erase_if(layout.shell, [](const ShellPart<T>& casting) { return casting.mount == ShellMount::starter; });
            addStarterHousing(layout);
            for (std::size_t i = 0; i < layout.electricDevices.size(); ++i) {
                if (layout.electricDevices[i].role != ElectricDeviceRole::starterMotor) {
                    continue;
                }
                carry(layout.electricDevices[i].centre_m);
                for (auto& wire : layout.wires) {
                    if (!wire.path_m.empty() && wire.from == i) {
                        carry(wire.path_m.front());
                    }
                    if (!wire.path_m.empty() && wire.to == i) {
                        carry(wire.path_m.back());
                    }
                }
            }
            requireClear(layout, starterDrum(starter), DrumGroup::starter, std::nullopt, true,
                         std::string("The starter flywheel"));
        }
    }

    // Applies one change; throws std::invalid_argument (leaving the layout as it was) when the part is gone or the
    // change would take it beyond reason. The plumbing is checked by CombustionEngine::setLayout.
    template<class T>
    void apply(EngineLayout<T>& layout, const LayoutEdit& edit) {
        if (edit.part.kind == PartKind::none) {
            if (edit.adjustment != Adjustment::castingDensity) {
                throw std::invalid_argument("The engine block can only change its casting density");
            }
            const T density = layout.castingDensity_kg_m3 * T(std::pow(densityStep, edit.steps));
            detail::requireWithin(density, minimumCastingDensity, maximumCastingDensity, "The casting density is");
            layout.castingDensity_kg_m3 = density;
            return;
        }
        const auto found = resolve(layout, edit.part);
        if (!found) {
            throw std::invalid_argument("The edited part is no longer in the engine");
        }
        const PartRef part = *found;
        const auto allowed = adjustments(layout, part);
        if (std::ranges::find(allowed, edit.adjustment) == allowed.end()) {
            throw std::invalid_argument(partName(layout, part) + " cannot be changed that way");
        }
        auto edited = layout;
        if (part.kind == PartKind::pipe) {
            auto& pipe = edited.pipes[part.index];
            const T change = T(diameterStep_m) * T(edit.steps);
            pipe.diameter_m += change;
            detail::requireWithin(pipe.diameter_m, minimumDiameter_m, maximumDiameter_m, "The pipe bore is");
            for (auto& d : pipe.diameters_m) {
                d = std::clamp(d + change, T(minimumDiameter_m), T(maximumDiameter_m));
            }
        } else if (part.kind == PartKind::wire) {
            auto& wire = edited.wires[part.index];
            wire.crossSection_m2 *= T(std::pow(crossSectionStep, edit.steps));
            detail::requireWithin(wire.crossSection_m2, minimumCrossSection_m2, maximumCrossSection_m2,
                                  "The wire gauge is");
        } else if (part.kind == PartKind::bearing) {
            detail::slideBearing(edited, part.index, edit.steps, partName(layout, part));
        } else if (part.kind == PartKind::gear) {
            detail::slideTimingTrain(edited, edit.steps);
        } else if (part.kind == PartKind::reductionGear) {
            detail::slideReductionGear(edited, edit.steps);
        } else if (part.kind == PartKind::starter) {
            detail::moveStarter(edited, edit.adjustment, edit.steps);
            detail::requireNearTheEngine(layout, edited.starter->flywheelCentre_m, partName(layout, part));
        } else {
            const bool vessel = part.kind == PartKind::vessel;
            auto& centre = vessel ? edited.vessels[part.index].centre_m : edited.electricDevices[part.index].centre_m;
            auto& half = vessel ? edited.vessels[part.index].halfSize_m : edited.electricDevices[part.index].halfSize_m;
            const LayoutPoint<T> oldCentre = centre, oldHalf = half;
            LayoutPoint<T> shift{};
            int quarterTurns = 0;
            switch (edit.adjustment) {
            case Adjustment::moveX: shift[0] = T(moveStep_m) * T(edit.steps); break;
            case Adjustment::moveY: shift[1] = T(moveStep_m) * T(edit.steps); break;
            case Adjustment::moveZ: shift[2] = T(moveStep_m) * T(edit.steps); break;
            case Adjustment::turn: quarterTurns = edit.steps; break;
            case Adjustment::size: {
                const T scale = T(std::pow(sizeStep, edit.steps));
                for (int k = 0; k < 3; ++k) {
                    half[k] *= scale;
                    detail::requireWithin(half[k], minimumHalfSize_m, maximumHalfSize_m, "The size is");
                }
                // The pipes stay on the faces they were joined to.
                for (auto& pipe : edited.pipes) {
                    if (pipe.path_m.size() < 2) {
                        continue;
                    }
                    const T tolerance = fluid_circuit::joinTolerance_m(pipe);
                    for (auto* end : {&pipe.path_m.front(), &pipe.path_m.back()}) {
                        if (fluid_circuit::detail::insideBox(*end, oldCentre, oldHalf, tolerance)) {
                            for (int k = 0; k < 3; ++k) {
                                (*end)[k] = oldCentre[k] + ((*end)[k] - oldCentre[k]) * scale;
                            }
                        }
                    }
                }
                break;
            }
            default: break;
            }
            if (quarterTurns % 2 != 0) {
                std::swap(half[0], half[1]);
            }
            for (int k = 0; k < 3; ++k) {
                centre[k] += shift[k];
            }
            detail::requireNearTheEngine(layout, centre, partName(layout, part));
            if (edit.adjustment != Adjustment::size) {
                detail::carryAttached(edited, part, oldCentre, oldHalf, shift, quarterTurns);
            }
            if (!vessel && edited.electricDevices[part.index].role == ElectricDeviceRole::generator) {
                detail::carryGeneratorDrive(edited, oldCentre, oldHalf, shift);
            }
        }
        layout = std::move(edited);
    }

    // ---- Design changes, which rebuild the engine ----

    template<class T>
    struct Design {
        T bore_m{};
        T stroke_m{};
        T rodRatio{};                   // connecting rod length over stroke
        T compressionRatio{};
        T pistonMass_kg{};
        std::optional<T> bankAngle_rad; // vee engines
        bool operator==(const Design&) const = default;
    };

    enum class DesignParameter { bore, stroke, rodRatio, bankAngle, compressionRatio, pistonMass };

    // One step of a design parameter, kept within reason of the loaded design; a bigger bore takes a heavier
    // piston along (its mass grows with the bore cubed). Throws std::invalid_argument beyond reason.
    template<class T>
    void step(Design<T>& design, const Design<T>& reference, DesignParameter parameter, int steps) {
        auto next = design;
        constexpr T degree = std::numbers::pi_v<T> / T(180);
        switch (parameter) {
        case DesignParameter::bore: {
            next.bore_m = design.bore_m + T(0.02) * reference.bore_m * T(steps);
            detail::requireWithin(next.bore_m, double(T(0.75) * reference.bore_m), double(T(1.25) * reference.bore_m),
                                  "The bore is");
            const T scale = next.bore_m / design.bore_m;
            next.pistonMass_kg = design.pistonMass_kg * scale * scale * scale;
            break;
        }
        case DesignParameter::stroke:
            next.stroke_m = design.stroke_m + T(0.02) * reference.stroke_m * T(steps);
            detail::requireWithin(next.stroke_m, double(T(0.75) * reference.stroke_m),
                                  double(T(1.25) * reference.stroke_m), "The stroke is");
            break;
        case DesignParameter::rodRatio:
            next.rodRatio = design.rodRatio + T(0.05) * T(steps);
            detail::requireWithin(next.rodRatio, 1.4, 2.6, "The rod ratio is");
            break;
        case DesignParameter::bankAngle:
            if (!design.bankAngle_rad || !reference.bankAngle_rad) {
                throw std::invalid_argument("This engine has no vee");
            }
            next.bankAngle_rad = *design.bankAngle_rad + T(5) * degree * T(steps);
            detail::requireWithin(*next.bankAngle_rad, double(*reference.bankAngle_rad - T(20) * degree),
                                  double(*reference.bankAngle_rad + T(20) * degree), "The vee angle is");
            break;
        case DesignParameter::compressionRatio:
            next.compressionRatio = design.compressionRatio + T(0.25) * T(steps);
            detail::requireWithin(next.compressionRatio, double(T(0.75) * reference.compressionRatio),
                                  double(std::min(T(1.5) * reference.compressionRatio,
                                                  reference.compressionRatio > T(12) ? T(30) : T(12))),
                                  "The compression ratio is");
            break;
        case DesignParameter::pistonMass:
            next.pistonMass_kg = design.pistonMass_kg * T(std::pow(1.05, steps));
            detail::requireWithin(next.pistonMass_kg, double(T(0.5) * reference.pistonMass_kg),
                                  double(T(2) * reference.pistonMass_kg), "The piston mass is");
            break;
        }
        design = next;
    }

    // Replays layout changes onto a fresh layout; returns the ones that no longer fit (they are dropped).
    template<class T>
    std::size_t replay(EngineLayout<T>& layout, std::vector<LayoutEdit>& edits) {
        std::size_t dropped = 0;
        std::erase_if(edits, [&](const LayoutEdit& edit) {
            try {
                apply(layout, edit);
                return false;
            } catch (const std::invalid_argument&) {
                ++dropped;
                return true;
            }
        });
        return dropped;
    }
}

} // namespace SimulatorSandbox
