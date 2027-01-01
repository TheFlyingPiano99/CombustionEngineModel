#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <numbers>
#include <numeric>
#include <optional>
#include <stdexcept>
#include <vector>
#include "common/circuit_network.hpp"
#include "hydraulics/fluid_circuit.hpp"

namespace SimulatorSandbox {

namespace hydraulic_network {

// Secant resistance of a smooth circular pipe at the specified reference flow.
// With no reference flow this is the linear Hagen–Poiseuille resistance.
template<class T>
T circularPipeResistancePerMetre(T diameter_m, T viscosity_Pas, T referenceFlow_m3_s = T(0),
                                  T density_kg_m3 = T(0)) {
    if (!(std::isfinite(diameter_m) && diameter_m > T(0) && std::isfinite(viscosity_Pas)
          && viscosity_Pas > T(0) && std::isfinite(referenceFlow_m3_s) && std::isfinite(density_kg_m3)
          && density_kg_m3 >= T(0))) {
        throw std::invalid_argument("Invalid circular pipe geometry or fluid properties");
    }
    const T d2 = diameter_m * diameter_m;
    constexpr T pi = std::numbers::pi_v<T>;
    const T laminar = T(128) * viscosity_Pas / (pi * d2 * d2);
    const T reynolds = T(4) * density_kg_m3 * std::abs(referenceFlow_m3_s)
                       / (pi * diameter_m * viscosity_Pas);
    if (reynolds <= T(2300)) {
        return laminar;
    }
    const T turbulent = laminar * (T(0.3164) / T(64)) * std::pow(reynolds, T(0.75));
    const T x = std::min(T(1), (reynolds - T(2300)) / T(1700));
    return std::lerp(laminar, turbulent, x * x * (T(3) - T(2) * x));
}

template<class T>
struct Parameters {
    T viscosity_Pas = T(0.002);
    T density_kg_m3 = T(0);
    T referenceFlow_m3_s = T(0);
    T pumpPressureRise_Pa = T(0);
    T pumpResistance_Pa_s_m3 = T(1e5);
    T oilGalleryConductance_m3 = T(3.9e-11);  // all modeled feed clearances in parallel; zero omits the loss
    T exchangerResistance_Pa_s_m3 = T(1e6);  // nominal core loss; coolant cores scale inversely with face area
    std::optional<T> exchangerResistanceMultiplier = T(1);  // nullopt physically closes all core passages
    T jacketResistancePerMetre_Pa_s_m4 = T(1e6);
    std::optional<std::size_t> governorPort;   // pilot supply tapped at a gallery feed
    T governorResistance_Pa_s_m3 = 0;
    std::optional<T> coolantBypassResistancePerMetre_Pa_s_m4; // nullopt closes the routed bypass
};

template<class T>
struct Topology {
    struct Bore {
        T length_m;
        T fromDiameter_m;
        T toDiameter_m;
    };
    struct Segment {
        std::size_t pipe;                    // index into EngineLayout::pipes
        std::size_t from, to;
        T from_m, to_m;                      // arclength along PipeRoute::path_m
        std::vector<Bore> bores;
        PipeRole role;
    };
    struct Vessel {
        std::size_t vessel;
        VesselRole role;
        std::size_t inlet, outlet;
        T faceArea_m2;
    };
    struct EnginePort {
        std::size_t pipe;
        std::size_t end;                     // 0 is path front, 1 is path back
        std::size_t node;
        bool feed;
        std::optional<std::size_t> bearing;   // index into EngineLayout::bearings
        std::optional<std::size_t> camshaft;  // index into EngineLayout::shafts
        std::size_t drain;                    // clearance discharges here; the case or a separately piped cam
        std::size_t segment{};
    };

    fluid_circuit::Circuit circuit{};
    std::size_t nodeCount{};
    std::size_t engineDrain{};
    std::optional<std::size_t> reference;
    std::vector<Segment> segments;
    std::vector<std::size_t> pipeJunctions;    // nodes created by pipe-to-pipe connections
    std::vector<Vessel> vessels;
    std::vector<EnginePort> enginePorts;
};

template<class T>
struct Solution {
    struct Segment {
        std::size_t pipe;
        T from_m, to_m;
        T flow_m3_s;                        // positive in path order
        T fromPressure_Pa, toPressure_Pa;
        T resistance_Pa_s_m3;
    };
    struct Vessel {
        std::size_t vessel;
        T flow_m3_s;                        // signed from inlet to outlet; zero for junction reservoirs
        T inletPressure_Pa, outletPressure_Pa;
    };
    struct EnginePort {
        std::size_t pipe, end;
        bool feed;
        std::optional<std::size_t> bearing;
        T flowIntoEngine_m3_s;               // drains are negative
        T pressure_Pa;
        std::optional<std::size_t> camshaft;
    };
    std::vector<Segment> segments;
    std::vector<Vessel> vessels;
    std::vector<EnginePort> enginePorts;
    std::vector<T> nodePressures_Pa;         // relative to the reference of each connected component
    std::vector<std::size_t> components;
    T governorFlow_m3_s{};
    T pumpFlow_m3_s{};
    T engineFlow_m3_s{};
    T enginePressure_Pa{};                  // mean pressure above the oil case at its feeds
    T exchangerFlow_m3_s{};                 // sum of flow magnitudes across all exchanger cores
};

namespace detail {
inline bool pump(VesselRole role) {
    return role == VesselRole::oilPump || role == VesselRole::coolantPump;
}

inline bool exchanger(VesselRole role) {
    return role == VesselRole::oilCooler || role == VesselRole::radiator;
}

struct Junctions {
    std::vector<std::size_t> parent;

    std::size_t add() {
        parent.push_back(parent.size());
        return parent.back();
    }
    std::size_t root(std::size_t n) {
        while (parent[n] != n) {
            n = parent[n] = parent[parent[n]];
        }
        return n;
    }
    void join(std::size_t a, std::size_t b) {
        parent[root(b)] = root(a);
    }
};

template<class T>
T norm(const LayoutPoint<T>& p) {
    return std::hypot(p[0], p[1], p[2]);
}

template<class T>
LayoutPoint<T> difference(const LayoutPoint<T>& a, const LayoutPoint<T>& b) {
    return {a[0] - b[0], a[1] - b[1], a[2] - b[2]};
}

template<class T>
struct Projection {
    T distance_m = std::numeric_limits<T>::infinity();
    T along_m{};
    T radius_m{};
};

template<class T>
Projection<T> project(const LayoutPoint<T>& point, const PipeRoute<T>& pipe, const std::vector<T>& lengths) {
    Projection<T> best;
    for (std::size_t i = 1; i < lengths.size(); ++i) {
        const auto axis = difference(pipe.path_m[i], pipe.path_m[i - 1]);
        const auto rel = difference(point, pipe.path_m[i - 1]);
        const T length = lengths[i] - lengths[i - 1];
        if (length == T(0)) {
            continue;
        }
        const T f = std::clamp(std::inner_product(axis.begin(), axis.end(), rel.begin(), T(0)) / (length * length),
                               T(0), T(1));
        const T dist = norm(LayoutPoint<T>{rel[0] - f * axis[0], rel[1] - f * axis[1], rel[2] - f * axis[2]});
        if (dist < best.distance_m) {
            best = {dist, std::lerp(lengths[i - 1], lengths[i], f),
                    T(0.5) * std::lerp(pipe.diameterAt_m(i - 1), pipe.diameterAt_m(i), f)};
        }
    }
    return best;
}

template<class T>
T boreResistance(const typename Topology<T>::Bore& bore, const Parameters<T>& p) {
    const T a = bore.fromDiameter_m, b = bore.toDiameter_m;
    if (a == b) {
        return bore.length_m * circularPipeResistancePerMetre(a, p.viscosity_Pas, p.referenceFlow_m3_s, p.density_kg_m3);
    }
    // Integrate d(x)^-4 exactly for a linear taper. Quadrature adds only the optional turbulent correction.
    const T ab = a * b;
    T perMetre = (T(128) * p.viscosity_Pas / std::numbers::pi_v<T>) * (a * a + ab + b * b)
                 / (T(3) * ab * ab * ab);
    if (p.density_kg_m3 > T(0) && p.referenceFlow_m3_s != T(0)) {
        constexpr std::array<T, 3> centres{T(0.1127016653792583), T(0.5), T(0.8872983346207417)};
        constexpr std::array<T, 3> weights{T(5) / T(18), T(4) / T(9), T(5) / T(18)};
        for (std::size_t i = 0; i < centres.size(); ++i) {
            const T d = std::lerp(a, b, centres[i]);
            perMetre += weights[i] * (circularPipeResistancePerMetre(d, p.viscosity_Pas,
                                                  p.referenceFlow_m3_s, p.density_kg_m3)
                                      - circularPipeResistancePerMetre(d, p.viscosity_Pas));
        }
    }
    return bore.length_m * perMetre;
}
}  // namespace detail

// The report identifies terminal hardware. A distinct hydraulic node is kept on each side of every pump/core;
// route order describes inlet/outlet direction where both ports share a drawn point. Only pipe ends may create tees.
template<class T>
Topology<T> build(const EngineLayout<T>& layout, const fluid_circuit::Report& report) {
    using Kind = fluid_circuit::Port::Kind;
    using Circuit = fluid_circuit::Circuit;
    Topology<T> topology;
    topology.circuit = report.circuit;
    if (report.empty()) {
        return topology;
    }
    if (report.pipes.size() != report.ports.size()) {
        throw std::invalid_argument("Hydraulic topology needs a report for this layout");
    }
    const bool oil = report.circuit == Circuit::oil;
    detail::Junctions nodes;
    topology.engineDrain = nodes.add();
    for (const std::size_t index : report.vessels) {
        const auto& vessel = layout.vessels.at(index);
        const auto role = vessel.role;
        const auto inlet = nodes.add();
        const auto outlet = detail::pump(role) || detail::exchanger(role) ? nodes.add() : inlet;
        topology.vessels.push_back({index, role, inlet, outlet,
                                    role == VesselRole::radiator ? radiatorFaceArea_m2(vessel) : T(0)});
        if (role == VesselRole::oilTank || (!topology.reference && detail::pump(role))) {
            topology.reference = inlet;
        }
    }

    struct Cut { T along_m; std::size_t node; };
    struct Route { std::vector<T> lengths; std::vector<Cut> cuts; std::array<std::size_t, 2> ends; };
    std::vector<Route> routes(report.pipes.size());
    for (std::size_t n = 0; n < routes.size(); ++n) {
        const auto& pipe = layout.pipes.at(report.pipes[n]);
        auto& route = routes[n];
        if (pipe.path_m.size() < 2) {
            throw std::invalid_argument("Hydraulic pipe needs at least two points");
        }
        for (std::size_t i = 0; i < pipe.path_m.size(); ++i) {
            const T diameter = pipe.diameterAt_m(i);
            if (!(std::isfinite(diameter) && diameter > T(0))) {
                throw std::invalid_argument("Hydraulic pipe bore must be positive and finite");
            }
            route.lengths.push_back(i == 0 ? T(0) : route.lengths.back()
                + detail::norm(detail::difference(pipe.path_m[i], pipe.path_m[i - 1])));
        }
        const T length = route.lengths.back();
        if (!(std::isfinite(length) && length > T(0))) {
            throw std::invalid_argument("Hydraulic pipe length must be positive and finite");
        }
        route.ends = {nodes.add(), nodes.add()};
        route.cuts = {{T(0), route.ends[0]}, {length, route.ends[1]}};
    }
    // The matching ends of a camshaft identify its own drain rather than an unrelated engine return.
    std::vector<std::array<std::optional<std::size_t>, 2>> camPorts(routes.size());
    std::vector<std::optional<std::size_t>> camNodes(layout.shafts.size());
    const auto caseSocket = [&](std::size_t route, std::size_t end) {
        return layout.pipes[report.pipes[route]].oilCasePorts[end];
    };
    if (oil) {
        for (std::size_t shaft = 0; shaft < layout.shafts.size(); ++shaft) {
            const auto& cam = layout.shafts[shaft];
            if (cam.role != ShaftRole::camshaft) {
                continue;
            }
            std::vector<std::array<std::size_t, 2>> in, out;
            for (std::size_t n = 0; n < routes.size(); ++n) {
                const auto& pipe = layout.pipes[report.pipes[n]];
                for (std::size_t end = 0; end < 2; ++end) {
                    if (report.ports[n][end].kind != Kind::engine) {
                        continue;
                    }
                    const auto& p = end == 0 ? pipe.path_m.front() : pipe.path_m.back();
                    if (p == cam.from_m) in.push_back({n, end});
                    if (p == cam.to_m) out.push_back({n, end});
                }
            }
            if (!in.empty() && !out.empty()) {
                camNodes[shaft] = nodes.add();
                for (const auto& ends : {in, out}) {
                    for (const auto& [n, end] : ends) {
                        camPorts[n][end] = shaft;
                    }
                }
            }
        }
        // A tank built into the shell is a wet sump unless an explicit case-to-tank return is routed.
        // An external tank still needs that return; it does not share the case pressure node.
        auto sump = std::ranges::find(topology.vessels, VesselRole::oilTank, &Topology<T>::Vessel::role);
        if (sump != topology.vessels.end()
            && std::ranges::count(topology.vessels, VesselRole::oilTank, &Topology<T>::Vessel::role) == 1
            && shellContains(layout.shell, layout.vessels[sump->vessel].centre_m)) {
            bool separateReturn = false;
            for (std::size_t n = 0; n < routes.size(); ++n) {
                for (std::size_t end = 0; end < 2; ++end) {
                    const auto& a = report.ports[n][end];
                    const auto& b = report.ports[n][1 - end];
                    separateReturn |= a.kind == Kind::engine && caseSocket(n, end) == OilCasePort::drain && !camPorts[n][end]
                                      && b.kind == Kind::vessel && b.index == sump->vessel;
                }
            }
            if (!separateReturn) {
                nodes.join(topology.engineDrain, sump->inlet);
            }
        }
    }
    for (std::size_t n = 0; n < routes.size(); ++n) {
        const auto& pipe = layout.pipes[report.pipes[n]];
        for (std::size_t end = 0; end < 2; ++end) {
            const auto& point = end == 0 ? pipe.path_m.front() : pipe.path_m.back();
            const auto& port = report.ports[n][end];
            const auto node = routes[n].ends[end];
            const auto vessel = std::ranges::find(topology.vessels, port.index, &Topology<T>::Vessel::vessel);
            const bool atVessel = port.kind == Kind::vessel && vessel != topology.vessels.end();
            // A wet sump's bounding box may cover separate pressurized gallery pipes. An exact gallery
            // contact takes precedence over that bounding box, but never over an actual pump/core port.
            if (!camPorts[n][end]
                && (!atVessel || (vessel->role == VesselRole::oilTank && caseSocket(n, end) != OilCasePort::drain))) {
                using Match = std::pair<std::size_t, detail::Projection<T>>;
                std::vector<Match> exact;
                std::optional<Match> closest;
                const T snap = T(32) * std::numeric_limits<T>::epsilon() * std::max(T(1), detail::norm(point));
                for (std::size_t m = 0; m < routes.size(); ++m) {
                    if (m == n) {
                        continue;
                    }
                    const auto& other = layout.pipes[report.pipes[m]];
                    const auto projected = detail::project(point, other, routes[m].lengths);
                    if (projected.distance_m <= snap) {
                        exact.emplace_back(m, projected);
                    } else if (port.kind == Kind::pipe && report.pipes[m] == port.index
                               && projected.distance_m <= projected.radius_m + T(0.002)) {
                        closest = Match{m, projected};
                    }
                }
                if (!exact.empty()) {
                    topology.pipeJunctions.push_back(node);
                    for (const auto& [m, p] : exact) {
                        routes[m].cuts.push_back({p.along_m, node});
                    }
                    continue;
                }
                if (closest) {
                    topology.pipeJunctions.push_back(node);
                    routes[closest->first].cuts.push_back({closest->second.along_m, node});
                    continue;
                }
            }
            if (atVessel) {
                // Stock routes attach their first end to port A and last end to port B.
                // This selects the vessel pin; signed flow through the pipe is still solved.
                nodes.join(node, end == 1 ? vessel->inlet : vessel->outlet);
            } else if (port.kind == Kind::engine) {
                const auto camshaft = camPorts[n][end];
                const auto drain = camshaft ? *camNodes[*camshaft] : topology.engineDrain;
                const bool feed = oil && (camshaft ? point == layout.shafts[*camshaft].from_m
                                                   : caseSocket(n, end) == OilCasePort::gallery);
                std::optional<std::size_t> bearing;
                T nearest = std::numeric_limits<T>::infinity();
                if (oil && feed && !camshaft) {
                    const T tolerance = fluid_circuit::joinTolerance_m(pipe);
                    for (std::size_t b = 0; b < layout.bearings.size(); ++b) {
                        const auto& journal = layout.bearings[b];
                        const auto offset = detail::difference(point, journal.centre_m);
                        const T distance = detail::norm(offset);
                        if (std::hypot(offset[1], offset[2]) <= journal.radius_m + tolerance
                            && std::abs(offset[0]) <= T(0.5) * journal.length_m + tolerance && distance < nearest) {
                            bearing = b;
                            nearest = distance;
                        }
                    }
                }
                topology.enginePorts.push_back({report.pipes[n], end, node, feed, bearing, camshaft, drain});
                if (!feed) {
                    nodes.join(node, drain);
                }
            }
        }
    }

    for (std::size_t n = 0; n < routes.size(); ++n) {
        auto& route = routes[n];
        const auto& pipe = layout.pipes[report.pipes[n]];
        const auto firstSegment = topology.segments.size();
        std::ranges::sort(route.cuts, {}, &Cut::along_m);
        const T snap = T(32) * std::numeric_limits<T>::epsilon() * route.lengths.back();
        Cut previous = route.cuts.front();
        for (std::size_t j = 1; j < route.cuts.size(); ++j) {
            const auto cut = route.cuts[j];
            if (cut.along_m - previous.along_m <= snap) {
                nodes.join(cut.node, previous.node);
                continue;
            }
            typename Topology<T>::Segment segment{report.pipes[n], previous.node, cut.node,
                                                  previous.along_m, cut.along_m, {}, pipe.role};
            for (std::size_t i = 1; i < route.lengths.size(); ++i) {
                const T a = std::max(previous.along_m, route.lengths[i - 1]);
                const T b = std::min(cut.along_m, route.lengths[i]);
                if (b > a) {
                    const T length = route.lengths[i] - route.lengths[i - 1];
                    const auto diameter = [&](T x) {
                        return std::lerp(pipe.diameterAt_m(i - 1), pipe.diameterAt_m(i),
                                         (x - route.lengths[i - 1]) / length);
                    };
                    segment.bores.push_back({b - a, diameter(a), diameter(b)});
                }
            }
            topology.segments.push_back(std::move(segment));
            previous = cut;
        }
        for (auto& port : topology.enginePorts) {
            if (port.pipe == report.pipes[n]) {
                port.segment = port.end == 0 ? firstSegment : topology.segments.size() - 1;
            }
        }
    }

    constexpr std::size_t missing = std::numeric_limits<std::size_t>::max();
    std::vector<std::size_t> ids(nodes.parent.size(), missing);
    const auto compact = [&](std::size_t old) {
        auto& id = ids[nodes.root(old)];
        if (id == missing) {
            id = topology.nodeCount++;
        }
        return id;
    };
    topology.engineDrain = compact(topology.engineDrain);
    if (topology.reference) {
        topology.reference = compact(*topology.reference);
    }
    for (auto& segment : topology.segments) {
        segment.from = compact(segment.from);
        segment.to = compact(segment.to);
    }
    for (auto& junction : topology.pipeJunctions) {
        junction = compact(junction);
    }
    std::ranges::sort(topology.pipeJunctions);
    const auto duplicates = std::ranges::unique(topology.pipeJunctions);
    topology.pipeJunctions.erase(duplicates.begin(), duplicates.end());
    for (auto& vessel : topology.vessels) {
        vessel.inlet = compact(vessel.inlet);
        vessel.outlet = compact(vessel.outlet);
    }
    for (auto& port : topology.enginePorts) {
        port.node = compact(port.node);
        port.drain = compact(port.drain);
    }
    return topology;
}

template<class T>
Solution<T> solve(const Topology<T>& topology, const Parameters<T>& p) {
    Solution<T> result;
    if (topology.nodeCount == 0) {
        return result;
    }
    const auto positive = [](T x) { return std::isfinite(x) && x > T(0); };
    if (!positive(p.viscosity_Pas) || !positive(p.pumpResistance_Pa_s_m3)
        || !positive(p.exchangerResistance_Pa_s_m3) || !positive(p.jacketResistancePerMetre_Pa_s_m4)
        || !std::isfinite(p.pumpPressureRise_Pa) || !std::isfinite(p.oilGalleryConductance_m3)
        || p.oilGalleryConductance_m3 < T(0)
        || (p.exchangerResistanceMultiplier && !positive(*p.exchangerResistanceMultiplier))
        || (p.coolantBypassResistancePerMetre_Pa_s_m4 && !positive(*p.coolantBypassResistancePerMetre_Pa_s_m4))) {
        throw std::invalid_argument("Invalid hydraulic network operating parameters");
    }
    const bool oil = topology.circuit == fluid_circuit::Circuit::oil;
    const auto feeds = std::ranges::count(topology.enginePorts, true, &Topology<T>::EnginePort::feed);
    // With no clearance loss requested, a feed port is exactly at case pressure, not on a near-zero resistor.
    const auto node = [&](std::size_t index) {
        if (oil && p.oilGalleryConductance_m3 == T(0)) {
            for (const auto& port : topology.enginePorts) {
                if (port.node == index && port.feed) {
                    return port.drain;
                }
            }
        }
        return index;
    };
    std::vector<CircuitBranch<T>> branches;
    const auto add = [&](std::size_t from, std::size_t to, T r, T rise = T(0)) {
        const std::size_t i = branches.size();
        branches.push_back({node(from), node(to), r, rise});
        return i;
    };
    std::vector<std::optional<std::size_t>> pipeBranches;
    for (const auto& segment : topology.segments) {
        if (segment.role == PipeRole::coolantBypass && !p.coolantBypassResistancePerMetre_Pa_s_m4) {
            pipeBranches.emplace_back(std::nullopt);
            continue;
        }
        T r{};
        for (const auto& bore : segment.bores) {
            r += detail::boreResistance<T>(bore, p);
        }
        if (segment.role == PipeRole::coolantJacket || segment.role == PipeRole::coolantBypass) {
            const T length = segment.to_m - segment.from_m;
            const T restriction = segment.role == PipeRole::coolantJacket
                ? p.jacketResistancePerMetre_Pa_s_m4 : *p.coolantBypassResistancePerMetre_Pa_s_m4;
            r += restriction * length;
        }
        pipeBranches.emplace_back(add(segment.from, segment.to, r));
    }
    std::vector<std::optional<std::size_t>> vesselBranches;
    for (const auto& vessel : topology.vessels) {
        if (detail::pump(vessel.role)) {
            vesselBranches.emplace_back(add(vessel.inlet, vessel.outlet, p.pumpResistance_Pa_s_m3,
                                            p.pumpPressureRise_Pa));
        } else if (detail::exchanger(vessel.role) && p.exchangerResistanceMultiplier) {
            const T areaFactor = vessel.faceArea_m2 > T(0) ? T(0.15) / vessel.faceArea_m2 : T(1);
            vesselBranches.emplace_back(add(vessel.inlet, vessel.outlet,
                                            p.exchangerResistance_Pa_s_m3 * *p.exchangerResistanceMultiplier * areaFactor));
        } else {
            vesselBranches.emplace_back(std::nullopt);
        }
    }
    std::vector<std::optional<std::size_t>> clearances(topology.enginePorts.size());
    if (oil && p.oilGalleryConductance_m3 > T(0)) {
        const T r = p.viscosity_Pas * T(feeds) / p.oilGalleryConductance_m3;
        for (std::size_t i = 0; i < topology.enginePorts.size(); ++i) {
            const auto& port = topology.enginePorts[i];
            if (port.feed) {
                clearances[i] = add(port.node, port.drain, r);
            }
        }
    }
    // Separate return to the case, in parallel with (not through) the bearing
    // clearance. The tap loads the supply pipes but does not lubricate bearings.
    std::optional<std::size_t> governor;
    if (oil && p.governorPort && p.governorResistance_Pa_s_m3 > 0) {
        const auto& port = topology.enginePorts.at(*p.governorPort);
        governor = add(port.node, port.drain, p.governorResistance_Pa_s_m3);
    }
    auto solved = solveCircuitNetwork<T>(topology.nodeCount, branches, topology.reference);
    if (governor) result.governorFlow_m3_s = solved.flows[*governor];
    const auto pressure = [&](std::size_t index) { return solved.potentials[node(index)]; };
    for (std::size_t i = 0; i < topology.segments.size(); ++i) {
        const auto& seg = topology.segments[i];
        const auto branch = pipeBranches[i];
        const T q = branch ? solved.flows[*branch] : T(0);
        result.segments.push_back({seg.pipe, seg.from_m, seg.to_m, q, pressure(seg.from),
                                   pressure(seg.to), branch ? branches[*branch].resistance : T(0)});
        if (seg.role == PipeRole::coolantJacket && (i == 0 || topology.segments[i - 1].pipe != seg.pipe)) {
            result.engineFlow_m3_s += q;
        }
    }
    for (std::size_t i = 0; i < topology.vessels.size(); ++i) {
        const auto& vessel = topology.vessels[i];
        const T q = vesselBranches[i] ? solved.flows[*vesselBranches[i]] : T(0);
        result.vessels.push_back({vessel.vessel, q, pressure(vessel.inlet), pressure(vessel.outlet)});
        if (detail::pump(vessel.role)) {
            result.pumpFlow_m3_s += q;
        } else if (detail::exchanger(vessel.role)) {
            result.exchangerFlow_m3_s += std::abs(q);
        }
    }
    for (std::size_t i = 0; i < topology.enginePorts.size(); ++i) {
        const auto& port = topology.enginePorts[i];
        T q{};
        if (clearances[i]) {
            q = solved.flows[*clearances[i]];
        } else {
            q = (port.end == 0 ? -T(1) : T(1)) * solved.flows[*pipeBranches[port.segment]];
        }
        const T pressure_Pa = pressure(port.node);
        result.enginePorts.push_back({port.pipe, port.end, port.feed, port.bearing, q, pressure_Pa, port.camshaft});
        if (oil && port.feed) {
            result.engineFlow_m3_s += q;
            result.enginePressure_Pa += pressure_Pa - pressure(port.drain);
        }
    }
    if (oil && feeds > 0) {
        result.enginePressure_Pa /= T(feeds);
    }
    result.nodePressures_Pa = std::move(solved.potentials);
    result.components = std::move(solved.components);
    for (std::size_t i = 0; i < topology.nodeCount; ++i) {
        if (node(i) != i) {
            result.nodePressures_Pa[i] = result.nodePressures_Pa[node(i)];
            result.components[i] = result.components[node(i)];
        }
    }
    return result;
}

}  // namespace hydraulic_network

} // namespace SimulatorSandbox
