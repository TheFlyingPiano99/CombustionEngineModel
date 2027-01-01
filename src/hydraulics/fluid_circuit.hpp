#pragma once
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <limits>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>
#include "layout/engine_layout.hpp"

namespace SimulatorSandbox {

/*
    The oil and coolant circuits as plumbing: which pipe is connected to which part. Each end of a circuit pipe
    must land somewhere real - in one of the circuit's vessels (pump, tank, cooler, radiator), on another pipe of
    the same circuit (a tee), at a journal bearing or inside the engine's shell, where the block's drillings, jackets and sump carry it
    on (all of them one "engine" node). An end in mid-air is a leak.

    Fluid passes through a part only when the part lies on a closed loop: two of its pipes must still be connected
    with the part taken out. A circuit works when its pump and the engine are on such a loop; a radiator or an oil
    cooler off the loop (a dead end, or not piped at all) carries no flow and rejects no heat, so the engine counts
    only the ones on the loop.
*/
namespace fluid_circuit {

enum class Circuit { oil, coolant };

constexpr bool inCircuit(PipeRole role, Circuit circuit) {
    return circuit == Circuit::oil ? isOilPipe(role)
                                   : isCoolantPipe(role);
}

constexpr bool inCircuit(VesselRole role, Circuit circuit) {
    return circuit == Circuit::oil
        ? role == VesselRole::oilTank || role == VesselRole::oilPump || role == VesselRole::oilCooler
        : role == VesselRole::coolantPump || role == VesselRole::radiator || role == VesselRole::headerTank;
}

// Where a pipe end lands.
struct Port {
    enum class Kind { vessel, pipe, engine, none };
    Kind kind = Kind::none;
    std::size_t index = 0;   // into EngineLayout::vessels or ::pipes
};

struct Report {
    Circuit circuit = Circuit::oil;
    std::vector<std::size_t> pipes;                 // the circuit's pipes (indices into EngineLayout::pipes)
    std::vector<std::array<Port, 2>> ports;         // per circuit pipe: where its first and last points land
    std::vector<std::size_t> vessels;               // the circuit's vessels
    std::vector<bool> vesselOnLoop;                 // per circuit vessel: fluid flows through it
    bool engineOnLoop = false;
    std::vector<std::string> problems;              // empty when the circuit is plumbed soundly

    bool empty() const { return pipes.empty() && vessels.empty(); }
    bool sound() const { return problems.empty(); }
    // Whether fluid flows through the layout vessel `vessel` (false when it is not one of this circuit's).
    bool flowsThrough(std::size_t vessel) const {
        const auto it = std::find(vessels.begin(), vessels.end(), vessel);
        return it != vessels.end() && vesselOnLoop[std::size_t(it - vessels.begin())];
    }
};

namespace detail {
    template<class T>
    T distanceToSegment(const LayoutPoint<T>& p, const LayoutPoint<T>& a, const LayoutPoint<T>& b) {
        T ab[3], ap[3];
        T abab = T(0), apab = T(0);
        for (int k = 0; k < 3; ++k) {
            ab[k] = b[k] - a[k];
            ap[k] = p[k] - a[k];
            abab += ab[k] * ab[k];
            apab += ap[k] * ab[k];
        }
        const T t = abab > T(0) ? std::clamp(apab / abab, T(0), T(1)) : T(0);
        T d2 = T(0);
        for (int k = 0; k < 3; ++k) {
            const T d = ap[k] - t * ab[k];
            d2 += d * d;
        }
        return std::sqrt(d2);
    }

    template<class T>
    bool insideBox(const LayoutPoint<T>& p, const LayoutPoint<T>& centre, const LayoutPoint<T>& half, T margin) {
        for (int k = 0; k < 3; ++k) {
            if (std::abs(p[k] - centre[k]) > half[k] + margin) {
                return false;
            }
        }
        return true;
    }

    inline const char* name(VesselRole role) {
        switch (role) {
        case VesselRole::oilTank: return "oil tank";
        case VesselRole::oilPump: return "oil pump";
        case VesselRole::oilCooler: return "oil cooler";
        case VesselRole::coolantPump: return "coolant pump";
        case VesselRole::radiator: return "radiator";
        case VesselRole::headerTank: return "header tank";
        case VesselRole::injectionPump: return "injection pump";
        case VesselRole::carburettor: return "carburettor";
        }
        return "vessel";
    }
}

// How close a pipe end must come to a part to be joined to it: its own radius and a fitting's length.
template<class T>
T joinTolerance_m(const PipeRoute<T>& pipe) {
    return T(0.6) * pipe.diameter_m + T(0.015);
}

template<class T>
T teeTolerance_m(Circuit circuit, const LayoutPoint<T>& p, const PipeRoute<T>& pipe, const PipeRoute<T>& other) {
    return circuit == Circuit::coolant
        ? T(32) * std::numeric_limits<T>::epsilon() * std::max(T(1), std::hypot(p[0], p[1], p[2]))
        : std::max(T(0.5) * other.diameter_m, T(0.5) * pipe.diameter_m) + T(0.002);
}

template<class T>
Report analyse(const EngineLayout<T>& layout, Circuit circuit) {
    Report report;
    report.circuit = circuit;
    const char* circuitName = circuit == Circuit::oil ? "oil" : "coolant";
    for (std::size_t i = 0; i < layout.pipes.size(); ++i) {
        if (inCircuit(layout.pipes[i].role, circuit)) {
            report.pipes.push_back(i);
        }
    }
    for (std::size_t i = 0; i < layout.vessels.size(); ++i) {
        if (inCircuit(layout.vessels[i].role, circuit)) {
            report.vessels.push_back(i);
        }
    }
    report.vesselOnLoop.assign(report.vessels.size(), false);
    if (report.empty()) {
        return report;
    }

    // Graph nodes: the circuit's pipes, then its vessels, then the engine.
    const std::size_t pipeCount = report.pipes.size();
    const std::size_t vesselBase = pipeCount;
    const std::size_t engineNode = vesselBase + report.vessels.size();
    std::vector<std::vector<std::size_t>> edges(engineNode + 1);
    const auto join = [&](std::size_t a, std::size_t b) {
        if (a != b) {
            edges[a].push_back(b);
            edges[b].push_back(a);
        }
    };
    char text[160];
    for (std::size_t n = 0; n < pipeCount; ++n) {
        const auto& pipe = layout.pipes[report.pipes[n]];
        std::array<Port, 2> ports{};
        if (pipe.path_m.size() < 2) {
            std::snprintf(text, sizeof text, "%s pipe %zu has fewer than two points", circuitName, report.pipes[n]);
            report.problems.emplace_back(text);
            report.ports.push_back(ports);
            continue;
        }
        const T tolerance = joinTolerance_m(pipe);
        for (int end = 0; end < 2; ++end) {
            const auto& p = end == 0 ? pipe.path_m.front() : pipe.path_m.back();
            Port& port = ports[std::size_t(end)];
            for (std::size_t v = 0; v < report.vessels.size() && port.kind == Port::Kind::none; ++v) {
                const auto& vessel = layout.vessels[report.vessels[v]];
                if (detail::insideBox(p, vessel.centre_m, vessel.halfSize_m, tolerance)) {
                    port = {Port::Kind::vessel, report.vessels[v]};
                    join(n, vesselBase + v);
                }
            }
            for (std::size_t m = 0; m < pipeCount && port.kind == Port::Kind::none; ++m) {
                const auto& other = layout.pipes[report.pipes[m]];
                if (m == n) {
                    continue;
                }
                const T reach = teeTolerance_m(circuit, p, pipe, other);
                for (std::size_t s = 0; s + 1 < other.path_m.size(); ++s) {
                    if (detail::distanceToSegment(p, other.path_m[s], other.path_m[s + 1]) <= reach) {
                        port = {Port::Kind::pipe, report.pipes[m]};
                        join(n, m);
                        break;
                    }
                }
            }
            if (circuit == Circuit::oil) {
                // An oil feed may end at a journal bearing; it drains into the case.
                for (const auto& bearing : layout.bearings) {
                    const T radial = std::hypot(p[1] - bearing.centre_m[1], p[2] - bearing.centre_m[2]);
                    if (port.kind == Port::Kind::none && radial <= bearing.radius_m + tolerance
                        && std::abs(p[0] - bearing.centre_m[0]) <= T(0.5) * bearing.length_m + tolerance) {
                        port = {Port::Kind::engine, 0};
                        join(n, engineNode);
                    }
                }
                if (port.kind == Port::Kind::none && shellContains(layout.shell, p)) {
                    port = {Port::Kind::engine, 0};
                    join(n, engineNode);
                }
            }
            if (port.kind == Port::Kind::none) {
                std::snprintf(text, sizeof text, "%s pipe %zu ends in mid-air at (%.3f, %.3f, %.3f) m", circuitName,
                              report.pipes[n], double(p[0]), double(p[1]), double(p[2]));
                report.problems.emplace_back(text);
            }
        }
        report.ports.push_back(ports);
    }

    // A node is on a loop when two of its neighbours stay connected without it.
    const auto onLoop = [&](std::size_t node) {
        auto neighbours = edges[node];
        std::sort(neighbours.begin(), neighbours.end());
        neighbours.erase(std::unique(neighbours.begin(), neighbours.end()), neighbours.end());
        if (neighbours.size() < 2) {
            return false;
        }
        std::vector<bool> seen(edges.size(), false);
        seen[node] = true;
        std::vector<std::size_t> stack{neighbours.front()};
        seen[neighbours.front()] = true;
        while (!stack.empty()) {
            const std::size_t at = stack.back();
            stack.pop_back();
            for (const std::size_t next : edges[at]) {
                if (!seen[next]) {
                    seen[next] = true;
                    stack.push_back(next);
                }
            }
        }
        return std::any_of(neighbours.begin() + 1, neighbours.end(), [&](std::size_t n) { return seen[n]; });
    };
    for (std::size_t v = 0; v < report.vessels.size(); ++v) {
        report.vesselOnLoop[v] = onLoop(vesselBase + v);
    }
    std::size_t engineSeed = engineNode;
    report.engineOnLoop = circuit == Circuit::oil && onLoop(engineNode);
    if (circuit == Circuit::coolant) {
        for (std::size_t n = 0; n < pipeCount; ++n) {
            if (layout.pipes[report.pipes[n]].role == PipeRole::coolantJacket && onLoop(n)) {
                engineSeed = n;
                report.engineOnLoop = true;
                break;
            }
        }
    }

    // Everything the pump moves must reach it: one connected circuit.
    std::vector<bool> reached(edges.size(), false);
    std::vector<std::size_t> stack{engineSeed};
    reached[engineSeed] = true;
    while (!stack.empty()) {
        const std::size_t at = stack.back();
        stack.pop_back();
        for (const std::size_t next : edges[at]) {
            if (!reached[next]) {
                reached[next] = true;
                stack.push_back(next);
            }
        }
    }
    const VesselRole pumpRole = circuit == Circuit::oil ? VesselRole::oilPump : VesselRole::coolantPump;
    bool pumpOnLoop = false;
    for (std::size_t v = 0; v < report.vessels.size(); ++v) {
        const auto role = layout.vessels[report.vessels[v]].role;
        if (role == pumpRole && report.vesselOnLoop[v] && reached[vesselBase + v]) {
            pumpOnLoop = true;
        }
        // A heat exchanger left unpiped is merely bypassed; the rest of the circuit cannot be.
        const bool exchanger = role == VesselRole::radiator || role == VesselRole::oilCooler;
        if (!reached[vesselBase + v] && !exchanger) {
            std::snprintf(text, sizeof text, "the %s (vessel %zu) is not piped to the engine", detail::name(role),
                          report.vessels[v]);
            report.problems.emplace_back(text);
        }
    }
    for (std::size_t n = 0; n < pipeCount; ++n) {
        if (!reached[n]) {
            std::snprintf(text, sizeof text, "%s pipe %zu is not connected to the engine", circuitName, report.pipes[n]);
            report.problems.emplace_back(text);
        }
    }
    if (!pumpOnLoop) {
        std::snprintf(text, sizeof text, "the %s circuit has no %s on a closed loop through the engine", circuitName,
                      detail::name(pumpRole));
        report.problems.emplace_back(text);
    } else if (!report.engineOnLoop) {
        std::snprintf(text, sizeof text, "no %s flows through the engine: it needs a feed and a return", circuitName);
        report.problems.emplace_back(text);
    }
    return report;
}

// Throws std::invalid_argument naming every problem of an unsound circuit.
inline void require(const Report& report) {
    if (!report.sound()) {
        std::string text = "Unsound plumbing: " + report.problems.front();
        for (std::size_t i = 1; i < report.problems.size(); ++i) {
            text += "; " + report.problems[i];
        }
        throw std::invalid_argument(text);
    }
}

}   // namespace fluid_circuit

} // namespace SimulatorSandbox
