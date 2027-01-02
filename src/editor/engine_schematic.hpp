#pragma once
#include "editor/engine_editor.hpp"
#include "render/xray_colors.hpp"

namespace SimulatorSandbox::engine_schematic {
    using Group = view_settings::XRayGroup;
    using engine_editor::PartKind;
    using engine_editor::PartRef;
    using Scene = SceneState<float>;

    enum class Signal { none, gas, liquidFirst, liquidLast, wire, fuelMechanical, fuelBoost, fuelDelivery, governorFeed, pitchRam };
    struct Node {
        std::optional<PartRef> part;
        Group group;
        std::string label;
        engine_components::Symbol symbol = engine_components::Symbol::none;
        std::size_t instance = 0;

        bool sameComponent(const Node& other) const {
            return part ? part == other.part
                        : !other.part && group == other.group && label == other.label && instance == other.instance;
        }
    };
    struct Link {
        std::size_t from, to;
        Group group;
        Signal signal;
        std::size_t index;
        std::optional<Group> bypassWhenHidden;
    };
    struct Graph {
        std::vector<Node> nodes;
        std::vector<Link> links;
    };

    inline constexpr int cardWidth = 142, cardHeight = 28;
    using Point = std::array<int, 2>;
    struct CardEdit {
        Node component;
        std::optional<Point> position;
        std::string label;
    };
    struct Placement {
        std::vector<std::optional<Point>> cards;
        int width = 0, height = 0;

        void include(Point card) {
            width = std::max(width, card[0] + cardWidth + 14);
            height = std::max(height, card[1] + cardHeight + 14);
        }
    };

    inline bool cardsOverlap(Point a, Point b) {
        return std::abs(a[0] - b[0]) < cardWidth + 8 && std::abs(a[1] - b[1]) < cardHeight + 8;
    }

    inline std::array<Point, 4> connectorRoute(Point a, Point b) {
        Point from{a[0] + cardWidth / 2, a[1] + cardHeight / 2};
        Point to{b[0] + cardWidth / 2, b[1] + cardHeight / 2};
        const int dx = b[0] - a[0], dy = b[1] - a[1];
        const int axis = std::abs(dx) * cardHeight >= std::abs(dy) * cardWidth ? 0 : 1;
        const int half = axis == 0 ? cardWidth / 2 : cardHeight / 2;
        const int offset = (to[axis] >= from[axis] ? half : -half);
        from[axis] += offset;
        to[axis] -= offset;
        Point first = from, last = to;
        first[axis] = last[axis] = from[axis] + (to[axis] - from[axis]) / 2;
        return {from, first, last, to};
    }

    inline bool visible(const Link& link, const Graph& graph, const view_settings::XRayGroups& groups) {
        return groups[link.group] && groups[graph.nodes[link.from].group] && groups[graph.nodes[link.to].group]
            && (!link.bypassWhenHidden || !groups[*link.bypassWhenHidden]);
    }

    inline Placement place(const Graph& graph, const view_settings::XRayGroups& groups, int viewportWidth) {
        struct Position { float x{}, y{}; };
        Placement result;
        result.cards.resize(graph.nodes.size());
        std::vector<std::vector<std::size_t>> neighbours(graph.nodes.size());
        for (const auto& link : graph.links) {
            if (visible(link, graph, groups)) {
                neighbours[link.from].push_back(link.to);
                neighbours[link.to].push_back(link.from);
            }
        }
        struct Island {
            std::vector<std::size_t> nodes;
            std::vector<std::array<int, 2>> cards;
            int width{}, height{};
        };
        std::vector<Island> islands;
        std::vector<bool> seen(graph.nodes.size());
        for (std::size_t seed = 0; seed < graph.nodes.size(); ++seed) {
            if (seen[seed] || !groups[graph.nodes[seed].group]) continue;
            auto& island = islands.emplace_back();
            auto& nodes = island.nodes;
            nodes.push_back(seed);
            seen[seed] = true;
            for (std::size_t i = 0; i < nodes.size(); ++i) {
                for (auto next : neighbours[nodes[i]]) {
                    if (!seen[next]) {
                        seen[next] = true;
                        nodes.push_back(next);
                    }
                }
            }
            const auto n = nodes.size();
            std::vector<Position> positions(graph.nodes.size()), forces(graph.nodes.size());
            constexpr float gapX = cardWidth + 88, gapY = cardHeight + 64;
            for (std::size_t i = 0; i < n; ++i) {
                const float angle = float(i) * 2.39996323f;
                const float radius = 0.65f * std::sqrt(float(i));
                positions[nodes[i]] = {radius * std::cos(angle), radius * std::sin(angle)};
            }
            // Springs and repulsion operate in units of one padded card, so they respect its aspect ratio.
            for (int step = 0; n > 1 && step < 180; ++step) {
                for (const auto i : nodes) {
                    forces[i] = {-0.016f * positions[i].x, -0.009f * positions[i].y};
                }
                for (std::size_t a = 0; a < n; ++a) {
                    const auto i = nodes[a];
                    for (std::size_t b = a + 1; b < n; ++b) {
                        const auto j = nodes[b];
                        const float x = positions[j].x - positions[i].x, y = positions[j].y - positions[i].y;
                        const float scale = 0.14f / std::pow(std::max(0.12f, x * x + y * y), 1.5f);
                        forces[i].x -= x * scale; forces[i].y -= y * scale;
                        forces[j].x += x * scale; forces[j].y += y * scale;
                    }
                    for (const auto j : neighbours[i]) {
                        const float x = positions[j].x - positions[i].x, y = positions[j].y - positions[i].y;
                        const float scale = 0.095f * (1 - 1.18f / std::max(0.08f, std::hypot(x, y)));
                        forces[i].x += x * scale; forces[i].y += y * scale;
                    }
                }
                const float limit = 0.23f * (180 - step) / 180 + 0.02f;
                for (const auto i : nodes) {
                    positions[i].x += std::clamp(forces[i].x, -limit, limit);
                    positions[i].y += std::clamp(forces[i].y, -limit, limit);
                }
            }
            // Resolve remaining card collisions by sweeping down; each move clears at least one earlier card.
            std::ranges::stable_sort(nodes, [&](auto a, auto b) { return positions[a].y < positions[b].y; });
            float left = positions[nodes.front()].x;
            const float top = positions[nodes.front()].y;
            for (const auto i : nodes) left = std::min(left, positions[i].x);
            for (const auto i : nodes) {
                const int x = int(std::round((positions[i].x - left) * gapX));
                int y = int(std::round((positions[i].y - top) * gapY));
                bool collision;
                do {
                    collision = false;
                    for (const auto& card : island.cards) {
                        if (std::abs(x - card[0]) < cardWidth + 8 && std::abs(y - card[1]) < cardHeight + 8) {
                            y = card[1] + cardHeight + 8;
                            collision = true;
                        }
                    }
                } while (collision);
                island.cards.push_back({x, y});
                island.width = std::max(island.width, x + cardWidth);
                island.height = std::max(island.height, y + cardHeight);
            }
        }
        std::ranges::stable_sort(islands, std::greater{}, &Island::height);
        constexpr int margin = 14, gap = 64;
        int x = margin, y = margin, shelfHeight = 0;
        for (const auto& island : islands) {
            if (x > margin && x + island.width + margin > viewportWidth) {
                x = margin;
                y += shelfHeight + gap;
                shelfHeight = 0;
            }
            for (std::size_t i = 0; i < island.nodes.size(); ++i) {
                result.cards[island.nodes[i]] = std::array{x + island.cards[i][0], y + island.cards[i][1]};
            }
            result.width = std::max(result.width, x + island.width + margin);
            result.height = std::max(result.height, y + island.height + margin);
            shelfHeight = std::max(shelfHeight, island.height);
            x += island.width + gap;
        }
        return result;
    }

    inline engine_components::Symbol pictogram(const EngineLayout<float>& layout, PartRef part) {
        using namespace engine_components;
        using enum Symbol;
        switch (part.kind) {
        case PartKind::cylinder: return cylinder;
        case PartKind::pipe: return symbolOf(layout.pipes[part.index].role);
        case PartKind::shaft: return symbolOf(layout.shafts[part.index].role);
        case PartKind::bearing: return bearing;
        case PartKind::vessel: return symbol(hardwareOf(layout.vessels[part.index].role));
        case PartKind::gear: return gear;
        case PartKind::starter: return flywheel;
        case PartKind::reductionGear: return reductionGear;
        case PartKind::electricDevice: return symbol(hardwareOf(layout.electricDevices[part.index].role));
        case PartKind::wire: return wire;
        case PartKind::valve: return ValveLayout<float>::hardware.pictogram();
        case PartKind::supercharger: return supercharger;
        case PartKind::governor: return governor;
        case PartKind::none: return none;
        }
        return none;
    }

    inline Graph makeGraph(const Scene& state) {
        const auto& layout = *state.layout;
        Graph graph;
        std::array<std::size_t, std::size_t(PartKind::governor) + 1> starts{};
        for (const auto kind : engine_editor::partKinds) {
            starts[std::size_t(kind)] = graph.nodes.size();
            for (std::size_t i = 0; i < engine_editor::count(layout, kind); ++i) {
                const PartRef part{kind, i};
                auto label = engine_editor::partName(layout, part);
                if (part.kind == PartKind::wire) {
                    label = "WIRE " + std::to_string(i + 1);
                }
                graph.nodes.push_back({part, engine_editor::groupOf(layout, part), std::move(label), pictogram(layout, part)});
            }
        }
        const auto id = [&starts](PartKind kind, std::size_t i) {
            return starts[std::size_t(kind)] + i;
        };
        using enum engine_components::Symbol;
        const auto node = [&](Group group, std::string label, engine_components::Symbol symbol,
                              std::size_t instance = 0) {
            graph.nodes.push_back({std::nullopt, group, std::move(label), symbol, instance});
            return graph.nodes.size() - 1;
        };
        const auto link = [&](std::size_t from, std::size_t to, Group group,
                              Signal signal = Signal::none, std::size_t index = 0,
                              std::optional<Group> bypassWhenHidden = std::nullopt) {
            if (from != to) graph.links.push_back({from, to, group, signal, index, bypassWhenHidden});
        };

        std::vector<std::pair<std::size_t, std::size_t>> gasVolumes;
        for (std::size_t i = 0; i < layout.cylinders.size(); ++i) {
            gasVolumes.emplace_back(layout.cylinders[i].chamberPipe, id(PartKind::cylinder, i));
        }
        for (std::size_t i = 0; i < layout.pipes.size(); ++i) {
            if (const auto volume = layout.pipes[i].pipeId; volume && isGasPipe(layout.pipes[i].role)) {
                const auto existing = std::ranges::find(gasVolumes, *volume, &std::pair<std::size_t, std::size_t>::first);
                if (existing == gasVolumes.end()) gasVolumes.emplace_back(*volume, id(PartKind::pipe, i));
                else link(existing->second, id(PartKind::pipe, i), Group::gas);
            }
        }
        const auto gasNode = [&](std::size_t volume) {
            const auto existing = std::ranges::find(gasVolumes, volume, &std::pair<std::size_t, std::size_t>::first);
            if (existing != gasVolumes.end()) return existing->second;
            const auto added = node(Group::gas, "GAS VOLUME " + std::to_string(volume + 1), gasVolume);
            gasVolumes.emplace_back(volume, added);
            return added;
        };
        for (std::size_t i = 0; i < state.gasLinks.size(); ++i) {
            const auto& gas = state.gasLinks[i];
            const auto from = gasNode(gas.fromPipe);
            const auto to = gasNode(gas.toPipe);
            if (gas.valve) {
                const auto valve = id(PartKind::valve, *gas.valve);
                link(from, valve, Group::gas, Signal::gas, i);
                link(valve, to, Group::gas, Signal::gas, i);
                link(from, to, Group::gas, Signal::gas, i, Group::valves);
            } else {
                link(from, to, Group::gas, Signal::gas, i);
            }
        }

        for (const auto& [circuit, group] : {std::pair{fluid_circuit::Circuit::oil, Group::oil},
                                            std::pair{fluid_circuit::Circuit::coolant, Group::coolant}}) {
            const auto report = fluid_circuit::analyse(layout, circuit);
            std::optional<std::size_t> gallery;
            const auto portNode = [&](fluid_circuit::Port port) -> std::optional<std::size_t> {
                using Kind = fluid_circuit::Port::Kind;
                if (port.kind == Kind::vessel) return id(PartKind::vessel, port.index);
                if (port.kind == Kind::pipe) return id(PartKind::pipe, port.index);
                if (port.kind != Kind::engine) return std::nullopt;
                if (!gallery) gallery = node(group, "ENGINE GALLERY", engine_components::Symbol::gallery);
                return gallery;
            };
            for (std::size_t p = 0; p < report.pipes.size(); ++p) {
                const auto pipe = report.pipes[p];
                const auto pipeNode = id(PartKind::pipe, pipe);
                for (const bool back : {false, true}) {
                    const auto port = report.ports[p][back];
                    const auto endpoint = portNode(port);
                    if (!endpoint) continue;
                    const auto signal = back ? Signal::liquidLast : Signal::liquidFirst;
                    const auto from = back ? pipeNode : *endpoint;
                    const auto to = back ? *endpoint : pipeNode;
                    if (group == Group::coolant && state.radiatorValves && port.kind == fluid_circuit::Port::Kind::vessel
                        && std::ranges::any_of(*state.radiatorValves, [&](const auto& valve) {
                            return valve.pipe == pipe && valve.atBack == back && valve.vessel == port.index;
                        })) {
                        const auto valve = node(group, "RADIATOR VALVE", Scene::RadiatorValve::hardware.pictogram(), 2 * pipe + back);
                        link(from, valve, group, signal, pipe);
                        link(valve, to, group, signal, pipe);
                    } else {
                        link(from, to, group, signal, pipe);
                    }
                }
            }
            if (group == Group::oil && gallery && layout.governor && layout.governor->oilPort)
                link(*gallery, id(PartKind::governor, 0), Group::oil, Signal::governorFeed);
        }

        if (layout.governor) {
            const auto control = id(PartKind::governor, 0);
            if (layout.governor->shaft)
                link(id(PartKind::shaft, *layout.governor->shaft), control, Group::drive);
            const auto hub = node(Group::drive, "PITCH RAM", engine_components::Symbol::propeller);
            link(control, hub, Group::drive, Signal::pitchRam);
        }

        for (std::size_t w = 0; w < layout.wires.size(); ++w) {
            const auto& wire = layout.wires[w];
            if (wire.from < layout.electricDevices.size() && wire.to < layout.electricDevices.size()) {
                link(id(PartKind::electricDevice, wire.from), id(PartKind::wire, w), Group::electrics, Signal::wire, w);
                link(id(PartKind::wire, w), id(PartKind::electricDevice, wire.to), Group::electrics, Signal::wire, w);
            }
        }
        if (const auto routes = fuelSupplyRoutes(layout)) {
            const auto tank = node(Group::fuel, "VENTED TANK", engine_components::Symbol::reservoir);
            const auto tee = node(Group::fuel, "PUMP OUTLET TEE", junction);
            const auto vessel = [&](VesselRole role) {
                return id(PartKind::vessel, std::size_t(std::ranges::find(layout.vessels, role, &VesselLayout<float>::role)
                                                        - layout.vessels.begin()));
            };
            const auto pump = vessel(VesselRole::fuelPump);
            link(tank, pump, Group::fuel, Signal::fuelMechanical);
            link(pump, tee, Group::fuel, Signal::fuelMechanical);
            if (routes->boost) {
                const auto boostNode = node(Group::fuel, "BOOST PUMP BRANCH", engine_components::Pump::symbol);
                link(tank, boostNode, Group::fuel, Signal::fuelBoost);
                link(boostNode, tee, Group::fuel, Signal::fuelBoost);
            }
            if (std::ranges::find(layout.vessels, VesselRole::injectionPump, &VesselLayout<float>::role) != layout.vessels.end()) {
                const auto injection = vessel(VesselRole::injectionPump);
                link(tee, injection, Group::fuel, Signal::fuelDelivery);
                for (std::size_t i = 0; i < layout.cylinders.size(); ++i)
                    link(injection, id(PartKind::cylinder, i), Group::fuel);
            } else link(tee, vessel(VesselRole::carburettor), Group::fuel, Signal::fuelDelivery);
        }
        for (std::size_t s = 0; s < layout.shafts.size(); ++s) {
            if (layout.shafts[s].role == ShaftRole::camshaft) {
                for (std::size_t v = 0; v < layout.valves.size(); ++v) {
                    if (camDrivesValve(layout, layout.shafts[s], layout.valves[v])) {
                        link(id(PartKind::shaft, s), id(PartKind::valve, v), Group::valves);
                    }
                }
            }
            if (layout.shafts[s].role != ShaftRole::crankshaft) continue;
            const auto crank = id(PartKind::shaft, s);
            for (std::size_t c = 0; c < layout.cylinders.size(); ++c) {
                link(id(PartKind::cylinder, c), crank, Group::crank);
            }
            for (std::size_t b = 0; b < layout.bearings.size(); ++b) {
                link(id(PartKind::bearing, b), crank, Group::crank);
            }
            if (layout.starter) link(id(PartKind::starter, 0), crank, Group::drive);
            for (std::size_t output = 0; output < layout.shafts.size(); ++output) {
                if (layout.shafts[output].role != ShaftRole::propeller) continue;
                const auto shaft = id(PartKind::shaft, output);
                if (layout.reductionGear) {
                    const auto gear = id(PartKind::reductionGear, 0);
                    link(crank, gear, Group::drive);
                    link(gear, shaft, Group::drive);
                } else {
                    link(crank, shaft, Group::drive);
                }
            }
        }
        return graph;
    }

    inline xray_colors::RGB color(const Scene& state, Group group, std::optional<PartRef> part) {
        if ((group == Group::gas || group == Group::crank) && part && part->kind == PartKind::cylinder
            && part->index < state.cylinderGas.size()) {
            return xray_colors::gas(state.cylinderGas[part->index]);
        }
        switch (group) {
        case Group::gas:
            if (part && part->kind == PartKind::pipe && part->index < state.pipeGas.size()) {
                return xray_colors::gas(state.pipeGas[part->index]);
            }
            return xray_colors::gas({});
        case Group::oil: return xray_colors::oil(state.lubrication);
        case Group::coolant: return xray_colors::coolant(state.coolant);
        case Group::fuel: return xray_colors::fuel;
        case Group::electrics:
            if (state.electrics && part) {
                const auto& electric = *state.electrics;
                const float nominal = std::max(electric.nominalVoltage_V, 1.0f);
                if (part->kind == PartKind::electricDevice && part->index < electric.deviceVoltage_V.size()) {
                    return xray_colors::electricalDevice(electric.deviceVoltage_V[part->index], nominal);
                }
            }
            return xray_colors::wire;
        default: break;
        }
        return {0.57f, 0.59f, 0.61f};
    }

    inline double displacement(const Scene& state, const Link& link, double dt) {
        const auto i = link.index;
        switch (link.signal) {
        case Signal::gas:
            return i < state.gasLinks.size() ? 30 * state.gasLinks[i].transferredMass_kg : 0;
        case Signal::liquidFirst: case Signal::liquidLast:
            if (i < state.liquidSpans.size() && !state.liquidSpans[i].empty()) {
                const auto& spans = state.liquidSpans[i];
                const auto station = [](const Scene::LiquidSpan& span) { return span.from_m; };
                const auto span = link.signal == Signal::liquidFirst
                    ? std::ranges::min_element(spans, {}, station) : std::ranges::max_element(spans, {}, station);
                const double speed = span->speed_m_s;
                return dt * 2 * speed / (0.4 + std::abs(speed));
            }
            break;
        case Signal::governorFeed: case Signal::pitchRam:
            if (state.governor) {
                const double flow = link.signal == Signal::governorFeed
                                  ? state.governor->pumpFlow_m3_s : state.governor->ramFlow_m3_s;
                return dt * 3 * flow / (.000005 + std::abs(flow));
            }
            break;
        case Signal::wire:
            if (state.electrics && i < state.electrics->wireCurrent_A.size()) {
                const double current = state.electrics->wireCurrent_A[i];
                return dt * 3 * current / (1 + std::abs(current));
            }
            break;
        case Signal::fuelMechanical: case Signal::fuelBoost: case Signal::fuelDelivery:
            if (state.fuelSupply) {
                const auto& fuel = *state.fuelSupply;
                return 150000 * (link.signal == Signal::fuelBoost ? fuel.boostVolume_m3
                    : link.signal == Signal::fuelMechanical ? fuel.pumpedVolume_m3 - fuel.boostVolume_m3
                    : fuel.pumpedVolume_m3);
            }
            break;
        case Signal::none: break;
        }
        return 0;
    }
}
