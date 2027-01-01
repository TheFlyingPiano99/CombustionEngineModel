#pragma once
#include "gas/exchange_network.hpp"
#include "engine/cycle_geometry.hpp"
#include "editor/physical_input.hpp"
#include <optional>

namespace SimulatorSandbox {

namespace cycle {
// Build from the same cold geometry supplied to the scene. The caller
// initializes the lumped nodes before subdivision and owns the crank phase.
template<class T>
struct RunnerNetwork {
    using Id = std::size_t;
    ExchangeNetwork<T> gas;
    std::vector<std::optional<Id>> links;
    std::vector<std::pair<Id,Id>> extraOutlets; // tail passage, independent physical link
    std::vector<T> allocated_m3;

    template<class Drawing>
    void connect(const Drawing& drawing, const engine_document::ResolvedDrawing& resolved,
                 const CycleGeometry<T>& geometry, const std::vector<Id>& volumes, T spacing) {
        if (!links.empty()) throw std::logic_error("Runner assembly already connected");
        links.resize(drawing.passages.size());
        allocated_m3.resize(volumes.size());
        std::vector<Id> remaining(volumes.size());
        for (const auto& [id,group] : resolved.exhaust)
            if (!group.collector_m3) remaining.at(id) = group.branches;
        for (const auto& runner : resolved.runners) {
            const auto first = runner.passages.front();
            const auto& shape = geometry.ducts.at(first);
            const auto owner = volumes.at(runner.owner);
            const bool upstream = drawing.passages.at(first).from == runner.owner;
            const auto& scav = drawing.scavenging;
            T reserve = 0;
            if (scav && runner.owner == scav->crankcase) {
                const T swept = T(resolved.value({engine_document::Quantity::displacement}));
                const T minimum = swept/(scav->compression-1);
                reserve = std::max(T(0),gas.cell(owner).volume + allocated_m3[runner.owner]-minimum);
            }
            const auto profile = resolved.profiles.find(first);
            const bool stub = remaining[runner.owner] > 0;
            if (stub) --remaining[runner.owner];
            const auto ends = gas.splitRunner(owner,shape,spacing,reserve,
                profile == resolved.profiles.end() ? nullptr : &profile->second,stub && !remaining[runner.owner]);
            allocated_m3[runner.owner] += T(resolved.value({engine_document::Quantity::ductVolume,first}));
            if (stub) {
                const auto& group = resolved.exhaust.at(runner.owner);
                const auto& tail = drawing.passages.at(group.tail);
                // Share the original outlet restriction across all open
                // stubs in proportion to their exit areas.
                const T area = shape.outlet_m2*T(std::min(1.,tail.area_m2/group.outletArea_m2));
                const auto id = gas.connect(ends.right,volumes.at(tail.to),area,tail.discharge);
                if (!links[group.tail]) links[group.tail] = id;
                else extraOutlets.emplace_back(group.tail,id);
            } else if (upstream) gas.connect(owner,ends.left,shape.inlet_m2);
            else gas.connect(ends.right,owner,shape.outlet_m2);
            for (auto id : runner.passages) {
                const auto& p = drawing.passages.at(id);
                const auto a = upstream ? ends.right : volumes.at(p.from);
                const auto b = upstream ? volumes.at(p.to) : ends.left;
                links[id] = gas.connect(a,b,p.area_m2,p.discharge,scav && scav->reed == id);
            }
        }
        for (Id i = 0; i < links.size(); ++i) if (!links[i]) {
            const auto& p = drawing.passages[i];
            links[i] = gas.connect(volumes.at(p.from),volumes.at(p.to),p.area_m2,p.discharge,
                        drawing.scavenging && drawing.scavenging->reed == i);
        }
    }

    template<class Drawing>
    void openings(const Drawing& d, const CycleGeometry<T>& geometry, T phase, T drop) {
        for (std::size_t i = 0; i < d.cams.size(); ++i)
            gas.opening(links.at(d.cams[i].passage).value(),geometry.valveArea_m2[i].at(phase));
        if (const auto& s = d.scavenging) {
            const auto port = [&](Id id,T width,T edge) {
                gas.opening(links.at(id).value(),width*d.design.stroke_m*std::max(T(0),drop-edge));
            };
            port(s->transfer,s->width_m,s->edgeDrop);
            if (s->exhaustPort) port(*s->exhaustPort,s->exhaustWidth_m,s->exhaustEdgeDrop);
        }
    }
};
}

} // namespace SimulatorSandbox
