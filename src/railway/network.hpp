#pragma once
#include "world/route_graph.hpp"
#include "world/route_points.hpp"

namespace SimulatorSandbox::trains {
using world::routes::Station;
using world::routes::Curve;
using world::routes::Vec;
using world::routes::Edge;

// The companion view only retains rail curves and legal directed arcs.
// The containing traffic publication is the revision identity.
struct Network {
    std::vector<Curve> curves;
    std::vector<Edge> edges;
    std::vector<world::routes::Turnout> points;
    std::vector<world::routes::SwitchLayout> layouts;
    struct Conflict {
        size_t line;
        double distance;
        size_t other; // SIZE_MAX for a road crossing
    };
    std::vector<Conflict> conflicts;
    Network(const world::routes::Graph& graph,std::span<const Curve> source,
            std::span<const world::routes::Turnout> switches={},
            std::span<const world::routes::Group> contacts={}) {
        using namespace world::routes;
        std::vector<size_t> lines(source.size(),SIZE_MAX),ids(graph.edges.size(),SIZE_MAX);
        for(size_t i=0;i<source.size();++i) if(source[i].source.mode==Mode::rail) {
            lines[i]=curves.size();
            curves.push_back(source[i]);
        }
        for(size_t i=0;i<ids.size();++i) {
            const auto& e=graph.edges[i];
            if(lines[e.route]==SIZE_MAX) continue;
            ids[i]=edges.size();
            edges.push_back({lines[e.route],e.from,e.to,{}});
        }
        for(size_t i=0;i<ids.size();++i) if(ids[i]!=SIZE_MAX)
            for(size_t j:graph.edges[i].exits) if(ids[j]!=SIZE_MAX)
                edges[ids[i]].exits.push_back(ids[j]);
        for(auto t:switches) {
            t.branch=lines.at(t.branch);
            t.through=lines.at(t.through);
            points.push_back(t);
            layouts.emplace_back(t,curves);
        }
        for(auto& c:contacts) {
            auto a=lines[c.a],b=lines[c.b];
            if(a!=SIZE_MAX) conflicts.push_back({a,c.fromA,b});
            if(b!=SIZE_MAX) conflicts.push_back({b,c.fromB,a});
        }
    }
    Station at(size_t arc,double distance) const {
        return world::routes::pose(edges.at(arc),curves,distance);
    }
};
}
