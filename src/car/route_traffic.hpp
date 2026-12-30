#pragma once
#include "world/route_graph.hpp"
#include "car/traffic.hpp"

namespace traffic {
// Adapt a resolved district to the existing driver. The routing graph
// alone supplies legal transitions. Geometry is sampled only for driving.
inline Roads fromCurves(const world::routes::Graph& graph,std::span<const world::routes::Curve> curves,
                        bool driveLeft) {
    using namespace world::routes;
    Roads roads;
    std::vector<int> laneIds(graph.edges.size(),-1);
    // Give connected lane mouths a common occupancy ID without allowing
    // extra turns through the node. Exits below remain edge-specific.
    std::vector<int> nodes(graph.edges.size()*2);
    for(size_t i=0;i<nodes.size();++i) nodes[i]=int(i);
    auto root=[&](size_t k) {
        while(nodes[k]!=k) k=nodes[k];
        return nodes[k];
    };
    for(size_t i=0;i<graph.edges.size();++i)
        for(auto j:graph.edges[i].exits) nodes[root(2*i+1)]=root(2*j);
    roads.exits.resize(nodes.size());
    for(size_t i=0;i<graph.edges.size();++i) {
        const auto& edge=graph.edges[i];
        const auto& src=curves[edge.route].source;
        if(src.mode!=Mode::road) continue;
        Roads::Lane lane{root(2*i),root(2*i+1),{}};
        const auto speed=src.speed<0 ? -src.speed*.44704f : src.speed>0 ? src.speed/3.6f : 13.89f;
        const int steps=std::max(1,int(std::ceil(edge.length())));
        for(int j=0;j<=steps;++j) {
            const auto frame=pose(edge,curves,edge.length()*j/steps);
            const auto left=cross(frame.up,frame.tangent);
            const double offset=src.direction || src.roundabout ? 0 :
                (driveLeft?1:-1)*std::min(.46*frame.halfWidth,2.1);
            const auto p=frame.position+left*offset;
            lane.samples.push_back({{float(p.x),float(p.y)},float(p.z),float(left.z),speed});
        }
        const auto size=roads.lanes.size();
        roads.add(std::move(lane));
        if(roads.lanes.size()!=size) laneIds[i]=int(size);
    }
    roads.links.resize(roads.lanes.size());
    for(size_t i=0;i<graph.edges.size();++i) if(laneIds[i]>=0) {
        for(auto j:graph.edges[i].exits) if(laneIds[j]>=0) {
            const auto turn=Roads::turn(roads.lanes[laneIds[i]],roads.lanes[laneIds[j]]);
            roads.links[laneIds[i]].push_back({laneIds[j],turn+float(graph.edges[j].length())});
        }
    }
    return roads;
}
}
