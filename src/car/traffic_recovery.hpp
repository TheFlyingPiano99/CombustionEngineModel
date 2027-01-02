#pragma once
#include "car/traffic_driver.hpp"
#include <queue>

namespace SimulatorSandbox {

namespace traffic {

// Plan a short drive back to the original itinerary. The grid exists only
// during recovery, not for each resident of the traffic simulation.
inline bool rejoin(Driver& d,std::span<const Barrier> obstacles) {
    auto& car=d.pose;
    const auto& spec=car.spec();
    const float gap=Vector2Distance(car.p,d.route.at(d.progress).p);
    float merge=std::min(d.progress+std::clamp(gap+9,10.f,28.f),d.route.length());
    // Don't bypass a stop line, or cut diagonally across a junction.
    if(auto j=d.junction(); j && j->enter>d.progress)
        merge=std::min(merge,std::max(d.progress,j->enter-4));
    const auto target=d.route.at(merge);
    const auto clear=[&](Vector2 a,Vector2 b) {
        const float span=Vector2Distance(a,b);
        if(span<.001f) return true;
        const auto axis=Vector2Normalize(Vector2Subtract(b,a));
        return !planar_contact::deepest(obstacles,{spec.centre+span*.5f,(span+spec.length)*.5f,
            spec.width*.5f+.09f},a,axis,car.z+.08f,car.z+spec.height).depth;
    };
    std::vector<Vector2> path{target.p};
    if(!clear(car.p,target.p)) {
        // Eight connected neighbours, with a swept, oriented footprint on
        // every edge. A diagonal may not squeeze through a blocked corner.
        constexpr int half=32,side=2*half+1,source=half*side+half;
        constexpr float cell=1.5f;
        struct Node { float cost=1e9f; int parent=-1; bool seen=false; };
        std::vector<Node> nodes(side*side);
        using Item=std::pair<float,int>;
        std::priority_queue<Item,std::vector<Item>,std::greater<>> open;
        const auto point=[&](int i) {
            return Vector2{car.p.x+(i%side-half)*cell,car.p.y+(i/side-half)*cell};
        };
        nodes[source].cost=0;
        open.emplace(0.f,source);
        int hit=-1;
        while(!open.empty()) {
            const int i=open.top().second;
            open.pop();
            if(nodes[i].seen) continue;
            nodes[i].seen=true;
            const auto p=point(i);
            if(Vector2DistanceSqr(p,target.p)<36 && clear(p,target.p)) { hit=i; break; }
            for(int y=-1;y<=1;++y) for(int x=-1;x<=1;++x) {
                if(i%side+x<0 || i%side+x>=side || i/side+y<0 || i/side+y>=side) continue;
                const int next=i+x+y*side;
                const auto q=point(next);
                const float cost=nodes[i].cost+Vector2Distance(p,q);
                if(nodes[next].cost<=cost || !clear(p,q)) continue;
                nodes[next]={cost,i};
                open.emplace(cost+Vector2Distance(q,target.p),next);
            }
        }
        if(hit<0) return false;
        // Visibility smoothing removes grid stair-steps without cutting
        // through a parked vehicle at the inside of a corner.
        for(int i=hit;i!=source;i=nodes[i].parent)
            if(!clear(point(nodes[i].parent),path.back())) path.push_back(point(i));
    }
    Route route;
    route.destination=d.route.destination;
    route.add({car.p,car.z,0,3.f});
    for(auto i=path.rbegin();i!=path.rend();++i) route.add({*i,target.z,0,3.f});
    const float offset=route.length()-merge;
    for(const auto& j:d.route.crossings) if(j.exit>=merge)
        route.crossings.push_back({j.id,j.enter+offset,j.exit+offset});
    for(const auto& p:d.route.points) if(p.distance>merge) {
        if(route.length()==merge+offset && p.distance>merge+1) route.add(d.route.at(merge+1));
        route.add(p);
    }
    if(route.length()<.01f) return false;
    const auto heading=car.forward;
    d.assign(std::move(route),d.listener);
    d.mergeUntil=merge+offset;
    car.displaced=true;
    car.forward=heading;
    return true;
}

} // namespace traffic

} // namespace SimulatorSandbox
