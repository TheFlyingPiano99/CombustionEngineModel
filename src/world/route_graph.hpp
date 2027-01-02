#pragma once
#include "world/route_contacts.hpp"
#include <map>

namespace SimulatorSandbox {

namespace world::routes {
struct Restriction {
    std::uint64_t from,to;
    std::optional<XY> via;
};
struct Edge {
    size_t route;
    double from,to;
    std::vector<size_t> exits;
    double length() const { return std::abs(to-from); }
};
struct Graph {
    std::vector<Edge> edges;
};

// Pose sampling is deliberately outside the graph. The route index and
// distances address the original immutable curves in the same revision.
inline Station pose(const Edge& edge,std::span<const Curve> curves,double distance) {
    double d=std::clamp(distance,0.,edge.length());
    const bool reverse=edge.from>edge.to;
    auto p=curves[edge.route].at(edge.from+(reverse?-d:d));
    if(reverse) p.tangent=p.tangent*(-1);
    return p;
}

inline Graph graph(const Resolution& world,std::span<const Restriction> forbidden={}) {
    Graph graph;
    if(world.failure) return graph;
    const auto& curves=world.curves;
    using Key=std::pair<size_t,long long>;
    const auto key=[](size_t i,double d){return Key{i,std::llround(d*1e7)};};
    std::map<Key,std::vector<Key>> transfers;
    std::vector<std::vector<double>> cuts(curves.size());
    const auto join=[&](size_t a,double sa,size_t b,double sb) {
        cuts[a].push_back(sa);
        cuts[b].push_back(sb);
        transfers[key(a,sa)].push_back(key(b,sb));
        transfers[key(b,sb)].push_back(key(a,sa));
    };
    // A fitted switch is a single physical contact. A second meeting of
    // the same two lines (e.g. a diamond) cannot inherit this permission.
    for(const auto& t:world.turnouts) {
        const auto& branch=curves[t.branch];
        join(t.branch,t.atStart?0:branch.length(),t.through,t.throughDistance);
    }
    for(const auto& g:world.contacts) {
        const auto mode=curves[g.a].source.mode;
        if(mode!=curves[g.b].source.mode) continue;
        if(mode==Mode::rail) {
            const auto& a=curves[g.a];
            const auto& b=curves[g.b];
            if(g.a==g.b || (g.fromA!=0 && g.fromA!=a.length()) ||
               (g.fromB!=0 && g.fromB!=b.length())) continue;
            const auto p=a.at(g.fromA),q=b.at(g.fromB);
            if(length(p.position-q.position)>.001 || std::abs(dot(p.tangent,q.tangent))<.95) continue;
            join(g.a,g.fromA,g.b,g.fromB);
            continue;
        }
        join(g.a,g.fromA,g.b,g.fromB);
        if(g.shared) join(g.a,g.toA,g.b,g.toB);
    }
    std::map<Key,std::vector<size_t>> starting;
    for(size_t i=0;i<curves.size();++i) {
        const auto& c=curves[i];
        if(c.source.access=="no" || c.source.access=="private") continue;
        if(c.closed) join(i,0,i,c.length());
        auto& stops=cuts[i];
        stops.push_back(0);
        stops.push_back(c.length());
        std::ranges::sort(stops);
        const auto add=[&](double from,double to) {
            starting[key(i,from)].push_back(graph.edges.size());
            graph.edges.push_back({i,from,to,{}});
        };
        const int direction=c.source.direction ? c.source.direction : int(c.source.roundabout);
        for(size_t j=1;j<stops.size();++j) {
            const double a=stops[j-1],b=stops[j];
            if(key(i,a)==key(i,b)) continue;
            if(direction>=0) add(a,b);
            if(direction<=0) add(b,a);
        }
    }
    for(auto& e:graph.edges) {
        const auto end=key(e.route,e.to);
        const auto last=pose(e,curves,e.length());
        std::optional<size_t> back;
        const auto append=[&](Key node) {
            auto out=starting.find(node);
            if(out==starting.end()) return;
            for(size_t id:out->second) {
                const auto& next=graph.edges[id];
                const auto blocked=[&](const Restriction& r){
                    return r.from==curves[e.route].source.id && r.to==curves[next.route].source.id &&
                           (!r.via || *r.via==last.position.xy());
                };
                if(std::ranges::any_of(forbidden,blocked)) continue;
                if(e.route==next.route && next.to==e.from && e.to==next.from) {back=id;continue;}
                if(dot(last.tangent,pose(next,curves,0).tangent)<-.65) continue;
                e.exits.push_back(id);
            }
        };
        append(end);
        if(auto it=transfers.find(end);it!=transfers.end()) for(auto to:it->second) append(to);
        if(e.exits.empty() && back && !transfers.contains(end) && curves[e.route].source.mode==Mode::road)
            e.exits.push_back(*back);
        std::ranges::sort(e.exits);
        e.exits.erase(std::unique(e.exits.begin(),e.exits.end()),e.exits.end());
    }
    return graph;
}
}

} // namespace SimulatorSandbox
