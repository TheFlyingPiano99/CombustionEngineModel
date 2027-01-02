#pragma once
#include "railway/network.hpp"
#include <memory>
#include <functional>
#include <set>

namespace SimulatorSandbox::trains {
// An ordered path retains both its source revision and the actual leg
// used at each point. Rear axles never query a switch a second time.
struct Path {
    struct Leg {size_t edge; double start;};
    std::shared_ptr<const Network> network;
    std::vector<Leg> legs;
    double metres=0;

    bool append(size_t id) {
        auto& e=network->edges.at(id);
        if(!legs.empty()) {
            auto& prev=network->edges[legs.back().edge];
            if(std::ranges::find(prev.exits,id)==prev.exits.end()) return false;
        }
        legs.push_back({id,metres});
        metres+=e.length();
        return true;
    }
    const Leg& leg(double s) const {
        auto i=std::ranges::upper_bound(legs,s,{},&Leg::start);
        return i==legs.begin()?*i:i[-1];
    }
    Station at(double s) const {
        auto& l=leg(s);
        return network->at(l.edge,s-l.start);
    }
    // Fit by source endpoints in the same geographic frame. If an edge
    // disappears, keep the old revision alive and withhold further entry.
    std::optional<Path> refresh(std::shared_ptr<const Network> next) const {
        if(!next) return {};
        Path result{next};
        for(auto l:legs) {
            auto& e=network->edges[l.edge];
            auto& c=network->curves[e.route];
            auto a=c.at(e.from),b=c.at(e.to);
            size_t match=SIZE_MAX;
            for(size_t i=0;i<next->edges.size();++i) {
                auto& n=next->edges[i];
                auto& dest=next->curves[n.route];
                if(dest.source.id!=c.source.id || dest.source.layer!=c.source.layer) continue;
                auto p=dest.at(n.from),q=dest.at(n.to);
                if(std::hypot(a.position.x-p.position.x,a.position.y-p.position.y)>.25 ||
                   std::hypot(b.position.x-q.position.x,b.position.y-q.position.y)>.25) continue;
                if(match!=SIZE_MAX) return {};
                match=i;
            }
            if(match==SIZE_MAX || !result.append(match)) return {};
        }
        return result;
    }
    double remap(const Path& next,double s) const {
        auto& l=leg(s);
        auto& n=next.legs.at(size_t(&l-legs.data()));
        auto& old=network->edges[l.edge];
        auto& fresh=next.network->edges[n.edge];
        auto& a=network->curves[old.route];
        auto& b=next.network->curves[fresh.route];
        double u=at(s).sourceParameter;
        if((old.to>old.from)!=(fresh.to>fresh.from))
            u=b.stations.front().sourceParameter+b.stations.back().sourceParameter-u;
        auto d=b.distanceAtSource(u);
        if(d && a.stations.front().sourceParameter!=a.stations.back().sourceParameter &&
           *d>=std::min(fresh.from,fresh.to) && *d<=std::max(fresh.from,fresh.to))
            return n.start+std::abs(*d-fresh.from);
        return n.start+fresh.length()*std::clamp((s-l.start)/old.length(),0.,1.);
    }
    // Only operate the return service on continuous bidirectional lines.
    bool reversible() const {
        size_t prior=SIZE_MAX;
        for(auto i=legs.rbegin();i!=legs.rend();++i) {
            const auto& e=network->edges[i->edge];
            const auto& arcs=network->edges;
            auto back=std::ranges::find_if(arcs,[&](auto& b){
                return e.route==b.route && b.to==e.from && b.from==e.to;
            });
            if(back==arcs.end()) return false;
            auto j=size_t(back-arcs.begin());
            if(prior!=SIZE_MAX && std::ranges::find(arcs[prior].exits,j)==arcs[prior].exits.end()) return false;
            prior=j;
        }
        return true;
    }
    static Path select(std::shared_ptr<const Network> net,Vec eye,double minimum,
                       const std::function<bool(const Path&)>& compatible={}) {
        Path best{net};
        double score=1e30;
        if(!net) return best;
        std::set<size_t> visited;
        for(size_t i=0;i<net->edges.size();++i) {
            if(visited.contains(i)) continue;
            Path p{net};
            double distance=1e30;
            size_t j=i;
            while(visited.insert(j).second) {
                auto& e=net->edges[j];
                if(!p.append(j)) break;
                for(auto& k:net->curves[e.route].stations)
                    if(k.distance>=std::min(e.from,e.to) && k.distance<=std::max(e.from,e.to))
                        distance=std::min(distance,length(k.position-eye));
                if(e.exits.empty()) break;
                auto straight=std::ranges::find_if(e.exits,[&](size_t k){return net->edges[k].route==e.route;});
                j=straight==e.exits.end()?e.exits.front():*straight;
            }
            if(p.metres>=minimum && distance<score && p.reversible() && (!compatible || compatible(p))) {
                score=distance;
                best=std::move(p);
            }
        }
        return best;
    }
};
}
