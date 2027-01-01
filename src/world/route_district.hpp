#pragma once
#include "world/route_graph.hpp"
#include <stop_token>
#include <mutex>
#include "world/route_parallel.hpp"

namespace SimulatorSandbox {

namespace world::routes {
// The first source indices match the local collector exactly. Collect
// the remaining cells separately so no long district continuation can
// extend a local bridge fit or its terrain corridor.
inline std::vector<Area> outerCells(std::span<const Area> local,std::span<const Input> inputs) {
    std::set<TileKey> occupied;
    for(auto& area:local) occupied.insert(area.key);
    std::vector<Area> cells;
    for(auto& input:inputs) {
        const auto key=input.key;
        if(key.zoom!=generalZoom) continue;
        constexpr int scale=1<<(elevationZoom-generalZoom);
        for(int i=0;i<scale;++i) for(int j=0;j<scale;++j) {
            const TileKey tile{elevationZoom,key.x*scale+i,key.y*scale+j};
            if(!occupied.insert(tile).second) continue;
            cells.push_back({tile,{}});
        }
    }
    return cells;
}

// Scoped to one district and local coordinate frame. A local job may
// need a particular way before the preload worker reaches it.
class HorizontalPlans {
    struct Entry {std::once_flag once; HorizontalPlan plan; std::atomic<bool> ready=false;};
    std::map<std::pair<Mode,std::vector<XY>>,Entry> entries;
    std::mutex mutex;
public:
    const HorizontalPlan& get(const Way& way,const LocalFrame& frame) {
        Entry* entry;
        {
            std::lock_guard lock(mutex);
            entry=&entries.try_emplace(std::pair{way.attributes.mode,way.points}).first->second;
        }
        std::call_once(entry->once,[&]{entry->plan=horizontalPlan(way,frame);entry->ready=true;});
        return entry->plan;
    }
    bool ready(const Way& way) {
        std::lock_guard lock(mutex);
        auto it=entries.find({way.attributes.mode,way.points});
        return it!=entries.end() && it->second.ready.load();
    }
    // Called after the district has requested every way.
    size_t retainedBytes() {
        std::lock_guard lock(mutex);
        size_t n=sizeof(*this);
        for(auto& [key,entry]:entries) {
            const auto& p=entry.plan;
            n+=sizeof(key)+sizeof(entry)+4*sizeof(void*)+(key.second.capacity()+p.points.capacity())*sizeof(XY)+
               p.directions.capacity()*sizeof(Vec)+p.samples.capacity()*sizeof(PlanSample);
        }
        return n;
    }
};

struct District {
    struct Port { size_t route,knot; };
    struct Join { Port a,b; };
    std::vector<Curve> roads; // shared source index for both modes
    std::vector<size_t> local;
    std::vector<Join> joins;

    // Index the sparse query points instead of copying millions of terrain
    // faces into another Ground. Only the terrain draw supplies elevations.
    template<class Vertex>
    void sample(const TriangleView<Vertex>& terrain,std::stop_token cancel) {
        const auto bin=[](double x){return int(std::floor(x/24));};
        const auto key=[](int x,int y){return (std::uint64_t(unsigned(x))<<32)|unsigned(y);};
        std::unordered_map<std::uint64_t,std::vector<Vec*>> queries;
        for(auto& c:roads) for(auto& s:c.stations) {
            auto& p=s.position;
            queries[key(bin(p.x),bin(p.y))].push_back(&p);
        }
        for(size_t i=0;i<terrain.count() && !queries.empty();++i) {
            if(cancel.stop_requested()) return;
            const auto face=terrain.face(i);
            const auto a=face[0].point,b=face[1].point,c=face[2].point;
            const auto area=orient(a.xy(),b.xy(),c.xy());
            if(std::abs(area)<1e-12) continue;
            const auto [x0,x1]=std::minmax({bin(a.x),bin(b.x),bin(c.x)});
            const auto [y0,y1]=std::minmax({bin(a.y),bin(b.y),bin(c.y)});
            for(int y=y0;y<=y1;++y) for(int x=x0;x<=x1;++x) {
                auto at=queries.find(key(x,y));
                if(at==queries.end()) continue;
                std::erase_if(at->second,[&](Vec* p) {
                    const double u=orient(c.xy(),a.xy(),p->xy())/area;
                    const double v=orient(a.xy(),b.xy(),p->xy())/area;
                    if(u<0 || v<0 || u+v>1) return false;
                    p->z=a.z+u*(b.z-a.z)+v*(c.z-a.z);
                    return true;
                });
                if(at->second.empty()) queries.erase(at);
            }
        }
    }

    template<class Vertex>
    void build(const Network& near,const Network& outer,const LocalFrame& frame,
               const TriangleView<Vertex>& terrain,std::stop_token cancel,
               std::vector<std::vector<PlanSample>>* paint=nullptr,HorizontalPlans* prepared=nullptr,XY initial={},RouteFocus* focus=nullptr) {
        if(prepared) {
            // Fit a crossing way once, with its complete neighbours, even
            // when several half-size curve tiles request it concurrently.
            constexpr double side=curveTileSide;
            std::map<XY,std::vector<const Way*>> owners;
            for(auto source:{&near,&outer}) for(const auto& way:source->ways) {
                if(cancel.stop_requested()) return;
                for(auto p:way.points) {
                    const XY centre{side*(std::floor(p.x/side)+.5),side*(std::floor(p.y/side)+.5)};
                    auto& ways=owners[centre];
                    if(ways.empty() || ways.back()!=&way) ways.push_back(&way);
                }
            }
            std::vector<decltype(owners)::const_iterator> tiles;
            for(auto it=owners.begin();it!=owners.end();++it) tiles.push_back(it);
            parallelRoutes(tiles.size(),[&](size_t i,XY camera) {
                const auto c=tiles[i]->first;
                return tileDistance(camera.x,camera.y,c.x-side/2,c.y-side/2,side);
            },[&](size_t i) {
                for(const auto* way:tiles[i]->second) {
                    if(cancel.stop_requested()) return;
                    prepared->get(*way,frame);
                }
            },{initial,focus,cancel,true,[&](size_t i){return tiles[i]->first;}});
        }
        std::map<XY,std::vector<Port>> nodes;
        for(auto source:{&near,&outer}) for(const auto& way:source->ways) {
            if(cancel.stop_requested()) return;
            const auto& a=way.attributes;
            auto plan=prepared?prepared->get(way,frame).samples:planCurve(way,frame);
            if(paint) paint->push_back(std::move(plan));
            const auto& samples=paint?paint->back():plan;
            if(source==&near) local.push_back(roads.size());
            auto& curve=roads.emplace_back();
            curve.source=a;
            curve.closed=way.points.front()==way.points.back();
            const double half=Settings{}.profile(a).width*.5;
            for(const auto& sample:samples) {
                const auto p=sample.metres;
                const auto k=size_t(sample.parameter);
                const Port port{roads.size()-1,curve.stations.size()};
                curve.stations.push_back({{p.x,p.y,0},{},{},0,half,sample.parameter});
                if(sample.parameter!=double(k)) continue;
                auto& mouths=nodes[way.points[k]];
                for(auto other:mouths) {
                    const auto& prior=roads[other.route];
                    const auto& b=prior.source;
                    if(other.route==port.route && curve.closed && !other.knot && k+1==way.points.size()) continue;
                    const bool ends=(!k || k+1==way.points.size()) &&
                                    (!other.knot || other.knot+1==prior.stations.size());
                    const bool level=a.layer==b.layer && a.bridge==b.bridge && a.tunnel==b.tunnel;
                    // A span can meet its approach at an explicit shared end.
                    const bool mouth=ends && (a.bridge!=b.bridge || a.tunnel!=b.tunnel) &&
                                     !(a.bridge && b.tunnel) && !(b.bridge && a.tunnel);
                    if(level || mouth) joins.push_back({other,port});
                }
                mouths.push_back(port);
            }
        }
        sample(terrain,cancel);
        for(auto& road:roads) {
            for(auto& s:road.stations) s.position.z+=bedDepth(road.source.mode);
            road.bankLimit=Settings{}.profile(road.source).bank;
            updateFrames(road,std::vector<Vec>(road.stations.size(),{0,0,1}));
        }
    }

    // Replace complete source intervals. Offsets translate local contact
    // distances into the extended curve without re-fitting a single station.
    Resolution splice(const Resolution& detail,std::span<const size_t> ways) const {
        Resolution out;
        out.curves=roads;
        std::vector<double> offset(ways.size());
        std::map<size_t,std::vector<size_t>> runs;
        for(size_t i=0;i<ways.size();++i) if(local.at(ways[i])!=SIZE_MAX)
            runs[local[ways[i]]].push_back(i);
        for(auto& [id,indices]:runs) {
            auto& dest=out.curves[id].stations;
            dest.clear();
            const auto& base=roads[id].stations;
            size_t k=0;
            auto append=[&](Station s) {
                s.distance=dest.empty()?0:dest.back().distance+length(s.position-dest.back().position);
                dest.push_back(s);
            };
            for(size_t i:indices) {
                const auto& cut=detail.curves.at(i).stations;
                while(k<base.size() && base[k].sourceParameter<cut.front().sourceParameter) append(base[k++]);
                while(k<base.size() && base[k].sourceParameter<=cut.back().sourceParameter) ++k;
                append(cut.front());
                offset[i]=dest.back().distance;
                for(size_t j=1;j<cut.size();++j) {
                    dest.push_back(cut[j]);
                    dest.back().distance+=offset[i];
                }
            }
            while(k<base.size()) append(base[k++]);
        }
        const auto distance=[&](Port p)->std::optional<double> {
            const auto& s=out.curves[p.route].stations;
            if(!runs.contains(p.route)) return s[p.knot].distance;
            const double parameter=roads[p.route].stations[p.knot].sourceParameter;
            for(auto i:runs.at(p.route)) {
                const auto& cut=detail.curves[i].stations;
                if(parameter>=cut.front().sourceParameter && parameter<=cut.back().sourceParameter) return {};
            }
            return std::ranges::lower_bound(s,parameter,{},&Station::sourceParameter)->distance;
        };
        for(auto [a,b]:joins) {
            auto x=distance(a),y=distance(b);
            if(x && y) out.contacts.push_back({a.route,b.route,0,{},false,*x,*x,*y,*y});
        }
        for(auto t:detail.turnouts) {
            t.throughDistance+=offset.at(t.through);
            t.branch=local.at(ways[t.branch]);
            t.through=local.at(ways[t.through]);
            out.turnouts.push_back(t);
        }
        for(const auto& g:detail.contacts) {
            const auto a=local.at(ways[g.a]),b=local.at(ways[g.b]);
            if(a!=SIZE_MAX && b!=SIZE_MAX)
                out.contacts.push_back({a,b,0,{},g.shared,g.fromA+offset[g.a],g.toA+offset[g.a],
                                       g.fromB+offset[g.b],g.toB+offset[g.b]});
        }
        return out;
    }
};
}

} // namespace SimulatorSandbox
