#pragma once
#include "render/route_details.hpp"
#include "world/route_spans.hpp"
#include <map>
#include <set>

namespace SimulatorSandbox {

namespace route_draw {
struct Rim {
    Vec a,b;
    double groundA,groundB;
    size_t route;
    bool bridge,road;
};
struct Skin { Kind kind; Facet face; };
struct Structures {
    std::vector<Rim> perimeter;
    std::vector<Skin> skin;
    std::vector<uint8_t> raisedFaces; // Same sheet and triangle order as Drawing::pack.
    Details members;
};
inline double segmentDistance(XY p,XY a,XY b) {
    double x=b.x-a.x,y=b.y-a.y,d=x*x+y*y;
    double t=d>1e-14?std::clamp(((p.x-a.x)*x+(p.y-a.y)*y)/d,0.,1.):0.;
    return std::hypot(p.x-a.x-t*x,p.y-a.y-t*y);
}

inline bool pierSite(Vec top,std::span<const WaterBody> water,const Sweep& sweep) {
    constexpr double radius=1.15; // includes corners of the square footing
    for(auto& body:water) {
        bool inside=false;
        for(auto& loop:body.rings) for(size_t i=0;i<loop.size();++i) {
            auto a=loop[i],b=loop[(i+1)%loop.size()];
            if(segmentDistance(top.xy(),a,b)<radius) return false;
            if((a.y>top.y)!=(b.y>top.y) && (orient(a,b,top.xy())>0)==(b.y>a.y)) inside=!inside;
        }
        if(inside) return false;
    }
    for(auto& s:sweep.sections) {
        if(s.low.z>top.z || std::min(s.first.position.z,s.last.position.z)>top.z-.25) continue;
        if(segmentDistance(top.xy(),s.first.position.xy(),s.last.position.xy())<=
           radius+std::max(s.first.halfWidth,s.last.halfWidth)) return false;
    }
    return true;
}

inline std::optional<Structures> structures(const pavement::Surface& surface,const Ground& ground,
                                             std::span<const WaterBody> water={},BridgeSettings cfg={}) {
    using namespace pavement;
    if(surface.network.failure || surface.sheets.size()!=surface.meshes.size()) return {};
    Structures out;
    const auto& sweep=surface.network.resolved;
    const auto& curves=surface.network.curves;
    std::set<std::pair<int,int>> occupied;
    for(size_t chart=0;chart<surface.sheets.size();++chart) {
        const auto& sheet=surface.sheets[chart];
        const auto& mesh=surface.meshes[chart];
        // Index only the intervals of this level. At a stacked crossing
        // the lower road must never turn into the upper deck's foundation.
        using Bin=std::pair<int,int>;
        std::map<Bin,std::vector<size_t>> nearby;
        auto bin=[](double x){return int(std::floor(x/8));};
        for(auto i:sheet.sections) {
            auto& s=sweep.sections[i];
            for(int y=bin(s.low.y-3);y<=bin(s.high.y+3);++y)
                for(int x=bin(s.low.x-3);x<=bin(s.high.x+3);++x) nearby[{x,y}].push_back(i);
        }
        auto closest=[&](Vec p)->const Section* {
            auto it=nearby.find({bin(p.x),bin(p.y)});
            // A grown corner can extend beyond the indexed apron. The
            // rest of its sheet still supplies the structural role.
            const auto& candidates=it==nearby.end()?sheet.sections:it->second;
            const Section* found=nullptr;
            double best=1e30;
            for(auto i:candidates) {
                auto& s=sweep.sections[i];
                auto d=segmentDistance(p.xy(),s.first.position.xy(),s.last.position.xy())-
                       .5*(s.first.halfWidth+s.last.halfWidth);
                if(d<best) {found=&s;best=d;}
            }
            return found;
        };
        auto elevated=[](const Section& s){return s.first.role!=Role::ground || s.last.role!=Role::ground;};
        std::map<std::pair<Id,Id>,std::pair<Id,Id>> edges;
        for(auto f:mesh.faces) {
            for(int k=0;k<3;++k) {
                Id i=f[k],j=f[(k+1)%3];
                if(!mesh.boundary[i] || !mesh.boundary[j]) continue;
                auto key=std::minmax(i,j);
                if(!edges.erase(key)) edges.emplace(key,std::pair{i,j});
            }
            auto [a,b,c]=mesh.facet(f);
            const auto* s=closest((a+b+c)*(1./3));
            if(!s) return {};
            out.raisedFaces.push_back(elevated(*s));
            if(elevated(*s)) {
                Vec down{0,0,-cfg.girder};
                out.skin.push_back({Kind::girder,{c+down,b+down,a+down}});
            }
        }
        for(auto& [key,ij]:edges) {
            auto a=mesh.vertices[ij.first],b=mesh.vertices[ij.second];
            auto mid=(a+b)*.5;
            if(std::ranges::any_of(sheet.joins,[&](auto join){
                return segmentDistance(mid.xy(),join.first,join.second)<3*grid;})) continue;
            const auto* s=closest(mid);
            if(!s) return {};
            const bool bridge=elevated(*s);
            // Split the exposed edge where the existing ground triangles
            // meet it. Heights and guard thresholds are linear per piece.
            Vec d=b-a;
            double len2=d.x*d.x+d.y*d.y;
            if(len2<1e-16) continue;
            std::vector<double> cuts{0,1};
            ground.overlaps({a,b,b},[&](const Ground::Cut& cut) {
                for(int i=0;i<cut.count;++i) {
                    const auto v=cut.vertices[i].point-a;
                    cuts.push_back(std::clamp((v.x*d.x+v.y*d.y)/len2,0.,1.));
                }
            });
            std::ranges::sort(cuts);
            auto first=ground.sample(a.xy());
            if(!first) return {};
            Vec p=a;
            double floor=first->point.z;
            for(auto t:cuts) {
                Vec q=a+d*t;
                if(length(q-p)<1e-9) continue;
                auto end=ground.sample(q.xy());
                if(!end) return {};
                double next=end->point.z;
                out.perimeter.push_back({p,q,floor,next,s->curve,bridge,
                                         curves[s->curve].source.mode==Mode::road});
                Vec u{p.x,p.y,bridge?p.z-cfg.girder:floor};
                Vec v{q.x,q.y,bridge?q.z-cfg.girder:next};
                auto kind=bridge?Kind::girder:Kind::foundation;
                if(p.z>u.z+1e-7) out.skin.push_back({kind,{p,u,q}});
                if(q.z>v.z+1e-7) out.skin.push_back({kind,{u,v,q}});
                floor=next; p=q;
            }
        }
        // Place piers under the actual solved soffit. Reject the entire
        // footprint if it enters a navigation or lower transport envelope.
        for(auto id:sheet.sections) {
            const auto& s=sweep.sections[id];
            if(!elevated(s)) continue;
            const double station=24*std::ceil(s.first.distance/24);
            if(station>=s.last.distance) continue;
            Vec p=curves[s.curve].at(station).position;
            auto floor=ground.sample(p.xy());
            if(!floor) return {};
            bool found=false;
            for(auto f:mesh.faces) {
                auto [a,b,c]=mesh.facet(f);
                double det=orient(a.xy(),b.xy(),c.xy());
                double u=orient(b.xy(),c.xy(),p.xy())/det,v=orient(c.xy(),a.xy(),p.xy())/det;
                if(std::min({u,v,1-u-v})< -1e-8) continue;
                p.z=u*a.z+v*b.z+(1-u-v)*c.z-cfg.girder;
                found=true;
                break;
            }
            if(!found || p.z-floor->point.z<1.5 || !pierSite(p,water,sweep)) continue;
            auto cell=Bin{bin(p.x),bin(p.y)};
            if(!occupied.insert(cell).second) continue;
            out.members.beam(Kind::pier,s.curve,p-Vec{.7,0,0},p+Vec{.7,0,0},1.4,p.z-floor->point.z+.2);
        }
    }
    return out;
}
inline void railings(Structures& body,std::span<const Curve> curves) {
    // Mesh edges arrive in arbitrary order and terrain cuts can create
    // many tiny pieces. Join their ends in 3D, even across way boundaries.
    struct Node { Vec point; std::vector<size_t> links; };
    struct Link { Node *a,*b; size_t route; double length; bool used=false; };
    std::map<std::array<long long,3>,Node> nodes;
    std::vector<Link> links;
    const auto node=[&](Vec p) {
        const std::array key{std::llround(p.x*1e6),std::llround(p.y*1e6),std::llround(p.z*1e6)};
        return &nodes.try_emplace(key,Node{p,{}}).first->second;
    };
    for(auto& rim:body.perimeter) {
        if(!rim.road) continue;
        const double u=rim.a.z-rim.groundA,v=rim.b.z-rim.groundB;
        if(std::max(u,v)<.5-1e-9) continue;
        // A cut on the source cross-section is a route end, often a
        // streaming boundary. Never fence across the line of travel.
        auto& curve=curves[rim.route];
        const auto cap=[&](const Station& s) {
            for(auto p:{rim.a,rim.b})
                if(segmentDistance(p.xy(),s.edge(-1).xy(),s.edge(1).xy())>3*pavement::grid) return false;
            return true;
        };
        if(!curve.closed && (cap(curve.stations.front()) || cap(curve.stations.back()))) continue;
        Vec a=rim.a,b=rim.b;
        if((u<.5)!=(v<.5)) {
            Vec crossing=a+(b-a)*((.5-u)/(v-u));
            if(u<.5) a=crossing; else b=crossing;
        }
        if(length(a-b)<1e-6) continue;
        for(double h:{.56,1.05}) {
            Vec lift{0,0,h};
            body.members.beam(Kind::guard,rim.route,a+lift,b+lift,.11,.08);
        }
        auto first=node(a),last=node(b);
        if(first==last) continue;
        first->links.push_back(links.size());
        last->links.push_back(links.size());
        links.push_back({first,last,rim.route,length(b-a)});
    }

    const auto post=[&](size_t route,Vec p) {
        const auto top=p+Vec{0,0,1.05};
        body.members.beam(Kind::guard,route,top-Vec{.04,0,0},top+Vec{.04,0,0},.08,1.05);
    };
    // Measure a whole run before placing interior posts. Distribute the
    // remainder across all bays, including the closing bay of a loop.
    constexpr double targetPitch=2.;
    std::vector<size_t> run;
    const auto follow=[&](Node* start,size_t id) {
        if(links[id].used) return;
        run.clear();
        double total=0;
        auto at=start;
        while(!links[id].used) {
            auto& link=links[id];
            link.used=true;
            if(link.b==at) std::swap(link.a,link.b);
            run.push_back(id);
            total+=link.length;
            at=link.b;
            if(at->links.size()!=2) break;
            id=at->links[0]==id?at->links[1]:at->links[0];
        }
        const auto bays=std::max(at==start?3LL:1LL,std::llround(total/targetPitch));
        double end=0;
        long long i=1;
        for(auto index:run) {
            const auto& link=links[index];
            const double begin=end;
            end+=link.length;
            while(i<bays && total*i/bays<=end) {
                const double t=(total*i/bays-begin)/link.length;
                post(link.route,link.a->point+(link.b->point-link.a->point)*t);
                ++i;
            }
        }
    };
    // Anchor each open end or branch once. The remaining components
    // are closed loops, anchored at their lowest ordered vertex.
    for(auto& [key,v]:nodes) if(!v.links.empty() && v.links.size()!=2) {
        post(links[v.links.front()].route,v.point);
        for(auto id:v.links) follow(&v,id);
    }
    for(auto& [key,v]:nodes) if(v.links.size()==2 && !links[v.links.front()].used) {
        post(links[v.links.front()].route,v.point);
        follow(&v,v.links.front());
    }
}
}

} // namespace SimulatorSandbox
