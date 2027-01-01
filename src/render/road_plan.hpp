#pragma once
#include "render/bridge_surface.hpp"
#include "render/railway.hpp"

namespace SimulatorSandbox {

// ENU metres throughout, until the final vertex upload.
namespace roads {
using railway::direction;
using railway::dot;
using railway::left;
using railway::Network;
using bridge_layout::cross;
inline constexpr float gradeLimit=.119f, lift=.04f;

// Split at actual same-layer intersections, not at every digitised way
// boundary. A T or X need not have a vertex on the through street.
struct Plan {
    struct Node { Vector2 p; int layer; std::vector<int> ends; int port=-1; };
    struct Way {
        int a,b;
        float half;
        bool soft;
        std::vector<std::pair<float,int>> cuts;
        int seen=-1;
        float speed=0; // signed map direction is independent of tracing order
        int direction=0;
    };
    struct End { int node,way; bool used=false; };
    // Each port faces out onto land, independent of digitisation order.
    std::vector<bridge_layout::Ring> ports;
    const bridge_layout::Ring* landing(int node) const {
        return node<0 || nodes[node].port<0 ? nullptr : &ports[nodes[node].port];
    }

    std::vector<Node> nodes;
    std::vector<Way> ways;
    std::vector<End> ends;
    std::unordered_multimap<uint64_t,int> points,segments;

    int node(Vector2 p,int layer,bool seam=false) {
        const int x=int(std::floor(p.x)),y=int(std::floor(p.y));
        float distance=seam ? .85f*.85f : .01f;
        int closest=-1;
        for(int i=x-1;i<=x+1;++i) for(int j=y-1;j<=y+1;++j) {
            auto [it,stop]=points.equal_range(Network::key(i,j));
            for(;it!=stop;++it) {
                const auto& n=nodes[it->second];
                const float d=Vector2DistanceSqr(p,n.p);
                if(n.layer==layer && d<distance) { closest=it->second; distance=d; }
            }
        }
        if(closest>=0) return closest;
        points.emplace(Network::key(x,y),int(nodes.size()));
        nodes.push_back({p,layer,{}});
        return int(nodes.size()-1);
    }

    void add(Vector2 p,Vector2 q,float half,int layer=0,bool soft=false,bool seamA=false,bool seamB=false) {
        const int a=node(p,layer,seamA),b=node(q,layer,seamB);
        if(a==b || half<=0) return;
        p=nodes[a].p;
        q=nodes[b].p;
        const auto d=Vector2Subtract(q,p);
        const int id=int(ways.size());
        auto& way=ways.emplace_back(Way{a,b,half,soft,{{0.f,a},{1.f,b}}});
        const auto cell=[](float v){return int(std::floor(v/32));};
        const auto lo=Vector2Min(p,q),hi=Vector2Max(p,q);
        constexpr float snap=.45f;
        for(int y=cell(lo.y-snap);y<=cell(hi.y+snap);++y) for(int x=cell(lo.x-snap);x<=cell(hi.x+snap);++x) {
            const auto key=Network::key(x,y);
            auto [it,stop]=segments.equal_range(key);
            for(;it!=stop;++it) {
                auto& other=ways[it->second];
                if(other.seen==id || nodes[other.a].layer!=layer) continue;
                other.seen=id;
                const auto r=nodes[other.a].p,e=Vector2Subtract(nodes[other.b].p,r);
                const float det=cross(d,e);
                const float length=Vector2Length(d),span=Vector2Length(e);
                // Providers can repeat the same strip with different way
                // breaks. Split the overlap first so trace() emits each
                // undirected span exactly once, with no coplanar faces.
                if(std::abs(det)<.001f*length*span) {
                    const auto split=[&](Way& w,Vector2 start,Vector2 axis,int end) {
                        const auto v=Vector2Subtract(nodes[end].p,start);
                        const float t=dot(axis,v)/dot(axis,axis);
                        if(t>0 && t<1 && std::abs(cross(axis,v))<.1f*Vector2Length(axis))
                            w.cuts.emplace_back(t,end);
                    };
                    split(way,p,d,other.a); split(way,p,d,other.b);
                    split(other,r,e,a); split(other,r,e,b);
                    continue;
                }
                if(other.a==a || other.b==a || other.a==b || other.b==b) continue;
                const auto delta=Vector2Subtract(r,p);
                const float t=cross(delta,e)/det,u=cross(delta,d)/det;
                // Quantisation can leave the tip of a T just short of
                // the through way. Snap that tip rather than overlapping
                // an independent end cap with the carriageway.
                if(t<0 || t>1) {
                    if(u>=0 && u<=1 && std::max(-t,t-1)*length<=snap)
                        other.cuts.emplace_back(u,t<0 ? a : b);
                    continue;
                }
                if(u<0 || u>1) {
                    if(std::max(-u,u-1)*span<=snap)
                        way.cuts.emplace_back(t,u<0 ? other.a : other.b);
                    continue;
                }
                const int k=node(Vector2Lerp(p,q,t),layer);
                way.cuts.emplace_back(t,k);
                other.cuts.emplace_back(u,k);
            }
            segments.emplace(key,id);
        }
    }

    void link(int a,int b,int way) {
        if(a==b || Vector2DistanceSqr(nodes[a].p,nodes[b].p)<.0025f ||
           std::ranges::any_of(nodes[a].ends,[&](int k){return ends[k^1].node==b;})) return;
        for(int n:{a,b}) {
            nodes[n].ends.push_back(int(ends.size()));
            ends.push_back({n,way});
        }
    }

    // Do this in the graph, never by stretching two finished meshes.
    // Aim each dangling approach along its last tangent. A nearby street
    // running parallel to the approach is not a continuation.
    void weldEnds() {
        struct Target {
            int tip,node,way;
            float t,score;
            Vector2 point;
        };
        std::vector<Target> targets;
        const auto cell=[](float v){return int(std::floor(v/32));};
        for(int i=0;i<int(nodes.size());++i) {
            const auto& n=nodes[i];
            if(n.ends.size()!=1 || n.port>=0) continue;
            const int link=n.ends.front(),before=ends[link^1].node;
            const auto p=n.p,forward=direction(nodes[before].p,p);
            const float width=ways[ends[link].way].half;
            Target best{i,-1,-1,0,100,{}};
            constexpr float search=14;
            for(int y=cell(p.y-search);y<=cell(p.y+search);++y)
                for(int x=cell(p.x-search);x<=cell(p.x+search);++x) {
                    auto [it,stop]=segments.equal_range(Network::key(x,y));
                    for(;it!=stop;++it) {
                        auto& w=ways[it->second];
                        if(w.seen==-i-2 || nodes[w.a].layer!=n.layer) continue;
                        w.seen=-i-2;
                        if(w.a==i || w.b==i || w.a==before || w.b==before) continue;
                        const float reach=std::min(search,width+w.half+1);
                        const auto a=nodes[w.a].p,b=nodes[w.b].p;
                        const auto d=Vector2Subtract(b,a);
                        const float length=Vector2Length(d);
                        const auto axis=Vector2Scale(d,1/length);
                        const float sine=cross(forward,axis);
                        // Prefer an existing intersection over introducing
                        // another node just inside that same apron.
                        for(auto [t,k]:w.cuts) {
                            if(k==i || k==before || landing(k)) continue;
                            const auto delta=Vector2Subtract(nodes[k].p,p);
                            const float dist=Vector2Length(delta);
                            const bool hub=nodes[k].ends.size()>=3;
                            if(dist>reach || dot(delta,forward)<.35f*dist) continue;
                            const float offset=std::abs(cross(forward,delta));
                            if(offset>(hub ? .75f*reach : std::min(2.5f,.65f*width))) continue;
                            if(nodes[k].ends.size()==1) {
                                const auto out=direction(nodes[ends[nodes[k].ends[0]^1].node].p,nodes[k].p);
                                if(dot(out,forward)>.25f || dot(out,delta)>.25f*dist ||
                                   std::abs(cross(out,delta))>std::min(2.5f,.65f*w.half)) continue;
                            } else if(!hub && std::abs(sine)<.35f) continue;
                            const float score=dist+offset-(hub ? w.half+1 : .5f);
                            if(score<best.score) best={i,k,-1,t,score,nodes[k].p};
                        }
                        const auto delta=Vector2Subtract(a,p);
                        // A mapped slip lane can stop inside the pavement
                        // before its centreline reaches the through way.
                        // Extend only a converging tangent, never a parallel
                        // neighbour or a lane ending beyond the road edge.
                        const bool shallow=std::abs(sine)<.35f;
                        if(shallow) {
                            const float along=-dot(axis,delta);
                            if(std::abs(sine)<.035f || w.soft!=ways[ends[link].way].soft ||
                               along<0 || along>length || std::abs(cross(axis,delta))>=w.half ||
                               landing(w.a) || landing(w.b)) continue;
                        }
                        const float run=cross(delta,axis)/sine,t=cross(delta,forward)/(sine*length);
                        if(run<=0 || run>(shallow ? 3*reach : reach) || t<0 || t>1 || run>=best.score) continue;
                        best={i,-1,it->second,t,run,Vector2Lerp(a,b,t)};
                    }
                }
            if(best.score<100) targets.push_back(best);
        }
        if(targets.empty()) return;
        // Score against the unchanged source geometry. Resolve each pair
        // once; processing a reversed way first must give the same join.
        std::ranges::sort(targets,{},&Target::score);
        std::vector<int> alias(nodes.size(),-1);
        for(const auto& hit:targets) {
            const int i=hit.tip,k=hit.node;
            if(alias[i]>=0) continue;
            if(k<0) {
                auto& w=ways[hit.way];
                // Two opposite approaches can strike the very same place
                // on an unsplit way. Reuse the first projection so a zero
                // length link cannot leave two disconnected half-junctions.
                for(auto [t,node]:w.cuts) if(Vector2DistanceSqr(hit.point,nodes[node].p)<.25f*.25f) {
                    alias[i]=node;
                    break;
                }
                if(alias[i]>=0) continue;
                nodes[i].p=hit.point;
                w.cuts.emplace_back(hit.t,i);
                alias[i]=i;
            } else {
                if(nodes[k].ends.size()==1) {
                    if(alias[k]>=0) continue;
                    nodes[k].p=Vector2Lerp(nodes[i].p,nodes[k].p,.5f);
                    alias[k]=k;
                }
                alias[i]=k;
            }
        }
        for(auto& w:ways) for(auto& [t,k]:w.cuts) if(alias[k]>=0) k=alias[k];
        linkWays();
    }

    // A divided highway or a pair of staggered T nodes can describe one
    // crossing as a little network of links. Collapse short links and
    // overlapping same-layer hubs, not a nearby parallel street.
    // Bound the walk from the original seed so it cannot consume a block.
    void simplify() {
        std::vector<int> owner(nodes.size(),-1);
        std::vector<int> group;
        std::unordered_multimap<uint64_t,int> hubs;
        for(int i=0;i<int(nodes.size());++i) if(nodes[i].ends.size()>=3) {
            const auto p=nodes[i].p;
            hubs.emplace(Network::key(Network::cell(p.x),Network::cell(p.y)),i);
        }
        for(int i=0;i<int(nodes.size());++i) {
            if(nodes[i].ends.size()<3 || owner[i]>=0) continue;
            float radius=0;
            for(int e:nodes[i].ends) radius=std::max(radius,2.4f*ways[ends[e].way].half);
            group.assign(1,i);
            owner[i]=i;
            Vector2 sum=nodes[i].p;
            int count=1;
            const auto p=nodes[i].p;
            for(int y=Network::cell(p.y)-1;y<=Network::cell(p.y)+1;++y)
                for(int x=Network::cell(p.x)-1;x<=Network::cell(p.x)+1;++x) {
                    auto [it,stop]=hubs.equal_range(Network::key(x,y));
                    for(;it!=stop;++it) {
                        const int k=it->second;
                        if(owner[k]>=0 || nodes[k].layer!=nodes[i].layer ||
                           Vector2Distance(nodes[k].p,p)>.45f*radius) continue;
                        owner[k]=i;
                        group.push_back(k);
                        sum=Vector2Add(sum,nodes[k].p);
                        ++count;
                    }
                }
            for(size_t j=0;j<group.size();++j) for(int e:nodes[group[j]].ends) {
                const int next=ends[e^1].node;
                const auto& n=nodes[next];
                if(owner[next]>=0 || n.port>=0) continue;
                const float d=Vector2Distance(nodes[i].p,n.p);
                if(d>radius || (n.ends.size()==2 && d>.6f*radius) ||
                   (n.ends.size()==1 && d>.4f*radius)) continue;
                owner[next]=i;
                group.push_back(next);
                if(n.ends.size()>2) { sum=Vector2Add(sum,n.p); ++count; }
            }
            nodes[i].p=Vector2Scale(sum,1.f/count);
        }
        std::vector<Node> compact;
        std::vector<int> ids(nodes.size(),-1);
        const auto id=[&](int k) {
            if(owner[k]>=0) k=owner[k];
            if(ids[k]<0) {
                ids[k]=int(compact.size());
                compact.push_back({nodes[k].p,nodes[k].layer,{},nodes[k].port});
            }
            return ids[k];
        };
        auto raw=std::move(ends);
        for(auto& e:raw) e.node=id(e.node);
        nodes=std::move(compact);
        ends.clear();
        for(size_t i=0;i<raw.size();i+=2) link(raw[i].node,raw[i+1].node,raw[i].way);
    }

    void linkWays() {
        ends.clear();
        for(auto& n:nodes) n.ends.clear();
        for(int i=0;i<int(ways.size());++i) {
            auto& w=ways[i];
            std::ranges::sort(w.cuts);
            for(size_t j=1;j<w.cuts.size();++j) {
                const int a=w.cuts[j-1].second,b=w.cuts[j].second;
                link(a,b,i);
            }
        }
    }

    // If a bridge ends directly at a corner or a T, the through road
    // has no loose end to snap. Insert the missing arm on the original
    // way before welding and hub consolidation, not on the final mesh.
    void connectAcrossGap(int port) {
        const auto r=ports[port];
        const float reach=std::min(18.f,3*r.half+4);
        const auto cell=[](float v){return int(std::floor(v/32));};
        float best=reach;
        int target=-1;
        Vector2 hit{};
        for(int y=cell(r.p.y-reach);y<=cell(r.p.y+reach);++y)
            for(int x=cell(r.p.x-reach);x<=cell(r.p.x+reach);++x) {
                auto [it,stop]=segments.equal_range(Network::key(x,y));
                for(;it!=stop;++it) {
                    const auto& w=ways[it->second];
                    if(nodes[w.a].layer!=0) continue;
                    const auto p=nodes[w.a].p,d=Vector2Subtract(nodes[w.b].p,p);
                    const float det=cross(r.forward,d);
                    if(std::abs(det)<.38f*Vector2Length(d)) continue;
                    const auto v=Vector2Subtract(p,r.p);
                    const float t=cross(v,d)/det,u=cross(v,r.forward)/det;
                    if(t<.5f || t>=best || u<-.01f || u>1.01f) continue;
                    hit=Vector2Lerp(p,nodes[w.b].p,std::clamp(u,0.f,1.f));
                    best=t;
                    target=it->second;
                }
            }
        if(target<0) return;
        const int tip=node(r.p,0);
        if(!nodes[tip].ends.empty() || landing(tip)) return;
        nodes[tip].port=port;
        add(r.p,hit,std::max(1.f,r.half-.6f));
    }

    void trace(auto emit) {
        linkWays();
        // A bridge tag may continue for several source segments beyond
        // the actual deck. At the end of the tag, stitch the two matching
        // tips without un-layering the whole way (it can cross a street).
        for(int i=0;i<int(nodes.size());++i) {
            const auto& n=nodes[i];
            if(n.layer!=std::numeric_limits<int>::max() || n.ends.size()!=1) continue;
            const auto p=n.p;
            const auto forward=direction(nodes[ends[n.ends.front()^1].node].p,p);
            int match=-1;
            float best=.65f;
            const int x=int(std::floor(p.x)),y=int(std::floor(p.y));
            for(int j=y-1;j<=y+1;++j) for(int k=x-1;k<=x+1;++k) {
                auto [it,stop]=points.equal_range(Network::key(k,j));
                for(;it!=stop;++it) {
                    const auto& other=nodes[it->second];
                    if(other.layer==n.layer || other.ends.size()!=1 || Vector2DistanceSqr(p,other.p)>.01f) continue;
                    const float align=dot(forward,direction(other.p,nodes[ends[other.ends.front()^1].node].p));
                    if(align>best) { best=align; match=it->second; }
                }
            }
            if(match>=0) {
                auto& w=ways[ends[n.ends.front()].way];
                for(auto& cut:w.cuts) if(cut.second==i) cut.second=match;
            }
        }
        linkWays();
        // Lock the best outward-facing approach before the normal gap
        // repair pass. Even a sub-station span must keep both of its ends.
        std::vector<int> gaps;
        for(int i=0;i<int(ports.size());++i) {
            const auto& r=ports[i];
            int best=-1;
            float score=1e6f;
            const float reach=std::min(16.f,2*r.half+3);
            for(int y=int(std::floor(r.p.y-reach));y<=int(std::floor(r.p.y+reach));++y)
                for(int x=int(std::floor(r.p.x-reach));x<=int(std::floor(r.p.x+reach));++x) {
                    auto [it,stop]=points.equal_range(Network::key(x,y));
                    for(;it!=stop;++it) {
                        auto& n=nodes[it->second];
                        if(n.ends.size()!=1 || n.port>=0) continue;
                        const auto next=nodes[ends[n.ends.front()^1].node].p;
                        const auto delta=Vector2Subtract(n.p,r.p);
                        const float side=std::abs(cross(r.forward,delta));
                        const float along=dot(r.forward,delta);
                        const float align=dot(r.forward,direction(n.p,next));
                        if(align<.52f || along<-.8f || along>reach || side>std::min(3.f,r.half*.75f) ||
                           dot(r.forward,Vector2Subtract(next,r.p))<.1f) continue;
                        const float cost=std::abs(along)+2*side+4*(1-align);
                        if(cost<score) { score=cost; best=it->second; }
                    }
                }
            if(best>=0) {
                nodes[best].p=r.p;
                nodes[best].port=i;
            } else gaps.push_back(i);
        }
        for(int i:gaps) connectAcrossGap(i);
        if(!gaps.empty()) linkWays();
        weldEnds();
        simplify();
        const auto through=[&](int n) {
            const auto& links=nodes[n].ends;
            if(links.size()!=2) return false;
            const auto& a=ways[ends[links[0]].way];
            const auto& b=ways[ends[links[1]].way];
            if(a.half!=b.half || a.soft!=b.soft) return false;
            // Do not sweep a carriageway through a hairpin smaller than
            // its own half width. Give that corner a shared turning apron.
            const auto p=nodes[n].p;
            const auto u=Vector2Subtract(nodes[ends[links[0]^1].node].p,p);
            const auto v=Vector2Subtract(nodes[ends[links[1]^1].node].p,p);
            const auto freeRun=[&](int link,Vector2 d) {
                const float length=Vector2Length(d);
                if(nodes[ends[link^1].node].ends.size()<=1) return length;
                return length-std::min(.44f*length,1.6f*a.half+1);
            };
            const float length=std::min(freeRun(links[0],u),freeRun(links[1],v));
            const float c=dot(Vector2Normalize(u),Vector2Normalize(v));
            return c<-.9999f || (c<.25f && .47f*length*std::sqrt((1-c)/(1+c))>a.half+.5f);
        };
        std::vector<Vector2> path;
        for(bool loop:{false,true}) for(int i=0;i<int(ends.size());++i) {
            const int start=ends[i].node;
            if(ends[i].used || (!loop && through(start))) continue;
            path.assign(1,nodes[start].p);
            int e=i,finish;
            int flow=0;
            float speed=0;
            do {
                const auto& road=ways[ends[e].way];
                const int allowed=(e%2 ? -1 : 1)*road.direction;
                if(allowed) flow=flow && flow!=allowed ? 2 : allowed;
                // Conservative on a continuous bend spanning multiple limits.
                if(road.speed>0 && (!speed || road.speed<speed)) speed=road.speed;
                ends[e].used=ends[e^1].used=true;
                finish=ends[e^1].node;
                const auto& n=nodes[finish];
                path.push_back(n.p);
                if(!through(finish)) break;
                e=n.ends[0]==(e^1) ? n.ends[1] : n.ends[0];
            } while(!ends[e].used);
            const auto& w=ways[ends[i].way];
            emit(path,w.half,w.soft,loop,loop || (nodes[start].ends.size()==1 && !landing(start)) ? -1 : start,
                 loop || (nodes[finish].ends.size()==1 && !landing(finish)) ? -1 : finish,speed,flow);
        }
    }
};
} // namespace roads

} // namespace SimulatorSandbox
