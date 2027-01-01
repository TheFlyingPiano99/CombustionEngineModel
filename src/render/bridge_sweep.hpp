#pragma once
#include "render/bridge_junctions.hpp"
#include <map>
#include <span>
#include <utility>

namespace SimulatorSandbox {

namespace bridge_layout {
struct Bay {
    Strip deck;
    size_t panel,path;
    float start,end; // fractions of the original bay (for painted dashes)
    bool cut[2]{};
    int median=-1; // shared edge of touching stone carriageways
};

inline auto node(Vector2 p) { return std::pair{std::lround(p.x*100),std::lround(p.y*100)}; }

// Trace through opposite-facing bank ramps as well as ordinary way
// splits. A side arm is a separate sweep, not a continuation of its host.
inline std::vector<Bay> smoothDecks(std::span<const Panel> panels) {
    std::multimap<std::pair<long,long>,int> ends;
    std::vector<int> next(2*panels.size(),-1);
    const auto point=[&](int i) { return i%2 ? panels[i/2].b : panels[i/2].a; };
    const auto z=[&](int i) { return i%2 ? panels[i/2].zb : panels[i/2].za; };
    const auto axis=[&](int i) { return direction(point(i),point(i^1)); };
    for(int i=0;i<int(next.size());++i) ends.emplace(node(point(i)),i);
    for(int i=0;i<int(next.size());++i) {
        if(next[i]>=0) continue;
        auto [it,end]=ends.equal_range(node(point(i)));
        const auto& a=panels[i/2];
        float best=-.45f;
        int match=-1;
        for(;it!=end;++it) {
            const int j=it->second;
            const auto& b=panels[j/2];
            if(i/2==j/2 || next[j]>=0 || a.rail!=b.rail || a.arm!=b.arm ||
               std::abs(z(i)-z(j))>.01f) continue;
            const float dot=Vector2DotProduct(axis(i),axis(j));
            if(dot<best) { best=dot; match=j; }
        }
        if(match>=0) { next[i]=match; next[match]=i; }
    }

    // Centre a moving average in arc length, not in vertex count. Its
    // analytic derivative is the chord between the two window ends.
    // Integrate offsets rather than large map coordinates. A short
    // intervening way therefore doesn't introduce a kink or a tight fold.
    const auto sample=[&](int i,float t) {
        const auto& panel=panels[i/2];
        const float length=Vector2Distance(panel.a,panel.b);
        const auto origin=Vector2Lerp(panel.a,panel.b,t);
        const float radius=std::max(4.f,.8f*panel.width);
        Vector2 sum{};
        const auto walk=[&](int end,float first) {
            float left=radius,run=first;
            Vector2 a{};
            for(;;) {
                auto b=Vector2Subtract(point(end),origin);
                if(run>=left || next[end]<0) {
                    b=Vector2Subtract(b,Vector2Scale(axis(end),left-run));
                    sum=Vector2Add(sum,Vector2Scale(Vector2Add(a,b),.5f*left));
                    return b;
                }
                sum=Vector2Add(sum,Vector2Scale(Vector2Add(a,b),.5f*run));
                left-=run;
                a=b;
                end=next[end]^1;
                run=Vector2Distance(point(end),point(end^1));
            }
        };
        const auto back=walk(i,length*t),front=walk(i+1,length*(1-t));
        float grade=(panel.zb-panel.za)/length,half=.5f*panel.width;
        const int j=next[i+(t==1)];
        if((t==0 || t==1) && j>=0) {
            const float other=(t==0 ? -1.f : 1.f)*(z(j^1)-z(j))/Vector2Distance(point(j),point(j^1));
            // A flat bay next to a climb must stay flat. A centred
            // tangent there would put a dip below both road levels.
            grade=grade*other<=0 ? 0.f : std::copysign(
                std::min(.5f*std::abs(grade+other),3*std::min(std::abs(grade),std::abs(other))),grade);
            half=.5f*(half+.5f*panels[j/2].width);
        }
        return Ring{Vector2Add(origin,Vector2Scale(sum,.5f/radius)),direction(back,front),
                    std::lerp(panel.za,panel.zb,t),half,grade,std::lerp(panel.bankA,panel.bankB,t)};
    };
    std::vector<Bay> result;
    std::vector<Ring> joints(next.size());
    std::vector<int> paths(panels.size(),-1);
    for(int i=0;i<int(next.size());++i) {
        const int j=next[i];
        if(j>=0 && j<i) joints[i]=(j%2==i%2) ? joints[j].reverse() : joints[j];
        else joints[i]=sample(i&~1,float(i%2));
        if(paths[i/2]<0) {
            paths[i/2]=i/2;
            for(int start:{i,i^1})
                for(int k=next[start];k>=0 && paths[k/2]<0;k=next[k^1]) paths[k/2]=i/2;
        }
    }
    for(size_t k=0;k<panels.size();++k) {
        const int i=int(2*k);
        const auto a=joints[i],b=joints[i+1];
        const auto d=axis(i);
        const float length=Vector2Distance(a.p,b.p);
        const bool bend=Vector2DotProduct(a.forward,d)<.99999f || Vector2DotProduct(b.forward,d)<.99999f;
        // A Hermite vertical curve uses the shared grades. Bound the
        // middle derivative control point too, so easing can't steepen
        // a ramp already at its design limit.
        const float grade=(b.z-a.z)/std::max(.001f,length);
        const float limit=panels[k].rail ? .04f : .12f;
        const float excess=2*grade-a.grade-b.grade;
        const float scale=std::abs(excess)<1e-6f ? 1.f :
            std::clamp((std::copysign(limit,excess)-grade)/excess,0.f,1.f);
        const float da=(a.grade-grade)*scale,db=(b.grade-grade)*scale;
        const bool crest=std::max(std::abs(da),std::abs(db))>.001f || a.bank!=b.bank;
        const int count=bend || crest ? std::max(1,int(std::ceil(length/(bend ? .65f : 1.5f)))) : 1;
        auto prev=a;
        for(int j=1;j<=count;++j) {
            const float t=float(j)/count;
            auto r=j==count ? b : sample(i,t);
            if(j<count) {
                r.z+=length*t*(1-t)*((1-t)*da-t*db);
                r.grade=grade+(1-t)*(1-3*t)*da+t*(3*t-2)*db;
            }
            result.push_back({{prev,r},k,size_t(paths[k]),float(j-1)/count,float(j)/count});
            prev=r;
        }
    }
    return result;
}

inline constexpr float inset=.24f;

// Two halves of a divided road can cross the same stream at slightly
// different stations. Treat touching, parallel stone sweeps as a single
// crossing. Clipping their guards bay by bay leaves stubs in the median.
inline void pairStoneDecks(std::span<Bay> bays,std::span<const Panel> panels) {
    using Path=std::vector<Bay*>;
    std::map<size_t,Path> paths;
    for(auto& bay:bays) if(panels[bay.panel].stone && !panels[bay.panel].rail)
        paths[bay.path].push_back(&bay);
    // Never move only part of a sweep: a steel overpass in the middle
    // of an approach would otherwise split away at its shared rings.
    for(const auto& bay:bays) if(!panels[bay.panel].stone) paths.erase(bay.path);
    if(paths.size()<2) return;
    const auto dot=Vector2DotProduct;
    const auto pair=[&](Path& a,Path& b) {
        const auto r=a.front()->deck.a;
        const auto& s=b.front()->deck.a;
        if(a.front()->median>=0 || b.front()->median>=0 || std::abs(dot(r.forward,s.forward))<.98f) return;
        const auto axis=Vector2Normalize(Vector2Add(r.forward,dot(r.forward,s.forward)<0 ?
                                                   Vector2Negate(s.forward) : s.forward));
        auto across=normal(axis);
        if(dot(across,Vector2Subtract(s.p,r.p))<0) across=Vector2Negate(across);
        const float spacing=dot(across,Vector2Subtract(s.p,r.p));
        if(spacing<std::max(r.half,s.half) || spacing>r.half+s.half+inset) return;
        const float seam=.5f*(spacing+r.half-s.half);
        const auto along=[&](Vector2 p){return dot(axis,Vector2Subtract(p,r.p));};
        const auto distance=[&](const Ring& v){return seam-dot(across,Vector2Subtract(v.p,r.p));};
        // Check the whole run, including reversed ramps. Diverging roads,
        // a real median and a deck on another level keep their own walls.
        float low=-1e9f,high=1e9f;
        for(const auto* path:{&a,&b}) {
            float lo=1e9f,hi=-1e9f;
            for(const auto* bay:*path) for(const auto& v:{bay->deck.a,bay->deck.b}) {
                const float side=distance(v)*(path==&a ? 1.f : -1.f);
                if(std::abs(dot(axis,v.forward))<.97f || side>v.half+inset || side<.65f*v.half) return;
                lo=std::min(lo,along(v.p));
                hi=std::max(hi,along(v.p));
            }
            low=std::max(low,lo);
            high=std::min(high,hi);
        }
        if(high-low<2) return;
        // Sample both crowns before changing either. Beyond a staggered
        // end, carry only the rise needed to keep the approach drivable.
        std::vector<Strip> profile;
        for(auto* path:{&a,&b}) for(auto* bay:*path) profile.push_back(bay->deck);
        const auto top=[&](float x) {
            float z=-1e9f;
            for(const auto& [p,q]:profile) {
                const float u=along(p.p),v=along(q.p);
                if(std::abs(v-u)<.001f) continue;
                const float t=std::clamp((x-u)/(v-u),0.f,1.f);
                z=std::max(z,std::lerp(p.z,q.z,t)-.119f*std::abs(x-std::lerp(u,v,t)));
            }
            return z;
        };
        for(const auto& [p,q]:profile)
            if(top(along(p.p))-p.z>1.1f || top(along(q.p))-q.z>1.1f) return;
        for(auto* path:{&a,&b}) for(auto* bay:*path) {
            for(auto* v:{&bay->deck.a,&bay->deck.b}) {
                const auto n=normal(v->forward);
                const float x=along(v->p),offset=distance(*v)/dot(across,n);
                bay->median=offset>0;
                const float shift=.5f*(offset-std::copysign(v->half,offset));
                v->p=Vector2Add(v->p,Vector2Scale(n,shift));
                v->half=.5f*(v->half+std::abs(offset));
                const float z=top(x);
                if(z>v->z+.001f) v->grade=dot(v->forward,axis)*(top(x+.1f)-top(x-.1f))/.2f;
                v->z=std::max(v->z,z);
            }
        }
    };
    std::multimap<std::pair<int,int>,Path*> nearby;
    for(auto& [id,path]:paths) {
        const auto p=path.front()->deck.a.p;
        const int x=int(std::floor(p.x/64)),y=int(std::floor(p.y/64));
        for(int i=x-1;i<=x+1;++i) for(int j=y-1;j<=y+1;++j) {
            auto [it,end]=nearby.equal_range({i,j});
            for(;it!=end;++it) pair(*it->second,path);
        }
        nearby.emplace(std::pair{x,y},&path);
    }
}
struct Edge {
    Ring a,b;
    size_t bay;
    int side;
    float begin=0,end=1;
    int prev=-1,next=-1;
    float length() const { return Vector2Distance(a.p,b.p); }
};
struct Interval { float lo,hi; };

// Clip the edge against the other deck's actual swept footprint at
// guard-centre width. This also handles a bend inside the throat, a
// second nearby turn, and parallel lanes on either side of the junction.
inline std::optional<Interval> overlap(const Edge& edge,const Strip& s) {
    const auto& [a,b]=s;
    const Vector2 v[]={a.offset(inset-a.half),b.offset(inset-b.half),
                       b.offset(b.half-inset),a.offset(a.half-inset)};
    const auto delta=Vector2Subtract(edge.b.p,edge.a.p);
    float lo=0,hi=1;
    for(int i=0;i<4;++i) {
        const auto d=Vector2Subtract(v[(i+1)%4],v[i]);
        const float dist=cross(d,Vector2Subtract(edge.a.p,v[i])),speed=cross(d,delta);
        if(std::abs(speed)<1e-6f) {
            if(dist<0) return {};
        } else if(speed>0) lo=std::max(lo,-dist/speed);
        else hi=std::min(hi,-dist/speed);
        if(hi<=lo) return {};
    }
    const auto mid=edge.a.blend(edge.b,.5f*(lo+hi));
    const auto ab=Vector2Subtract(b.p,a.p);
    const float t=std::clamp(Vector2DotProduct(ab,Vector2Subtract(mid.p,a.p))/
                             std::max(1e-6f,Vector2LengthSqr(ab)),0.f,1.f);
    if(std::abs(mid.z-std::lerp(a.z,b.z,t))>1.1f) return {}; // grade separation
    return Interval{lo,hi};
}

inline std::vector<Edge> perimeter(std::span<Bay> bays,std::span<const Panel> panels) {
    std::vector<Edge> edges;
    const auto bin=[](float x){ return int(std::floor(x/24)); };
    std::map<std::pair<int,int>,std::vector<size_t>> bins;
    const auto centre=[](const Bay& bay){ return Vector2Lerp(bay.deck.a.p,bay.deck.b.p,.5f); };
    float reach=0;
    for(size_t i=0;i<bays.size();++i) {
        const auto& bay=bays[i];
        if(panels[bay.panel].rail) continue;
        const auto p=centre(bay);
        bins[{bin(p.x),bin(p.y)}].push_back(i);
        reach=std::max(reach,.5f*Vector2Distance(bay.deck.a.p,bay.deck.b.p)+
                             std::max(bay.deck.a.half,bay.deck.b.half));
    }
    std::vector<Interval> gaps;
    for(size_t i=0;i<bays.size();++i) {
        auto& bay=bays[i];
        const auto& panel=panels[bay.panel];
        for(int side:{0,1}) {
            if(bay.median==side) continue;
            // Orient the entire boundary with pavement on the left.
            const auto edgeRing=[&](Ring r) {
                if(side) r=r.reverse();
                r.z+=(inset-r.half)*r.bank;
                r.bank=0;
                r.p=r.offset(inset-r.half);
                r.half=panel.stone ? .22f : .17f;
                return r;
            };
            Edge edge{edgeRing(side ? bay.deck.b : bay.deck.a),edgeRing(side ? bay.deck.a : bay.deck.b),i,side};
            gaps.clear();
            const auto p=Vector2Lerp(edge.a.p,edge.b.p,.5f);
            const float radius=reach+.5f*edge.length();
            if(!panel.rail) for(int x=bin(p.x-radius);x<=bin(p.x+radius);++x)
                for(int y=bin(p.y-radius);y<=bin(p.y+radius);++y) {
                    auto it=bins.find({x,y});
                    if(it==bins.end()) continue;
                    for(auto j:it->second) {
                        if(bay.path==bays[j].path || Vector2DistanceSqr(centre(bays[j]),p)>radius*radius) continue;
                        if(auto cut=overlap(edge,bays[j].deck)) gaps.push_back(*cut);
                    }
                }
            std::ranges::sort(gaps,{},&Interval::lo);
            bay.cut[side]=!gaps.empty();
            const auto add=[&](float a,float b) {
                if((b-a)*edge.length()>.002f) edges.push_back({edge.a.blend(edge.b,a),edge.a.blend(edge.b,b),i,side});
            };
            float from=0;
            for(auto gap:gaps) {
                add(from,gap.lo);
                from=std::max(from,gap.hi);
            }
            add(from,1);
        }
    }
    return edges;
}

// Follow the exposed boundary, not the original panel order. A turn
// can use parts of several short chords, but never eat through the
// next opening or push a railing into the adjacent road.
inline void roundTurns(std::vector<Edge>& edges,std::span<Bay> bays,auto& deck,auto& guard,size_t solidCount) {
    std::multimap<std::pair<long,long>,int> starts;
    for(int i=0;i<int(edges.size());++i) starts.emplace(node(edges[i].a.p),i);
    for(int i=0;i<int(edges.size());++i) {
        auto& e=edges[i];
        const auto [x,y]=node(e.b.p);
        float best=1.1f;
        for(int dx=-1;dx<=1;++dx) for(int dy=-1;dy<=1;++dy) {
            auto [it,end]=starts.equal_range({x+dx,y+dy});
            for(;it!=end;++it) {
                auto& f=edges[it->second];
                if(i==it->second || f.prev>=0 || Vector2DistanceSqr(e.b.p,f.a.p)>.0001f) continue;
                const float dz=std::abs(e.b.z-f.a.z);
                if(dz<best) { e.next=it->second; best=dz; }
            }
        }
        if(e.next>=0) edges[e.next].prev=i;
    }
    const auto turn=[&](int i) {
        const auto& e=edges[i];
        return e.next>=0 && bays[e.bay].path!=bays[edges[e.next].bay].path &&
               cross(e.b.forward,edges[e.next].a.forward)<-.25f;
    };
    constexpr float setback=5.2f;
    // At most half the space between neighbouring fillets is available.
    const auto available=[&](int i,bool forward) {
        float total=0;
        while(total<2*setback) {
            const auto& e=edges[i];
            total+=e.length();
            i=forward ? e.next : e.prev;
            if(i<0) return std::min(setback,total*.9f);
            if(turn(forward ? edges[i].prev : i)) break;
        }
        return std::min(setback,.48f*total);
    };
    const auto trim=[&](int i,bool forward,float distance) {
        for(;;) {
            auto& e=edges[i];
            bays[e.bay].cut[e.side]=true;
            const float length=e.length();
            const int next=forward ? e.next : e.prev;
            const float f=std::min(1.f,distance/length);
            if(forward) e.begin=f;
            else e.end=1-f;
            if(distance<=length || next<0) return e.a.blend(e.b,forward ? f : 1-f);
            distance-=length;
            i=next;
        }
    };
    for(int i=0;i<int(edges.size());++i) if(turn(i)) {
        const auto& e=edges[i];
        const auto& f=edges[e.next];
        const size_t source=std::min(bays[e.bay].panel,bays[f.bay].panel);
        if(source>=solidCount) continue;
        const float reach=std::min(available(i,false),available(e.next,true));
        if(reach<.1f) continue;
        const auto a=trim(i,false,reach),b=trim(e.next,true,reach);
        const auto corner=Vector2Lerp(e.b.p,f.a.p,.5f);
        const float z=.5f*(e.b.z+f.a.z);
        // Cubic, tangent to both swept edges. On straight roads these
        // controls reduce to the quadratic with the corner as its pole.
        const auto c=Vector2Add(a.p,Vector2Scale(a.forward,2*reach/3));
        const auto d=Vector2Subtract(b.p,Vector2Scale(b.forward,2*reach/3));
        // A triangular apron supports the outside wheels under the flare.
        // Its radial cross-sections share a common inner vertex.
        const auto radial=[&](Ring r) {
            const auto outer=r.offset(-inset);
            const float length=std::max(.01f,Vector2Distance(corner,outer));
            return Ring{Vector2Lerp(corner,outer,.5f),normal(direction(corner,outer)),
                        .5f*(z+r.z),.5f*length,0,(z-r.z)/length};
        };
        auto prev=a;
        const int steps=std::max(8,int(std::ceil(reach*2.5f)));
        for(int j=1;j<=steps;++j) {
            const float t=float(j)/steps;
            auto r=a.blend(b,t);
            if(j<steps) {
                const auto cd=Vector2Lerp(c,d,t);
                const auto left=Vector2Lerp(Vector2Lerp(a.p,c,t),cd,t);
                const auto right=Vector2Lerp(cd,Vector2Lerp(d,b.p,t),t);
                r.p=Vector2Lerp(left,right,t);
                r.forward=direction(left,right);
                r.z=std::lerp(std::lerp(a.z,z,t),std::lerp(z,b.z,t),t);
            }
            guard(Strip{prev,r},source);
            if(bays[e.bay].panel<solidCount && bays[f.bay].panel<solidCount)
                deck(Strip{radial(prev),radial(r)},source);
            prev=r;
        }
    }
    for(const auto& edge:edges) if(edge.end>edge.begin && bays[edge.bay].panel<solidCount)
        guard(Strip{edge.a.blend(edge.b,edge.begin),edge.a.blend(edge.b,edge.end)},bays[edge.bay].panel);
}
} // namespace bridge_layout

} // namespace SimulatorSandbox
