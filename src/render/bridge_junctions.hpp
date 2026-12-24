#pragma once
#include "world/map_tile.hpp"
#include <raymath.h>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <unordered_map>
#include <vector>

namespace bridge_layout {
inline constexpr float turnClearance=1.5f; // metres each side for a truck turning onto the arm

struct Panel {
    float width;
    bool rail;
    float girder;
    bool truss;
    Vector2 a,b;
    float za,zb;
    int number;
    float extendA=0,extendB=0;
    struct Gap { float side,begin,end; };
    std::vector<Gap> gaps{};
    float apron=0;
    bool stone=false;

    // Distances along the side, not fractions of a long curved span.
    // Keep the opposite rail intact and union overlapping openings.
    void guard(float side,float length,auto emit) const {
        float from=0;
        for(const auto& gap:gaps) if(gap.side==side) {
            if(gap.begin>from) emit(from,gap.begin);
            from=std::max(from,gap.end);
        }
        if(from<length) emit(from,length);
    }
};

inline Vector2 direction(Vector2 a,Vector2 b) {
    return Vector2Normalize(Vector2Subtract(b,a));
}
inline Vector2 normal(Vector2 v) { return {-v.y,v.x}; }
inline float miter(float width,Vector2 a,Vector2 b) {
    const float dot=std::clamp(Vector2DotProduct(a,b),0.f,1.f);
    return .5f*width*std::sqrt((1-dot)/(1+dot));
}

// Clip the actual guard line to a rectangle in local coordinates.
// The opening can straddle panel boundaries and bends.
inline void cutGuard(Panel& panel,float side,Vector2 origin,Vector2 out,float begin,float end,float halfWidth) {
    const auto axis=direction(panel.a,panel.b);
    const auto across=normal(axis);
    const auto delta=Vector2Add(Vector2Subtract(panel.a,origin),Vector2Scale(across,side*(panel.width*.5f-.24f)));
    float lo=0,hi=Vector2Distance(panel.a,panel.b);
    const auto clip=[&](Vector2 n,float lower,float upper) {
        const float u=Vector2DotProduct(delta,n),v=Vector2DotProduct(axis,n);
        if(std::abs(v)<.0001f) return u>=lower && u<=upper;
        const float a=(lower-u)/v,b=(upper-u)/v;
        lo=std::max(lo,std::min(a,b));
        hi=std::min(hi,std::max(a,b));
        return lo<hi;
    };
    if(clip(out,begin,end) && clip(normal(out),-halfWidth,halfWidth))
        panel.gaps.push_back({side,lo,hi});
}

struct Station { Vector2 p; float run,ground,low; };

// Trace outwards from a source node. Don't open the host railing until
// the entire route is known, including dry ground under both shoulders.
inline bool connect(std::vector<Panel>& panels,Vector2 start,Vector2 out,float width,
                    float deck,float throat,auto& advance,auto& height,auto& wet,auto& pier) {
    constexpr float preferred=.055f,limit=.118f;
    const auto water=wet(start);
    if(!water) return false;
    float bank=*water ? 0.f : -1.f;
    std::vector<Station> path{{start,0,height(start),0}};
    auto p=start,d=out;
    float run=0,flat=0;
    size_t landing=0;
    // A bend ends a station, even if it is shorter than the 6 m stride.
    for(int probe=0;probe<200 && run<900;++probe) {
        const auto q=advance(p,d,false);
        if(!q) break;
        const auto middle=wet(Vector2Lerp(p,*q,.5f)),end=wet(*q);
        if(!middle || !end) break;
        d=direction(p,*q);
        run+=Vector2Distance(p,*q);
        p=*q;
        const float ground=height(p);
        if(*middle || *end) {
            // Stay level over the channel. A branch may need its own
            // span before there is room on land to descend.
            if(landing || ground>deck-.5f) break;
            bank=run;
            landing=0;
        }
        const auto shoulder=Vector2Scale(normal(d),.5f*width);
        float low=ground;
        for(float f:{-.5f,-.25f,.25f,.5f})
            low=std::min(low,height(Vector2Add(p,Vector2Scale(normal(d),width*f))));
        path.push_back({p,run,ground,low});
        flat=std::max(throat,bank);
        if(run<=flat || *end || *middle) continue;
        const float fall=std::max(0.f,deck-low+.04f);
        if(fall>limit*(run-flat) || wet(Vector2Add(p,shoulder))!=false ||
           wet(Vector2Subtract(p,shoulder))!=false) continue;
        landing=path.size()-1;
        if(fall<=preferred*(run-flat-std::min(24.f,.4f*(run-flat)))) break;
    }
    if(!landing) return false;
    path.resize(landing+1);
    // Integrate an eased grade, shortening only the easements when the
    // mapped approach ends early. Never spend the water span as run-out.
    const float length=path.back().run-flat;
    const float drop=std::max(0.f,deck-path.back().low+.04f);
    const float ease=std::clamp(length-drop/limit,0.f,std::min(24.f,.4f*length));
    const auto top=[&](float t) {
        if(t<=flat) return deck;
        const float x=t-flat,u=std::min(x,length-x);
        const float fall=drop/(length-ease)*(u<ease ? .5f*u*u/ease : u-.5f*ease);
        return deck-(x<length*.5f ? fall : drop-fall);
    };
    const auto join=[&](size_t i) {
        if(!i || i+1==path.size()) return 0.f;
        return miter(width,direction(path[i-1].p,path[i].p),direction(path[i].p,path[i+1].p));
    };
    float lastPier=0;
    const float girder=std::lerp(.46f,1.6f,std::clamp((bank-15)/85,0.f,1.f));
    for(size_t i=1;i<path.size();++i) {
        const auto &a=path[i-1],&b=path[i];
        const float z=top(b.run);
        const bool overWater=b.run<=bank;
        Panel panel{width,false,girder,overWater && bank>=60 && a.run>=throat,
                    a.p,b.p,top(a.run),z,int(i),join(i-1),join(i)};
        if(a.run<throat) {
            // Support the swept wheel paths all the way to the cut ends
            // of the host guards, even on the outside of a bend.
            panel.apron=turnClearance;
            for(float side:{-1.f,1.f}) panel.gaps.push_back({side,0,throat-a.run});
        }
        panels.push_back(std::move(panel));
        const bool shore=b.run==bank;
        if(b.run>throat && z-b.ground>girder+.3f &&
           (shore || (overWater ? b.run-lastPier>=150 && std::abs(b.run-bank*.5f)>78
                                : b.run-lastPier>=36))) {
            pier(b.p,direction(a.p,b.p),width,b.ground,z,girder);
            lastPier=b.run;
        }
    }
    return true;
}

// The sparse source junctions are reusable across terrain rebuilds. Index
// only generated road panels, never roads below an overpass or rail decks.
inline void joinRoads(std::vector<Panel>& panels,const world::MapWindow& maps,const world::LocalFrame& frame,
                      auto& advance,auto& height,auto& wet,auto pier) {
    // Panels are <=10 m long. Query just the bins that could contain
    // their midpoint, not every nearby road for each node of a city.
    const auto bin=[](float x){ return int(std::floor(x/32)); };
    const auto key=[](int x,int y){ return (std::uint64_t(unsigned(x))<<32) | unsigned(y); };
    std::unordered_multimap<std::uint64_t,size_t> index;
    float widest=0;
    for(size_t i=0;i<panels.size();++i) if(!panels[i].rail) {
        widest=std::max(widest,panels[i].width);
        const auto p=Vector2Lerp(panels[i].a,panels[i].b,.5f);
        index.emplace(key(bin(p.x),bin(p.y)),i);
    }
    if(index.empty()) return;
    const auto nearby=[&](Vector2 p,float radius,auto visit) {
        for(int x=bin(p.x-radius);x<=bin(p.x+radius);++x)
            for(int y=bin(p.y-radius);y<=bin(p.y+radius);++y) {
                auto [it,end]=index.equal_range(key(x,y));
                for(;it!=end;++it) visit(panels[it->second]);
            }
    };
    // Some divided bridges also carry mapped service lanes. Their
    // separate guards must not run through the main carriageway and
    // block the turn. Clip only the part inside a wider parallel deck.
    for(auto& lane:panels) if(!lane.rail && lane.width<widest && lane.za==lane.zb) {
        const auto dir=direction(lane.a,lane.b);
        nearby(Vector2Lerp(lane.a,lane.b,.5f),24,[&](const Panel& host) {
            if(host.width<=lane.width || std::abs(host.za-lane.za)>.25f || host.za!=host.zb) return;
            const auto axis=direction(host.a,host.b);
            if(std::abs(Vector2DotProduct(axis,dir))<.9f) return;
            for(float side:{-1.f,1.f})
                cutGuard(lane,side,host.a,axis,-host.extendA,Vector2Distance(host.a,host.b)+host.extendB,
                         .5f*host.width);
        });
    }
    std::vector<std::pair<Vector2,Vector2>> accepted;
    for(const auto& tile:maps) {
        if(!tile || tile->roadJunctions.empty()) continue;
        const auto local=[&](world::MapTile::Point p) {
            const auto v=frame.toLocal(world::tileCoordinate(tile->key,p.x/world::MapTile::side,p.y/world::MapTile::side));
            return Vector2{float(v.east_m),float(v.north_m)};
        };
        for(const auto& site:tile->roadJunctions) {
            const auto c=site.centre;
            const auto p=local(c);
            float best=1.f,deck=0,throat=0;
            Vector2 out{},along{};
            nearby(p,6,[&](const Panel& part) {
                const auto ab=Vector2Subtract(part.b,part.a);
                const float t=std::clamp(Vector2DotProduct(Vector2Subtract(p,part.a),ab)/Vector2LengthSqr(ab),0.f,1.f);
                const float gap=Vector2Distance(p,Vector2Lerp(part.a,part.b,t));
                if(gap>=best) return;
                if(!Vector2LengthSqr(out)) {
                    out=direction(p,local({c.x+site.out.x,c.y+site.out.y}));
                    along=direction(p,local({c.x+site.along.x,c.y+site.along.y}));
                }
                const auto axis=Vector2Normalize(ab);
                const float sine=std::abs(Vector2DotProduct(normal(axis),out));
                if(std::abs(Vector2DotProduct(axis,along))<.9f || sine<.55f) return;
                best=gap;
                deck=std::lerp(part.za,part.zb,t);
                throat=(.5f*part.width+turnClearance+.5f*site.width*std::abs(Vector2DotProduct(axis,out)))/sine;
            });
            if(!throat || deck<height(p)-.1f) continue;
            // Buffered MVT seams and split ways can report the same arm.
            if(std::ranges::any_of(accepted,[&](const auto& a) {
                return Vector2DistanceSqr(a.first,p)<1 && Vector2DotProduct(a.second,out)>.96f;
            })) continue;
            const float width=site.width+1.2f;
            if(!connect(panels,p,out,width,deck,throat,advance,height,wet,pier)) continue;
            accepted.emplace_back(p,out);
            nearby(p,throat+16,[&](Panel& part) {
                const auto axis=direction(part.a,part.b);
                const float sine=Vector2DotProduct(out,normal(axis));
                if(std::abs(sine)<.5f || std::abs(.5f*(part.za+part.zb)-deck)>1.8f) return;
                cutGuard(part,sine>0 ? 1.f : -1.f,p,out,0,throat+1,.5f*width+turnClearance);
            });
        }
    }
    for(auto& panel:panels) if(panel.gaps.size()>1)
        std::ranges::sort(panel.gaps,{},&Panel::Gap::begin);
}
} // namespace bridge_layout
