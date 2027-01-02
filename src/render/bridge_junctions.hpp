#pragma once
#include "world/map_tile.hpp"
#include "render/bridge_surface.hpp"
#include "common/geometry.hpp"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <unordered_map>
#include <vector>

namespace SimulatorSandbox {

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
    bool stone=false;
    bool arm=false;
    float bankA=0,bankB=0;
    bool landingA=false,landingB=false;
};

struct Station { Vector2 p; float run,ground,low; };

// Trace outwards from a source node. Don't open the host railing until
// the entire route is known, including dry ground under both shoulders.
inline bool connect(std::vector<Panel>& panels,Vector2 start,Vector2 out,float width,
                    float deck,float throat,Vector2 hostGrade,auto& advance,auto& height,auto& wet,auto& pier,bool meshRoad) {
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
    // On a sloping host the two sides of the opening aren't at the
    // same elevation. Carry its tangent plane through the mouth, then
    // ease out the crossfall. Keep the centre just under the host to
    // avoid a second coincident asphalt surface in the overlap.
    const auto weight=[&](float t) {
        const float u=std::clamp((t-throat)/std::min(16.f,path.back().run-throat),0.f,1.f);
        return (1-u)*(1-u)*(1+2*u);
    };
    float lastZ=deck-.018f;
    float lastBank=std::clamp(Vector2DotProduct(hostGrade,normal(out)),-.096f,.096f);
    float lastPier=0;
    const float girder=std::lerp(.46f,1.6f,std::clamp((bank-15)/85,0.f,1.f));
    for(size_t i=1;i<path.size();++i) {
        const auto &a=path[i-1],&b=path[i];
        const float w=weight(b.run);
        const float bias=.018f*std::max(0.f,1-b.run/throat);
        const float fit=top(b.run)+w*Vector2DotProduct(Vector2Subtract(b.p,start),hostGrade)-bias;
        // Reserve enough descent for the remaining route to the toe.
        const float step=.119f*(b.run-a.run),remaining=.119f*(path.back().run-b.run);
        const float z=std::clamp(std::clamp(fit,deck-drop-remaining,deck-drop+remaining),lastZ-step,lastZ+step);
        const float crossfall=w*std::clamp(Vector2DotProduct(hostGrade,normal(direction(a.p,b.p))),-.096f,.096f);
        // As on a through ramp, hand off while the whole deck is still
        // exposed. The street solver owns the remaining dry descent.
        if(meshRoad && a.run>flat && b.run>bank && z<=b.ground+.36f && lastZ>a.ground+.14f) break;
        const bool overWater=b.run<=bank;
        panels.push_back({width,false,girder,overWater && bank>=60 && a.run>=throat,
                          a.p,b.p,lastZ,z,int(i),false,true,lastBank,crossfall});
        lastZ=z;
        lastBank=crossfall;
        const bool shore=b.run==bank;
        if(b.run>throat && z-b.ground>girder+.3f &&
           (shore || (overWater ? b.run-lastPier>=150 && std::abs(b.run-bank*.5f)>78
                                : b.run-lastPier>=36))) {
            pier(b.p,direction(a.p,b.p),width,b.ground,z,girder);
            lastPier=b.run;
        }
    }
    // The other end is on the host deck, not an invitation to lift
    // another street underneath the turn.
    panels.back().landingB=true;
    return true;
}

// The sparse source junctions are reusable across terrain rebuilds. Index
// only generated road panels, never roads below an overpass or rail decks.
inline std::vector<Panel> joinRoads(std::vector<Panel>& panels,const world::MapWindow& maps,const world::LocalFrame& frame,
                      auto& advance,auto& height,auto& wet,auto pier,auto meshRoad) {
    // Panels are <=10 m long. Query just the bins that could contain
    // their midpoint, not every nearby road for each node of a city.
    const auto bin=[](float x){ return int(std::floor(x/32)); };
    const auto key=[](int x,int y){ return (std::uint64_t(unsigned(x))<<32) | unsigned(y); };
    std::unordered_multimap<std::uint64_t,size_t> index;
    for(size_t i=0;i<panels.size();++i) if(!panels[i].rail) {
        const auto p=Vector2Lerp(panels[i].a,panels[i].b,.5f);
        index.emplace(key(bin(p.x),bin(p.y)),i);
    }
    if(index.empty()) return {};
    std::vector<Panel> groundTurns;
    const auto nearby=[&](Vector2 p,float radius,auto visit) {
        for(int x=bin(p.x-radius);x<=bin(p.x+radius);++x)
            for(int y=bin(p.y-radius);y<=bin(p.y+radius);++y) {
                auto [it,end]=index.equal_range(key(x,y));
                for(;it!=end;++it) visit(panels[it->second]);
            }
    };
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
            const float width=site.width+1.2f;
            float best=.5f*width+turnClearance,deck=0,throat=0;
            Vector2 out{},along{},hostGrade{};
            nearby(p,6+best,[&](const Panel& part) {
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
                if(std::abs(Vector2DotProduct(axis,along))<.9f || sine<.55f ||
                   std::abs(cross(axis,Vector2Subtract(p,part.a)))>1.f) return;
                best=gap;
                deck=std::lerp(part.za,part.zb,t);
                hostGrade=Vector2Scale(axis,(part.zb-part.za)/Vector2Length(ab));
                throat=(.5f*part.width+turnClearance+.5f*site.width*std::abs(Vector2DotProduct(axis,out)))/sine;
            });
            if(!throat || deck<height(p)-.3f) continue;
            // Low, dry turns belong to the shared road apron. Adding a
            // second bank ramp or a radial deck fan here draws a spurious
            // curb across the mouth and obscures the through markings.
            if(meshRoad(p) && wet(p)==false && deck-height(p)<.85f) continue;
            // Buffered MVT seams and split ways can report the same arm.
            if(std::ranges::any_of(accepted,[&](const auto& a) {
                return Vector2DistanceSqr(a.first,p)<1 && Vector2DotProduct(a.second,out)>.96f;
            })) continue;
            if(best<1 && deck>=height(p)-.1f &&
               connect(panels,p,out,width,deck,throat,hostGrade,advance,height,wet,pier,meshRoad(p))) {
                accepted.emplace_back(p,out);
                continue;
            }
            // A junction just beyond a buried toe can still intersect
            // the last guard. Use its mapped, dry mouth as a cut only:
            // no extra bridge or collider across the at-grade street.
            if(std::abs(deck-height(p))>.3f || wet(p)!=false) continue;
            const auto shoulder=Vector2Scale(normal(out),.5f*width);
            const auto q=Vector2Add(p,Vector2Scale(out,throat+4));
            if(wet(q)!=false || wet(Vector2Lerp(p,q,.5f))!=false ||
               wet(Vector2Add(q,shoulder))!=false || wet(Vector2Subtract(q,shoulder))!=false ||
               std::abs(height(q)-deck)>.12f*(throat+4)) continue;
            groundTurns.push_back({width,false,0,false,p,q,deck,height(q),0,false,true});
            accepted.emplace_back(p,out);
        }
    }
    return groundTurns;
}
} // namespace bridge_layout

} // namespace SimulatorSandbox
