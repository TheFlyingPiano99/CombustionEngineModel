#pragma once
#include "render/road_plan.hpp"

namespace SimulatorSandbox {

namespace roads {
// The ramp owns the vertical separation. A road passing across its
// footprint must never become part of the ramp's vertical profile.
struct RampSurvey {
    struct Street { Vector2 a,b; float half; };
    std::unordered_multimap<uint64_t,Street> streets;
    using Grid=railway::Network;
    void add(Vector2 a,Vector2 b,float half) {
        const auto lo=Vector2Min(a,b),hi=Vector2Max(a,b);
        for(int y=Grid::cell(lo.y);y<=Grid::cell(hi.y);++y)
            for(int x=Grid::cell(lo.x);x<=Grid::cell(hi.x);++x)
                streets.emplace(Grid::key(x,y),Street{a,b,half});
    }
    template<class Stations>
    std::vector<bool> fit(Stations& route,float width,float girder,bool valley,auto height,auto extend) const {
        auto ramp=route;
        std::vector<bool> open(ramp.size());
        for(size_t i=1;i<ramp.size();++i) {
            const auto a=ramp[i-1].p,b=ramp[i].p,d=railway::direction(a,b);
            const auto lo=Vector2Min(a,b),hi=Vector2Max(a,b);
            const float length=Vector2Distance(a,b);
            for(int y=Grid::cell(lo.y-.5f);y<=Grid::cell(hi.y+.5f);++y)
                for(int x=Grid::cell(lo.x-.5f);x<=Grid::cell(hi.x+.5f);++x) {
                    auto [it,stop]=streets.equal_range(Grid::key(x,y));
                    for(;it!=stop;++it) {
                        const auto& road=it->second;
                        const auto u=railway::direction(road.a,road.b);
                        const float sin=bridge_layout::cross(d,u);
                        if(std::abs(sin)<.35f) continue;
                        const auto r=Vector2Subtract(road.a,a);
                        const float t=bridge_layout::cross(r,u)/sin;
                        const float v=bridge_layout::cross(r,d)/sin;
                        if(t<-.05f || t>length+.05f || v<-.3f || v>Vector2Distance(road.a,road.b)+.3f) continue;
                        const auto p=Vector2Add(a,Vector2Scale(d,t));
                        // One terminating branch is a T, not an underpass.
                        if(v<.4f || v>Vector2Distance(road.a,road.b)-.4f) {
                            bool through=false;
                            const auto out=v<.4f ? u : Vector2Negate(u);
                            for(int j=Grid::cell(p.y-1);j<=Grid::cell(p.y+1);++j)
                                for(int k=Grid::cell(p.x-1);k<=Grid::cell(p.x+1);++k) {
                                    auto [s,end]=streets.equal_range(Grid::key(k,j));
                                    for(;s!=end;++s) for(auto q:{s->second.a,s->second.b}) {
                                        const auto dir=railway::direction(p,q);
                                        const auto opposite=Vector2Distance(q,s->second.a)<.01f ? s->second.b : s->second.a;
                                        if(Vector2Distance(p,opposite)<.8f && railway::dot(out,dir)<-.8f) through=true;
                                    }
                                }
                            if(!through) continue;
                        }
                        const float centre=ramp[i-1].run+t;
                        const float half=(road.half+1+.5f*width*std::abs(railway::dot(d,u)))/std::abs(sin);
                        float ground=height(p);
                        for(float side:{-1.f,1.f})
                            ground=std::max(ground,height(Vector2Add(p,Vector2Scale(u,side*.5f*width))));
                        for(size_t k=0;k<ramp.size();++k) {
                            if(std::abs(ramp[k].run-centre)>half+6) continue;
                            open[k]=true;
                            ramp[k].z=std::max(ramp[k].z,ground+3.4f+girder);
                        }
                    }
                }
        }
        // A raised crossing near a toe needs additional *bridge* bays,
        // never a grade wave through the surrounding street network.
        const auto descend=[&](bool reverse) {
            if(reverse) std::ranges::reverse(ramp);
            for(size_t i=1;i<ramp.size();++i) {
                auto& s=ramp[i];
                s.z=std::max(s.z,ramp[i-1].z-.115f*Vector2Distance(s.p,ramp[i-1].p));
            }
            if(reverse) std::ranges::reverse(ramp);
        };
        for(auto& s:ramp) s.z=std::max(s.z,s.ground+.055f);
        descend(true);
        descend(false);
        for(bool reverse:{false,true}) {
            if(reverse && !valley) continue;
            if(reverse) { std::ranges::reverse(ramp); std::reverse(open.begin(),open.end()); }
            for(int k=0;k<60 && ramp.back().z>ramp.back().ground+.075f;++k) {
                const auto last=ramp.back();
                const auto q=extend(last.p,railway::direction(ramp[ramp.size()-2].p,last.p));
                if(!q) break;
                const float run=Vector2Distance(last.p,*q),ground=height(*q);
                ramp.push_back({*q,std::max(ground+.055f,last.z-.11f*run),ground,last.run+(reverse ? -run : run),ground});
                open.push_back(false);
            }
            if(reverse) { std::ranges::reverse(ramp); std::reverse(open.begin(),open.end()); }
        }
        // A clearance proposal is all-or-nothing. Don't publish its extra
        // bays or lift the connecting street if the trace ran out of road.
        // The river end is fixed; a valley has to land at both ends.
        const auto raised=[](const auto& s){return s.z>s.ground+.075f;};
        const bool missesDeck=ramp[1].z>route.front().z+gradeLimit*Vector2Distance(ramp[0].p,ramp[1].p);
        if(std::ranges::any_of(open,[](bool v){return v;}) &&
           (raised(ramp.back()) || (valley ? raised(ramp.front()) : missesDeck)))
            return std::vector<bool>(route.size());
        if(!valley) ramp.front().z=route.front().z;
        route.swap(ramp);
        return open;
    }

    // Fit the trimmed valley span between the wearing courses, not the
    // lower terrain shoulders. The road must clear the full section and
    // can only descend at the grade limit from the next crest on each side.
    static void levelSpan(auto& ramp,float width,auto height,auto advance) {
        const auto support=[&](const auto& end,const auto& inside) {
            auto p=end.p,d=railway::direction(inside.p,p);
            float z=end.z,run=0;
            // Same 120 m horizon as the valley detector, at road mesh pitch.
            for(int i=0;i<=60;++i) {
                const auto side=Vector2Scale(railway::left(d),.5f*width);
                for(float f:{-1.f,-.5f,0.f,.5f,1.f})
                    z=std::max(z,height(Vector2Add(p,Vector2Scale(side,f)))+lift-gradeLimit*run);
                if(i==60) break;
                const auto q=advance(p,d);
                if(!q) break;
                run+=Vector2Distance(p,*q);
                d=railway::direction(p,*q);
                p=*q;
            }
            return z;
        };
        const float a=support(ramp.front(),ramp[1]),b=support(ramp.back(),ramp[ramp.size()-2]);
        const float length=ramp.back().run-ramp.front().run;
        const float left=std::max(a,b-gradeLimit*length),right=std::max(b,a-gradeLimit*length);
        for(auto& s:ramp) {
            const float t=(s.run-ramp.front().run)/length;
            s.z=std::max(s.z,std::lerp(left,right,t));
        }
    }
};
} // namespace roads

} // namespace SimulatorSandbox
