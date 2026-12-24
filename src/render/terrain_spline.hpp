#pragma once
#include "world/terrain_lod.hpp"
#include <algorithm>
#include <cmath>
#include <vector>

namespace terrain {
struct ElevationBlend {
    float start=0,goal=0,value=0,phase=1,delta=0;
    static float ease(float t) { return t*t*(3-2*t); }
    void target(float z,bool retain) {
        if(!retain) *this={z,z,z,1};
        else if(std::abs(goal-z)>.0001f)
            *this=std::abs(value-z)>.0001f ? ElevationBlend{value,z,value,0} : ElevationBlend{z,z,z,1};
    }
    bool advance(float seconds) {
        delta=0;
        if(phase>=1) return false;
        const float old=value;
        phase=std::min(1.f,phase+(seconds<0 ? 1.f : std::min(seconds,.05f)/2.f));
        value=std::lerp(start,goal,ease(phase));
        delta=value-old;
        return phase<1;
    }
};
// One knot per inner mesh vertex. Keep the lattice
// fixed in local metres rather than stretching it with Mercator tiles.
class Spline {
public:
    static constexpr int half=120;
    static constexpr float spacing_m=10.f, snap_m=240.f;
    // At most 120 m off centre on either axis. The first 1120 m are
    // entirely spline, with another 80 m to join the coarse triangles.
    static_assert(1000+snap_m/2 <= (half-8)*spacing_m);
    static_assert(half%8==0 && int(snap_m)%(8*int(spacing_m))==0);

    bool active() const { return !knots.empty(); }
    // Inside this radius sample() has zero contribution from the fallback.
    bool fullyCovers(float x,float y) const {
        return active() && std::max(std::abs(x),std::abs(y))<=extent-8;
    }
    bool moving() const { return pending; }
    void clear() { knots.clear(); pending=false; }

    // x,y identify the centre in whole knots. Carry overlapping knots,
    // including their clocks, through window shifts and unrelated arrivals.
    template<class Height>
    void retarget(int x,int y,Height height,bool realtime,int radius=half) {
        const int width=2*radius+1,oldWidth=2*extent+1;
        std::vector<Knot> next(width*width);
        pending=false;
        for(int j=0;j<width;++j) for(int i=0;i<width;++i) {
            const float goal=height(i-radius,j-radius);
            const int a=i-radius+x-originX+extent,b=j-radius+y-originY+extent;
            auto& k=next[j*width+i];
            if(realtime && active() && a>=0 && a<oldWidth && b>=0 && b<oldWidth) {
                k=knots[b*oldWidth+a];
                k.target(goal,true);
            } else k.target(goal,false);
            pending|=k.phase<1;
        }
        knots.swap(next);
        extent=radius;
        originX=x;
        originY=y;
    }

    bool advance(float seconds) {
        if(!pending || seconds==0) return false;
        // A slow frame must not consume the whole transition in one step.
        pending=false;
        for(auto& k:knots) pending|=k.advance(seconds);
        return true;
    }

    // At a lattice point the fourth cubic tap vanishes on both axes.
    // Keep sample()'s difference form, including its boundary blend.
    float atKnot(int x,int y,float fallback) const {
        const int edge=std::max(std::abs(x),std::abs(y));
        if(!active() || edge>=extent-2) return fallback;
        const int width=2*extent+1;
        const auto* p=&knots[(y+extent)*width+x+extent];
        const auto blend=[](float a,float b,float c){return b+((a-b)+(c-b))/6;};
        const auto row=[&](int i){return blend(p[i-1].value,p[i].value,p[i+1].value);};
        const float h=blend(row(-width),row(0),row(width));
        return edge<=extent-8 ? h : std::lerp(h,fallback,Knot::ease((edge-extent+8)/6.f));
    }

    // Coordinates in mesh cells relative to the centre. Cubic B-splines
    // are C2 and use positive weights: no overshoot beside banks or voids.
    float sample(float x,float y,float fallback,bool displacement=false,bool target=false) const {
        const float edge=std::max(std::abs(x),std::abs(y));
        if(!active() || edge>=extent-2) return fallback;
        x+=extent;
        y+=extent;
        const int width=2*extent+1;
        const int i=std::min(int(x),width-3),j=std::min(int(y),width-3);
        const auto row=[&](int dy) {
            const auto* p=&knots[(j+dy)*width+i];
            if(target) return cubic(p[-1].goal,p[0].goal,p[1].goal,p[2].goal,x-i);
            return displacement ? cubic(p[-1].delta,p[0].delta,p[1].delta,p[2].delta,x-i)
                                : cubic(p[-1].value,p[0].value,p[1].value,p[2].value,x-i);
        };
        const float height=cubic(row(-1),row(0),row(1),row(2),y-j);
        return std::lerp(height,fallback,Knot::ease(std::max(0.f,(edge-(extent-8))/6)));
    }
private:
    using Knot=ElevationBlend;
    std::vector<Knot> knots;
    int originX=0,originY=0,extent=half;
    bool pending=false;
    static float cubic(float a,float b,float c,float d,float t) {
        // Difference form preserves constant elevations exactly.
        const float s=1-t;
        return b+((a-b)*s*s*s+(c-b)*(4+s*s*(3*s-6))+(d-b)*t*t*t)/6;
    }
};

// A job is reused while the observer moves inside the same 240 m snap
// cell and 150 m altitude band. Measure from the nearest possible camera
// in that box as well as the actual eye so the 500 m core never lags it.
inline float coreDistance_m(float x,float y,float dz) {
    x=std::max(0.f,std::abs(x)-Spline::snap_m*.5f);
    y=std::max(0.f,std::abs(y)-Spline::snap_m*.5f);
    dz=std::max(0.f,std::abs(dz)-150.f);
    return std::sqrt(x*x+y*y+dz*dz);
}
}
