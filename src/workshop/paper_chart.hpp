#pragma once

#include "ui/primitives.hpp"
#include <algorithm>
#include <array>
#include <cmath>

namespace SimulatorSandbox {

namespace workshop {

// A concertina-folded, 100 g/m² touring map. Positions in metres in the
// inspection camera's basis: right, up, towards the reader.
class PaperChart {
public:
    static constexpr int panels=6, cols=panels*4, rows=15;
    static constexpr float width=.64f, height=.40f;
    static constexpr int index(int x,int y) { return y*(cols+1)+x; }
    static constexpr Vector2 uv(int i) {
        return {float(i%(cols+1))/cols,float(i/(cols+1))/rows};
    }

    PaperChart() { restShape(); position=previous=rest; }
    bool raised=false;
    bool visible() const { return raised || travel>0; }
    float lift() const { return ease(travel/.82f); }
    Vector3 point(int i) const { return position[i]; }

    // Same winding and diagonals for aerodynamic elements, picking and drawing.
    template<class F> static void triangles(F visit) {
        for(int y=0;y<rows;++y) for(int x=0;x<cols;++x) {
            const int a=index(x,y), b=index(x,y+1);
            visit(a,b,a+1);
            visit(a+1,b,b+1);
        }
    }

    void advance(float seconds,Vector3 wind) {
        if(!visible()) return;
        // Fixed steps keep stiffness and damping independent of presentation rate.
        remainder+=std::clamp(seconds,0.f,.1f);
        while(remainder>=dt) {
            remainder-=dt;
            travel=std::clamp(travel+(raised ? dt : -dt)/.94f,0.f,1.f);
            restShape();
            if(!visible()) {
                position=previous=rest;
                remainder=0;
                break;
            }
            integrate(wind);
        }
    }

private:
    static constexpr float dt=1.f/120, dx=width/cols, dy=height/rows;
    static constexpr int count=(cols+1)*(rows+1);
    using Grid=std::array<Vector3,count>;
    Grid position{},previous{},rest{};
    float travel=0, remainder=0, gust=0;
    static float ease(float v) {
        v=std::clamp(v,0.f,1.f);
        return v*v*(3-2*v);
    }
    static bool held(int i) {
        return i==index(1,rows-2) || i==index(cols-1,rows-2);
    }

    // The hands pull apart at the lower corners. Actuate the rest angles
    // of the five scored hinges, not the positions of the free nodes.
    void restShape() {
        for(int y=0;y<=rows;++y) {
            const float v=float(y)/rows;
            const float open=ease((travel-.17f-.075f*(1-v))/.71f);
            const float angle=std::lerp(1.235f,.085f+.026f*std::cos(v*5),open);
            const float c=std::cos(angle), s=std::sin(angle);
            for(int x=0;x<=cols;++x) {
                const float u=float(x)/cols;
                const float fold=2.f-std::abs(float(x%8)-4.f);
                const float curl=.008f*std::sin(7*u+3*v)+.004f*std::cos(10*v-2*u);
                rest[index(x,y)]={(u-.5f)*width*c,(.5f-v)*height,
                    fold*dx*s+open*(curl+.021f*(v-.5f))};
            }
        }
    }

    void integrate(Vector3 wind) {
        Grid loads{};
        // Blade elements: integrate normal pressure and skin drag using
        // each moving triangle's area and relative flow. Split its load
        // between its three nodes. Limit gust pressure on a hand-held sheet.
        const float speed=Vector3Length(wind);
        gust=std::fmod(gust+dt*(3.f+.9f*speed),2.f*PI);
        const float flutter=.12f*std::min(speed,10.f);
        triangles([&](int a,int b,int c) {
            const auto area2=Vector3CrossProduct(Vector3Subtract(position[b],position[a]),
                                                Vector3Subtract(position[c],position[a]));
            const float area=Vector3Length(area2)*.5f;
            if(area<1e-10f) return;
            const auto n=Vector3Scale(area2,.5f/area);
            auto flow=wind;
            flow.z+=flutter*std::sin(gust+position[a].x*11+position[a].y*6);
            for(int i:{a,b,c})
                flow=Vector3Subtract(flow,Vector3Scale(Vector3Subtract(position[i],previous[i]),1/(3*dt)));
            const float vn=Vector3DotProduct(n,flow);
            auto force=Vector3Add(Vector3Scale(n,1.15f*vn*std::abs(vn)),
                                  Vector3Scale(flow,.018f*Vector3Length(flow)));
            force=Vector3Scale(force,.5f*1.225f*area/3);
            for(int i:{a,b,c}) loads[i]=Vector3Add(loads[i],force);
        });
        const float stiffness=std::lerp(1800.f,540.f,ease(travel));
        for(int i=0;i<count;++i) {
            const auto p=position[i];
            const auto step=Vector3Scale(Vector3Subtract(p,previous[i]),.78f);
            previous[i]=p;
            if(held(i)) { position[i]=rest[i]; continue; }
            auto accel=Vector3Scale(loads[i],1/(.10f*dx*dy));
            const float magnitude=Vector3Length(accel);
            if(magnitude>24.f) accel=Vector3Scale(accel,24.f/magnitude);
            accel.y-=9.81f;
            accel=Vector3Add(accel,Vector3Scale(Vector3Subtract(rest[i],p),stiffness));
            position[i]=Vector3Add(p,Vector3Add(step,Vector3Scale(accel,dt*dt)));
        }
        // Position-based stretch, shear and bending constraints. Two-edge
        // chords span the creases and therefore change length while folding.
        const auto constrain=[&](int a,int b,float length,float strength) {
            const Vector3 d=Vector3Subtract(position[b],position[a]);
            const float dist=Vector3Length(d);
            if(dist<1e-7f) return;
            const float weight=held(a)||held(b) ? 1.f : .5f;
            const auto change=Vector3Scale(d,strength*weight*(1-length/dist));
            if(!held(a)) position[a]=Vector3Add(position[a],change);
            if(!held(b)) position[b]=Vector3Subtract(position[b],change);
        };
        const float diagonal=std::hypot(dx,dy);
        for(int pass=0;pass<4;++pass) for(int k=0;k<count;++k) {
            const int i=pass%2 ? count-1-k : k;
            const int x=i%(cols+1), y=i/(cols+1), below=i+cols+1;
            if(x<cols) constrain(i,i+1,dx,1);
            if(y<rows) constrain(i,below,dy,1);
            if(x<cols && y<rows) {
                constrain(i,below+1,diagonal,.64f);
                constrain(i+1,below,diagonal,.64f);
            }
            if(x+2<=cols) constrain(i,i+2,Vector3Distance(rest[i],rest[i+2]),.52f);
            if(y+2<=rows) constrain(i,below+cols+1,2*dy,.48f);
        }
    }
};
} // namespace workshop

} // namespace SimulatorSandbox
