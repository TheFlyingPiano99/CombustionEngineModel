#pragma once
#include "ui/primitives.hpp"
#include <algorithm>
#include <array>
#include <cmath>

namespace SimulatorSandbox {

namespace workshop {

// A double-sided leaf. Local x is distance from the binding, y points up,
// z points at the reader. Both stacks meet at z=0 in the gutter.
class Book {
public:
    static constexpr float width=.224f, height=.288f;
    static constexpr int cols=18, rows=12;
    static constexpr int index(int x,int y) { return x+y*(cols+1); }
    static Vector3 surface(float u,float v) {
        return {width*u,height*(.5f-v),-.010f*u+.006f*std::sin(PI*u)};
    }
    int spread=0, next=0, destination=0;
    bool raised=false;
    bool visible() const { return raised || travel>0; }
    bool turning() const { return spread!=next; }
    float lift() const { return ease(travel/.72f); }
    float opening() const { return ease(hinge); }
    Vector3 point(int x,int y) const { return pos[index(x,y)]; }

    void reset(int page) {
        spread=destination=next=page;
        time=0;
    }
    void go(int page) {
        destination=page;
        // A long trip flips bundles, not thousands of single leaves.
        stride=std::max(1,(std::abs(destination-next)+5)/6);
    }
    void advance(float seconds,bool waitForInk=false) {
        if(!visible()) return;
        remainder+=std::clamp(seconds,0.f,.1f);
        while(remainder>=dt) {
            remainder-=dt;
            travel=std::clamp(travel+(raised ? dt : -dt)/.86f,0.f,1.f);
            if(!raised || (travel>.23f && !waitForInk))
                hinge=std::clamp(hinge+(raised ? dt : -dt)/.65f,0.f,1.f);
            if(!raised) { reset(spread); continue; }
            if(hinge<1) continue;
            if(!turning() && destination!=spread) {
                next=spread+std::clamp(destination-spread,-stride,stride);
                duration=std::abs(destination-spread)>1 ? .235f : .58f;
                time=0;
                for(int y=0;y<=rows;++y) for(int x=0;x<=cols;++x)
                    previous[index(x,y)]=pos[index(x,y)]=guide(x,y,0);
            }
            if(turning()) {
                time+=dt;
                if(time>=duration) spread=next;
                else integrate(time/duration);
            }
        }
    }

private:
    static constexpr float dt=1.f/120, dx=width/cols, dy=height/rows;
    static constexpr int count=(cols+1)*(rows+1);
    using Grid=std::array<Vector3,count>;
    Grid pos{},previous{};
    float travel=0,hinge=0,time=0,remainder=0,duration=0;
    int stride=1;

    static float ease(float t) {
        t=std::clamp(t,0.f,1.f);
        return t*t*(3-2*t);
    }
    static bool pinned(int i) {
        return i%(cols+1)==0 || i==index(cols,rows-2);
    }
    Vector3 guide(int x,int y,float t) const {
        const float u=float(x)/cols,v=float(y)/rows;
        const float arc=std::sin(PI*ease(t));
        // Turn from the bottom corner. The top edge trails the hand.
        const float a=PI*ease(t)+arc*(.32f*(v-.58f)+.42f*(u-.5f));
        auto p=surface(u,v);
        p.x*=(next>spread ? 1.f : -1.f)*std::cos(a);
        p.z+=width*u*std::sin(a)+.0003f*u;
        return p;
    }
    void integrate(float t) {
        // Damped Verlet sheet with a pinned spine and one moving grip.
        // Weak shape memory models paper stiffness; settle onto the stack.
        const float settle=ease((t-.79f)/.21f);
        // Transport both samples by the bulk hinge motion. Only deformation
        // contributes to Verlet velocity, even during fast multi-leaf turns.
        const float angle=(next>spread ? PI : -PI)*(ease(t)-ease(t-dt/duration));
        const float c=std::cos(angle),s=std::sin(angle);
        const auto rotate=[&](Vector3 p){return Vector3{c*p.x-s*p.z,p.y,s*p.x+c*p.z};};
        for(int y=0;y<=rows;++y) for(int x=0;x<=cols;++x) {
            const int i=index(x,y);
            const auto goal=guide(x,y,t),p=rotate(pos[i]);
            const auto velocity=Vector3Scale(Vector3Subtract(p,rotate(previous[i])),.90f);
            previous[i]=p;
            auto q=Vector3Add(p,velocity);
            q.z-=9.81f*dt*dt;
            pos[i]=pinned(i) ? goal : Vector3Lerp(q,goal,.09f+settle*.91f);
        }
        const auto constrain=[&](int a,int b,float rest,float k) {
            const auto delta=Vector3Subtract(pos[b],pos[a]);
            const float length=Vector3Length(delta);
            if(length<1.e-7f) return;
            const auto fix=Vector3Scale(delta,k*(1-rest/length)*(pinned(a)||pinned(b) ? 1.f : .5f));
            if(!pinned(a)) pos[a]=Vector3Add(pos[a],fix);
            if(!pinned(b)) pos[b]=Vector3Subtract(pos[b],fix);
        };
        const float diagonal=std::hypot(dx,dy);
        for(int pass=0;pass<5;++pass) for(int k=0;k<count;++k) {
            const int i=pass%2 ? count-k-1 : k;
            const int x=i%(cols+1),y=i/(cols+1),b=i+cols+1;
            if(x<cols) constrain(i,i+1,dx,1);
            if(y<rows) constrain(i,b,dy,1);
            if(x<cols && y<rows) {
                constrain(i,b+1,diagonal,.70f);
                constrain(i+1,b,diagonal,.70f);
            }
            if(x+2<=cols) constrain(i,i+2,2*dx,.38f);
            if(y+2<=rows) constrain(i,b+cols+1,2*dy,.38f);
            const float u=std::clamp(std::abs(pos[i].x)/width,0.f,1.f);
            pos[i].z=std::max(pos[i].z,surface(u,0).z+.00025f*u);
        }
    }
};
} // namespace workshop

} // namespace SimulatorSandbox
