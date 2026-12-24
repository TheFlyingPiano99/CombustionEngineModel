#pragma once
#include "common/linearalgebra.hpp"
#include <array>
#include <cstddef>

// All distances in metres, forces in N. The line lives in a frame translated
// to the fairlead at hookup, so the short links retain millimetre precision.
struct Winch {
    using Vec3=linearalgebra::Vec3;
    static constexpr Vec3 drum{-3.016f,0,.718f}, fairlead{-3.237f,0,.70f};
    static constexpr float limit=30, minimum=.6f, breakingLoad=47000, kgPerMeter=.38f;
    static constexpr float armature=.017f, gearing=84; // ohms, V per m/s at mean drum radius
    static constexpr int links=32;
    static constexpr std::array<Vec3,11> eyes{{
        {2.80f,0,.61f},{-3.22f,0,.51f},
        {2.64f,1.13f,.61f},{0,1.125f,.68f},{-2.67f,1.07f,.88f},
        {2.64f,-1.13f,.61f},{0,-1.125f,.68f},{-2.67f,-1.07f,.88f},
        {2.1f,0,.54f},{0,0,.48f},{-2.45f,0,.54f}
    }};
    enum class Kind { none, tree, truck, boat };
    struct Anchor {
        Kind kind=Kind::none;
        size_t id=0; // fleet slot for trucks; never retain a scene pointer
        Vec3 point{}; // body coordinates, or fixed world metres for a tree
    } target;
    struct End { Vec3 position,velocity; };
    struct Pull { Vec3 source,other; };
    size_t device=0;
    float paid=0,tension=0,current=0,rate=0;
    int direction=0;
    unsigned snaps=0;
    Vec3 origin{};
    std::array<Vec3,links+1> nodes{},previous{};
    std::array<float,links+1> floor{};
    float probeIn=0;
    Vec3 sampledStart{},sampledEnd{};
    bool connected() const { return target.kind!=Kind::none; }
    bool reaches(float d) const { return d>=minimum && d<=limit; }
    void disconnect() {
        target={};
        paid=tension=current=rate=0;
        direction=0;
    }
    bool attach(Anchor to,Vec3 from,Vec3 end) {
        const float distance=length(end-from);
        if(connected() || to.kind==Kind::none || !reaches(distance)) return false;
        target=to;
        paid=std::min(limit,distance+.08f);
        origin=from;
        for(int i=0;i<=links;++i) nodes[i]=previous[i]=(end-from)*(float(i)/links);
        floor.fill(-1e6f);
        probeIn=0;
        return true;
    }

    // The automatic brake holds with the switch open. Reflected armature
    // inertia smooths starting current. A load brake meters assisted payout.
    int command(int input) const {
        if(!connected()) return 0;
        return input>0 && paid>minimum ? 1 : input<0 && paid<limit ? -1 : 0;
    }
    float backEmf(int cmd) const { return direction==cmd ? rate*gearing : 0; }
    void wind(float dt,int cmd,float amps) {
        if(cmd!=direction) rate=0;
        direction=cmd;
        current=cmd ? amps : 0;
        if(!cmd || current<=0) { rate=0; return; }
        const float drive=.81f*gearing*current;
        const float resistance=830+(cmd>0 ? tension : .025f*tension);
        rate=std::max(0.f,rate+dt*(drive-resistance)/11500);
        paid=std::clamp(paid-dt*cmd*rate,minimum,limit);
    }

    // Shortest taut path in the vertical section between the two hooks.
    // The upper convex chain retains only load-bearing crests. A ground
    // contact may redirect tension, never pull down on the wire.
    struct Guide {
        std::array<Vec3,links+1> point{};
        float distance=0;
        Vec3 first,last;
    };
    Guide guide(Vec3 start,Vec3 end) const {
        Guide path;
        std::array<int,links+1> hull{};
        int top=0;
        path.point[0]=start;
        for(int i=1;i<=links;++i) {
            path.point[i]=lerp(start,end,float(i)/links);
            if(i<links) path.point[i].z=floor[i];
            while(top) {
                const int a=hull[top-1],b=hull[top];
                if((path.point[b].z-path.point[a].z)*(i-b)>
                   (path.point[i].z-path.point[b].z)*(b-a)) break;
                --top;
            }
            hull[++top]=i;
        }
        for(int i=1;i<=top;++i) {
            const int a=hull[i-1],b=hull[i];
            path.distance+=length(path.point[b]-path.point[a]);
            for(int j=a+1;j<b;++j) path.point[j]=lerp(path.point[a],path.point[b],float(j-a)/(b-a));
        }
        path.first=normalize(path.point[hull[1]]-start);
        path.last=normalize(path.point[hull[top-1]]-end);
        return path;
    }

    template<class Ground>
    void sampleGround(float dt,Vec3 from,Vec3 to,const Ground& ground) {
        const auto start=from-origin,end=to-origin;
        probeIn-=dt;
        if(probeIn>0 && length(start-sampledStart)<.35f && length(end-sampledEnd)<.35f) return;
        const bool initial=floor[1]==-1e6f;
        sampledStart=start;
        sampledEnd=end;
        probeIn=.25f;
        for(int i=1;i<links;++i) {
            const auto p=lerp(from,to,float(i)/links);
            const float h=ground(p.x,p.y).height-origin.z+.008f;
            if(std::isfinite(h)) floor[i]=h;
        }
        if(initial) {
            const auto path=guide(start,end);
            nodes=previous=path.point;
            paid=std::min(limit,std::max(paid,path.distance+.08f));
        }
    }

    // Gravity and bend memory for the slack wire. Alternate the constraint
    // sweep to avoid a preferred end. The axial mode is solved separately:
    // relying on iterative link stretch for recovery loads would turn a
    // long steel rope into a rubber band and make failure iteration-dependent.
    Pull advance(float dt,End a,End b) {
        if(!connected()) return {};
        const Vec3 start=a.position-origin,end=b.position-origin;
        const auto path=guide(start,end);
        const float distance=path.distance;
        const float extension=distance-paid;
        const float separating=direction*rate-dot(a.velocity,path.first)-dot(b.velocity,path.last);
        const float stiffness=3.2e6f/std::max(2.f,paid);
        const float damping=std::min(12000.f,14*std::sqrt(stiffness));
        tension=extension>0 ? std::max(0.f,extension*stiffness+separating*damping) : 0;
        if(tension>breakingLoad || !std::isfinite(distance)) {
            ++snaps;
            disconnect();
            return {};
        }
        const float weight=paid*kgPerMeter*9.81f;
        const Vec3 load{0,0,-.5f*weight};
        if(extension>=0) {
            previous=nodes;
            nodes=path.point;
            return {path.first*tension+load,path.last*tension+load};
        }
        const float link=paid/links;
        nodes.front()=start;
        nodes.back()=end;
        const auto old=nodes;
        for(int i=1;i<links;++i) {
            Vec3 v=(old[i]-previous[i])*std::exp(-1.6f*dt);
            if(old[i].z<=floor[i]+.001f) v=v*std::exp(-18*dt);
            nodes[i]+=v+Vec3{0,0,-9.81f*dt*dt};
            // Dampen short-wavelength kinks; let long arcs sag.
            const auto bend=[&](int j){return old[j-1]+old[j+1]-old[j]*2;};
            Vec3 flex=bend(i)*2;
            if(i>1) flex-=bend(i-1);
            if(i<links-1) flex-=bend(i+1);
            nodes[i]+=flex*.009f;
        }
        previous=old;
        float first=0,last=0;
        for(int pass=0;pass<12;++pass) for(int j=0;j<links;++j) {
            const int i=pass%2 ? links-1-j : j;
            auto& p=nodes[i];
            auto& q=nodes[i+1];
            const auto delta=q-p;
            const float d=length(delta);
            if(d<1e-6f) continue;
            const float error=(d-link)*(i==0 || i==links-1 ? 1.f : .5f);
            const auto correction=delta*(error/d);
            if(i) { p+=correction; p.z=std::max(p.z,floor[i]); }
            else first+=error;
            if(i<links-1) { q-=correction; q.z=std::max(q.z,floor[i+1]); }
            else last+=error;
        }
        // Collapse residual link error onto the supported profile at take-up.
        const float taut=std::clamp(1+extension/.035f,0.f,1.f);
        if(taut>0) for(int i=1;i<links;++i) nodes[i]=lerp(nodes[i],path.point[i],taut);
        const auto support=[&](float error,Vec3 tangent) {
            const float impulse=kgPerMeter*link*error/(dt*dt);
            return lerp(normalize(tangent)*std::clamp(impulse,0.f,6*weight),load,taut);
        };
        return {support(first,nodes[1]-start),support(last,nodes[links-1]-end)};
    }
};
