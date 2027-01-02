#pragma once
#include "common/geometry.hpp"
#include <vector>
#include <cstdint>

namespace SimulatorSandbox::clouds {
struct Source {
    Vector3 origin{},velocity{},wind{};
    Vector3 colour{.97f,.98f,1};
    float heat=1,flow=1,moisture=1,lifetime=7,width=.22f;
};
struct Vertex {Vector3 position,normal,colour; float density;};
struct Surface {std::vector<Vertex> vertices;std::vector<uint32_t> indices;};

// World-space parcel history. Changing tessellation never resets the source.
class Cloud {
    struct Parcel {Vector3 p,v;float age,seed,flow;};
    std::vector<Parcel> parcels;
    float phase=0,age=0;
public:
    void clear() {parcels.clear();age=0;}
    template<class Transform> void rebase(Transform point) {
        for(auto& q:parcels) q.p=point(q.p);
    }
    size_t count() const {return parcels.size();}
    void advance(const Source& s,float dt,bool far) {
        const size_t limit=far?24:96;
        const float life=std::max(.1f,s.lifetime);
        if(parcels.size()>limit) {
            for(size_t i=0;i<limit;++i) parcels[i]=parcels[i*(parcels.size()-1)/(limit-1)];
            parcels.resize(limit);
        }
        for(auto& q:parcels) {
            q.age+=dt;
            const float heat=s.heat*std::exp(-.47f*q.age);
            Vector3 wind=s.wind;
            wind.z+=heat*3.4f;
            wind.x+=.45f*std::sin(q.seed+q.age*2);
            wind.y+=.58f*std::cos(q.seed*.7f+q.age);
            q.v=Vector3Lerp(q.v,wind,1-std::exp(-dt*2));
            q.p=Vector3Add(q.p,Vector3Scale(q.v,dt));
        }
        std::erase_if(parcels,[&](auto& q){return q.age>=life;});
        age+=dt;
        const float step=life/limit;
        if(s.flow>0 && (parcels.empty() || age>=step)) {
            age=std::fmod(age,step);
            phase=std::fmod(phase+.73f,1000.f);
            if(parcels.size()==limit) parcels.pop_back();
            parcels.insert(parcels.begin(),{s.origin,s.velocity,0,phase,s.flow});
        }
    }
    void mesh(const Source& source,bool far,Surface& out) const {
        out.vertices.clear();
        out.indices.clear();
        if(parcels.size()<2) return;
        const int sides=far?6:12;
        auto at=[&](size_t i) {return !i && source.flow>0?source.origin:parcels[i].p;};
        Vector3 u{0,1,0};
        for(size_t i=0;i<parcels.size();++i) {
            auto& q=parcels[i];
            auto axis=Vector3Subtract(at(std::min(i+1,parcels.size()-1)),at(i?i-1:0));
            if(Vector3LengthSqr(axis)<1e-10f) axis={0,0,1};
            axis=Vector3Normalize(axis);
            auto v=Vector3CrossProduct(axis,u);
            if(Vector3LengthSqr(v)<1e-6f)
                v=Vector3CrossProduct(axis,std::abs(axis.x)<.8f?Vector3{1,0,0}:Vector3{0,1,0});
            v=Vector3Normalize(v);
            u=Vector3CrossProduct(v,axis);
            const float t=std::clamp(q.age/std::max(.1f,source.lifetime),0.f,1.f);
            const float taper=std::min(1.f,(1-t)*4);
            const float width=source.width*(1+5*std::sqrt(t))*(.62f+q.flow)*taper;
            for(int j=0;j<sides;++j) {
                float a=2*PI*j/sides;
                auto n=Vector3Add(Vector3Scale(u,std::cos(a)),Vector3Scale(v,std::sin(a)));
                float r=width*(1+.14f*std::sin(3*a+q.seed)+.08f*std::cos(5*a+q.age));
                out.vertices.push_back({Vector3Add(at(i),Vector3Scale(n,r)),n,source.colour,
                                        taper*q.flow*(.5f+.5f*source.moisture)});
                if(i) {
                    const uint32_t a0=(i-1)*sides+j,a1=(i-1)*sides+(j+1)%sides;
                    uint32_t b0=a0+sides,b1=a1+sides;
                    out.indices.insert(out.indices.end(),{a0,a1,b1,a0,b1,b0});
                }
            }
        }
    }
};
}
