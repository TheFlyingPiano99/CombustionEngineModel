#pragma once
#include "common/geometry.hpp"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

namespace SimulatorSandbox {

namespace workshop {

// A packet represents a small cluster of droplets. Positions and speeds
// are in the water solver's horizontal frame, in metres and m/s.
struct SplashDrop {
    Vector3 position,velocity;
    float radius,energy,age=0,level=0;
};

struct SplashEmitter {
    std::vector<SplashDrop> pending;
    float remainder=0;
    uint32_t seed=0x9e3779b9;
    float random() {
        seed=1664525u*seed+1013904223u;
        return float(seed>>8)/16777216.f;
    }

    // Only the portion of a moving solid cutting the free surface can
    // throw spray. Integrate over contact width and time, not frame count.
    void eject(float dt,Vector3 surface,Vector2 jet,float impact,float width) {
        const float excess=std::clamp(impact-1.15f,0.f,9.f);
        if(excess<=0 || width<=0) return;
        remainder+=dt*width*excess*65.f;
        const int count=int(remainder);
        remainder-=count;
        for(int i=0;i<count && pending.size()<128;++i) {
            const float kick=std::sqrt(excess);
            const float scatter=kick*(.35f+random());
            const float az=2*PI*random(),carry=.4f+.65f*random();
            Vector3 velocity{carry*jet.x+scatter*std::cos(az),carry*jet.y+scatter*std::sin(az),
                             (.62f+1.65f*random())*kick};
            pending.push_back({surface,velocity,.009f+.018f*random(),.2f+.8f*excess/9});
        }
    }
};

// World-space particles outlive their emitters and never follow a vehicle
// onto the bank. The splash is visual/acoustic only: the water solver
// has already received the corresponding momentum and volume flux.
struct SplashCloud {
    std::vector<SplashDrop> drops;
    void collect(SplashEmitter& source,Vector3 offset={}) {
        for(auto drop:source.pending) {
            if(drops.size()>=512) break;
            drop.position=Vector3Add(drop.position,offset);
            drop.level=drop.position.z;
            drop.position.z+=.02f;
            drops.push_back(drop);
        }
        source.pending.clear();
    }
    struct Impact { Vector3 offset{}; float strength=0; };
    Impact sound(Vector3 eye) const {
        // Fresh spray produces a sharp attack, then a short wash as it
        // falls back. Weight the source position toward nearby impacts.
        Vector3 position{};
        float total=0,energy=0;
        for(const auto& d:drops) {
            const auto delta=Vector3Subtract(d.position,eye);
            const float distance2=Vector3LengthSqr(delta);
            if(distance2>75*75) continue;
            const float fade=std::max(0.f,1-d.age/.32f);
            const float hit=d.energy*fade*fade;
            const float weight=hit/(4+distance2);
            position=Vector3Add(position,Vector3Scale(delta,weight));
            total+=weight;
            energy+=hit;
        }
        if(total<=0) return {};
        return {Vector3Scale(position,1/total),std::sqrt(energy/(energy+7))};
    }
    void advance(float dt) {
        if(!(dt>0)) return;
        std::erase_if(drops,[&](SplashDrop& d) {
            d.age+=dt;
            if(d.age>1.3f) return true;
            const float drag=.014f/d.radius;
            const float travel=-std::expm1(-drag*dt)/drag;
            const Vector3 terminal{0,0,-9.81f/drag};
            const auto dv=Vector3Subtract(d.velocity,terminal);
            d.position=Vector3Add(d.position,Vector3Add(Vector3Scale(terminal,dt),Vector3Scale(dv,travel)));
            d.velocity=Vector3Subtract(d.velocity,Vector3Scale(dv,drag*travel));
            return d.position.z<=d.level;
        });
    }
};
}

} // namespace SimulatorSandbox
