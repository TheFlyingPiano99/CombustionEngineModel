#pragma once
#include "common/linearalgebra.hpp"
#include "layout/layout_mass.hpp"

namespace SimulatorSandbox {

// Vehicle-local metres (+X forward, +Y left, +Z up). Reuse the engine
// layout accumulator: add() takes centroidal moments, but stores moments
// about the assembly origin. Only centre them when attaching or solving.
namespace vehicle_mass {
using linearalgebra::Vec3;
using linearalgebra::Mat3;
using Parts=MassProperties<float>;

inline Vec3 centre(const Parts& p) {
    return {p.centre_m[0],p.centre_m[1],p.centre_m[2]};
}

inline Vec3 inertia(const Parts& p) {
    const auto [x,y,z]=centre(p);
    const auto& j=p.momentOfInertia_kgm2;
    return Vec3{j[0],j[1],j[2]}-Vec3{y*y+z*z,x*x+z*z,x*x+y*y}*p.mass_kg;
}

// Common output for any vehicle, independent of how its solver represents
// position and rotation. No per-model CG or inertia tuning constants.
struct Balance {
    float mass_kg;
    Vec3 cg, inertia;
};
inline Balance balance(const Parts& parts) {
    return {parts.mass_kg,centre(parts),inertia(parts)};
}

// Rotate the diagonal centroidal inertia in the same approximation used
// by the rigid-body solvers. Translation is applied by Parts::add once.
inline void attach(Parts& parent,const Parts& child,Vec3 origin,Mat3 axes={}) {
    const auto c=origin+axes*centre(child);
    auto squared=axes;
    for(auto& v:squared.m) v*=v;
    const auto j=squared*inertia(child);
    parent.add(child.mass_kg,{c.x,c.y,c.z},{j.x,j.y,j.z});
}

// The engine's fixed layout explicitly excludes both pistons and rods.
// Average the slider-crank over one revolution at installation. The rod
// shank and hollow bearing eyes use the renderer's bore-scaled envelope;
// steel fill and journal clearances are estimates, not measured rod weights.
// This adds weight and inertia, not another set of engine shaking forces.
inline Parts engine(Parts block,const EngineLayout<float>& layout,float pistonKg) {
    constexpr int phases=16;
    constexpr float steel=float(layout_mass::steel_kg_m3)/phases;
    Parts moving;
    for(const auto& cylinder:layout.cylinders) {
        const float bore=cylinder.bore_m;
        const auto eye=[&](LayoutPoint<float> c,float radius,float hole,float halfWidth) {
            auto a=c,b=c;
            a[0]-=bore*halfWidth;
            b[0]+=bore*halfWidth;
            layout_mass::addRod(moving,steel*(1-hole*hole/(radius*radius)),a,b,radius*bore);
        };
        for(int i=0;i<phases;++i) {
            const float angle=2*std::numbers::pi_v<float>*i/phases;
            const auto pin=cylinder.point(cylinder.pistonPinDistance_m(angle));
            const auto crank=cylinder.crankPin(angle);
            moving.add(pistonKg/phases,pin);
            layout_mass::addRod(moving,steel,crank,pin,.075f*bore);
            eye(pin,.11f,.07f,.08f);
            if(cylinder.knuckleRadius_m>0) eye(crank,.10f,.06f,.14f);
            else eye(crank,.26f,.19f,.14f);
        }
    }
    block.add(moving);
    return block;
}

inline void box(Parts& parts,float kg,Vec3 c,Vec3 size) {
    const auto [x,y,z]=size;
    const float k=kg/12;
    parts.add(kg,{c.x,c.y,c.z},{k*(y*y+z*z),k*(x*x+z*z),k*(x*x+y*y)});
}

inline void panel(Parts& parts,float density,float thickness,Vec3 a,Vec3 b,Vec3 c) {
    const float kg=.5f*density*thickness*length(cross(b-a,c-a));
    const auto mid=(a+b+c)*(1.f/3);
    Vec3 d{};
    for(auto v:{a,b,c}) {
        const auto r=v-mid;
        d+=Vec3{r.x*r.x,r.y*r.y,r.z*r.z}*(kg/12);
    }
    parts.add(kg,{mid.x,mid.y,mid.z},{d.y+d.z,d.x+d.z,d.x+d.y});
}

// Static structure, outfit and drivetrain are integrated once at spawn.
// Combine small, changing loads with that snapshot, never the render LOD.
inline constexpr float operatorKg=78;
inline Parts crewed(Parts dry,Vec3 seat,bool occupied) {
    if(occupied) dry.add(operatorKg,{seat.x,seat.y,seat.z},{7,8,4});
    return dry;
}

struct Tank {
    Vec3 centre,size;
    // Upright rectangular tank, no slosh. The engine is authoritative for
    // mass and usable capacity; the liquid fills from the bottom up.
    void addFuel(Parts& parts,float kg,float capacity) const {
        if(!(kg>0)) return;
        const float h=size.z*(capacity>0 ? std::min(1.f,kg/capacity) : 1.f);
        box(parts,kg,{centre.x,centre.y,centre.z-.5f*(size.z-h)},{size.x,size.y,h});
    }
};
}

} // namespace SimulatorSandbox
