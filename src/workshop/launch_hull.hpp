#pragma once
#include "layout/layout_mass.hpp"
#include <raymath.h>

namespace workshop {
// Shared by the hull loft and the hydrostatic strips. x is forward, y port,
// z upward from the design waterline. Widths are half-beams at the rail.
struct LaunchHull {
    struct Station { float x, width, sheer; };
    static constexpr Station lines[]{{-2,.65f,.48f},{-1.6f,.80f,.48f},{-.9f,.89f,.46f},
        {0,.92f,.47f},{.8f,.86f,.52f},{1.4f,.70f,.59f},{1.92f,.44f,.67f},{2.4f,.036f,.78f}};
    static constexpr float keel=-.235f, chine=.02f, flare=.85f;
    static constexpr float transom=-2.04f, pivot=.57f;
    float mass{}, rollInertia{}, pitchInertia{}, yawInertia{};
    Vector3 cg{};

    // Estimate a timber launch, not a hollow box displacing its entire beam.
    // Use the layout's engine mass (already includes the shaft) and the
    // fitted blades. The separate longitudinal inertia of each panel is
    // retained when shifting all the moments back to the loaded centre.
    void weigh(const MassProperties<float>& engine, float shaft, float blades, float fuel) {
        MassProperties<float> m;
        constexpr float timber=540, planking=.016f;
        for (size_t i=1;i<std::size(lines);++i) {
            const auto a=lines[i-1], b=lines[i];
            const float dx=b.x-a.x, x=(a.x+b.x)*.5f, w=(a.width+b.width)*.5f;
            const float h=(a.sheer+b.sheer)*.5f;
            for (float side : {-1.f,1.f}) {
                const auto panel=[&](float y0,float z0,float y1,float z1,float thickness) {
                    const float dy=y1-y0,dz=z1-z0;
                    const float kg=timber*thickness*dx*std::hypot(dy,dz);
                    m.add(kg,{x,side*(y0+y1)*.5f,(z0+z1)*.5f},
                          {kg*(dy*dy+dz*dz)/12,kg*(dx*dx+dz*dz)/12,kg*(dy*dy+dx*dx)/12});
                };
                panel(0,keel,flare*w,chine,planking);
                panel(flare*w,chine,w,h,planking);
                panel(0,.15f,flare*w,.15f,.012f);
                m.add(5.f*dx,{x,side*.8f*w,.2f}); // frames and gunwales
            }
        }
        m.add(16,{-1.97f,0,.2f}); // transom and motor bracket
        for (float x : {-1.26f,-.15f,1.25f}) m.add(7,{x,0,.38f},{1.2f,.05f,1.2f});
        m.add(14,{.69f,0,1.6f},{4,4,6}); // canvas and supports
        m.add(26,{.65f,.12f,.34f}); // ice chest, tackle and anchor
        m.add(78,{-.65f,0,.72f},{7,8,4}); // seated operator
        const auto& c=engine.centre_m;
        // The motor's local +x points aft. Remove its origin offset before
        // applying the parallel-axis theorem again at the transom.
        auto own=engine.momentOfInertia_kgm2;
        for (int i=0;i<3;++i) {
            const float a=c[(i+1)%3], b=c[(i+2)%3];
            own[i]=std::max(0.f,own[i]-engine.mass_kg*(a*a+b*b));
        }
        m.add(engine.mass_kg,{transom-c[0],-c[1],pivot+c[2]},own);
        m.add(blades,{transom-shaft,0,pivot});
        m.add(fuel,{transom+.13f,0,pivot+.06f});
        mass=m.mass_kg;
        cg={m.centre_m[0],m.centre_m[1],m.centre_m[2]};
        rollInertia=m.momentOfInertia_kgm2[0]-mass*(cg.y*cg.y+cg.z*cg.z);
        pitchInertia=m.momentOfInertia_kgm2[1]-mass*(cg.x*cg.x+cg.z*cg.z);
        yawInertia=m.momentOfInertia_kgm2[2]-mass*(cg.x*cg.x+cg.y*cg.y);
    }
};
}
