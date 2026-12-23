#pragma once
#include "common/linearalgebra.hpp"

// +X nose, +Y left, +Z up. Position is the wheelbase midpoint.
// Lumped dimensions in metres; only the engine has a measured-by-layout
// tensor. Sum parallel-axis terms about the sprung centre of mass.
struct CarBody {
    float mass_kg=0, cgX=0,cgZ=0;
    linearalgebra::Mat3 inertiaTensor{};
    float z=0, pitch=0, roll=0, vz=0, pitchRate=0, rollRate=0;
    void weigh(const auto& block,float engineX,float engineZ,float fuel) {
        using linearalgebra::Vec3;
        Vec3 moment{};
        mass_kg=cgX=cgZ=0;
        auto add=[&](float mass,float x,float z,Vec3 own) {
            mass_kg+=mass;
            cgX+=mass*x;
            cgZ+=mass*z;
            moment+=own+Vec3{z*z,x*x+z*z,x*x}*mass;
        };
        auto box=[&](float m,float x,float z,float l,float w,float h) {
            add(m,x,z,Vec3{w*w+h*h,l*l+h*h,l*l+w*w}*(m/12));
        };
        box(565,-.22f,.79f,5.6f,1.15f,.23f);   // frame, bumpers and crossmembers
        box(415,.39f,1.53f,1.55f,1.85f,1.76f); // cab, driver and equipment
        box(388,-1.75f,1.26f,2.7f,2.12f,.78f); // timber tray
        box(187,.34f,.72f,1.48f,.64f,.52f);    // gearbox and transfer case
        box(165,1.87f,1.1f,1.53f,1.88f,.84f); // nose, fenders and radiator
        box(fuel,-.65f,.73f,.48f,1.18f,.18f);
        const auto& c=block.centre_m;
        const auto& j=block.momentOfInertia_kgm2;
        const Vec3 offset={c[1]*c[1]+c[2]*c[2],c[0]*c[0]+c[2]*c[2],c[0]*c[0]+c[1]*c[1]};
        add(block.mass_kg,engineX+c[0],engineZ+c[2],Vec3{j[0],j[1],j[2]}-offset*block.mass_kg);
        cgX/=mass_kg;
        cgZ/=mass_kg;
        moment-=Vec3{cgZ*cgZ,cgX*cgX+cgZ*cgZ,cgX*cgX}*mass_kg;
        inertiaTensor.m={moment.x,0,0,0,moment.y,0,0,0,moment.z};
    }
};
