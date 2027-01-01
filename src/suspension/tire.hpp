#pragma once
#include "common/linearalgebra.hpp"
#include "offroad/mud.hpp"

namespace SimulatorSandbox {

// Bias-ply casing. Local Y is the spin axis. The contact patch length
// grows with flattening, reducing pressure on the soil below the tread.
struct Tire {
    static constexpr float innerRadius_m=.255f, outerRadius_m=.48f, outerWidth_m=.225f;
    static constexpr float staticCompression_m=.026f, maxCompression_m=.135f;
    static constexpr float loadedRadius_m=outerRadius_m-staticCompression_m;
    static constexpr float mass_kg=34, pressure_kPa=275, treadDepth_m=.022f;
    static constexpr float stiffness=pressure_kPa*1000*outerWidth_m*4.25f;
    static constexpr float ratedLoad=stiffness*staticCompression_m;
    static constexpr float polar=.5f*mass_kg*(innerRadius_m*innerRadius_m+outerRadius_m*outerRadius_m);
    static constexpr float transverse=.5f*polar+mass_kg*outerWidth_m*outerWidth_m/12;
    linearalgebra::Mat3 inertiaTensor{{transverse,0,0,0,polar,0,0,0,transverse}};
    float outer=outerRadius_m,width=outerWidth_m,rate=stiffness;
    float mudDepth_m=0, sink=0, compression=staticCompression_m, normal=0, slip=0;
    float radius() const { return outer-compression; }
    float mudMass() const {
        return 6.2831853f*outer*width*mudDepth_m*Mud::density_kgpm3*.48f;
    }
    float support(float gap,float verticalSpeed) {
        compression=std::clamp(outer-gap,0.f,maxCompression_m*outer/outerRadius_m);
        // Beyond normal running deflection, dissipate energy progressively.
        // Limit rebound damping so deeper crush always gives more support,
        // even while the wheel is travelling uphill.
        // A severely buckled sidewall loses most of the extra crush
        // energy on unloading. No effect during ordinary cornering.
        const float rebound=std::clamp(verticalSpeed*2,0.f,1.f);
        const float casing=950000.f*std::max(0.f,compression-.085f)*(1-.85f*rebound);
        const float damping=1500*verticalSpeed+240000*std::max(0.f,compression-.04f)*std::min(1.f,verticalSpeed);
        normal=compression>0 ? std::clamp(rate*compression+(casing-damping)*(rate/stiffness),0.f,65000.f) : 0;
        return normal;
    }
    float area() const {
        return width*1.35f*std::sqrt(compression*(2*outer-compression));
    }
    // Combined-slip brush with a friction circle, a small post-peak
    // decline on pavement, and cohesive shear + compaction drag in mud.
    linearalgebra::Vec3 contact(Mud& soil,Mud::Ground g,float x,float y,float now,float dt,
                                float vx,float vy,float omega,float forwardX,float forwardY) {
        float dv=omega*radius()-vx;
        slip=std::hypot(dv,vy);
        const float speed=std::abs(vx);
        const float wet=g.saturation;
        const float patch=area();
        // Gravel supports the casing without cohesive mud pickup. Blend
        // across the same shoreline apron that is painted on the terrain.
        const float gravel=g.waterDepth>0 ? 1.f : g.gravel;
        const float earth=g.paved ? 0.f : 1-gravel;
        const float target=earth>0 ? soil.compress(x,y,now,dt,wet*earth,normal/std::max(.01f,patch),
                                                  slip,forwardX,forwardY) : 0.f;
        sink+=(target-sink)*std::min(1.f,dt*(12+speed*3));
        if(g.waterDepth>0) mudDepth_m*=std::max(0.f,1-dt*(1+speed));
        if(normal<=0) return {};
        const float pickup=earth*wet*(.25f+std::min(1.f,slip))*(treadDepth_m-mudDepth_m);
        mudDepth_m=std::clamp(mudDepth_m+dt*(pickup-mudDepth_m*((g.paved?.45f:.035f)*speed+
                       .002f*omega*omega)),0.f,treadDepth_m);
        // Load transfer does not buy proportionally more cornering or
        // braking force. Keep nominal grip; estimate ~6% less friction
        // coefficient at twice the design load, on the same slip circle.
        const float overload=std::max(0.f,normal/ratedLoad-1);
        float grip=g.paved ? (.88f-.32f*wet)*normal/(1+.065f*overload) :
            std::min(.75f*normal,(Mud::cohesion_Pa*patch+normal*std::tan(Mud::internalFrictionAngle_rad))
                                *(1.28f-.98f*wet));
        grip=std::lerp(grip,(.65f-.16f*wet)*normal,gravel);
        grip*=1-.36f*mudDepth_m/treadDepth_m;
        const float scale=std::max(1.6f,speed);
        const float shear=std::hypot(dv,.82f*vy);
        // Bound the impulse by that needed to spin the wheel to road speed.
        const float f=std::min((inertiaTensor.m[4]*(1+1.3f/polar))/(dt*radius()*radius()),
            grip*std::tanh(10*shear/scale)/std::max(.001f,shear)*(1-.13f*std::min(1.f,shear/scale)));
        const float depth=earth*g.puddleDepth;
        const float drag=normal*(std::lerp(g.paved?.015f:.035f,.04f,gravel)+.52f*std::max(0.f,sink)*earth+.25f*depth)
                         +.5f*1000*.8f*width*depth*vx*vx;
        return {f*dv-drag*std::tanh(vx*3),-f*.82f*vy,-f*dv*radius()};
    }
};

} // namespace SimulatorSandbox
