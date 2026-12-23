#pragma once
#include "common/linearalgebra.hpp"
#include "offroad/mud.hpp"

// Bias-ply casing. Local Y is the spin axis. The contact patch length
// grows with flattening, reducing pressure on the soil below the tread.
struct Tire {
    static constexpr float innerRadius_m=.255f, outerRadius_m=.48f, outerWidth_m=.225f;
    static constexpr float staticCompression_m=.026f, maxCompression_m=.135f;
    static constexpr float loadedRadius_m=outerRadius_m-staticCompression_m;
    static constexpr float mass_kg=34, pressure_kPa=275, treadDepth_m=.022f;
    static constexpr float polar=.5f*mass_kg*(innerRadius_m*innerRadius_m+outerRadius_m*outerRadius_m);
    static constexpr float transverse=.5f*polar+mass_kg*outerWidth_m*outerWidth_m/12;
    linearalgebra::Mat3 inertiaTensor{{transverse,0,0,0,polar,0,0,0,transverse}};
    float mudDepth_m=0, sink=0, compression=staticCompression_m, normal=0, slip=0;
    float radius() const { return outerRadius_m-compression; }
    float mudMass() const {
        return 6.2831853f*outerRadius_m*outerWidth_m*mudDepth_m*Mud::density_kgpm3*.48f;
    }
    float support(float gap,float verticalSpeed) {
        compression=std::clamp(outerRadius_m-gap,0.f,maxCompression_m);
        const float k=pressure_kPa*1000*outerWidth_m*4.25f;
        // Beyond normal running deflection, dissipate energy progressively.
        // Limit rebound damping so deeper crush always gives more support,
        // even while the wheel is travelling uphill.
        const float casing=950000.f*std::max(0.f,compression-.085f);
        const float damping=1500*verticalSpeed+240000*std::max(0.f,compression-.04f)*std::min(1.f,verticalSpeed);
        normal=compression>0 ? std::clamp(k*compression+casing-damping,0.f,65000.f) : 0;
        return normal;
    }
    float area() const {
        return outerWidth_m*1.35f*std::sqrt(compression*(2*outerRadius_m-compression));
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
        const float target=g.paved ? 0.f : g.waterDepth>0 ? .045f*wet :
                               soil.compress(x,y,now,dt,wet,normal/std::max(.01f,patch),
                                                       slip,forwardX,forwardY);
        sink+=(target-sink)*std::min(1.f,dt*(12+speed*3));
        if(g.waterDepth>0) mudDepth_m*=std::max(0.f,1-dt*(1+speed));
        if(normal<=0) return {};
        const float pickup=g.paved || g.waterDepth>0 ? 0.f : wet*(.25f+std::min(1.f,slip))*(treadDepth_m-mudDepth_m);
        mudDepth_m=std::clamp(mudDepth_m+dt*(pickup-mudDepth_m*((g.paved?.45f:.035f)*speed+
                       .002f*omega*omega)),0.f,treadDepth_m);
        float grip=g.paved ? (.88f-.32f*wet)*normal :
            std::min(.75f*normal,(Mud::cohesion_Pa*patch+normal*std::tan(Mud::internalFrictionAngle_rad))
                                *(1.28f-.98f*wet));
        grip*=1-.36f*mudDepth_m/treadDepth_m;
        const float scale=std::max(1.6f,speed);
        const float shear=std::hypot(dv,.82f*vy);
        // Bound the impulse by that needed to spin the wheel to road speed.
        const float f=std::min((polar+1.3f)/(dt*radius()*radius()),
            grip*std::tanh(10*shear/scale)/std::max(.001f,shear)*(1-.13f*std::min(1.f,shear/scale)));
        const float depth=g.paved || g.waterDepth>0 ? 0.f:Mud::puddle(x,y,wet);
        const float drag=normal*(g.paved?.015f:.035f+.52f*std::max(0.f,sink)+.25f*depth)
                         +.5f*1000*.8f*outerWidth_m*depth*vx*vx;
        return {f*dv-drag*std::tanh(vx*3),-f*.82f*vy,-f*dv*radius()};
    }
};
