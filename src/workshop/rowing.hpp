#pragma once
#include "workshop/launch_hull.hpp"

namespace SimulatorSandbox {

namespace workshop {
// A matched pair of sculls. All distances are measured from the rowlock,
// along the loom, in boat metres. The grip and blade are one rigid lever.
struct Rowing {
    static constexpr float grip=-.82f, shoulder=1.38f, tip=1.99f;
    static constexpr float drive=.84f, period=2.f, catchTime=.18f;
    struct Oar {
        Vector3 pin,axis,width,normal;
        Vector3 point(float length,float edge=0,float thickness=0) const {
            return Vector3Add(pin,Vector3Add(Vector3Scale(axis,length),
                Vector3Add(Vector3Scale(width,edge),Vector3Scale(normal,thickness))));
        }
    };
    static Vector3 lock(float side) {
        const auto rail=LaunchHull::station(-.56f);
        return {rail.x,side*(rail.width-.024f),rail.sheer+.09f};
    }

    float phase=0,withdraw=0;
    bool visible=false;
    void advance(float dt,float direction) {
        if(direction) {
            if(!visible) phase=direction>0 ? period-catchTime : drive+catchTime;
            visible=true;
            withdraw=std::max(0.f,withdraw-dt/.22f);
            phase+=dt*direction;
            if(phase>=period) phase-=period;
            if(phase<0) phase+=period;
        } else if(visible) {
            withdraw+=dt/.22f;
            if(withdraw>=1) *this={};
        }
    }

    Oar pose(float side,float steer) const {
        const auto ease=[](float x) {
            x=std::clamp(x,0.f,1.f);
            return x*x*(3-2*x);
        };
        // The immersed drive is shorter than the return. Tap out, feather
        // the blade flat, then square it again just before the catch.
        const float span=.54f*(1-.65f*std::max(0.f,side*steer));
        const float sweep=span*(phase<drive ? 1-2*ease(phase/drive) :
                               2*ease((phase-drive)/(period-drive))-1);
        const float air=std::max(phase-drive,0.f);
        const float clear=std::min(air,period-phase);
        const float lift=std::max(ease(clear/catchTime),ease(withdraw));
        const float dip=std::lerp(.445f,.165f,lift);
        const float feather=1.48f*std::max(ease((clear-.06f)/.22f),ease(withdraw));
        const float c=std::cos(sweep),s=std::sin(sweep);
        const Vector3 axis{s*std::cos(dip),side*c*std::cos(dip),-std::sin(dip)};
        const Vector3 face{c,-side*s,0};
        const auto upright=Vector3Scale(Vector3CrossProduct(face,axis),side);
        return {lock(side),axis,
            Vector3Add(Vector3Scale(upright,std::cos(feather)),Vector3Scale(face,std::sin(feather))),
            Vector3Subtract(Vector3Scale(face,std::cos(feather)),Vector3Scale(upright,std::sin(feather)))};
    }
};
}

} // namespace SimulatorSandbox
