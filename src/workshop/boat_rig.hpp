#pragma once
#include "car/winch.hpp"

namespace workshop {
// Positions are local metres at the deck, and world metres once cast.
// The stern roller is offset to port to clear the swivelling long-tail.
struct BoatRig {
    using Vec3=Winch::Vec3;
    static constexpr Vec3 roller{-2.12f,.44f,.67f};
    static constexpr std::array<Vec3,6> eyes{{
        {2.32f,0,.75f},{-2.06f,-.35f,.56f},
        {1.17f,.78f,.66f},{-.99f,.87f,.60f},
        {1.17f,-.78f,.66f},{-.99f,-.87f,.60f}
    }};
    static constexpr float anchorLength=30, throwRange=8;
    static constexpr float anchorKg=8,rodeDensity=.14f,hookDensity=.09f;
    Winch winch;
    float chargeAh=65;
    void motor(float dt,int input) {
        const int cmd=winch.command(input);
        // Independent 12 V service battery, not the magneto ignition.
        const float volts=11.8f+.9f*(chargeAh/65);
        const float amps=cmd && chargeAh>0 ? std::max(0.f,(volts-winch.backEmf(cmd))/(Winch::armature+.013f)) : 0;
        chargeAh=std::max(0.f,chargeAh-amps*dt/3600);
        winch.wind(dt,cmd,amps);
    }

    struct Rope {
        enum class State { stowed, casting, hauling, holding, raising };
        State state=State::stowed;
        Winch line;
        Vec3 tip{},velocity{},goal{},eye{};
        float remaining=0,stop=0;
        bool deployed() const { return state!=State::stowed; }
        void stow() { *this={}; }
        void start(Winch::End from,Vec3 local,Vec3 destination,bool hook) {
            stow();
            state=State::casting;
            eye=local;
            tip=from.position;
            goal=destination;
            line.capacity=hook ? throwRange : anchorLength;
            line.density=hook ? hookDensity : rodeDensity;
            line.stiffnessLimit=hook ? 5000.f : 8000.f;
            line.begin({Winch::Kind::post,0,goal},tip,tip);
            if(hook) {
                remaining=.35f+length(goal-tip)*.065f;
                velocity=(goal-tip)*(1/remaining);
                velocity.z+=4.905f*remaining;
            } else {
                velocity=from.velocity;
                velocity.z-=.5f;
            }
        }
        // An 8 kg steel anchor pays out freely until the flukes land.
        // Set the brake once, rather than continuously paying out with drift.
        Vec3 step(float dt,Winch::End from,bool hook,Vec3 current) {
            if(!deployed()) return {};
            if(state==State::casting) {
                if(hook) {
                    const float t=std::min(dt,remaining);
                    tip+=velocity*t;
                    tip.z-=4.905f*t*t;
                    velocity.z-=9.81f*t;
                    remaining-=t;
                } else {
                    const Vec3 slip=velocity-current;
                    velocity.z-=9.81f*(1-1000.f/7850)*dt;
                    velocity-=slip*(std::min(.9f,10*length(slip)*dt/anchorKg));
                    tip+=velocity*dt;
                }
                const bool landed=hook ? remaining<=0 : tip.z<=goal.z;
                if(landed) {
                    if(hook) tip=goal;
                    else tip.z=goal.z;
                    velocity={};
                }
                const float span=length(tip-from.position);
                line.paid=std::clamp(span+(hook?.25f:.6f),Winch::minimum,line.capacity);
                if(span>line.capacity) {
                    // Missed the post or ran out of rode in deep water.
                    state=State::raising;
                } else if(landed) {
                    state=State::hauling;
                    stop=hook ? std::min(span,1.25f) : std::min(line.capacity,span+.055f);
                }
            } else if(state==State::hauling) {
                const float speed=hook ? .68f : 1.35f;
                if(line.tension<1300) line.paid=std::max(stop,line.paid-speed*dt);
                if(line.paid<=stop) state=State::holding;
            }
            if(state==State::raising) {
                const auto delta=from.position-tip;
                if(length(delta)<.15f) { stow(); return {}; }
                velocity=normalize(delta)*2.f+from.velocity;
                tip+=velocity*dt;
                line.paid=std::clamp(length(delta)+.1f,Winch::minimum,line.capacity);
            }
            if(!hook) line.floor.fill(goal.z-.12f-line.origin.z);
            auto force=line.advance(dt,from,{tip,velocity}).source;
            if(!hook && state==State::raising)
                force+=normalize(tip-from.position)*(anchorKg*9.81f*(1-1000.f/7850));
            if(!line.connected()) stow();
            return force;
        }
    } anchor,mooring;

    float sternKg() const { return (winch.capacity-winch.paid)*winch.density; }
    float lockerKg() const {
        return (anchor.deployed() ? 0.f : anchorKg)+(anchorLength-anchor.line.paid)*rodeDensity+
               (throwRange-mooring.line.paid)*hookDensity;
    }
    void translate(Vec3 delta) {
        winch.translate(delta);
        for(auto* rope:{&anchor,&mooring}) if(rope->deployed()) {
            rope->line.translate(delta);
            rope->tip+=delta;
            rope->goal+=delta;
        }
    }
};
}
