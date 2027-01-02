#pragma once
#include "car/equipment_layout.hpp"
#include "car/winch.hpp"
#include "mechanics/vehicle_mass.hpp"

namespace SimulatorSandbox {

// The recovery winch owns the translated wire integrator. Here the end
// remains connected to a block even with the throat latch open.
struct Crane {
    using Vec3=rig::Vec3;
    using Axes=std::array<int,4>;
    static constexpr float rest=.16f, clearance=.38f, blockMass=12;
    static constexpr float resistance=.076f;
    // Effective SI torque and back-EMF constants at the geared outputs.
    static constexpr std::array<float,4> reduction{32,92,18,16};
    static constexpr std::array<float,4> inertia{740,2350,370,310};
    std::array<size_t,4> devices{};
    std::array<float,4> speed{},amps{};
    Axes drive{};
    float slew=0,elevation=rest,extension=0,payout=clearance;
    bool operating=false,secured=true,overload=false,limited=false,broken=false;
    bool needsNeutral=false,unstable=false,obstructed=false;
    Winch rope;
    Winch::End hook{},fitting{};
    Winch::Anchor target{};
    Vec3 reaction{},impulse{},tipRate{};
    float ground=0,obstacle=-1e6f,swivel=0;
    bool attached() const { return target.kind!=Winch::Kind::none; }
    float freeLength() const {return payout-extension;}
    auto turn() const {return linearalgebra::rotateZ(3.14159265f+slew);}
    Vec3 axis() const {return turn()*Vec3{std::cos(elevation),0,std::sin(elevation)};}
    Vec3 jibEnd() const {return rig::spindle+rig::heel+axis()*(rig::nested+extension);}
    // The free span leaves the outboard tangent of the head sheave.
    Vec3 tip() const {
        return jibEnd()+turn()*Vec3{rig::sheave-rig::guideHeight*std::sin(elevation),
                                     0,rig::guideHeight*std::cos(elevation)};
    }
    bool aligned() const {
        return !attached() && extension<.02f && elevation<rest+.024f &&
            std::abs(slew)<.04f && (broken || freeLength()<clearance+.08f);
    }
    void reset() {
        auto connections=devices;
        *this={};
        devices=connections;
    }
    void release() {target={}; impulse={};}
    void translate(Vec3 delta) {
        hook.position+=delta;
        rope.translate(delta);
        if(target.kind==Winch::Kind::tree || target.kind==Winch::Kind::post) target.point+=delta;
    }
    void deploy(Winch::End head) {
        secured=false;
        if(broken) return;
        hook={head.position-Vec3{0,0,freeLength()+rig::block},head.velocity};
        rope.begin({Winch::Kind::block},head.position,hook.position+Vec3{0,0,rig::block});
        rope.density=.14f;
        rope.stiffnessLimit=40000;
        rope.dampingFactor=4;
        rope.failure=6300;
        rope.paid=freeLength();
    }
    vehicle_mass::Parts mass() const {
        vehicle_mass::Parts p;
        vehicle_mass::box(p,151,rig::spindle+Vec3{0,0,.19f},{2.1f,1,.38f});
        vehicle_mass::box(p,182,rig::spindle+turn()*Vec3{-.55f,0,.54f},{.66f,.91f,.65f});
        vehicle_mass::box(p,91,rig::spindle+rig::heel+axis()*1.14f,{1,1,1});
        vehicle_mass::box(p,58,jibEnd()-axis()*1.19f,{1,1,1});
        vehicle_mass::box(p,(14-freeLength())*.14f,rig::spindle+turn()*rig::drum,{.3f,.4f,.3f});
        if(secured) vehicle_mass::box(p,blockMass,tip()-Vec3{0,0,rig::block+clearance},{.11f,.11f,.25f});
        return p;
    }
    // Reject only travel into an obstruction. The hook can always be
    // raised, or slewed back along its approach. Coordinates are truck-local.
    Axes clearPath(Axes cmd,Vec3 local,bool hitched) const {
        const bool crate=target.kind==Winch::Kind::crate;
        const float radius=crate?.43f:.09f;
        const float bottom=local.z-(crate?target.point.z+.30f:.065f);
        auto clearance=[&](Vec3 p) {
            float gap=1e6f;
            auto box=[&](float aft,float front,float width,float height) {
                if(bottom<height+.055f)
                    gap=std::min(gap,std::max({aft-p.x,p.x-front,std::abs(p.y)-width})-radius);
            };
            box(-.36f,2.25f,1.05f,2.55f);
            box(-3.38f,-.36f,1.02f,1.15f);
            if(hitched) box(-4.62f,-3.38f,.56f,.70f);
            return gap;
        };
        auto gap=clearance(local);
        auto entering=[&](Vec3 p){auto next=clearance(p);return next<0 && next<gap;};
        if(cmd[0] && entering(rig::spindle+linearalgebra::rotateZ(.04f*cmd[0])*(local-rig::spindle))) cmd[0]=0;
        if(cmd[2] && entering(local+axis()*(.13f*cmd[2]))) cmd[2]=0;
        if(gap<0) {
            if(cmd[1]<0) cmd[1]=0;
            if(cmd[3]>0) cmd[3]=0;
        }
        return cmd;
    }
    void contacts(auto& circuit,Axes cmd) {
        limited=obstructed;
        overload=rope.tension>1400 || rope.tension*(extension+rig::nested)*std::cos(elevation)>5600;
        if(needsNeutral && cmd==Axes{}) needsNeutral=false;
        if(!operating || secured || needsNeutral) cmd={};
        for(int i=0;i<4;i++) {
            int sign=cmd[i];
            if((unstable && (i==0 || (i==2 && sign>0) || (i==3 && sign<0))) ||
               (overload && ((i==3 && sign<0) || (i==2 && sign>0) || (i==1 && sign>0))) ||
               (broken && i==3) ||
               (freeLength()<=clearance+.002f && ((i==3 && sign<0) || (i==2 && sign>0 && cmd[3]<=0))) ||
               (i==0 && std::abs(slew)>=1.56f && slew*sign>0) ||
               (i==1 && ((sign<0 && elevation<=rest) || (sign>0 && elevation>=1.24f))) ||
               (i==2 && ((sign<0 && extension<=0) || (sign>0 && extension>=rig::stroke))) ||
               (i==3 && sign>0 && payout>=13)) sign=0;
            limited|=cmd[i]!=sign;
            drive[i]=sign;
            circuit.setAccessoryMotor(devices[i],resistance,std::max(0.f,speed[i]*sign*reduction[i]),sign!=0);
        }
    }
    void move(float dt,auto& circuit,float volts=12.f) {
        if(volts<2.f && drive!=Axes{}) {
            needsNeutral=true;
            contacts(circuit,drive);
        }
        if(secured) return;
        const auto old=tip();
        const float reach=rig::nested+extension;
        const float torque=(91*1.14f*9.81f+58*(reach-1.19f)*9.81f+rope.tension*reach)*std::cos(elevation);
        const std::array<float,4> resistanceLoad{45,drive[1]>0?torque:85,
            drive[2]>0?rope.tension+570*std::sin(elevation):65,drive[3]<0?rope.tension:48};
        for(int i=0;i<4;i++) {
            int sign=drive[i];
            amps[i]=sign?circuit.motorDraw(devices[i]):0;
            const float force=.81f*reduction[i]*amps[i]-resistanceLoad[i];
            speed[i]=sign*std::clamp(speed[i]*sign+dt*force/inertia[i],0.f,12.f/reduction[i]);
        }
        slew=std::clamp(slew+dt*speed[0],-1.56f,1.56f);
        elevation=std::clamp(elevation+dt*speed[1],rest,1.24f);
        payout=std::clamp(payout+dt*speed[3],clearance+extension,13.f);
        extension=std::clamp(extension+dt*speed[2],0.f,std::min(rig::stroke,payout-clearance));
        tipRate=(tip()-old)*(1/dt);
        if(!attached()) swivel+=speed[0]*dt;
    }
    // The loaded shackle resists rocking and swivel. Keep the point
    // impulse eccentric so a side bar can still turn the cargo over.
    void applyEye(auto& body,Vec3 local,Vec3 j,float dt) const {
        body.push(body.motion.q*local,j);
        body.motion.w=body.motion.w*std::exp(-2.8f*dt);
        if(local.z>.3f && !body.grounded) {
            // Light torsion from the reeving and the bail resists spin
            // relative to the hook heading at pickup.
            auto forward=body.motion.q*Vec3{1,0,0};
            auto angle=std::remainder(swivel-std::atan2(forward.y,forward.x),6.2831853f);
            body.motion.w.z+=dt*(5*angle-1.6f*body.motion.w.z);
        }
    }
    void swing(float dt,Winch::End head) {
        reaction={};
        if(secured) return;
        rope.paid=freeLength();
        rope.direction=1;
        rope.rate=speed[2]-speed[3];
        auto pull=rope.advance(dt,head,{hook.position+Vec3{0,0,rig::block},hook.velocity});
        if(!rope.connected()) {broken=true;release();}
        reaction=pull.source;
        Vec3 force=pull.other-Vec3{0,0,blockMass*9.81f}-hook.velocity*26;
        if(attached()) {
            const auto constraint=(hook.position-fitting.position)*18000+(hook.velocity-fitting.velocity)*460;
            force-=constraint;
            impulse+=constraint*dt;
            fitting.position+=fitting.velocity*dt;
        }
        hook.velocity+=force*(dt/blockMass);
        hook.position+=hook.velocity*dt;
        const float support=std::max(ground,obstacle)+.065f;
        if(hook.position.z<support) {
            hook.position.z=support;
            hook.velocity.z=std::max(0.f,hook.velocity.z);
            hook.velocity=hook.velocity*std::exp(-12*dt);
        }
    }
};

} // namespace SimulatorSandbox
