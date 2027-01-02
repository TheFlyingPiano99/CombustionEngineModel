#include "car/crane.hpp"
#include "car/trailer.hpp"
#include <source_location>
#include <stdexcept>
#include <iostream>

using namespace SimulatorSandbox;

using namespace delivery;
using namespace linearalgebra;

static void check(bool ok,std::source_location where=std::source_location::current()) {
    if(!ok) throw std::runtime_error("Equipment physics line "+std::to_string(where.line()));
}

// Fixed terminals for isolating the mechanism. delivery_trip drives the
// same contacts with the stock 12 V engine drawing and battery.
struct Bench {
    float volts=12;
    std::array<float,4> amps{};
    void setAccessoryMotor(size_t i,float r,float emf,bool closed) {
        amps[i]=closed?std::max(0.f,(volts-emf)/r):0.f;
    }
    float motorDraw(size_t i) const {return amps[i];}
};

static void transfer(float x,float y) {
    constexpr float dt=.002f;
    Flatbed b;
    b.id=trailerTag|1;
    b.place(rig::pintle-rig::eye,0);
    b.tractor=0;
    auto destination=b.frame().world({{x,y,rig::floor+.67f}}).p;
    const auto offset=destination-rig::spindle;
    const float radius=std::hypot(offset.x,offset.y);
    const float angle=std::atan2(-offset.y,-offset.x);
    Crane c;
    Bench bus;
    c.devices={0,1,2,3};
    c.operating=true;
    c.elevation=.5f;
    c.extension=(radius-rig::sheave+rig::guideHeight*std::sin(c.elevation))/std::cos(c.elevation)-rig::nested;
    c.slew=y<0?.85f:-.85f;
    const auto start=c.slew;
    const float zero=c.tip().z-rig::block+c.extension;
    c.payout=zero-.67f;
    check(c.extension>=0 && c.extension<=rig::stroke && c.payout<13);
    c.deploy({c.tip(),{}});
    Body crate;
    Vec3 eye{0,0,.37f};
    crate.motion.p=c.hook.position-eye;
    auto tick=[&](Crane::Axes cmd) {
        c.contacts(bus,cmd);
        auto arm=crate.motion.q*eye;
        c.fitting={crate.motion.p+arm,crate.motion.velocity(arm)};
        c.impulse={};
        c.swing(dt,{c.tip(),c.tipRate});
        c.move(dt,bus,bus.volts);
        if(c.attached()) c.applyEye(crate,eye,c.impulse,dt);
        Deck d{b.id,b.frame(),Flatbed::boards};
        crate.advance(dt,{0},std::span(&d,1));
        b.impulse(d.impulse,d.moment-cross(d.frame.q*Flatbed::cg,d.impulse));
        b.advance(dt,{rig::pintle,{}},0,true);
        check(!c.broken && !c.overload && b.tractor && length(b.anchor(rig::eye).position-rig::pintle)<.013f);
    };
    auto hold=[&](int n){for(int i=0;i<n;++i) tick({});};
    auto move=[&](int axis,float& value,float goal) {
        for(int i=0;i<8000 && std::abs(value-goal)>.002f;i++) {
            Crane::Axes cmd{};
            cmd[axis]=value>goal?-1:1;
            tick(cmd);
            if(axis==0) check(crate.motion.p.z>1.52f && !crate.support);
        }
        check(std::abs(value-goal)<.003f);
    };
    hold(250);
    for(bool unload:{false,true}) {
        check(length(crate.motion.p+crate.motion.q*eye-c.hook.position)<.2f);
        auto forward=crate.motion.q*Vec3{1,0,0};
        c.swivel=std::atan2(forward.y,forward.x);
        c.target={Winch::Kind::crate,99,eye};
        move(3,c.payout,zero-2.67f);
        hold(500);
        check(!crate.grounded && crate.support==0);
        const float brake=c.payout;
        bus.volts=0;
        for(int i=0;i<100;i++) tick({0,0,0,1});
        check(c.payout==brake);
        bus.volts=12;
        tick({0,0,0,1});
        check(c.payout==brake && c.needsNeutral);
        tick({});
        move(0,c.slew,unload?start:angle);
        hold(11000);
        move(3,c.payout,zero-(unload?.655f:1.535f));
        bus.volts=12;
        hold(750);
        check(crate.grounded && crate.support==(unload?0:b.id));
        c.release();
        hold(1800);
        if(!unload) {
            check(crate.support==b.id && std::hypot(crate.relative.p.x-x,crate.relative.p.y-y)<.12f);
            check(b.centre.z<.68f);
        } else check(crate.grounded && !crate.support && std::abs(crate.motion.p.z-.30f)<.015f);
    }
}

static void motorChecks() {
    Crane c;
    Bench bus;
    c.devices={0,1,2,3};
    c.operating=true;
    c.elevation=.5f;
    c.payout=4;
    c.extension=1;
    c.deploy({c.tip(),{}});
    auto tick=[&](Crane::Axes cmd) {
        c.contacts(bus,cmd);
        c.move(.002f,bus);
    };
    for(int dir:{1,-1}) {
        for(int i=0;i<4;i++) {
            Crane::Axes cmd{};
            cmd[i]=dir;
            tick(cmd);
            check(c.speed[i]*dir>0);
            for(int j=0;j<4;j++) check((c.amps[j]>0)==(i==j));
            tick({});
            check(c.speed[i]==0 && c.amps[i]==0);
        }
    }
    bus.volts=.5f;
    tick({0,1,0,0});
    check(c.amps[1]>0 && c.speed[1]==0);
    bus.volts=12;
    // Check both sides, the truck frame, the drawbar and the cab.
    for(float side:{-1.f,1.f}) {
        for(auto point:{Vec3{-2.7f,side*1.12f,.8f},Vec3{-4,side*.67f,.55f}}) {
            const int into=int(side);
            check(!c.clearPath({into,0,0,0},point,true)[0]);
            check(c.clearPath({-into,0,0,0},point,true)[0]==-into);
        }
    }
    check(!c.clearPath({0,0,0,1},{0,0,2.65f},false)[3]);
    check(c.clearPath({0,0,0,-1},{0,0,2.65f},false)[3]==-1);
    c.unstable=true;
    tick({1,0,1,-1});
    check(c.drive==Crane::Axes{} && c.limited);
    tick({0,0,-1,1});
    check(!c.limited && c.speed[2]<0 && c.speed[3]>0);
    c.unstable=false;
    Body test;
    c.applyEye(test,{.32f,0,.17f},{0,0,1},.002f);
    check(test.motion.w.y<0 && test.motion.v.z>0);
    c.rope.tension=1500;
    tick({0,1,1,-1});
    check(c.overload && c.limited && c.drive==Crane::Axes{});
    tick({0,-1,-1,1});
    check(!c.limited && c.speed[1]<0 && c.speed[2]<0 && c.speed[3]>0);
    tick({});
    c.rope.tension=0;
    c.slew=1.56f;
    c.elevation=1.24f;
    c.extension=rig::stroke;
    c.payout=13;
    tick({1,1,1,1});
    check(c.limited && c.drive==Crane::Axes{});
    tick({-1,-1,-1,-1});
    check(!c.limited && c.slew<1.56f && c.extension<rig::stroke);
}

static void rigChecks() {
    const float h=.002f;
    Crane cable;
    cable.elevation=.5f;
    cable.payout=5;
    cable.extension=2;
    cable.deploy({cable.tip(),{}});
    check(cable.rope.paid==3);
    cable.speed[2]=.25f;
    for(int i=1;i<=1000;++i) {
        cable.extension=2+.5f*i/1000;
        cable.swing(h,{cable.tip(),cable.axis()*cable.speed[2]});
    }
    check(!cable.broken && cable.rope.paid==2.5f && cable.payout==5);

    Flatbed b;
    b.place(rig::pintle-rig::eye,0);
    for(int i=0;i<1000;++i) b.advance(h,{},0,true);
    check(length(b.velocity)<.01f && std::abs(b.roll)<.00001f);
    b.tractor=1;
    b.wheels[0].floor=.075f;
    for(int i=0;i<150;++i) b.advance(h,{rig::pintle,{}},0,true);
    check(b.wheels[0].height>b.wheels[1].height+.04f && b.roll>.01f);
    b.wheels[0].floor=0;
    for(int i=0;i<1500;++i) b.advance(h,{rig::pintle,{}},0,true);
    check(std::abs(b.roll)<.0005f && length(b.velocity)<.01f);
    const auto atRest=b;
    // The full capture distance must not become an instant spring load.
    b.translate({-.30f,0,0});
    b.couplingGap=rig::pintle-b.anchor(rig::eye).position;
    check(length(b.advance(h,{rig::pintle,{}},0,true))<2000);
    for(int i=0;i<800;++i) b.advance(h,{rig::pintle,{}},0,true);
    check(length(b.couplingGap)==0 && length(b.anchor(rig::eye).position-rig::pintle)<.013f);
    for(int fps:{30,60,144}) {
        b=atRest;
        auto point=rig::pintle;
        float peak=0,articulation=0;
        float tongue=0;
        int tick=0;
        for(int frame=1;frame<=9*fps;++frame) while(tick<frame*500/fps) {
            const int i=tick++;
            float speed=i<1500?std::min(3.f,i*.004f):i<2500?std::max(0.f,3-(i-1500)*.004f):
                        -std::min(1.0f,(i-2500)*.002f);
            float yaw=std::clamp((i-900)*.00054f,0.f,.44f);
            Vec3 v=rotateZ(yaw)*Vec3{speed,0,0};
            auto reaction=b.advance(h,{point,v},yaw,false);
            tongue=std::max(tongue,std::abs(reaction.z));
            point+=v*h;
            peak=std::max(peak,length(b.anchor(rig::eye).position-point));
            articulation=std::max(articulation,std::abs(b.heading-yaw));
            check(length(reaction)<15000);
        }
        check(peak<.04f && articulation>.05f && articulation<1.3f && b.wheels[0].omega<0);
        check(tick==4500 && tongue>100 && tongue<5000);
        for(int i=0;i<2000;++i) b.advance(h,{point,{}},b.heading,true);
        const float energy=.5f*(Flatbed::mass*dot(b.velocity,b.velocity)+215*b.rollRate*b.rollRate+
            465*b.pitchRate*b.pitchRate+610*b.yaw*b.yaw);
        std::cerr<<fps<<" Hz, peak hitch error "<<peak<<" m, articulation "<<articulation
                 <<" rad, vertical "<<tongue<<" N, residual chassis energy "<<energy<<" J"<<std::endl;
        check(energy<.1f && b.wheels[0].omega==0);
    }
    b=atRest;
    for(int i=0;i<2500;++i) {
        auto rise=.16f*std::min(1.f,i/1500.f);
        b.wheels[0].floor=b.wheels[1].floor=rise;
        b.advance(h,{rig::pintle,{}},0,true);
    }
    check(b.pitch<-.03f && b.pitch>-.10f);
    b=atRest;
    for(int i=0;i<5500;++i) b.advance(h,{rig::pintle,{}},1.42f,false);
    std::cerr<<"Fold "<<b.heading-1.42f<<", speed "<<length(b.velocity)<<std::endl;
    check(std::abs(b.heading-1.42f)<1.17f && length(b.velocity)<.15f);
    Crane c;
    Bench bus;
    c.devices={0,1,2,3};
    c.operating=true;
    c.payout=3;
    c.deploy({c.tip(),{}});
    for(int i=0;i<700;++i) {
        c.contacts(bus,{1,0,0,0});
        c.swing(h,{c.tip(),c.tipRate});
        c.move(h,bus);
    }
    check(c.hook.position.z>=.065f && c.rope.tension==0);
    auto before=c.hook.position-c.rope.origin;
    c.translate({122,-394,2});
    check(length(c.hook.position-c.rope.origin-before)<.0001f);
    c.target={Winch::Kind::post};
    c.swing(h,{{122,-394,10},{}});
    check(c.broken && !c.attached() && std::isfinite(c.hook.position.z));
    c.reset();
    check(c.secured && !c.broken);
}

int main() {
    motorChecks();
    rigChecks();
    for(float x:{1.08f,0.f,-1.17f}) for(float y:{-.64f,0.f,.64f}) {
        std::cerr<<"Deck position "<<x<<", "<<y<<'\n';
        transfer(x,y);
    }
}
