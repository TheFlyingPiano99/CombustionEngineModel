#include "delivery/physics.hpp"
#include "railway/deck.hpp"
#include "car/winch.hpp"
#include "car/trailer.hpp"
#include <source_location>
#include <stdexcept>

using namespace SimulatorSandbox;

using namespace delivery;
using namespace linearalgebra;

static void verify(bool test,std::source_location where=std::source_location::current()) {
    if(!test) throw std::runtime_error("Cargo physics line "+std::to_string(where.line()));
}
int main() {
    Motion truck{{820,230,4},{16,2,0},{.1f,0,.7f},rotateZ(1.3f)};
    Motion local{{-1.75f,0,1.42f},{0,.5f,0},{.2f,.4f,.1f},rotateY(.7f)};
    auto world=truck.world(local),again=truck.local(world);
    verify(length(again.p-local.p)<.0001f && length(again.v-local.v)<.0001f && length(again.w-local.w)<.0001f);
    verify(length(world.v-(truck.velocity(truck.q*local.p)+truck.q*local.v))<1e-5f);
    verify(inside({},0,{1,0,1},6,2,0) && !inside({},0,{2,0,1},6,2,0));
    verify(!inside({},0,{0,0,5},.6f,.6f,0) && !inside({},0,{0,0,0},6,2,1.57f));
    for(bool boat:{false,true}) for(int fps:{30,60,144}) {
        Deck d{1,{},boat?launchDeck():truckBed(),{},{},boat};
        Body b;
        auto initial=boat?Vec3{.5f,0,.45f}:Vec3{-1.75f,0,1.419f};
        b.motion.p=initial;
        b.motion.v=d.frame.v={12,0,0};
        const int steps=(240+fps-1)/fps;
        const float h=1.f/(fps*steps);
        for(int i=0;i<60*fps*steps;++i) {
            // Moving origin translates with the deck.
            d.frame.p=d.frame.v*h;
            b.advance(h,{},std::span(&d,1));
            b.motion.p-=d.frame.p;
        }
        verify(b.support==1 && length(b.motion.p-initial)<.01f);
        verify(d.impulse.z<-20000);
        // Translating the carrier accelerates it under the inertial load.
        // Repeat the same manoeuvres at each display cadence.
        for(auto delta:{Vec3{4,0,0},Vec3{0,4,0}}) {
            Body lag=b;
            auto moving=d;
            moving.frame.v+=delta;
            moving.frame.p=moving.frame.v*h;
            lag.advance(h,{},std::span(&moving,1));
            verify(dot(lag.relative.p-initial,delta)<0);
        }
        auto corner=d;
        auto turning=b;
        corner.frame.q=rotateZ(h);
        corner.frame.p=corner.frame.v*h;
        corner.frame.w={0,0,1};
        turning.advance(h,{},std::span(&corner,1));
        verify(std::abs(turning.relative.p.y)>.0005f);
        d.frame.p={};
        d.frame.v={};
        b.advance(.002f,{},std::span(&d,1));
        verify(b.motion.p.x>initial.x && b.motion.v.x>1);
    }
    {
        Deck trailer{trailerTag|12,{},Flatbed::boards};
        Body crate;
        const Vec3 at{.82f,0,rig::floor+Body::half};
        crate.motion.p=at;
        auto step=[&] { crate.advance(.002f,{0},std::span(&trailer,1)); };
        for(int i=0;i<2000;++i) step();
        verify(crate.support==trailer.id && length(crate.relative.p-at)<.01f);
        verify(trailer.impulse.z<-1300);
        trailer.frame.w={0,0,1};
        trailer.frame.q=rotateZ(.002f);
        step();
        verify(crate.relative.p.y<-.001f);
        crate.motion=trailer.frame.world({at,{}, {}, {}});
        verify(crate.motion.v.y>.81f);
        crate.push({},Vec3{0,6*Body::mass,0});
        for(int i=0;i<500;++i) step();
        verify(!crate.support && crate.motion.p.y>1.3f && crate.motion.p.z<.4f);
        // Park beneath the lifted crate and catch it on the same deck.
        trailer.frame={{0,crate.motion.p.y,0}};
        crate.motion.p.z=rig::floor+.5f;
        crate.motion.v=crate.motion.w={};
        for(int i=0;i<1000;++i) step();
        verify(crate.support==trailer.id && crate.grounded);
    }
    for(auto type:{trains::Type::stake,trains::Type::open}) {
        Deck d{trains::wagonId(8,3),{},trains::wagonBoxes(type)};
        Body cargo;
        auto initial=Vec3{type==trains::Type::stake?4.75f:2.f,0,1.53f};
        cargo.motion.p=initial;
        cargo.motion.v=d.frame.v={10,0,0};
        for(int i=0;i<2000;++i) {
            d.frame.p=d.frame.v*.002f;
            cargo.advance(.002f,{},std::span(&d,1));
            cargo.motion.p-=d.frame.p;
        }
        verify(cargo.support==d.id && length(cargo.motion.p-initial)<.01f);
        d.frame.w={0,0,1};
        d.frame.q=rotateZ(.002f);
        cargo.advance(.002f,{},std::span(&d,1));
        verify(cargo.relative.p.y<-.002f);
        auto release=d.frame.world({initial,{},{},{}});
        verify(release.v.y>1.9f);
        cargo.motion=release;
        cargo.push({0,.30f,0},{21,0,70});
        cargo.advance(.002f,{},{});
        verify(!cargo.support && cargo.motion.v.y>1.9f && cargo.motion.w.z<0);
    }
    for(bool water:{false,true}) {
        Body load;
        load.motion.p={7,0,.3f};
        Winch cable;
        Vec3 eye{-.32f,0,.17f};
        Vec3 anchor{0,0,1};
        cable.stiffnessLimit=45000;
        verify(cable.attach({Winch::Kind::crate,42,eye},anchor,load.motion.p+eye));
        auto initial=cable.paid;
        for(int k=0;k<2000;++k) {
            float dt=.002f;
            auto arm=load.motion.q*eye;
            auto force=cable.advance(dt,{anchor,{}},{load.motion.p+arm,load.motion.velocity(arm)});
            load.push(arm,force.other*dt);
            cable.wind(dt,1,26);
            load.advance(dt,water?Surface{-3,0}:Surface{0},{});
        }
        verify(cable.connected() && cable.paid<initial && load.motion.p.x<6.95f);
        float start=cable.paid;
        for(int i=0;i<100;++i) cable.wind(.002f,-1,26);
        verify(cable.paid>start);
        cable.advance(.001f,{anchor,{}},{{12,0,0},{}});
        verify(!cable.connected() && cable.snaps==1);
    }
    Deck bed{1,{},truckBed()};
    Body b;
    b.motion.p={-1.75f,0,1.419f};
    b.motion.v={0,6,0};
    for(int i=0;i<80;++i) b.advance(.002f,{},std::span(&bed,1));
    verify(b.motion.p.y<.72f);
    b.motion.p={-1.75f,0,2.4f};
    b.motion.v={0,6,0};
    for(int i=0;i<1000;++i) b.advance(.002f,{0},std::span(&bed,1));
    verify(!b.support && b.motion.p.y>2 && b.motion.p.z>=.299f);
    b={};
    b.motion.p.z=2;
    for(int i=0;i<3000;++i) b.advance(.002f,{-4,0,{.5f,0,0}},{});
    verify(b.motion.p.x>1 && b.motion.p.z>0 && b.motion.p.z<.3f && std::abs(b.motion.v.z)<.04f);
    Body a;
    b={};
    b.motion.p.x=.59f;
    a.motion.v.x=2;
    a.collide(b);
    verify(b.motion.v.x>0 && a.motion.v.x<2 && length(a.motion.v+b.motion.v-Vec3{2,0,0})<1e-5f);
    b.push({0,.3f,0},{25,0,0});
    verify(b.motion.w.z<0);
}
