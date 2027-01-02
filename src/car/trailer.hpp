#pragma once
#include "car/equipment_layout.hpp"
#include "car/winch.hpp"
#include "delivery/physics.hpp"
#include <optional>

namespace SimulatorSandbox {

struct Flatbed {
    using Vec3=rig::Vec3;
    static constexpr float mass=510;
    static constexpr Vec3 cg{0,0,.68f};
    static constexpr std::array<delivery::Box,2> boards{{
        {{0,0,rig::floor-.038f},{1.5f,.974f,.038f}},
        {{1.465f,0,.975f},{.035f,.97f,.095f}}
    }};
    delivery::Id id{};
    std::optional<size_t> tractor;
    Vec3 centre{},velocity{};
    // Initial separation is taken up gradually by the joint so a loose
    // load does not see a full-strength spring impulse on engagement.
    Vec3 couplingGap{};
    float heading=0,pitch=0,roll=0,yaw=0,pitchRate=0,rollRate=0,fold=0;
    struct Wheel {
        float height=0,speed=0,spin=0,omega=0,normal=0,floor=0;
    };
    std::array<Wheel,2> wheels{};
    float legFloor=0;
    bool supported=false;
    auto attitude() const {
        using namespace linearalgebra;
        return rotateZ(heading)*rotateY(-pitch)*rotateX(roll);
    }
    delivery::Motion frame() const {
        auto q=attitude();
        auto w=linearalgebra::rotateZ(heading)*Vec3{rollRate,-pitchRate,yaw};
        auto offset=q*cg;
        return {centre-offset,velocity-cross(w,offset),w,q};
    }
    void place(Vec3 datum,float angle) {
        heading=angle;
        centre=datum+cg;
        for(auto& wheel:wheels) wheel.height=datum.z+rig::radius-.014f;
    }
    void translate(Vec3 delta) {
        centre+=delta;
        legFloor+=delta.z;
        for(auto& wheel:wheels) {wheel.height+=delta.z; wheel.floor+=delta.z;}
    }
    Winch::End anchor(Vec3 point) const {
        auto m=frame();
        auto arm=m.q*point;
        return {m.p+arm,m.velocity(arm)};
    }
    void impulse(Vec3 j,Vec3 moment) {
        velocity+=j*(1/mass);
        const auto local=linearalgebra::rotateZ(-heading)*moment;
        rollRate+=local.x/215;
        pitchRate-=local.y/465;
        yaw+=local.z/610;
    }
    void probe(const auto& surface) {
        supported=true;
        const auto sample=[&](Vec3 p) {
            const auto g=surface(p.x,p.y);
            supported&=std::isfinite(g.height) && !g.blocked && g.waterDepth<.1f;
            return g.height;
        };
        legFloor=sample(anchor(rig::leg).position);
        for(int i=0;i<2;++i)
            wheels[i].floor=sample(anchor({rig::axle,i?-rig::track:rig::track,0}).position);
    }
    bool canPark() const {
        return supported && std::abs(anchor(rig::leg).position.z-.49f-legFloor)<.11f &&
            std::abs(roll)<.18f && std::abs(pitch)<.18f && length(velocity)<.10f &&
            std::abs(yaw)<.06f;
    }
    // Damped point joint. The caller transfers the opposite reaction to
    // the tractor during the very same 2 ms step.
    Vec3 advance(float dt,Winch::End hitch,float tractorHeading,bool brake) {
        using namespace linearalgebra;
        Vec3 force{0,0,-mass*9.81f},moment{},reaction{};
        auto apply=[&](Vec3 at,Vec3 f) {force+=f;moment+=cross(at-centre,f);};
        auto forward=rotateZ(heading)*Vec3{1,0,0};
        auto left=Vec3{-forward.y,forward.x,0};
        for(int i=0;i<2;i++) {
            auto& w=wheels[i];
            auto p=anchor({rig::axle,i?-rig::track:rig::track,0});
            float bump=w.height-p.position.z-(rig::radius-.014f);
            float spring=2280+32000*bump+2950*(w.speed-p.velocity.z)
                +165000*(bump-std::clamp(bump,-.095f,.095f));
            w.normal=std::clamp(182000*(w.floor+rig::radius-w.height)-1800*w.speed,0.f,46000.f);
            w.speed+=(w.normal-spring-29*9.81f)*(dt/29);
            w.height+=dt*w.speed;
            float v=dot(p.velocity,forward),side=dot(p.velocity,left);
            float fx=(brake || !tractor)?-16000*v:4300*(w.omega*rig::radius-v)-43*std::tanh(v*2);
            float fy=-15400*side;
            float scale=std::min(1.f,.82f*w.normal/std::max(1.f,std::hypot(fx,fy)));
            fx*=scale;fy*=scale;
            if(brake || !tractor) w.omega=0;
            else w.omega-=dt*fx*rig::radius/2.5f;
            w.spin+=dt*w.omega;
            apply({p.position.x,p.position.y,w.height-rig::radius},forward*fx+left*fy+Vec3{0,0,spring});
        }
        fold=std::clamp(fold+(tractor?1.f:-1.f)*dt*3,0.f,1.f);
        if(tractor) {
            auto ring=anchor(rig::eye);
            const float gap=length(couplingGap);
            if(gap>0) couplingGap=couplingGap*std::max(0.f,1-.6f*dt/gap);
            auto pull=(hitch.position-ring.position-couplingGap)*330000+(hitch.velocity-ring.velocity)*9200;
            pull=pull*std::min(1.f,55000/std::max(1.f,length(pull)));
            apply(ring.position,pull);
            reaction=-pull;
            // Soft pitch and roll stops at the pintle let the axle
            // articulate over a crest without flipping through the eye.
            auto stop=[](float angle,float rate,float limit) {
                return std::abs(angle)>limit ?
                    -46000*(angle-std::copysign(limit,angle))-3200*rate : 0.f;
            };
            moment+=forward*stop(roll,rollRate,.46f)-left*stop(pitch,pitchRate,.54f);
            float angle=std::remainder(heading-tractorHeading,6.2831853f);
            if(std::abs(angle)>1.11f) moment.z-=58000*(angle-std::clamp(angle,-1.11f,1.11f))+4600*yaw;
        } else {
            auto foot=anchor({rig::leg.x,0,0});
            float support=std::clamp(560+134000*(legFloor-foot.position.z)-4300*foot.velocity.z,0.f,25000.f);
            apply(foot.position,{0,0,support});
        }
        impulse(force*dt,moment*dt);
        centre+=velocity*dt;
        heading+=yaw*dt;
        pitch+=pitchRate*dt;
        roll+=rollRate*dt;
        return reaction;
    }
};

} // namespace SimulatorSandbox
