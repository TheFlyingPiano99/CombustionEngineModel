#pragma once
#include "car/catalogue.hpp"
#include "mechanics/planar_contact.hpp"
#include <cstdint>
#include <memory>
#include <vector>

namespace SimulatorSandbox {

// The traffic solver owns no Car, combustion engine, circuit or render data.
// All distances are metres along the driven lane, all speeds are m/s.
namespace traffic {
using Barrier=planar_contact::Barrier;
struct Sample {
    Vector2 p;
    float z=0, bank=0, limit=13.89f;
};
struct Route {
    struct Point : Sample { float distance; };
    struct Crossing { int id; float enter,exit; };
    std::vector<Point> points;
    std::vector<Crossing> crossings;
    int destination=-1;
    float length() const { return points.empty() ? 0 : points.back().distance; }
    void add(Sample s) {
        const float run=points.empty() ? 0 : Vector2Distance(points.back().p,s.p);
        if(!points.empty() && run<.01f) return;
        points.push_back({s,length()+run});
    }
    Sample at(float distance) const {
        const auto next=std::ranges::upper_bound(points,distance,{},&Point::distance);
        if(next==points.begin()) return points.front();
        if(next==points.end()) return points.back();
        const auto& a=next[-1];
        const float f=(distance-a.distance)/(next->distance-a.distance);
        return {Vector2Lerp(a.p,next->p,f),std::lerp(a.z,next->z,f),
                std::lerp(a.bank,next->bank,f),std::min(a.limit,next->limit)};
    }
    Vector2 tangent(float distance) const {
        return Vector2Normalize(Vector2Subtract(at(distance+1).p,at(distance-1).p));
    }
};

struct ArrivalListener {
    virtual ~ArrivalListener()=default;
    virtual void arrived(std::uint64_t id)=0;
};
struct Pose {
    std::uint64_t id=0;
    garage::Model model=garage::Model::seven;
    Vector2 p{},forward{1,0};
    float z=0,pitch=0,roll=0,steer=0,spin=0,speed=0,rpm=720,load=0;
    bool lights=false,braking=false,card=false,displaced=false;
    const auto& spec() const { return garage::catalogue[size_t(model)]; }
    Barrier bounds() const {
        const auto& c=spec();
        return {p.x+c.centre*forward.x,p.y+c.centre*forward.y,z+.5f*c.height,
                forward.x,forward.y,.5f*c.length,.5f*c.width,.5f*c.height,0};
    }
};

struct Driver {
    Pose pose;
    Route route;
    std::shared_ptr<ArrivalListener> listener;
    float progress=0,stopped=0,acceleration=0,pitchRate=0,rollRate=0,shiftTime=0;
    Vector2 drift{};
    float retry=0,mergeUntil=0;
    int gear=1;
    bool finished=false;
    size_t crossing=0;
    void assign(Route plan,std::shared_ptr<ArrivalListener> notify={},float start=0) {
        route=std::move(plan);
        listener=std::move(notify);
        progress=std::clamp(start,0.f,route.length());
        crossing=0;
        stopped=0;
        mergeUntil=retry=0;
        drift={};
        pose.displaced=false;
        finished=route.length()==0;
        if(finished) { pose.speed=0; return; }
        place();
    }
    void place() {
        const auto here=route.at(progress);
        pose.p=here.p;
        pose.z=here.z;
        pose.forward=route.tangent(progress);
        if(progress>=mergeUntil) pose.displaced=false;
        while(crossing<route.crossings.size() &&
              progress>route.crossings[crossing].exit+.5f*pose.spec().length+1) ++crossing;
    }
    const Route::Crossing* junction() const {
        return crossing<route.crossings.size() ? &route.crossings[crossing] : nullptr;
    }
    // Sweep the actual lane, not a ray through the inside of a bend. A
    // short forward strip also catches thin lowered crossing arms.
    float clearance(std::span<const Barrier> obstacles,float range) const {
        if(obstacles.empty() || progress>=route.length()) return range;
        const auto& c=pose.spec();
        const float nose=.5f*c.length+c.centre,width=.5f*c.width+.18f;
        // Walk from near to far once. Previously every neighbour replayed
        // the whole curve, including a binary search at each sample.
        auto next=std::ranges::upper_bound(route.points,progress,{},&Route::Point::distance);
        auto a=route.at(progress);
        for(float s=progress;s<progress+range+nose && s<route.length();) {
            const float end=std::min(s+1.5f,route.length());
            while(next->distance<end) ++next;
            const auto& prev=next[-1];
            const float t=(end-prev.distance)/(next->distance-prev.distance);
            const auto b=Vector2Lerp(prev.p,next->p,t);
            const auto axis=Vector2Normalize(Vector2Subtract(b,a.p));
            const float half=.5f*(end-s);
            for(const auto& wall:obstacles) {
                const float bound=wall.halfLength+wall.halfWidth+width+1.52f;
                if(std::abs(a.p.x-wall.x)>bound || std::abs(a.p.y-wall.y)>bound) continue;
                if(planar_contact::deepest(std::span(&wall,1),{half,half+.02f,width},
                        a.p,axis,a.z+.09f,a.z+c.height).depth>0)
                    return std::max(0.f,s-progress-nose-1.6f);
            }
            a.p=b;
            a.z=std::lerp(prev.z,next->z,t);
            s=end;
        }
        return range;
    }
    // Approximate wide-open torque at the crank, reflected through the
    // installed four-speed box. A shift interrupts traction for 300 ms.
    float traction(float grade,float dt) {
        const auto& c=pose.spec();
        const auto rpm=[&](int g) {
            return pose.speed*9.5493f*c.finalDrive*c.gears[g]/c.radius;
        };
        shiftTime=std::max(0.f,shiftTime-dt);
        if(!shiftTime) {
            if(gear<4 && rpm(gear)>.84f*c.limit) { ++gear; shiftTime=.30f; }
            else if(gear>1 && rpm(gear)<1150 && rpm(gear-1)<.78f*c.limit) { --gear; shiftTime=.22f; }
        }
        pose.rpm+=std::min(1.f,dt*9)*(std::max(720.f,rpm(gear))-pose.rpm);
        const float torque=c.model==garage::Model::seven ? 36.f : c.model==garage::Model::balilla ? 65.f : 100.f;
        const float x=pose.rpm/c.limit-.55f;
        const float drive=shiftTime>0 ? 0 : torque*(1-1.6f*x*x)*c.gears[gear]*c.finalDrive*.81f/c.radius;
        const float drag=.61f*c.drag*pose.speed*pose.speed;
        return std::clamp((drive-drag)/c.kerb-9.81f*(.017f+grade),-2.f,2.4f);
    }
    void advance(float dt,std::span<const Barrier> obstacles,bool yield,bool distant,bool lights) {
        pose.lights=lights;
        if(finished || dt<=0) return;
        const auto& c=pose.spec();
        const float remaining=route.length()-progress;
        const float cruise=c.model==garage::Model::seven ? 16.f : 21.f;
        float target=std::min(cruise,route.at(progress).limit);
        const float look=std::min(remaining,distant ? 18.f : 12+pose.speed*pose.speed/5.f+pose.speed);
        float free=std::min(remaining,clearance(obstacles,look+4));
        if(const auto* j=junction(); j && yield)
            free=std::min(free,std::max(0.f,j->enter-progress-.5f*c.length-1));
        // Brake before lower limits and bends (2 m/s^2 lateral comfort).
        const auto from=std::ranges::upper_bound(route.points,progress,{},&Route::Point::distance);
        for(auto it=from;it!=route.points.end() && it->distance<=progress+look;++it) {
            const float d=std::max(0.f,it[-1].distance-progress-.5f);
            float cap=it->limit;
            if(it+1!=route.points.end()) {
                const auto a=Vector2Subtract(it->p,it[-1].p),b=Vector2Subtract(it[1].p,it->p);
                const float curvature=2*std::abs(a.x*b.y-a.y*b.x)/
                    std::max(.001f,Vector2Length(a)*Vector2Length(b)*Vector2Length(Vector2Add(a,b)));
                cap=std::min(cap,std::sqrt(2.f/std::max(.001f,curvature)));
            }
            target=std::min(target,std::sqrt(cap*cap+5*d));
        }
        if(!distant || free<look+3.99f) target=std::min(target,std::sqrt(5.f*free));
        const float old=pose.speed;
        const auto aft=route.at(progress-.5f*c.wheelbase),fore=route.at(progress+.5f*c.wheelbase);
        const float slope=(fore.z-aft.z)/c.wheelbase;
        if(pose.card && !distant) {
            gear=1;
            const float shaft=pose.speed*9.5493f*c.finalDrive/c.radius;
            while(gear<4 && shaft*c.gears[gear]>.84f*c.limit) ++gear;
            pose.rpm=std::max(720.f,shaft*c.gears[gear]);
            shiftTime=0;
        }
        pose.card=distant;
        if(distant) {
            // Beads travel at the lane speed between constraints. No wheel,
            // gearbox or spring integration outside the mesh radius.
            pose.speed=target;
            pose.pitch=slope;
            pose.roll=route.at(progress).bank;
            pitchRate=rollRate=acceleration=0;
        } else {
            const float available=traction(slope,dt);
            acceleration=std::clamp((target-old)/dt,-5.5f,available);
            pose.load=std::clamp(acceleration/std::max(.1f,available)+.14f,0.f,1.f);
            pose.speed=std::max(0.f,old+dt*acceleration);
            const auto back=route.tangent(progress-1.5f),ahead=route.tangent(progress+1.5f);
            const float curve=(back.x*ahead.y-back.y*ahead.x)/3;
            pose.steer=std::clamp(std::atan(c.wheelbase*curve),-.57f,.57f);
            const auto spring=[&](float& x,float& v,float demand) {
                v+=dt*(88*(demand-x)-13*v);
                x+=dt*v;
            };
            spring(pose.pitch,pitchRate,slope+.008f*acceleration);
            spring(pose.roll,rollRate,route.at(progress).bank+
                   std::clamp(.015f*curve*pose.speed*pose.speed,-.09f,.09f));
        }
        const float travel=std::min(free,pose.speed*dt);
        if(free<=travel+.001f) pose.speed=0;
        pose.braking=pose.speed<old-.01f || pose.speed<.1f;
        stopped=pose.speed<.1f ? stopped+dt : 0;
        progress+=travel;
        if(!distant) pose.spin=std::fmod(pose.spin+travel/c.radius,6.2831853f);
        const auto heading=pose.forward;
        place();
        if(pose.displaced) {
            const float delta=Vector2Angle(heading,pose.forward);
            pose.forward=Vector2Rotate(heading,std::clamp(delta,-1.15f*dt,1.15f*dt));
            pose.steer=std::clamp(pose.steer+delta,-.57f,.57f);
        }
        if(route.length()-progress<.002f) {
            finished=true;
            pose.speed=0;
            pose.braking=true;
            if(listener) listener->arrived(pose.id);
        }
    }
};
} // namespace traffic

} // namespace SimulatorSandbox
