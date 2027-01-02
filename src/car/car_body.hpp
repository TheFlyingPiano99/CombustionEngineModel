#pragma once
#include "car/truck_structure.hpp"
#include "suspension/axle.hpp"

namespace SimulatorSandbox {

// The pose datum is the wheelbase midpoint. Velocities and external
// moments refer to the whole vehicle, not just the suspended structure.
struct CarBody {
    using Vec3=linearalgebra::Vec3;
    vehicle_mass::Parts permanent, dry, sprung, equipment;
    float tankCapacity_kg=0;
    struct RunningGear {
        float mass;
        Vec3 cg, inertia;
        float rollRate, spanRate;
    };
    std::array<RunningGear,2> gear{};
    float mass_kg=0;
    Vec3 cg{}, inertia{};
    Vec3 cgRate{}; // internal motion in chassis axes
    float z=0, pitch=0, roll=0, vz=0, pitchRate=0, rollRate=0;

    bool hasDrum=true;
    Vec3 seat=truck_structure::driverSeat;
    vehicle_mass::Tank tank=truck_structure::tank;
    void load(float fuel,bool driver,float paid=0) {
        dry=permanent;
        dry.add(equipment);
        sprung=vehicle_mass::crewed(dry,seat,driver);
        tank.addFuel(sprung,fuel,tankCapacity_kg);
        if(hasDrum) vehicle_mass::box(sprung,(Winch::limit-paid)*Winch::kgPerMeter,Winch::drum,{.19f,.42f,.19f});
    }

    void weigh(const std::array<Axle,2>& axles,float wheelbase) {
        auto all=sprung;
        Vec3 momentum{};
        for(int a=0;a<2;++a) {
            const auto& axle=axles[a];
            const float dx=(a?-.5f:.5f)*wheelbase;
            const auto& beam=axle.inertiaTensor.m;
            vehicle_mass::Parts parts;
            const auto& wheels=axle.wheels;
            const float span=axle.halfSpan();
            const float rate=(wheels[0].hubRate-wheels[1].hubRate)/(2*span);
            const float lateralSpeed=-.5f*(wheels[0].hubZ-wheels[1].hubZ)*rate;
            const float height=.5f*(wheels[0].hubZ+wheels[1].hubZ);
            const float scale=axle.massScale;
            parts.add(scale*Axle::mass_kg,{dx,0,height},{beam[0],beam[4],beam[8]});
            for(int i=0;i<2;++i) {
                const auto& w=wheels[i];
                const float mud=w.tire.mudMass();
                const float polar=mud*w.tire.outer*w.tire.outer;
                const float kg=scale*(Wheel::mass_kg+Tire::mass_kg+ShockAbsorber::mass_kg)+mud;
                const auto& rim=w.inertiaTensor.m;
                const auto& tire=w.tire.inertiaTensor.m;
                const float transverse=rim[0]+tire[0]+.5f*polar+scale*ShockAbsorber::momentOfInertia_kgm2;
                parts.add(kg,{dx,i?-span:span,w.hubZ},
                          {transverse,rim[4]+tire[4]+polar,transverse});
                momentum.y+=kg*(i?-lateralSpeed:lateralSpeed);
                momentum.z+=(kg+.5f*scale*Axle::mass_kg)*w.hubRate;
            }
            gear[a]={parts.mass_kg,vehicle_mass::centre(parts),vehicle_mass::inertia(parts),rate,lateralSpeed};
            all.add(parts);
        }
        const auto loaded=vehicle_mass::balance(all);
        mass_kg=loaded.mass_kg;
        cg=loaded.cg;
        inertia=loaded.inertia;
        cgRate=momentum*(1/mass_kg);
    }
};

} // namespace SimulatorSandbox
