#pragma once
#include "mechanics/vehicle_mass.hpp"
#include "car/winch.hpp"

namespace SimulatorSandbox {

// Structural members drive both the coachwork mesh and the weight estimate.
// Dimensions are half-extents in chassis metres; channels are not solid steel.
namespace truck_structure {
using linearalgebra::Vec3;
enum class Finish { iron, oak, light, weathered };
inline constexpr vehicle_mass::Tank tank{{-.65f,0,.73f},{.48f,1.18f,.18f}};
inline constexpr Vec3 driverSeat{.12f,.431f,1.53f};
constexpr float steel=float(layout_mass::steel_kg_m3), timber=540, glass=2500;

inline void members(auto emit,bool bed=true,bool frame=true) {
    // Cross-section of a pressed U channel divided by its envelope.
    const auto channel=[](float web,float flange,float gauge) {
        return steel*gauge*(web+2*(flange-gauge))/(web*flange);
    };
    for(float side:{-1.f,1.f}) {
        if(frame) emit(Vec3{-.24f,side*.37f,.81f},Vec3{2.67f,.065f,.115f},channel(.23f,.13f,.009f),Finish::iron);
        if(bed) emit(Vec3{-1.75f,.63f*side,.987f},Vec3{1.334f,.052f,.069f},channel(.138f,.104f,.004f),Finish::iron);
    }
    if(frame) for(float x:{-2.84f,-1.34f,.1f,1.1f,2.31f})
        emit(Vec3{x,0,.81f},Vec3{.08f,.48f,.09f},channel(.18f,.16f,.007f),Finish::iron);
    if(!bed) return;
    for(int j=-5;j<=5;++j)
        emit(Vec3{-1.75f,j*.194f,1.078f},Vec3{1.35f,.096f,.041f},timber,j%3?Finish::oak:Finish::light);
    for(int j=0;j<4;++j) {
        const auto finish=j%2?Finish::oak:Finish::weathered;
        const float z=1.201f+.15f*j;
        for(float end:{-3.05f,-.45f}) emit(Vec3{end,0,z},Vec3{.043f,1.07f,.069f},timber,finish);
        for(float side:{-1.f,1.f}) emit(Vec3{-1.75f,side*1.034f,z},Vec3{1.25f,.04f,.069f},timber,finish);
    }
}

inline vehicle_mass::Parts structure(float wheelbase,float pipeEnd,bool bed=true,bool frame=true) {
    vehicle_mass::Parts m;
    members([&](Vec3 c,Vec3 half,float density,Finish) {
        layout_mass::addBox(m,density,{c.x,c.y,c.z},{half.x,half.y,half.z});
    },bed,frame);
    if(bed) for(float side:{-1.f,1.f}) for(float x:{-.49f,-1.34f,-2.16f,-3.02f})
        layout_mass::addBox(m,steel,{x,side*1.088f,1.37f},{.047f,.0025f,.405f});
    if(!frame) return m;
    // Developed sheet areas and gauges (estimated, not solid render
    // volumes). Full dimensions here. Openings exclude the glazing.
    const auto sheet=[&](Vec3 c,Vec3 size,float density=steel) {
        layout_mass::addBox(m,density,{c.x,c.y,c.z},{.5f*size.x,.5f*size.y,.5f*size.z});
    };
    sheet({2.67f,0,.61f},{.012f,2,.19f}); // bumper
    sheet({.31f,0,.95f},{1.35f,1.73f,.002f});
    sheet({.95f,0,1.28f},{.0016f,1.7f,.68f});
    sheet({-.31f,0,1.53f},{.0015f,1.71f,1.1f});
    sheet({.31f,0,2.33f},{1.51f,1.84f,.001f});
    sheet({.96f,0,1.94f},{.006f,1.6f,.63f},glass);
    sheet({-.31f,0,1.98f},{.005f,.96f,.36f},glass);
    sheet({1.68f,0,1.56f},{1.42f,1.24f,.0012f}); // bonnet
    for(float side:{-1.f,1.f}) {
        sheet({1.68f,side*.58f,1.24f},{1.42f,.0012f,.64f});
        sheet({1.68f,side*.85f,1.04f},{2.15f,.47f,.0018f}); // wing
        sheet({.31f,side*.86f,1.28f},{1.23f,.0025f,.68f}); // both door skins
        sheet({.31f,side*.86f,1.94f},{1.09f,.005f,.61f},glass);
        sheet({.31f,side*.97f,.65f},{1.5f,.29f,.004f});
        for(float x:{-.27f,.96f}) sheet({x,side*.85f,1.93f},{.055f,.012f,.75f});
        // Tailpipes, silencers, hinges and lamp brackets. The radiator,
        // battery, lamp circuits and manifolds are already in the engine.
        layout_mass::addRod(m,steel*2*.0015f/.031f,{.79f,side*.486f,.506f},{pipeEnd,side*.486f,.506f},.031f);
        m.add(7, {-.85f,side*.486f,.506f});
        m.add(9, {-3.1f,side*.85f,1.12f});
        m.add(9, {2.35f,side*.8f,1.19f});
        for(float end:{-1.f,1.f})
            sheet({end*.5f*wheelbase,side*.55f,.61f},{.98f,.07f,.045f}); // leaf spring pack
    }
    // Known or estimated equipment masses, kg. Gearbox and transfer case
    // exclude the axle differentials and the engine's own output shaft.
    vehicle_mass::box(m,47,{.06f,0,1.31f},{.58f,1.5f,.61f}); // bench
    vehicle_mass::box(m,31,{.77f,0,1.46f},{.24f,1.65f,.29f}); // dash and controls
    vehicle_mass::box(m,102,{.65f,0,.78f},{.74f,.46f,.48f});
    vehicle_mass::box(m,59,{0,0,.67f},{.48f,.54f,.34f});
    for(float end:{-1.f,1.f})
        vehicle_mass::box(m,13,{end*.25f*wheelbase,0,.57f},{.5f*wheelbase,.09f,.09f});
    vehicle_mass::box(m,19,tank.centre,tank.size); // tank and straps, empty
    // Recovery gear: channel bumper/cradle, drum/reducer and armature.
    // The accessory enclosure and both copper leads are in the engine layout.
    vehicle_mass::box(m,14,{-3.08f,0,.51f},{.18f,1.95f,.11f});
    vehicle_mass::box(m,19,Winch::drum,{.28f,.58f,.28f});
    vehicle_mass::box(m,9,{Winch::drum.x,.415f,Winch::drum.z},{.19f,.22f,.19f});
    return m;
}
}

} // namespace SimulatorSandbox
