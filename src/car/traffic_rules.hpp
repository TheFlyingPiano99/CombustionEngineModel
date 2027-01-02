#pragma once
#include "world/planet_world.hpp"

namespace SimulatorSandbox {

namespace traffic {
struct Rules {
    int city=50,rural=90,motorway=130;
    bool left=false,miles=false,us=false;
};
// Regional fallback for unsigned map features, not surveyed restrictions.
// Prefer a tile's maxspeed. Never infer a limit for an open Autobahn.
inline Rules rules(world::Geodetic site) {
    const auto lat=site.latitude_deg,lon=site.longitude_deg;
    const auto in=[&](double s,double n,double w,double e){return lat>=s && lat<=n && lon>=w && lon<=e;};
    if(in(24,49,-125,-66) || in(51,72,-170,-130) || in(18,23,-161,-154)) return {25,55,65,false,true,true};
    if(in(49.8,59,-6,1.9)) return {in(51.35,53.42,-5.5,-3.1)?20:30,60,70,true,true};
    if(in(50,56,-11,-6)) return {50,80,120,true};
    if(in(1.1,1.5,103.55,104.1)) return {50,70,90,true};
    if(in(50.7,53.6,3.3,7.2)) return {50,80,100};
    if(in(47.3,55,6,15)) return {50,100,0};
    if(in(41,51.2,-5.3,8.2)) return {50,80,130};
    if(in(30,46,129,146)) return {40,60,100,true};
    if(in(-48,-10,112,180)) return {50,100,100,true};
    if(in(7,32,68,91) || in(-35,-22,16,33) || in(-11,7,95,141)) return {50,80,100,true};
    return {};
}
}

} // namespace SimulatorSandbox
