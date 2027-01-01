#pragma once
#include "railway/stock.hpp"
#include <algorithm>
#include <cmath>
#include <numbers>

namespace SimulatorSandbox::trains::t93 {
// +X is forward. Each pin starts on local +X in its own outward-facing wheel.
struct Motion {
    double angle,dx,dz;
    explicit Motion(double travelRadians,double side)
        :angle(-travelRadians+(side<0?std::numbers::pi/2:0)),
         dx(crank*std::cos(angle)),dz(crank*std::sin(angle)) {}
    double wheelAngle(double side) const {return angle+(side<0?std::numbers::pi:0);}
    // Each end admits steam in alternate half-turns. Cock flow peaks
    // just after dead centre, with a quarter-turn offset between cylinders.
    double drain(int end,int direction,double pressure,bool open) const {
        if(!open) return 0;
        double lift=std::max(0.,end*std::cos(angle+direction*.30));
        return std::clamp(pressure/12.,0.,1.)*lift*lift*lift*lift;
    }
    // The crosshead is constrained to its slide bar. On curves, include the
    // displacement of the crank pin from that bar in both transverse axes.
    static double slide(double dy,double dz) {
        return std::sqrt(std::max(0.,rod*rod-dy*dy-dz*dz));
    }
};
}
