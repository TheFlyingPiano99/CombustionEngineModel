#pragma once
#include <array>
#include <string_view>

namespace SimulatorSandbox::trains {
enum class Type { tank, coach, covered, open, stake };
struct Prototype {
    std::string_view model;
    double length,width,height,mass;
    std::array<double,4> axle;
    int count;
    double radius;
    double wheelRadius(int i) const {
        return count==4 && i==3 ? .50 : radius;
    }
};
inline constexpr Prototype fleet[]={
    {"rail-t93",10.70,3.10,4.20,56900,{-2.75,-1.10,.55,3.25},4,.675},
    {"rail-c3",12.3,3.12,4.28,17700,{-3.75,0,3.75},3,.5},
    {"rail-a2",9.6,3.10,4.265,9700,{-2.25,2.25},2,.5},
    {"rail-a1",8.8,3.12,2.253,9800,{-2,2},2,.5},
    {"rail-a4",12.2,3.10,4.265,11000,{-3.25,3.25},2,.5}
};
constexpr const Prototype& spec(Type type) { return fleet[static_cast<unsigned>(type)]; }
namespace t93 {
constexpr double stackX=3.40, stackZ=4.20, crank=.315, rod=1.95;
constexpr double adhesive=45000, power=323000, topSpeed=65./3.6;
}
// 1,380 mm back-to-back at the inner flange faces, 17 mm total lateral play.
constexpr double wheelOffset=.766;
constexpr double bufferHeight=1.05, bufferOffset=.875, deckHeight=1.23;
}
