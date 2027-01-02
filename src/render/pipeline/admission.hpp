#pragma once
#include "shadows.hpp"

namespace SimulatorSandbox::render {
struct Point {
    Vector3 position{},color{};
    float range=1;
    uint64_t id=0;
};
struct Limits {
    uint64_t rigBytes,sourceBytes,maskBytes;
    uint32_t groupsX,groupsY;
};
struct Admission {
    uint64_t submitted=0,invalid=0,capacity=0;
    uint32_t admitted=0,rigs=0;
};
// Mutates the renderer's copy. Selection precedes atlas assignment, so the
// shadow budget cannot displace a direct source.
Admission admit(std::vector<Rig>& eligible,std::vector<Rig>& direct,Point& lamp,std::vector<Point>& flames,
                Vector3 eye,float unit,uint32_t width,uint32_t height,Limits limits);
}
