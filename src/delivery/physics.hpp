#pragma once
#include "delivery/client.hpp"
#include <span>

namespace SimulatorSandbox {

namespace delivery {
struct Motion {
    Vec3 p,v,w;
    Quat q;
    Vec3 velocity(Vec3 arm) const {return v+cross(w,arm);}
    Motion world(const Motion& relative) const;
    Motion local(const Motion& body) const;
};
struct Box { Vec3 centre,half; };
struct Deck {
    Id id;
    Motion frame;
    std::span<const Box> boxes;
    Vec3 impulse{},moment{};
    bool boat=false;
};
struct Surface {
    float floor=-1e6f,water=-1e6f;
    Vec3 current{};
};
struct Body {
    static constexpr float half=.30f,mass=35.f,inertia=mass*half*half*2/3;
    Motion motion,relative;
    Id support=0;
    bool grounded=false;
    void push(Vec3 arm,Vec3 impulse);
    void advance(float dt,const Surface& surface,std::span<Deck> carriers);
    void collide(Body& other);
};
std::span<const Box> truckBed();
std::span<const Box> launchDeck();
Motion interpolate(const Motion& a,const Motion& b,float t);
bool inside(Vec3 centre,float heading,Vec3 point,float length,float width,float angle);
}

} // namespace SimulatorSandbox
