#pragma once
#include "common/linearalgebra.hpp"
#include <array>

namespace SimulatorSandbox {

// A road normal in horizontal, heading-aligned axes. Terrain is sampled
// once per contact frame, while the suspension runs at 500 Hz. Preserve
// the four individual heights (e.g. a rut) rather than flattening them.
struct RoadContact {
    using Vec3=linearalgebra::Vec3;
    Vec3 normal{0,0,1};
    std::array<float,4> levels{};

    // FL, FR, RL, RR. Estimate grade from the ground, not tire load.
    // Unloading an inside tire must not turn a bank into a flat road.
    void sample(const std::array<Vec3,4>& hubs,const auto& ground) {
        const auto chord=[&](int a,int b) {
            Vec3 d=hubs[a]-hubs[b];
            d.z=ground[a].height-ground[b].height;
            // Do not infer a slope from a cliff, wall or a bad map sample.
            if(ground[a].blocked || ground[b].blocked || d.z*d.z>.64f*(d.x*d.x+d.y*d.y)) return Vec3{};
            return d;
        };
        auto along=chord(0,2)+chord(1,3);
        auto across=chord(0,1)+chord(2,3);
        if(dot(along,along)<.01f) along={1,0,0};
        if(dot(across,across)<.01f) across={0,1,0};
        auto n=cross(along,across);
        if(n.z<0) n=-n;
        // Near vertical or folded over, a footprint can degenerate.
        normal=n.z*n.z>.60f*dot(n,n) ? normalize(n) : Vec3{0,0,1};
        for(int i=0;i<4;++i)
            levels[i]=ground[i].height*normal.z+normal.x*hubs[i].x+normal.y*hubs[i].y;
    }

    float height(int i,Vec3 hub) const {
        return (levels[i]-normal.x*hub.x-normal.y*hub.y)/normal.z;
    }

    // Transport the sampled planes into the next substep. This avoids
    // presenting a smooth climb as one abrupt vertical step per frame.
    void move(float dx,float dy,float c,float s) {
        const float delta=dx*normal.x+dy*normal.y;
        for(auto& d:levels) d-=delta;
        normal={c*normal.x+s*normal.y,c*normal.y-s*normal.x,normal.z};
    }
};

} // namespace SimulatorSandbox
