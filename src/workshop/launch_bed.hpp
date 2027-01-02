#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include "common/geometry.hpp"

namespace SimulatorSandbox {

namespace workshop {
// A metre lattice in the same XY frame as CanalWater. Never query the chart
// separately for each immersed panel, shaft segment or contact iteration.
struct LaunchBed {
    static constexpr int radius=5, side=2*radius+1;
    struct Column {
        float surface,depth,coverage;
        float floor() const { return surface-depth; }
    };
    struct Sample : Column { Vector2 gradient; };
    Vector2 corner;
    std::array<Column,side*side> cells;
    bool nearWater=false;

    bool centered(float x,float y) const {
        return corner.x==std::round(x)-radius && corner.y==std::round(y)-radius;
    }

    void fill(float x,float y,auto column) {
        corner={std::round(x)-radius,std::round(y)-radius};
        nearWater=false;
        for(int j=0;j<side;++j) for(int i=0;i<side;++i) {
            const auto value=column(corner.x+i,corner.y+j);
            cells[j*side+i]=value;
            const int dx=i-radius,dy=j-radius;
            if(value.depth>0 && dx*dx+dy*dy<=16) nearWater=true;
        }
    }

    Sample at(Vector2 p) const {
        const float x=std::clamp(p.x-corner.x,0.f,float(side-1));
        const float y=std::clamp(p.y-corner.y,0.f,float(side-1));
        const int i=std::min(int(x),side-2),j=std::min(int(y),side-2);
        const float u=x-i,v=y-j;
        const auto* a=&cells[j*side+i];
        const auto mix=[&](float Column::*field) {
            return std::lerp(std::lerp(a[0].*field,a[1].*field,u),
                             std::lerp(a[side].*field,a[side+1].*field,u),v);
        };
        const float l=a[0].floor(),r=a[1].floor(),t=a[side].floor(),q=a[side+1].floor();
        return {{mix(&Column::surface),mix(&Column::depth),mix(&Column::coverage)},
                {std::lerp(r-l,q-t,v),std::lerp(t-l,q-r,u)}};
    }
};
}

} // namespace SimulatorSandbox
