#pragma once
#include "common/geometry.hpp"
#include <cstddef>
#include <cmath>
#include <cstdint>
#include <vector>

namespace SimulatorSandbox {

namespace forward_plus {
// A cluster's light set is the intersection of its column, row and
// depth-slice masks. This avoids allocating a dense 3D grid or imposing a
// fixed number of lights per tile. Each block has a summary and 32 words.
struct Grid {
    static constexpr uint32_t tile=16,slices=128,blockSize=1024,words=33;
    uint32_t columns,rows,blocks,count;
    Grid()=default;
    Grid(uint32_t width,uint32_t height,uint32_t lights)
        : columns((width+tile-1)/tile),rows((height+tile-1)/tile),
          blocks((lights+blockSize-1)/blockSize),count(lights) {}
    uint32_t slabs() const { return columns+rows+slices; }
    size_t bytes() const { return size_t(slabs())*blocks*words*sizeof(uint32_t); }
};

// Matches LocalLight in lighting.glsl. Normal addresses are rig*8+face;
// a shadowed lantern's six cube faces describe a single point light.
struct Light {
    static constexpr uint32_t workshop=0xffffffffu,flame=0xfffffffeu;
    Vector4 sphere;
    Vector3 color;
    uint32_t source;
};
static_assert(sizeof(Light)==32 && sizeof(Grid)==16);

// Prefix of the scene uniform shared by the culling and colour passes.
struct View {
    Grid grid;
    Vector4 eye,right,down,forward;
    Vector2 pixelSize;
    float unit;
    int32_t workshop;
};
static_assert(sizeof(View)==96 && offsetof(Light,source)==28);

// Bound a spherical sector, not a cone with an oversized planar base.
// The fragment shader shifts receivers along the normal before testing
// the cone. Pad for this shift and for the precision of world positions.
inline Vector4 spotBounds(Vector3 origin,Vector3 axis,float reach,float halfAngle,float unit) {
    const float c=std::cos(halfAngle);
    const bool narrow=c*c>=.5f;
    const float offset=narrow ? reach/(2*c) : reach*c;
    const auto p=Vector3Add(origin,Vector3Scale(axis,offset));
    const float radius=narrow ? offset : reach*std::sin(halfAngle);
    return {p.x,p.y,p.z,radius+.05f*unit+2.f*reach/256};
}

template<class Lighting>
void collect(std::vector<Light>& out,const Lighting& lights,float unit) {
    out.clear();
    uint32_t rig=0;
    for(const auto* group:{&lights.vehicles,&lights.unshadowed}) for(const auto& v:*group) {
        if(v.lantern) {
            out.push_back({{v.center.x,v.center.y,v.center.z,v.radius},{},8*rig});
        } else for(uint32_t j=0;j<v.count;++j) {
            const auto& b=v.faces[j];
            out.push_back({spotBounds(b.position,b.axis,b.reach,b.halfAngle,unit),{},8*rig+j});
        }
        ++rig;
    }
    // toonStep is exactly zero at and below .02. Bound even an aligned
    // receiver: 1/(1+r²) for the lamp, 1/(1+2r²) for a flame.
    const auto& lamp=lights.lamp;
    const auto p=lamp.position;
    if(Vector3LengthSqr(lamp.color)>0)
        out.push_back({{p.x,p.y,p.z,7*lamp.range},lamp.color,Light::workshop});
    for(const auto& f:lights.flames)
        out.push_back({{f.position.x,f.position.y,f.position.z,5*f.range},f.color,Light::flame});
}
} // namespace forward_plus

} // namespace SimulatorSandbox
