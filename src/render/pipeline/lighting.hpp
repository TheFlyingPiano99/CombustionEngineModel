#pragma once
#include "../../common/geometry.hpp"
#include <cstddef>
#include <cmath>
#include <cstdint>
#include <vector>

namespace SimulatorSandbox::forward_plus {
// A cluster's light set is the intersection of its column, row and
// depth-slice masks. This avoids allocating a dense 3D grid or imposing a
// fixed number of lights per tile. Each block has a summary and 32 words.
struct Grid {
    static constexpr uint32_t tile=16,slices=128,blockSize=1024,words=33;
    uint32_t columns,rows,blocks,count;
    Grid()=default;
    Grid(uint32_t width,uint32_t height,uint32_t lights)
        : columns(width/tile+(width%tile!=0)),rows(height/tile+(height%tile!=0)),
          blocks(lights/blockSize+(lights%blockSize!=0)),count(lights) {}
    uint32_t slabs() const { return columns+rows+slices; }
    size_t bytes() const { return size_t(slabs())*blocks*words*sizeof(uint32_t); }
};

// CPU input to pack(). Normal addresses are rig*8+face;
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

struct BeamUniform {
    float16 viewProjection;
    Vector4 position, color, tile;
};
struct VehicleUniform {
    int32_t lantern;
    float shadowStrength,padding[2];
    std::array<BeamUniform,8> faces;
};
static_assert(sizeof(VehicleUniform)==912 && offsetof(VehicleUniform,faces)==16);
static_assert(sizeof(BeamUniform)==112 && offsetof(BeamUniform,tile)==96);

inline constexpr uint32_t cloudSamples=128*128;
} // namespace forward_plus

namespace SimulatorSandbox::scene_depth {
    // Lights still use conventional depth. Their receiver matrices stay in
    // [-w,w]; convert only the push constants sent to the caster shaders.
    inline float16 shadow(float16 vp) {
        for(int i=2;i<16;i+=4) vp.v[i]=.5f*(vp.v[i]+vp.v[i+1]);
        return vp;
    }
}
