#pragma once
#include "lighting.hpp"
#include <span>

namespace SimulatorSandbox::render {
struct Beam {
    Vector3 position,axis,up,color;
    float reach,halfAngle;
    bool headlight;
    Vector4 shadowTile; // pixel origin, side and array layer, assigned by schedule()
    float near_m=.045f;
    Matrix projection(float unit,bool relative=false) const {
        const Vector3 origin=relative ? Vector3{} : position;
        const auto view=MatrixLookAt(origin,Vector3Add(origin,axis),up);
        return MatrixMultiply(view,MatrixPerspective(2*halfAngle,1.,near_m*unit,reach));
    }
};

struct Rig {
    static constexpr uint32_t side=1024;
    Vector3 center{};
    float radius=0;
    bool lantern=false;
    uint32_t count=0;
    std::array<Beam,8> faces{};
    float shadowStrength=1;
    uint64_t id=0;
    uint32_t priority=1;
    uint32_t layer() const { return uint32_t(faces.front().shadowTile.w); }

    void addBeam(Matrix attitude,Vector3 offset,Vector3 axis,Vector3 color,float reach,float halfAngle,bool headlight) {
        auto& beam=faces.at(count);
        beam={Vector3Add(center,Vector3Transform(offset,attitude)),Vector3Transform(axis,attitude),
              Vector3Transform({0,0,1},attitude),color,reach,halfAngle,headlight,{}};
        radius=std::max(radius,reach+Vector3Length(offset));
        ++count;
    }
    bool intersects(Vector3 p,float extent) const {
        const float reach=radius+extent;
        return Vector3DistanceSqr(p,center)<=reach*reach;
    }
};
struct ShadowBudget {
    uint32_t layers,faces;
    uint64_t texels,bytes;
    static constexpr uint64_t layerBytes=uint64_t(Rig::side)*Rig::side*4;
};
struct ShadowStats {
    uint32_t layers=0,faces=0,missed=0,denied=0;
    uint64_t texels=0;
};
// World-space camera. A missing camera requests full coverage for reference replay.
struct Frustum {
    Vector3 eye,forward,right,up;
    float tanX,tanY,padding;
    bool visible(const Rig&) const;
};
ShadowStats schedule(std::vector<Rig>& eligible,std::vector<Rig>& direct,ShadowBudget budget,
                     const Frustum* camera=nullptr,std::span<const uint64_t> residents={});
}
