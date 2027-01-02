#pragma once
#include "lighting.hpp"
#include <span>

namespace SimulatorSandbox::render {

// The owner and mount survive admission, shadow scheduling and GPU compaction.
// A packed rig/face address is valid only for this submission.
struct LightId {
    uint64_t owner;
    uint32_t domain,mount;
    bool operator==(const LightId&) const=default;
};
enum class Profile : uint8_t {lamp,flame,lantern,spot,lowBeam};
enum class Receiver : uint8_t {opaque=1,glass=2,smoke=4,character=8,propeller=16,water=32};
struct LocalLight {
    LightId id;
    Vector4 sphere;
    Vector3 position,direction,color;
    float range,halfAngle,shadowStrength;
    Profile profile;
    uint32_t source;

    // These are the two fixed receiver masks in clusteredLight. The shader
    // derives the same distinction from the two reserved source addresses.
    uint8_t receivers() const {
        constexpr uint8_t surfaces=uint8_t(Receiver::opaque)|uint8_t(Receiver::glass)|uint8_t(Receiver::smoke)|
                                   uint8_t(Receiver::character)|uint8_t(Receiver::propeller);
        return profile==Profile::lamp || profile==Profile::flame ? surfaces : surfaces|uint8_t(Receiver::water);
    }
    bool receives(Receiver r) const { return (receivers() & uint8_t(r))!=0; }
    bool castsShadow() const { return shadowStrength>0; }
    bool point() const { return profile==Profile::lantern || profile==Profile::flame; }
};
struct Beam {
    Vector3 position,axis,up,color;
    float reach,halfAngle;
    bool headlight;
    Vector4 shadowTile; // pixel origin, side and array layer, assigned by schedule()
    float near_m=.045f;
    uint32_t mount=0;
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
    uint32_t priority=1,domain=0;
    uint32_t layer() const { return uint32_t(faces.front().shadowTile.w); }

    void addBeam(Matrix attitude,Vector3 offset,Vector3 axis,Vector3 color,float reach,float halfAngle,bool headlight) {
        auto& beam=faces.at(count);
        beam={Vector3Add(center,Vector3Transform(offset,attitude)),Vector3Transform(axis,attitude),
              Vector3Transform({0,0,1},attitude),color,reach,halfAngle,headlight,{}};
        beam.mount=count;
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
    uint32_t invalid=0,layerLimit=0,byteLimit=0,faceLimit=0,texelLimit=0,allocationFailures=0;

    // Reserve a whole update or leave both counters untouched.
    bool charge(ShadowBudget& budget,uint32_t count,uint64_t pixels) {
        if(count>budget.faces) { ++faceLimit; ++denied; return false; }
        if(pixels>budget.texels) { ++texelLimit; ++denied; return false; }
        budget.faces-=count;
        budget.texels-=pixels;
        return true;
    }
};
// World-space camera. A missing camera requests full coverage for reference replay.
struct Frustum {
    Vector3 eye,forward,right,up;
    float tanX,tanY,padding;
    bool visible(const Rig&) const;
};
ShadowStats schedule(std::vector<Rig>& eligible,std::vector<Rig>& direct,ShadowBudget budget,
                     const Frustum* camera=nullptr,std::span<const uint64_t> residents={},ShadowStats initial={});
}
