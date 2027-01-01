#pragma once
#include "common/geometry.hpp"
#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <cstdint>
#include <numbers>
#include <optional>

namespace SimulatorSandbox {

namespace bridge_layout {
inline Vector2 direction(Vector2 a,Vector2 b) { return Vector2Normalize(Vector2Subtract(b,a)); }
inline Vector2 normal(Vector2 v) { return {-v.y,v.x}; }
inline float cross(Vector2 a,Vector2 b) { return a.x*b.y-a.y*b.x; }

// One shared cross-section in local metres. Every run (including a
// reversed bank approach) owns exactly the same vertices at a join.
struct Ring {
    Vector2 p,forward;
    float z,half,grade,bank=0;

    Vector2 offset(float y) const { return Vector2Add(p,Vector2Scale(normal(forward),y)); }
    Ring reverse() const { return {p,Vector2Negate(forward),z,half,-grade,-bank}; }
    Ring blend(const Ring& b,float t) const {
        if(t<=0) return *this;
        if(t>=1) return b;
        return {Vector2Lerp(p,b.p,t),Vector2Normalize(Vector2Lerp(forward,b.forward,t)),
                std::lerp(z,b.z,t),std::lerp(half,b.half,t),std::lerp(grade,b.grade,t),std::lerp(bank,b.bank,t)};
    }

    // Two vec4s per instance, like the track sweep. Heading, cm half
    // width and two gradients. Bias the high field to avoid Inf, NaN
    // and denormals in the vertex buffer. See bridgeRing in scenery.vert.
    static constexpr float step=std::numbers::pi_v<float>/1024.f;
    Vector4 pack(float u) const {
        const unsigned yaw=unsigned(std::lround(std::atan2(forward.y,forward.x)/step))&2047u;
        const unsigned w=unsigned(std::clamp(std::lround(half*100),0L,1023L));
        const auto slope=[](float v){ return unsigned(16+std::clamp(std::lround(v*125),-14L,14L)); };
        return {p.x*u,p.y*u,z*u,std::bit_cast<float>(yaw|(w<<11)|(slope(grade)<<21)|(slope(bank)<<26))};
    }
    static Ring unpack(Vector4 v,float u) {
        const auto bits=std::bit_cast<std::uint32_t>(v.w);
        const float yaw=float(bits&2047)*step;
        return {{v.x/u,v.y/u},{std::cos(yaw),std::sin(yaw)},v.z/u,float((bits>>11)&1023)*.01f,
                (int((bits>>21)&31)-16)*.008f,(int(bits>>26)-16)*.008f};
    }
};

struct Strip {
    Ring a,b;
    template<class Instance> Instance pack(float u) const { return {a.pack(u),b.pack(u)}; }
    static Strip unpack(const auto& item,float u) {
        return {Ring::unpack(item.positionAngle,u),Ring::unpack(item.sizeTint,u)};
    }
    // Chord proxy for narrow barrier contacts; never used for tire support.
    template<class Instance> Instance bounds(float u,float halfHeight) const {
        const auto mid=Vector2Lerp(a.p,b.p,.5f),d=Vector2Subtract(b.p,a.p);
        const float length=Vector2Length(d);
        return {{mid.x*u,mid.y*u,(.5f*(a.z+b.z)+halfHeight)*u,std::atan2(d.y,d.x)},
                {.5f*length*u,std::max(a.half,b.half)*u,std::abs(halfHeight)*u,
                 length>.001f ? (b.z-a.z)/length : 0.f}};
    }
};

// Precompute only nearby strips. Test exactly the two top triangles
// drawn by quad(), including the outside wedge of a curved approach.
struct ContactDeck {
    std::array<Vector2,4> v;
    std::array<float,4> z;
    Vector2 low,high;
    explicit ContactDeck(const Strip& s)
        : v{s.a.offset(-s.a.half),s.b.offset(-s.b.half),s.b.offset(s.b.half),s.a.offset(s.a.half)},
          z{s.a.z-s.a.half*s.a.bank,s.b.z-s.b.half*s.b.bank,
            s.b.z+s.b.half*s.b.bank,s.a.z+s.a.half*s.a.bank},low(v[0]),high(v[0]) {
        for(auto p:v) {
            low=Vector2Min(low,p);
            high=Vector2Max(high,p);
        }
    }
    std::optional<float> height(Vector2 p) const {
        constexpr float tol=.002f;
        if(p.x<low.x-tol || p.x>high.x+tol || p.y<low.y-tol || p.y>high.y+tol) return {};
        const auto r=Vector2Subtract(p,v[0]);
        for(int i:{1,2}) {
            const auto x=Vector2Subtract(v[i],v[0]),y=Vector2Subtract(v[i+1],v[0]);
            const float det=cross(x,y);
            if(std::abs(det)<1e-6f) continue;
            const float a=cross(r,y)/det,b=cross(x,r)/det;
            if(a>=-tol && b>=-tol && a+b<=1+tol)
                return z[0]+a*(z[i]-z[0])+b*(z[i+1]-z[0]);
        }
        return {};
    }
};
} // namespace bridge_layout

} // namespace SimulatorSandbox
