#pragma once
#include "car/catalogue.hpp"
#include <cstdint>
#include "common/geometry.hpp"

namespace SimulatorSandbox {

namespace vehicle_parts {
inline constexpr const char* names[]={"truck","seven","balilla","saloon"};
static_assert(std::size(names)==garage::catalogue.size());
// Shared between the exhaust drawing and the moving smoke emitters.
inline Vector3 tailpipeRim(bool truck,float end,size_t bank) {
    return truck ? Vector3{end,bank ? .486f : -.486f,.506f}
                 : Vector3{end,bank ? .224f : .184f,.24f};
}
inline Vector3 exhaustJoint(bool truck,Vector3 rim) {
    return {truck ? .79f : .45f,rim.y,rim.z};
}
inline constexpr float tailpipeRadius=.031f;
// OM352 collector outlets in the T4's rest pose. Both elbows are
// modelled in chassis metres. Only the upper ends follow the engine.
inline constexpr std::array<Vector3,2> collectorSeats{{{1.17f,-.164f,1.08f},{1.17f,-.226f,1.08f}}};
inline Vector3 exhaustSocket(Vector3 joint) {
    return Vector3Subtract(joint,{.10f,0,0});
}

inline void flexDownpipe(auto& v,Vector3 displacement) {
    // Smooth displacement between the fixed lower bend and the flange.
    // Transform normals by the inverse transpose of that same shear.
    constexpr float bottom=.67f,span=.37f;
    const float t=std::clamp((v.position.z-bottom)/span,0.f,1.f);
    const float slope=6*t*(1-t)/span;
    v.position=Vector3Add(v.position,Vector3Scale(displacement,t*t*(3-2*t)));
    v.normal.z-=slope*Vector3DotProduct(displacement,v.normal)/std::max(.1f,1+slope*displacement.z);
    v.normal=Vector3Normalize(v.normal);
    v.part=0;
}
// Per-corner binding flags in the FBX ShaderAndBinding layer.
enum Binding : uint32_t { bodyPaint=1, wingPaint=2, contact=4, rubberTread=8, mudLug=16, spin=32, widen=64 };
}

} // namespace SimulatorSandbox
