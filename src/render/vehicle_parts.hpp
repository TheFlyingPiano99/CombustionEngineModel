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
// Per-corner binding flags in the FBX ShaderAndBinding layer.
enum Binding : uint32_t { bodyPaint=1, wingPaint=2, contact=4, rubberTread=8, mudLug=16, spin=32, widen=64 };
}

} // namespace SimulatorSandbox
