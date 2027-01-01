#pragma once
#include "ui/primitives.hpp"
#include "render/fbx_model.hpp"
#include <algorithm>
#include <cmath>

namespace SimulatorSandbox {

namespace inventory {
inline Color paintBytes(Vector4 color) {
    const auto byte=[](float c){ return uint8_t(std::clamp(c,0.f,1.f)*255+.5f); };
    return {byte(color.x),byte(color.y),byte(color.z),byte(color.w)};
}
}

} // namespace SimulatorSandbox
