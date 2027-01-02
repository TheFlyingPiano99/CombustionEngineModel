#pragma once
#include "common/geometry.hpp"

namespace SimulatorSandbox::inventory {
struct Pose {
    Vector2 center;  // canvas coordinates, down positive
    float scale;     // pixels per model unit
    float depth=0;   // reversed-Z bias for objects on the ring
};
}
