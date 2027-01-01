#pragma once
#include "common/linearalgebra.hpp"

namespace SimulatorSandbox {

// Keep the rig's public names bound to the shared types and operations.
namespace character {
    using linearalgebra::Vec3;
    using linearalgebra::Quat;
    using linearalgebra::Transform;
    using linearalgebra::Mat4;

    using linearalgebra::dot;
    using linearalgebra::cross;
    using linearalgebra::length;
    using linearalgebra::normalize;
    using linearalgebra::lerp;
    using linearalgebra::axisAngle;
    using linearalgebra::rotateX;
    using linearalgebra::rotateY;
    using linearalgebra::rotateZ;
    using linearalgebra::fromTo;
    using linearalgebra::slerp;
}

} // namespace SimulatorSandbox
