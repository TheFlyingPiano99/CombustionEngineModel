#pragma once
#include <array>
#include <cmath>
#include <cstdint>
#include "common/geometry.hpp"
#include "workshop/test_stand.hpp"

namespace SimulatorSandbox::sun_shadow {
    // The local lights retain the original square. All cascades together
    // add one strip (8 MiB at D32), independent of the streamed world.
    constexpr uint32_t atlasWidth = 2048;
    constexpr uint32_t atlasHeight = atlasWidth + 1024;
    constexpr float casterPadding = 240 * test_stand::unitsPerMeter;

    struct Level {
        uint32_t x, side;
        float radius;

        float halfDepth() const { return radius + casterPadding; }

        // Only receivers within the camera sphere sample this tile. Extend
        // that sphere towards the sun to retain off-screen shadow casters.
        bool casts(Vector3 delta, Vector3 sun, float extent) const {
            const float along = Vector3DotProduct(delta, sun);
            const float reach = radius + extent;
            return along >= -reach && along <= halfDepth() + extent &&
                   Vector3LengthSqr(delta) - along*along <= reach*reach;
        }

        Matrix projection(Vector3 eye, Vector3 sun) const {
            // Build the rotation near the origin, not by subtracting two
            // distant world positions. Lock translations to whole texels.
            const Vector3 up = sun.z > .98f ? Vector3{0,1,0} : Vector3{0,0,1};
            auto view = MatrixLookAt(sun, {}, up);
            const auto offset = Vector3Transform(eye, view);
            const float texel = 2*radius/side;
            view.m12 -= std::round(offset.x/texel)*texel;
            view.m13 -= std::round(offset.y/texel)*texel;
            view.m14 -= offset.z + halfDepth();
            return MatrixMultiply(view, MatrixOrtho(-radius,radius,-radius,radius,0,2*halfDepth()));
        }
    };

    constexpr std::array levels{
        Level{0,    1024,  24 * test_stand::unitsPerMeter},
        Level{1024,  640, 120 * test_stand::unitsPerMeter},
        Level{1664,  384, 600 * test_stand::unitsPerMeter}
    };
}
