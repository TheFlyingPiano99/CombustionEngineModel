#pragma once
#include <array>
#include <cmath>
#include <cstdint>
#include "common/geometry.hpp"

namespace SimulatorSandbox::sun_shadow {
    // The local lights retain the original square. All cascades together
    // add one strip (8 MiB at D32), independent of the streamed world.
    constexpr uint32_t atlasWidth = 2048;
    constexpr uint32_t atlasHeight = atlasWidth + 1024;

    struct Level {
        uint32_t x, side;
        float radius,casterPadding;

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

    constexpr auto levels(float unit,bool highFrameRate=false) {
        return std::array{
            Level{0,    1024,  24*unit,240*unit},
            Level{1024,  640, 120*unit,240*unit},
            // Keep the 24 m and 120 m maps intact. At the higher frame
            // target, fade the coarsest map over 192–240 m instead of
            // 480–600 m. Preserve off-screen caster padding at low sun.
            Level{1664,  384, (highFrameRate?240:600)*unit,240*unit}
        };
    }
}
