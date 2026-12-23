#pragma once
#include <raymath.h>

namespace scene_depth {
    // Both frusta share a D32 attachment. Reversed Z keeps fine precision at
    // distance; the far pass uses the small floats below the near pass. On
    // fixed-point devices distribute the codes evenly and split much sooner.
    struct Partition {
        float split_m, boundary;
    };
    constexpr Partition floating{3200.f, 1.f/65536};
    constexpr Partition fixed{384.f, .5f};

    // Preserve the exact same x, y and w rows for both passes. Vulkan clip
    // space is [0,w]. Form z directly, not by subtracting two nearly equal
    // large floats in the vertex shader. w is forward distance in scene units.
    inline Matrix projection(Matrix vp, float nearPlane, float farPlane) {
        const float k=nearPlane/(farPlane-nearPlane);
        vp.m2=-k*vp.m3;
        vp.m6=-k*vp.m7;
        vp.m10=-k*vp.m11;
        vp.m14=k*(farPlane-vp.m15);
        return vp;
    }

    // Lights still use conventional depth. Their receiver matrices stay in
    // [-w,w]; convert only the push constants sent to the caster shaders.
    inline float16 shadow(float16 vp) {
        for(int i=2;i<16;i+=4) vp.v[i]=.5f*(vp.v[i]+vp.v[i+1]);
        return vp;
    }
}
