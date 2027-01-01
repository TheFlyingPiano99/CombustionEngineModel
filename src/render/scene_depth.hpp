#pragma once
#include "common/geometry.hpp"
#include <algorithm>
#include <cmath>

namespace SimulatorSandbox::scene_depth {
    // Both frusta share a D32 attachment. Reversed Z keeps fine precision at
    // distance; the far pass uses the small floats below the near pass. On
    // fixed-point devices distribute the codes evenly and split much sooner.
    struct Partition {
        float split_m, boundary;
    };
    constexpr Partition floating{3200.f, 1.f/65536};
    constexpr Partition fixed{384.f, .5f};

    struct Flight {
        float near_m,split_m,far_m,groundRadius_m,cloudRadius_m;
    };
    // Slant range to the limb, measured from sea level rather than the
    // local terrain origin. The factored form also works at low altitude.
    inline float horizon(float seaHeight) {
        constexpr float earth=6371000;
        const float h=std::max(0.f,seaHeight);
        return std::sqrt(h*(2*earth+h));
    }
    inline Flight flight(Partition base,float altitude,float meshRadius,float nearGround,float datum=0) {
        const float h=std::max(0.f,altitude);
        // The spherical backdrop covers the horizon even from an aircraft.
        // Only the cloud pass fades at 1/1.2 of its reach. Leave the local
        // mesh, scenery and their LOD bands independent of this far limit.
        const float limb=1.2f*horizon(altitude+datum);
        const float radius=std::max(meshRadius,limb);
        const float nearPlane=std::max(nearGround,(h-10000)*.05f);
        const float split=std::max(base.split_m,700*std::floor(std::max(0.f,h-9000)/1000));
        const float clouds=std::max(.5f*meshRadius,limb);
        return {nearPlane,split,std::max(h+radius+12000,h+1.25f*meshRadius),radius,clouds};
    }

    // Every local camera supplies the same physical inputs in metres.
    // Zoom, vehicle origin and camera mode are deliberately not inputs.
    struct LocalView {
        float altitude_m, datum_m, meshRadius_m;
        static constexpr float space_m=80000;

        float horizonRatio() const { return horizon(altitude_m+datum_m)/meshRadius_m; }
        float aerialAltitude_m() const {
            // Prime spherical tiles before the local mesh starts fading.
            return horizonRatio()>=.5f ? altitude_m+datum_m : 0.f;
        }
        float groundDistance_m(const auto& sampleGround_m) const {
            // The local mesh may no longer be resident from high altitude.
            return altitude_m>12000 ? altitude_m : std::max(1.f,altitude_m-sampleGround_m());
        }
        float lookahead_m(float speed_m_s) const {
            return std::min({3.f*speed_m_s,std::max(1800.f,.4f*speed_m_s),.55f*meshRadius_m});
        }
        Flight planes(Partition base,float unitsPerMeter) const {
            auto result=flight(base,altitude_m,meshRadius_m,.25f/unitsPerMeter,datum_m);
            // Keep the entire horizontal fade inside the frustum, even
            // below the local datum or at latitudes with narrow tiles.
            const float reach=std::max(64000.f/unitsPerMeter,1.25f*meshRadius_m);
            result.far_m=std::max(result.far_m,reach+std::abs(altitude_m));
            return result;
        }
    };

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

    // For positions already relative to the eye. Do not recover the
    // reverse-Z constant by multiplying a rounded VP by a distant eye.
    inline Matrix eyeRelative(Matrix vp,float nearPlane,float farPlane) {
        vp.m12=vp.m13=vp.m15=0;
        return projection(vp,nearPlane,farPlane);
    }

    // Lights still use conventional depth. Their receiver matrices stay in
    // [-w,w]; convert only the push constants sent to the caster shaders.
    inline float16 shadow(float16 vp) {
        for(int i=2;i<16;i+=4) vp.v[i]=.5f*(vp.v[i]+vp.v[i+1]);
        return vp;
    }
}
