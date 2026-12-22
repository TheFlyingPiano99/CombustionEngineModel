#pragma once
#include "workshop/breeze.hpp"
#include <algorithm>
#include <array>
#include <cmath>

namespace workshop {
// Incident field of a sheltered harbour. The long waves are residual swell,
// not waves grown by the light breeze over a single canal width.
struct CanalWaves {
    static constexpr float gravity = 9.81f, depth = 1.2f;
    struct Mode {
        float kx, ky, amplitude, phase;
        float k = std::hypot(kx,ky);
        // Finite-depth gravity-capillary dispersion (fresh water).
        float omega = std::sqrt((gravity + .000072f*k*k)*k*std::tanh(k*depth));
        float velocityScale = omega/(k*k*depth);
    };
    static constexpr int swellCount = 3, rippleCount = 5;
    std::array<Mode, swellCount+rippleCount> modes{{
        {.68f,.35f,.013f,0}, {-.44f,1.05f,.008f,1.9f}, {-1.55f,-.32f,.004f,3.8f},
        {-20,33,0,1.1f}, {-14,52,0,3.7f}, {-40,64,0,2.4f}, {-23,102,0,.4f}, {-68,130,0,5.1f}
    }};
    float peakPeriod = 0, significantHeight = 0;

    // USACE Coastal Engineering Manual II-2 fetch-limited growth, using
    // representative upwind distance from mid-canal to the nearest bank/end.
    // These are estimates at very low wind speeds, not measured sea states.
    void drive(Breeze wind, float response) {
        const float speed = std::sqrt(wind.speedSquared());
        const float friction = speed*std::sqrt(.001f*(1.1f+.035f*speed));
        const float fetch = speed > 0 ? speed/std::max(std::abs(wind.x)/44, std::abs(wind.y)/155) : 0;
        peakPeriod = std::min(.751f*std::cbrt(fetch*friction/(gravity*gravity)),239.8f*friction/gravity);
        significantHeight = std::min(.0413f*friction*std::sqrt(fetch/gravity),211.5f*friction*friction/gravity);
        // Shift energy between fixed travelling modes. Changing k or
        // multiplying time by a varying frequency would teleport the crests.
        std::array<float,rippleCount> weights{};
        float sum = 0;
        for (int i=0;i<rippleCount;++i) {
            const auto& m=modes[swellCount+i];
            const float ratio = m.omega*peakPeriod/6.2831853f;
            const float along = std::max(0.f,(wind.x*m.kx+wind.y*m.ky)/m.k);
            const float offset = (ratio-1)/.18f;
            weights[i] = along*along*std::exp(-.5f*offset*offset);
            sum += weights[i];
        }
        // Hs = 4 sigma, variance = sum(a²/2). Relax energy over time.
        for (int i=0;i<rippleCount;++i) {
            auto& a=modes[swellCount+i].amplitude;
            const float energy = sum>0 ? significantHeight*significantHeight*weights[i]/(8*sum) : 0;
            a=std::sqrt(std::lerp(a*a,energy,response));
        }
    }
};
}
