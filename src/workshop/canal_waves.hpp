#pragma once
#include "workshop/breeze.hpp"
#include <algorithm>
#include <array>
#include <cmath>

namespace SimulatorSandbox {

namespace workshop {
// Fixed bearings cover the full compass. Wind redistributes energy instead
// of rotating the field about the origin when a weather update arrives.
struct CanalWaves {
    static constexpr float gravity = 9.81f, depth = 1.2f;
    struct Mode {
        float kx, ky, amplitude, phase;
        float k = std::hypot(kx,ky);
        // Finite-depth gravity-capillary dispersion (fresh water).
        float omega = std::sqrt((gravity + .000072f*k*k)*k*std::tanh(k*depth));
        float velocityScale = omega/(k*k*depth);
        float depthGain = 1;
    };
    static constexpr int swellCount = 3, rippleCount = 5;
    std::array<Mode, swellCount+rippleCount> modes{{
        {.68f,.35f,.013f,0}, {-.88f,.72f,.008f,1.9f}, {-.18f,-1.55f,.004f,3.8f},
        {-20,33,0,1.1f}, {-42,-11,0,3.7f}, {-6,-54,0,2.4f}, {48,-20,0,.4f}, {33,34,0,5.1f}
    }};
    float peakPeriod = 0, significantHeight = 0;

    float waterDepth=0;
    CanalWaves() { setDepth(depth,0); }
    void setDepth(float meters,double clock) {
        if(!std::isfinite(meters)) return;
        meters=std::clamp(meters,.25f,100.f);
        if(meters==waterDepth) return;
        waterDepth=meters;
        for(auto& m:modes) {
            const float dispersion=std::tanh(m.k*meters);
            const float omega=std::sqrt((gravity+.000072f*m.k*m.k)*m.k*dispersion);
            // Preserve the phase at this instant even for Unix-epoch time.
            m.phase=float(std::remainder(m.phase+(double(omega)-m.omega)*clock,6.283185307179586));
            m.omega=omega;
            m.velocityScale=omega/(m.k*m.k*std::min(meters,4.f));
            m.depthGain=std::sqrt(dispersion)*(.55f+.65f*(1-std::exp(-.32f*meters)));
        }
    }

    // Fetch-limited growth with exposure estimated from water depth.
    void drive(Breeze wind, float response) {
        const float speed = std::sqrt(wind.speedSquared());
        const float friction = speed*std::sqrt(.001f*(1.1f+.035f*speed));
        const float fetch = std::clamp(90*waterDepth,20.f,5000.f);
        peakPeriod = std::min(.751f*std::cbrt(fetch*friction/(gravity*gravity)),239.8f*friction/gravity);
        significantHeight = std::min(.0413f*friction*std::sqrt(fetch/gravity),211.5f*friction*friction/gravity);
        // Local wind sea, not a permanent background wave in a still canal.
        const float exposure=std::min(speed,1.f);
        constexpr float swell[]={.013f,.008f,.004f};
        for(int i=0;i<swellCount;++i) {
            auto& m=modes[i];
            const float along=std::max(0.f,(wind.x*m.kx+wind.y*m.ky)/m.k);
            const float windSea=std::min(.17f,.0016f*along*along);
            m.amplitude=std::lerp(m.amplitude,exposure*swell[i]+windSea,response);
        }
        // Shift energy between fixed travelling modes. Changing k or
        // multiplying time by a varying frequency would teleport the crests.
        std::array<float,rippleCount> weights{};
        float sum = 0;
        for (int i=0;i<rippleCount;++i) {
            const auto& m=modes[swellCount+i];
            const float ratio = m.omega*std::min(peakPeriod,.35f)/6.2831853f;
            const float along = std::max(0.f,(wind.x*m.kx+wind.y*m.ky)/m.k);
            const float offset = (ratio-1)/.18f;
            weights[i] = along*along*std::exp(-.5f*offset*offset);
            sum += weights[i];
        }
        // Hs = 4 sigma, variance = sum(a²/2). Relax energy over time.
        for (int i=0;i<rippleCount;++i) {
            auto& a=modes[swellCount+i].amplitude;
            const float rippleHeight=std::min(.021f,significantHeight);
            const float energy = sum>0 ? rippleHeight*rippleHeight*weights[i]/(8*sum) : 0;
            a=std::sqrt(std::lerp(a*a,energy,response));
        }
    }
};
}

} // namespace SimulatorSandbox
