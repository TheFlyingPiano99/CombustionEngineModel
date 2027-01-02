#pragma once
#include <algorithm>

namespace SimulatorSandbox {

struct ShockAbsorber {
    float springConstant_N_per_m=59000, dampingCoefficient_Ns_per_m=4200;
    static constexpr float restLength_m=.48f, mass_kg=6;
    static constexpr float momentOfInertia_kgm2=mass_kg*restLength_m*restLength_m/12;
    float currentLength_m=restLength_m;
    float load(float travel,float rate) {
        currentLength_m=restLength_m-travel;
        // Progressive damping as the bump stop engages. A hard landing
        // should spend its energy in the damper, not wind up the stop.
        const float endStop=std::clamp((travel-.16f)/.08f,0.f,1.f);
        const float damping=rate>0 ? .77f*dampingCoefficient_Ns_per_m+8000*endStop :
                                    1.2f*dampingCoefficient_Ns_per_m+16000*endStop;
        return springConstant_N_per_m*travel + damping*rate
             + 420000*std::max(0.f,travel-.24f)+260000*std::min(0.f,travel+.075f);
    }
};

} // namespace SimulatorSandbox
