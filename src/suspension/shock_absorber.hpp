#pragma once
#include <algorithm>

struct ShockAbsorber {
    float springConstant_N_per_m=59000, dampingCoefficient_Ns_per_m=4200;
    static constexpr float restLength_m=.48f, mass_kg=6;
    static constexpr float momentOfInertia_kgm2=mass_kg*restLength_m*restLength_m/12;
    float currentLength_m=restLength_m;
    float load(float travel,float rate) {
        currentLength_m=restLength_m-travel;
        return springConstant_N_per_m*travel + dampingCoefficient_Ns_per_m*rate*(rate>0?.77f:1.2f)
             + 420000*std::max(0.f,travel-.24f)+260000*std::min(0.f,travel+.075f);
    }
};
