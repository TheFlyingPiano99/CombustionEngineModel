#pragma once
#include "axle.hpp"

namespace SimulatorSandbox {

// Part-time low-range lock, open axle differentials in high range.
// Ring gears, half shafts and tires rotate at wheel speed, not shaft speed.
struct DriveConnection {
    static constexpr float differentialRatio=5.83f;
    static constexpr float ringInertia=2*.5f*11*.125f*.125f;
    static constexpr float halfShaftInertia=4*.5f*6*.022f*.022f;
    static constexpr float shaftInertia=2*13*.043f*.043f;
    bool locked=false,rearOnly=false;
    float finalDrive=differentialRatio;
    float reflected(const std::array<Axle,2>& axles) const {
        float sum=ringInertia+halfShaftInertia;
        for(int a=rearOnly ? 1 : 0;a<2;++a) for(auto& wheel:axles[a].wheels) sum+=wheel.inertia();
        return shaftInertia+sum/(finalDrive*finalDrive);
    }
};

} // namespace SimulatorSandbox
