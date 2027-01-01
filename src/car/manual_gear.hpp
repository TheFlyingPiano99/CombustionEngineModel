#pragma once
#include <array>

namespace SimulatorSandbox {

struct ManualGear {
    // Reverse, neutral, four original gears (direct fourth), then
    // progressively closer overdrives for cruising on the road.
    static constexpr std::array ratios{-6.4f,0.f,6.0f,3.09f,1.71f,1.f,.84f,.72f,.62f};
    static constexpr int topGear=int(ratios.size())-2;
    std::array<float,ratios.size()> speeds=ratios;
    int highest=topGear;
    int currentGear=0;
    float clutchEngagement=0;
    float ratio(bool low) const { return speeds[currentGear+1]*(low?1.87f:1.f); }
};

} // namespace SimulatorSandbox
