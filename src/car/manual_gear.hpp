#pragma once
#include <array>

struct ManualGear {
    static constexpr std::array ratios{-6.4f,0.f,6.0f,3.09f,1.71f,1.f};
    int currentGear=0;
    float clutchEngagement=0;
    float ratio(bool low) const { return ratios[currentGear+1]*(low?1.87f:1.f); }
};
