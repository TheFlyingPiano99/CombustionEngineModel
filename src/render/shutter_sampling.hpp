#pragma once

#include <algorithm>
#include <cstdint>

namespace SimulatorSandbox::shutter {
    constexpr uint32_t maxRotorSamples = 256;
    constexpr uint32_t internalSamples = 12;

    struct Samples {
        uint32_t rotor;
        uint32_t internals;
        uint32_t exposureGrid; // keep shutter timing independent of whether the rotor is resolved
    };

    // Preserve the original rotor budget, including the cost estimate for all moving
    // vertices in X-ray. Computing it from the rotor alone could increase its workload.
    constexpr Samples samples(uint32_t rotorVertices, uint32_t internalVertices) {
        constexpr uint32_t vertexBudget = 24'000'000;
        const auto vertices = std::max(rotorVertices + internalVertices, 1u);
        const auto count = std::clamp(vertexBudget / 2 / vertices, 48u, maxRotorSamples);
        return {rotorVertices ? count : 0u, internalVertices ? internalSamples : 0u, count};
    }

    // Keep narrow rolling-shutter windows from falling between the coarser samples.
    constexpr float internalHalfWidth(float width) {
        return std::max(width, 1.5f / (internalSamples - 1));
    }
}
