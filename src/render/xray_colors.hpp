#pragma once
#include <algorithm>
#include <array>
#include "engine/engine_scene_state.hpp"

namespace xray_colors {
    using RGB = std::array<float, 3>;

    inline RGB mix(RGB a, RGB b, float t) {
        for (std::size_t i = 0; i < a.size(); ++i) a[i] += (b[i] - a[i]) * t;
        return a;
    }

    inline constexpr RGB fuel{0.12f, 0.41f, 0.20f};
    inline constexpr RGB fuelMarker{0.52f, 1.0f, 0.38f};

    inline RGB gas(const EngineSceneState<float>::Gas& gas) {
        const auto air = mix({0.62f, 0.80f, 0.95f}, {0.36f, 0.34f, 0.33f}, std::clamp(gas.exhaustFraction, 0.0f, 1.0f));
        const auto charge = mix(air, {0.97f, 0.62f, 0.10f}, std::clamp(8 * gas.fuelFraction, 0.0f, 1.0f));
        return mix(charge, {1.0f, 0.42f, 0.12f}, 0.7f * std::clamp((gas.temperature_K - 900) / 900, 0.0f, 1.0f));
    }

    inline RGB oil(const std::optional<EngineSceneState<float>::Lubrication>& oil) {
        return mix({0.30f, 0.17f, 0.05f}, {0.86f, 0.55f, 0.12f},
                   oil ? std::clamp((oil->temperature_K - 300) / 90, 0.0f, 1.0f) : 0.0f);
    }

    inline RGB coolant(const std::optional<EngineSceneState<float>::Coolant>& coolant) {
        if (coolant && coolant->boiling) return {0.92f, 0.94f, 0.96f};
        return mix({0.14f, 0.36f, 0.86f}, {0.88f, 0.20f, 0.14f},
                   coolant ? std::clamp((coolant->temperature_K - 300) / 90, 0.0f, 1.0f) : 0.0f);
    }

    inline RGB electricalDevice(float voltage, float nominal) {
        if (voltage < 0.05f * nominal) return {0.18f, 0.18f, 0.20f};
        return mix({0.15f, 0.35f, 0.95f}, {1.0f, 0.70f, 0.15f},
                   std::clamp(voltage / nominal, 0.0f, 1.25f) / 1.25f);
    }

    inline constexpr RGB wire{0.58f, 0.65f, 0.73f};
}
