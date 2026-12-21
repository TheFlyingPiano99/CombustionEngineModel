#pragma once
#include <algorithm>
#include <array>
#include <cmath>

// The desk, renderer, blade-element solver and CFD all use these same profiles.
enum class BladeType { standard, paddle, tapered, wooden };
enum class BladeMaterial { aluminium, composite, wood };
enum class SpinnerShape { ogive, rounded, pointed };

inline float spinnerProfile(SpinnerShape shape, float t) {
    if (shape == SpinnerShape::pointed) return 1 - t;
    return std::sqrt(std::max(0.f, 1 - t*t*(shape == SpinnerShape::rounded ? 1.f : t)));
}

// Blade planform shared with the 3D view: chord / tip radius and thickness / chord along r / R.
struct PropellerBladeStation {
    float radiusFraction;
    float chordFraction;
    float thicknessRatio;
};

inline constexpr std::array<PropellerBladeStation, 12> propellerBladeStations{{
    {0.10f, 0.075f, 0.95f}, {0.18f, 0.085f, 0.70f}, {0.26f, 0.125f, 0.36f}, {0.36f, 0.160f, 0.22f},
    {0.48f, 0.178f, 0.15f}, {0.60f, 0.182f, 0.12f}, {0.72f, 0.172f, 0.10f}, {0.82f, 0.152f, 0.085f},
    {0.90f, 0.124f, 0.075f}, {0.95f, 0.096f, 0.07f}, {0.985f, 0.058f, 0.07f}, {1.0f, 0.020f, 0.07f}}};

inline PropellerBladeStation propellerBladeStation(float radiusFraction) {
    const auto& s = propellerBladeStations;
    if (radiusFraction <= s.front().radiusFraction) {
        return s.front();
    }
    for (std::size_t i = 1; i < s.size(); ++i) {
        if (radiusFraction <= s[i].radiusFraction) {
            const float t = (radiusFraction - s[i - 1].radiusFraction) / (s[i].radiusFraction - s[i - 1].radiusFraction);
            return {radiusFraction, s[i - 1].chordFraction + t * (s[i].chordFraction - s[i - 1].chordFraction),
                    s[i - 1].thicknessRatio + t * (s[i].thicknessRatio - s[i - 1].thicknessRatio)};
        }
    }
    return s.back();
}

inline PropellerBladeStation bladeSection(BladeType type, float radius) {
    auto s = propellerBladeStation(radius);
    switch (type) {
    case BladeType::paddle: s.chordFraction *= 1 + .55f * radius * radius; break;
    case BladeType::tapered: s.chordFraction *= 1.07f - .4f * radius; break;
    case BladeType::wooden: s.thicknessRatio *= 1.12f; break;
    default: break;
    }
    return s;
}

// Normal offsets at a fractional chord, shared by the mesh and the 75% drawing.
struct BladeProfile { float camber, halfThickness; };

inline BladeProfile bladeProfile(const PropellerBladeStation& s, float x) {
    const float half = 5 * s.thicknessRatio * (0.2969f * std::sqrt(x) - 0.126f * x - 0.3516f * x * x
                  + 0.2843f * x * x * x - 0.1036f * x * x * x * x);
    const float camber = 0.25f * s.thicknessRatio * 4 * x * (1 - x) * std::min(1.0f, 3 * (s.radiusFraction - 0.1f));
    return {camber, half};
}
