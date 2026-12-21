#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <numbers>

// The desk, renderer, blade-element solver and CFD all use these same profiles.
enum class BladeType { standard, paddle, tapered, wooden };
enum class BladeMaterial { aluminium, composite, wood };
enum class SpinnerShape { ogive, rounded, tapered, none };

// Length per base radius and taper of the squared profile. Keeping taper
// below one gives even the long nose a round tip, not a conical cusp.
struct SpinnerProfile {
    float aspect, taper;
    float radius(float t) const {
        return std::sqrt(std::max(0.f, (1-t*t)*(1-taper*t*t)));
    }
    // -r dr/dt stays finite at the pole. Used for smooth surface normals.
    float normalX(float t) const { return t*(1+taper-2*taper*t*t); }
};

inline constexpr SpinnerProfile spinnerProfile(SpinnerShape shape) {
    switch (shape) {
    case SpinnerShape::rounded: return {1.26f, .20f};
    case SpinnerShape::ogive:   return {1.55f, .54f};
    case SpinnerShape::tapered: return {1.85f, .86f};
    default: return {0, 0};
    }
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

// All dimensions relative to tip radius. The root must turn inside the opening at
// any collective angle, and adjacent ferrules must leave a web of casing between them.
struct PropellerHub {
    float radius, bore, halfWidth, rear, drumRadius;
    float outerRadius(SpinnerShape shape) const { return shape == SpinnerShape::none ? drumRadius : radius; }
    bool integralWood, variablePitch;

    // Axial steps forward of the barrel face, in barrel radii. The fixed
    // stack is a flange, washer, nut and shaft end. A variable hub carries
    // a pitch cylinder, its two flanges and an end cover instead.
    struct Step { float end, radius; };
    std::array<Step, 5> bareProfile() const {
        if (variablePitch)
            return {{{.10f, .94f}, {.18f, .60f}, {.50f, .50f}, {.57f, .57f}, {.64f, .46f}}};
        const float base = integralWood ? .14f : .10f;
        return {{{base, integralWood ? .76f : .92f}, {base+.05f, .38f}, {base+.21f, .30f},
                 {base+.26f, .18f}, {base+.28f, .15f}}};
    }
    float boltCircle() const { return integralWood ? .589f : .76f; }
    int boltCount() const { return variablePitch ? 8 : 6; }

    float rootRadius() const { return bore * (integralWood ? 1.f : .76f); }
    float rootStation() const { return radius + (integralWood ? 0.f : .012f); }
    float shoulderStation() const { return std::max(.18f, rootStation() + .036f); }
};

inline PropellerHub propellerHub(unsigned count, BladeType type, float chordScale,
                                 BladeMaterial material, bool variable) {
    const bool wood = material == BladeMaterial::wood && !variable;
    const auto root = bladeSection(type, .18f);
    const float desired = .54f * root.chordFraction * chordScale * std::sqrt(root.thicknessRatio / .70f);
    const float spacing = std::sin(std::numbers::pi_v<float> / float(std::max(2u, count)));
    const float radius = std::clamp(desired / (.84f * spacing), wood ? .11f : .15f, .18f);
    const float bore = std::min({desired, .84f * radius * spacing, .063f});
    const float half = std::max(wood ? .054f : .060f, bore + .008f);
    // The bare mechanism only has to carry the roots, not fill the fairing.
    // Keep room for the radial arms even with eight closely spaced blades.
    const float drum = wood ? radius : std::max({variable ? .093f : .082f, 1.56f*bore, .89f*bore/spacing});
    return {radius, bore, half, std::max(.076f, half + .009f), drum, wood, variable};
}

// Normal offsets at a fractional chord, shared by the mesh and the 75% drawing.
struct BladeProfile { float camber, halfThickness; };

inline BladeProfile bladeProfile(const PropellerBladeStation& s, float x) {
    const float half = 5 * s.thicknessRatio * (0.2969f * std::sqrt(x) - 0.126f * x - 0.3516f * x * x
                  + 0.2843f * x * x * x - 0.1036f * x * x * x * x);
    const float camber = 0.25f * s.thicknessRatio * 4 * x * (1 - x) * std::min(1.0f, 3 * (s.radiusFraction - 0.1f));
    return {camber, half};
}
