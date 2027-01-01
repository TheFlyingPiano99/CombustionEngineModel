#pragma once
#include "layout/propeller_drawings.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <numbers>

namespace SimulatorSandbox {

// The desk, renderer, blade-element solver and CFD all use these same profiles.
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
    float axis = .35f;
    float angle_deg = 0, designLift = 0;
    BladeType drawing = BladeType::standard;
    unsigned inner = 0;
    float blend = 0;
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
    const auto plan = prop_drawing::get(type);
    const auto rows = plan.stations;
    if (!rows.empty()) {
        const float R = plan.diameter / 2, r = radius * R;
        unsigned j = 1;
        while (j+1 < rows.size() && rows[j].radius < r) ++j;
        const auto& a = rows[j-1];
        const auto& b = rows[j];
        const float t = std::clamp((r-a.radius)/(b.radius-a.radius), 0.f, 1.f);
        float chord = std::lerp(a.chord, b.chord, t);
        float axis = std::lerp(a.axis*a.chord, b.axis*b.chord, t);
        if (r > b.radius) {
            // Round the last few percent around the displaced section centre.
            const float q = std::min(1.f, (r-b.radius)/(R-b.radius));
            chord *= std::sqrt(std::max(.0001f, 1-q*q));
            axis += .5f*(chord-b.chord);
        }
        return {radius, chord/R, std::lerp(a.thickness,b.thickness,t), axis/chord,
                std::lerp(a.angle,b.angle,t), std::lerp(a.lift,b.lift,t), type, j-1, t};
    }
    if (type == BladeType::marine) {
        // Broad swept ear, rounded outer edge and reinforced shank.
        const float t = std::clamp((radius-.16f)/.84f,0.f,1.f);
        return {radius, .58f*std::sqrt(std::max(.001f,1-std::pow((t-.42f)/.58f,2.f))),
                .21f-.16f*t, .57f-.40f*t*t};
    }
    auto s = propellerBladeStation(radius);
    switch (type) {
    case BladeType::paddle: s.chordFraction *= 1 + .55f * radius * radius; break;
    case BladeType::tapered: s.chordFraction *= 1.07f - .4f * radius; break;
    case BladeType::wooden: s.thicknessRatio *= 1.12f; break;
    default: break;
    }
    return s;
}

// Collective changes turn the entire measured blade, preserving its built-in twist.
template<class T>
T bladeAngle(const PropellerBladeStation& section, T pitchRatio) {
    constexpr T pi = std::numbers::pi_v<T>;
    if (section.drawing == BladeType::standard)
        return std::atan(pitchRatio / (pi*T(section.radiusFraction)));
    const float datum = bladeSection(section.drawing, .75f).angle_deg;
    return std::atan(pitchRatio / (pi*T(.75))) + T(section.angle_deg - datum)*pi/T(180);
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
                                 BladeMaterial material, bool variable, bool socketedWood = false) {
    if (type == BladeType::marine)
        return {.19f,.058f,.17f,.21f,.19f,false,variable};
    const bool wood = material == BladeMaterial::wood && !variable && !socketedWood;
    // The drawing begins outside the socket. Keep the circular shank independent
    // of the wide inner airfoil so it can still fit a multi-blade barrel.
    const auto root = bladeSection(prop_drawing::get(type).stations.empty() ? type : BladeType::standard, .18f);
    const float desired = .54f * root.chordFraction * chordScale * std::sqrt(root.thicknessRatio / .70f);
    const float spacing = std::sin(std::numbers::pi_v<float> / float(std::max(2u, count)));
    const auto plan = prop_drawing::get(type);
    const bool navyBoss = wood && plan.material == BladeMaterial::wood;
    // TR 301: 9-inch boss, 6 1/8 inches thick. Open up the pattern if extra roots need it.
    const float base = navyBoss ? 9.f/plan.diameter : wood ? .11f : .15f;
    const float radius = std::clamp(desired / (.84f * spacing), base, .18f);
    const float bore = std::min({desired, .84f * radius * spacing, .063f});
    const float half = std::max(navyBoss ? 6.125f/plan.diameter : wood ? .054f : .060f, bore + .008f);
    // The bare mechanism only has to carry the roots, not fill the fairing.
    // Keep room for the radial arms even with eight closely spaced blades.
    const float drum = wood ? radius : std::max({variable ? .093f : .082f, 1.56f*bore, .89f*bore/spacing});
    return {radius, bore, half, std::max(.076f, half + .009f), drum, wood, variable};
}

// Keep the actual section stations in the loft and integrate on the same intervals.
struct BladeSpans {
    std::array<float, 18> radii{};
    std::size_t count = 0;
    float operator[](std::size_t k) const { return radii[k]; }
    std::size_t size() const { return count; }
};

inline BladeSpans bladeSpans(BladeType type) {
    BladeSpans spans;
    const auto plan = prop_drawing::get(type);
    if (plan.stations.empty()) {
        for (auto s : propellerBladeStations) spans.radii[spans.count++] = s.radiusFraction;
        if (type == BladeType::marine) {
            spans.radii[0]=.19f;
            spans.radii[1]=.238f;
        }
    } else {
        spans.radii[spans.count++] = .1f;
        spans.radii[spans.count++] = .18f;
        for (auto s : plan.stations) spans.radii[spans.count++] = 2*s.radius/plan.diameter;
        const float last = spans[spans.count-1];
        for (float t : {.5f, .85f, .97f, 1.f}) spans.radii[spans.count++] = std::lerp(last, 1.f, t);
    }
    return spans;
}

// Normal offsets at a fractional chord, shared by the mesh and the 75% drawing.
struct BladeProfile { float camber, halfThickness, halfShift = 0; };

inline BladeProfile bladeProfile(const PropellerBladeStation& s, float x) {
    if (s.drawing == BladeType::naca10) {
        const auto& table = prop_drawing::foil;
        unsigned j = 1;
        while (j+1 < std::size(table) && x > table[j].x) ++j;
        const auto& a = table[j-1];
        const auto& b = table[j];
        const float t = (x-a.x)/(b.x-a.x);
        const float slope = std::lerp(a.slope,b.slope,t)*s.designLift;
        const float h = std::lerp(a.half,b.half,t)*s.thicknessRatio / (9*std::sqrt(1+slope*slope));
        return {std::lerp(a.mean,b.mean,t)*s.designLift/100, h, -slope*h};
    }
    if (s.drawing != BladeType::standard) {
        const auto rows = prop_drawing::get(s.drawing).stations;
        const auto& data = s.drawing == BladeType::navyB ? prop_drawing::b :
                           s.drawing == BladeType::navyI ? prop_drawing::i : prop_drawing::d;
        const auto& grid = prop_drawing::woodX;
        unsigned j = 1;
        while (j+1 < std::size(grid) && x > grid[j]) ++j;
        const float t = (x-grid[j-1])/(grid[j]-grid[j-1]);
        const auto surface = [&](bool lower) {
            const auto offset = [&](unsigned k) {
                if (lower && k >= 2) return 0.f;
                const auto& row = lower ? data.lower[k] : data.upper[k];
                return std::lerp(row[j-1],row[j],t) / (1000*rows[k].chord);
            };
            return std::lerp(offset(s.inner),offset(s.inner+1),s.blend);
        };
        const float up = surface(false), down = surface(true);
        return { .5f*(up-down), .5f*(up+down) };
    }
    const float half = 5 * s.thicknessRatio * (0.2969f * std::sqrt(x) - 0.126f * x - 0.3516f * x * x
                  + 0.2843f * x * x * x - 0.1036f * x * x * x * x);
    const float camber = 0.25f * s.thicknessRatio * 4 * x * (1 - x) * std::min(1.0f, 3 * (s.radiusFraction - 0.1f));
    return {camber, half};
}

// Polygon integral in chord units, including the 16-series normal offsets.
inline float sectionArea(const PropellerBladeStation& s) {
    float area = 0, lastX = 0;
    BladeProfile prev{};
    const auto strip = [&](float x) {
        const auto next = bladeProfile(s, x);
        area += (next.halfThickness+prev.halfThickness)*(x-lastX)
              - (next.camber-prev.camber)*(next.halfShift+prev.halfShift);
        lastX = x;
        prev = next;
    };
    if (s.drawing == BladeType::naca10)
        for (auto v : prop_drawing::foil) strip(v.x);
    else
        for (float x : prop_drawing::woodX) strip(x);
    return area;
}

} // namespace SimulatorSandbox
