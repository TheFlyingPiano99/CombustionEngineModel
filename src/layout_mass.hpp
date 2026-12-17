#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <numbers>
#include "engine_layout.hpp"

/*
    The engine's mass properties from its layout, so that moving, adding or resizing a part changes how heavy the
    block is and how it rocks. The castings are the union of the shell parts, voxelised so that overlaps count
    once, at the layout's effective casting density (a hollow casting with its walls, webs and the liquids in its
    passages, averaged over the space it encloses). Every other part weighs what its own geometry and material
    give: steel shafts, gears and the starter flywheel, the vessels and electric devices by their kind, pipe
    walls with the oil or coolant in them, copper wires and the cylinder liners. The pistons and rods are not
    included: they move on their own and load the block through the crank (see EngineBlock).

    Inertia is about the block frame's axes through its origin, where the mounts hold it.
*/
template<class T>
struct MassProperties {
    T mass_kg = T(0);
    LayoutPoint<T> centre_m{};
    std::array<T, 3> momentOfInertia_kgm2{};      // about the x, y and z axes through the origin

    // A body of `mass` centred at `c` with its own moments `own` about axes through `c` parallel to the frame.
    void add(T mass, const LayoutPoint<T>& c, const std::array<T, 3>& own = {}) {
        if (!(mass > T(0))) {
            return;
        }
        for (int k = 0; k < 3; ++k) {
            centre_m[k] = (centre_m[k] * mass_kg + c[k] * mass) / (mass_kg + mass);
        }
        mass_kg += mass;
        momentOfInertia_kgm2[0] += own[0] + mass * (c[1] * c[1] + c[2] * c[2]);
        momentOfInertia_kgm2[1] += own[1] + mass * (c[0] * c[0] + c[2] * c[2]);
        momentOfInertia_kgm2[2] += own[2] + mass * (c[0] * c[0] + c[1] * c[1]);
    }

    void add(const MassProperties& other) {
        if (!(other.mass_kg > T(0))) {
            return;
        }
        for (int k = 0; k < 3; ++k) {
            centre_m[k] = (centre_m[k] * mass_kg + other.centre_m[k] * other.mass_kg) / (mass_kg + other.mass_kg);
            momentOfInertia_kgm2[std::size_t(k)] += other.momentOfInertia_kgm2[std::size_t(k)];
        }
        mass_kg += other.mass_kg;
    }
};

namespace layout_mass {

inline constexpr double steel_kg_m3 = 7850;
inline constexpr double aluminium_kg_m3 = 2700;
inline constexpr double copper_kg_m3 = 8960;
inline constexpr double oil_kg_m3 = 880;
inline constexpr double coolant_kg_m3 = 1060;

// A solid cylinder of `mass` between a and b, radius r: its moments about frame-parallel axes through its centre.
template<class T>
std::array<T, 3> rodMoments(T mass, const LayoutPoint<T>& a, const LayoutPoint<T>& b, T radius) {
    T u[3] = {b[0] - a[0], b[1] - a[1], b[2] - a[2]};
    const T length = std::sqrt(u[0] * u[0] + u[1] * u[1] + u[2] * u[2]);
    const T axial = T(0.5) * mass * radius * radius;
    const T transverse = mass * (T(3) * radius * radius + length * length) / T(12);
    std::array<T, 3> own{};
    for (int k = 0; k < 3; ++k) {
        const T along = length > T(0) ? u[k] / length : T(k == 0);
        own[std::size_t(k)] = transverse + (axial - transverse) * along * along;
    }
    return own;
}

template<class T>
void addRod(MassProperties<T>& total, T density, const LayoutPoint<T>& a, const LayoutPoint<T>& b, T radius) {
    const T length = std::sqrt((b[0] - a[0]) * (b[0] - a[0]) + (b[1] - a[1]) * (b[1] - a[1])
                               + (b[2] - a[2]) * (b[2] - a[2]));
    const T mass = density * std::numbers::pi_v<T> * radius * radius * length;
    const LayoutPoint<T> centre{T(0.5) * (a[0] + b[0]), T(0.5) * (a[1] + b[1]), T(0.5) * (a[2] + b[2])};
    total.add(mass, centre, rodMoments(mass, a, b, radius));
}

// A disc on the x axis direction (gears, flywheels).
template<class T>
void addDisc(MassProperties<T>& total, T density, const LayoutPoint<T>& centre, T radius, T width) {
    const T half = T(0.5) * width;
    addRod(total, density, LayoutPoint<T>{centre[0] - half, centre[1], centre[2]},
           LayoutPoint<T>{centre[0] + half, centre[1], centre[2]}, radius);
}

template<class T>
void addBox(MassProperties<T>& total, T density, const LayoutPoint<T>& centre, const LayoutPoint<T>& half) {
    const T mass = density * T(8) * half[0] * half[1] * half[2];
    const T x2 = half[0] * half[0], y2 = half[1] * half[1], z2 = half[2] * half[2];
    total.add(mass, centre, {mass * (y2 + z2) / T(3), mass * (x2 + z2) / T(3), mass * (x2 + y2) / T(3)});
}

// Effective densities over the box each part is drawn as (cores, fins, casings and contents together).
template<class T>
T vesselDensity_kg_m3(VesselRole role) {
    switch (role) {
    case VesselRole::oilTank: return T(650);        // sheet tank, part full
    case VesselRole::oilPump: return T(3200);       // gear pump in its casting
    case VesselRole::oilCooler: return T(1300);     // honeycomb with oil in it
    case VesselRole::coolantPump: return T(2600);
    case VesselRole::radiator: return T(700);       // tubes, fins and coolant
    case VesselRole::headerTank: return T(450);
    case VesselRole::carburettor: return T(2200);
    case VesselRole::fuelPump: return T(2300);
    }
    return T(1000);
}

template<class T>
T deviceDensity_kg_m3(ElectricDeviceRole role) {
    switch (role) {
    case ElectricDeviceRole::battery: return T(2400);        // lead-acid
    case ElectricDeviceRole::groundPower: return T(1500);
    case ElectricDeviceRole::generator: return T(3600);      // copper and iron in an enclosure
    case ElectricDeviceRole::bus: return T(700);
    case ElectricDeviceRole::starterMotor: return T(3600);
    case ElectricDeviceRole::instruments: return T(600);
    case ElectricDeviceRole::fuelPump:
    case ElectricDeviceRole::primingPump:
    case ElectricDeviceRole::coolantPump: return T(2600);     // a motor on an aluminium pump body
    }
    return T(1000);
}

// Shafts: the crankshaft's webs and counterweights, the hollow propeller shaft.
template<class T>
T shaftFill(ShaftRole role) {
    switch (role) {
    case ShaftRole::crankshaft: return T(2.2);
    case ShaftRole::camshaft: return T(1.3);
    case ShaftRole::propeller: return T(0.6);
    case ShaftRole::starter: return T(1);
    case ShaftRole::accessory: return T(1);
    }
    return T(1);
}

// The union of the shell parts, voxelised on a grid of about `cells` along the longest side.
template<class T>
MassProperties<T> castings(const std::vector<ShellPart<T>>& shell, T density, int cells = 90) {
    MassProperties<T> total;
    if (shell.empty() || !(density > T(0))) {
        return total;
    }
    LayoutPoint<T> low{T(1e9), T(1e9), T(1e9)}, high{T(-1e9), T(-1e9), T(-1e9)};
    const auto grow = [&](const LayoutPoint<T>& p, T reach) {
        for (int k = 0; k < 3; ++k) {
            low[k] = std::min(low[k], p[k] - reach);
            high[k] = std::max(high[k], p[k] + reach);
        }
    };
    for (const auto& part : shell) {
        if (part.shape == ShellShape::box) {
            grow(part.a_m, std::sqrt(part.b_m[0] * part.b_m[0] + part.b_m[1] * part.b_m[1] + part.b_m[2] * part.b_m[2]));
        } else {
            const T reach = std::max(part.radiusA_m, part.radiusB_m);
            grow(part.a_m, reach);
            grow(part.b_m, reach);
        }
    }
    const T cell = std::max({high[0] - low[0], high[1] - low[1], high[2] - low[2]}) / T(cells);
    const T cellMass = density * cell * cell * cell;
    std::array<int, 3> n{};
    for (int k = 0; k < 3; ++k) {
        n[std::size_t(k)] = std::max(1, int(std::ceil((high[k] - low[k]) / cell)));
    }
    double m = 0, mx = 0, my = 0, mz = 0, xx = 0, yy = 0, zz = 0;
    for (int i = 0; i < n[0]; ++i) {
        const T x = low[0] + (T(i) + T(0.5)) * cell;
        for (int j = 0; j < n[1]; ++j) {
            const T y = low[1] + (T(j) + T(0.5)) * cell;
            for (int k = 0; k < n[2]; ++k) {
                const T z = low[2] + (T(k) + T(0.5)) * cell;
                if (shellContains(shell, LayoutPoint<T>{x, y, z})) {
                    m += 1;
                    mx += double(x);
                    my += double(y);
                    mz += double(z);
                    xx += double(x) * double(x);
                    yy += double(y) * double(y);
                    zz += double(z) * double(z);
                }
            }
        }
    }
    if (m == 0) {
        return total;
    }
    const double cm = double(cellMass);
    total.mass_kg = T(m * cm);
    total.centre_m = {T(mx / m), T(my / m), T(mz / m)};
    total.momentOfInertia_kgm2 = {T(cm * (yy + zz)), T(cm * (xx + zz)), T(cm * (xx + yy))};
    return total;
}

// Everything but the castings.
template<class T>
MassProperties<T> fittings(const EngineLayout<T>& layout) {
    MassProperties<T> total;
    const T steel = T(steel_kg_m3);
    for (const auto& shaft : layout.shafts) {
        addRod(total, steel * shaftFill<T>(shaft.role), shaft.from_m, shaft.to_m, shaft.radius_m);
    }
    for (const auto& gear : layout.gears) {
        addDisc(total, steel * T(0.7), gear.centre_m, gear.radius_m, gear.width_m);
    }
    if (layout.reductionGear) {
        const auto& g = *layout.reductionGear;
        addDisc(total, steel * T(0.45), LayoutPoint<T>{g.x_m, T(0), T(0)}, g.ringRadius_m, g.width_m);
    }
    if (layout.starter) {
        const auto& s = *layout.starter;
        addDisc(total, steel, s.flywheelCentre_m, s.flywheelRadius_m, s.flywheelWidth_m);
    }
    if (layout.supercharger) {
        // Forged aluminium impellers: the backing disc and vanes fill about a third of their envelope.
        const auto& s = *layout.supercharger;
        for (std::size_t stage = 0; stage < 2; ++stage) {
            addDisc(total, T(aluminium_kg_m3) * T(0.35), s.impellerCentre_m[stage], s.impellerRadius_m[stage],
                    s.impellerWidth_m);
        }
    }
    for (const auto& vessel : layout.vessels) {
        addBox(total, vesselDensity_kg_m3<T>(vessel.role), vessel.centre_m, vessel.halfSize_m);
    }
    for (const auto& device : layout.electricDevices) {
        addBox(total, deviceDensity_kg_m3<T>(device.role), device.centre_m, device.halfSize_m);
    }
    for (const auto& pipe : layout.pipes) {
        // Thin walls (steel for the hot gas, aluminium otherwise) and, in the liquid lines, their contents.
        const bool liquid = !isGasPipe(pipe.role);
        const T wall = pipe.role == PipeRole::exhaust ? T(0.0015) : T(0.001);
        const T wallDensity = pipe.role == PipeRole::exhaust ? steel : T(aluminium_kg_m3);
        const T fluid = pipe.role == PipeRole::oilFeed || pipe.role == PipeRole::oilReturn ? T(oil_kg_m3)
                      : liquid ? T(coolant_kg_m3) : T(0);
        for (std::size_t i = 1; i < pipe.path_m.size(); ++i) {
            const T d = pipe.diameters_m.size() == pipe.path_m.size()
                ? T(0.5) * (pipe.diameters_m[i - 1] + pipe.diameters_m[i]) : pipe.diameter_m;
            const T r = T(0.5) * d;
            // As a solid rod of the same mass per length (wall 2πr·t, contents πr²) spread over the bore.
            const T massPerVolume = wallDensity * T(2) * wall / r + fluid;
            addRod(total, massPerVolume, pipe.path_m[i - 1], pipe.path_m[i], r);
        }
    }
    for (const auto& wire : layout.wires) {
        const T radius = std::sqrt(wire.crossSection_m2 / std::numbers::pi_v<T>);
        for (std::size_t i = 1; i < wire.path_m.size(); ++i) {
            addRod(total, T(copper_kg_m3) * T(1.4), wire.path_m[i - 1], wire.path_m[i], radius);
        }
    }
    for (const auto& c : layout.cylinders) {
        // A 4 mm steel liner over the swept length and the clearance, as a rod of the same mass.
        const T length = c.stroke_m + c.clearanceHeight_m;
        const T r = T(0.5) * c.bore_m;
        const T liner = steel * T(2) * std::numbers::pi_v<T> * r * T(0.004) * length;
        const T top = c.rodLength_m + c.crankRadius_m() + length;
        const T bottom = c.rodLength_m + c.crankRadius_m();
        const auto a = c.point(bottom), b = c.point(top);
        const T density = liner / (std::numbers::pi_v<T> * r * r * length);
        addRod(total, density, a, b, r);
    }
    return total;
}

template<class T>
MassProperties<T> of(const EngineLayout<T>& layout) {
    auto total = castings(layout.shell, layout.castingDensity_kg_m3);
    total.add(fittings(layout));
    return total;
}

// The effective casting density that makes the layout weigh `mass_kg` (at least a tenth of solid aluminium).
template<class T>
T castingDensityFor(const EngineLayout<T>& layout, T mass_kg) {
    const auto unit = castings(layout.shell, T(1));
    const T rest = fittings(layout).mass_kg;
    if (!(unit.mass_kg > T(0))) {
        return layout.castingDensity_kg_m3;
    }
    return std::max(T(0.1 * aluminium_kg_m3), (mass_kg - rest) / unit.mass_kg);
}

}   // namespace layout_mass
