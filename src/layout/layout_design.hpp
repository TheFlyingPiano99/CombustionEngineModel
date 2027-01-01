#pragma once
#include <cmath>
#include <functional>
#include <numbers>
#include <vector>
#include "layout/engine_layout.hpp"

namespace SimulatorSandbox {

/*
    Designing an engine: the shell is grown to enclose whatever the interior needs. The interior is the moving
    gear - the crank's sweep with its rods and counterweights, the pistons in their liners, the camshafts, the
    main bearings, the timing and reduction gears - which must all sit inside the castings, while radiators,
    exhaust stubs, oil and coolant lines, electric devices and the propeller stay outside where they belong.

    encloseInterior checks sample points round each interior part; for every part with a point outside the shell
    it adds a casting fitted round that part (a rolled block over a cylinder, a tube round a shaft, a drum round a
    gear), so moving or resizing the interior never leaves it poking out.
*/
namespace layout_design {

template<class T>
using Visit = std::function<void(const LayoutPoint<T>&)>;

// Points round a circle about `centre`, in the plane across x (alongX) or across a cylinder axis.
template<class T>
void ring(const LayoutPoint<T>& centre, T radius, const Visit<T>& visit, const LayoutPoint<T>* axis = nullptr) {
    for (int k = 0; k < 8; ++k) {
        const T a = T(2) * std::numbers::pi_v<T> * T(k) / T(8);
        LayoutPoint<T> p = centre;
        if (!axis) {
            p[1] += radius * std::sin(a);
            p[2] += radius * std::cos(a);
        } else {
            p[0] += radius * std::sin(a);
            p[1] += radius * std::cos(a) * (*axis)[2];
            p[2] -= radius * std::cos(a) * (*axis)[1];
        }
        visit(p);
    }
}

// The moving parts of one cylinder round a turn of the crank: big end, crank pin, counterweights, rod, piston.
template<class T>
void cylinderSamples(const CylinderLayout<T>& c, const Visit<T>& visit) {
    const T bore = c.bore_m;
    const auto axis = c.axis();
    for (int step = 0; step < 12; ++step) {
        const T theta = T(2) * std::numbers::pi_v<T> * T(step) / T(12);
        const auto pin = c.crankPin(theta);
        ring(pin, T(0.27) * bore, visit);
        for (const T side : {T(-1), T(1)}) {
            ring(LayoutPoint<T>{pin[0] + side * T(0.2) * bore, pin[1], pin[2]}, T(0.23) * bore, visit);
        }
        const T angle = std::atan2(pin[1], pin[2]);
        const T r = c.crankRadius_m();
        for (const T across : {T(-0.48) * bore, T(0.48) * bore}) {
            visit({pin[0], -T(0.93) * r * std::sin(angle) + across * std::cos(angle),
                   -T(0.93) * r * std::cos(angle) - across * std::sin(angle)});
        }
        const T wrist = c.pistonPinDistance_m(theta);
        const auto wristPoint = c.point(wrist);
        visit({pin[0], T(0.5) * (pin[1] + wristPoint[1]), T(0.5) * (pin[2] + wristPoint[2])});
        ring(c.point(wrist + c.crownHeight_m()), T(0.49) * bore, visit, &axis);
        ring(c.point(wrist + c.crownHeight_m() - c.skirtLength_m()), T(0.49) * bore, visit, &axis);
    }
    ring(c.point(c.headDistance_m()), T(0.503) * bore, visit, &axis);
}

template<class T>
LayoutPoint<T> lerp(const LayoutPoint<T>& a, const LayoutPoint<T>& b, T t) {
    return {a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1]), a[2] + t * (b[2] - a[2])};
}

// The shafts that run inside the castings: the crankshaft, the camshafts and the starter drive.
template<class T>
bool isInteriorShaft(ShaftRole role) {
    return role == ShaftRole::crankshaft || role == ShaftRole::camshaft || role == ShaftRole::starter;
}

template<class T>
T shaftReach_m(const ShaftLayout<T>& shaft) {
    return shaft.role == ShaftRole::camshaft ? T(2.2) * shaft.radius_m : shaft.radius_m;
}

template<class T>
void shaftSamples(const ShaftLayout<T>& shaft, const Visit<T>& visit) {
    const T dx = shaft.to_m[0] - shaft.from_m[0];
    const T dy = shaft.to_m[1] - shaft.from_m[1];
    const T dz = shaft.to_m[2] - shaft.from_m[2];
    const T length = std::sqrt(dx * dx + dy * dy + dz * dz);
    const LayoutPoint<T> axis{dx / length, dy / length, dz / length};
    const bool alongX = std::abs(axis[0]) > T(0.999);
    for (int k = 0; k <= 4; ++k) {
        const auto p = lerp(shaft.from_m, shaft.to_m, T(k) / T(4));
        if (alongX) {
            ring(p, shaftReach_m(shaft), visit);
        } else {
            visit(p);
        }
    }
}

template<class T>
T gearTip_m(const GearLayout<T>& gear) {
    return gear.radius_m * (T(1) + T(2) / T(std::max(gear.teeth, 1u)));
}

/*
    Grows `layout.shell` until it encloses the interior; returns how many castings it added (none for a layout
    whose shell already does).
*/
template<class T>
std::size_t encloseInterior(EngineLayout<T>& layout) {
    using P = LayoutPoint<T>;
    using S = ShellPart<T>;
    const std::size_t before = layout.shell.size();
    const auto exposed = [&](const auto& sampler) {
        bool out = false;
        sampler([&](const P& p) { out = out || !shellContains(layout.shell, p, T(1e-4)); });
        return out;
    };
    for (const auto& c : layout.cylinders) {
        if (!exposed([&](const Visit<T>& visit) { cylinderSamples(c, visit); })) {
            continue;
        }
        // A block over the bore from the crank's sweep to the head, and the crank throw's sweep round x.
        const T wall = T(0.12) * c.bore_m + T(0.004);
        const T top = c.headDistance_m() + T(0.15) * c.bore_m;
        const T bottom = c.rodLength_m + c.crankRadius_m() - c.stroke_m - c.skirtLength_m() + c.crownHeight_m();
        layout.shell.push_back(S::box(c.point(T(0.5) * (top + bottom)),
                                      P{T(0.5) * c.bore_m + wall, T(0.5) * c.bore_m + wall, T(0.5) * (top - bottom)},
                                      ShellFinish::casting, c.bankAngle_rad));
        const T sweep = c.crankRadius_m() + T(0.55) * c.bore_m + wall;
        layout.shell.push_back(S::cylinder(P{c.axialPosition_m - T(0.5) * c.bore_m - wall, T(0), T(0)},
                                           P{c.axialPosition_m + T(0.5) * c.bore_m + wall, T(0), T(0)}, sweep, sweep));
    }
    for (const auto& shaft : layout.shafts) {
        if (!isInteriorShaft<T>(shaft.role)
            || !exposed([&](const Visit<T>& visit) { shaftSamples(shaft, visit); })) {
            continue;
        }
        const T radius = T(1.25) * shaftReach_m(shaft) + T(0.004);
        layout.shell.push_back(S::cylinder(shaft.from_m, shaft.to_m, radius, radius));
    }
    for (const auto& bearing : layout.bearings) {
        const auto sampler = [&](const Visit<T>& visit) {
            for (const T side : {T(-0.5), T(0.5)}) {
                ring(P{bearing.centre_m[0] + side * bearing.length_m, bearing.centre_m[1], bearing.centre_m[2]},
                     T(1.18) * bearing.radius_m, visit);
            }
        };
        if (exposed(sampler)) {
            const T radius = T(1.35) * bearing.radius_m;
            const T half = T(0.6) * bearing.length_m + T(0.004);
            layout.shell.push_back(S::cylinder(P{bearing.centre_m[0] - half, bearing.centre_m[1], bearing.centre_m[2]},
                                               P{bearing.centre_m[0] + half, bearing.centre_m[1], bearing.centre_m[2]},
                                               radius, radius));
        }
    }
    if (const auto& gear = layout.reductionGear) {
        const auto sampler = [&](const Visit<T>& visit) {
            for (const T side : {T(-0.5), T(0.5)}) {
                ring(P{gear->x_m + side * gear->width_m, T(0), T(0)}, T(1.12) * gear->ringRadius_m, visit);
            }
        };
        if (exposed(sampler)) {
            const T radius = T(1.22) * gear->ringRadius_m;
            layout.shell.push_back(S::cylinder(P{gear->x_m - gear->width_m, T(0), T(0)},
                                               P{gear->x_m + gear->width_m, T(0), T(0)}, radius, radius));
        }
    }
    if (const auto& blower = layout.supercharger) {
        for (std::size_t stage = 0; stage < blower->stageCount; ++stage) {
            const auto& c = blower->impellerCentre_m[stage];
            const T r = blower->impellerRadius_m[stage];
            const auto sampler = [&](const Visit<T>& visit) {
                for (const T side : {T(-0.5), T(0.5)}) {
                    ring(P{c[0] + side * blower->impellerWidth_m, c[1], c[2]}, T(1.05) * r, visit);
                }
            };
            if (exposed(sampler)) {
                const T radius = T(1.3) * r;
                layout.shell.push_back(S::cylinder(P{c[0] - blower->impellerWidth_m, c[1], c[2]},
                                                   P{c[0] + blower->impellerWidth_m, c[1], c[2]}, radius, radius,
                                                   ShellFinish::steel));
            }
        }
    }
    for (const auto& gear : layout.gears) {
        const T tip = gearTip_m(gear);
        const auto sampler = [&](const Visit<T>& visit) {
            for (const T side : {T(-0.5), T(0.5)}) {
                ring(P{gear.centre_m[0] + side * gear.width_m, gear.centre_m[1], gear.centre_m[2]}, tip, visit);
            }
        };
        if (exposed(sampler)) {
            const T radius = T(1.1) * tip + T(0.004);
            layout.shell.push_back(S::cylinder(P{gear.centre_m[0] - gear.width_m, gear.centre_m[1], gear.centre_m[2]},
                                               P{gear.centre_m[0] + gear.width_m, gear.centre_m[1], gear.centre_m[2]},
                                               radius, radius));
        }
    }
    return layout.shell.size() - before;
}

}   // namespace layout_design

} // namespace SimulatorSandbox
