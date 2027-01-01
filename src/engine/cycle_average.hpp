#pragma once
#include "engine/shaft_cycle.hpp"

namespace SimulatorSandbox {

namespace cycle {
// Local cycle means come only from an accepted full-fidelity trajectory.
// The cache belongs to one immutable assembly. A rebuild, including an
// edit to an intermediate bore station, creates a new geometry object.
template<class T>
class CycleAverage {
    using Shaft = ShaftCycle<T>;
    using Controls = typename FiredCycle<T>::Controls;
    using Load = typename Shaft::Load;
    std::shared_ptr<const CycleGeometry<T>> assembly;
    Controls operating;
    double ratio, period, hub, airSpeed;
    bool connected;
    double torque{}, heatPerRad{}, fuelPerRad{}, inertia{};
    double referenceSpeed{};
    static bool same(const Controls& a, const Controls& b) {
        return a.throttle == b.throttle && a.mixture == b.mixture && a.ignition == b.ignition &&
               a.pump == b.pump && a.gear == b.gear && a.generator == b.generator;
    }
public:
    struct State {
        double angle{}, speed{}, remaining_kg{}, work_J{}, heat_J{}, metered_kg{};
        double drive_J{}, output_J{}, controller_J{};
    };

    // Accumulate one controlled cycle at the actual operating point. The
    // caller owns settling and can record successive points off the live
    // path. Do not mix the work of the brake controller into engine work.
    CycleAverage(Shaft& full, Controls controls, Load load, double cap_s)
        : assembly(full.assembly()), operating(controls), ratio(full.outputRatio()),
          period(full.period_rad()), hub(full.outputInertia_kgm2()), airSpeed(load.airSpeed_m_s),
          connected(full.outputConnected()), referenceSpeed(full.speed_rad_s()) {
        if (!(referenceSpeed > 0 && cap_s > 0 && std::isfinite(cap_s)))
            throw std::invalid_argument("Need a forward cycle and positive integration cap");
        const auto& gas = full.charge();
        const auto& thermal = full.temperatures().totals;
        const double start = gas.angle(), heat = thermal.received_J, fuel = gas.totals.metered_kg;
        const double duration = period/referenceSpeed;
        const auto ticks = std::ceil(duration/cap_s);
        if (!std::isfinite(ticks) || ticks > 1e8) throw std::invalid_argument("Unresolved averaging cycle");
        const double dt = duration/ticks;
        for (std::size_t i = 0; i < std::size_t(ticks); ++i) {
            inertia += full.effectiveInertia(controls.gear)/ticks;
            torque += full.hold(dt,controls,load).brake_J;
        }
        const double travel = gas.angle()-start;
        if (std::abs(travel-period) > 1e-7*period) throw std::runtime_error("Incomplete averaging cycle");
        torque /= travel;
        heatPerRad = (thermal.received_J-heat)/travel;
        fuelPerRad = (gas.totals.metered_kg-fuel)/travel;
    }

    bool matches(const Shaft& full, const Controls& input) const {
        return assembly == full.assembly() && connected == full.outputConnected() &&
               ratio == full.outputRatio() && hub == full.outputInertia_kgm2() && same(input,operating);
    }

    State capture(const Shaft& full, const Controls& input) const {
        if (!matches(full,input) || full.speed_rad_s() != referenceSpeed)
            throw std::logic_error("Stale cycle average");
        return {full.charge().angle(),full.speed_rad_s(),full.charge().availableFuel_kg(input.pump)};
    }

    double referenceSpeed_rad_s() const { return referenceSpeed; }
    double meanInertia_kgm2() const { return inertia; }

    // The local rate is per radian. Use actual integrated angular travel
    // even during acceleration. A controller holds speed only in a brake
    // comparison. The caller posts delivered work and heat to this engine.
    void advance(State& s, const Shaft& full, const Controls& input, double dt, Load load,
                 bool controlled = false) const {
        if (!matches(full,input) || load.airSpeed_m_s != airSpeed) throw std::logic_error("Stale cycle average");
        if (!(dt > 0 && s.speed > 0 && std::isfinite(s.speed+dt+load.drive_Nm+load.output_Nm)))
            throw std::invalid_argument("Invalid averaged interval");
        if (!connected && load.output_Nm) throw std::logic_error("Detached output requires its own load");
        const double resistance = connected ? load.output_Nm/ratio : 0;
        const double net = torque+load.drive_Nm-resistance;
        const double next = controlled ? s.speed : s.speed+dt*net/inertia;
        if (!(next > 0 && std::isfinite(next))) throw std::domain_error("Resolve a reversal at full fidelity");
        const double travel = .5*(s.speed+next)*dt;
        const double fuel = fuelPerRad*travel;
        if (fuel > s.remaining_kg) throw std::domain_error("Resolve fuel exhaustion at full fidelity");
        s.remaining_kg -= fuel;
        s.metered_kg += fuel;
        s.work_J += torque*travel;
        s.heat_J += heatPerRad*travel;
        s.drive_J += load.drive_Nm*travel;
        s.output_J += resistance*travel;
        if (controlled) s.controller_J -= net*travel;
        s.angle += travel;
        s.speed = next;
    }
};
}

} // namespace SimulatorSandbox
