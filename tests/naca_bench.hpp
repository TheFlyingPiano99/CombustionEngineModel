#pragma once
#include "engine_comparison.hpp"

namespace SimulatorSandbox {

// Operating settings only. Measured outputs are kept outside the simulator.
namespace naca {
constexpr double kelvin(double f) { return (f-32)*5/9+273.15; }
constexpr double cubicMetresPerSecond(double usGpm) { return usGpm*.003785411784/60; }
constexpr double rpm = 2700, period = 120/rpm;
constexpr double boost_kPa = 46*3.386389, manifold_K = kelvin(138);
constexpr double outlet_K = kelvin(247), oil_K = kelvin(173);
constexpr int steps = int(period/.00002)+1;

struct Cycle {
    double p{}, temperature{}, fuel{}, power{}, coolant{}, oil{}, charge{}, flow{}, pressurePeak{};
    double storage_kW{}, massChange_kg{}, filmChange_kg{};
    bool repeats(const Cycle& last) const {
        const auto close = [](double x, double y) {
            return std::abs(x-y) <= .005*std::abs(y);
        };
        return close(p,last.p) && close(temperature,last.temperature) && close(fuel,last.fuel) &&
               close(power,last.power) && close(coolant,last.coolant) && close(oil,last.oil) &&
               close(charge,last.charge) && close(pressurePeak,last.pressurePeak) &&
               std::abs(storage_kW) < .01*(coolant+oil+charge) &&
               std::abs(massChange_kg) < .01*fuel*period/3600 &&
               std::abs(filmChange_kg) < .01*fuel*period/3600;
    }
    bool controlled() const {
        return std::abs(p-boost_kPa) <= .01*boost_kPa && std::abs(temperature-manifold_K) <= 1;
    }
};
using Motor = cycle::ShaftCycle<double>;
using Drawing = engine_document::BasicDocument<double>;

inline Cycle run(Motor& motor, const Drawing& d, double throttle, double gpm) {
    const auto& gas = motor.charge();
    const auto& t = motor.temperatures();
    const double start = gas.angle();
    const auto before = t.totals;
    const double stored = t.stored_J(gas), mass = gas.inventory().mass(), film = gas.liquid_kg();
    motor.startWindow();
    Cycle r;
    for (int i = 0; i < steps; ++i) {
        const auto w = motor.hold(period/steps,{throttle,d.mixture,true,true,0});
        r.power += w.brake_J/(1000*period);
        r.flow += w.services.water_m3/period;
        const auto& manifold = gas.volume(d.intake).gas;
        r.p += manifold.pressure/(1000*steps);
        r.temperature += manifold.kelvin/steps;
    }
    motor.flushCooling();
    r.fuel = gas.totals.metered_kg*3600/period;
    r.pressurePeak = gas.cylinder(0).peak_Pa/1000;
    r.coolant = (t.totals.benchWater_J-before.benchWater_J)/(1000*period);
    r.oil = (t.totals.benchOil_J-before.benchOil_J)/(1000*period);
    r.charge = (t.totals.benchCharge_J-before.benchCharge_J)/(1000*period);
    r.storage_kW = (t.stored_J(gas)-stored)/(1000*period);
    r.massChange_kg = gas.inventory().mass()-mass;
    r.filmChange_kg = gas.liquid_kg()-film;
    if (!(std::abs(gas.angle()-start-motor.period_rad()) < 1e-8 &&
          std::abs(t.residual_J(gas)) < 1e-6 && before.conditioning_J == t.totals.conditioning_J &&
          std::abs(r.flow-cubicMetresPerSecond(gpm)) < 1e-12 && t.coolant_K() == outlet_K &&
          t.oil_K() == oil_K && !t.totals.radiator_J && !t.totals.chargeRadiator_J &&
          !t.totals.oilCooler_J && gas.totals.burned_kg > 0))
        throw std::runtime_error("Incomplete dynamometer window or unbalanced bench heat");
    return r;
}

inline void prepare(Drawing& d, double cooler) {
    d.oil->initialTemperature_K = oil_K;
    d.coolant->initialTemperature_K = outlet_K;
    d.coolant->capGauge_Pa = 30*6894.757293;
    d.blower->chargeCooling->initialTemperature_K = cooler;
    for (const auto& c : d.layout.cylinders) d.volumes[c.chamberPipe].wall_K = outlet_K;
    for (auto id : {d.blower->first,d.blower->second}) d.volumes[d.passages[id].to].wall_K = manifold_K;
}

inline void checkBench(const std::filesystem::path& dir) {
    auto d = engine_document::load<double>(dir/"packard-v1650-7.xml");
    prepare(d,kelvin(100));
    const auto test = [&](double flow) {
        Motor motor(d,.025,rpm*std::numbers::pi/30,false,cycle::FiredCycle<double>::Initial::motored);
        motor.setAtmosphere({101.325f,float(kelvin(80)-273.15)});
        bool rejected = false;
        try { motor.conditionBench(0); } catch (const std::invalid_argument&) { rejected = true; }
        if (!rejected) throw std::runtime_error("Bench accepted no coolant flow");
        motor.conditionBench(cubicMetresPerSecond(flow));
        const auto first = run(motor,d,.3,flow);
        motor.settleBench(period,kelvin(100));
        if (!(motor.temperatures().totals.conditioning_J != 0 &&
              std::abs(motor.temperatures().residual_J(motor.charge())) < 1e-6))
            throw std::runtime_error("Unbalanced bench conditioning energy");
        return first;
    };
    const auto high = test(189), low = test(151);
    if (!(high.flow > low.flow && high.power != low.power && high.coolant != low.coolant &&
          high.oil > 0 && low.oil > 0))
        throw std::runtime_error("Bench coolant flow did not affect engine loads");
}

inline void replay(std::ostream& out, const std::filesystem::path& dir, double gpm) {
    auto d = engine_document::load<double>(dir/"packard-v1650-7.xml");
    const auto unknown = comparison::unverified(d);
    double cooler = kelvin(100), throttle = .3;
    prepare(d,cooler);
    Motor motor(d,.025,rpm*std::numbers::pi/30,false,cycle::FiredCycle<double>::Initial::motored);
    motor.setAtmosphere({101.325f,float(kelvin(80)-273.15)});
    motor.conditionBench(cubicMetresPerSecond(gpm));
    Cycle last;
    int stable = 0;
    // Regulate the throttle and external charge coolant from measured
    // plenum conditions only. Freeze controls for three complete cycles.
    constexpr int settle = 32, measure = 3;
    for (int lap = 1; lap <= settle+measure; ++lap) {
        const auto r = run(motor,d,throttle,gpm);
        stable = r.repeats(last) ? stable+1 : 0;
        out << std::setprecision(12) << gpm << '\t' << lap << '\t' << (lap <= settle ? "settle" : "measure")
            << '\t' << unknown << '\t' << throttle << '\t' << cooler << '\t' << r.p << '\t' << r.temperature
            << '\t' << r.power << '\t' << r.fuel << '\t' << r.coolant << '\t' << r.oil << '\t' << r.charge
            << '\t' << r.pressurePeak << '\t' << stable << '\t' << r.controlled()
            << '\t' << motor.temperatures().residual_J(motor.charge()) << '\t' << r.storage_kW
            << '\t' << r.massChange_kg << '\t' << r.filmChange_kg << std::endl;
        last = r;
        if (lap <= settle) {
            throttle = std::clamp(throttle+.003*(boost_kPa-r.p),.01,1.);
            cooler = std::clamp(cooler+.55*(manifold_K-r.temperature),273.15,375.);
            motor.settleBench(period,cooler);
        }
    }
}

inline void report(std::ostream& out, const std::filesystem::path& dir) {
    out << "gpm\tcycle\twindow\tunverified\tthrottle\tcharge_coolant_K\tmanifold_kPa\tmanifold_K"
           "\tbrake_kW\tfuel_kg_h\twater_kW\toil_kW\tcharge_kW\tpeak_kPa\tstable\tcontrolled\tresidual_J"
           "\tstorage_kW\tmass_change_kg\tfilm_change_kg\n";
    for (double gpm : {189.,151.}) replay(out,dir,gpm);
}
}

} // namespace SimulatorSandbox
