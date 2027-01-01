#pragma once
#include "naca_bench.hpp"

namespace SimulatorSandbox {

namespace naca {
// Observe the existing solver. No probe writes to it. Each row describes
// one complete 720 degree interval at a speed-controlled brake.
class Audit {
    using Gas = cycle::FiredCycle<double>;
    struct Cylinder {
        double volume{}, pressure{}, lowLoop{}, work{}, intake{}, trapped{}, fresh{}, fuel{}, residual{};
        double closePressure{}, closeTemperature{}, wall{}, inletMin = 1e9;
        bool sealed{};
        int closures{};
    };
    const Drawing& drawing;
    const Gas& gas;
    std::vector<Cylinder> cylinders;
    cycle::Parcel<double> initial;
    double indicated{}, compressor{}, friction{}, bearings{}, accessories{}, kinetic{}, shaftError{};
public:
    Audit(const Drawing& d, const Gas& g) : drawing(d), gas(g), cylinders(d.layout.cylinders.size()), initial(g.inventory()) {
        for (std::size_t i = 0; i < cylinders.size(); ++i) {
            auto& c = cylinders[i];
            const auto& state = g.cylinder(i);
            c.volume = g.volume(state.chamber).volume;
            c.pressure = g.pressure_Pa(i);
            c.sealed = state.zones.has_value();
        }
    }
    void observe(const Motor::Work& w) {
        indicated += w.indicated_J;
        compressor += w.compressor_J;
        friction += w.friction_J;
        bearings += w.bearing_J;
        accessories += w.accessories_J;
        kinetic += w.impeller_J+w.crank_J+w.pistons_J;
        shaftError += std::abs(w.crankResidual())+std::abs(w.hubResidual());
        constexpr double pi = std::numbers::pi;
        for (std::size_t i = 0; i < cylinders.size(); ++i) {
            auto& c = cylinders[i];
            const auto& state = gas.cylinder(i);
            const auto& cell = gas.volume(state.chamber);
            const double p = gas.pressure_Pa(i);
            const double theta = std::remainder(gas.angle()+drawing.layout.cylinders[i].crankOffset_rad,4*pi);
            // Integrate an independent gauge-pressure diagram. Use BDC
            // through gas-exchange TDC to BDC for the pumping loop.
            const double work = (.5*(p+c.pressure)-gas.underside_Pa())*(cell.volume-c.volume);
            c.work += work;
            if (std::abs(theta) > pi) c.lowLoop += work;
            if (theta < -pi) c.inletMin = std::min(c.inletMin,p);
            if (!c.sealed && state.zones) {
                ++c.closures;
                c.intake = state.jetMass;
                c.trapped = cell.parcel.mass();
                c.fresh = cell.parcel.fresh_kg;
                c.fuel = cell.parcel.kg[cycle::isoOctane];
                c.residual = state.residual;
                c.closePressure = p;
                c.closeTemperature = cell.gas.kelvin;
                c.wall = state.wall.temperature_K();
            }
            c.sealed = state.zones.has_value();
            c.pressure = p;
            c.volume = cell.volume;
        }
    }
    static void header(std::ostream& out) {
        out << "gpm\tcycle\tcylinder\tinward_mg\ttrapped_mg\tfresh_mg\tfuel_mg\tresidual_fraction"
               "\tivc_kPa\tivc_K\twall_K\tintake_min_kPa\tpeak_kPa\tburned_mg\tpV_J\tpumping_J"
               "\tair_g\tmetered_g\tburned_g\texhaust_fuel_g\tindicated_kW\tpumping_kW\tcompressor_kW"
               "\tother_services_kW\tfriction_kW\tbearing_kW\tkinetic_kW\tbrake_kW\twall_kW"
               "\tchemical_kW\tgas_residual_J\tmass_residual_kg\tshaft_residual_J\tloop_residual_J\n";
    }
    void write(std::ostream& out, double gpm, int lap, double period, double air, double brake) const {
        const auto& s = gas.totals;
        auto delta = gas.inventory();
        delta.add(initial,-1);
        delta.add(s.boundary,-1);
        const double chemical = s.burned_kg*cycle::heatingValue<double>(cycle::isoOctane);
        const double energy = delta.energy_J+s.work_J+s.wallHeat_J+s.chargeHeat_J-s.compressor_J-s.fuelEnergy_J-chemical;
        const double mass = delta.mass()-s.metered_kg;
        const double shaft = indicated-accessories-friction-kinetic-brake*1000*period;
        double pumping = 0, loop = 0, burned = 0;
        for (std::size_t i = 0; i < cylinders.size(); ++i) {
            const auto& c = cylinders[i];
            if (c.closures != 1 || !(c.intake > 0 && c.trapped >= c.fresh && c.fresh > c.fuel && c.fuel > 0 &&
                  std::abs(c.fresh/c.trapped+c.residual-1) < 1e-10))
                throw std::runtime_error("Invalid trapped-charge sample");
            pumping += c.lowLoop;
            loop += c.work;
            burned += gas.cylinder(i).burned_kg;
        }
        if (!(cylinders.size() == 12 && std::abs(energy) < 1e-6 && std::abs(mass) < 1e-12 &&
              std::abs(shaft)+shaftError < 1e-7 && std::abs(loop-indicated) < .01*std::abs(indicated) &&
              std::abs(burned-s.burned_kg) < 1e-12))
            throw std::runtime_error("Cylinder or shaft audit failed");
        const double rate = 1/(1000*period);
        for (std::size_t i = 0; i < cylinders.size(); ++i) {
            const auto& c = cylinders[i];
            const auto& state = gas.cylinder(i);
            out << gpm << '\t' << lap << '\t' << state.number << '\t' << c.intake*1e6 << '\t' << c.trapped*1e6
                << '\t' << c.fresh*1e6 << '\t' << c.fuel*1e6 << '\t' << c.residual << '\t' << c.closePressure/1000
                << '\t' << c.closeTemperature << '\t' << c.wall << '\t' << c.inletMin/1000 << '\t' << state.peak_Pa/1000
                << '\t' << state.burned_kg*1e6 << '\t' << c.work << '\t' << c.lowLoop << '\t' << air*1000
                << '\t' << s.metered_kg*1000 << '\t' << s.burned_kg*1000 << '\t' << s.exhaustFuel_kg*1000
                << '\t' << indicated*rate << '\t' << pumping*rate << '\t' << compressor*rate
                << '\t' << (accessories-compressor)*rate << '\t' << friction*rate << '\t' << bearings*rate
                << '\t' << kinetic*rate << '\t' << brake << '\t' << s.wallHeat_J*rate << '\t' << chemical*rate
                << '\t' << energy << '\t' << mass << '\t' << shaft << '\t' << loop-indicated << '\n';
        }
    }
};
}

} // namespace SimulatorSandbox
