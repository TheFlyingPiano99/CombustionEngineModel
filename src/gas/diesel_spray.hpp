#pragma once
#include "gas/duct.hpp"
#include "gas/fuel_composition.hpp"
#include <numbers>

namespace SimulatorSandbox {

namespace cycle {
// A nozzle's droplets stay local. The gas network transports vapor and
// products. Cutoff stops the pump stroke, not the existing spray or flame.
template<class T>
class DieselSpray {
    T liquid{}, integral{};
    bool lit{};
public:
    T liquid_kg() const { return liquid; }
    T induction() const { return integral; }
    bool burning() const { return lit; }

    static T rack(const DieselParameters<T>& p, T rpm, T throttle, T mixture, bool enabled) {
        if (!enabled || rpm <= 0) return 0;
        const T idle = std::clamp((p.idle_rpm-rpm)/(p.idle_rpm*T(.4)),T(0),T(1));
        const T governor = std::clamp((p.cutoff_rpm-rpm)/(p.cutoff_rpm-p.rated_rpm),T(0),T(1));
        return std::max(throttle,idle)*governor*mixture;
    }

    // Integrate the part of the pump lobe traversed on this monotone
    // segment. The schedule splits at the lobe edges, including at wrap.
    static T request(const DieselParameters<T>& p, double start, double finish,
                     T offset, T setting, T oxygen_kg) {
        if (finish <= start || !setting) return 0;
        const double end = std::remainder(finish+offset+p.advance_rad,4*std::numbers::pi);
        const double overlap = std::min(end,double(p.duration_rad))-std::max(0.,end-(finish-start));
        if (overlap <= 0) return 0;
        const T airLimit = oxygen_kg/(T(.23)*p.minimumAirFuelRatio);
        return std::min(setting*p.fullDose_kg,airLimit)*T(overlap/p.duration_rad);
    }

    struct Reaction { T evaporated_kg{}, burned_kg{}, fresh_kg{}; bool ignited{}; };
    Reaction advance(const DieselParameters<T>& p, Parcel<T>& charge, T volume, T kelvin,
                     T dt, T delivery, T liquidEnthalpy, bool sealed) {
        if (!(dt >= 0 && delivery >= 0 && volume > 0 && std::isfinite(dt+delivery+liquidEnthalpy)))
            throw std::invalid_argument("Invalid diesel interval");
        liquid += delivery;
        Reaction result;
        if (!sealed) {
            integral = 0;
            lit = false;
        }
        // The liquid carries sensible enthalpy into the vapor. Its phase
        // change and charge cooling use the same energy inversion.
        const T hot = std::clamp((kelvin-400)/300,T(0),T(1));
        const T vapor = liquid*-std::expm1(-dt*hot/p.sprayTime_s);
        if (vapor) {
            liquid -= vapor;
            result.evaporated_kg = vapor;
            charge.kg[heptane] += vapor;
            charge.fresh_kg += vapor;
            charge.energy_J += vapor*liquidEnthalpy;
        }
        if (!sealed || !charge.kg[heptane] || !charge.kg[oxygen]) return result;
        const auto gas = GasState<T>::read(charge,volume,kelvin);
        if (!lit) {
            if (gas.kelvin < 650 || gas.pressure < T(400000)) return result;
            // Inherited Arrhenius estimate, 1 ms at 800 K, 30 bar, CN 50.
            const T delay = T(.001)*(T(50)/p.cetane)*(T(3e6)/gas.pressure)*
                            std::exp(T(4800)*(1/gas.kelvin-T(1./800)));
            const T remaining = (1-integral)*delay;
            if (remaining > dt) {
                integral += dt/delay;
                return result;
            }
            integral = 1;
            lit = result.ignited = true;
            dt -= remaining;
        }
        // Oxygen entrained into the fuel-rich spray bounds the vapor which
        // can react even when the overall mixture is lean.
        const T contact = std::min(T(1),charge.kg[oxygen]/(T(.23)*charge.mass()));
        const T mixed = charge.kg[heptane]*-std::expm1(-dt*contact/p.burnTime_s);
        result.burned_kg = oxidize(charge.kg,heptane,mixed);
        charge.energy_J += result.burned_kg*heatingValue<T>(heptane);
        result.fresh_kg = std::min(charge.fresh_kg,result.burned_kg*(1+oxygenRatio<T>(heptane)/T(.23)));
        charge.fresh_kg -= result.fresh_kg;
        return result;
    }
};
}

} // namespace SimulatorSandbox
