#pragma once
#include "gas/mixture_properties.hpp"
#include <numeric>

namespace SimulatorSandbox {

namespace cycle {
// A small displacement can do less work than one float ULP of the
// chamber energy. Integrate the isentrope with gamma frozen locally
// instead of subtracting two rounded energies. At |dV/V| < 0.001 the
// midpoint denominator retains the pressure derivative at the start.
inline double smallVolumeWork(double pressure, double gamma, double volume, double change) {
    return pressure*change/(1+.5*gamma*change/volume);
}
template<class T> constexpr T oxygenRatio(Species fuel) {
    return T(fuel == isoOctane ? 12.5*31.998/114.2285 : 11*31.998/100.2019);
}
template<class T> constexpr T heatingValue(Species fuel) {
    return T(fuel == isoOctane ? 44300000 : 44600000);
}

// Oxidize only the selected parcel. In particular a rich parcel must not
// consume oxygen from the other side of a flame front.
template<class T>
T oxidize(Masses<T>& m, Species vapor, T requested) {
    if ((vapor != isoOctane && vapor != heptane) || !(requested >= 0 && std::isfinite(requested)))
        throw std::invalid_argument("Invalid fuel reaction");
    const T ratio = oxygenRatio<T>(vapor);
    const T amount = std::min({requested, m[vapor], m[oxygen]/ratio});
    if (!amount) return 0;
    const T oxidized = std::min(m[oxygen],amount*ratio);
    const T carbon = T(vapor == isoOctane ? 8 : 7)*T(44.0094);
    const T water = T(vapor == isoOctane ? 9 : 8)*T(18.01528);
    const T products = amount+oxidized;
    const T co2 = products*carbon/(carbon+water);
    m[vapor] -= amount;
    m[oxygen] -= oxidized;
    m[carbonDioxide] += co2;
    m[steam] += products-co2;
    return amount;
}

// A homogeneous control volume. The conserved quantities are species masses
// and internal energy. Pressure work is positive out, heat positive in.
template<class T>
class Charge {
    Masses<T> masses;
    T volume, energy, kelvin;

    static T total(const Masses<T>& m) { return std::accumulate(m.begin(),m.end(),T{}); }
    static void checkVolume(T v) {
        if (!(v > 0 && std::isfinite(v))) throw std::invalid_argument("Invalid charge volume");
    }
    void commit(const Masses<T>& next, T newEnergy) {
        const T temperature = Mixture<T>(next).temperature(newEnergy/total(next),kelvin);
        masses = next;
        energy = newEnergy;
        kelvin = temperature;
    }
public:
    Charge(Masses<T> inventory, T volume_m3, T temperature_K)
        : masses(inventory), volume(volume_m3),
          energy(total(masses)*Mixture<T>(masses).u(temperature_K)), kelvin(temperature_K) {
        checkVolume(volume);
    }
    T temperature_K() const { return kelvin; }
    T mass_kg() const { return total(masses); }
    T volume_m3() const { return volume; }
    T energy_J() const { return energy; }
    const Masses<T>& species_kg() const { return masses; }
    T pressure_Pa() const { return mass_kg()*Mixture<T>(masses).R()*kelvin/volume; }

    T displace(T nextVolume) {
        checkVolume(nextVolume);
        if (volume == nextVolume) return 0;
        const Mixture<T> mix(masses);
        const T target = mix.R()*std::log(volume/nextVolume);
        T lo = mix.lowerLimit(), hi = mix.maximum, t = kelvin;
        for (int i = 0; i < 48; ++i) {
            const T residual = mix.thermalEntropyChange(kelvin,t) - target;
            const T step = t*residual/mix.cv(t);
            if (std::abs(step) <= 8*std::numeric_limits<T>::epsilon()*t) {
                const T after = mass_kg()*mix.u(t);
                const T work = energy-after;
                energy = after;
                kelvin = t;
                volume = nextVolume;
                return work;
            }
            if (residual > 0) hi = t;
            else lo = t;
            const T trial = t-step;
            t = trial > lo && trial < hi ? trial : (lo+hi)/2;
        }
        throw std::out_of_range("Adiabatic displacement outside temperature range");
    }

    void addHeat(T joules) { commit(masses,energy+joules); }

    void evaporate(Species liquid, T amount) {
        if ((liquid != liquidIsoOctane && liquid != liquidHeptane) || !(amount >= 0 && amount <= masses[liquid]))
            throw std::invalid_argument("Invalid evaporation");
        auto next = masses;
        next[liquid] -= amount;
        next[liquid == liquidIsoOctane ? isoOctane : heptane] += amount;
        commit(next,energy);
    }

    // Complete oxidation of the requested vapor, limited by available oxygen.
    // Product mass is partitioned in the stoichiometric CO2:H2O molar ratio.
    T burn(Species vapor, T requested) {
        auto next = masses;
        const T amount = oxidize(next,vapor,requested);
        if (amount) commit(next,energy+amount*heatingValue<T>(vapor));
        return amount;
    }

    T transferTo(Charge& receiver, T amount) {
        auto gas = masses;
        gas[liquidIsoOctane] = gas[liquidHeptane] = 0;
        const T available = total(gas);
        if (&receiver == this || !(amount > 0 && amount < available))
            throw std::invalid_argument("Invalid gas transfer");
        const T enthalpy = amount*Mixture<T>(gas).h(kelvin);
        auto out = masses, in = receiver.masses;
        for (unsigned i = 0; i < liquidIsoOctane; ++i) {
            const T moved = gas[i]*(amount/available);
            out[i] -= moved;
            in[i] += moved;
        }
        // Both candidate states must be valid before either side changes.
        auto source = *this;
        source.commit(out,energy-enthalpy);
        receiver.commit(in,receiver.energy+enthalpy);
        *this = source;
        return enthalpy;
    }
};
}

} // namespace SimulatorSandbox
