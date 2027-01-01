#pragma once
#include "gas/mixture_properties.hpp"
#include <numeric>

namespace SimulatorSandbox {

namespace cycle {
// A finite metal node shared by the gas zones. Store heat relative to
// assembly so that small tick energies survive a large metal heat capacity.
template<class T>
class CylinderWall {
    T initial, capacity, resistance;
    double stored{};
    double sampledEnergy{}, age{};
    T feedback{};
    unsigned long long refreshes{};
    T feedback_K() const { return feedback ? feedback : temperature_K(); }
public:
    struct Contact { T kelvin, coupling; };
    struct Heat { T unburned_J, burned_J; };

    CylinderWall(T kelvin, T capacity_J_K, T fullArea_m2, T density, T specificHeat, T conductivity)
        : initial(kelvin) {
        if (!(kelvin >= Mixture<T>::minimum && kelvin <= Mixture<T>::maximum &&
              capacity_J_K >= 0 && fullArea_m2 > 0 && density > 0 && specificHeat > 0 && conductivity > 0 &&
              std::isfinite(capacity_J_K+fullArea_m2+density+specificHeat+conductivity)))
            throw std::invalid_argument("Invalid cylinder wall");
        // Infer effective metal depth from the drawing's capacity. For
        // missing capacity use the same 4 mm liner as layout_mass.hpp.
        const T perDepth = density*specificHeat*fullArea_m2;
        capacity = capacity_J_K > 0 ? capacity_J_K : perDepth*T(.004);
        resistance = capacity/(2*perDepth*conductivity);
    }
    T temperature_K() const { return initial+T(stored/capacity); }
    T capacity_J_K() const { return capacity; }
    double energy_J() const { return stored; }
    void deposit(double joules) { stored += joules; }
    // Sample only the metal temperature seen by gas. The actual energy
    // ledger, instantaneous gas state and surface area stay live.
    void sample(double dt) {
        if (!feedback || age+dt > .0005 || std::abs(stored-sampledEnergy) >= .02*capacity) {
            feedback = temperature_K();
            sampledEnergy = stored;
            age = 0;
            ++refreshes;
        }
        age += dt;
    }
    void clearSample() { feedback = 0; }
    auto updates() const { return refreshes; }

    // Hohenberg, instantaneous volume in m³, absolute pressure in bar,
    // mean piston speed in m/s. Factor out the common temperature term.
    static T coefficient(T volume, T pressure, T meanSpeed) {
        if (!(volume > 0 && pressure > 0 && meanSpeed >= 0 && std::isfinite(volume+pressure+meanSpeed)))
            throw std::invalid_argument("Invalid cylinder heat-transfer state");
        return T(130)*std::pow(volume,T(-.06))*std::pow(pressure/T(1e5)*(meanSpeed+T(1.4)),T(.8));
    }
    Contact contact(const Masses<T>& kg, T kelvin, T area, T coefficient, T dt) const {
        if (!(area >= 0 && dt >= 0 && coefficient >= 0 && std::isfinite(area+dt+coefficient)))
            throw std::invalid_argument("Invalid wall contact");
        if (!area || !dt) return {};
        const T mass = std::accumulate(kg.begin(),kg.end(),T{});
        const Mixture<T> mix(kg);
        const T wall = feedback_K();
        const T cv = std::abs(wall-kelvin) > T(1) ?
            (mix.u(wall)-mix.u(kelvin))/(wall-kelvin) : mix.cv(kelvin);
        const T h = coefficient*std::pow(kelvin,T(-.4));
        const T conductance = area*h/(1+resistance*h);
        const T exchange = dt*conductance;
        return {kelvin,exchange/(1+exchange/(mass*cv))};
    }
    // Implicit heat exchange at frozen geometry. Both contacts see the
    // same updated wall temperature, independent of their evaluation order.
    Heat exchange(Contact a, Contact b = {}) const {
        const T wall = feedback_K();
        const T rise = (a.coupling*(a.kelvin-wall)+b.coupling*(b.kelvin-wall))
                       /(capacity+a.coupling+b.coupling);
        return {a.coupling*((wall-a.kelvin)+rise), b.coupling*((wall-b.kelvin)+rise)};
    }
    void receive(Heat intoGas) {
        stored -= double(intoGas.unburned_J)+double(intoGas.burned_J);
    }
};
}

} // namespace SimulatorSandbox
