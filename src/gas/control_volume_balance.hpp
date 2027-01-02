#pragma once
#include "gas/fuel_composition.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>
#include <string>
#include <utility>

namespace SimulatorSandbox {

namespace gas_audit {
// Species are grouped by conserved chemical inventory, not phase. Evaporation
// moves energy but does not create fuel. Momentum is along the duct axis.
struct Inventory {
    double mass_kg = 0, fuel_kg = 0, oxygen_kg = 0, inert_kg = 0, products_kg = 0;
    double momentum_Ns = 0, energy_J = 0;

    template<class T>
    static Inventory gas(const FuelComposition<T>& parcel, double speed_m_s = 0) {
        const double mass = parcel.mass_kg;
        return {mass, mass * (double(parcel.liquidFuelFraction) + parcel.vaporisedFuelFraction
                            + parcel.gasFuelFraction),
                mass * parcel.oxygenFraction, mass * parcel.inertGasFraction, mass * parcel.exhaustGasFraction,
                mass * speed_m_s, parcel.getInternalEnergy_J() + .5 * mass * speed_m_s * speed_m_s};
    }

    static Inventory reaction(double fuel_kg, double oxygenPerFuel, double heatingValue_J_kg) {
        const double oxygen = fuel_kg * oxygenPerFuel;
        return {0, -fuel_kg, -oxygen, 0, fuel_kg + oxygen, 0, fuel_kg * heatingValue_J_kg};
    }
};

struct Tolerance {
    double mass_kg, impulse_Ns, energy_J, relative;
};

// One ledger per boundary and time window. Store throughput independently of
// signed totals so a large inflow followed by an equal outflow has a scale.
class Balance {
    struct Term {
        const char* name;
        double Inventory::*field;
        double Tolerance::*absolute;
    };
    static constexpr Term terms[] = {
        {"mass_kg",&Inventory::mass_kg,&Tolerance::mass_kg},
        {"fuel_kg",&Inventory::fuel_kg,&Tolerance::mass_kg},
        {"oxygen_kg",&Inventory::oxygen_kg,&Tolerance::mass_kg},
        {"inert_kg",&Inventory::inert_kg,&Tolerance::mass_kg},
        {"products_kg",&Inventory::products_kg,&Tolerance::mass_kg},
        {"momentum_Ns",&Inventory::momentum_Ns,&Tolerance::impulse_Ns},
        {"energy_J",&Inventory::energy_J,&Tolerance::energy_J}
    };
    std::string boundary;
    double start_s;
    Inventory initial, net{}, throughput{};

    void post(const Inventory& transfer, double sign) {
        for (const auto& term : terms) {
            const auto field = term.field;
            net.*field += sign * (transfer.*field);
            throughput.*field += std::abs(transfer.*field);
        }
    }
public:
    Balance(std::string name, double time_s, Inventory state)
        : boundary(std::move(name)), start_s(time_s), initial(state) {}
    void receive(const Inventory& transfer) { post(transfer, 1); }
    void send(const Inventory& transfer) { post(transfer, -1); }
    void transferTo(Balance& receiver, const Inventory& transfer) {
        send(transfer);
        receiver.receive(transfer);
    }

    Inventory residual(const Inventory& final) const {
        Inventory result;
        for (const auto& term : terms) {
            const auto field = term.field;
            result.*field = (final.*field) - (initial.*field) - (net.*field);
        }
        return result;
    }

    void verify(double end_s, const Inventory& final, const Tolerance& tolerance) const {
        const auto error = residual(final);
        for (const auto& term : terms) {
            const double limit = tolerance.*term.absolute + tolerance.relative * (throughput.*term.field);
            if (!std::isfinite(limit) || !std::isfinite(error.*term.field) || std::abs(error.*term.field) > limit)
                throw std::runtime_error(boundary + " [" + std::to_string(start_s) + ", "
                    + std::to_string(end_s) + "] s: unbalanced " + term.name);
        }
    }
};
}

} // namespace SimulatorSandbox
