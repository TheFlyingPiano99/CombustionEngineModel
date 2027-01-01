#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <numbers>
#include <optional>
#include <vector>
#include <stdexcept>
#include <type_traits>
#include "common/constants.hpp"
#include "gas/gas_connection.hpp"
#include "gas/pipe_component.hpp"

namespace SimulatorSandbox {

/*
    Carburetted fuel system: fuel tank -> fuel pump -> carburettor float bowl -> main jet -> intake manifold.

    Environment air is drawn through the carburettor throttle, a gas connection from the air inlet (first
    component) to the intake manifold (second component). The air accelerates in the venturi, and the venturi
    depression dp = rho_air * v^2 / 2 pushes fuel from the float bowl through the main jet:
        fuel flow = Cd_jet * A_jet * sqrt(2 * rho_fuel * dp) = Cd_jet * A_jet / A_venturi * sqrt(rho_fuel / rho_air) * air flow,
    so the metered air-fuel ratio stays roughly constant over the speed range. The fuel is sprayed into the
    manifold as liquid; the manifold's thermodynamics vaporise it, cooling the charge with its latent heat.
    Reverse flow (reversion towards the air inlet) draws no fuel.

    The fuel pump moves fuel from the tank to the float bowl at up to its rated flow; the float needle valve
    stops it once the bowl is full. With the pump off or the tank dry, the engine runs on until the bowl is empty.
*/
template<class T>
struct InjectionSystemParameters {
    // Fuel tank
    T tankCapacity_kg = T(150);
    T initialTankFuel_kg = T(120);
    T fuelTemperature_Kelvin = T(Constants::roomTemperature_Kelvin);
    T fuelDensity_kg_m3 = T(720);
    unsigned int octaneRating = 95;               // must match the PRF rating of the engine's charges
    // Fuel pump and carburettor float bowl
    T pumpMaxFlowRate_kg_s = T(0.05);
    T floatBowlCapacity_kg = T(0.3);              // the bowl starts full
    T mechanicalShutoffHead_Pa = T(35000);
    T boostShutoffHead_Pa = T(45000);
    T tankHoseLength_m = T(2);
    T tankToCrankLift_m = T(0.9);
    // Carburettor
    T throttleBoreDiameter_m = T(0.06);
    T throttleDischargeCoefficient = T(0.8);
    T idleThrottleOpening = T(0.05);              // throttle stop: fraction of the bore open at closed throttle
    T venturiDiameter_m = T(0.045);
    T mainJetDiameter_m = T(0.003);               // ~12.5:1 air-fuel ratio with the default venturi
    T jetDischargeCoefficient = T(0.75);
    bool densityCompensated = false;  // aneroid-controlled pressure carburettor
    T fullBoost_kPa{};               // absolute, zero disables the boost regulator
    T boostDatum_kPa{};              // zero-lever intercept of the pressure schedule
};

template<class T>
class InjectionSystem {
    // Per-step fuel flows are far below float resolution of a full tank, so the fuel inventory is kept in
    // at least double precision.
    using Inventory = std::common_type_t<T, double>;

public:
    // The existing low-pressure tank, lift pump and small fuel inventory
    // supply the injection gallery instead of the float bowl on a diesel.
    void configureDiesel(const DieselParameters<T>& settings, T initialAngle) {
        settings.validate();
        diesel = settings;
        previousAngle = initialAngle;
        updateThrottleArea();
    }
    const DieselParameters<T>* dieselSettings() const { return diesel ? &*diesel : nullptr; }
    void addInjector(PipeComponent<T>& chamber, T offset) {
        if (!diesel || chamber.hasFixedState())
            throw std::invalid_argument("Injector requires a diesel cylinder");
        injectors.push_back({&chamber, offset});
    }

    // Integrate the part of each pump stroke actually traversed. Use the
    // valve train's 720-degree phase, not elapsed time or the wrapped crank.
    void deliverDiesel(T angle, T rpm) {
        constexpr T cycle = T(4) * std::numbers::pi_v<T>;
        const T travel = std::remainder(angle - previousAngle, cycle);
        previousAngle = angle;
        if (!diesel || travel <= 0 || rpm <= 0 || !pumpEnabled || mixture == 0) {
            lastRatio = 0;
            return;
        }
        const auto& d = *diesel;
        const T idle = std::clamp((d.idle_rpm - rpm) / (d.idle_rpm * T(.4)), T(0), T(1));
        const T governor = std::clamp((d.cutoff_rpm - rpm) / (d.cutoff_rpm - d.rated_rpm), T(0), T(1));
        const T rack = std::max(throttle, idle) * governor * mixture;
        for (const auto& nozzle : injectors) {
            const T end = std::remainder(angle + nozzle.offset + d.advance_rad, cycle);
            const T overlap = std::min(end, d.duration_rad) - std::max(T(0), end - travel);
            if (overlap <= 0) continue;
            const auto& charge = nozzle.chamber->getComposition();
            const T air = charge.mass_kg * charge.oxygenFraction / T(.23);
            const T dose = std::min(d.fullDose_kg * rack, air / d.minimumAirFuelRatio);
            const T fraction = overlap / d.duration_rad;
            const T fuel = T(std::min(floatBowlFuel_kg, Inventory(dose * fraction)));
            lastRatio = air > 0 ? fuel / (fraction * air) : T(0);
            if (fuel <= 0) continue;
            nozzle.chamber->injectLiquidFuel(fuel, parameters.fuelTemperature_Kelvin, parameters.octaneRating);
            floatBowlFuel_kg = std::max(Inventory(0), floatBowlFuel_kg - fuel);
            totalFuelConsumed_kg += fuel;
        }
    }

    InjectionSystem(GasConnection<T>& throttleConnection, const InjectionSystemParameters<T>& parameters = {})
        : throttleConnection(&throttleConnection), parameters(parameters),
          tankFuel_kg(parameters.initialTankFuel_kg), floatBowlFuel_kg(parameters.floatBowlCapacity_kg) {
        const auto& p = parameters;
        const auto positive = [](T value) { return std::isfinite(value) && value > T(0); };
        if (!positive(p.tankCapacity_kg) || !std::isfinite(p.initialTankFuel_kg) || p.initialTankFuel_kg < T(0)
            || p.initialTankFuel_kg > p.tankCapacity_kg || !positive(p.fuelTemperature_Kelvin)
            || !positive(p.fuelDensity_kg_m3) || p.octaneRating > 100
            || !std::isfinite(p.pumpMaxFlowRate_kg_s) || p.pumpMaxFlowRate_kg_s < T(0)
            || !positive(p.mechanicalShutoffHead_Pa) || !positive(p.boostShutoffHead_Pa)
            || !positive(p.tankHoseLength_m)
            || !std::isfinite(p.tankToCrankLift_m)
            || !std::isfinite(p.floatBowlCapacity_kg) || p.floatBowlCapacity_kg < T(0)
            || !positive(p.throttleBoreDiameter_m) || !positive(p.venturiDiameter_m)
            || !std::isfinite(p.mainJetDiameter_m) || p.mainJetDiameter_m < T(0)
            || !std::isfinite(p.jetDischargeCoefficient) || p.jetDischargeCoefficient < T(0)
            || p.jetDischargeCoefficient > T(1) || !(p.fullBoost_kPa >= p.boostDatum_kPa && p.boostDatum_kPa >= 0)
            || !std::isfinite(p.idleThrottleOpening) || p.idleThrottleOpening < T(0) || p.idleThrottleOpening > T(1)) {
            throw std::invalid_argument("Invalid fuel tank, pump or carburettor parameters");
        }
        updateThrottleArea();
    }

    InjectionSystem(const InjectionSystem&) = delete;
    InjectionSystem& operator=(const InjectionSystem&) = delete;

    // Pumps fuel into the float bowl and meters fuel into the manifold for the air that flowed through the
    // throttle during the last gas exchange.
    void update(T deltaTime) {
        if (!std::isfinite(deltaTime) || deltaTime < T(0)) {
            throw std::invalid_argument("Invalid injection system timestep");
        }
        if (deltaTime == T(0)) {
            return;
        }
        const Inventory bowlRoom_kg = Inventory(parameters.floatBowlCapacity_kg) - floatBowlFuel_kg;
        if (pumpEnabled && tankFuel_kg > 0 && bowlRoom_kg > 0) {
            const auto feed = solveFeed();
            const T requested_m3_s = feed[0] + feed[1];
            const Inventory pumped = std::min({Inventory(requested_m3_s * parameters.fuelDensity_kg_m3) * deltaTime,
                                               bowlRoom_kg, tankFuel_kg});
            if (pumped > 0) {
                tankFuel_kg -= pumped;
                floatBowlFuel_kg += pumped;
                const Inventory volume = pumped / parameters.fuelDensity_kg_m3;
                pumpedVolume_m3 += volume;
                boostVolume_m3 += volume * (feed[1] / requested_m3_s);
            }
        }
        if (diesel) return;
        const T airFlow_kg_s = getAirFlowRate_kg_s();
        if (airFlow_kg_s <= T(0) || floatBowlFuel_kg <= 0) {
            return;
        }
        const T metered = std::min(T(floatBowlFuel_kg), getMeteredFuelAirRatio() * airFlow_kg_s * deltaTime);
        if (!std::isfinite(metered)) {
            throw std::runtime_error("Carburettor fuel flow is not representable");
        }
        if (metered <= T(0)) {
            return;
        }
        throttleConnection->getSecondComponent().injectLiquidFuel(metered, parameters.fuelTemperature_Kelvin,
                                                                  parameters.octaneRating);
        floatBowlFuel_kg -= metered;
        totalFuelConsumed_kg += metered;
    }

    // Throttle position from 0 (closed against the idle stop) to 1 (wide open).
    void setThrottle(T opening) {
        if (!std::isfinite(opening) || opening < T(0) || opening > T(1)) {
            throw std::invalid_argument("Throttle opening must be in [0, 1]");
        }
        throttle = opening;
        boostTrim = std::min(boostTrim, .85 * double(throttle));
        updateThrottleArea();
    }
    T getThrottle() const { return throttle; }

    // Negative feedback trims the butterfly, never the pilot's lever or the
    // charge pressure directly. A fully open valve cannot manufacture boost.
    void regulateBoost(T manifold_kPa, T dt) {
        if (parameters.fullBoost_kPa <= 0) return;
        const T target = std::lerp(parameters.boostDatum_kPa, parameters.fullBoost_kPa, throttle);
        const T error = (manifold_kPa - target) / parameters.fullBoost_kPa;
        boostTrim = std::clamp(boostTrim + double(error) * dt * 12, 0., double(throttle) * .85);
        updateThrottleArea();
    }

    // Mixture control: scales the main jet flow; 1 is full rich, 0 is idle cut-off.
    void setMixture(T mixture) {
        if (!std::isfinite(mixture) || mixture < T(0) || mixture > T(1)) {
            throw std::invalid_argument("Mixture setting must be in [0, 1]");
        }
        this->mixture = mixture;
    }
    T getMixture() const { return mixture; }

    void setFuelPumpEnabled(bool enabled) { pumpEnabled = enabled; }
    bool isFuelPumpEnabled() const { return pumpEnabled; }
    // Pump speeds relative to their rated speeds.
    void setFuelPumpDelivery(T fraction) { setFuelPumpDelivery(fraction, T(0)); }
    void setFuelPumpDelivery(T mechanical, T boost) {
        mechanicalSpeed = std::clamp(mechanical, T(0), T(1));
        boostSpeed = std::clamp(boost, T(0), T(1));
    }
    void setFeedPlumbing(T mechanicalResistance, T boostResistance, T sharedResistance, T lift_m) {
        const auto valid = [](T v) { return std::isfinite(v) && v >= T(0); };
        if (!valid(mechanicalResistance) || !valid(boostResistance) || !valid(sharedResistance) || !std::isfinite(lift_m)) {
            throw std::invalid_argument("Invalid fuel feed resistance or lift");
        }
        feedResistance = {mechanicalResistance, boostResistance, sharedResistance};
        lift_Pa = parameters.fuelDensity_kg_m3 * T(9.81) * lift_m;
    }

    // Adds fuel to the tank up to its capacity; returns the mass actually taken.
    T refuel(T fuelMass_kg) {
        if (!std::isfinite(fuelMass_kg) || fuelMass_kg < T(0)) {
            throw std::invalid_argument("Refuelled mass must be nonnegative and finite");
        }
        const Inventory taken = std::min(Inventory(fuelMass_kg), Inventory(parameters.tankCapacity_kg) - tankFuel_kg);
        tankFuel_kg += taken;
        return T(taken);
    }

    T getTankFuel_kg() const { return T(tankFuel_kg); }
    T getFloatBowlFuel_kg() const { return T(floatBowlFuel_kg); }
    T getTotalFuelConsumed_kg() const { return T(totalFuelConsumed_kg); }
    double getPumpedVolume_m3() const { return pumpedVolume_m3; }
    double getBoostVolume_m3() const { return boostVolume_m3; }
    // Air drawn into the intake manifold; negative during reversion.
    T getAirFlowRate_kg_s() const { return throttleConnection->getMassFlowRate_kg_s(); }

    // Fuel-air mass ratio the main jet meters at the current inlet air density and mixture setting
    // (while the float bowl holds fuel).
    T getMeteredFuelAirRatio() const {
        if (diesel) return lastRatio;
        const auto& inlet = throttleConnection->getFirstComponent();
        const auto& air = inlet.getComposition();
        const T airDensity_kg_m3 = air.mass_kg * (T(1) - air.liquidFuelFraction) / inlet.getVolume_m3();
        // A compensated diaphragm meters against mass flow rather than
        // enriching as inlet density falls. Jet area still sets calibration.
        return getJetFlowCoefficient() * std::sqrt(parameters.fuelDensity_kg_m3 /
            (parameters.densityCompensated ? T(1.225) : airDensity_kg_m3));
    }
    const GasConnection<T>& getThrottleConnection() const { return *throttleConnection; }
    const InjectionSystemParameters<T>& getParameters() const { return parameters; }

private:
    std::array<T, 2> solveFeed() const {
        if (parameters.pumpMaxFlowRate_kg_s <= T(0)) {
            return {};
        }
        const T rated = parameters.pumpMaxFlowRate_kg_s / parameters.fuelDensity_kg_m3;
        const std::array head{parameters.mechanicalShutoffHead_Pa, parameters.boostShutoffHead_Pa};
        const std::array speed{mechanicalSpeed, boostSpeed};
        std::array<T, 2> g{};
        for (std::size_t i = 0; i < g.size(); ++i) {
            if (speed[i] > T(0) && head[i] > lift_Pa) {
                g[i] = T(1) / (feedResistance[i] + head[i] / (rated * speed[i]));
            }
        }
        // Eliminate the two junction pressures: the common line drop is R * (Qmechanical + Qboost).
        // A non-return valve removes a branch if the other pump holds the outlet above its shutoff head.
        for (int pass = 0; pass < 2; ++pass) {
            const T drop = (lift_Pa + feedResistance[2] * (g[0] * head[0] + g[1] * head[1]))
                         / (T(1) + feedResistance[2] * (g[0] + g[1]));
            if (g[0] > T(0) && head[0] < drop) {
                g[0] = T(0);
            } else if (g[1] > T(0) && head[1] < drop) {
                g[1] = T(0);
            } else {
                return {g[0] * (head[0] - drop), g[1] * (head[1] - drop)};
            }
        }
        throw std::logic_error("Fuel feed check valves did not converge");
    }

    static T circleArea(T diameter) { return std::numbers::pi_v<T> * diameter * diameter / T(4); }

    // Fuel mass per air mass at equal fuel and air density, including the mixture control.
    T getJetFlowCoefficient() const {
        return mixture * parameters.jetDischargeCoefficient * circleArea(parameters.mainJetDiameter_m)
               / circleArea(parameters.venturiDiameter_m);
    }

    void updateThrottleArea() {
        const T opening = parameters.idleThrottleOpening + (T(1) - parameters.idleThrottleOpening) * (throttle - T(boostTrim));
        throttleConnection->setOpeningArea_m2(circleArea(parameters.throttleBoreDiameter_m) * (diesel ? T(1) : opening));
    }

    struct Injector { PipeComponent<T>* chamber; T offset; };
    std::vector<Injector> injectors;
    std::optional<DieselParameters<T>> diesel;
    T previousAngle{}, lastRatio{};
    double boostTrim{};
    GasConnection<T>* throttleConnection;
    InjectionSystemParameters<T> parameters;
    Inventory tankFuel_kg;
    Inventory floatBowlFuel_kg;
    Inventory totalFuelConsumed_kg = 0;
    double pumpedVolume_m3 = 0;
    double boostVolume_m3 = 0;
    T throttle = T(1);
    T mixture = T(1);
    bool pumpEnabled = true;
    T mechanicalSpeed = T(1), boostSpeed = T(0);
    std::array<T, 3> feedResistance{};
    T lift_Pa = T(0);
};

} // namespace SimulatorSandbox
