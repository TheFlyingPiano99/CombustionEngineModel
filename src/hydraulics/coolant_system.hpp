#pragma once
#include <algorithm>
#include <cmath>
#include <optional>
#include <stdexcept>
#include <utility>
#include <vector>
#include "common/constants.hpp"
#include "mechanics/crankshaft.hpp"
#include "mechanics/driveshaft.hpp"
#include "layout/engine_layout.hpp"
#include "hydraulics/lubrication.hpp"
#include "hydraulics/fluid_loss.hpp"
#include "mechanics/mechanical_component.hpp"
#include "gas/pipe_component.hpp"

namespace SimulatorSandbox {

/*
    Liquid cooling loop: water-glycol in the cylinder jackets, a crank-driven pump, manual radiator valves and a
    radiator in the propeller slipstream.
    The coolant and the block metal wetted by it form one thermal mass. It takes exactly the heat the cylinder
    walls give to their jackets (each jacket is the wall's external side, held at the coolant temperature) and
    the oil cooler's heat, and gives heat to the air through the radiator and the block surface.
    The operator sets the radiator opening. Closing it opens the bypass; fully open, the pump feeds the radiator.
    The radiator is a crossflow exchanger (epsilon-NTU, both fluids unmixed). Its air speed is the mean speed
    through the radiator cores in the airflow simulation when one runs around the engine, otherwise an estimate
    from the propeller slipstream; its conductance grows with the air speed (Re^0.8). Above the boiling point at the pressure cap the
    jackets blanket with vapour and pass less heat, so an overheated engine runs away instead of recovering.
    The radiator cores' geometry (setRadiators) fixes their face area.
*/
template<class T>
struct CoolantSystemParameters {
    T coolantMass_kg = T(20);
    T coolantSpecificHeat_J_kgK = T(3600);     // 30 % ethylene glycol in water
    T coolantDensity_kg_m3 = T(1040);
    T blockHeatCapacity_J_K = T(40000);        // jackets, heads and hoses wetted by the coolant
    T initialTemperature_K = T(Constants::roomTemperature_Kelvin);
    T pumpDisplacement_m3_per_rad = T(1.5e-5); // per crankshaft radian
    T auxiliaryPumpFlow_m3_s = T(1.2e-3);      // the electric auxiliary pump's at its rated speed, if fitted
    T radiatorFaceArea_m2 = T(0.3);
    T radiatorConductance_W_K = T(3000);       // UA at the reference air speed
    T referenceAirSpeed_m_s = T(25);
    T slipstreamFactor = T(1.5);               // radiator air speed / mean propeller disc inflow
    // The CFD's speed through a radiator core over the free slipstream speed the radiator is rated in: the core's
    // pressure loss (CFD_simulation::Settings::Radiator) slows the air through it to about this share.
    T coreSpeedRatio = T(0.45);
    T minimumAirSpeed_m_s = T(1.5);            // breeze and natural convection
    T airDensity_kg_m3 = T(1.2);
    T airSpecificHeat_J_kgK = T(1005);
    T ambientTemperature_K = T(Constants::roomTemperature_Kelvin);
    T surfaceConductance_W_K = T(15);          // block and hoses to the air around them
    T boilingTemperature_K = T(390);           // at the pressure cap
    T capGauge_Pa{};
    bool steamSeparator = false;
    T boilingJacketConductance = T(0.3);       // share of the jacket conductance left under a vapour blanket
};

template<class T>
struct CoolantState {
    T temperature_K;
    T cylinderHeat_W;          // from the cylinder walls, smoothed (~0.2 s)
    T oilCoolerHeat_W;         // from the oil, smoothed
    T radiatorHeat_W;          // to the air, smoothed
    T radiatorOpening;         // 0 shut .. 1 fully open
    T radiatorAirSpeed_m_s;
    T radiatorFlow_m3_s;
    bool boiling;
    FluidInventory inventory;
};

template<class T>
class CoolantSystem : public MechanicalComponent<T> {
public:
    CoolantSystem(const CoolantSystemParameters<T>& parameters, std::vector<PipeComponent<T>*> jackets,
                  const Crankshaft<T>& crankshaft, const Driveshaft<T>* driveshaft,
                  LubricationSystem<T>* lubrication)
        : p(parameters), jackets(std::move(jackets)), crankshaft(&crankshaft), driveshaft(driveshaft),
          lubrication(lubrication), temperature_K(parameters.initialTemperature_K) {
        validate();
        setPressure(101.325);
        for (auto* jacket : this->jackets) {
            if (!jacket) {
                throw std::invalid_argument("A coolant jacket needs a cylinder pipe");
            }
            jacketConductance_W_K.push_back(jacket->getExternalHeatTransfer_W_K());
        }
        applyTemperature();
    }

    void calculateForces() override {}

    void updateConfiguration(T dt) override {
        T cylinderHeat_J = T(0);
        for (auto* jacket : jackets) {
            cylinderHeat_J += jacket->takeExternalHeat_J();
        }
        const T oilHeat_J = lubrication ? lubrication->takeCoolerHeat_J() : T(0);

        const T coolant = T(temperature_K);
        radiatorFlow_m3_s = networkRadiatorFlow_m3_s.value_or(
            pumpDelivery_m3_s() * radiatorOpening);
        const auto* propeller = driveshaft ? driveshaft->getPropeller() : nullptr;
        const auto simulated = propeller ? propeller->getRadiatorAirSpeed_m_s() : std::optional<T>{};
        airSpeed_m_s = std::max(p.minimumAirSpeed_m_s,
                                simulated ? std::abs(*simulated) / p.coreSpeedRatio
                                : propeller ? p.slipstreamFactor * std::abs(propeller->getMeanInflow_m_s()) : ramAirSpeed_m_s);
        const T airCapacity = p.airDensity_kg_m3 * p.radiatorFaceArea_m2 * airSpeed_m_s * p.airSpecificHeat_J_kgK;
        const T coolantCapacity = radiatorFlow_m3_s * p.coolantDensity_kg_m3 * p.coolantSpecificHeat_J_kgK;
        T radiator_W = T(0);
        const T minimum = std::min(airCapacity, coolantCapacity);
        if (minimum > T(0)) {
            const T ratio = minimum / std::max(airCapacity, coolantCapacity);
            const T ntu = p.radiatorConductance_W_K * std::pow(airSpeed_m_s / p.referenceAirSpeed_m_s, T(0.8)) / minimum;
            const T effectiveness = T(1) - std::exp(std::pow(ntu, T(0.22)) / ratio * std::expm1(-ratio * std::pow(ntu, T(0.78))));
            radiator_W = effectiveness * minimum * (coolant - p.ambientTemperature_K);
        }
        const T surface_W = p.surfaceConductance_W_K * (coolant - p.ambientTemperature_K);
        temperature_K += (double(cylinderHeat_J) + double(oilHeat_J) - double(radiator_W + surface_W) * double(dt))
                         / double(heatCapacity_J_K());
        temperature_K = std::max(temperature_K, 1.0);
        // Steam lifts the header cap. Some boils inside, the rest flashes from
        // the expelled liquid as it depressurises outside the cap.
        const double head = std::max(0.0, saturation_Pa(temperature_K) - ambient_Pa);
        const double latent_J_kg = 2.25e6;
        const double boil = p.steamSeparator ? 1.0 : std::clamp((temperature_K - capBoiling_K) / 60.0, 0.0, 0.85);
        const double flash = std::clamp((temperature_K - ambientBoiling_K)
                                       * p.coolantSpecificHeat_J_kgK / latent_J_kg, 0.0, 1.0);
        inventory.discharge(dt, head, cap_Pa, density_kg_m3(), 22e-6,
                            boil + (1 - boil) * flash, 1.5);
        // Flashing outside consumes the jet's own enthalpy, not the block's.
        const double cooling_K = inventory.rate() * dt * boil * latent_J_kg / heatCapacity_J_K();
        temperature_K -= std::min(cooling_K, std::max(0.0, temperature_K - capBoiling_K));
        applyTemperature();

        const T smoothing = -std::expm1(-dt / smoothingTime_s);
        meanCylinderHeat_W += smoothing * (cylinderHeat_J / dt - meanCylinderHeat_W);
        meanOilHeat_W += smoothing * (oilHeat_J / dt - meanOilHeat_W);
        meanRadiatorHeat_W += smoothing * (radiator_W - meanRadiatorHeat_W);
    }

    // The electric auxiliary pump's share of its rated flow, in parallel with the engine-driven pump.
    void setAuxiliaryPumpSpeed(T speed) {
        auxiliaryFlow_m3_s = p.auxiliaryPumpFlow_m3_s * std::clamp(speed, T(0), T(1.5));
    }

    T mechanicalPumpFlow_m3_s() const {
        return engine_components::Pump::displacementFlow(p.pumpDisplacement_m3_per_rad, crankshaft->getSpeed_rad_s());
    }
    T auxiliaryPumpFlow_m3_s() const { return auxiliaryFlow_m3_s; }
    T pumpDelivery_m3_s() const {
        return (mechanicalPumpFlow_m3_s() + auxiliaryFlow_m3_s) * T(inventory.pickup());
    }
    const FluidInventory& fluid() const { return inventory; }
    void refill() {
        inventory.refill(temperature_K, p.ambientTemperature_K, p.coolantSpecificHeat_J_kgK, p.blockHeatCapacity_J_K);
        applyTemperature();
    }
    T density_kg_m3() const { return p.coolantDensity_kg_m3; }
    T viscosity_Pas() const { return T(0.002) * std::exp(T(-0.02) * std::clamp(T(temperature_K) - T(293), T(-40), T(85))); }
    T getRadiatorOpening() const { return radiatorOpening; }
    void setRamAirSpeed_m_s(T speed) { ramAirSpeed_m_s=std::max(T(0),speed); }
    void setRadiatorOpening(T opening) {
        if (!(opening >= T(0) && opening <= T(1))) {
            throw std::invalid_argument("Radiator opening must be between 0 and 1");
        }
        radiatorOpening = opening;
    }
    void setNetworkRadiatorFlow(std::optional<T> flow_m3_s) { networkRadiatorFlow_m3_s = flow_m3_s; }

    CoolantState<T> getState() const {
        return {T(temperature_K), meanCylinderHeat_W, meanOilHeat_W, meanRadiatorHeat_W, radiatorOpening, airSpeed_m_s,
                radiatorFlow_m3_s, inventory.remaining_kg > 0 && temperature_K >= capBoiling_K, inventory};
    }

    void setAmbient(T kelvin, T density, T pressure_kPa = T(101.325)) {
        setPressure(pressure_kPa);
        p.ambientTemperature_K = kelvin;
        p.airDensity_kg_m3 = density;
        applyTemperature(); // keep water jackets at coolant, not outside temperature
    }

    T getTemperature_K() const { return T(temperature_K); }
    // Soaks the coolant (and the jackets' outer side) at this temperature, e.g. a pre-warmed engine.
    void setTemperature_K(T kelvin) {
        if (!(std::isfinite(kelvin) && kelvin > T(0))) {
            throw std::invalid_argument("Coolant temperature must be positive and finite");
        }
        temperature_K = kelvin;
        applyTemperature();
    }

    T heatCapacity_J_K() const { return std::max(T(1), T(inventory.remaining_kg) * p.coolantSpecificHeat_J_kgK + p.blockHeatCapacity_J_K); }

    // The radiator cores, in the block frame, the air flowing along x through them; they set the face area.
    void setRadiators(std::vector<VesselLayout<T>> cores) {
        T area = T(0);
        for (const auto& core : cores) {
            if (core.role != VesselRole::radiator || !(core.halfSize_m[0] > T(0) && core.halfSize_m[1] > T(0)
                                                       && core.halfSize_m[2] > T(0))) {
                throw std::invalid_argument("Radiator cores need the radiator role and positive sizes");
            }
            area += radiatorFaceArea_m2(core);
        }
        radiators = std::move(cores);
        p.radiatorFaceArea_m2 = area;
    }
    const std::vector<VesselLayout<T>>& getRadiators() const { return radiators; }
    T getRadiatorFaceArea_m2() const { return p.radiatorFaceArea_m2; }

private:
    // Approximate water/glycol saturation curve, calibrated to the design's
    // sea-level boiling point. The spring holds gauge, not absolute, pressure.
    static double saturation_Pa(double kelvin) {
        return 101325 * std::exp(4900 * (1.0 / 378 - 1.0 / kelvin));
    }
    void setPressure(double kPa) {
        ambient_Pa = kPa * 1000;
        cap_Pa = p.capGauge_Pa > 0 ? double(p.capGauge_Pa) : std::max(0.0, saturation_Pa(p.boilingTemperature_K) - 101325);
        const auto boiling = [](double pa) { return 1 / (1.0 / 378 - std::log(pa / 101325) / 4900); };
        ambientBoiling_K = boiling(ambient_Pa);
        capBoiling_K = boiling(ambient_Pa + cap_Pa);
    }
    double ambient_Pa{}, cap_Pa{}, ambientBoiling_K{}, capBoiling_K{};
    std::optional<T> networkRadiatorFlow_m3_s;
    static constexpr T smoothingTime_s = T(0.2);
    static constexpr T vapourBlanketRange_K = T(10);

    static T smoothStep(T x) {
        x = std::clamp(x, T(0), T(1));
        return x * x * (T(3) - T(2) * x);
    }

    void applyTemperature() {
        const T coolant = T(temperature_K);
        const T blanket = smoothStep((coolant - T(capBoiling_K)) / vapourBlanketRange_K);
        const T wet = T(inventory.level());
        const T share = wet * (T(1) - (T(1) - p.boilingJacketConductance) * blanket);
        for (std::size_t i = 0; i < jackets.size(); ++i) {
            jackets[i]->setExternalTemperature_Kelvin(coolant);
            jackets[i]->setExternalHeatTransfer_W_K(jacketConductance_W_K[i] * share);
        }
        if (lubrication) {
            lubrication->setCoolerTemperature_K(coolant, wet);
        }
    }

    void validate() const {
        const auto positive = [](T value) { return std::isfinite(value) && value > T(0); };
        if (!(p.capGauge_Pa >= 0) || !positive(p.coolantMass_kg) || !positive(p.coolantSpecificHeat_J_kgK) || !positive(p.coolantDensity_kg_m3)
            || !(p.blockHeatCapacity_J_K >= T(0)) || !positive(p.initialTemperature_K)
            || !(p.pumpDisplacement_m3_per_rad >= T(0))
            || !(p.radiatorFaceArea_m2 >= T(0)) || !(p.radiatorConductance_W_K >= T(0))
            || !positive(p.referenceAirSpeed_m_s) || !(p.slipstreamFactor >= T(0)) || !positive(p.coreSpeedRatio)
            || !positive(p.minimumAirSpeed_m_s)
            || !positive(p.airDensity_kg_m3) || !positive(p.airSpecificHeat_J_kgK) || !positive(p.ambientTemperature_K)
            || !(p.surfaceConductance_W_K >= T(0)) || !positive(p.boilingTemperature_K)
            || !(p.boilingJacketConductance >= T(0) && p.boilingJacketConductance <= T(1))) {
            throw std::invalid_argument("Invalid coolant system parameters");
        }
    }

    CoolantSystemParameters<T> p;
    FluidInventory inventory{double(p.coolantMass_kg)};
    std::vector<PipeComponent<T>*> jackets;
    std::vector<T> jacketConductance_W_K;
    const Crankshaft<T>* crankshaft;
    const Driveshaft<T>* driveshaft;
    LubricationSystem<T>* lubrication;
    std::vector<VesselLayout<T>> radiators;
    double temperature_K;  // double: per-step changes are below float resolution
    T radiatorOpening = T(0);
    T radiatorFlow_m3_s = T(0);
    T auxiliaryFlow_m3_s = T(0);
    T airSpeed_m_s = T(0);
    T ramAirSpeed_m_s = T(0);
    T meanCylinderHeat_W = T(0);
    T meanOilHeat_W = T(0);
    T meanRadiatorHeat_W = T(0);
};

} // namespace SimulatorSandbox
