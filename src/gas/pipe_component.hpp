#pragma once
#include <cmath>
#include <utility>
#include "gas/fuel_composition.hpp"
#include "common/constants.hpp"

namespace SimulatorSandbox {

template<class T>
class GasConnection;

/*
    Represents a component containing a mixture in an available volume.
*/
template<class T>
class PipeComponent {
public:
    explicit PipeComponent(const FuelComposition<T>& initialComposition = {},
                         T wallTemperature_Kelvin = T(Constants::roomTemperature_Kelvin),
                         T initialVolume_m3 = T(0.001))
        : pipeTemperature_Kelvin(wallTemperature_Kelvin), composition(initialComposition),
          volume_m3(initialVolume_m3), pressure_kPa(composition.getPressure_kPa(volume_m3)) {
        if (!std::isfinite(pipeTemperature_Kelvin) || pipeTemperature_Kelvin <= T(0)) {
            throw std::invalid_argument("Pipe wall temperature must be positive and finite");
        }
    }

    T getTemperature_Kelvin() const { return composition.getTemperature_Kelvin(); }
    T getPressure_kPa() const { return pressure_kPa; }
    T getVolume_m3() const { return volume_m3; }
    const FuelComposition<T>& getComposition() const { return composition; }

    // Replaces the mixture filling this component; it is validated against the current volume.
    // A pipe holding a fixed state takes the new mixture as its fixed state.
    void setComposition(const FuelComposition<T>& newComposition) {
        const T newPressure = newComposition.getPressure_kPa(volume_m3);
        composition = newComposition;
        pressure_kPa = newPressure;
        if (fixedState) {
            setFixedState(true);
        }
    }

    // A fixed-state pipe is an ideal reservoir (e.g. a carburettor fed from a constant supply): after every
    // gas exchange, evolution or volume change it returns to the current mixture, temperature and pressure,
    // with its mass scaled to the volume.
    void setFixedState(bool fixed) {
        fixedState = fixed;
        fixedComposition = composition;
        fixedVolume_m3 = volume_m3;
    }

    bool hasFixedState() const { return fixedState; }

    GasConnection<T> connectGas(PipeComponent& other, T openingArea_m2,
                                T dischargeCoefficient = T(0.7));

    T getWallTemperature_Kelvin() const { return T(pipeTemperature_Kelvin); }
    double getTotalFuelBurned_kg() const { return totalFuelBurned_kg; }
    T getWallHeatCapacity_J_K() const { return wallHeatCapacity_J_K; }
    T getExternalHeatTransfer_W_K() const { return externalHeatTransfer_W_K; }
    T getExternalTemperature_Kelvin() const { return externalTemperature_Kelvin; }

    void setWallTemperature_Kelvin(T wallTemperature_Kelvin) {
        if (!std::isfinite(wallTemperature_Kelvin) || wallTemperature_Kelvin <= T(0)) {
            throw std::invalid_argument("Pipe wall temperature must be positive and finite");
        }
        pipeTemperature_Kelvin = wallTemperature_Kelvin;
    }

    // Heat put into the wall from outside the gas (e.g. piston friction); ignored by an ideal reservoir wall.
    void addWallHeat_J(T heat_J) {
        if (wallHeatCapacity_J_K > T(0) && std::isfinite(heat_J)) {
            pipeTemperature_Kelvin = std::max(1.0, pipeTemperature_Kelvin + double(heat_J) / double(wallHeatCapacity_J_K));
        }
    }

    void setExternalHeatTransfer_W_K(T conductance_W_K) {
        if (!std::isfinite(conductance_W_K) || conductance_W_K < T(0)) {
            throw std::invalid_argument("External heat transfer must be finite and nonnegative");
        }
        externalHeatTransfer_W_K = conductance_W_K;
    }

    // Moves the surroundings, e.g. the coolant jacket following the coolant loop temperature.
    void setExternalTemperature_Kelvin(T kelvin) {
        if (!std::isfinite(kelvin) || kelvin <= T(0)) {
            throw std::invalid_argument("External temperature must be positive and finite");
        }
        externalTemperature_Kelvin = kelvin;
    }

    // Heat the wall has given to its surroundings since the last call (negative if it took heat), then resets.
    T takeExternalHeat_J() { return T(std::exchange(externalHeat_J, 0.0)); }

    // Gives the wall a finite thermal mass, so it is heated or cooled by the gas inside and exchanges heat
    // with the surroundings through the external conductance (h*A, e.g. cooling fins in the air flow).
    // A heat capacity of zero makes the wall an ideal heat reservoir that stays at its current temperature.
    void setWallThermalProperties(T heatCapacity_J_K, T externalHeatTransfer_W_K = T(0),
                                  T externalTemperature_Kelvin = T(Constants::roomTemperature_Kelvin)) {
        if (!std::isfinite(heatCapacity_J_K) || heatCapacity_J_K < T(0)
            || !std::isfinite(externalHeatTransfer_W_K) || externalHeatTransfer_W_K < T(0)
            || !std::isfinite(externalTemperature_Kelvin) || externalTemperature_Kelvin <= T(0)) {
            throw std::invalid_argument("Invalid pipe wall thermal properties");
        }
        wallHeatCapacity_J_K = heatCapacity_J_K;
        this->externalHeatTransfer_W_K = externalHeatTransfer_W_K;
        this->externalTemperature_Kelvin = externalTemperature_Kelvin;
    }

    // Advances the gas at the current, unchanged volume and returns the new pressure.
    // The heat the gas exchanges with the wall is taken from (or given to) a wall with finite heat capacity,
    // which in turn relaxes towards the external temperature.
    void setGasWallRate(T rate) {
        if (!(rate >= 0 && std::isfinite(rate))) throw std::invalid_argument("Invalid gas-wall heat transfer rate");
        gasWallRate_per_s = rate;
    }
    T evolve(T timeStep) { return evolve(timeStep, gasWallRate_per_s); }
    T evolveDiesel(T timeStep, const DieselParameters<T>& diesel) {
        return evolve(timeStep, gasWallRate_per_s, &diesel);
    }
    T evolve(T timeStep, T heatTransferRate_per_s, const DieselParameters<T>* diesel = nullptr) {
        if (fixedState) {
            restoreFixedState();
            return pressure_kPa;
        }
        T heatFromWall_J = T(0);
        T fuelBurned_kg = T(0);
        pressure_kPa = composition.evolve(timeStep, T(pipeTemperature_Kelvin), volume_m3, isSpark,
                                          heatTransferRate_per_s, &heatFromWall_J, wallHeatCapacity_J_K,
                                          &fuelBurned_kg, diesel);
        totalFuelBurned_kg += double(fuelBurned_kg);
        if (wallHeatCapacity_J_K > T(0)) {
            // The coupled integration never takes the wall past the gas temperature, so the wall receives
            // exactly the heat the gas lost; the external loss is then integrated exactly over the step.
            const double wall = pipeTemperature_Kelvin - double(heatFromWall_J) / double(wallHeatCapacity_J_K);
            const double external = double(externalTemperature_Kelvin);
            pipeTemperature_Kelvin = external + (wall - external)
                * std::exp(-double(timeStep) * double(externalHeatTransfer_W_K) / double(wallHeatCapacity_J_K));
            externalHeat_J += double(wallHeatCapacity_J_K) * (wall - pipeTemperature_Kelvin);
        }
        return pressure_kPa;
    }

    // Explicit geometry change (e.g. piston motion); adiabatically compresses or expands the gas.
    T changeVolume_m3(T newVolume_m3) {
        pressure_kPa = composition.changeVolume_m3(volume_m3, newVolume_m3);
        volume_m3 = newVolume_m3;
        restoreFixedState();
        return pressure_kPa;
    }

    void setVolume_m3(T newVolume_m3) {
        volume_m3 = newVolume_m3;
        pressure_kPa = composition.getPressure_kPa(volume_m3);
        restoreFixedState();
    }

    void setSpark(bool spark) {
        isSpark = spark;
    }

    // Sprays liquid fuel into the mixture (see FuelComposition::addLiquidFuel). A fixed-state pipe would
    // discard it at once, so it rejects the fuel.
    void injectLiquidFuel(T fuelMass_kg, T fuelTemperature_Kelvin, unsigned int octaneRating) {
        if (fixedState) {
            throw std::logic_error("Fuel cannot be injected into a fixed-state pipe");
        }
        composition.addLiquidFuel(fuelMass_kg, fuelTemperature_Kelvin, octaneRating);
        pressure_kPa = composition.getPressure_kPa(volume_m3);
    }

private:
    friend class GasConnection<T>;

    void restoreFixedState() {
        if (!fixedState) {
            return;
        }
        auto restored = fixedComposition;
        restored.mass_kg = fixedComposition.mass_kg * volume_m3 / fixedVolume_m3;
        pressure_kPa = restored.getPressure_kPa(volume_m3);
        composition = restored;
    }

    double pipeTemperature_Kelvin = Constants::roomTemperature_Kelvin;  // double: slow relaxation is below float resolution
    T gasWallRate_per_s = T(10);
    T wallHeatCapacity_J_K = T(0);
    T externalHeatTransfer_W_K = T(0);
    T externalTemperature_Kelvin = T(Constants::roomTemperature_Kelvin);
    FuelComposition<T> composition;
    T volume_m3;
    T pressure_kPa;
    double totalFuelBurned_kg = 0;
    double externalHeat_J = 0;
    bool fixedState = false;
    bool isSpark = false;
    FuelComposition<T> fixedComposition;
    T fixedVolume_m3 = T(0);
};

} // namespace SimulatorSandbox

#include "gas/gas_connection.hpp"

namespace SimulatorSandbox {

template<class T>
GasConnection<T> PipeComponent<T>::connectGas(PipeComponent& other, T openingArea_m2,
                                              T dischargeCoefficient) {
    return GasConnection<T>(*this, other, openingArea_m2, dischargeCoefficient);
}

} // namespace SimulatorSandbox
