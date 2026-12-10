#pragma once
#include "fuel_composition.hpp"
#include "constants.hpp"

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

    // Advances the gas at the current, unchanged volume and returns the new pressure.
    T evolve(T timeStep, T heatTransferRate_per_s = T(10)) {
        if (fixedState) {
            restoreFixedState();
            return pressure_kPa;
        }
        pressure_kPa = composition.evolve(timeStep, pipeTemperature_Kelvin, volume_m3, isSpark,
                                          heatTransferRate_per_s);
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

    T pipeTemperature_Kelvin = T(Constants::roomTemperature_Kelvin);
    FuelComposition<T> composition;
    T volume_m3;
    T pressure_kPa;
    bool fixedState = false;
    bool isSpark = false;
    FuelComposition<T> fixedComposition;
    T fixedVolume_m3 = T(0);
};

#include "gas_connection.hpp"

template<class T>
GasConnection<T> PipeComponent<T>::connectGas(PipeComponent& other, T openingArea_m2,
                                              T dischargeCoefficient) {
    return GasConnection<T>(*this, other, openingArea_m2, dischargeCoefficient);
}