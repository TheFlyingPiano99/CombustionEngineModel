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
          volume_m3(initialVolume_m3) {
        if (!std::isfinite(pipeTemperature_Kelvin) || pipeTemperature_Kelvin <= T(0)) {
            throw std::invalid_argument("Pipe wall temperature must be positive and finite");
        }
        composition.getPressure_kPa(volume_m3);
    }

    T getTemperature_Kelvin() const { return composition.getTemperature_Kelvin(); }
    T getPressure_kPa() const { return composition.getPressure_kPa(volume_m3); }
    T getVolume_m3() const { return volume_m3; }
    FuelComposition<T> getComposition() const { return composition; }

    FuelComposition<T>& getGasVolume() { return composition; }
    const FuelComposition<T>& getGasVolume() const { return composition; }

    GasConnection<T> connectGas(PipeComponent& other, T openingArea_m2,
                                T dischargeCoefficient = T(0.7));

private:
    T pipeTemperature_Kelvin = T(Constants::roomTemperature_Kelvin);
    FuelComposition<T> composition;
    T volume_m3;

public:
    void evolveInVolume(T timeStep, bool spark = false) {
        evolveInVolume(timeStep, volume_m3, spark);
    }

    T evolveInVolume(T timeStep, T newVolume_m3, bool spark = false,
                    T heatTransferRate_per_s = T(10)) {
        const T work_J = composition.evolveInVolume(timeStep, pipeTemperature_Kelvin,
                                                    volume_m3, newVolume_m3, spark,
                                                    heatTransferRate_per_s);
        volume_m3 = newVolume_m3;
        return work_J;
    }
};

#include "gas_connection.hpp"

template<class T>
GasConnection<T> PipeComponent<T>::connectGas(PipeComponent& other, T openingArea_m2,
                                              T dischargeCoefficient) {
    return GasConnection<T>(*this, other, openingArea_m2, dischargeCoefficient);
}