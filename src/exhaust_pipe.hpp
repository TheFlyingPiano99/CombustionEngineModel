#pragma once
#include "gas_connection.hpp"
#include "constants.hpp"

/*
    Represents an exhaust pipe of a combustion engine.
    Provides methods to access temperature, pressure, flow rate, volume, and fuel composition.
*/
template<class T>
class ExhaustPipe {
public:
    explicit ExhaustPipe(const FuelComposition<T>& initialComposition = {},
                         T wallTemperature_Kelvin = T(Constants::roomTemperature_Kelvin))
        : pipeTemperature_Kelvin(wallTemperature_Kelvin), composition(initialComposition) {
        if (!std::isfinite(pipeTemperature_Kelvin) || pipeTemperature_Kelvin <= T(0)) {
            throw std::invalid_argument("Pipe wall temperature must be positive and finite");
        }
        composition.getPressure_kPa();
    }

    T getTemperature_Kelvin() const { return composition.getTemperature_Kelvin(); }
    T getPressure_kPa() const { return composition.getPressure_kPa(); }
    T getMassFlowRate_kg_s() const { return composition.massFlowRate_kg_s; }
    T getVolume_m3() const { return composition.volume_m3; }
    FuelComposition<T> getComposition() const { return composition; }

    FuelComposition<T>& getGasVolume() { return composition; }
    const FuelComposition<T>& getGasVolume() const { return composition; }

    GasConnection<T> connectGas(T openingArea_m2, T dischargeCoefficient = T(0.7)) {
        return GasConnection<T>(composition, openingArea_m2, dischargeCoefficient);
    }

private:
    T pipeTemperature_Kelvin = T(Constants::roomTemperature_Kelvin);
    FuelComposition<T> composition;

public:
    void evolveInVolume(T timeStep, bool spark = false) {
        auto next = composition;
        next.evolveInVolume(timeStep, pipeTemperature_Kelvin, next.volume_m3, spark);
        composition = next;
    }
};