#pragma once
#include "gas/pipe_component.hpp"
#include "common/constants.hpp"

namespace SimulatorSandbox {

class PipeFactory {
public:
    // Pressure of the environment air used by every factory pipe, so that a freshly built engine is at rest.
    template<typename T>
    static T ambientPressure_kPa() {
        return FuelComposition<T>::createEnvironmentAir(T(Constants::roomTemperature_Kelvin), T(1)).getPressure_kPa(T(1));
    }

    // Carburetted fuel-air premix; its mass follows from the ideal-gas law at the requested state.
    template<typename T>
    static FuelComposition<T> createPremixedCharge(T kelvin, T volume_m3, T pressure_kPa,
                                                   T fuelMassFraction = T(0.06), unsigned int octaneRating = 95) {
        auto charge = FuelComposition<T>::createEnvironmentAir(kelvin, volume_m3);
        charge.octaneRating = octaneRating;
        charge.gasFuelFraction = fuelMassFraction;
        charge.oxygenFraction = T(0.23) * (T(1) - fuelMassFraction);
        charge.inertGasFraction = T(0.77) * (T(1) - fuelMassFraction);
        charge.mass_kg = T(1);
        charge.mass_kg = pressure_kPa / charge.getPressure_kPa(volume_m3);
        return charge;
    }

    template<typename T>
    static PipeComponent<T> createRoom() {
        return PipeComponent<T>(
            FuelComposition<T>::createEnvironmentAir(
                Constants::roomTemperature_Kelvin,
                Constants::roomVolume_m3
            ),
            Constants::roomTemperature_Kelvin,
            Constants::roomVolume_m3
        );
    }

    template<typename T>
    static PipeComponent<T> createExhaustPipe(T volume_m3) {
        return PipeComponent<T>(
            FuelComposition<T>::createEnvironmentAir(
                Constants::roomTemperature_Kelvin,
                volume_m3
            ),
            Constants::roomTemperature_Kelvin,
            volume_m3
        );
    }

    // Combustion chamber or crankcase filled with fresh charge at ambient pressure.
    template<typename T>
    static PipeComponent<T> createCylinder(T volume_m3,
                                           T wallTemperature_Kelvin = T(Constants::engineInitialTemperature_Kelvin)) {
        return PipeComponent<T>(
            createPremixedCharge(T(Constants::engineInitialTemperature_Kelvin), volume_m3, ambientPressure_kPa<T>()),
            wallTemperature_Kelvin,
            volume_m3
        );
    }

    // Carburettor that always holds fresh fuel-air premix at ambient pressure, as if fed from an endless supply.
    template<typename T>
    static PipeComponent<T> createFuelInjector(T volume_m3 = T(0.001)) {
        PipeComponent<T> injector(
            createPremixedCharge(T(Constants::roomTemperature_Kelvin), volume_m3, ambientPressure_kPa<T>()),
            Constants::roomTemperature_Kelvin,
            volume_m3
        );
        injector.setFixedState(true);
        return injector;
    }

    // Air intake (scoop and air filter) that always holds fresh ambient air, e.g. upstream of a carburettor.
    template<typename T>
    static PipeComponent<T> createAirInlet(T volume_m3 = T(0.001)) {
        PipeComponent<T> inlet(
            FuelComposition<T>::createEnvironmentAir(T(Constants::roomTemperature_Kelvin), volume_m3),
            Constants::roomTemperature_Kelvin,
            volume_m3
        );
        inlet.setFixedState(true);
        return inlet;
    }

};

} // namespace SimulatorSandbox
