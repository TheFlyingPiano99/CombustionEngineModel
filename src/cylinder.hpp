#pragma once

#include "fuel_composition.hpp"

class Cylinder {
public:
    explicit Cylinder(const FuelComposition<double>& initialComposition = {},
                      double wallTemperature_Kelvin = Constants::roomTemperature_Kelvin)
        : gasVolume(initialComposition), wallTemperature_Kelvin(wallTemperature_Kelvin) {}

private:
    FuelComposition<double> gasVolume;
    double wallTemperature_Kelvin;
};