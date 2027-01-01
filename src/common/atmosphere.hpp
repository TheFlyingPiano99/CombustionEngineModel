#pragma once
#include <cmath>
#include <algorithm>

namespace SimulatorSandbox {

// Dry air, standard troposphere below 11 km. Pressure and temperature can
// also be varied independently (pressure altitude is not density altitude).
struct Atmosphere {
    float pressure_kPa = 101.325f, temperature_C = 15;
    bool operator==(const Atmosphere&) const = default;
    float kelvin() const { return temperature_C + 273.15f; }
    float density() const { return pressure_kPa * 1000 / (287.05f * kelvin()); }
    float soundSpeed() const { return std::sqrt(1.4f * 287.05f * kelvin()); }
    static Atmosphere altitude(float metres) {
        const float k = 288.15f - .0065f * std::clamp(metres, -500.f, 10000.f);
        return {101.325f * std::pow(k / 288.15f, 5.25588f), k - 273.15f};
    }
    float pressureAltitude() const {
        return 288.15f / .0065f * (1 - std::pow(pressure_kPa / 101.325f, 1 / 5.25588f));
    }
};

} // namespace SimulatorSandbox
