#pragma once
#include <algorithm>
#include <cmath>

namespace SimulatorSandbox {

// Running inventory, never written back into the engine design. Integrate in double:
// a single gas-solver step can discharge much less than one float ULP of a full tank.
struct FluidInventory {
    double capacity_kg, remaining_kg;
    double pressure_Pa = 0, limit_Pa = 0; // gauge, at the vulnerable fitting
    double liquid_kg_s = 0, airborne_kg_s = 0;
    double liquidLost_kg = 0, airborneLost_kg = 0;

    explicit FluidInventory(double capacity = 1) : capacity_kg(capacity), remaining_kg(capacity) {}
    double level() const { return remaining_kg / capacity_kg; }
    double rate() const { return liquid_kg_s + airborne_kg_s; }
    // Air enters the pickup as the reservoir runs low.
    double pickup() const { return std::min(1.0, level() / 0.30); }

    void discharge(double dt, double pressure, double limit, double density, double area_m2,
                   double airborneShare, double available_kg_s) {
        pressure_Pa = pressure;
        limit_Pa = limit;
        liquid_kg_s = airborne_kg_s = 0;
        if (pressure <= limit || remaining_kg <= 0 || dt <= 0) return;
        // Effective area of a lifted seal/cap. Only excess head drives the escape.
        const double flow = 0.62 * area_m2 * std::sqrt(2 * density * (pressure - limit));
        const double lost = std::min(remaining_kg, dt * std::min(flow, available_kg_s));
        const double airborne = lost * std::clamp(airborneShare, 0.0, 1.0);
        remaining_kg -= lost;
        liquidLost_kg += lost - airborne;
        airborneLost_kg += airborne;
        liquid_kg_s = (lost - airborne) / dt;
        airborne_kg_s = airborne / dt;
    }

    void refill(double& temperature_K, double fresh_K, double specificHeat, double metalCapacity = 0) {
        const double added = capacity_kg - remaining_kg;
        temperature_K += (fresh_K - temperature_K) * added * specificHeat / (capacity_kg * specificHeat + metalCapacity);
        remaining_kg = capacity_kg;
        liquid_kg_s = airborne_kg_s = 0;
    }
};

} // namespace SimulatorSandbox
