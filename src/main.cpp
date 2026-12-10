#include <iostream>
#include "combustion_engine.hpp"
#include <thread>


int main() {
    std::cout << "Hello, Combustion Engine Model!" << std::endl;

    FuelComposition<float> charge;
    charge.octaneRating = 95;
    charge.gasFuelFraction = 0.05f;
    charge.oxygenFraction = 0.22f;
    charge.inertGasFraction = 0.73f;
    charge.mass_kg = 0.0005f;
    CombustionEngine<float> engine(charge, Constants::roomTemperature_Kelvin, 0.0005f);
    printf("Initial Pressure (pipe 0, kPa): %f\n", engine.getExhaustPressure(0));

    unsigned int stepCount = 1'000'000;
    auto workThread = std::thread([&engine, stepCount]() {
        for (unsigned int ti = 0; ti < stepCount; ti++) {
            engine.evolveState(0.0001f, ti == 0);
        }
    });
    workThread.join();

    printf("Exhaust Temperature: %f K\n", engine.getExhaustTemperature());
    printf("Exhaust Pressure (pipe 0): %f kPa\n", engine.getExhaustPressure(0));
    printf("Exhaust Flow Rate (pipe 0): %f kg/s\n", engine.getExhaustFlowRate(0));

    return 0;
}
