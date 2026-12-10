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
    charge.volume_m3 = 0.0005f;
    CombustionEngine<float> engine(charge);
    printf("Initial Pressure (pipe 0, kPa): %f\n", engine.getExhaustPressure(0));

    unsigned int stepCount = 1000000;
    auto workThread = std::thread([&engine, stepCount]() {
        for (unsigned int ti = 0; ti < stepCount; ti++) {
            engine.evolveState(0.0001f, ti == 0);
        }
    });
    workThread.join();

    printf("Exhaust Temperature: %f\n", engine.getExhaustTemperature());
    printf("Exhaust Pressure (pipe 0): %f\n", engine.getExhaustPressure(0));
    printf("Exhaust Flow Rate (pipe 0): %f\n", engine.getExhaustFlowRate(0));

    return 0;
}
