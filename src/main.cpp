#include <cstdio>
#include <exception>
#include <numbers>
#include "combustion_engine.hpp"

int main() {
    auto engine = createTwoStrokeEngine<double>();
    const double dt = 1e-5;
    const int steps = 100'000'000;
    std::printf("%8s %10s %12s %12s %12s %12s\n",
                "t [s]", "RPM", "p_cyl [kPa]", "T_cyl [K]", "p_case[kPa]", "T_exh [K]");
    try {
        for (int i = 0; i <= steps; ++i) {
            if (i % 2'500 == 0) {
                auto& cylinder = engine.getPipeComponent(TwoStrokePipe::cylinder);
                std::printf("%8.4f %10.1f %12.2f %12.1f %12.2f %12.1f\n", i * dt,
                            engine.getCranckshaftRPM(),
                            cylinder.getPressure_kPa(), cylinder.getTemperature_Kelvin(),
                            engine.getPipeComponent(TwoStrokePipe::crankcase).getPressure_kPa(),
                            engine.getPipeComponent(TwoStrokePipe::exhaust).getTemperature_Kelvin());
            }
            engine.evolveState(dt);
        }
    } catch (const std::exception& error) {
        std::printf("Simulation stopped: %s\n", error.what());
        return 1;
    }
    return 0;
}
