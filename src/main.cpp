#include <cstdio>
#include <exception>
#include <string>
#include <vector>
#include "combustion_engine.hpp"
#include "engine_audio_synthesis.hpp"


int main() {
    auto engine = createTwoStrokeEngine<double>();
    const double dt = 1e-5;
    const int steps = 100'000'000;

    // Exhaust pressure is collected every step and turned into sound every 10 ms of simulated time.
    EngineAudioSynthesis audio;
    const std::size_t audioChunkSteps = 1'000;
    std::vector<float> exhaustPressureBuffer;
    exhaustPressureBuffer.reserve(audioChunkSteps);
    if (!audio.isPlaybackAvailable()) {
        std::printf("No audio output device available, running silently\n");
    }
    std::string message("");
    std::printf("%8s %10s %10s %12s %12s %12s %12s %12s %12s\n",
                "t [s]", "RPM", "shaft RPM", "p_cyl [kPa]", "T_cyl [K]", "p_case[kPa]", "T_exh [K]",
                "T_cylwall[K]", "T_exhwall[K]");
    try {
        for (int i = 0; i <= steps; ++i) {
            message = "";

            // Apply a small torque to the crankshaft to start the engine
            if (i > 20'000 && i < 50'000) {
                engine.applyCrankShaftTorque_Nm(5.0); // Apply a small torque to start the engine
                message = "Applying starting torque";
            }

            // Engage the clutch once the engine runs on its own
            if (i == 60'000) {
                engine.setClutchEngaged(true);
                message = "Clutch engaged";
            }
            
            if (i % 100000 == 0) {   // Shift Gears
                engine.setTransmissionGearRatio(engine.getTransmissionGearRatio() * 0.9);
                message = "Gear shifted";
            }
            

            // Disable the magneto after 50,000 steps
            if (i == 10'000'000) {
                engine.setMagnetoEnabled(0, false);
                message = "Magneto disabled";
            }

            // Print engine state every 2,500 steps
            if (i % 2'500 == 0) {
                auto& cylinder = engine.getPipeComponent(TwoStrokePipe::cylinder);
                auto& exhaust = engine.getPipeComponent(TwoStrokePipe::exhaust);
                std::printf("%8.4f %10.1f %10.1f %12.2f %12.1f %12.2f %12.1f %12.1f %12.1f %s\n", i * dt,
                            engine.getCranckshaftRPM(), engine.getDriveshaftRPM(),
                            cylinder.getPressure_kPa(), cylinder.getTemperature_Kelvin(),
                            engine.getPipeComponent(TwoStrokePipe::crankcase).getPressure_kPa(),
                            exhaust.getTemperature_Kelvin(), cylinder.getWallTemperature_Kelvin(),
                            exhaust.getWallTemperature_Kelvin(), message.c_str());
            }
            engine.evolveState(dt);

            exhaustPressureBuffer.push_back(
                static_cast<float>(engine.getExhaustPressure(static_cast<int>(TwoStrokePipe::exhaust))));
            if (exhaustPressureBuffer.size() == audioChunkSteps) {
                audio.synthesizeAudio(exhaustPressureBuffer, dt);
                exhaustPressureBuffer.clear();
            }
        }
    } catch (const std::exception& error) {
        std::printf("Simulation stopped: %s\n", error.what());
        return 1;
    }
    return 0;
}
