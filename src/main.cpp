#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <deque>
#include <exception>
#include <filesystem>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>
#include "combustion_engine.hpp"
#include "CFD_simulation.hpp"
#include "engine_audio_synthesis.hpp"
#include "gui.hpp"
#include "test_stand.hpp"
#ifdef ENGINE_VULKAN_VIEW
#include "vulkan_engine_view.hpp"
#endif


namespace {
    constexpr double audioSamplePeriod_s = 1e-5;
    constexpr std::size_t oscilloscopeSamples = 5000;      // 50 ms of exhaust pressure
    constexpr double flowAveragingTime_s = 0.25;
    constexpr float displaySmoothingTime_s = 0.3f;         // damping of the pulsating pressure/temperature readouts
    constexpr float initialVolume = 0.8f;                  // volume lever position
    constexpr float minimumGearRatio = 0.5f;               // propeller overdrive limit
    constexpr float maximumGearRatio = 4.0f;               // propeller reduction limit

    using Engine = CombustionEngine<float>;

    // The throttle starts cracked open, as for a real start; mixture is about stoichiometric.
    // The propeller's blade element model takes its inflow from the CFD airflow and drives it in turn.
    Engine createEngine(CFD_simulation& airflow) {
        auto engine = createV8AircraftEngine<float>({.throttle = 0.1f});
        engine.setPropellerAirflowCoupling(airflow.getCoupling());
        // Both banks' exhaust stubs are heard together
        engine.startPressureRecording({V8Pipe::exhaustBankA, V8Pipe::exhaustBankB}, audioSamplePeriod_s);
        return engine;
    }

    /*
        Turns the exhaust pressure recorded by the engine's work thread into sound on its own thread: playback
        blocks while the device queue is full, which must not stall the GUI. It keeps the latest samples for
        the oscilloscope. Stop it before the engine it reads is replaced or destroyed.
    */
    class ExhaustAudioPump {
    public:
        ~ExhaustAudioPump() { stop(); }

        bool isPlaybackAvailable() const { return audio.isPlaybackAvailable(); }

        // Thread-safe; takes effect smoothly while the pump is playing.
        void setVolume(float amplitude) { audio.setVolume(amplitude); }

        void setTipVortexSoundEnabled(bool enabled) { audio.setTipVortexSoundEnabled(enabled); }
        bool isTipVortexSoundEnabled() const { return audio.isTipVortexSoundEnabled(); }
        void setPropwashSoundEnabled(bool enabled) { audio.setPropwashSoundEnabled(enabled); }
        bool isPropwashSoundEnabled() const { return audio.isPropwashSoundEnabled(); }

        void start(Engine& engine) {
            stop();
            stopRequested = false;
            thread = std::thread([this, &engine] { run(engine); });
        }

        void stop() {
            stopRequested = true;
            if (thread.joinable()) {
                thread.join();
            }
            const std::scoped_lock lock(mutex);
            recentSamples.clear();
        }

        std::vector<float> getRecentSamples() const {
            const std::scoped_lock lock(mutex);
            return {recentSamples.begin(), recentSamples.end()};
        }

        std::string getError() const {
            const std::scoped_lock lock(mutex);
            return error;
        }

    private:
        void run(Engine& engine) {
            std::vector<float> samples;
            try {
                while (!stopRequested) {
                    samples.clear();
                    if (engine.takeRecordedPressureSamples(samples) == 0) {
                        std::this_thread::sleep_for(std::chrono::milliseconds(5));
                        continue;
                    }
                    {
                        const std::scoped_lock lock(mutex);
                        recentSamples.insert(recentSamples.end(), samples.begin(), samples.end());
                        while (recentSamples.size() > oscilloscopeSamples) {
                            recentSamples.pop_front();
                        }
                    }
                    // The propeller sound follows the propeller's speed and the power it turns into slipstream.
                    audio.setPropellerOperatingPoint(engine.getDriveshaftRPM(), engine.getDriveshaftLoadPower_W());
                    // The exhaust pipes resonate at the speed of sound in the gas they hold.
                    audio.setExhaustGasTemperature(
                        (engine.getPipeComponentState(V8Pipe::exhaustBankA).getTemperature_Kelvin()
                         + engine.getPipeComponentState(V8Pipe::exhaustBankB).getTemperature_Kelvin()) / 2);
                    audio.synthesizeAudio(samples, audioSamplePeriod_s);
                }
            } catch (const std::exception& exception) {
                const std::scoped_lock lock(mutex);
                error = std::string("Audio stopped: ") + exception.what();
            }
        }

        EngineAudioSynthesis audio;
        std::thread thread;
        std::atomic<bool> stopRequested{false};
        mutable std::mutex mutex;
        std::deque<float> recentSamples;
        std::string error;
    };

    // Exponential smoothing over real (frame) time.
    float smooth(float previous, float value, float frameTime_s) {
        if (!std::isfinite(previous)) {
            return value;
        }
        return previous + (value - previous) * std::min(1.0f, frameTime_s / displaySmoothingTime_s);
    }

    // Stops the work thread; a simulation error it reports is returned as a message.
    std::string stopEngine(Engine& engine) {
        try {
            engine.stopWorkThread();
        } catch (const std::exception& error) {
            return std::string("Simulation stopped: ") + error.what() + "  -  press R to reset";
        }
        return {};
    }

    void applyControls(Engine& engine, const EngineControlInput& input, bool& starterEngaged) {
        if (input.throttlePosition) {
            engine.setThrottle(*input.throttlePosition);
        } else if (input.throttleChange != 0) {
            engine.setThrottle(std::clamp(engine.getThrottle() + input.throttleChange, 0.0f, 1.0f));
        }
        if (input.mixturePosition) {
            engine.setMixture(*input.mixturePosition);
        } else if (input.mixtureChange != 0) {
            engine.setMixture(std::clamp(engine.getMixture() + input.mixtureChange, 0.0f, 1.0f));
        }
        // The electric starter cranks the crankshaft while its key is held; it cannot spin it past cranking speed
        if (input.starterHeld != starterEngaged) {
            starterEngaged = input.starterHeld;
            engine.setStarterEngaged(starterEngaged);
        }
        const std::size_t magnetoCount = engine.getMagnetoCount();
        if (input.toggleAllMagnetos) {
            bool anyEnabled = false;
            for (std::size_t magneto = 0; magneto < magnetoCount; ++magneto) {
                anyEnabled = anyEnabled || engine.getMagnetoEnabled(magneto);
            }
            for (std::size_t magneto = 0; magneto < magnetoCount; ++magneto) {
                engine.setMagnetoEnabled(magneto, !anyEnabled);
            }
        }
        for (const auto magneto : input.toggledMagnetos) {
            engine.setMagnetoEnabled(magneto, !engine.getMagnetoEnabled(magneto));
        }
        if (input.toggleClutch) {
            engine.setClutchEngaged(!engine.isClutchEngaged());
        }
        // Shifting while the clutch is engaged re-locks the shafts at the new ratio, conserving angular momentum.
        if (input.gearRatioChange != 0) {
            const float ratio = std::round((engine.getTransmissionGearRatio() + input.gearRatioChange) * 100) / 100;
            engine.setTransmissionGearRatio(std::clamp(ratio, minimumGearRatio, maximumGearRatio));
        }
    }

    // Volume lever, mute switch and the propeller sound switches. The lever is mapped to amplitude squared, which
    // sounds about evenly spaced.
    void applyVolume(ExhaustAudioPump& audio, const EngineControlInput& input, float& volume, bool& muted) {
        const float previous = volume;
        if (input.volumePosition) {
            volume = *input.volumePosition;
        }
        volume = std::clamp(volume + input.volumeChange, 0.0f, 1.0f);
        muted = input.toggleMute ? !muted : muted && volume <= previous;   // turning the volume up unmutes
        audio.setVolume(muted ? 0.0f : volume * volume);
        if (input.toggleTipVortexSound) {
            audio.setTipVortexSoundEnabled(!audio.isTipVortexSoundEnabled());
        }
        if (input.togglePropwashSound) {
            audio.setPropwashSoundEnabled(!audio.isPropwashSoundEnabled());
        }
    }
}

namespace {
// The command line picks the engineer: "--avatar file.vrm" or just a .vrm path (so a model dropped onto the
// executable is used), and "--cloth-skirt" / "--no-cloth-skirt" to override whether she wears the simulated skirt.
struct AvatarOptions {
    std::filesystem::path avatar;
    std::optional<bool> clothSkirt;
};

AvatarOptions parseAvatarOptions(int argc, char** argv) {
    AvatarOptions options;
    for (int i = 1; i < argc; ++i) {
        const std::string argument = argv[i];
        if (argument == "--avatar" && i + 1 < argc) {
            options.avatar = std::filesystem::u8path(argv[++i]);
        } else if (argument == "--cloth-skirt") {
            options.clothSkirt = true;
        } else if (argument == "--no-cloth-skirt") {
            options.clothSkirt = false;
        } else if (!argument.starts_with("--")) {
            options.avatar = std::filesystem::u8path(argument);
        } else {
            std::fprintf(stderr, "Unknown option %s (use --avatar <file.vrm>, --cloth-skirt, --no-cloth-skirt)\n",
                         argument.c_str());
        }
    }
    return options;
}
}  // namespace

int main(int argc, char** argv) {
    try {
        [[maybe_unused]] const auto avatarOptions = parseAvatarOptions(argc, argv);
        // The airflow runs on its own thread, following the engine's simulated time; a reset engine restarts
        // it from still air.
        const float propellerDiameter_m = V8AircraftEngineParameters<float>{}.propeller.diameter_m;
        CFD_simulation airflow(test_stand::airflowSettings(propellerDiameter_m,
                                                           test_stand::makeEngineer(propellerDiameter_m)));
        auto engine = createEngine(airflow);
        airflow.start();
        GUI gui;
        ExhaustAudioPump audio;
        std::string status = audio.isPlaybackAvailable() ? "" : "No audio output device available, running silently";
#ifdef ENGINE_VULKAN_VIEW
        std::unique_ptr<VulkanEngineView> engineView;
        const auto reportViewError = [&](const std::exception& error) {
            status = std::string("Vulkan view: ") + error.what();
            std::fprintf(stderr, "%s\n", status.c_str());
        };
        try {
            engineView = std::make_unique<VulkanEngineView>(avatarOptions.avatar, avatarOptions.clothSkirt);
        } catch (const std::exception& error) {
            reportViewError(error);
        }
#endif

        // The engine is fully assembled: from here on it runs in real time on its own work thread.
        engine.startWorkThread();
        audio.start(engine);
        bool paused = false;
        bool failed = false;
        bool starterEngaged = false;
        float volume = initialVolume;
        bool muted = false;
        audio.setVolume(volume * volume);
        double flowStartTime_s = 0;
        double flowStartMass_kg = 0;
        double flowStartFuel_kg = 0;
        float carburettorFlow_kg_s = 0;
        float fuelFlow_kg_s = 0;
        EngineDashboardData data;
        data.exhaustPressureSamplePeriod_s = audioSamplePeriod_s;
        data.manifoldPressure_kPa = data.exhaustTemperature_K = std::numeric_limits<float>::quiet_NaN();
        auto previousFrame = std::chrono::steady_clock::now();

        while (gui.isOpen()) {
            const auto now = std::chrono::steady_clock::now();
            const float frameTime_s = std::chrono::duration<float>(now - previousFrame).count();
            previousFrame = now;
            const auto input = gui.readInput(engine.getMagnetoCount());

            if (input.reset) {
                audio.stop();
                stopEngine(engine);
                engine = createEngine(airflow);
                engine.startWorkThread();
                audio.start(engine);
                paused = failed = starterEngaged = false;
                flowStartTime_s = flowStartMass_kg = flowStartFuel_kg = 0;
                carburettorFlow_kg_s = fuelFlow_kg_s = 0;
                data.manifoldPressure_kPa = data.exhaustTemperature_K = std::numeric_limits<float>::quiet_NaN();
                status = "Engine reset";
            }
            if (input.togglePause && !failed) {
                if (paused) {
                    engine.startWorkThread();
                } else {
                    status = stopEngine(engine);
                    failed = !status.empty();
                }
                paused = !paused && !failed;
            }
            try {
                applyControls(engine, input, starterEngaged);
            } catch (const std::exception& error) {
                status = error.what();
            }
            applyVolume(audio, input, volume, muted);
            if (!paused && !failed && !engine.isWorkThreadRunning()) {
                status = stopEngine(engine);
                failed = true;
            }
            if (const auto audioError = audio.getError(); !audioError.empty()) {
                status = audioError;
            }

            // Readings: consistent snapshots of the pipes, flows averaged over whole intake pulses
            data.simulatedTime_s = engine.getSimulatedTime_s();
            data.skippedRealTime_s = engine.getSkippedRealTime_s();
            data.crankshaftRPM = engine.getCranckshaftRPM();
            data.engineBlockPose = engine.getEngineBlockPose();
            data.propellerRPM = engine.getDriveshaftRPM();
            data.power_kW = engine.getDriveshaftLoadPower_W() / 1000;
            // Air through the carburettor throat and fuel metered by the main jet, averaged over the same window
            const double carburettorMass_kg = engine.getPipeConnectionTransferredMass_kg(V8Connection::throttle);
            const double fuelConsumed_kg = engine.getTotalFuelConsumed_kg();
            if (data.simulatedTime_s - flowStartTime_s >= flowAveragingTime_s) {
                const double interval_s = data.simulatedTime_s - flowStartTime_s;
                carburettorFlow_kg_s = float((carburettorMass_kg - flowStartMass_kg) / interval_s);
                fuelFlow_kg_s = float((fuelConsumed_kg - flowStartFuel_kg) / interval_s);
                flowStartTime_s = data.simulatedTime_s;
                flowStartMass_kg = carburettorMass_kg;
                flowStartFuel_kg = fuelConsumed_kg;
            }
            data.fuelFlow_kg_h = std::max(0.0f, fuelFlow_kg_s) * 3600;
            if (fuelFlow_kg_s > 1e-6f && carburettorFlow_kg_s > 0) {
                data.airFuelRatio = carburettorFlow_kg_s / fuelFlow_kg_s;
            } else {
                // Engine stopped or no flow measured yet: the carburettor's metered ratio
                const float fuelFraction = engine.getMixtureFuelMassFraction();
                data.airFuelRatio = fuelFraction > 0 ? (1 - fuelFraction) / fuelFraction : 0;
            }
            data.fuelReserve_kg = engine.getFuelTank_kg() + engine.getFloatBowlFuel_kg();
            data.fuelCapacity_kg = engine.getFuelTankCapacity_kg();
            const float frameDamping_s = paused ? 0.0f : frameTime_s;
            data.manifoldPressure_kPa = smooth(data.manifoldPressure_kPa,
                                               engine.getPipeComponentState(V8Pipe::intake).getPressure_kPa(),
                                               frameDamping_s);
            const float exhaustTemperature_K =
                (engine.getPipeComponentState(V8Pipe::exhaustBankA).getTemperature_Kelvin()
                 + engine.getPipeComponentState(V8Pipe::exhaustBankB).getTemperature_Kelvin()) / 2;
            data.exhaustTemperature_K = smooth(data.exhaustTemperature_K, exhaustTemperature_K, frameDamping_s);
            float headTemperature_K = 0;
            for (std::size_t cylinder = 0; cylinder < V8Pipe::cylinderCount; ++cylinder) {
                headTemperature_K += engine.getPipeComponentState(V8Pipe::cylinder(cylinder)).getWallTemperature_Kelvin();
            }
            data.cylinderHeadTemperature_K = headTemperature_K / V8Pipe::cylinderCount;
            if (const auto oil = engine.getLubricationState()) {
                data.oilTemperature_K = oil->oilTemperature_K;
                data.oilPressure_kPa = oil->oilPressure_kPa;
            }
            if (const auto coolant = engine.getCoolantState()) {
                data.coolantTemperature_K = coolant->temperature_K;
            }
            data.throttle = engine.getThrottle();
            data.mixture = engine.getMixture();
            data.volume = volume;
            data.muted = muted;
            data.tipVortexSound = audio.isTipVortexSoundEnabled();
            data.propwashSound = audio.isPropwashSoundEnabled();
            data.audioAvailable = audio.isPlaybackAvailable();
            data.starterEngaged = starterEngaged;
            data.clutchEngaged = engine.isClutchEngaged();
            data.gearRatio = engine.getTransmissionGearRatio();
            data.paused = paused;
            data.magnetosEnabled.resize(engine.getMagnetoCount());
            for (std::size_t magneto = 0; magneto < data.magnetosEnabled.size(); ++magneto) {
                data.magnetosEnabled[magneto] = engine.getMagnetoEnabled(magneto);
            }
            data.exhaustPressureWave_kPa = audio.getRecentSamples();
            data.status = status;
            gui.draw(data);
#ifdef ENGINE_VULKAN_VIEW
            if (engineView && !engineView->isOpen()) {
                engineView.reset();
            }
            if (engineView) {
                try {
                    engineView->draw(engine.getEngineSceneState(
                        {V8Pipe::exhaustBankA, V8Pipe::exhaustBankB},
                        {V8Connection::tailpipeBankA, V8Connection::tailpipeBankB}), &airflow);
                } catch (const std::exception& error) {
                    reportViewError(error);
                    engineView.reset();
                }
            }
#endif
        }

        audio.stop();
        airflow.stop();
        if (const auto error = stopEngine(engine); !error.empty() && !failed) {
            std::printf("%s\n", error.c_str());
            return 1;
        }
    } catch (const std::exception& error) {
        std::printf("Error: %s\n", error.what());
        return 1;
    }
    return 0;
}
