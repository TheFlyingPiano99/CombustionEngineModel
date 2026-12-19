#include <algorithm>
#include <array>
#include <atomic>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <deque>
#include <exception>
#include <filesystem>
#include <format>
#include <limits>
#include <memory>
#include <mutex>
#include <numbers>
#include <optional>
#include <string>
#include <thread>
#include <vector>
#include "combustion_engine.hpp"
#include "CFD_simulation.hpp"
#include "engine_audio_synthesis.hpp"
#include "engine_editor_panel.hpp"
#include "gui.hpp"
#include "test_stand.hpp"
#ifdef ENGINE_VULKAN_VIEW
#include "vulkan_engine_view.hpp"
#include "workshop_radio.hpp"
#endif


namespace {
    /*
        Audio sample rates (Hz), highest first: the engine records the exhaust pressure at this rate and its work
        thread steps one sample period. A lower rate costs less CPU per simulated second, so a busy machine keeps
        up with real time and the exhaust sound does not run dry; the sound gets duller (the synthesizer's
        anti-alias filter follows the rate) and the shortest pressure pulses are resolved less sharply.
    */
    constexpr std::array<double, 9> audioSampleRates_Hz{100000, 200000.0 / 3, 50000, 100000.0 / 3, 25000,
                                                        20000,  16000,          12500, 10000};
    constexpr std::size_t defaultAudioSampleRate = 4;     // 25 kHz: a 40 us step, light enough for a busy CPU
    // The work thread steps one sample period, stretched up to 30 us when the machine cannot keep up in real
    // time (the V12 on a busy CPU); a simulation slower than real time would starve the exhaust sound.
    constexpr float workMaxStretchedStep_s = 3e-5f;
    constexpr float workCatchUp_s = 0.02f;
    constexpr double oscilloscopeTime_s = 0.05;            // 50 ms of exhaust pressure
    constexpr double flowAveragingTime_s = 0.25;
    constexpr float displaySmoothingTime_s = 0.3f;         // damping of the pulsating pressure/temperature readouts
    constexpr float overspeedAveragingTime_s = 0.25f;       // of simulated time
    constexpr float initialVolume = 0.8f;                  // volume lever position
    constexpr float minimumGearRatio = 0.5f;               // propeller overdrive limit
    constexpr float maximumGearRatio = 4.0f;               // propeller reduction limit

    using Engine = CombustionEngine<float>;

    /*
        One of the engines on the test stand: how to build it and which of its pipes and connections the dashboard,
        the exhaust sound and the 3D view read.
    */
    struct EngineProfile {
        const char* name;
        EngineSceneModel model;
        float propellerDiameter_m;
        Engine (*create)(const engine_editor::Design<float>&);   // built to a design (see design)
        engine_editor::Design<float> (*design)();                // the factory's design
        std::array<std::size_t, 2> exhaustPipes;      // the two-stroke lists its single exhaust twice
        std::array<std::size_t, 2> tailpipes;
        std::size_t intake;
        std::size_t throttle;                         // carburettor throat connection
        std::size_t firstCylinder;
        std::size_t cylinderCount;
        EngineGaugeRanges ranges;
    };

    // The throttle starts cracked open, as for a real start; mixture is about stoichiometric.
    const std::array<EngineProfile, 3> engineProfiles{{
        {"V8 AIRCRAFT ENGINE", EngineSceneModel::v8, V8AircraftEngineParameters<float>{}.propeller.diameter_m,
         [](const engine_editor::Design<float>& design) {
             V8AircraftEngineParameters<float> parameters{.throttle = 0.1f};
             engine_editor::applyDesign(parameters, design);
             return createV8AircraftEngine<float>(parameters);
         },
         [] { return engine_editor::designOf(V8AircraftEngineParameters<float>{}); },
         {V8Pipe::exhaustBankA, V8Pipe::exhaustBankB}, {V8Connection::tailpipeBankA, V8Connection::tailpipeBankB},
         V8Pipe::intake, V8Connection::throttle, V8Pipe::cylinder(0), V8Pipe::cylinderCount, {}},
        {"V12 AIRCRAFT ENGINE", EngineSceneModel::v12, V12AircraftEngineParameters<float>{}.propeller.diameter_m,
         [](const engine_editor::Design<float>& design) {
             V12AircraftEngineParameters<float> parameters;
             parameters.throttle = 0.1f;
             engine_editor::applyDesign(parameters, design);
             return createV12AircraftEngine<float>(parameters);
         },
         [] { return engine_editor::designOf(V12AircraftEngineParameters<float>{}); },
         {V12Pipe::exhaustBankA, V12Pipe::exhaustBankB}, {V12Connection::tailpipeBankA, V12Connection::tailpipeBankB},
         V12Pipe::intake, V12Connection::throttle, V12Pipe::cylinder(0), V12Pipe::cylinderCount,
         {.tachometerMaximum_rpm = 4500, .tachometerStep_rpm = 500, .tachometerGreenFrom_rpm = 1800,
          .tachometerGreenTo_rpm = 3600, .tachometerRedFrom_rpm = 4000,
          .overspeedWarning_rpm = 4300, .powerMaximum_kW = 1000, .powerStep_kW = 200,
          .fuelFlowMaximum_kg_h = 250, .fuelFlowStep_kg_h = 50}},
        {"50 CC TWO-STROKE", EngineSceneModel::singleTwoStroke,
         twoStrokePropellerEngineParameters<float>().propeller->diameter_m,
         [](const engine_editor::Design<float>& design) {
             auto parameters = twoStrokePropellerEngineParameters<float>();
             parameters.throttle = 0.1f;
             engine_editor::applyDesign(parameters, design);
             return createTwoStrokeEngine<float>(parameters);
         },
         [] { return engine_editor::designOf(twoStrokePropellerEngineParameters<float>()); },
         {TwoStrokePipe::exhaust, TwoStrokePipe::exhaust}, {TwoStrokeConnection::tailpipe, TwoStrokeConnection::tailpipe},
         TwoStrokePipe::intake, TwoStrokeConnection::throttle, TwoStrokePipe::cylinder, 1,
         {.tachometerMaximum_rpm = 8000, .tachometerStep_rpm = 1000, .tachometerGreenFrom_rpm = 3000,
          .tachometerGreenTo_rpm = 6500, .tachometerRedFrom_rpm = 7000,
          .overspeedWarning_rpm = 7600, .powerMaximum_kW = 2, .powerStep_kW = 0.5f,
          .fuelFlowMaximum_kg_h = 2, .fuelFlowStep_kg_h = 0.5f}},
    }};

    // The propeller's blade element model takes its inflow from the CFD airflow and drives it in turn.
    // Records the exhaust pressure for the sound: both banks' exhaust stubs are heard together.
    void startExhaustRecording(Engine& engine, const EngineProfile& profile, double samplePeriod_s) {
        std::vector<std::size_t> exhaust{profile.exhaustPipes[0]};
        if (profile.exhaustPipes[1] != profile.exhaustPipes[0]) {
            exhaust.push_back(profile.exhaustPipes[1]);
        }
        engine.startExhaustRecording(exhaust, {profile.tailpipes[0], profile.tailpipes[1]}, samplePeriod_s);
    }

    /*
        The engine built to the editor's design with its layout changes, recording its exhaust for the sound.
        createAirflow couples its propeller to the air. Changes that no longer fit are dropped and reported.
    */
    Engine createEngine(const EngineProfile& profile, engine_editor::Panel& editor, double samplePeriod_s,
                        std::string* status = nullptr) {
        auto [engine, dropped] = editor.build<Engine>(profile.create);
        if (dropped > 0 && status) {
            *status = std::format("{} layout change(s) no longer fit and were dropped", dropped);
        }
        engine.switchOffElectricalSystems();
        startExhaustRecording(engine, profile, samplePeriod_s);
        return std::move(engine);
    }

    // Runs the engine in real time, stepping one audio sample period (stretched while the CPU is too busy).
    void startEngine(Engine& engine, double samplePeriod_s) {
        const float step_s = float(samplePeriod_s);
        engine.startWorkThread(step_s, workCatchUp_s, std::max(1.0f, workMaxStretchedStep_s / step_s));
    }

    /*
        The test stand's air for an engine: its propeller, its stand, the engineer standing beside it and the
        engine's own shell and radiators. Couples the engine's propeller to it.
    */
    std::unique_ptr<CFD_simulation> createAirflow(const EngineProfile& profile, Engine& engine) {
        auto airflow = std::make_unique<CFD_simulation>(test_stand::airflowSettings(
            profile.model, profile.propellerDiameter_m,
            test_stand::makeEngineer(profile.model, profile.propellerDiameter_m), *engine.getEngineLayout()));
        engine.setPropellerAirflowCoupling(airflow->getCoupling());
        return airflow;
    }

    float meanExhaustTemperature_K(const Engine& engine, const std::array<std::size_t, 2>& pipes) {
        return (engine.getPipeComponentState(pipes[0]).getTemperature_Kelvin()
                + engine.getPipeComponentState(pipes[1]).getTemperature_Kelvin()) / 2;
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

        // Thread-safe; the audio thread reopens the device with the new buffer before its next chunk.
        void setBufferLatency(double latency_s) { audio.setBufferLatency(latency_s); }
        double getBufferLatency_s() const { return audio.getBufferLatency_s(); }

        void setTipVortexSoundEnabled(bool enabled) { audio.setTipVortexSoundEnabled(enabled); }
        bool isTipVortexSoundEnabled() const { return audio.isTipVortexSoundEnabled(); }
        void setPropwashSoundEnabled(bool enabled) { audio.setPropwashSoundEnabled(enabled); }
        bool isPropwashSoundEnabled() const { return audio.isPropwashSoundEnabled(); }

        // Plays the pressure the engine records every samplePeriod seconds.
        void start(Engine& engine, const std::array<std::size_t, 2>& exhaustPipes, double samplePeriod) {
            stop();
            if (const auto prop = engine.getPropellerParameters()) {
                audio.configurePropeller(float(prop->diameter_m), prop->bladeCount);
            }
            stopRequested = false;
            samplePeriod_s = samplePeriod;
            thread = std::thread([this, &engine, exhaustPipes] { run(engine, exhaustPipes); });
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

        // Lowest device queue fill since the previous call (see EngineAudioSynthesis::takeLowestQueueFill).
        float takeLowestQueueFill() { return audio.takeLowestQueueFill(); }

        std::string getError() const {
            const std::scoped_lock lock(mutex);
            return error;
        }

    private:
        void run(Engine& engine, const std::array<std::size_t, 2> exhaustPipes) {
            ExhaustRadiation radiation(samplePeriod_s);
            std::vector<float> samples, flow;
            const auto oscilloscopeSamples = std::size_t(oscilloscopeTime_s / samplePeriod_s);
            try {
                while (!stopRequested) {
                    samples.clear();
                    flow.clear();
                    if (engine.takeRecordedPressureSamples(samples, &flow) == 0) {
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
                    if (const auto starter = engine.getInertiaStarterStatus()) {
                        audio.setStarterOperatingPoint({.flywheelRPM = starter->flywheelSpeed_rpm,
                                                        .motorRunning = starter->phase == InertiaStarterPhase::winding,
                                                        .meshed = starter->phase == InertiaStarterPhase::meshed,
                                                        .loadFraction = starter->loadFraction,
                                                        .slipSpeed_rad_s = starter->slipSpeed_rad_s,
                                                        .slipPower_W = starter->slipPower_W});
                    } else {
                        audio.setStarterOperatingPoint({});
                    }
                    if (const auto blower = engine.getSuperchargerStatus()) {
                        audio.setSuperchargerOperatingPoint({.impellerRPM = blower->impellerSpeed_rpm,
                                                             .gasPower_W = blower->gasPower_W,
                                                             .slipPower_W = blower->clutchSlipPower_W});
                    } else {
                        audio.setSuperchargerOperatingPoint({});
                    }
                    // The exhaust pipes resonate at the speed of sound in the gas they hold.
                    audio.setExhaustGasTemperature(meanExhaustTemperature_K(engine, exhaustPipes));
                    for (float& value : flow) value = radiation.pressure_kPa(value);
                    audio.synthesizeAudio(flow, samplePeriod_s, engine.getCranckshaftRPM());
                }
            } catch (const std::exception& exception) {
                const std::scoped_lock lock(mutex);
                error = std::string("Audio stopped: ") + exception.what();
            }
        }

        // Common microphone reference for all engines: 10 Pa at 1 m drives unity before dynamics.
        EngineAudioSynthesis audio{EngineAudioSynthesis::Settings{.gain_per_kPa = 100.f}};
        std::thread thread;
        std::atomic<bool> stopRequested{false};
        double samplePeriod_s = 1e-5;   // set before the thread starts
        mutable std::mutex mutex;
        std::deque<float> recentSamples;
        std::string error;
    };

    /*
        Automatic audio quality: steps the sample rate (and with it the simulation step) down as soon as the sound
        is about to stutter - the device queue nearly ran dry or the simulation skipped real time - and back up
        after it ran smoothly for a while, never above the rate chosen on the dashboard (the ceiling). A rate
        that soon stuttered again is retried only after twice the wait, so it does not keep switching.
    */
    class AudioRateGovernor {
    public:
        static constexpr float starvingQueueFill = 0.3f;    // of the primed queue: a block or so from a dropout
        static constexpr double skippedTolerance_s = 0.002; // real time the simulation may skip per frame
        static constexpr float settleTime_s = 2.0f;         // the queue refills after a change or a restart
        static constexpr float initialRaiseWait_s = 15.0f;
        static constexpr float maximumRaiseWait_s = 240.0f;

        std::size_t getLevel() const { return level; }       // index into audioSampleRates_Hz
        std::size_t getCeiling() const { return ceiling; }
        bool isReduced() const { return level > ceiling; }

        // The rate chosen on the dashboard: the governor tries it right away and never goes above it.
        void setCeiling(std::size_t newCeiling) {
            ceiling = std::min(newCeiling, audioSampleRates_Hz.size() - 1);
            level = ceiling;
            raiseWait_s = initialRaiseWait_s;
            settle();
        }

        // Ignores the queue while it refills, e.g. after the engine was reset or resumed.
        void settle() {
            settle_s = settleTime_s;
            smooth_s = 0;
        }

        // Call every frame while the engine runs; returns +1 / -1 when the rate was raised / lowered.
        int update(float frameTime_s, float lowestQueueFill, double skippedRealTime_s) {
            const double skipped_s = skippedRealTime_s - previousSkipped_s;
            previousSkipped_s = skippedRealTime_s;
            sinceChange_s += frameTime_s;
            if (settle_s > 0) {
                // A stalled frame (the 3D view loading) counts little: the queue refills while frames run
                settle_s -= std::min(frameTime_s, 0.1f);
                return 0;
            }
            if (lowestQueueFill < starvingQueueFill || skipped_s > skippedTolerance_s) {
                smooth_s = 0;
                if (level + 1 >= audioSampleRates_Hz.size()) {
                    return 0;
                }
                if (lastChangeRaised && sinceChange_s < 2 * initialRaiseWait_s) {
                    raiseWait_s = std::min(2 * raiseWait_s, maximumRaiseWait_s);
                }
                ++level;
                changed(false);
                return -1;
            }
            smooth_s += frameTime_s;
            if (level > ceiling && smooth_s >= raiseWait_s) {
                --level;
                changed(true);
                return 1;
            }
            return 0;
        }

    private:
        void changed(bool raised) {
            lastChangeRaised = raised;
            sinceChange_s = 0;
            settle();
        }

        std::size_t ceiling = defaultAudioSampleRate;
        std::size_t level = defaultAudioSampleRate;
        float settle_s = settleTime_s;
        float smooth_s = 0;
        float sinceChange_s = 0;
        float raiseWait_s = initialRaiseWait_s;
        bool lastChangeRaised = false;
        double previousSkipped_s = 0;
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

    const char* electricDeviceName(ElectricDeviceRole role) {
        switch (role) {
        case ElectricDeviceRole::battery: return "BATTERY";
        case ElectricDeviceRole::groundPower: return "GROUND PWR";
        case ElectricDeviceRole::generator: return "GENERATOR";
        case ElectricDeviceRole::bus: return "BUS BAR";
        case ElectricDeviceRole::accessoryLoad: return "ACCESSORY LOAD";
        case ElectricDeviceRole::starterMotor: return "STARTER MTR";
        case ElectricDeviceRole::instruments: return "INSTRUMENTS";
        case ElectricDeviceRole::fuelPump: return "FUEL BOOST";
        case ElectricDeviceRole::primingPump: return "OIL PRIMING";
        case ElectricDeviceRole::coolantPump: return "AUX COOLANT";
        }
        return "DEVICE";
    }

    constexpr float slowCrankSpeed_rpm = 10;
    constexpr float slowCrankTorque_Nm = 4000;

    void applyControls(Engine& engine, const EngineControlInput& input, int& starterSwitch) {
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
        if (input.radiatorPosition) {
            engine.setRadiatorOpening(*input.radiatorPosition);
        }
        // The inertia starter's spring-loaded switch winds the flywheel while held down, meshes the jaw while held
        // up and lets the flywheel coast in the middle; an electric starter cranks while either is held. Neither
        // can spin the engine past cranking speed.
        if (input.starterSwitch != starterSwitch) {
            starterSwitch = input.starterSwitch;
            if (engine.hasInertiaStarter()) {
                engine.setInertiaStarterSwitch(starterSwitch > 0 ? InertiaStarterSwitch::engage
                                               : starterSwitch < 0 ? InertiaStarterSwitch::wind
                                                                   : InertiaStarterSwitch::neutral);
            } else {
                engine.setStarterEngaged(starterSwitch != 0);
            }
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
        if (const auto blower = engine.getSuperchargerStatus()) {
            if (input.toggleSupercharger) {
                engine.setSuperchargerEngaged(!blower->engaged);
            }
            if (input.toggleSuperchargerGear) {
                engine.setSuperchargerHighGear(!blower->highGear);
            }
        }
        // Slow cranking: a strong one-way drive holds the crankshaft at a few rpm, so the moving parts can be
        // watched. It only drives, so an engine that fires simply overruns it.
        if (input.toggleSlowCrank) {
            if (engine.isCrankingDriveEngaged()) {
                engine.releaseCrankingDrive();
            } else {
                engine.setCrankingDrive(slowCrankSpeed_rpm * 2 * std::numbers::pi_v<float> / 60, slowCrankTorque_Nm);
            }
        }
        if (const auto electrics = engine.getElectricalStatus()) {
            if (input.toggleBatteryMaster) {
                engine.setBatteryMaster(!electrics->batteryMaster);
            }
            if (input.toggleGroundPower) {
                engine.setGroundPower(!electrics->groundPower);
            }
            if (input.toggleGeneratorField) {
                engine.setGeneratorField(!electrics->generatorField);
            }
            if (input.toggleElectricDevice && *input.toggleElectricDevice < electrics->devices.size()) {
                const auto& device = electrics->devices[*input.toggleElectricDevice];
                if (device.switchable) {
                    engine.setElectricLoadSwitch(device.role, !device.switchedOn);
                }
            }
        }
        // Shifting while the clutch is engaged re-locks the shafts at the new ratio, conserving angular momentum.
        if (input.gearRatioChange != 0) {
            const float ratio = std::round((engine.getTransmissionGearRatio() + input.gearRatioChange) * 100) / 100;
            engine.setTransmissionGearRatio(std::clamp(ratio, minimumGearRatio, maximumGearRatio));
        }
        // The pitch buttons move the commanded blade angle (clamped to the stops); the hub's actuator follows at
        // its own rate, so the blades and the load swing smoothly.
        if (input.pitchChange_deg != 0) {
            const auto pitch = engine.getPropellerPitchStatus();
            if (pitch && pitch->variablePitch && pitch->mode == PropellerPitchMode::manual) {
                engine.setPropellerCommandedPitchOffset_rad(pitch->commandedPitchOffset_rad
                                                            + input.pitchChange_deg * std::numbers::pi_v<float> / 180);
            }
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
        // The audio buffer steps through preset sizes; a longer one rides out playback stutter but lags more.
        if (input.audioBufferChange != 0) {
            constexpr std::array bufferSizes_s{0.02, 0.03, 0.05, 0.075, 0.1, 0.15, 0.2, 0.3, 0.5, 0.75, 1.0};
            const auto current = std::lower_bound(bufferSizes_s.begin(), bufferSizes_s.end(),
                                                  audio.getBufferLatency_s() - 1e-9);
            const auto index = std::clamp<std::ptrdiff_t>(current - bufferSizes_s.begin() + input.audioBufferChange,
                                                          0, std::ptrdiff_t(bufferSizes_s.size()) - 1);
            audio.setBufferLatency(bufferSizes_s[std::size_t(index)]);
        }
    }
}

namespace {
// The command line picks the engineer: "--avatar file.vrm" or just a .vrm path (so a model dropped onto the
// executable is used), and "--cloth-skirt" / "--no-cloth-skirt" to override whether she wears the simulated skirt.
// "--engine v8|v12|two-stroke" picks the engine the simulation starts with.
struct AvatarOptions {
    std::filesystem::path avatar;
    std::optional<bool> clothSkirt;
    std::size_t engine = 0;   // index into engineProfiles
};

AvatarOptions parseAvatarOptions(int argc, char** argv) {
    AvatarOptions options;
    for (int i = 1; i < argc; ++i) {
        const std::string argument = argv[i];
        if (argument == "--avatar" && i + 1 < argc) {
            options.avatar = std::filesystem::u8path(argv[++i]);
        } else if (argument == "--engine" && i + 1 < argc) {
            const std::string engine = argv[++i];
            if (engine == "v8") {
                options.engine = 0;
            } else if (engine == "v12") {
                options.engine = 1;
            } else if (engine == "two-stroke") {
                options.engine = 2;
            } else {
                std::fprintf(stderr, "Unknown engine %s (use v8, v12 or two-stroke)\n", engine.c_str());
            }
        } else if (argument == "--cloth-skirt") {
            options.clothSkirt = true;
        } else if (argument == "--no-cloth-skirt") {
            options.clothSkirt = false;
        } else if (!argument.starts_with("--")) {
            options.avatar = std::filesystem::u8path(argument);
        } else {
            std::fprintf(stderr,
                         "Unknown option %s (use --avatar <file.vrm>, --engine <v8|v12|two-stroke>, --cloth-skirt, "
                         "--no-cloth-skirt)\n",
                         argument.c_str());
        }
    }
    return options;
}
}  // namespace

namespace {
// Raylib's dashboard font only has ASCII glyphs: a title in another script falls back to the file name.
std::string displayName(const std::string& title, const std::filesystem::path& file) {
    const auto ascii = [](const std::string& text) {
        std::string result;
        for (const char character : text) {
            if (static_cast<unsigned char>(character) >= 32 && static_cast<unsigned char>(character) < 127) {
                result += character;
            }
        }
        return result;
    };
    if (const auto name = ascii(title); !name.empty() && name.size() * 2 >= title.size()) {
        return name;
    }
    if (const auto name = ascii(file.stem().string()); !name.empty()) {
        return name;
    }
    return "AVATAR";
}

/*
    The avatars the A key cycles through: every .vrm in the "avatars" folder next to the executable (created on
    the first run so it is easy to find) and in the working directory's "avatars" folder, then the bundled sample,
    the extra avatars the build downloaded and the one given on the command line. Rescanned on every swap, so
    models dropped into the folder appear without a restart.
*/
std::vector<std::filesystem::path> findAvatars(const std::filesystem::path& executableDirectory,
                                               const std::filesystem::path& commandLineAvatar) {
    std::vector<std::filesystem::path> avatars;
    const auto add = [&](const std::filesystem::path& path) {
        std::error_code error;
        if (path.empty() || !std::filesystem::is_regular_file(path, error)) {
            return;
        }
        const auto canonical = std::filesystem::weakly_canonical(path, error);
        if (std::ranges::find(avatars, canonical) == avatars.end()) {
            avatars.push_back(canonical);
        }
    };
    const auto scan = [&](const std::filesystem::path& folder) {
        std::error_code error;
        std::vector<std::filesystem::path> found;
        for (std::filesystem::directory_iterator entry(folder, error), end; !error && entry != end;
             entry.increment(error)) {
            auto extension = entry->path().extension().string();
            std::ranges::transform(extension, extension.begin(), [](unsigned char c) { return char(std::tolower(c)); });
            if (extension == ".vrm") {
                found.push_back(entry->path());
            }
        }
        std::ranges::sort(found);
        std::ranges::for_each(found, add);
    };
    scan(executableDirectory / "avatars");
    scan(std::filesystem::current_path() / "avatars");
#ifdef ENGINE_CHARACTER_MODEL
    add(std::filesystem::u8path(ENGINE_CHARACTER_MODEL));
#endif
#ifdef ENGINE_AVATAR_DIR
    // The extra avatars the build downloaded.
    scan(std::filesystem::u8path(ENGINE_AVATAR_DIR));
#endif
    add(commandLineAvatar);
    return avatars;
}
}  // namespace

int main(int argc, char** argv) {
    try {
        [[maybe_unused]] const auto avatarOptions = parseAvatarOptions(argc, argv);
        std::error_code pathError;
        const auto executableDirectory =
            std::filesystem::absolute(std::filesystem::u8path(argv[0]), pathError).parent_path();
        std::filesystem::create_directories(executableDirectory / "avatars", pathError);
        std::size_t engineIndex = avatarOptions.engine;
        const EngineProfile* profile = &engineProfiles[engineIndex];
        // The airflow runs on its own thread, following the engine's simulated time; a reset engine restarts
        // it from still air.
        AudioRateGovernor audioRate;
        double samplePeriod_s = 1 / audioSampleRates_Hz[audioRate.getLevel()];
        engine_editor::Panel editor(profile->design());
        auto engine = createEngine(*profile, editor, samplePeriod_s);
        auto airflow = createAirflow(*profile, engine);
        GUI gui;
        ExhaustAudioPump audio;
        std::string status = audio.isPlaybackAvailable() ? "" : "No audio output device available, running silently";
#ifdef ENGINE_VULKAN_VIEW
        workshop_radio::Player radio(executableDirectory / "music");
        auto engineView = std::make_unique<VulkanEngineView>(avatarOptions.avatar, avatarOptions.clothSkirt);
        {
            auto preview = engine.getEngineSceneState(profile->exhaustPipes, profile->tailpipes, false);
            preview.model = profile->model;
            const EngineDashboardData menu;
            while (engineView->inMainMenu() && engineView->isOpen()) {
                engineView->readControls(gui, 0, false, 0);
                if (engineView->inMainMenu() && engineView->isOpen()) engineView->draw(preview, gui, menu);
            }
            if (!engineView->isOpen()) return 0;
        }
        std::filesystem::path currentAvatar;
        {
            std::error_code error;
#ifdef ENGINE_CHARACTER_MODEL
            const std::filesystem::path startAvatar =
                avatarOptions.avatar.empty() ? std::filesystem::u8path(ENGINE_CHARACTER_MODEL) : avatarOptions.avatar;
#else
            const std::filesystem::path startAvatar = avatarOptions.avatar;
#endif
            if (!startAvatar.empty()) {
                currentAvatar = std::filesystem::weakly_canonical(startAvatar, error);
            }
        }
#endif

        // The engine is fully assembled: from here on it runs in real time on its own work thread.
        airflow->start();
        startEngine(engine, samplePeriod_s);
        audio.start(engine, profile->exhaustPipes, samplePeriod_s);
        bool paused = false;
        bool failed = false;
#ifdef ENGINE_VULKAN_VIEW
        bool resumeAfterMenu = false;
        WorkshopPower workshopPower;
        bool radioOn = false;
#endif
        int starterSwitch = 0;
        bool overspeed = false;
        float overspeedRPM = 0;                       // crank speed averaged over the firing pulses
        double overspeedSampleTime_s = 0;
        float volume = initialVolume;
        bool muted = false;
        audio.setVolume(volume * volume);
        double flowStartTime_s = 0;
        double flowStartMass_kg = 0;
        double flowStartFuel_kg = 0;
        float carburettorFlow_kg_s = 0;
        float fuelFlow_kg_s = 0;
        EngineDashboardData data;
        data.exhaustPressureSamplePeriod_s = samplePeriod_s;
        data.manifoldPressure_kPa = data.exhaustTemperature_K = std::numeric_limits<float>::quiet_NaN();
        auto previousFrame = std::chrono::steady_clock::now();

#ifdef ENGINE_VULKAN_VIEW
        while (engineView->isOpen()) {
#else
        while (gui.isOpen()) {
#endif
            const auto now = std::chrono::steady_clock::now();
            const float frameTime_s = std::chrono::duration<float>(now - previousFrame).count();
            previousFrame = now;
#ifdef ENGINE_VULKAN_VIEW
            const bool wasInMenu = engineView->inMainMenu();
            auto input = engineView->readControls(gui, engine.getMagnetoCount(),
                                                  engine.getCoolantState().has_value(), frameTime_s);
            if (!engineView->isOpen()) break;
            const bool inMenu = engineView->inMainMenu();
            if (!wasInMenu && inMenu) {
                resumeAfterMenu = !paused && !failed;
                input.togglePause = resumeAfterMenu;
            } else if (wasInMenu && !inMenu) {
                input.togglePause = std::exchange(resumeAfterMenu, false);
            }
#else
            const auto input = gui.readInput(engine.getMagnetoCount(), engine.getCoolantState().has_value());
#endif

            // The editor dialog's arrows: a layout change goes into the running engine, a design change rebuilds it.
            bool rebuild = false;
            std::optional<engine_editor::LayoutEdit> layoutEdit;
            if (input.editorStep) {
                const auto [row, step] = *input.editorStep;
                const auto action = editor.action(row);
                try {
                    if (const auto* adjustment = std::get_if<engine_editor::Adjustment>(&action)) {
                        layoutEdit = editor.edit(*adjustment, step);
                    } else if (const auto* parameter = std::get_if<engine_editor::DesignParameter>(&action)) {
                        editor.stepDesign(*parameter, step);
                        rebuild = true;
                    } else if (std::holds_alternative<engine_editor::Panel::ResetDesign>(action)) {
                        editor.resetDesign();
                        gui.resetSchematic();
                        rebuild = true;
                    }
                } catch (const std::exception& error) {
                    status = error.what();
                }
            }
            if (input.reset || input.engineChange != 0 || rebuild) {
                audio.stop();
                stopEngine(engine);
                if (input.engineChange != 0) {
                    // A different engine stands on a different test stand in its own air.
                    const auto count = std::ptrdiff_t(engineProfiles.size());
                    engineIndex = std::size_t(((std::ptrdiff_t(engineIndex) + input.engineChange) % count + count) % count);
                    profile = &engineProfiles[engineIndex];
                    editor.reset(profile->design());
                    airflow->stop();
                    status = std::string(profile->name) + " on the test stand";
                    engine = createEngine(*profile, editor, samplePeriod_s, &status);
                    airflow = createAirflow(*profile, engine);
                    airflow->start();
                    gui.clearHistory();
                } else if (rebuild) {
                    // A new design changes the shell and radiators the air flows round.
                    airflow->stop();
                    status = "Engine rebuilt to the new design";
                    engine = createEngine(*profile, editor, samplePeriod_s, &status);
                    airflow = createAirflow(*profile, engine);
                    airflow->start();
                } else {
                    status = "Engine reset";
                    engine = createEngine(*profile, editor, samplePeriod_s, &status);
                    engine.setPropellerAirflowCoupling(airflow->getCoupling());
                }
#ifdef ENGINE_VULKAN_VIEW
                engine.setWorkshopRadio(radioOn);
                engine.setWorkshopPower(workshopPower);
#endif
                startEngine(engine, samplePeriod_s);
                audio.start(engine, profile->exhaustPipes, samplePeriod_s);
                audioRate.settle();
                paused = failed = overspeed = false;
                starterSwitch = 0;
                overspeedRPM = 0;
                overspeedSampleTime_s = 0;
                flowStartTime_s = flowStartMass_kg = flowStartFuel_kg = 0;
                carburettorFlow_kg_s = fuelFlow_kg_s = 0;
                data.manifoldPressure_kPa = data.exhaustTemperature_K = std::numeric_limits<float>::quiet_NaN();
            }
            std::optional<engine_editor::DeleteEdit> deletion;
#ifdef ENGINE_VULKAN_VIEW
            if (input.deleteSelection && !input.schematicSelection && !input.toolboxEdit && !input.editorStep
                    && !input.reset && !input.engineChange) {
                editor.follow(*engine.getEngineLayout(), engineView->getSelection());
                deletion = editor.deletion();
                if (!deletion) status = "Select a component to delete";
            }
#endif
            if (layoutEdit || input.toolboxEdit || deletion) {
                // Apply the new layout to both the engine and the test stand's airflow.
                audio.stop();
                const bool running = !paused && !failed;
                if (running) {
                    if (auto error = stopEngine(engine); !error.empty()) {
                        status = std::move(error);
                        failed = true;
                    }
                }
                try {
                    auto layout = *engine.getEngineLayout();
                    if (layoutEdit) engine_editor::apply(layout, *layoutEdit);
                    if (input.toolboxEdit) engine_editor::apply(layout, *input.toolboxEdit);
                    const auto removed = deletion ? engine_editor::apply(layout, *deletion)
                                                  : std::vector<engine_editor::PartRef>{};
                    const auto vessels = engine.setLayout(std::move(layout));
                    if (layoutEdit) editor.record(*layoutEdit);
                    if (input.toolboxEdit) editor.record(*input.toolboxEdit);
                    if (deletion) {
                        editor.record(*deletion);
                        gui.removeSchematicParts(removed, vessels);
                    }
                    airflow->stop();
                    airflow = createAirflow(*profile, engine);
                    airflow->start();
                    status = deletion ? "Component deleted from the simulation"
                        : input.toolboxEdit ? "Toolbox component or connection added"
                        : std::format("Layout changed ({} change(s) to the design)", editor.editCount());
                } catch (const std::exception& error) {
                    status = error.what();
                }
                if (running && !failed) {
                    startEngine(engine, samplePeriod_s);
                }
                audio.start(engine, profile->exhaustPipes, samplePeriod_s);
                audioRate.settle();
            }
#ifdef ENGINE_VULKAN_VIEW
            if (layoutEdit || input.toolboxEdit || deletion || rebuild || input.reset || input.engineChange != 0) {
                engineView->setSelection(editor.relocate(*engine.getEngineLayout()));
            }
            if (input.avatarChange != 0) {
                const auto avatars = findAvatars(executableDirectory, avatarOptions.avatar);
                if (avatars.empty()) {
                    status = "No .vrm avatars found - put some into " + (executableDirectory / "avatars").string();
                } else {
                    // The one after (or before) the current avatar, wrapping round
                    const auto current = std::ranges::find(avatars, currentAvatar);
                    const auto count = std::ptrdiff_t(avatars.size());
                    const std::ptrdiff_t index = current == avatars.end()
                                                     ? (input.avatarChange > 0 ? 0 : count - 1)
                                                     : ((current - avatars.begin() + input.avatarChange) % count
                                                        + count) % count;
                    const auto next = avatars.begin() + index;
                    currentAvatar = *next;   // a model that fails to load is skipped next time
                    if (const auto error = engineView->loadAvatar(*next); error.empty()) {
                        status = "Avatar: " + displayName(engineView->getAvatarName(), *next);
                    } else {
                        status = "Avatar " + next->filename().string() + ": " + error;
                    }
                }
            }
#endif
            if (input.togglePause && !failed) {
                if (paused) {
                    startEngine(engine, samplePeriod_s);
                    audioRate.settle();
                } else {
                    status = stopEngine(engine);
                    failed = !status.empty();
                }
                paused = !paused && !failed;
            }
            try {
                applyControls(engine, input, starterSwitch);
            } catch (const std::exception& error) {
                status = error.what();
            }
            // Average over firing pulses; the warning stays lit until the engine is back below the green arc's top.
            try {
                const double simulatedTime_s = engine.getSimulatedTime_s();
                const float sampleInterval_s = float(std::max(0.0, simulatedTime_s - overspeedSampleTime_s));
                overspeedSampleTime_s = simulatedTime_s;
                overspeedRPM += (engine.getCranckshaftRPM() - overspeedRPM)
                              * std::min(1.0f, sampleInterval_s / overspeedAveragingTime_s);
                const float crankRPM = overspeedRPM;
                if (crankRPM > profile->ranges.overspeedWarning_rpm) {
                    overspeed = true;
                } else if (crankRPM < profile->ranges.tachometerGreenTo_rpm) {
                    overspeed = false;
                }
            } catch (const std::exception& error) {
                status = error.what();
            }
            applyVolume(audio, input, volume, muted);
            if (input.audioBufferChange != 0) {
                audioRate.settle();   // the device reopens with an empty queue
            }
            // Audio sample rate: the dashboard sets the ceiling, the governor lowers it while the sound would stutter.
            {
                const std::size_t previousLevel = audioRate.getLevel();
                int change = 0;
                if (input.audioSampleRateChange != 0) {
                    const auto ceiling = std::clamp<std::ptrdiff_t>(
                        std::ptrdiff_t(audioRate.getCeiling()) - input.audioSampleRateChange, 0,
                        std::ptrdiff_t(audioSampleRates_Hz.size()) - 1);
                    audioRate.setCeiling(std::size_t(ceiling));
                } else if (!paused && !failed) {
                    change = audioRate.update(frameTime_s, audio.takeLowestQueueFill(), engine.getSkippedRealTime_s());
                }
                if (audioRate.getLevel() != previousLevel) {
                    // The recording, the engine's step and the sound all switch to the new period together.
                    samplePeriod_s = 1 / audioSampleRates_Hz[audioRate.getLevel()];
                    audio.stop();
                    const bool running = !paused && !failed;
                    if (running) {
                        if (auto error = stopEngine(engine); !error.empty()) {
                            status = std::move(error);
                            failed = true;
                        }
                    }
                    startExhaustRecording(engine, *profile, samplePeriod_s);
                    if (running && !failed) {
                        startEngine(engine, samplePeriod_s);
                    }
                    audio.start(engine, profile->exhaustPipes, samplePeriod_s);
                    data.exhaustPressureSamplePeriod_s = samplePeriod_s;
                    if (!failed) {
                        const double rate_kHz = audioSampleRates_Hz[audioRate.getLevel()] / 1000;
                        status = change < 0   ? std::format("Audio rate lowered to {:.3g} kHz to keep the sound smooth", rate_kHz)
                                 : change > 0 ? std::format("Audio rate raised back to {:.3g} kHz", rate_kHz)
                                              : std::format("Audio rate {:.3g} kHz", rate_kHz);
                    }
                }
            }
            if (!paused && !failed && !engine.isWorkThreadRunning()) {
                status = stopEngine(engine);
                failed = true;
            }
            if (const auto audioError = audio.getError(); !audioError.empty()) {
                status = audioError;
            }

            // Readings: consistent snapshots of the pipes, flows averaged over whole intake pulses
            data.engineName = profile->name;
            data.ranges = profile->ranges;
            data.simulatedTime_s = engine.getSimulatedTime_s();
            data.skippedRealTime_s = engine.getSkippedRealTime_s();
            data.crankshaftRPM = engine.getCranckshaftRPM();
            data.engineBlockPose = engine.getEngineBlockPose();
            data.propellerRPM = engine.getDriveshaftRPM();
            data.power_kW = engine.getDriveshaftLoadPower_W() / 1000;
            // Air through the carburettor throat and fuel metered by the main jet, averaged over the same window
            const double carburettorMass_kg = engine.getPipeConnectionTransferredMass_kg(profile->throttle);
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
            if (fuelFlow_kg_s > 1e-7f && carburettorFlow_kg_s > 0) {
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
                                               engine.getPipeComponentState(profile->intake).getPressure_kPa(),
                                               frameDamping_s);
            data.exhaustTemperature_K = smooth(data.exhaustTemperature_K,
                                               meanExhaustTemperature_K(engine, profile->exhaustPipes), frameDamping_s);
            float headTemperature_K = 0;
            for (std::size_t cylinder = 0; cylinder < profile->cylinderCount; ++cylinder) {
                headTemperature_K +=
                    engine.getPipeComponentState(profile->firstCylinder + cylinder).getWallTemperature_Kelvin();
            }
            data.cylinderHeadTemperature_K = headTemperature_K / float(profile->cylinderCount);
            const auto oil = engine.getLubricationState();
            data.hasLubricationSystem = oil.has_value();
            if (oil) {
                data.oilTemperature_K = oil->oilTemperature_K;
                data.oilPressure_kPa = oil->oilPressure_kPa;
            } else {
                data.oilTemperature_K = data.oilPressure_kPa = std::numeric_limits<float>::quiet_NaN();
            }
            const auto coolant = engine.getCoolantState();
            data.hasCoolingSystem = coolant.has_value();
            data.radiatorFlow_m3_s = coolant ? coolant->radiatorFlow_m3_s : 0.0f;
            data.radiatorOpening = coolant ? coolant->radiatorOpening : 0.0f;
            data.coolantBoiling = coolant && coolant->boiling;
            data.coolantTemperature_K = coolant ? coolant->temperature_K : std::numeric_limits<float>::quiet_NaN();
            data.throttle = engine.getThrottle();
            data.mixture = engine.getMixture();
            data.audio.volume = volume;
            data.audio.muted = muted;
            data.audio.tipVortexSound = audio.isTipVortexSoundEnabled();
            data.audio.propwashSound = audio.isPropwashSoundEnabled();
            data.audio.available = audio.isPlaybackAvailable();
            data.audio.buffer_ms = float(audio.getBufferLatency_s() * 1000);
            data.audio.sampleRate_kHz = float(audioSampleRates_Hz[audioRate.getLevel()] / 1000);
            data.audio.sampleRateReduced = audioRate.isReduced();
            data.starterSwitch = starterSwitch;
            data.overspeed = overspeed;
            data.slowCrank = engine.isCrankingDriveEngaged();
            data.supercharger.reset();
            if (const auto blower = engine.getSuperchargerStatus()) {
                data.supercharger = SuperchargerReading{.engaged = blower->engaged,
                                                        .highGear = blower->highGear,
                                                        .slipping = blower->slipping,
                                                        .impellerRPM = blower->impellerSpeed_rpm,
                                                        .inletPressure_kPa = blower->inletPressure_kPa,
                                                        .interstagePressure_kPa = blower->interstagePressure_kPa,
                                                        .deliveryPressure_kPa = blower->deliveryPressure_kPa,
                                                        .power_kW = blower->gasPower_W / 1000};
            }
            data.inertiaStarter.reset();
            if (const auto starter = engine.getInertiaStarterStatus()) {
                const auto parameters = engine.getInertiaStarterParameters();
                data.inertiaStarter = InertiaStarterReading{
                    .flywheelRPM = starter->flywheelSpeed_rpm,
                    .flywheelFraction = starter->flywheelSpeed_rpm / parameters.motorNoLoadSpeed_rpm,
                    .winding = starter->phase == InertiaStarterPhase::winding,
                    .meshed = starter->phase == InertiaStarterPhase::meshed,
                    .slipping = starter->slipPower_W > 1};
            }
            data.electrics.reset();
            data.instrumentBusPowered = true;
#ifdef ENGINE_VULKAN_VIEW
            if (radioOn != engineView->isRadioOn() || workshopPower != engineView->workshopPower()) {
                workshopPower = engineView->workshopPower();
                radioOn = engineView->isRadioOn();
                engine.setWorkshopRadio(radioOn);
                engine.setWorkshopPower(workshopPower);
            }
            data.workshopPower = workshopPower;
            float radioSupply = 0;
#endif
            if (const auto electrics = engine.getElectricalStatus()) {
                const auto parameters = engine.getElectricalParameters();
#ifdef ENGINE_VULKAN_VIEW
                radioSupply = electrics->radioVoltage_V / parameters.groundPowerVoltage_V;
#endif
                ElectricsReading reading{.gridPower_W = electrics->gridPower_W,
                                         .mains_A = electrics->primary_A,
                                         .winding_A = electrics->secondary_A,
                                         .bridge_V = electrics->rectified_V,
                                         .target_V = electrics->regulated_V,
                                         .cart_V = electrics->hangarLampVoltage_V,
                                         .radio_W = electrics->radioCurrent_A * electrics->radioVoltage_V,
                                         .nominalVoltage_V = parameters.nominalVoltage_V,
                                         .busVoltage_V = electrics->busVoltage_V,
                                         .batteryCharge = electrics->batteryCharge,
                                         .batteryCurrent_A = electrics->batteryCurrent_A,
                                         .generatorRPM = electrics->generatorSpeed_rpm,
                                         .generatorCurrent_A = electrics->generatorCurrent_A,
                                         .generatorOnline = electrics->generatorOnline,
                                         .currentLimited = electrics->currentLimited,
                                         .batteryMaster = electrics->batteryMaster,
                                         .groundPower = electrics->groundPower,
                                         .generatorField = electrics->generatorField};
                for (const auto& device : electrics->devices) {
                    reading.hasGenerator = reading.hasGenerator || device.role == ElectricDeviceRole::generator;
                    if (device.role == ElectricDeviceRole::instruments) {
                        data.instrumentBusPowered = device.switchedOn && device.energised && device.voltage_V > 0;
                    }
                    const bool pump = device.role == ElectricDeviceRole::fuelPump
                                      || device.role == ElectricDeviceRole::primingPump
                                      || device.role == ElectricDeviceRole::coolantPump;
                    reading.devices.push_back({electricDeviceName(device.role), device.voltage_V, device.current_A,
                                               device.energised, device.switchable, device.switchedOn,
                                               pump ? device.motorSpeed : -1.0f});
                }
                data.electrics = std::move(reading);
            }
            data.clutchEngaged = engine.isClutchEngaged();
            data.gearRatio = engine.getTransmissionGearRatio();
            data.propellerPitch.reset();
            if (const auto pitch = engine.getPropellerPitchStatus(); pitch && pitch->variablePitch) {
                constexpr float degree = std::numbers::pi_v<float> / 180;
                const float design_rad = pitch->bladeAngle75_rad - pitch->pitchOffset_rad;
                data.propellerPitch = PropellerPitchReading{
                    pitch->bladeAngle75_rad / degree, (design_rad + pitch->commandedPitchOffset_rad) / degree,
                    (design_rad + pitch->fineStop_rad) / degree, (design_rad + pitch->coarseStop_rad) / degree,
                    design_rad / degree};
            }
            data.paused = paused;
            data.magnetosEnabled.resize(engine.getMagnetoCount());
            for (std::size_t magneto = 0; magneto < data.magnetosEnabled.size(); ++magneto) {
                data.magnetosEnabled[magneto] = engine.getMagnetoEnabled(magneto);
            }
            data.exhaustPressureWave_kPa = audio.getRecentSamples();
            data.status = status;
#ifdef ENGINE_VULKAN_VIEW
            radio.update(radioOn, !engineView->inMainMenu(), engineView->getRadioFrequency_kHz(), radioSupply, workshopPower.volume);
            engineView->setRadioReception(radioSupply, radio.message());
            if (input.viewSettings) engineView->setSettings(*input.viewSettings);
            data.viewSettings = engineView->getSettings();
            data.viewRanges = engineView->getRanges();
            data.schematicScene = nullptr;
            data.editorSelection.reset();
            data.editor.reset();
            const bool showDesk = engineView->guiVisible();
            auto viewScene = engine.getEngineSceneState(profile->exhaustPipes, profile->tailpipes, showDesk);
            viewScene.model = profile->model;
            if (showDesk && input.schematicSelection && !input.engineChange && !input.reset) {
                const auto part = *input.schematicSelection;
                engineView->setSelection(engine_editor::exists(*viewScene.layout, part) ? std::optional{part} : std::nullopt);
            }
            editor.follow(*viewScene.layout, engineView->getSelection());
            if (showDesk) {
                data.editor = editor.read(engine, &viewScene);
                data.schematicScene = &viewScene;
                data.editorSelection = engineView->getSelection();
            }
            data.avatarName = engineView->getAvatarName().empty() ? std::string("PROCEDURAL ENGINEER")
                              : displayName(engineView->getAvatarName(), currentAvatar);
            gui.update(data, frameTime_s);
            engineView->draw(viewScene, gui, data, airflow.get());
            data.schematicScene = nullptr;
#else
            gui.update(data, frameTime_s);
            gui.draw(data);
#endif
        }

        audio.stop();
        airflow->stop();
        if (const auto error = stopEngine(engine); !error.empty() && !failed) {
            std::printf("%s\n", error.c_str());
            return 1;
        }
    } catch (const std::exception& error) {
        std::fprintf(stderr, "Error: %s\n", error.what());
        return 1;
    }
    return 0;
}
