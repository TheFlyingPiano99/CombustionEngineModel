#pragma once
#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <optional>
#include <deque>
#include <exception>
#include <mutex>
#include <string>
#include <thread>
#include <vector>
#include "audio/engine_audio_synthesis.hpp"
#include "engine/combustion_engine.hpp"

/*
    Audio sample rates (Hz), highest first: the engine records pressure and flow at this rate and its work
    thread steps one sample period. A lower rate costs less CPU per simulated second, so a busy machine keeps
    up with real time and the exhaust sound does not run dry; the sound gets duller (the synthesizer's
    anti-alias filter follows the rate) and the shortest pressure pulses are resolved less sharply.
*/
inline constexpr std::array<double, 9> audioSampleRates_Hz{
    100000, 200000.0 / 3, 50000, 100000.0 / 3, 25000, 20000, 16000, 12500, 10000};
constexpr std::size_t defaultAudioSampleRate = 4;     // 25 kHz: a 40 us step, light enough for a busy CPU
constexpr double pressureHistoryTime_s = 0.05;            // 50 ms of exhaust pressure

// Two banks of open ejector stubs, each represented by its acoustic centre.
// Only the relative path is needed: the shared atmosphere handles the centre path.
// Keep the delay line on the audio thread, continuous across playback chunks.
class EjectorBankMix {
public:
    EjectorBankMix(const EngineLayout<float>& layout, double dt, const AtmosphericPropagation::Settings& air) {
        std::array<double, 2> y{};
        std::array<int, 2> count{};
        for (const auto& pipe : layout.pipes) {
            if (!pipe.outlet || pipe.role != PipeRole::exhaust || pipe.path_m.empty()) continue;
            if (pipe.pipeId != V12Pipe::exhaustBankA && pipe.pipeId != V12Pipe::exhaustBankB) continue;
            const int bank = pipe.pipeId == V12Pipe::exhaustBankA ? 0 : 1;
            y[bank] += pipe.path_m.back()[1];
            ++count[bank];
        }
        if (!count[0] || !count[1]) return;
        // Fixed listener 30 degrees off the aft centreline, not camera mounted.
        const double r = air.listenerDistance_m, h = air.sourceHeight_m - air.listenerHeight_m;
        const double centre = std::hypot(r, h);
        const auto path = [&](double offset) {
            return std::sqrt(centre * centre + offset * offset - r * offset);
        };
        const double a = path(y[0] / count[0]), b = path(y[1] / count[1]);
        firstNear = a <= b;
        nearGain = float(centre / std::min(a, b));
        farGain = float(centre / std::max(a, b));
        const double delay = std::abs(a - b) / (AtmosphericPropagation::speedOfSound(air.temperature_Kelvin) * dt);
        fraction = float(delay - std::floor(delay));
        history.resize(std::size_t(delay) + 2);
    }

    float process(float total, float first) {
        if (history.empty()) return total;
        const float nearFlow = firstNear ? first : total - first;
        const float farFlow = firstNear ? total - first : first;
        if (!primed) {
            std::fill(history.begin(), history.end(), farFlow);
            primed = true;
        }
        history[write] = farFlow;
        if (++write == history.size()) write = 0;
        const auto next = write + 1 == history.size() ? 0 : write + 1;
        return nearGain * nearFlow + farGain * std::lerp(history[next], history[write], fraction);
    }

private:
    std::vector<float> history;
    std::size_t write = 0;
    float nearGain = 1, farGain = 1, fraction = 0;
    bool firstNear = true, primed = false;
};

/*
    Turns the tailpipe flow recorded by the engine's work thread into sound on its own thread: playback
    blocks while the device queue is full, which must not stall the GUI. It keeps the latest samples for
    the strip recorder. Stop it before the engine it reads is replaced or destroyed.
*/
class ExhaustAudioPump {
    using Engine = CombustionEngine<float>;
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

    // Render the outlet flow while retaining internal pressure for the recorder.
    void start(Engine& engine, double samplePeriod, EngineSceneModel model) {
        stop();
        audio.restartExhaust();
        if (const auto prop = engine.getPropellerParameters()) {
            audio.configurePropeller(float(prop->diameter_m), prop->bladeCount);
        }
        banks.reset();
        if (model == EngineSceneModel::v12) {
            banks.emplace(*engine.getEngineLayout(), samplePeriod, settings.atmosphere);
        }
        stopRequested = false;
        samplePeriod_s = samplePeriod;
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

    // Lowest device queue fill since the previous call (see EngineAudioSynthesis::takeLowestQueueFill).
    float takeLowestQueueFill() { return audio.takeLowestQueueFill(); }

    std::string getError() const {
        const std::scoped_lock lock(mutex);
        return error;
    }

private:
    void run(Engine& engine) {
        ExhaustRadiation radiation(samplePeriod_s);
        std::vector<float> samples, flow, firstBank;
        const auto pressureHistorySamples = std::size_t(pressureHistoryTime_s / samplePeriod_s);
        try {
            while (!stopRequested) {
                samples.clear();
                flow.clear();
                firstBank.clear();
                if (engine.takeRecordedPressureSamples(samples, &flow, banks ? &firstBank : nullptr) == 0) {
                    std::this_thread::sleep_for(std::chrono::milliseconds(5));
                    continue;
                }
                {
                    const std::scoped_lock lock(mutex);
                    recentSamples.insert(recentSamples.end(), samples.begin(), samples.end());
                    while (recentSamples.size() > pressureHistorySamples) {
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
                if (banks && firstBank.size() == flow.size()) {
                    for (std::size_t i = 0; i < flow.size(); ++i) flow[i] = banks->process(flow[i], firstBank[i]);
                }
                for (float& value : flow) value = radiation.pressure_kPa(value);
                audio.synthesizeAudio(flow, samplePeriod_s, engine.getCranckshaftRPM());
            }
        } catch (const std::exception& exception) {
            const std::scoped_lock lock(mutex);
            error = std::string("Audio stopped: ") + exception.what();
        }
    }

    // Common microphone reference for all engines: 10 Pa at 1 m drives unity before dynamics.
    const EngineAudioSynthesis::Settings settings{.gain_per_kPa = 100.f};
    EngineAudioSynthesis audio{settings};
    std::optional<EjectorBankMix> banks;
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
        missedFrames = 0;
    }

    // Call every frame while the engine runs; returns +1 / -1 when the rate was raised / lowered.
    int update(float frameTime_s, float lowestQueueFill, double skippedRealTime_s) {
        const double skipped_s = skippedRealTime_s - previousSkipped_s;
        previousSkipped_s = skippedRealTime_s;
        sinceChange_s += frameTime_s;
        if (settle_s > 0) {
            // A low queue is expected while priming. Repeated lost solver
            // time is different: waiting two seconds here causes dropouts
            // on a busy CPU. Ignore isolated stalls such as loading a model.
            settle_s -= std::min(frameTime_s, 0.1f);
            missedFrames = skipped_s > skippedTolerance_s ? missedFrames + 1 : 0;
            if (missedFrames < 3) return 0;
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
    int missedFrames = 0;
    float settle_s = settleTime_s;
    float smooth_s = 0;
    float sinceChange_s = 0;
    float raiseWait_s = initialRaiseWait_s;
    bool lastChangeRaised = false;
    double previousSkipped_s = 0;
};
