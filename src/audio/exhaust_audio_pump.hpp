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

#include "audio/audio_presets.hpp"
#include "audio/stand_exhaust_loop.hpp"

namespace SimulatorSandbox {

constexpr double pressureHistoryTime_s = 0.05;            // 50 ms of exhaust pressure

// Routes sharing a recorded flow (e.g. the six ejectors of one V12 bank)
// radiate at their acoustic centre. Recompute whenever the layout changes.
inline spatial::Positions soundPositions(const EngineLayout<float>& layout,
                                         std::array<std::size_t, 2> exhaustPipes, float hubX) {
    spatial::Positions positions{};
    for (int bank = 0; bank < 2; ++bank) {
        int count = 0;
        auto& centre = positions[bank];
        for (const auto& pipe : layout.pipes) {
            if (!pipe.outlet || pipe.role != PipeRole::exhaust || pipe.path_m.empty()
                || pipe.pipeId != exhaustPipes[bank]) continue;
            for (int j = 0; j < 3; ++j) centre[j] += pipe.path_m.back()[j];
            ++count;
        }
        if (count) for (auto& x : centre) x /= count;
    }
    positions[spatial::propeller] = {hubX, 0, 0};
    if (layout.starter) positions[spatial::starter] = layout.starter->flywheelCentre_m;
    if (layout.supercharger) positions[spatial::blower] = layout.supercharger->impellerCentre_m[0];
    for (const auto& d : layout.electricDevices) {
        using enum ElectricDeviceRole;
        if (d.role == fuelPump) positions[spatial::boost] = d.centre_m;
        if (d.role == primingPump) positions[spatial::primer] = d.centre_m;
        if (d.role == coolantPump) positions[spatial::auxiliary] = d.centre_m;
        if (d.role == starterMotor && !layout.starter) positions[spatial::starter] = d.centre_m;
    }
    for (const auto& v : layout.vessels) {
        if (v.role == VesselRole::fuelPump) positions[spatial::fuel] = v.centre_m;
        if (v.role == VesselRole::oilPump) positions[spatial::oil] = v.centre_m;
        if (v.role == VesselRole::coolantPump) positions[spatial::water] = v.centre_m;
    }
    positions[spatial::oilSpray] = fluidEscapePoint(layout, true);
    positions[spatial::coolantSpray] = fluidEscapePoint(layout, false);
    if (layout.reductionGear) {
        for (int i = 0; i < spatial::sourceCount; ++i)
            if (i != spatial::propeller && i != spatial::contact) positions[i][2] -= layout.reductionGear->outputHeight_m();
    }
    return positions;
}

/*
    Turns the tailpipe flow recorded by the engine's work thread into sound on its own thread: playback
    blocks while the device queue is full, which must not stall the GUI. It keeps the latest samples for
    the strip recorder. Stop it before the engine it reads is replaced or destroyed.
*/
class ExhaustAudioPump {
    using Engine = CombustionEngine<float>;
public:
    ~ExhaustAudioPump() { stop(); }

    // Audio only. Protected timing runs never use measured-cycle replay.
    void setLiveContinuity(bool active,bool background=false) {
        standBackground=background;
        liveContinuity=active;
    }
    double replayedSeconds() const { return replayed_s.load(); }
    double queuedMilliseconds() const { return queued_ms.load(); }
    double takeMinimumQueue() { return minimum_ms.exchange(-1.); }
    std::uint64_t starvationEvents() const { return starvations.load(); }

    void setListener(spatial::Listener pose) {
        const std::scoped_lock lock(mutex);
        listener = pose;
    }
    void setPropeller(unsigned count, float hubX) {
        propellerX = hubX;
        pendingBlades = count;
    }
    void switchClick(bool paused) { audio.switchClick(); pausedClick = paused; }
    bool isPlaybackAvailable() const { return audio.isPlaybackAvailable(); }

    // Thread-safe; the audio thread reopens the device with the new buffer before its next chunk.
    void setBufferLatency(double latency_s) { audio.setBufferLatency(latency_s); }
    double getBufferLatency_s() const { return audio.getBufferLatency_s(); }

    void setTipVortexSoundEnabled(bool enabled) { audio.setTipVortexSoundEnabled(enabled); }
    bool isTipVortexSoundEnabled() const { return audio.isTipVortexSoundEnabled(); }
    void setPropwashSoundEnabled(bool enabled) { audio.setPropwashSoundEnabled(enabled); }
    bool isPropwashSoundEnabled() const { return audio.isPropwashSoundEnabled(); }

    // Render the outlet flow while retaining internal pressure for the recorder.
    void start(Engine& engine, double samplePeriod, std::array<std::size_t, 2> exhaustPipes, float hubX) {
        stop();
        audio.restartExhaust();
        if (const auto prop = engine.getPropellerParameters()) {
            pendingBlades = 0;
            audio.configurePropeller(float(prop->diameter_m), prop->bladeCount);
        }
        positions = soundPositions(*engine.getEngineLayout(), exhaustPipes, hubX);
        propellerX = hubX;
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

    void setWeatherSound(EngineAudioSynthesis::WeatherSound sound) { audio.setWeatherSound(sound); }

    std::string getError() const {
        const std::scoped_lock lock(mutex);
        return error;
    }

private:
    void run(Engine& engine) {
        AudioOutput::prioritizeMixer();
        ExhaustRadiation radiation(samplePeriod_s), other(samplePeriod_s);
        StandExhaustLoop loop(samplePeriod_s);
        bool primed=false;
        float lastRPM=0;
        std::vector<float> samples, flow, firstBank;
        const auto pressureHistorySamples = std::size_t(pressureHistoryTime_s / samplePeriod_s);
        try {
            while (!stopRequested) {
                const double queued=audio.queuedMilliseconds();
                queued_ms=queued;
                if(queued>=audio.getBufferLatency_s()*500.) primed=true;
                if(primed && queued>=0) {
                    double low=minimum_ms.load();
                    while((low<0 || queued<low) && !minimum_ms.compare_exchange_weak(low,queued)) {}
                    if(queued==0) {
                        ++starvations;
                        primed=false;
                    }
                }
                samples.clear();
                flow.clear();
                firstBank.clear();
                spatial::Listener pose;
                {
                    const std::scoped_lock lock(mutex);
                    pose = listener;
                }
                positions[spatial::propeller][0] = propellerX;
                audio.placeSources(pose, positions);
                if (engine.takeRecordedPressureSamples(samples, &flow, &firstBank) == 0) {
                    if (pausedClick.exchange(false)) audio.playPausedClick();
                    if(!liveContinuity) loop.clear();
                    else if(audio.needsBackgroundAudio() &&
                            loop.bridge(flow,firstBank,std::size_t(std::ceil(.005/samplePeriod_s)),standBackground)) {
                        replayed_s.fetch_add(flow.size()*samplePeriod_s);
                        if(firstBank.empty()) audio.synthesizeAudio(flow,samplePeriod_s,lastRPM);
                        else audio.synthesizeAudio(firstBank,samplePeriod_s,lastRPM,flow);
                    }
                    std::this_thread::sleep_for(std::chrono::milliseconds(1));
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
                audio.setPumpSpeeds(engine.pumpSoundSpeeds());
                audio.setLeaks(engine.fluidSoundState());
                audio.setPropellerOperatingPoint(engine.getDriveshaftRPM(), engine.getDriveshaftLoadPower_W());
                if (const auto blades = pendingBlades.exchange(0))
                    audio.configurePropeller(engine.getPropellerParameters()->diameter_m, blades);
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
                if (firstBank.empty()) {
                    for (float& value : flow) value = radiation.pressure_kPa(value);
                } else {
                    for (std::size_t i = 0; i < flow.size(); ++i) {
                        const float first = firstBank[i];
                        flow[i] = other.pressure_kPa(flow[i] - first);
                        firstBank[i] = radiation.pressure_kPa(first);
                    }
                }
                const float rpm = engine.getCranckshaftRPM();
                lastRPM=rpm;
                const auto magnetos = engine.getMagnetoCount();
                bool ignition = magnetos == 0;
                for (std::size_t i = 0; i < magnetos && !ignition; ++i)
                    ignition = engine.getMagnetoEnabled(i);
                audio.setCoasting(!ignition && std::abs(rpm) > 100);
                if (liveContinuity) loop.fresh(flow,firstBank,rpm);
                else loop.clear();
                if (firstBank.empty()) audio.synthesizeAudio(flow, samplePeriod_s, rpm);
                else audio.synthesizeAudio(firstBank, samplePeriod_s, rpm, flow);
            }
        } catch (const std::exception& exception) {
            const std::scoped_lock lock(mutex);
            error = std::string("Audio stopped: ") + exception.what();
        }
    }

    // Common microphone reference for all engines: 10 Pa at 1 m drives unity before dynamics.
    const EngineAudioSynthesis::Settings settings{.gain_per_kPa = 100.f};
    EngineAudioSynthesis audio{settings};
    spatial::Positions positions{};
    spatial::Listener listener;
    std::thread thread;
    std::atomic<unsigned> pendingBlades{0};
    std::atomic<float> propellerX{0};
    std::atomic<bool> pausedClick{false};
    std::atomic<bool> liveContinuity{false};
    std::atomic<bool> standBackground{false};
    std::atomic<double> replayed_s{0};
    std::atomic<double> queued_ms{-1},minimum_ms{-1};
    std::atomic<std::uint64_t> starvations{0};
    std::atomic<bool> stopRequested{false};
    double samplePeriod_s = 1e-5;   // set before the thread starts
    mutable std::mutex mutex;
    std::deque<float> recentSamples;
    std::string error;
};

/*
    Automatic audio quality lowers only the playback sampling rate as soon as the sound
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
        lowQueueFrames = 0;
    }

    // Live playback can have a healthy reserve even when physics falls
    // behind. Reopening its recorder on every physics miss discards the
    // measured exhaust cycle and can itself empty the device queue.
    int updateLive(float frameTime_s, float lowestQueueFill) {
        if (lowestQueueFill < starvingQueueFill) {
            smooth_s = 0;
            if (++lowQueueFrames < 3) return 0;
        } else {
            lowQueueFrames = 0;
        }
        return update(frameTime_s, lowestQueueFill, 0);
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
    int lowQueueFrames = 0;
    float settle_s = settleTime_s;
    float smooth_s = 0;
    float sinceChange_s = 0;
    float raiseWait_s = initialRaiseWait_s;
    bool lastChangeRaised = false;
    double previousSkipped_s = 0;
};

} // namespace SimulatorSandbox
