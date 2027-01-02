#pragma once
#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <memory>
#include <numbers>
#include <stdexcept>
#include <optional>
#include <vector>
#include "audio/atmospheric_propagation.hpp"
#include "audio/master_volume.hpp"
#include "audio/playback_seam.hpp"
#include "audio/exhaust_resampler.hpp"
#include "audio/propeller_sound.hpp"
#include "audio/starter_sound.hpp"
#include "audio/workshop_sound.hpp"
#include "audio/spatial_audio.hpp"
#include "audio/supercharger_sound.hpp"

namespace SimulatorSandbox {

// Compact acoustic monopole at 1 m: p = d(mass flow)/dt / (4 pi r).
// Average adjacent steps before differentiating: an alternating solver residual
// cancels exactly, even when the real-time governor changes the sample rate.
// Three low-pass poles leave a 12 dB/octave roll-off after differentiation.
class ExhaustRadiation {
public:
    explicit ExhaustRadiation(double dt)
        : alpha(-std::expm1(-2 * std::numbers::pi * 1200 * dt)),
          scale(1 / (4 * std::numbers::pi * 1000 * dt)) {
        if (!(dt > 0) || !std::isfinite(dt)) throw std::invalid_argument("Invalid exhaust sample period");
    }

    float pressure_kPa(double flow_kg_s) {
        if (!primed) {
            previous = first = second = third = flow_kg_s;
            primed = true;
        }
        first += alpha * (0.5 * (flow_kg_s + previous) - first);
        previous = flow_kg_s;
        second += alpha * (first - second);
        const double change = alpha * (second - third);
        third += change;
        return float(change * scale);
    }

private:
    double alpha, scale, previous = 0, first = 0, second = 0, third = 0;
    bool primed = false;
};

/*
    Blocking 16-bit stereo PCM output on the default audio device. The platform backends (WinMM on Windows, ALSA on
    Linux, silent elsewhere) live in engine_audio_output.cpp, so no system audio header (windows.h,
    alsa/asoundlib.h) leaks into the simulation code.
*/
class AudioOutput {
public:
    AudioOutput(unsigned sampleRate_Hz, double bufferLatency_s);
    ~AudioOutput();
    AudioOutput(const AudioOutput&) = delete;
    AudioOutput& operator=(const AudioOutput&) = delete;

    // Across all devices, including the workshop mix and reopened streams.
    static std::uint64_t underruns();
    static void measurePlayback(bool enabled);
    // Call once on a dedicated, blocking playback thread only.
    static void prioritizeMixer();
    void restartStream() { seam.restart(); }

    bool isOpen() const;
    // Count and queue levels are stereo frames (two interleaved samples per frame).
    // Queues the samples; blocks while the device already holds about bufferLatency_s of audio. Playback waits
    // until getTargetQueuedSamples are queued, and again after the device ran dry, so it does not stutter.
    // Applies the application master gain in place before handing frames to the device.
    void write(std::int16_t* samples, std::size_t count);

    // Samples queued but not yet played, and the backend's priming level.
    std::size_t getQueuedSamples() const;
    std::size_t getTargetQueuedSamples() const;

private:
    struct Implementation;
    std::unique_ptr<Implementation> implementation;
    MasterVolume master;
    PlaybackSeam seam;
};

/*
    Turns the simulated exhaust pressure into sound and plays it on the default audio device.

    The exhaust pressure (kPa, one sample per simulation step) is DC-blocked so only the pressure pulses remain,
    low-pass filtered against aliasing and resampled from the simulation rate to the output rate.
    Live playback spatializes each exhaust bank and mechanical source independently, then applies
    linked compression, adds the workshop voices and room returns, and limits both ears together.
    The mono analysis path retains the standalone atmospheric propagation model.

    Audio is timed in simulated time: playback blocks while the device queue is full, which keeps a
    faster-than-real-time simulation in sync with the sound. The device queue is a jitter buffer; the playback
    speed is nudged by at most maximumRateCorrection to keep it at its target level, which absorbs the drift
    between the simulation clock and the sound card clock. A simulation that falls further behind leaves gaps.
    When no audio device can be opened the samples are synthesized but discarded, so the simulation still runs.
*/
class EngineAudioSynthesis {
public:
    struct Settings {
        unsigned sampleRate_Hz = 48000;
        float gain_per_kPa = 0.4f;              // drive: amplitude per kPa of exhaust pressure pulse into the effects
        float highPassCutoff_Hz = 40.0f;        // removes the mean exhaust pressure

        // A close listener should hear mostly direct sound. Do not normalize
        // a distant wall up to the level of a second, delayed engine.
        bool enableAtmosphere = true;
        AtmosphericPropagation::Settings atmosphere{.listenerDistance_m = 2.5f, .limitEchoBoost = true};

        // Propeller aeroacoustics; silent until setPropellerOperatingPoint reports a turning propeller.
        bool enablePropeller = true;
        PropellerSound::Settings propeller;

        // Inertia starter whine and clutch slip; silent until setStarterOperatingPoint reports a spinning flywheel.
        bool enableStarter = true;
        StarterSound::Settings starter;

        // Supercharger whine and clutch slip; silent until setSuperchargerOperatingPoint reports turning impellers.
        bool enableSupercharger = true;
        SuperchargerSound::Settings supercharger;

        bool enableCompressor = true;
        // Slow "glue" compressor on the RMS level: it rides the overall loudness instead of every exhaust pulse.
        float compressorThreshold_dBFS = -10;   // RMS level above which the gain is reduced
        float compressorRatio = 1.2f;              // input dB per output dB above the threshold
        float compressorKnee_dB = 8;            // soft knee width around the threshold
        float compressorRms_s = 0.05f;          // averaging time of the level detector
        float compressorAttack_s = 0.05f;
        float compressorRelease_s = 2.2f;
        float compressorMakeup_dB = 0;          // gain after the compression; headroom against DAC distortion

        float limiterCeiling_dBFS = -1;         // no output sample exceeds this level (at full volume)
        float limiterLookahead_s = 0.005f;      // the gain is lowered smoothly over this time before a peak
        float limiterRelease_s = 1.5f;

        double bufferLatency_s = 0.1;           // audio queued on the device ahead of the playback position
        bool enablePlayback = true;             // false: synthesize only (e.g. for tests or offline rendering)
    };

    EngineAudioSynthesis() : EngineAudioSynthesis(Settings{}) {}

    explicit EngineAudioSynthesis(const Settings& settings) : settings(settings) {
        const auto positive = [](double value) { return std::isfinite(value) && value > 0; };
        if (settings.sampleRate_Hz == 0 || !positive(settings.bufferLatency_s) || !(settings.highPassCutoff_Hz >= 0)
            || !std::isfinite(settings.gain_per_kPa)
            || !(settings.compressorRatio >= 1)
            || !(settings.compressorKnee_dB >= 0) || !positive(settings.compressorAttack_s)
            || !positive(settings.compressorRelease_s) || !positive(settings.compressorRms_s)
            || !std::isfinite(settings.compressorThreshold_dBFS)
            || !std::isfinite(settings.compressorMakeup_dB) || !(settings.limiterCeiling_dBFS <= 0)
            || !positive(settings.limiterRelease_s) || !positive(settings.limiterLookahead_s)
            || !(settings.limiterLookahead_s <= 0.1f)) {
            throw std::invalid_argument("Invalid audio synthesis settings");
        }
        volumeRampPerSample = 1.0 - std::exp(-1.0 / (volumeRampTime_s * settings.sampleRate_Hz));
        configureDynamics();
        if (settings.enableAtmosphere) {
            atmosphere.emplace(settings.atmosphere, double(settings.sampleRate_Hz));
        }
        if (settings.enablePropeller) {
            propeller.emplace(settings.propeller, double(settings.sampleRate_Hz));
        }
        if (settings.enableStarter) {
            starter.emplace(settings.starter, double(settings.sampleRate_Hz));
        }
        if (settings.enableSupercharger) {
            supercharger.emplace(settings.supercharger, double(settings.sampleRate_Hz));
        }
        requestedBufferLatency_s.store(settings.bufferLatency_s, std::memory_order_relaxed);
        openOutput();
    }

    EngineAudioSynthesis(const EngineAudioSynthesis&) = delete;
    EngineAudioSynthesis& operator=(const EngineAudioSynthesis&) = delete;

    // Called on the mixer thread between blocks. No locks or allocations in the sample loop.
    void placeSources(const spatial::Listener& listener, spatial::Positions positions) {
        positions[spatial::contact] = listener.switches;
        if (voices.empty()) {
            voices.reserve(spatial::sourceCount);
            for (int i = 0; i < spatial::sourceCount; ++i) voices.emplace_back(settings.sampleRate_Hz);
            room.emplace(settings.sampleRate_Hz);
        }
        for (int i = 0; i < spatial::sourceCount; ++i) voices[i].place(listener, positions[i]);
    }

    // Converts one chunk of exhaust pressure samples (kPa, sampled every deltat seconds) to sound and plays it.
    void synthesizeAudio(const std::vector<float>& exhaustPressureBuffer, double deltat,
                         std::optional<double> crankshaftRPM = std::nullopt,
                         const std::vector<float>& secondBank = {}) {
        const double requestedLatency_s = requestedBufferLatency_s.load(std::memory_order_relaxed);
        if (requestedLatency_s != settings.bufferLatency_s) {
            changeBufferLatency(requestedLatency_s);
        }
        // Correct clock drift directly in the exhaust conversion. Do not
        // interpolate the finished mix a second time (which also modulated
        // the pitch and treble of locally synthesized sounds).
        if (output && !exhaustPressureBuffer.empty()) recordQueueFill();
        const double step = output ? playbackStep(exhaustPressureBuffer.size() * deltat) : 1.0;
        if (voices.empty()) placeSources({}, {});
        const auto& samples = render(exhaustPressureBuffer, deltat, crankshaftRPM, step, true, secondBank);
        if (!output || samples.empty()) return;
        pcmChunk.resize(samples.size());
        std::transform(samples.begin(), samples.end(), pcmChunk.begin(), toPcm);
        output->write(pcmChunk.data(), pcmChunk.size() / 2);
    }

    // A shutdown is not a request for automatic gain makeup on the
    // windmilling engine. Still allow more attenuation to protect peaks.
    void setCoasting(bool value) { coasting = value; }

    void switchClick() { pendingClick.store(true); }
    void setLeaks(const std::array<FluidInventory, 2>& fluids) { workshop.setLeaks(fluids); }
    void setPumpSpeeds(WorkshopSound::Speeds speeds) { workshop.setSpeeds(speeds); }

    struct WeatherSound {
        float groundRain = 0;
        float roofRain = 0;
    };
    // Called by the application thread; the mixer reads only atomics in its
    // sample loop. Roof rain is intentionally brighter and slightly louder so
    // it remains identifiable from the ground impact sound.
    void setWeatherSound(WeatherSound sound) {
        weatherGroundRain.store(std::clamp(sound.groundRain, 0.0f, 1.0f), std::memory_order_relaxed);
        weatherRoofRain.store(std::clamp(sound.roofRain, 0.0f, 1.0f), std::memory_order_relaxed);
    }

    // A paused solver produces no exhaust chunks. Play a contact without
    // advancing the engine voices or leaving it stuck in the device prebuffer.
    void playPausedClick() {
        if (!output || !pendingClick.exchange(false)) return;
        workshop.click();
        if (voices.empty()) placeSources({}, {});
        const auto frames = output->getTargetQueuedSamples() + settings.sampleRate_Hz / 12;
        pcmChunk.resize(2 * frames);
        const float amplitude = volume.load();
        for (std::size_t i = 0; i < frames; ++i) {
            const auto click = voices[spatial::contact].process(float(workshop.contact(1.0 / settings.sampleRate_Hz)));
            pcmChunk[2*i] = toPcm(amplitude * click.left);
            pcmChunk[2*i+1] = toPcm(amplitude * click.right);
        }
        output->write(pcmChunk.data(), pcmChunk.size() / 2);
    }

    // Called with playback worker stopped before switching engines or rates.
    void smoothBoundary() { if(output) output->restartStream(); }
    void restartExhaust() {
        smoothBoundary();
        voices.clear();
        workshop = WorkshopSound{};
        room.reset();
        coasting = false;
        inputInterval_s = 0;
        queueError = 0;
    }

    // Signal processing only: returns the output-rate samples (in [-1, 1]) produced by this chunk without playing them.
    const std::vector<float>& synthesizeSamples(const std::vector<float>& exhaustPressureBuffer, double deltat,
                                               std::optional<double> crankshaftRPM = std::nullopt) {
        return render(exhaustPressureBuffer, deltat, crankshaftRPM, 1.0);
    }

    // Interleaved binaural frames for offline monitoring and tests.
    const std::vector<float>& synthesizeStereoSamples(const std::vector<float>& pressure, double dt,
                                                      const std::vector<float>& second = {}) {
        if (voices.empty()) placeSources({}, {});
        return render(pressure, dt, std::nullopt, 1, true, second);
    }

private:
    const std::vector<float>& render(const std::vector<float>& exhaustPressureBuffer, double deltat,
                                     std::optional<double> crankshaftRPM, double step, bool stereo = false,
                                     const std::vector<float>& second = {}) {
        if (!second.empty() && second.size() != exhaustPressureBuffer.size())
            throw std::invalid_argument("Exhaust banks must share the same sample clock");
        if (!(deltat > 0) || !std::isfinite(deltat)) {
            throw std::invalid_argument("The sample interval must be positive");
        }
        if (deltat != inputInterval_s) {
            configureFilters(deltat);
        }
        const double outputInterval_s = step / settings.sampleRate_Hz;
        if (pendingClick.exchange(false)) workshop.click();
        const double targetVolume = volume.load(std::memory_order_relaxed);
        if (!volumePrimed) {
            appliedVolume = targetVolume;
            volumePrimed = true;
        }
        synthesized.clear();
        if (propeller) {
            propeller->setOperatingPoint(propellerRPM.load(std::memory_order_relaxed),
                                         propellerPower_W.load(std::memory_order_relaxed));
            propeller->setTipVortexEnabled(tipVortexEnabled.load(std::memory_order_relaxed));
            propeller->setPropwashEnabled(propwashEnabled.load(std::memory_order_relaxed));
        }
        if (starter) {
            const auto point = starterPoint.load(std::memory_order_relaxed);
            starter->setOperatingPoint(point.flywheelRPM, point.motorRunning, point.meshed, point.loadFraction,
                                       point.slipSpeed_rad_s, point.slipPower_W);
        }
        if (supercharger) {
            const auto point = superchargerPoint.load(std::memory_order_relaxed);
            supercharger->setOperatingPoint(point.impellerRPM, point.gasPower_W, point.slipPower_W);
        }
        // The stationary gas solver still fluctuates. Track its pressure without driving the exhaust filter,
        // so real cranking starts without a step and any existing filter tail can decay normally.
        const bool exhaustActive = !crankshaftRPM || std::abs(*crankshaftRPM) >= 1.0;
        for (std::size_t i = 0; i < exhaustPressureBuffer.size(); ++i) {
            banks[0].push(exhaustPressureBuffer[i], highPassCoefficient, exhaustActive);
            if (!second.empty()) banks[1].push(second[i], highPassCoefficient, exhaustActive);
            while (timeUntilNextOutput_s < deltat) {
                const double phase = timeUntilNextOutput_s / deltat;
                const double value = banks[0].read(phase, transition);
                const double other = second.empty() ? 0 : banks[1].read(phase, transition);
                transition = std::max(0.0, transition - transitionStep);
                appliedVolume += (targetVolume - appliedVolume) * volumeRampPerSample;
                if (stereo) {
                    const auto ears = spatialSample(value, other);
                    synthesized.push_back(float(appliedVolume * ears.left));
                    synthesized.push_back(float(appliedVolume * ears.right));
                } else {
                    synthesized.push_back(float(appliedVolume * processOutputSample(value)));
                }
                timeUntilNextOutput_s += outputInterval_s;
            }
            timeUntilNextOutput_s -= deltat;
        }
        return synthesized;
    }

public:
    // True when samples are actually sent to an audio device.
    bool isPlaybackAvailable() const { return output != nullptr; }

    /*
        Output volume as a linear amplitude factor in [0, 1], applied after the limiter, so the output never exceeds
        the limiter ceiling. May be called from any thread while another one synthesizes; changes are ramped over
        about 20 ms so they do not click.
    */
    void setVolume(float newVolume) {
        if (!(newVolume >= 0.0f && newVolume <= 1.0f)) {
            throw std::invalid_argument("The volume must be in [0, 1]");
        }
        volume.store(newVolume, std::memory_order_relaxed);
    }

    float getVolume() const { return volume.load(std::memory_order_relaxed); }

    /*
        Audio queued on the device ahead of the playback position (s). A longer buffer rides out hiccups of the
        simulation and of the operating system without stuttering, at the cost of the sound lagging the controls.
        May be called from any thread; the synthesizing thread reopens the device with the new buffer before its
        next chunk (a short gap while the old queue plays out and the new one is primed).
    */
    void setBufferLatency(double latency_s) {
        if (!(std::isfinite(latency_s) && latency_s >= minimumBufferLatency_s && latency_s <= maximumBufferLatency_s)) {
            throw std::invalid_argument("The audio buffer latency must be between 10 ms and 2 s");
        }
        requestedBufferLatency_s.store(latency_s, std::memory_order_relaxed);
    }

    double getBufferLatency_s() const { return requestedBufferLatency_s.load(std::memory_order_relaxed); }

    static constexpr double minimumBufferLatency_s = 0.01;
    static constexpr double maximumBufferLatency_s = 2.0;
    static constexpr double maximumRateCorrection = 0.01;   // playback speed deviation, about 17 cents at most

    // Called on the mixer thread between blocks, or while the worker is stopped.
    void configurePropeller(float diameter_m, unsigned blades) {
        if (!propeller || (settings.propeller.diameter_m == diameter_m && settings.propeller.bladeCount == blades)) return;
        settings.propeller.diameter_m = diameter_m;
        settings.propeller.bladeCount = blades;
        propeller.emplace(settings.propeller, double(settings.sampleRate_Hz));
    }

    /*
        Propeller speed (rpm) and the shaft power it absorbs (W), which drive the propeller sound. May be called from
        any thread; the next synthesized chunk picks them up and the sound glides to them.
    */
    void setPropellerOperatingPoint(float rpm, float absorbedPower_W) {
        propellerRPM.store(rpm, std::memory_order_relaxed);
        propellerPower_W.store(absorbedPower_W, std::memory_order_relaxed);
    }

    // Inertia starter state driving its sound (see StarterSound::setOperatingPoint).
    struct StarterOperatingPoint {
        float flywheelRPM = 0;
        bool motorRunning = false;
        bool meshed = false;
        float loadFraction = 0;
        float slipSpeed_rad_s = 0;
        float slipPower_W = 0;
    };

    // May be called from any thread; the next synthesized chunk picks it up and the sound glides to it.
    void setStarterOperatingPoint(const StarterOperatingPoint& point) {
        starterPoint.store(point, std::memory_order_relaxed);
    }

    // Supercharger state driving its sound (see SuperchargerSound::setOperatingPoint).
    struct SuperchargerOperatingPoint {
        float impellerRPM = 0;
        float gasPower_W = 0;
        float slipPower_W = 0;
    };

    // May be called from any thread; the next synthesized chunk picks it up and the sound glides to it.
    void setSuperchargerOperatingPoint(const SuperchargerOperatingPoint& point) {
        superchargerPoint.store(point, std::memory_order_relaxed);
    }

    // Switch the propeller sound sources on and off from any thread; they fade in and out over 50 ms.
    void setTipVortexSoundEnabled(bool enabled) { tipVortexEnabled.store(enabled, std::memory_order_relaxed); }
    bool isTipVortexSoundEnabled() const { return tipVortexEnabled.load(std::memory_order_relaxed); }
    void setPropwashSoundEnabled(bool enabled) { propwashEnabled.store(enabled, std::memory_order_relaxed); }
    bool isPropwashSoundEnabled() const { return propwashEnabled.load(std::memory_order_relaxed); }

    /*
        Lowest fill of the device queue (queued samples / the primed level) seen since the previous call, from
        any thread; infinity when nothing was played meanwhile. Near 0 the device is about to run dry and the sound
        stutters: the samples arrive slower than they play, the simulation cannot keep up with real time.
    */
    float takeLowestQueueFill() {
        return lowestQueueFill.exchange(std::numeric_limits<float>::infinity(), std::memory_order_relaxed);
    }

    // Mixer thread only. Keep some room for the fresh samples that follow
    // a replayed cycle. A closed device needs no extra samples.
    bool needsBackgroundAudio() const {
        return output && output->getQueuedSamples()*4 < output->getTargetQueuedSamples()*3;
    }
    double queuedMilliseconds() const {
        return output ? 1000.*output->getQueuedSamples()/settings.sampleRate_Hz : -1.;
    }

    // Current compressor gain reduction in dB (0 or negative); read it from the synthesizing thread.
    double getCompressorGainReduction_dB() const { return compressorGainReduction_dB; }

    double getLimiterGain() const { return limiterGain; }

    const Settings& getSettings() const { return settings; }

private:
    void recordQueueFill() {
        const float fill = float(output->getQueuedSamples())
                           / float(std::max<std::size_t>(output->getTargetQueuedSamples(), 1));
        float lowest = lowestQueueFill.load(std::memory_order_relaxed);
        while (fill < lowest && !lowestQueueFill.compare_exchange_weak(lowest, fill, std::memory_order_relaxed)) {
        }
    }

    // Input samples per output sample for the next chunk, from the smoothed relative error of the queue level.
    double playbackStep(double duration_s) {
        constexpr double gain = 0.02;            // speed change per relative queue error
        constexpr double smoothingTime_s = 0.5;  // the queue level saw-tooths with every device block
        const double target = double(output->getTargetQueuedSamples());
        const double error = (double(output->getQueuedSamples()) - target) / target;
        queueError += (error - queueError)
                      * (1.0 - std::exp(-duration_s / smoothingTime_s));
        return 1.0 + std::clamp(gain * queueError, -maximumRateCorrection, maximumRateCorrection);
    }

    void openOutput() {
        if (!settings.enablePlayback) {
            return;
        }
        output = std::make_unique<AudioOutput>(settings.sampleRate_Hz, settings.bufferLatency_s);
        if (!output->isOpen()) {
            output.reset();
        }
    }

    // Plays out the queue and reopens the device with the new buffer.
    void changeBufferLatency(double latency_s) {
        output.reset();
        settings.bufferLatency_s = latency_s;
        queueError = 0;
        openOutput();
    }

    void configureDynamics() {
        const double rate = settings.sampleRate_Hz;
        compressorAttack = 1 - std::exp(-1 / (settings.compressorAttack_s * rate));
        compressorRelease = 1 - std::exp(-1 / (settings.compressorRelease_s * rate));
        compressorRmsRate = 1 - std::exp(-1 / (settings.compressorRms_s * rate));
        limiterReleaseRate = 1 - std::exp(-1 / (settings.limiterRelease_s * rate));
        limiterCeiling = std::pow(10.0, settings.limiterCeiling_dBFS / 20.0);
        const std::size_t window = static_cast<std::size_t>(std::lround(settings.limiterLookahead_s * rate)) + 1;
        limiterSamples.assign(window, 0.0);
        limiterRight.assign(window, 0.0);
        limiterRequiredGains.assign(window, 1.0);
        limiterWindowMinimums.assign(window, 1.0);
        limiterMinimumSum = double(window);
        makeupGain = std::pow(10.0, settings.compressorMakeup_dB / 20.0);
    }

    // Static soft-knee compressor curve: gain change in dB (<= 0) for an input level in dBFS.
    double compressorCurve_dB(double level_dBFS) const {
        const double over = level_dBFS - settings.compressorThreshold_dBFS;
        const double knee = settings.compressorKnee_dB;
        const double slope = 1 / settings.compressorRatio - 1;
        if (2 * over <= -knee) {
            return 0;
        }
        if (2 * over < knee) {
            return slope * (over + knee / 2) * (over + knee / 2) / (2 * knee);
        }
        return slope * over;
    }

    // One output rate sample through drive, propeller sound, atmospheric propagation, compressor
    // and peak limiter.
    double processOutputSample(double pulse_kPa) {
        double sample = std::isfinite(pulse_kPa) ? settings.gain_per_kPa * pulse_kPa : 0.0;
        if (propeller) {
            sample += propeller->process();
        }
        if (starter) {
            sample += starter->process();
        }
        if (supercharger) {
            sample += supercharger->process();
        }
        if (atmosphere) {
            sample = atmosphere->process(sample);
        }
        sample += weatherSample();
        sample *= compressionGain(sample * sample);
        sample = limit(sample + workshop.process(1.0 / settings.sampleRate_Hz));
        return std::isfinite(sample) ? sample : 0.0;
    }

    double compressionGain(double energy) {
        if (!settings.enableCompressor) return 1;
        compressorMeanSquare += (energy - compressorMeanSquare) * compressorRmsRate;
        const double level_dBFS = 10 * std::log10(std::max(compressorMeanSquare, 1e-18));
        const double target_dB = compressorCurve_dB(level_dBFS);
        const double rate = target_dB < compressorGainReduction_dB ? compressorAttack
                                                                  : (coasting ? 0 : compressorRelease);
        compressorGainReduction_dB += (target_dB - compressorGainReduction_dB) * rate;
        return std::pow(10.0, compressorGainReduction_dB / 20) * makeupGain;
    }

    spatial::Stereo spatialSample(double first, double second) {
        spatial::Stereo mix;
        const auto add = [&](int id, double value) {
            mix += voices[id].process(std::isfinite(value) ? float(value) : 0.f);
        };
        add(spatial::exhaustA, first * settings.gain_per_kPa);
        add(spatial::exhaustB, second * settings.gain_per_kPa);
        if (propeller) add(spatial::propeller, propeller->process());
        if (starter) add(spatial::starter, starter->process());
        if (supercharger) add(spatial::blower, supercharger->process());
        // Link both ears, so gain reduction never moves the apparent source.
        const float gain = float(compressionGain(.5 * (mix.left * mix.left + mix.right * mix.right)));
        mix.left *= gain;
        mix.right *= gain;
        const double dt = 1.0 / settings.sampleRate_Hz;
        const auto pumps = workshop.pumps(dt);
        for (int i = 0; i < int(pumps.size()); ++i) add(spatial::boost + i, pumps[i]);
        add(spatial::contact, workshop.contact(dt));
        add(spatial::oilSpray, workshop.leak(0, dt));
        add(spatial::coolantSpray, workshop.leak(1, dt));
        const double rain = weatherSample();
        mix.left += float(rain * 0.85);
        mix.right += float(rain * 1.05);
        if (settings.enableAtmosphere) mix = room->process(mix);
        mix.left = float(limit(mix.left, &mix.right));
        return mix;
    }

    double weatherSample() {
        weatherNoiseState = weatherNoiseState * 1664525U + 1013904223U;
        const float white = float((weatherNoiseState >> 8) & 0xffffU) / 32767.5f - 1.0f;
        const float ground = weatherGroundRain.load(std::memory_order_relaxed);
        const float roof = weatherRoofRain.load(std::memory_order_relaxed);
        weatherGroundFilter += (white - weatherGroundFilter) * 0.055f;
        weatherRoofFilter += (white - weatherRoofFilter) * 0.34f;
        const float groundSound = weatherGroundFilter * ground * 0.022f;
        const float roofSound = weatherRoofFilter * roof * 0.055f;
        return groundSound + roofSound;
    }

    /*
        Look-ahead peak limiter. The signal is delayed by the window (limiterLookahead_s). The gain is the moving
        average, over the window, of the window minimum of the gain each sample requires. Every minimum in that
        average already covers the delayed sample, so the gain never exceeds what that sample requires: no output
        sample exceeds the ceiling. Unlike an instant-attack limiter, the gain falls smoothly before the peak
        arrives instead of flattening its top, which sounds like clipping. It then recovers over limiterRelease_s.
    */
    double limit(double sample, float* right = nullptr) {
        const std::size_t window = limiterSamples.size();
        const double magnitude = std::max(std::abs(sample), right ? std::abs(double(*right)) : 0.0);
        if (right) limiterRight[limiterIndex] = *right;
        // Quadratic soft knee: unity slope at 80% of ceiling, zero slope at 120%.
        // Shape the linked gain demand, never clip the individual channel waveforms.
        const double knee = 0.2 * limiterCeiling;
        const double excess = magnitude - (limiterCeiling - knee);
        const double required = excess <= 0 ? 1.0 : excess >= 2 * knee ? limiterCeiling / magnitude
                                : 1.0 - excess * excess / (4 * knee * magnitude);
        if (required < 1) {
            limiterActiveSamples = window;
        }
        limiterSamples[limiterIndex] = sample;
        limiterRequiredGains[limiterIndex] = required;
        const double minimum = limiterActiveSamples > 0
            ? *std::min_element(limiterRequiredGains.begin(), limiterRequiredGains.end()) : 1.0;
        limiterActiveSamples -= limiterActiveSamples > 0 ? 1 : 0;
        limiterMinimumSum += minimum - limiterWindowMinimums[limiterIndex];
        limiterWindowMinimums[limiterIndex] = minimum;
        limiterIndex = (limiterIndex + 1) % window;
        if (limiterIndex == 0) {
            // Resum once per window so rounding errors of the running sum cannot accumulate.
            limiterMinimumSum = 0;
            for (const double value : limiterWindowMinimums) {
                limiterMinimumSum += value;
            }
        }
        const double target = limiterMinimumSum / double(window);
        limiterGain = target < limiterGain ? target : limiterGain + (target - limiterGain) * limiterReleaseRate;
        // The oldest sample in the window is the delayed output; the min guards the running sum's rounding.
        const double linked = std::min(limiterGain, limiterRequiredGains[limiterIndex]);
        if (right) *right = float(limiterRight[limiterIndex] * linked);
        return limiterSamples[limiterIndex] * linked;
    }

    void configureFilters(double deltat) {
        // Solver time may change under load. Keep the output clock, but do
        // not interpret old filter history at the new rate or jump to zero.
        for (auto& bank : banks) bank.configure(1.0 / deltat, settings.sampleRate_Hz);
        transition = hasRendered ? 1.0 : 0.0;
        transitionStep = 1.0 / (.006 * settings.sampleRate_Hz);
        hasRendered = true;
        highPassCoefficient = 1.0 / (1.0 + 2.0 * std::numbers::pi * settings.highPassCutoff_Hz * deltat);
        inputInterval_s = deltat;
    }

    static std::int16_t toPcm(float sample) {
        return static_cast<std::int16_t>(std::lround(std::clamp(sample, -1.0f, 1.0f) * 32767.0f));
    }

    Settings settings;
    std::atomic<double> requestedBufferLatency_s{0.1};
    std::atomic<float> lowestQueueFill{std::numeric_limits<float>::infinity()};
    std::unique_ptr<AudioOutput> output;
    std::vector<std::int16_t> pcmChunk;
    double queueError = 0;
    std::vector<float> synthesized;

    double inputInterval_s = 0;
    double highPassCoefficient = 1;
    struct Bank {
        ExhaustResampler resampler;
        double previous = 0, highPass = 0, last = 0, from = 0;
        bool primed = false;
        void configure(double inputRate, double outputRate) {
            from = last;
            primed = false;
            highPass = 0;
            resampler.configure(inputRate, outputRate);
        }
        void push(double x, double coefficient, bool active) {
            if (!primed) previous = x;
            primed = true;
            highPass = coefficient * (active ? highPass + x - previous : highPass);
            previous = x;
            resampler.push(highPass);
        }
        double read(double phase, double transition) {
            const double value = resampler.at(phase);
            return last = value + transition * (from - value);
        }
    };
    std::array<Bank, 2> banks;
    std::vector<spatial::Voice> voices;
    std::optional<spatial::Room> room;
    bool hasRendered = false;
    double transition = 0, transitionStep = 0;
    double timeUntilNextOutput_s = 0;

    std::optional<AtmosphericPropagation> atmosphere;
    WorkshopSound workshop;
    std::atomic<bool> pendingClick{false};
    std::optional<PropellerSound> propeller;
    std::optional<StarterSound> starter;
    std::atomic<StarterOperatingPoint> starterPoint{};
    std::optional<SuperchargerSound> supercharger;
    std::atomic<SuperchargerOperatingPoint> superchargerPoint{};
    std::atomic<float> propellerRPM{0.0f};
    std::atomic<float> propellerPower_W{0.0f};
    std::atomic<bool> tipVortexEnabled{true};
    std::atomic<bool> propwashEnabled{true};
    std::atomic<float> weatherGroundRain{0};
    std::atomic<float> weatherRoofRain{0};
    std::uint32_t weatherNoiseState = 0x4d595df4U;
    float weatherGroundFilter = 0;
    float weatherRoofFilter = 0;

    bool coasting = false;
    double compressorAttack = 1;
    double compressorRelease = 1;
    double compressorRmsRate = 1;
    double compressorMeanSquare = 0;
    double compressorGainReduction_dB = 0;
    double makeupGain = 1;
    double limiterCeiling = 1;
    double limiterReleaseRate = 1;
    std::vector<double> limiterSamples{0.0}, limiterRight{0.0};
    std::vector<double> limiterRequiredGains{1.0};
    std::vector<double> limiterWindowMinimums{1.0};
    std::size_t limiterIndex = 0;
    std::size_t limiterActiveSamples = 0;   // samples until the last gain below 1 leaves the window
    double limiterMinimumSum = 1;
    double limiterGain = 1;

    static constexpr double volumeRampTime_s = 0.02;
    std::atomic<float> volume{1.0f};
    double appliedVolume = 1;
    double volumeRampPerSample = 1;
    bool volumePrimed = false;
};

} // namespace SimulatorSandbox
