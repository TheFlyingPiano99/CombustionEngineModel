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
#include "atmospheric_propagation.hpp"
#include "propeller_sound.hpp"
#include "starter_sound.hpp"
#include "supercharger_sound.hpp"

// Compact acoustic monopole at 1 m: p = d(mass flow)/dt / (4 pi r).
// Smooth the solver's step changes before differentiating. Two low-pass poles
// leave a falling high-frequency response, rather than amplifying step noise.
class ExhaustRadiation {
public:
    explicit ExhaustRadiation(double dt)
        : alpha(-std::expm1(-2 * std::numbers::pi * 1200 * dt)),
          scale(1 / (4 * std::numbers::pi * 1000 * dt)) {
        if (!(dt > 0) || !std::isfinite(dt)) throw std::invalid_argument("Invalid exhaust sample period");
    }

    float pressure_kPa(double flow_kg_s) {
        if (!primed) {
            first = second = flow_kg_s;
            primed = true;
        }
        first += alpha * (flow_kg_s - first);
        const double change = alpha * (first - second);
        second += change;
        return float(change * scale);
    }

private:
    double alpha, scale, first = 0, second = 0;
    bool primed = false;
};

/*
    Blocking 16-bit mono PCM output on the default audio device. The platform backends (WinMM on Windows, ALSA on
    Linux, silent elsewhere) live in engine_audio_output.cpp, so no system audio header (windows.h,
    alsa/asoundlib.h) leaks into the simulation code.
*/
class AudioOutput {
public:
    AudioOutput(unsigned sampleRate_Hz, double bufferLatency_s);
    ~AudioOutput();
    AudioOutput(const AudioOutput&) = delete;
    AudioOutput& operator=(const AudioOutput&) = delete;

    bool isOpen() const;
    // Queues the samples; blocks while the device already holds about bufferLatency_s of audio. Playback waits
    // until getTargetQueuedSamples are queued, and again after the device ran dry, so it does not stutter.
    void write(const std::int16_t* samples, std::size_t count);

    // Samples queued but not yet played, and the level the queue is primed to (a jitter buffer around 60 % full).
    std::size_t getQueuedSamples() const;
    std::size_t getTargetQueuedSamples() const;

private:
    struct Implementation;
    std::unique_ptr<Implementation> implementation;
};

/*
    Turns the simulated exhaust pressure into sound and plays it on the default audio device.

    The exhaust pressure (kPa, one sample per simulation step) is DC-blocked so only the pressure pulses remain,
    low-pass filtered against aliasing and resampled from the simulation rate to the output rate. The output rate
    signal chain is:

        pulse * gain_per_kPa -> exhaust pipe resonance + propeller and starter sound -> atmospheric propagation
            -> compressor
            -> peak limiter -> volume

    The atmospheric propagation (AtmosphericPropagation) carries the sound outdoors to a listener on an airfield:
    ground reflection, echoes from a hangar, buildings, a tree line and hills, a diffuse scattered tail, air
    absorption and wind turbulence. The compressor evens out the loudness, and the limiter guarantees that no sample
    exceeds limiterCeiling_dBFS, whatever the engine does, before the volume (at most 1) scales it down.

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

        // Outdoor surroundings; atmosphere.wetMix is the RMS fraction of reflected sound (0.4: 60 % direct, 40 % reflected).
        bool enableAtmosphere = true;
        AtmosphericPropagation::Settings atmosphere{.listenerDistance_m = 2.5f};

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
        float compressorThreshold_dBFS = -14;   // RMS level above which the gain is reduced
        float compressorRatio = 2;              // input dB per output dB above the threshold
        float compressorKnee_dB = 8;            // soft knee width around the threshold
        float compressorRms_s = 0.05f;          // averaging time of the level detector
        float compressorAttack_s = 0.05f;
        float compressorRelease_s = 0.8f;
        float compressorMakeup_dB = 0;          // gain after the compression; headroom against DAC distortion

        float limiterCeiling_dBFS = -1;         // no output sample exceeds this level (at full volume)
        float limiterLookahead_s = 0.005f;      // the gain is lowered smoothly over this time before a peak
        float limiterRelease_s = 0.05f;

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

    // Converts one chunk of exhaust pressure samples (kPa, sampled every deltat seconds) to sound and plays it.
    void synthesizeAudio(const std::vector<float>& exhaustPressureBuffer, double deltat,
                         std::optional<double> crankshaftRPM = std::nullopt) {
        const double requestedLatency_s = requestedBufferLatency_s.load(std::memory_order_relaxed);
        if (requestedLatency_s != settings.bufferLatency_s) {
            changeBufferLatency(requestedLatency_s);
        }
        const auto& samples = synthesizeSamples(exhaustPressureBuffer, deltat, crankshaftRPM);
        if (!output || samples.empty()) {
            return;
        }
        // Linear interpolation at a step of (almost) one sample: the stream is read slightly faster while the
        // queue is above its target and slightly slower below it.
        recordQueueFill();
        const double step = playbackStep(samples.size());
        pcmChunk.clear();
        for (float sample : samples) {
            while (resamplePosition < 1.0) {
                pcmChunk.push_back(toPcm(resamplePrevious + (sample - resamplePrevious) * float(resamplePosition)));
                resamplePosition += step;
            }
            resamplePosition -= 1.0;
            resamplePrevious = sample;
        }
        output->write(pcmChunk.data(), pcmChunk.size());
    }

    // Signal processing only: returns the output-rate samples (in [-1, 1]) produced by this chunk without playing them.
    const std::vector<float>& synthesizeSamples(const std::vector<float>& exhaustPressureBuffer, double deltat,
                                               std::optional<double> crankshaftRPM = std::nullopt) {
        if (!(deltat > 0)) {
            throw std::invalid_argument("The sample interval must be positive");
        }
        if (deltat != inputInterval_s) {
            configureFilters(deltat);
        }
        const double outputInterval_s = 1.0 / settings.sampleRate_Hz;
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
        for (float pressure_kPa : exhaustPressureBuffer) {
            const double x = pressure_kPa;
            if (!filtersPrimed) {
                // Start from the first pressure so the mean does not produce a loud click.
                highPassPreviousInput = x;
                filtersPrimed = true;
            }
            const double pulse = highPassCoefficient *
                (exhaustActive ? highPassOutput + x - highPassPreviousInput : highPassOutput);
            highPassPreviousInput = x;
            highPassOutput = pulse;

            double filtered = pulse;
            for (auto& stage : antiAliasStages) {
                filtered = stage.process(filtered);
            }

            // Linear interpolation between the previous and the current filtered sample.
            while (timeUntilNextOutput_s <= deltat) {
                const double fraction = timeUntilNextOutput_s / deltat;
                const double value = previousFiltered + (filtered - previousFiltered) * fraction;
                appliedVolume += (targetVolume - appliedVolume) * volumeRampPerSample;
                synthesized.push_back(static_cast<float>(appliedVolume * processOutputSample(value)));
                timeUntilNextOutput_s += outputInterval_s;
            }
            timeUntilNextOutput_s -= deltat;
            previousFiltered = filtered;
        }
        return synthesized;
    }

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

    // Called with the synthesis worker stopped, when installing an engine.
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

    // Exhaust gas temperature in the pipes (K), which tunes their resonances. May be called from any thread.
    void setExhaustGasTemperature(float temperature_Kelvin) {
        exhaustGasTemperature_Kelvin.store(temperature_Kelvin, std::memory_order_relaxed);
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

    // Current compressor gain reduction in dB (0 or negative); read it from the synthesizing thread.
    double getCompressorGainReduction_dB() const { return compressorGainReduction_dB; }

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
    double playbackStep(std::size_t chunkSamples) {
        constexpr double gain = 0.02;            // speed change per relative queue error
        constexpr double smoothingTime_s = 0.5;  // the queue level saw-tooths with every device block
        const double target = double(output->getTargetQueuedSamples());
        const double error = (double(output->getQueuedSamples()) - target) / target;
        queueError += (error - queueError)
                      * (1.0 - std::exp(-double(chunkSamples) / (smoothingTime_s * settings.sampleRate_Hz)));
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

    // One output rate sample through drive, exhaust resonance, propeller sound, atmospheric propagation, compressor
    // and peak limiter.
    double processOutputSample(double pulse_kPa) {
        double sample = std::isfinite(pulse_kPa) ? settings.gain_per_kPa * pulse_kPa : 0.0;
        // Only the exhaust pulses ring in the pipes; the propeller is added after them, and the atmosphere
        // carries both to the listener.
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
        if (settings.enableCompressor) {
            compressorMeanSquare += (sample * sample - compressorMeanSquare) * compressorRmsRate;
            const double level_dBFS = 10 * std::log10(std::max(compressorMeanSquare, 1e-18));
            const double target_dB = compressorCurve_dB(level_dBFS);
            const double rate = target_dB < compressorGainReduction_dB ? compressorAttack : compressorRelease;
            compressorGainReduction_dB += (target_dB - compressorGainReduction_dB) * rate;
            sample *= std::pow(10.0, compressorGainReduction_dB / 20) * makeupGain;
        }
        sample = limit(sample);
        return std::isfinite(sample) ? sample : 0.0;
    }

    /*
        Look-ahead peak limiter. The signal is delayed by the window (limiterLookahead_s). The gain is the moving
        average, over the window, of the window minimum of the gain each sample requires. Every minimum in that
        average already covers the delayed sample, so the gain never exceeds what that sample requires: no output
        sample exceeds the ceiling. Unlike an instant-attack limiter, the gain falls smoothly before the peak
        arrives instead of flattening its top, which sounds like clipping. It then recovers over limiterRelease_s.
    */
    double limit(double sample) {
        const std::size_t window = limiterSamples.size();
        const double magnitude = std::abs(sample);
        const double required = magnitude > limiterCeiling ? limiterCeiling / magnitude : 1.0;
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
        return limiterSamples[limiterIndex] * std::min(limiterGain, limiterRequiredGains[limiterIndex]);
    }

    // Second order Butterworth low-pass section (bilinear transform), direct form II transposed.
    struct Biquad {
        double b0 = 1, b1 = 0, b2 = 0, a1 = 0, a2 = 0;
        double z1 = 0, z2 = 0;

        void setLowPass(double cutoff_Hz, double sampleRate_Hz, double q) {
            const double k = std::tan(std::numbers::pi * cutoff_Hz / sampleRate_Hz);
            const double norm = 1.0 / (1.0 + k / q + k * k);
            b0 = k * k * norm;
            b1 = 2.0 * b0;
            b2 = b0;
            a1 = 2.0 * (k * k - 1.0) * norm;
            a2 = (1.0 - k / q + k * k) * norm;
        }

        double process(double x) {
            const double y = b0 * x + z1;
            z1 = b1 * x - a1 * y + z2;
            z2 = b2 * x - a2 * y;
            return y;
        }
    };

    void configureFilters(double deltat) {
        const double inputRate_Hz = 1.0 / deltat;
        highPassCoefficient = 1.0 / (1.0 + 2.0 * std::numbers::pi * settings.highPassCutoff_Hz * deltat);
        // 4th order Butterworth below both Nyquist frequencies.
        const double cutoff_Hz = 0.45 * std::min(inputRate_Hz, static_cast<double>(settings.sampleRate_Hz));
        constexpr std::array<double, 2> butterworthQ{0.54119610014619701, 1.3065629648763764};
        for (std::size_t i = 0; i < antiAliasStages.size(); ++i) {
            antiAliasStages[i].setLowPass(cutoff_Hz, inputRate_Hz, butterworthQ[i]);
        }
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
    double resamplePosition = 0;   // of the next output sample after resamplePrevious, in input samples
    float resamplePrevious = 0;
    double queueError = 0;
    std::vector<float> synthesized;

    double inputInterval_s = 0;
    double highPassCoefficient = 1;
    double highPassPreviousInput = 0;
    double highPassOutput = 0;
    bool filtersPrimed = false;
    std::array<Biquad, 2> antiAliasStages{};
    double previousFiltered = 0;
    double timeUntilNextOutput_s = 0;

    std::optional<AtmosphericPropagation> atmosphere;
    std::optional<PropellerSound> propeller;
    std::optional<StarterSound> starter;
    std::atomic<StarterOperatingPoint> starterPoint{};
    std::optional<SuperchargerSound> supercharger;
    std::atomic<SuperchargerOperatingPoint> superchargerPoint{};
    std::atomic<float> exhaustGasTemperature_Kelvin{288.15f};
    std::atomic<float> propellerRPM{0.0f};
    std::atomic<float> propellerPower_W{0.0f};
    std::atomic<bool> tipVortexEnabled{true};
    std::atomic<bool> propwashEnabled{true};

    double compressorAttack = 1;
    double compressorRelease = 1;
    double compressorRmsRate = 1;
    double compressorMeanSquare = 0;
    double compressorGainReduction_dB = 0;
    double makeupGain = 1;
    double limiterCeiling = 1;
    double limiterReleaseRate = 1;
    std::vector<double> limiterSamples{0.0};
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
