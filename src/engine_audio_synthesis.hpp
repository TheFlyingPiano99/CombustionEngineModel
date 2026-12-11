#pragma once
#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <numbers>
#include <stdexcept>
#include <vector>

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
    // Queues the samples; blocks while the device already holds about bufferLatency_s of audio.
    void write(const std::int16_t* samples, std::size_t count);

private:
    struct Implementation;
    std::unique_ptr<Implementation> implementation;
};

/*
    Turns the simulated exhaust pressure into sound and plays it on the default audio device.

    The exhaust pressure (kPa, one sample per simulation step) is DC-blocked so only the pressure pulses remain,
    low-pass filtered against aliasing and resampled from the simulation rate to the output rate. The output rate
    signal chain is:

        pulse * gain_per_kPa -> reverb -> compressor -> peak limiter -> volume

    The reverb places the engine in natural surroundings (reflections from the ground and nearby buildings that
    die away over reverbTime_s). The compressor evens out the loudness, and the limiter guarantees that no sample
    exceeds limiterCeiling_dBFS, whatever the engine does, before the volume (at most 1) scales it down.

    Audio is timed in simulated time: playback blocks while the device queue is full, which keeps a
    faster-than-real-time simulation in sync with the sound. A slower simulation leaves gaps in the audio.
    When no audio device can be opened the samples are synthesized but discarded, so the simulation still runs.
*/
class EngineAudioSynthesis {
public:
    struct Settings {
        unsigned sampleRate_Hz = 48000;
        float gain_per_kPa = 0.3f;              // drive: amplitude per kPa of exhaust pressure pulse into the effects
        float highPassCutoff_Hz = 20.0f;        // removes the mean exhaust pressure

        float reverbMix = 0.4f;                 // wet fraction: output = (1 - mix) dry + mix reverb; 0 disables it
        float reverbTime_s = 1.2f;              // time for the reverberation to decay by 60 dB
        float reverbPreDelay_s = 0.02f;         // delay of the first reflections behind the direct sound
        float reverbDamping = 0.4f;             // high frequency absorption per reflection, in [0, 1)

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
            || !std::isfinite(settings.gain_per_kPa) || !(settings.reverbMix >= 0 && settings.reverbMix <= 1) || !positive(settings.reverbTime_s)
            || !(settings.reverbPreDelay_s >= 0 && settings.reverbPreDelay_s <= 1)
            || !(settings.reverbDamping >= 0 && settings.reverbDamping < 1) || !(settings.compressorRatio >= 1)
            || !(settings.compressorKnee_dB >= 0) || !positive(settings.compressorAttack_s)
            || !positive(settings.compressorRelease_s) || !positive(settings.compressorRms_s)
            || !std::isfinite(settings.compressorThreshold_dBFS)
            || !std::isfinite(settings.compressorMakeup_dB) || !(settings.limiterCeiling_dBFS <= 0)
            || !positive(settings.limiterRelease_s) || !positive(settings.limiterLookahead_s)
            || !(settings.limiterLookahead_s <= 0.1f)) {
            throw std::invalid_argument("Invalid audio synthesis settings");
        }
        blockSize = std::max<std::size_t>(
            64, static_cast<std::size_t>(settings.sampleRate_Hz * settings.bufferLatency_s / 4));
        volumeRampPerSample = 1.0 - std::exp(-1.0 / (volumeRampTime_s * settings.sampleRate_Hz));
        configureDynamics();
        if (settings.reverbMix > 0) {
            configureReverb();
        }
        pendingBlock.reserve(blockSize);
        if (settings.enablePlayback) {
            output = std::make_unique<AudioOutput>(settings.sampleRate_Hz, settings.bufferLatency_s);
            if (!output->isOpen()) {
                output.reset();
            }
        }
    }

    ~EngineAudioSynthesis() {
        if (output && !pendingBlock.empty()) {
            output->write(pendingBlock.data(), pendingBlock.size());
        }
    }

    EngineAudioSynthesis(const EngineAudioSynthesis&) = delete;
    EngineAudioSynthesis& operator=(const EngineAudioSynthesis&) = delete;

    // Converts one chunk of exhaust pressure samples (kPa, sampled every deltat seconds) to sound and plays it.
    void synthesizeAudio(const std::vector<float>& exhaustPressureBuffer, double deltat) {
        for (float sample : synthesizeSamples(exhaustPressureBuffer, deltat)) {
            pendingBlock.push_back(toPcm(sample));
            if (pendingBlock.size() == blockSize) {
                if (output) {
                    output->write(pendingBlock.data(), pendingBlock.size());
                }
                pendingBlock.clear();
            }
        }
    }

    // Signal processing only: returns the output-rate samples (in [-1, 1]) produced by this chunk without playing them.
    const std::vector<float>& synthesizeSamples(const std::vector<float>& exhaustPressureBuffer, double deltat) {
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
        for (float pressure_kPa : exhaustPressureBuffer) {
            const double x = pressure_kPa;
            if (!filtersPrimed) {
                // Start from the first pressure so the mean does not produce a loud click.
                highPassPreviousInput = x;
                filtersPrimed = true;
            }
            const double pulse = highPassCoefficient * (highPassOutput + x - highPassPreviousInput);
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

    // Current compressor gain reduction in dB (0 or negative); read it from the synthesizing thread.
    double getCompressorGainReduction_dB() const { return compressorGainReduction_dB; }

    const Settings& getSettings() const { return settings; }

private:
    /*
        Schroeder/Moorer reverberator (as in Freeverb): parallel feedback comb filters with a low-pass in their
        loops (air and surfaces absorb high frequencies) followed by series all-pass diffusers.
    */
    struct DelayLine {
        std::vector<double> buffer;
        std::size_t position = 0;

        DelayLine() : DelayLine(1) {}
        explicit DelayLine(std::size_t length) : buffer(std::max<std::size_t>(length, 1), 0.0) {}

        double read() const { return buffer[position]; }

        void write(double value) {
            buffer[position] = value;
            position = position + 1 == buffer.size() ? 0 : position + 1;
        }
    };

    struct CombFilter {
        DelayLine delay;
        double feedback = 0;
        double damping = 0;
        double lowPassState = 0;

        double process(double input) {
            const double output = delay.read();
            lowPassState = output * (1 - damping) + lowPassState * damping;
            delay.write(input + lowPassState * feedback);
            return output;
        }
    };

    struct AllPassFilter {
        DelayLine delay;
        static constexpr double feedback = 0.5;

        double process(double input) {
            const double delayed = delay.read();
            delay.write(input + delayed * feedback);
            return delayed - input;
        }
    };

    void configureReverb() {
        // Freeverb's mutually prime delays at 44.1 kHz, scaled to the output rate.
        constexpr std::array<int, 8> combLengths{1116, 1188, 1277, 1356, 1422, 1491, 1557, 1617};
        constexpr std::array<int, 4> allPassLengths{556, 441, 341, 225};
        const double rate = settings.sampleRate_Hz;
        const auto scaled = [&](int length) { return static_cast<std::size_t>(std::lround(length * rate / 44100.0)); };
        double combPowerGain = 0;
        for (std::size_t i = 0; i < combs.size(); ++i) {
            const std::size_t length = scaled(combLengths[i]);
            combs[i].delay = DelayLine(length);
            // Decays by 60 dB (a factor 1000) in reverbTime_s.
            combs[i].feedback = std::pow(10.0, -3.0 * double(length) / (rate * settings.reverbTime_s));
            combs[i].damping = settings.reverbDamping;
            combPowerGain += 1 / (1 - combs[i].feedback * combs[i].feedback);
        }
        for (std::size_t i = 0; i < allPasses.size(); ++i) {
            allPasses[i].delay = DelayLine(scaled(allPassLengths[i]));
        }
        // Normalized so that, for a noise-like input, the full reverberation is about as loud as the dry sound.
        reverbGain = settings.reverbMix / std::sqrt(combPowerGain);
        dryGain = 1.0 - settings.reverbMix;
        preDelay = DelayLine(static_cast<std::size_t>(std::lround(settings.reverbPreDelay_s * rate)) + 1);
        reverbEnabled = true;
    }

    double reverb(double input) {
        preDelay.write(input);
        const double delayed = preDelay.read();
        double wet = 0;
        for (auto& comb : combs) {
            wet += comb.process(delayed);
        }
        for (auto& allPass : allPasses) {
            wet = allPass.process(wet);
        }
        return wet * reverbGain;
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

    // One output rate sample through drive, reverb, compressor and peak limiter.
    double processOutputSample(double pulse_kPa) {
        double sample = std::isfinite(pulse_kPa) ? settings.gain_per_kPa * pulse_kPa : 0.0;
        if (reverbEnabled) {
            sample = dryGain * sample + reverb(sample);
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
    std::unique_ptr<AudioOutput> output;
    std::size_t blockSize = 0;
    std::vector<std::int16_t> pendingBlock;
    std::vector<float> synthesized;

    double inputInterval_s = 0;
    double highPassCoefficient = 1;
    double highPassPreviousInput = 0;
    double highPassOutput = 0;
    bool filtersPrimed = false;
    std::array<Biquad, 2> antiAliasStages{};
    double previousFiltered = 0;
    double timeUntilNextOutput_s = 0;

    bool reverbEnabled = false;
    std::array<CombFilter, 8> combs{};
    std::array<AllPassFilter, 4> allPasses{};
    DelayLine preDelay;
    double reverbGain = 0;
    double dryGain = 1;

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
