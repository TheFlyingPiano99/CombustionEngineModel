#pragma once
#include <algorithm>
#include <array>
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
    low-pass filtered against aliasing, resampled from the simulation rate to the output rate, scaled and
    soft-clipped. Audio is timed in simulated time: playback blocks while the device queue is full, which keeps a
    faster-than-real-time simulation in sync with the sound. A slower simulation leaves gaps in the audio.
    When no audio device can be opened the samples are synthesized but discarded, so the simulation still runs.
*/
class EngineAudioSynthesis {
public:
    struct Settings {
        unsigned sampleRate_Hz = 48000;
        float gain_per_kPa = 0.08f;          // output amplitude per kPa of exhaust pressure pulse, before soft clipping
        float highPassCutoff_Hz = 20.0f;     // removes the mean exhaust pressure
        double bufferLatency_s = 0.1;        // audio queued on the device ahead of the playback position
        bool enablePlayback = true;          // false: synthesize only (e.g. for tests or offline rendering)
    };

    EngineAudioSynthesis() : EngineAudioSynthesis(Settings{}) {}

    explicit EngineAudioSynthesis(const Settings& settings) : settings(settings) {
        if (settings.sampleRate_Hz == 0 || !(settings.bufferLatency_s > 0) || !(settings.highPassCutoff_Hz >= 0)) {
            throw std::invalid_argument("Invalid audio synthesis settings");
        }
        blockSize = std::max<std::size_t>(
            64, static_cast<std::size_t>(settings.sampleRate_Hz * settings.bufferLatency_s / 4));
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
                synthesized.push_back(static_cast<float>(std::tanh(settings.gain_per_kPa * value)));
                timeUntilNextOutput_s += outputInterval_s;
            }
            timeUntilNextOutput_s -= deltat;
            previousFiltered = filtered;
        }
        return synthesized;
    }

    // True when samples are actually sent to an audio device.
    bool isPlaybackAvailable() const { return output != nullptr; }

    const Settings& getSettings() const { return settings; }

private:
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
};
