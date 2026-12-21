#pragma once
#include "audio/spatial_audio.hpp"
#include "workshop/dialogue.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <memory>
#include <string>

namespace workshop_radio {
    inline constexpr float minFrequency_kHz = 530, maxFrequency_kHz = 1500;
    inline constexpr std::array stationFrequencies_kHz{650, 950, 1250};

    struct Reception {
        std::size_t station;
        float strength;
    };

    inline Reception reception(float frequency_kHz) {
        std::size_t station = 0;
        for (std::size_t i = 1; i < stationFrequencies_kHz.size(); ++i) {
            if (std::abs(frequency_kHz - stationFrequencies_kHz[i]) <
                std::abs(frequency_kHz - stationFrequencies_kHz[station])) station = i;
        }
        return {station, std::clamp(1 - std::abs(frequency_kHz - stationFrequencies_kHz[station]) / 33, 0.0f, 1.0f)};
    }

    // Mono AM bandwidth, compressed tube sound, and supply-dependent gain, crackle and hum.
    class Receiver {
    public:
        static constexpr unsigned sampleRate = 24000;

        float process(float music, float strength, float supply) {
            gain += (std::clamp((supply - 0.35f) / 0.65f, 0.0f, 1.0f) - gain) * 0.004f;
            signal += (strength - signal) * 0.002f;
            sag += (std::clamp((1 - supply) * 2, 0.0f, 1.0f) - sag) * 0.003f;
            low += (music - low) * 0.045f;
            band += (music - low - band) * (0.57f - 0.24f * signal * sag);
            random ^= random << 13;
            random ^= random >> 17;
            random ^= random << 5;
            const float noise = float(random >> 8) / 8388608.0f - 1;
            rumble += (noise - rumble) * 0.12f;
            phase += 50.0f / sampleRate;
            if (phase >= 1) phase -= 1;
            const float hum = std::sin(phase * 6.2831853f) * (0.003f + 0.027f * sag);
            const float hiss = (noise - 0.65f * rumble) * (0.006f + 0.105f * (1 - signal) + 0.033f * sag);
            const float drive = band * 2.4f;
            return gain * (0.24f * signal * drive / (1 + std::abs(drive)) + hiss + hum);
        }

    private:
        std::uint32_t random = 0x825f38ab;
        float gain = 0, signal = 0, sag = 0, low = 0, band = 0, rumble = 0, phase = 0;
    };

    class Player {
    public:
        explicit Player(std::filesystem::path directory);
        ~Player();
        void update(bool on, bool audible, float frequency_kHz, float supply, float volume = 1,
                    spatial::Listener listener = {}, float ambience = 1, workshop::SpeechCue speech = {});
        std::string message() const;
    private:
        struct Impl;
        std::unique_ptr<Impl> impl;
    };
}
