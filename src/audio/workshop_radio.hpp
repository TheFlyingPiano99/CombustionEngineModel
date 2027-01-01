#pragma once
#include "audio/spatial_audio.hpp"
#include "audio/tire_sound.hpp"
#include "audio/radio_stations.hpp"
#include "workshop/dialogue.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <memory>
#include <string>

namespace SimulatorSandbox::workshop_radio {
    // More efficient cabinet (+8 dB). Round off only close-range peaks,
    // linking the two ears to retain the spatial cues and leave mix headroom.
    inline spatial::Stereo cabinet(spatial::Stereo ears) {
        constexpr float gain = 2.5f, knee = .48f, headroom = .24f;
        const float peak = gain * std::max(std::abs(ears.left), std::abs(ears.right));
        float scale = gain;
        if (peak > knee) {
            const float excess = peak - knee;
            scale *= (knee + excess / (1 + excess / headroom)) / peak;
        }
        return {ears.left * scale, ears.right * scale};
    }

    // Mono AM bandwidth, compressed tube sound, and supply-dependent gain, crackle and hum.
    class Receiver {
    public:
        static constexpr unsigned sampleRate = 24000;

        float process(float music, float strength, float supply, bool isFM = false) {
            gain += (std::clamp((supply - 0.35f) / 0.65f, 0.0f, 1.0f) - gain) * 0.004f;
            signal += (strength - signal) * 0.002f;
            sag += (std::clamp((1 - supply) * 2, 0.0f, 1.0f) - sag) * 0.003f;
            // FM capture rejects weak signals sharply; a wider passband and
            // quieter noise floor differentiate it from the AM detector.
            low += (music - low) * (isFM ? .016f : .045f);
            band += (music - low - band) * ((isFM ? .92f : .57f) - .24f * signal * sag);
            random ^= random << 13;
            random ^= random >> 17;
            random ^= random << 5;
            const float noise = float(random >> 8) / 8388608.0f - 1;
            rumble += (noise - rumble) * 0.12f;
            phase += 50.0f / sampleRate;
            if (phase >= 1) phase -= 1;
            const float hum = std::sin(phase * 6.2831853f) * (0.003f + 0.027f * sag);
            const float hiss = (noise - 0.65f * rumble) * ((isFM ? .001f : .006f) + .105f * (1 - signal) + 0.033f * sag);
            if (isFM) return gain * (.38f * signal * band + hiss + hum);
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
        struct ExhaustStats { std::uint64_t fresh,bridged,dropped,missing; };
        ExhaustStats exhaustStats() const;
        void update(bool on, bool audible, float frequency_kHz, float supply, float volume = 1,
                    spatial::Listener listener = {}, float ambience = 1, workshop::SpeechCue speech = {},
                    bool live = false, bool isFM = false, Location location = {}, spatial::LaunchSound launch = {},
                    const tire_audio::Frame& tires = {}, spatial::WinchSound winch = {},
                    const tire_audio::SplashFrame& splashes = {}, spatial::TrafficSounds traffic = {});
        Dial directory(Location receiver) const;
        std::string message() const;
    private:
        struct Impl;
        std::unique_ptr<Impl> impl;
    };
}
