#pragma once
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstddef>
#include <cstdint>

namespace SimulatorSandbox {

// All playback streams share one application fader, after effects and limiting.
// Each device ramps on its own sample clock so changing the mix never needs a lock.
class MasterVolume {
public:
    static void setGain(float gain) {
        target.store(std::clamp(gain, 0.f, 1.f), std::memory_order_relaxed);
    }

    explicit MasterVolume(unsigned sampleRate_Hz) : step(1.f / (.01f * sampleRate_Hz)) {}

    void apply(std::int16_t* stereo, std::size_t frames) {
        const float gain = target.load(std::memory_order_relaxed);
        if (current < 0.f) current = gain;
        if (current == 1.f && gain == 1.f) return;
        for (std::size_t i = 0; i < frames; ++i) {
            current += std::clamp(gain - current, -step, step);
            for (int ear = 0; ear < 2; ++ear)
                stereo[2*i + ear] = static_cast<std::int16_t>(std::round(stereo[2*i + ear] * current));
        }
    }

private:
    inline static std::atomic<float> target{1.f};
    float current = -1.f;
    float step;
};

} // namespace SimulatorSandbox
