#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <numbers>
#include <vector>

namespace SimulatorSandbox {

// Streaming, fractional-delay FIR. The same kernel reconstructs the signal
// between solver samples and removes frequencies the output cannot represent.
// Coefficients are built once per rate, not per output sample.
class ExhaustResampler {
    static constexpr int taps = 64;
    static constexpr int phases = 128;
    using Kernel = std::array<double, taps>;
    std::vector<Kernel> kernels;
    std::array<double, 2 * taps> history{};
    std::size_t next = 0;

public:
    void configure(double inputRate_Hz, double outputRate_Hz) {
        history.fill(0);
        next = 0;
        kernels.resize(phases + 1);
        // Leave a transition band below the lower Nyquist limit, including
        // room for the small output-clock correction during live playback.
        const double cutoff = .39 * std::min(1.0, outputRate_Hz / inputRate_Hz);
        constexpr double pi = std::numbers::pi;
        for (int phase = 0; phase <= phases; ++phase) {
            auto& kernel = kernels[phase];
            const double centre = taps / 2 - 1 + double(phase) / phases;
            double sum = 0;
            for (int i = 0; i < taps; ++i) {
                const double x = i - centre;
                const double angle = 2 * pi * x / taps;
                const double blackman = .42 + .5 * std::cos(angle) + .08 * std::cos(2 * angle);
                const double sinc = x == 0 ? 2 * cutoff : std::sin(2 * pi * cutoff * x) / (pi * x);
                sum += kernel[i] = blackman * sinc;
            }
            for (auto& coefficient : kernel) coefficient /= sum;
        }
    }

    void push(double sample) {
        // Mirror the ring so each convolution reads one contiguous span.
        history[next] = history[next + taps] = sample;
        next = (next + 1) % taps;
    }

    // Fraction through the incoming interval. The symmetric filter adds
    // 32 input samples of latency (1.28 ms at the default 25 kHz).
    double at(double fraction) const {
        const double position = std::clamp(fraction, 0.0, 1.0) * phases;
        const int phase = std::min(int(position), phases - 1);
        const auto* samples = history.data() + next;
        const auto& a = kernels[phase];
        const auto& b = kernels[phase + 1];
        double left = 0, right = 0;
        for (int i = 0; i < taps; ++i) {
            left += a[i] * samples[i];
            right += b[i] * samples[i];
        }
        return left + (position - phase) * (right - left);
    }
};

} // namespace SimulatorSandbox
