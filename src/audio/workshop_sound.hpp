#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <numbers>

// Output-rate voices, independent of the gas solver's adaptive sample clock.
// Slots: electric boost, primer, auxiliary water, then their shaft-driven counterparts.
class WorkshopSound {
public:
    using Speeds = std::array<float, 6>;

    void setSpeeds(Speeds speeds) {
        for (std::size_t i = 0; i < speeds.size(); ++i)
            target[i] = std::clamp(speeds[i], 0.f, 1.5f);
    }

    void click() { age = 0; }
    bool clicking() const { return age < .035; }

    double contact(double dt) {
        if (!clicking()) return 0;
        // A spring snap and the softer landing against the stop.
        const auto strike = [](double t) {
            if (t <= 0) return 0.0;
            return std::exp(-310 * t) * (std::sin(5900 * t) + .43 * std::sin(14700 * t));
        };
        const double value = .065 * (strike(age) + .58 * strike(age - .008));
        age += dt;
        return value;
    }

    Speeds pumps(double dt) {
        constexpr Speeds frequency{186, 128, 94, 65, 155, 110};
        constexpr Speeds level{.016f, .019f, .021f, .006f, .009f, .008f};
        Speeds voices{};
        for (std::size_t i = 0; i < speed.size(); ++i) {
            speed[i] += std::min(1.0, dt * 42) * (target[i] - speed[i]);
            if (speed[i] < .001) continue;
            phase[i] += 2 * std::numbers::pi * frequency[i] * speed[i] * dt;
            if (phase[i] >= 2 * std::numbers::pi) phase[i] -= 2 * std::numbers::pi;
            const double fundamental = std::sin(phase[i]);
            // Third harmonic of the impeller, without a second oscillator.
            voices[i] = float(level[i] * speed[i] * fundamental * (1.45 - .6 * fundamental * fundamental));
        }
        return voices;
    }

    double process(double dt) {
        double sum = contact(dt);
        for (float voice : pumps(dt)) sum += voice;
        return sum;
    }

private:
    Speeds target{};
    std::array<double, 6> speed{}, phase{};
    double age = 1;
};
