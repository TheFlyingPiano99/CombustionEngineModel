#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <numbers>
#include <cstdint>
#include "hydraulics/fluid_loss.hpp"

namespace SimulatorSandbox {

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

    void setLeaks(const std::array<FluidInventory, 2>& fluids) {
        for (std::size_t i = 0; i < jets.size(); ++i) {
            jets[i].spray = std::sqrt(std::min(1.0, fluids[i].liquid_kg_s / .18));
            jets[i].hiss = std::sqrt(std::min(1.0, fluids[i].airborne_kg_s / .025));
        }
    }

    // Low, irregular splatter and a separate band of fine spray / steam.
    double leak(std::size_t i, double dt) {
        auto& j = jets[i];
        if (j.spray + j.hiss == 0 && j.wet + j.air < .0001) return 0;
        const double response = std::min(1.0, dt * 55);
        j.wet += response * (j.spray - j.wet);
        j.air += response * (j.hiss - j.air);
        noise = 1664525u * noise + 1013904223u;
        const double white = double(noise) / 2147483648.0 - 1;
        j.bright += std::min(1.0, dt * 21500) * (white - j.bright);
        j.low += std::min(1.0, dt * (i ? 4900 : 2800)) * (j.bright - j.low);
        j.burble += std::min(1.0, dt * 65) * (white - j.burble);
        return .25 * j.wet * j.low * std::clamp(.65 + 14 * j.burble, .1, 1.6)
             + .15 * j.air * (j.bright - j.low);
    }

    double process(double dt) {
        double sum = contact(dt) + leak(0, dt) + leak(1, dt);
        for (float voice : pumps(dt)) sum += voice;
        return sum;
    }

private:
    struct Jet {
        double spray{}, hiss{}, wet{}, air{}, bright{}, low{}, burble{};
    };
    std::array<Jet, 2> jets{};
    std::uint32_t noise = 721;
    Speeds target{};
    std::array<double, 6> speed{}, phase{};
    double age = 1;
};

} // namespace SimulatorSandbox
