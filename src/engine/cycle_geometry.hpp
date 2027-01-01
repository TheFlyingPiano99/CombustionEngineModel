#pragma once
#include <array>
#include <cmath>
#include <numbers>
#include <stdexcept>
#include <vector>

namespace SimulatorSandbox {

// Immutable cold-build data. The legacy integrator retains its direct geometry
// during comparison. The predictive path can sample without graph traversal.
template<class T>
struct CycleGeometry {
    static constexpr std::size_t samples = 2048;
    struct Profile {
        T period_rad;
        std::array<T, samples> values;

        T at(T crank_rad) const {
            if (!std::isfinite(crank_rad)) throw std::invalid_argument("Nonfinite crank phase");
            T phase = std::fmod(crank_rad, period_rad);
            if (phase < 0) phase += period_rad;
            const T bin = phase / period_rad * T(samples);
            const auto i = std::size_t(bin);
            return std::lerp(values[i % samples], values[(i+1) % samples], bin-T(i));
        }

        template<class Evaluate>
        void compile(T period, Evaluate evaluate) {
            period_rad = period;
            for (std::size_t i = 0; i < samples; ++i) {
                values[i] = evaluate(period * (T(i)/T(samples)));
                if (!(std::isfinite(values[i]) && values[i] >= 0))
                    throw std::invalid_argument("Invalid cycle geometry");
            }
        }
    };
    struct Duct {
        T length_m, inlet_m2, outlet_m2, thickness_m, roughness_m;
    };
    std::vector<Profile> volume_m3, wallArea_m2, valveArea_m2;
    std::vector<Duct> ducts;
};

} // namespace SimulatorSandbox
