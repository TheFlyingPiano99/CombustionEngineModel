#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <numbers>
#include <stdexcept>
#include <vector>

namespace SimulatorSandbox {

/*
    Outdoor propagation of the engine sound to a listener standing on an airfield.

    The sound reaches the listener along several paths, each a fractional delay tap on one shared delay line:
      - the direct path (the reference: delay 0, gain 1);
      - the ground reflection from an image source below the ground. It arrives a fraction of a millisecond
        later and is dulled by the soft ground. Its interference with the direct sound gives the typical
        comb-filtered "outdoor" timbre;
      - echoes from reflecting surfaces (hangar, buildings, tree line, hills), modelled as large surfaces at a
        point in the ground plane. Each echo is delayed by its extra path length over the speed of sound (from
        the air temperature) and attenuated by spherical spreading (direct path / echo path) and the
        reflectivity. The surface absorbs high frequencies, and rough surfaces (diffusion) smear the echo over
        up to 40 ms;
      - a diffuse tail of sound scattered back by turbulence and ground clutter: a sparse, dark feedback delay
        network decaying over scatteringDecay_s.
    Every path is low-passed by the atmospheric absorption of its length (ISO 9613-1, from temperature, humidity
    and pressure). A one-pole low-pass cuts off where the path loses 3 dB, so far echoes sound darker.
    Turbulence (wind) makes the travel time and loudness of every indirect path fluctuate slowly and randomly.
    The result is the drifting Doppler shimmer and flutter of sound heard over a distance. The fluctuation grows
    with the path length.

    Output = dryGain * (direct + ground) + wetGain * (echoes + tail): a crossfade of the near sound and the
    sound returned by the surroundings. The gains are normalized from the impulse response (without
    turbulence): for noise-like sound the dry part has (1 - wetMix) and the wet part wetMix of the direct
    sound's RMS level. With limitEchoBoost the wet level is a ceiling: normalization may attenuate the
    returns but never undo the distance loss of a distant reflector.
*/
class AtmosphericPropagation {
public:
    struct Reflector {
        float x_m = 0;               // position in the ground plane; the engine is at the origin, the listener on +x
        float y_m = 0;
        float reflectivity = 0.5f;   // pressure reflection coefficient of the surface, in [0, 1]
        float diffusion = 0;         // 0: a flat wall gives one clean echo; 1: a rough surface smears it over 40 ms
        float cutoff_Hz = 0;         // the surface absorbs frequencies above this (0: reflects all)
    };

    struct Settings {
        float wetMix = 0.2f;                      // RMS fraction of echoes and tail; 0 leaves direct + ground
        float listenerDistance_m = 30;
        bool limitEchoBoost = false;              // preserve the path loss of weak reflections
        float sourceHeight_m = 2.5f;
        float listenerHeight_m = 1.7f;
        float groundReflectivity = 0.7f;             // grass
        float groundCutoff_Hz = 1500;                // soft ground absorbs the high frequencies of the reflection
        float temperature_Kelvin = 288.15f;
        float relativeHumidity_percent = 60;
        float pressure_kPa = 101.325f;
        float turbulence = 0.5f;                     // 0: still air, 1: gusty wind
        float scatteringLevel = 0.5f;                // diffuse tail energy relative to the discrete echoes
        float scatteringDecay_s = 1.5f;              // 60 dB decay time of the diffuse tail
        std::vector<Reflector> reflectors{
            {-20, 35, 0.8f, 0.0f, 0},                // hangar wall behind the engine: a clean, strong slap
            {90, -60, 0.6f, 0.1f, 4000},             // building beyond the listener
            {-60, -110, 0.35f, 0.8f, 2500},          // tree line: weak and smeared
            {-150, 200, 0.5f, 0.6f, 1200}};          // hillside: a late, dark, rolling echo
    };

    AtmosphericPropagation(const Settings& settings, double sampleRate_Hz)
        : settings(settings), rate(sampleRate_Hz) {
        validate();
        build();
        normalize();
    }

    double process(double input) {
        const Components parts = processComponents(input);
        return dryGain * parts.dry + wetGain * (parts.echoes + parts.tail);
    }

    const Settings& getSettings() const { return settings; }
    double getSpeedOfSound_m_s() const { return speedOfSound(settings.temperature_Kelvin); }

    // Delay of the echo from a reflector behind the direct sound.
    double getEchoDelay_s(const Reflector& reflector) const {
        return (echoPathLength(reflector) - directPathLength()) / getSpeedOfSound_m_s();
    }
    double getGroundReflectionDelay_s() const {
        return (groundPathLength() - directPathLength()) / getSpeedOfSound_m_s();
    }

    static double speedOfSound(double kelvin) { return 20.05 * std::sqrt(kelvin); }

    // Pure-tone atmospheric absorption in dB/m (ISO 9613-1).
    static double airAbsorption_dB_m(double frequency_Hz, double kelvin, double relativeHumidity_percent,
                                     double pressure_kPa) {
        constexpr double referencePressure_kPa = 101.325;
        constexpr double referenceKelvin = 293.15;
        constexpr double triplePointKelvin = 273.16;
        const double pressureRatio = pressure_kPa / referencePressure_kPa;
        const double temperatureRatio = kelvin / referenceKelvin;
        const double saturationRatio = std::pow(10.0, -6.8346 * std::pow(triplePointKelvin / kelvin, 1.261) + 4.6151);
        const double humidity = relativeHumidity_percent * saturationRatio / pressureRatio;   // molar %
        const double oxygenRelaxation_Hz =
            pressureRatio * (24 + 4.04e4 * humidity * (0.02 + humidity) / (0.391 + humidity));
        const double nitrogenRelaxation_Hz =
            pressureRatio / std::sqrt(temperatureRatio)
            * (9 + 280 * humidity * std::exp(-4.170 * (std::cbrt(1 / temperatureRatio) - 1)));
        const double f2 = frequency_Hz * frequency_Hz;
        return 8.686 * f2
               * (1.84e-11 / pressureRatio * std::sqrt(temperatureRatio)
                  + std::pow(temperatureRatio, -2.5)
                        * (0.01275 * std::exp(-2239.1 / kelvin) / (oxygenRelaxation_Hz + f2 / oxygenRelaxation_Hz)
                           + 0.1068 * std::exp(-3352.0 / kelvin)
                                 / (nitrogenRelaxation_Hz + f2 / nitrogenRelaxation_Hz)));
    }

private:
    struct OnePole {
        double coefficient = 1;   // 1: pass through
        double state = 0;

        void setCutoff(double cutoff_Hz, double rate) {
            coefficient = cutoff_Hz <= 0 || cutoff_Hz >= 0.45 * rate
                              ? 1.0
                              : 1 - std::exp(-2 * std::numbers::pi * cutoff_Hz / rate);
        }
        double process(double x) {
            state += coefficient * (x - state);
            return state;
        }
    };

    // Smooth random fluctuation of about unit size, changing over `interval` samples (turbulent eddies).
    struct Wobble {
        std::uint32_t seed = 1;
        std::size_t interval = 1;
        std::size_t countdown = 0;
        double rate = 1;
        double target = 0;
        double first = 0;
        double second = 0;

        double next() {
            if (countdown == 0) {
                seed = seed * 1664525u + 1013904223u;
                target = (double(seed >> 8) / double(1u << 24) * 2 - 1) * std::sqrt(3.0);
                countdown = interval;
            }
            --countdown;
            first += rate * (target - first);
            second += rate * (first - second);
            return second;
        }
    };

    struct Path {
        double delay_samples = 0;
        double gain = 1;
        double delayDepth_samples = 0;   // turbulent travel time fluctuation
        double gainDepth = 0;            // turbulent loudness fluctuation
        bool dry = false;                // direct sound and ground reflection
        OnePole air;
        OnePole surface;
        Wobble wobble;
    };

    struct Components {
        double dry = 0;
        double echoes = 0;
        double tail = 0;
    };

    struct ScatterLine {
        std::vector<double> buffer;
        std::size_t position = 0;
        double feedback = 0;
        OnePole damping;
    };

    void validate() const {
        const auto& s = settings;
        const auto positive = [](double value) { return std::isfinite(value) && value > 0; };
        const auto unit = [](double value) { return value >= 0 && value <= 1; };
        bool valid = positive(rate) && unit(s.wetMix) && positive(s.listenerDistance_m)
                     && s.sourceHeight_m >= 0 && std::isfinite(s.sourceHeight_m) && s.listenerHeight_m >= 0
                     && std::isfinite(s.listenerHeight_m) && unit(s.groundReflectivity) && s.groundCutoff_Hz >= 0
                     && std::isfinite(s.groundCutoff_Hz) && positive(s.temperature_Kelvin)
                     && s.relativeHumidity_percent >= 0 && s.relativeHumidity_percent <= 100
                     && positive(s.pressure_kPa) && unit(s.turbulence) && s.scatteringLevel >= 0
                     && std::isfinite(s.scatteringLevel) && positive(s.scatteringDecay_s);
        for (const auto& reflector : s.reflectors) {
            valid = valid && std::isfinite(reflector.x_m) && std::isfinite(reflector.y_m) && unit(reflector.reflectivity)
                    && unit(reflector.diffusion) && reflector.cutoff_Hz >= 0 && std::isfinite(reflector.cutoff_Hz);
        }
        if (!valid) {
            throw std::invalid_argument("Invalid atmospheric propagation settings");
        }
        constexpr double maximumDelay_s = 10;
        for (const auto& reflector : s.reflectors) {
            if (!(getEchoDelay_s(reflector) < maximumDelay_s)) {
                throw std::invalid_argument("Reflector too far away: echoes are limited to 10 s");
            }
        }
    }

    double directPathLength() const {
        const double height = settings.sourceHeight_m - settings.listenerHeight_m;
        return std::hypot(double(settings.listenerDistance_m), height);
    }
    double groundPathLength() const {
        return std::hypot(double(settings.listenerDistance_m),
                          double(settings.sourceHeight_m) + double(settings.listenerHeight_m));
    }
    double echoPathLength(const Reflector& reflector) const {
        const double toReflector = std::hypot(double(reflector.x_m), double(reflector.y_m));
        const double toListener =
            std::hypot(double(settings.listenerDistance_m) - reflector.x_m, double(reflector.y_m));
        return std::max(toReflector + toListener, directPathLength());
    }

    // Frequency at which a path of this length loses 3 dB to air absorption (the path's bandwidth).
    double absorptionCutoff_Hz(double pathLength_m) const {
        const auto loss_dB = [&](double frequency_Hz) {
            return airAbsorption_dB_m(frequency_Hz, settings.temperature_Kelvin, settings.relativeHumidity_percent,
                                      settings.pressure_kPa)
                   * pathLength_m;
        };
        const double nyquist = 0.5 * rate;
        if (loss_dB(nyquist) < 3) {
            return 0;   // no audible absorption
        }
        double low = 10;
        double high = nyquist;
        for (int iteration = 0; iteration < 50; ++iteration) {
            const double middle = std::sqrt(low * high);
            (loss_dB(middle) < 3 ? low : high) = middle;
        }
        return std::sqrt(low * high);
    }

    void addPath(double pathLength_m, double gain, double surfaceCutoff_Hz, bool dry, double extraDelay_s = 0) {
        const double speed = getSpeedOfSound_m_s();
        Path path;
        path.delay_samples = ((pathLength_m - directPathLength()) / speed + extraDelay_s) * rate;
        path.gain = gain;
        path.dry = dry;
        path.air.setCutoff(absorptionCutoff_Hz(pathLength_m), rate);
        path.surface.setCutoff(surfaceCutoff_Hz, rate);
        if (path.delay_samples > 0) {
            // Sound speed fluctuations of a few 0.1 % in wind; travel time and loudness wander with the path.
            const double travel_s = pathLength_m / speed;
            path.delayDepth_samples = std::min(settings.turbulence * 0.002 * travel_s * rate,
                                               0.5 * path.delay_samples);
            path.gainDepth = std::min(0.5, settings.turbulence * 0.15 * std::sqrt(pathLength_m / 100));
            path.wobble.seed = 0x9E3779B9u * std::uint32_t(paths.size() + 1);
            path.wobble.interval = std::max<std::size_t>(1, static_cast<std::size_t>(0.25 * rate));
            path.wobble.rate = 1 - std::exp(-1 / (0.12 * rate));
        }
        paths.push_back(path);
    }

    void build() {
        addPath(directPathLength(), 1.0, 0, true);
        if (settings.groundReflectivity > 0) {
            addPath(groundPathLength(), settings.groundReflectivity * directPathLength() / groundPathLength(),
                    settings.groundCutoff_Hz, true);
        }
        constexpr std::array<double, 4> diffusionTapTimes{0.0, 0.31, 0.57, 1.0};
        constexpr std::array<double, 4> diffusionTapWeights{1.0, 0.8, 0.6, 0.45};
        constexpr double maximumSpread_s = 0.04;
        for (const auto& reflector : settings.reflectors) {
            if (reflector.reflectivity == 0) {
                continue;
            }
            const double length = echoPathLength(reflector);
            const double gain = reflector.reflectivity * directPathLength() / length;
            if (reflector.diffusion == 0) {
                addPath(length, gain, reflector.cutoff_Hz, false);
                continue;
            }
            // A rough surface returns the echo as a short burst; the taps split its energy.
            double weightEnergy = 0;
            for (double weight : diffusionTapWeights) {
                weightEnergy += weight * weight;
            }
            for (std::size_t tap = 0; tap < diffusionTapTimes.size(); ++tap) {
                addPath(length, gain * diffusionTapWeights[tap] / std::sqrt(weightEnergy), reflector.cutoff_Hz, false,
                        diffusionTapTimes[tap] * reflector.diffusion * maximumSpread_s);
            }
        }
        double maximumDelay = 0;
        for (const auto& path : paths) {
            maximumDelay = std::max(maximumDelay, path.delay_samples + path.delayDepth_samples);
        }
        history.assign(static_cast<std::size_t>(std::ceil(maximumDelay)) + 4, 0.0);

        // Diffuse scattering: mutually prime delays of 0.1 to 0.2 s, a dark and sparse tail.
        constexpr std::array<double, 4> scatterDelays_s{0.0971, 0.1277, 0.1613, 0.2039};
        for (std::size_t line = 0; line < scatter.size(); ++line) {
            const std::size_t length = std::max<std::size_t>(1, static_cast<std::size_t>(scatterDelays_s[line] * rate));
            scatter[line].buffer.assign(length, 0.0);
            scatter[line].feedback = std::pow(10.0, -3.0 * double(length) / (rate * settings.scatteringDecay_s));
            scatter[line].damping.setCutoff(1500, rate);
        }
    }

    double readHistory(double delay_samples) const {
        const double clamped = std::clamp(delay_samples, 0.0, double(history.size() - 2));
        const std::size_t whole = static_cast<std::size_t>(clamped);
        const double fraction = clamped - double(whole);
        const std::size_t size = history.size();
        const std::size_t newer = (writePosition + size - whole) % size;
        const std::size_t older = (newer + size - 1) % size;
        return history[newer] + fraction * (history[older] - history[newer]);
    }

    Components processComponents(double input) {
        history[writePosition] = input;
        Components parts;
        for (auto& path : paths) {
            double delay = path.delay_samples;
            double gain = path.gain;
            if (path.delayDepth_samples > 0 || path.gainDepth > 0) {
                const double fluctuation = path.wobble.next();
                delay += path.delayDepth_samples * fluctuation;
                gain *= std::max(0.0, 1 + path.gainDepth * fluctuation);
            }
            const double sample = path.surface.process(path.air.process(readHistory(delay))) * gain;
            (path.dry ? parts.dry : parts.echoes) += sample;
        }
        writePosition = (writePosition + 1) % history.size();

        if (tailInputGain > 0) {
            std::array<double, 4> outputs{};
            double sum = 0;
            for (std::size_t line = 0; line < scatter.size(); ++line) {
                auto& l = scatter[line];
                outputs[line] = l.buffer[l.position];
                parts.tail += outputs[line];
                outputs[line] = l.damping.process(outputs[line]) * l.feedback;
                sum += outputs[line];
            }
            // Householder feedback matrix: lossless mixing of the four lines.
            for (std::size_t line = 0; line < scatter.size(); ++line) {
                auto& l = scatter[line];
                l.buffer[l.position] = outputs[line] - 0.5 * sum + input * tailInputGain;
                l.position = l.position + 1 == l.buffer.size() ? 0 : l.position + 1;
            }
            parts.tail *= 0.5;
        }
        return parts;
    }

    // Measures the energies of the impulse response parts without turbulence and sets the mix gains.
    void normalize() {
        AtmosphericPropagation probe = *this;
        for (auto& path : probe.paths) {
            path.delayDepth_samples = 0;
            path.gainDepth = 0;
        }
        probe.tailInputGain = 1;
        const std::size_t length =
            history.size() + static_cast<std::size_t>((0.25 + settings.scatteringDecay_s) * rate);
        double dryEnergy = 0;
        double echoEnergy = 0;
        double tailEnergy = 0;
        for (std::size_t i = 0; i < length; ++i) {
            const Components parts = probe.processComponents(i == 0 ? 1.0 : 0.0);
            dryEnergy += parts.dry * parts.dry;
            echoEnergy += parts.echoes * parts.echoes;
            tailEnergy += parts.tail * parts.tail;
        }
        if (settings.scatteringLevel > 0 && tailEnergy > 0) {
            // The tail energy grows with the square of its input gain.
            const double reference = echoEnergy > 0 ? echoEnergy : 1.0;
            tailInputGain = std::sqrt(settings.scatteringLevel * reference / tailEnergy);
        }
        const double wetEnergy = echoEnergy + tailInputGain * tailInputGain * tailEnergy;
        dryGain = (1 - settings.wetMix) / std::sqrt(dryEnergy);
        wetGain = wetEnergy > 0 ? settings.wetMix / std::sqrt(wetEnergy) : 0;
        if (settings.limitEchoBoost) wetGain = std::min(wetGain, 1.0);
    }

    Settings settings;
    double rate;
    std::vector<Path> paths;
    std::vector<double> history;
    std::size_t writePosition = 0;
    std::array<ScatterLine, 4> scatter{};
    double tailInputGain = 0;
    double dryGain = 1;
    double wetGain = 0;
};

} // namespace SimulatorSandbox
