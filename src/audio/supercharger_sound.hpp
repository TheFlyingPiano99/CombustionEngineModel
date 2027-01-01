#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <numbers>
#include <stdexcept>

namespace SimulatorSandbox {

/*
    Sound of a gear-driven centrifugal supercharger, synthesized at the audio output rate from the impeller speed,
    the work the impellers do on the charge and the power lost in the slipping drive clutch.

    Blade-passing whine: every impeller vane sweeping past the diffuser vanes is a pressure pulse, so the impellers
    sing at bladeCount times their rotational speed - several kHz, the scream of a supercharged aero engine. It
    rises with impeller speed and gas work, with extra attenuation below the design speed.
    Gear whine: the step-up gear's pinion meshes pinionTeeth teeth per impeller turn, a second, quieter tone that
    sits apart from the blade tone, and a once-per-turn hum (rotor unbalance) under both.
    Rush: turbulent air through the eye and the diffuser, band-passed noise rising with the speed and the flow.
    Clutch slip: while the drive clutch slips (engaging or changing gear) its plates grind, brighter at higher
    slip power.
    Noise comes from a deterministic generator, so a given input always produces the same sound.
*/
class SuperchargerSound {
public:
    struct Settings {
        float smoothing_s = 0.03f;                 // the inputs arrive in chunks; this removes their steps
        float referenceImpellerRPM = 20000;
        unsigned bladeCount = 16;
        unsigned pinionTeeth = 23;
        float referenceGasPower_W = 120000;
        float whineLevel = 0.012f;                 // blade-passing amplitude at the reference speed, unloaded
        float loadedWhineGain = 1.2f;              // extra whine at the reference gas power
        float gearLevel = 0.004f;
        float humLevel = 0.003f;
        float rushLevel = 0.010f;                   // eye and diffuser noise at the reference speed and power
        float referenceSlipPower_W = 30000;
        float grindLevel = 0.015f;                  // clutch grinding at the reference slip power
    };

    SuperchargerSound(const Settings& settings, double sampleRate_Hz)
        : settings(settings), sampleRate_Hz(sampleRate_Hz) {
        const auto positive = [](double value) { return std::isfinite(value) && value > 0; };
        const auto level = [](double value) { return std::isfinite(value) && value >= 0; };
        if (!positive(sampleRate_Hz) || !positive(settings.smoothing_s) || !positive(settings.referenceImpellerRPM)
            || settings.bladeCount == 0 || settings.pinionTeeth == 0 || !positive(settings.referenceGasPower_W)
            || !level(settings.whineLevel) || !level(settings.loadedWhineGain) || !level(settings.gearLevel)
            || !level(settings.humLevel) || !level(settings.rushLevel) || !positive(settings.referenceSlipPower_W)
            || !level(settings.grindLevel)) {
            throw std::invalid_argument("Invalid supercharger sound settings");
        }
        smoothingRate = 1 - std::exp(-1 / (settings.smoothing_s * sampleRate_Hz));
    }

    // impellerRPM: impeller speed; gasPower_W: work both stages do on the charge; slipPower_W: clutch slip heat.
    void setOperatingPoint(double impellerRPM, double gasPower_W, double slipPower_W) {
        const auto finite = [](double value) { return std::isfinite(value) ? std::max(0.0, value) : 0.0; };
        targetRPM = finite(impellerRPM);
        targetPower = finite(gasPower_W);
        targetSlipPower = finite(slipPower_W);
    }

    double getBladePassingFrequency_Hz() const { return rpm / 60 * settings.bladeCount; }

    // The next output sample.
    double process() {
        rpm += (targetRPM - rpm) * smoothingRate;
        power += (targetPower - power) * smoothingRate;
        slipPower += (targetSlipPower - slipPower) * smoothingRate;
        if (rpm < 1 && slipPower < 1) {
            return 0;
        }
        if (filterUpdateCountdown-- == 0) {
            updateFilters();
            filterUpdateCountdown = filterUpdateInterval - 1;
        }
        const double shaft_Hz = rpm / 60;
        const double speed = rpm / settings.referenceImpellerRPM;
        const double speedSquared = speed * speed;
        const double loading = std::min(1.5, std::sqrt(power / settings.referenceGasPower_W));
        // A slow wander of the speed (governed drive, torsional wind-up) keeps the tones from sounding synthetic.
        wander += (noise() * 0.01 - wander) * 1e-4;
        shaftPhase = wrap(shaftPhase + shaft_Hz / sampleRate_Hz);
        bladePhase = wrap(bladePhase + getBladePassingFrequency_Hz() * (1 + wander) / sampleRate_Hz);
        gearPhase = wrap(gearPhase + shaft_Hz * settings.pinionTeeth * (1 + wander) / sampleRate_Hz);

        const double whine = harmonicTone(bladePhase, getBladePassingFrequency_Hz(), 3, 0.35)
                             * (1 + settings.loadedWhineGain * loading)
                             * (1 + 0.2 * std::sin(2 * std::numbers::pi * shaftPhase));   // runout modulation
        const double gear = harmonicTone(gearPhase, shaft_Hz * settings.pinionTeeth, 2, 0.5);
        const double hum = std::sin(2 * std::numbers::pi * shaftPhase);
        const double rush = rushFilter.process(noise()) * rushNormalization;
        // Little blade noise escapes the casing at low tip speed. Keep a quiet
        // mechanical tone when unloaded, but no constant air rush without gas work.
        const double radiation = std::min(speed, 1.0);
        double sample = radiation * speedSquared * (settings.whineLevel * whine + settings.gearLevel * gear
                                        + settings.humLevel * hum)
                        + radiation * std::min(speed, 1.5) * loading * settings.rushLevel * rush;
        if (slipPower > 1) {
            const double strength = std::min(1.5, std::sqrt(slipPower / settings.referenceSlipPower_W));
            sample += strength * settings.grindLevel * grindFilter.process(noise()) * grindNormalization;
        }
        return sample;
    }

private:
    // Second order band-pass with 0 dB peak gain (bilinear transform), direct form II transposed.
    struct BandPass {
        double b0 = 0, b2 = 0, a1 = 0, a2 = 0;
        double z1 = 0, z2 = 0;

        void set(double centre_Hz, double q, double sampleRate_Hz) {
            const double k = std::tan(std::numbers::pi * centre_Hz / sampleRate_Hz);
            const double norm = 1 / (1 + k / q + k * k);
            b0 = k / q * norm;
            b2 = -b0;
            a1 = 2 * (k * k - 1) * norm;
            a2 = (1 - k / q + k * k) * norm;
        }

        double process(double x) {
            const double y = b0 * x + z1;
            z1 = -a1 * y + z2;
            z2 = b2 * x - a2 * y;
            return y;
        }
    };

    static double wrap(double phase) { return phase - std::floor(phase); }

    // Unit variance white noise (xorshift64*).
    double noise() {
        noiseState ^= noiseState >> 12;
        noiseState ^= noiseState << 25;
        noiseState ^= noiseState >> 27;
        const std::uint64_t value = noiseState * 0x2545F4914F6CDD1DULL;
        return (double(value >> 11) * 0x1.0p-53 * 2 - 1) * std::numbers::sqrt3;
    }

    static double bandPassNormalization(double centre_Hz, double q, double sampleRate_Hz) {
        return 1 / std::sqrt(std::numbers::pi * centre_Hz / (q * sampleRate_Hz));
    }

    double nyquistGuard_Hz() const { return 0.45 * sampleRate_Hz; }

    void updateFilters() {
        const double rush_Hz = std::clamp(0.6 * getBladePassingFrequency_Hz(), 300.0, nyquistGuard_Hz());
        rushFilter.set(rush_Hz, rushQ, sampleRate_Hz);
        rushNormalization = bandPassNormalization(rush_Hz, rushQ, sampleRate_Hz);
        const double grind_Hz = std::clamp(400.0 + 0.02 * slipPower, 300.0, std::min(2500.0, nyquistGuard_Hz()));
        grindFilter.set(grind_Hz, grindQ, sampleRate_Hz);
        grindNormalization = bandPassNormalization(grind_Hz, grindQ, sampleRate_Hz);
    }

    // A tone with a few harmonics; components above the Nyquist guard are left out against aliasing.
    double harmonicTone(double phase, double fundamental_Hz, int harmonics, double falloff) const {
        double tone = 0;
        double amplitude = 1;
        for (int harmonic = 1; harmonic <= harmonics; ++harmonic) {
            if (harmonic * fundamental_Hz < nyquistGuard_Hz()) {
                tone += amplitude * std::sin(2 * std::numbers::pi * harmonic * phase);
            }
            amplitude *= falloff;
        }
        return tone;
    }

    static constexpr double rushQ = 0.7;
    static constexpr double grindQ = 0.9;
    static constexpr int filterUpdateInterval = 32;   // samples between filter retunes

    Settings settings;
    double sampleRate_Hz;
    double smoothingRate = 1;
    double targetRPM = 0, targetPower = 0, targetSlipPower = 0;
    double rpm = 0, power = 0, slipPower = 0;
    double shaftPhase = 0, bladePhase = 0, gearPhase = 0;
    double wander = 0;
    int filterUpdateCountdown = 0;
    BandPass rushFilter, grindFilter;
    double rushNormalization = 0, grindNormalization = 0;
    std::uint64_t noiseState = 0x9E3779B97F4A7C15ULL;
};

} // namespace SimulatorSandbox
