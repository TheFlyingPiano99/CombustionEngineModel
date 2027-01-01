#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <numbers>
#include <stdexcept>

namespace SimulatorSandbox {

/*
    Aeroacoustic sound of a propeller, synthesized at the audio output rate from the propeller speed and the shaft
    power it absorbs. Two independent sources can be switched on and off; switching fades them over 50 ms.

    Tip vortex: every blade tip sheds a vortex. Its turbulent core, sliding along the tip, gives a broadband swish
    centred at the Strouhal frequency St * U_tip / (vortex core size), and the steady blade loading gives the
    rotational (Gutin) tone: harmonics of the blade passing frequency, which grow richer as the tip approaches
    the speed of sound. Each blade tip sweeps past the listener once per blade pass, so the swish is modulated
    at the blade passing frequency. The pressure amplitude grows with the cube of the tip Mach number (dipole
    sources: intensity ~ U^6); beyond tipMachLimit (transonic tips) it grows no further.

    Propwash: the slipstream the disc accelerates is a turbulent jet. By momentum theory a static propeller
    absorbing power P accelerates the air through its disc of area A to v = cbrt(P / (2 rho A)). The jet's mixing
    noise is broadband around St * v / (eddy size), its pressure amplitude grows with v^4 (Lighthill: intensity
    ~ U^8), large eddies make it gusty, and the blade wakes beat on the airframe at the blade passing frequency.

    Noise comes from a deterministic generator, so a given input always produces the same sound.
*/
class PropellerSound {
public:
    struct Settings {
        unsigned bladeCount = 3;
        float diameter_m = 1.9f;
        float speedOfSound_m_s = 340.3f;
        float airDensity_kg_m3 = 1.225f;
        float speedSmoothing_s = 0.03f;            // the inputs arrive in chunks; this removes their steps

        float tipVortexLevel = 0.005f;              // swish amplitude at referenceTipMach
        float rotationalToneLevel = 0.06f;         // blade passing tone amplitude at referenceTipMach
        float referenceTipMach = 0.75f;
        float tipMachLimit = 1.1f;
        float tipVortexStrouhal = 0.2f;
        float tipVortexCoreSize_m = 0.03f;         // about a quarter of the tip chord
        float tipVortexModulation = 0.7f;          // 0: steady hiss, 1: the swish dies between blade passes

        float propwashLevel = 0.002f;               // amplitude at referenceSlipstream_m_s
        float referenceSlipstream_m_s = 25;
        float propwashStrouhal = 0.5f;
        float propwashEddySize_m = 0.06f;
        float propwashGustiness = 0.5f;            // depth of the slow, random gusts
        float propwashBladeBeat = 0.25f;           // depth of the blade passing beat on the airframe
    };

    PropellerSound(const Settings& settings, double sampleRate_Hz) : settings(settings), sampleRate_Hz(sampleRate_Hz) {
        const auto positive = [](double value) { return std::isfinite(value) && value > 0; };
        const auto fraction = [](double value) { return value >= 0 && value <= 1; };
        const auto level = [](double value) { return std::isfinite(value) && value >= 0; };
        if (settings.bladeCount == 0 || !positive(sampleRate_Hz) || !positive(settings.diameter_m)
            || !positive(settings.speedOfSound_m_s) || !positive(settings.airDensity_kg_m3)
            || !positive(settings.speedSmoothing_s) || !level(settings.tipVortexLevel)
            || !level(settings.rotationalToneLevel) || !positive(settings.referenceTipMach)
            || !positive(settings.tipMachLimit) || !positive(settings.tipVortexStrouhal)
            || !positive(settings.tipVortexCoreSize_m) || !fraction(settings.tipVortexModulation)
            || !level(settings.propwashLevel) || !positive(settings.referenceSlipstream_m_s)
            || !positive(settings.propwashStrouhal) || !positive(settings.propwashEddySize_m)
            || !fraction(settings.propwashGustiness) || !fraction(settings.propwashBladeBeat)) {
            throw std::invalid_argument("Invalid propeller sound settings");
        }
        smoothingRate = 1 - std::exp(-1 / (settings.speedSmoothing_s * sampleRate_Hz));
        switchStep = 1 / (switchTime_s * sampleRate_Hz);
        gustRate = 1 - std::exp(-2 * std::numbers::pi * gustBandwidth_Hz / sampleRate_Hz);
        discArea_m2 = std::numbers::pi * settings.diameter_m * settings.diameter_m / 4;
    }

    void setTipVortexEnabled(bool enabled) { tipVortexTarget = enabled ? 1 : 0; }
    void setPropwashEnabled(bool enabled) { propwashTarget = enabled ? 1 : 0; }

    // Propeller speed and the shaft power it absorbs; both are smoothed over speedSmoothing_s.
    void setOperatingPoint(double propellerRPM, double absorbedPower_W) {
        targetRPM = std::isfinite(propellerRPM) ? std::abs(propellerRPM) : 0.0;
        targetPower_W = std::isfinite(absorbedPower_W) ? std::max(0.0, absorbedPower_W) : 0.0;
    }

    // Blade passing frequency at the current (smoothed) speed.
    double getBladePassingFrequency_Hz() const { return rpm / 60 * settings.bladeCount; }
    double getTipMach() const { return std::numbers::pi * settings.diameter_m * rpm / 60 / settings.speedOfSound_m_s; }
    // Momentum theory slipstream speed through the disc of a static propeller.
    double getSlipstreamSpeed_m_s() const { return std::cbrt(power_W / (2 * settings.airDensity_kg_m3 * discArea_m2)); }

    // The next output sample.
    double process() {
        if (!started) {
            // Switches set before the first sample apply at once; later ones fade.
            tipVortexGain = tipVortexTarget;
            propwashGain = propwashTarget;
            started = true;
        }
        rpm += (targetRPM - rpm) * smoothingRate;
        power_W += (targetPower_W - power_W) * smoothingRate;
        // Linear ramps, so a switched off source really reaches silence.
        tipVortexGain += std::clamp(tipVortexTarget - tipVortexGain, -switchStep, switchStep);
        propwashGain += std::clamp(propwashTarget - propwashGain, -switchStep, switchStep);
        bladePhase += getBladePassingFrequency_Hz() / sampleRate_Hz;
        bladePhase -= std::floor(bladePhase);
        if (filterUpdateCountdown-- == 0) {
            updateFilters();
            filterUpdateCountdown = filterUpdateInterval - 1;
        }

        double sample = 0;
        if (tipVortexGain > 0) {
            sample += tipVortexGain * tipVortexSample();
        }
        if (propwashGain > 0) {
            sample += propwashGain * propwashSample();
        }
        return sample;
    }

    const Settings& getSettings() const { return settings; }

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

    // Unit variance white noise (xorshift64*).
    double noise() {
        noiseState ^= noiseState >> 12;
        noiseState ^= noiseState << 25;
        noiseState ^= noiseState >> 27;
        const std::uint64_t value = noiseState * 0x2545F4914F6CDD1DULL;
        return (double(value >> 11) * 0x1.0p-53 * 2 - 1) * std::numbers::sqrt3;
    }

    // Band-pass filtered unit noise keeps about unit variance: the noise bandwidth is pi/2 * centre / Q.
    static double bandPassNormalization(double centre_Hz, double q, double sampleRate_Hz) {
        return 1 / std::sqrt(std::numbers::pi * centre_Hz / (q * sampleRate_Hz));
    }

    void updateFilters() {
        const double nyquistGuard_Hz = 0.45 * sampleRate_Hz;
        const double tipSpeed_m_s = std::numbers::pi * settings.diameter_m * rpm / 60;
        tipVortexCentre_Hz = std::clamp(settings.tipVortexStrouhal * tipSpeed_m_s / settings.tipVortexCoreSize_m,
                                        40.0, nyquistGuard_Hz);
        tipVortexFilter.set(tipVortexCentre_Hz, tipVortexQ, sampleRate_Hz);
        tipVortexNormalization = bandPassNormalization(tipVortexCentre_Hz, tipVortexQ, sampleRate_Hz);
        const double washCentre_Hz = std::clamp(
            settings.propwashStrouhal * getSlipstreamSpeed_m_s() / settings.propwashEddySize_m, 30.0, nyquistGuard_Hz);
        propwashFilter.set(washCentre_Hz, propwashQ, sampleRate_Hz);
        propwashNormalization = bandPassNormalization(washCentre_Hz, propwashQ, sampleRate_Hz);
    }

    double tipVortexSample() {
        const double mach = std::min(getTipMach(), double(settings.tipMachLimit)) / settings.referenceTipMach;
        const double machCubed = mach * mach * mach;
        const double angle = 2 * std::numbers::pi * bladePhase;

        // Swish: brightest as a tip sweeps past (phase 0), quieter between the blades.
        const double sweep = 0.5 + 0.5 * std::cos(angle);
        const double envelope = 1 - settings.tipVortexModulation + settings.tipVortexModulation * 2.5 * sweep * sweep;
        const double swish = tipVortexFilter.process(noise()) * tipVortexNormalization * envelope;

        // Rotational tone: the harmonics fall off more slowly at high tip Mach numbers.
        const double falloff = std::clamp(0.35 + 0.5 * getTipMach(), 0.35, 0.85);
        double tone = 0;
        double harmonicAmplitude = 1;
        double norm = 0;
        for (int harmonic = 1; harmonic <= toneHarmonics; ++harmonic) {
            if (harmonic * getBladePassingFrequency_Hz() < 0.45 * sampleRate_Hz) {
                tone += harmonicAmplitude * std::sin(harmonic * angle);
            }
            norm += harmonicAmplitude * harmonicAmplitude;
            harmonicAmplitude *= falloff;
        }
        tone /= std::sqrt(norm);
        return machCubed * (settings.tipVortexLevel * swish + settings.rotationalToneLevel * tone);
    }

    double propwashSample() {
        const double speed = getSlipstreamSpeed_m_s() / settings.referenceSlipstream_m_s;
        const double speedSquared = speed * speed;
        gust += (noise() * std::sqrt(2 / gustRate) - gust) * gustRate;
        const double gustiness = std::max(0.0, 1 + settings.propwashGustiness * std::clamp(gust, -2.0, 2.0) / 2);
        const double beat = 1 + settings.propwashBladeBeat * std::cos(2 * std::numbers::pi * bladePhase);
        const double roar = propwashFilter.process(noise()) * propwashNormalization;
        return settings.propwashLevel * speedSquared * speedSquared * gustiness * beat * roar;
    }

    static constexpr double switchTime_s = 0.05;
    static constexpr double gustBandwidth_Hz = 1.5;
    static constexpr double tipVortexQ = 1.2;
    static constexpr double propwashQ = 0.7;
    static constexpr int toneHarmonics = 10;
    static constexpr int filterUpdateInterval = 32;   // samples between filter retunes

    Settings settings;
    double sampleRate_Hz;
    double smoothingRate = 1;
    double switchStep = 1;
    double gustRate = 1;
    double discArea_m2 = 1;

    double targetRPM = 0;
    double targetPower_W = 0;
    double rpm = 0;
    double power_W = 0;
    double tipVortexTarget = 1;
    double propwashTarget = 1;
    double tipVortexGain = 1;
    double propwashGain = 1;
    double bladePhase = 0;
    bool started = false;

    int filterUpdateCountdown = 0;
    BandPass tipVortexFilter;
    BandPass propwashFilter;
    double tipVortexCentre_Hz = 0;
    double tipVortexNormalization = 0;
    double propwashNormalization = 0;
    double gust = 0;
    std::uint64_t noiseState = 0x9E3779B97F4A7C15ULL;
};

} // namespace SimulatorSandbox
