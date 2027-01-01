#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <numbers>
#include <stdexcept>

namespace SimulatorSandbox {

/*
    Sound of an inertia starter, synthesized at the audio output rate from the flywheel speed and the clutch state.

    Wind-up whine: the flywheel's first reduction stage meshes gearMeshTeeth teeth per flywheel turn, so the
    gear whine rises with the flywheel to a few kHz - the characteristic siren of an inertia starter. A weak
    once-per-turn hum (residual unbalance) and bearing/windage hiss go with it. While the winding motor runs,
    its commutator adds a buzzing tone. The amplitudes grow with the square of the flywheel speed, and the gear
    whine grows louder still while the gears carry the cranking load.

    Clutch slip: while the jaw is meshed and the slip clutch slips, its plates grind - band-passed noise whose
    brightness follows the slip speed - and stick-slip excites a plate resonance in bursts at a chatter rate that
    rises with the slip speed (the screech). Both grow with the square root of the friction power turned into heat.

    Meshing and throwing out the jaw knock once each (a short, decaying thump).
    Noise comes from a deterministic generator, so a given input always produces the same sound.
*/
class StarterSound {
public:
    struct Settings {
        float smoothing_s = 0.02f;                 // the inputs arrive in chunks; this removes their steps
        float referenceFlywheelRPM = 12000;
        unsigned gearMeshTeeth = 14;               // first reduction stage: whine = teeth * flywheel speed
        float motorSpeedRatio = 0.5f;              // winding motor speed / flywheel speed
        unsigned commutatorSegments = 24;
        float whineLevel = 0.03f;                  // gear whine amplitude at referenceFlywheelRPM
        float loadedWhineGain = 1.5f;              // extra whine while the gears carry the full clutch torque
        float humLevel = 0.02f;                    // once-per-turn unbalance hum
        float hissLevel = 0.01f;                   // bearing and windage noise
        float motorLevel = 0.012f;                 // commutator buzz while winding

        float referenceSlipPower_W = 20000;
        float grindLevel = 0.05f;                  // plate grinding amplitude at referenceSlipPower_W
        float screechLevel = 0.04f;                // stick-slip squeal amplitude at referenceSlipPower_W
        float plateResonance_Hz = 1700;
        float chatterPerSlipSpeed_Hz = 4;          // stick-slip bursts per second per rad/s of slip
        float knockLevel = 0.15f;
    };

    StarterSound(const Settings& settings, double sampleRate_Hz) : settings(settings), sampleRate_Hz(sampleRate_Hz) {
        const auto positive = [](double value) { return std::isfinite(value) && value > 0; };
        const auto level = [](double value) { return std::isfinite(value) && value >= 0; };
        if (!positive(sampleRate_Hz) || !positive(settings.smoothing_s) || !positive(settings.referenceFlywheelRPM)
            || settings.gearMeshTeeth == 0 || !positive(settings.motorSpeedRatio) || settings.commutatorSegments == 0
            || !level(settings.whineLevel) || !level(settings.loadedWhineGain) || !level(settings.humLevel)
            || !level(settings.hissLevel) || !level(settings.motorLevel) || !positive(settings.referenceSlipPower_W)
            || !level(settings.grindLevel) || !level(settings.screechLevel) || !positive(settings.plateResonance_Hz)
            || !level(settings.chatterPerSlipSpeed_Hz) || !level(settings.knockLevel)) {
            throw std::invalid_argument("Invalid starter sound settings");
        }
        smoothingRate = 1 - std::exp(-1 / (settings.smoothing_s * sampleRate_Hz));
        knockDecay = std::exp(-1 / (knockTime_s * sampleRate_Hz));
        screechDecay = std::exp(-1 / (screechRingTime_s * sampleRate_Hz));
    }

    /*
        flywheelRPM: flywheel speed; motorRunning: the winding motor is on; meshed: the jaw is in;
        loadFraction: clutch torque over its slip torque; slipSpeed_rad_s and slipPower_W: clutch slip.
    */
    void setOperatingPoint(double flywheelRPM, bool motorRunning, bool meshed, double loadFraction,
                           double slipSpeed_rad_s, double slipPower_W) {
        const auto finite = [](double value) { return std::isfinite(value) ? std::max(0.0, value) : 0.0; };
        targetRPM = finite(flywheelRPM);
        targetMotor = motorRunning ? 1 : 0;
        targetLoad = std::min(1.0, finite(loadFraction));
        targetSlipSpeed = finite(slipSpeed_rad_s);
        targetSlipPower = finite(slipPower_W);
        if (started && meshed != wasMeshed) {
            knock = 1;   // jaw slides in or is thrown out
        }
        wasMeshed = meshed;
        started = true;
    }

    double getWhineFrequency_Hz() const { return rpm / 60 * settings.gearMeshTeeth; }

    // The next output sample.
    double process() {
        rpm += (targetRPM - rpm) * smoothingRate;
        motor += (targetMotor - motor) * smoothingRate;
        load += (targetLoad - load) * smoothingRate;
        slipSpeed += (targetSlipSpeed - slipSpeed) * smoothingRate;
        slipPower += (targetSlipPower - slipPower) * smoothingRate;
        if (filterUpdateCountdown-- == 0) {
            updateFilters();
            filterUpdateCountdown = filterUpdateInterval - 1;
        }
        double sample = 0;
        if (rpm > 1) {
            sample += windUpSample();
        }
        if (slipPower > 1) {
            sample += clutchSample();
        }
        if (knock > 1e-4) {
            knockPhase += knockFrequency_Hz / sampleRate_Hz;
            knockPhase -= std::floor(knockPhase);
            sample += settings.knockLevel * knock
                      * (std::sin(2 * std::numbers::pi * knockPhase) + 0.3 * knockFilter.process(noise()) * knockNormalization);
            knock *= knockDecay;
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
        const double hiss_Hz = std::clamp(4.0 * getWhineFrequency_Hz(), 200.0, nyquistGuard_Hz());
        hissFilter.set(hiss_Hz, hissQ, sampleRate_Hz);
        hissNormalization = bandPassNormalization(hiss_Hz, hissQ, sampleRate_Hz);
        const double grind_Hz = std::clamp(300.0 + 120.0 * slipSpeed, 200.0, nyquistGuard_Hz());
        grindFilter.set(grind_Hz, grindQ, sampleRate_Hz);
        grindNormalization = bandPassNormalization(grind_Hz, grindQ, sampleRate_Hz);
        const double plate_Hz = std::min(double(settings.plateResonance_Hz), nyquistGuard_Hz());
        screechFilter.set(plate_Hz, screechQ, sampleRate_Hz);
        const double knock_Hz = std::min(900.0, nyquistGuard_Hz());
        knockFilter.set(knock_Hz, 1.0, sampleRate_Hz);
        knockNormalization = bandPassNormalization(knock_Hz, 1.0, sampleRate_Hz);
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

    double windUpSample() {
        const double flywheel_Hz = rpm / 60;
        const double speed = rpm / settings.referenceFlywheelRPM;
        const double speedSquared = speed * speed;
        // A slow random wander of the mesh frequency (tooth spacing errors, shaft whirl) keeps it from sounding synthetic.
        wander += (noise() * 0.02 - wander) * 2e-4;
        flywheelPhase += flywheel_Hz / sampleRate_Hz;
        flywheelPhase -= std::floor(flywheelPhase);
        meshPhase += getWhineFrequency_Hz() * (1 + wander) / sampleRate_Hz;
        meshPhase -= std::floor(meshPhase);
        const double motor_Hz = flywheel_Hz * settings.motorSpeedRatio * settings.commutatorSegments;
        motorPhase += motor_Hz / sampleRate_Hz;
        motorPhase -= std::floor(motorPhase);

        const double whine = harmonicTone(meshPhase, getWhineFrequency_Hz(), 3, 0.4)
                             * (1 + settings.loadedWhineGain * load)
                             * (1 + 0.3 * std::sin(2 * std::numbers::pi * flywheelPhase));   // runout modulation
        const double hum = std::sin(2 * std::numbers::pi * flywheelPhase);
        const double hiss = hissFilter.process(noise()) * hissNormalization;
        // Commutator buzz: a pulse-like tone with many harmonics.
        const double buzz = motor > 1e-3 ? motor * harmonicTone(motorPhase, motor_Hz, 6, 0.7) : 0;
        return speedSquared * (settings.whineLevel * whine + settings.humLevel * hum + settings.hissLevel * hiss)
               + (0.3 + 0.7 * std::sqrt(std::min(speed, 1.5))) * settings.motorLevel * buzz;
    }

    double clutchSample() {
        const double strength = std::min(1.5, std::sqrt(slipPower / settings.referenceSlipPower_W));
        const double grind = grindFilter.process(noise()) * grindNormalization;
        // Stick-slip: every release of a stuck plate strikes the plate resonance, which rings briefly.
        chatterPhase += (20 + settings.chatterPerSlipSpeed_Hz * slipSpeed) / sampleRate_Hz;
        double strike = 0;
        if (chatterPhase >= 1) {
            chatterPhase -= std::floor(chatterPhase);
            strike = 1 + 0.5 * noise();
        }
        screechExcitation = screechExcitation * screechDecay + strike;
        const double screech = screechFilter.process(screechExcitation * (0.6 + 0.4 * noise()));
        return strength * (settings.grindLevel * grind + settings.screechLevel * screech * screechGain);
    }

    static constexpr double knockTime_s = 0.04;
    static constexpr double knockFrequency_Hz = 110;
    static constexpr double screechRingTime_s = 0.012;
    static constexpr double screechGain = 2;
    static constexpr double hissQ = 0.8;
    static constexpr double grindQ = 0.9;
    static constexpr double screechQ = 12;
    static constexpr int filterUpdateInterval = 32;   // samples between filter retunes

    Settings settings;
    double sampleRate_Hz;
    double smoothingRate = 1;
    double knockDecay = 0;
    double screechDecay = 0;

    double targetRPM = 0, targetMotor = 0, targetLoad = 0, targetSlipSpeed = 0, targetSlipPower = 0;
    double rpm = 0, motor = 0, load = 0, slipSpeed = 0, slipPower = 0;
    bool wasMeshed = false;
    bool started = false;

    double flywheelPhase = 0, meshPhase = 0, motorPhase = 0, chatterPhase = 0, knockPhase = 0;
    double wander = 0;
    double knock = 0;
    double screechExcitation = 0;

    int filterUpdateCountdown = 0;
    BandPass hissFilter, grindFilter, screechFilter, knockFilter;
    double hissNormalization = 0, grindNormalization = 0, knockNormalization = 0;
    std::uint64_t noiseState = 0xD1B54A32D192ED03ULL;
};

} // namespace SimulatorSandbox
