#pragma once
#include <array>
#include <cmath>
#include <numbers>
#include <stdexcept>

namespace SimulatorSandbox {

/*
    A centrifugal supercharger with one or two stages. A fixed drive is always coupled, without a slipping
    clutch. The default two-speed design has two impellers on one shaft, the first
    sucking from the carburettor's throat and the second taking the first's delivery through the interstage
    passage, are geared up from the crankshaft through a two-speed gearbox with a hydraulic clutch per gear:
    low (moderate supercharge, MS) or high (full supercharge, FS) ratio.
    The impellers work on the gas as impeller stages of the engine's gas connections (GasConnection::setImpeller):
    each gives the gas passing it the Euler work psi U^2 per kg at its tip speed U. That work, drawn from the
    impeller shaft, is the gas load torque here; the shaft is driven through the engaged clutch, which sticks
    within its slip torque and slips beyond it (on engagement or a gear change), and it coasts down on its
    bearings and windage when disengaged.
*/
template<class T>
struct SuperchargerParameters {
    T impellerInertia_kgm2 = T(0.06);                    // both impellers and their shaft
    std::array<T, 2> gearRatios{T(6.39), T(8.03)};       // impeller over crankshaft speed: low (MS), high (FS)
    std::array<T, 2> tipRadius_m{T(0.146), T(0.128)};    // first and second stage impellers
    T workCoefficient = T(0.9);                          // slip and power input factor psi
    T efficiency = T(0.72);                              // isentropic efficiency of each stage
    T clutchSlipTorque_Nm = T(250);                      // at the impeller shaft
    T bearingDrag_Nms = T(2e-4);
    T bearingFriction_Nm = T(0.3);
    unsigned bladeCount = 16;                            // vanes per impeller, for the blade-passing whine

    unsigned stageCount = 2;
    bool fixedDrive = false;
    bool permanentDrive = false;  // no neutral, but the ratio can still change
    void validate() const {
        if (stageCount < 1 || stageCount > 2) throw std::invalid_argument("Invalid impeller count");
        const auto positive = [](T value) { return std::isfinite(value) && value > T(0); };
        const auto nonnegative = [](T value) { return std::isfinite(value) && value >= T(0); };
        if (!positive(impellerInertia_kgm2) || !positive(gearRatios[0]) || !positive(gearRatios[1])
            || !positive(tipRadius_m[0]) || !positive(tipRadius_m[1]) || !positive(workCoefficient)
            || !positive(efficiency) || efficiency > T(1) || !nonnegative(clutchSlipTorque_Nm)
            || !nonnegative(bearingDrag_Nms) || !nonnegative(bearingFriction_Nm) || bladeCount == 0) {
            throw std::invalid_argument("Invalid supercharger parameters");
        }
    }
};

template<class T>
struct SuperchargerStatus {
    bool engaged = false;
    bool highGear = false;
    bool slipping = false;              // the clutch is slipping (on engagement or a gear change)
    T impellerSpeed_rpm = T(0);
    T impellerAngle_rad = T(0);         // 0..2 pi, for drawing the turning impellers
    T clutchTorque_Nm = T(0);           // at the impeller shaft
    T gasPower_W = T(0);                // the work both stages do on the charge
    T clutchSlipPower_W = T(0);
    T interstagePressure_kPa = T(0);
    T deliveryPressure_kPa = T(0);      // in the induction manifold
    T inletPressure_kPa = T(0);         // the first stage's eye, behind the throttle
};

template<class T>
class Supercharger {
public:
    explicit Supercharger(const SuperchargerParameters<T>& parameters) : parameters(parameters) {
        parameters.validate();
        engaged = parameters.fixedDrive || parameters.permanentDrive;
    }

    const SuperchargerParameters<T>& getParameters() const { return parameters; }

    void setEngaged(bool on) { engaged = parameters.fixedDrive || parameters.permanentDrive || on; }
    bool isEngaged() const { return engaged; }
    void setHighGear(bool high) { highGear = high && !parameters.fixedDrive && parameters.gearRatios[0] != parameters.gearRatios[1]; }
    bool isHighGear() const { return highGear; }
    T gearRatio() const { return parameters.gearRatios[highGear ? 1 : 0]; }

    T getImpellerSpeed_rad_s() const { return impellerSpeed_rad_s; }
    T getImpellerAngle_rad() const { return impellerAngle_rad; }
    T tipSpeed_m_s(std::size_t stage) const { return impellerSpeed_rad_s * parameters.tipRadius_m.at(stage); }

    /*
        Advances the impeller shaft by one step against the stages' gas power (from the last gas exchange) and
        returns the torque its drive applies to the crankshaft. crankInertia_kgm2 is everything the crankshaft
        turns at its own speed; the sticking clutch matches the speeds over the step without overshoot.
    */
    T step(T timeStep_s, T crankSpeed_rad_s, T crankInertia_kgm2, T gasPower_W) {
        const T I = parameters.impellerInertia_kgm2;
        const T G = gearRatio();
        const T w = impellerSpeed_rad_s;
        gasPower = gasPower_W;
        T load_Nm = parameters.bearingDrag_Nms * w + (w > T(1) ? std::max(gasPower_W, T(0)) / w : T(0));
        if (w > T(0)) {
            load_Nm += parameters.bearingFriction_Nm;
        }
        clutchTorque_Nm = slipPower_W = T(0);
        slipping = false;
        if (engaged && timeStep_s > T(0)) {
            // The torque that brings the impeller to G times the crank speed in this step, the crank reacting.
            const T stick_Nm = (G * crankSpeed_rad_s - w + load_Nm * timeStep_s / I)
                               / (timeStep_s * (T(1) / I + G * G / crankInertia_kgm2));
            const T limit = parameters.fixedDrive ? std::abs(stick_Nm) : parameters.clutchSlipTorque_Nm;
            clutchTorque_Nm = std::clamp(stick_Nm, -limit, limit);
            if (std::abs(stick_Nm) > limit) {
                slipping = true;
                slipPower_W = std::abs(clutchTorque_Nm * (G * crankSpeed_rad_s - w));
            }
        }
        T speed = w + (clutchTorque_Nm - load_Nm) / I * timeStep_s;
        speed = std::max(speed, T(0));
        impellerAngle_rad = std::fmod(impellerAngle_rad + T(0.5) * (w + speed) * timeStep_s,
                                      T(2) * std::numbers::pi_v<T>);
        impellerSpeed_rad_s = speed;
        return -G * clutchTorque_Nm;
    }

    SuperchargerStatus<T> getStatus() const {
        return {.engaged = engaged,
                .highGear = highGear,
                .slipping = slipping,
                .impellerSpeed_rpm = impellerSpeed_rad_s * T(30) / std::numbers::pi_v<T>,
                .impellerAngle_rad = impellerAngle_rad,
                .clutchTorque_Nm = clutchTorque_Nm,
                .gasPower_W = gasPower,
                .clutchSlipPower_W = slipPower_W};
    }

private:
    SuperchargerParameters<T> parameters;
    bool engaged = false;
    bool highGear = false;
    bool slipping = false;
    T impellerSpeed_rad_s = T(0);
    T impellerAngle_rad = T(0);
    T clutchTorque_Nm = T(0);
    T slipPower_W = T(0);
    T gasPower = T(0);
};

} // namespace SimulatorSandbox
