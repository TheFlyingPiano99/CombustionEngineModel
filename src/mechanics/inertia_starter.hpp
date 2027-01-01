#pragma once
#include <algorithm>
#include <cmath>
#include <numbers>
#include <stdexcept>

namespace SimulatorSandbox {

/*
    Inertia starter (Eclipse type) of a large aircraft engine, worked by a spring-loaded three-position
    switch (see InertiaStarterSwitch): held down, a small electric motor winds a light, very fast flywheel
    up; held up, the starter jaw meshes with the crankshaft jaw and the flywheel's stored energy cranks the
    engine through a reduction gear train and a torque-limiting multi-disc slip clutch. Released, the switch
    springs back to the middle: the motor is off, the jaw is out and the flywheel spins freely.

    - Winding: the motor torque falls linearly from stall to its no-load speed; windage and bearing drag
      (viscous plus Coulomb) hold the flywheel below that speed. Winding takes some twenty seconds.
    - Meshing: the clutch pressure builds up over engageTime_s while the jaw slides home. The clutch then
      transmits at most its slip torque (with a Stribeck breakaway peak); within that it sticks, so the jaw
      turns at flywheel speed / reductionRatio and the flywheel feels the crank's load through the gears.
    - One way: the jaw teeth are ramped, so the jaw never brakes the crankshaft. A firing engine that
      overruns the jaw kicks it back; while the switch is still held up it slides in again (the clutch
      pressure building up anew) once the crank has slowed to the jaw speed.
    All torques of the reduction gear react on the starter housing, i.e. on the engine block.
*/
template<class T>
struct InertiaStarterParameters {
    T flywheelInertia_kgm2 = T(0.019);
    T reductionRatio = T(100);                // flywheel speed / jaw speed
    T motorStallTorque_Nm = T(2.5);           // winding motor, at the flywheel
    T motorNoLoadSpeed_rpm = T(14000);
    T flywheelDrag_Nms = T(0.0005);           // windage, at the flywheel
    T flywheelFriction_Nm = T(0.02);          // bearings and gear train, at the flywheel
    T clutchSlipTorque_Nm = T(3000);          // kinetic slip torque at the crankshaft jaw
    T clutchBreakawayFactor = T(1.25);        // static over kinetic friction of the clutch plates
    T clutchStribeckSpeed_rad_s = T(1.5);     // slip speed over which the breakaway peak fades
    T engageTime_s = T(0.12);                 // jaw travel and clutch pressure build-up
    T overrunMargin = T(0.25);                // relative overrun of the jaw speed that kicks the jaw back
    T overrunSpeed_rad_s = T(5);              // ... plus this absolute margin

    void validate() const {
        const auto positive = [](T value) { return std::isfinite(value) && value > T(0); };
        const auto nonnegative = [](T value) { return std::isfinite(value) && value >= T(0); };
        if (!positive(flywheelInertia_kgm2) || !positive(reductionRatio) || !nonnegative(motorStallTorque_Nm)
            || !positive(motorNoLoadSpeed_rpm) || !nonnegative(flywheelDrag_Nms) || !nonnegative(flywheelFriction_Nm)
            || !nonnegative(clutchSlipTorque_Nm) || !std::isfinite(clutchBreakawayFactor) || clutchBreakawayFactor < T(1)
            || !positive(clutchStribeckSpeed_rad_s) || !nonnegative(engageTime_s) || !nonnegative(overrunMargin)
            || !nonnegative(overrunSpeed_rad_s)) {
            throw std::invalid_argument("Invalid inertia starter parameters");
        }
    }
};

// Spring-loaded starter switch: it returns to neutral when released.
enum class InertiaStarterSwitch { engage, neutral, wind };

enum class InertiaStarterPhase { idle, winding, meshed };

template<class T>
struct InertiaStarterStatus {
    InertiaStarterPhase phase = InertiaStarterPhase::idle;
    T flywheelSpeed_rpm = T(0);
    T flywheelEnergy_J = T(0);
    T engagement = T(0);                      // clutch pressure, 0..1 while meshed
    T clutchTorque_Nm = T(0);                 // delivered to the crankshaft
    T loadFraction = T(0);                    // clutch torque over the kinetic slip torque
    T slipSpeed_rad_s = T(0);                 // jaw speed over crankshaft speed while the clutch slips
    T slipPower_W = T(0);                     // heat generated in the clutch plates
    T flywheelAngle_rad = T(0);               // 0..2 pi, for drawing the turning flywheel
};

template<class T>
class InertiaStarter {
public:
    explicit InertiaStarter(const InertiaStarterParameters<T>& parameters) : parameters(parameters) {
        parameters.validate();
    }

    const InertiaStarterParameters<T>& getParameters() const { return parameters; }

    /*
        wind: the jaw is out and the motor winds the flywheel; engage: the motor is off and the jaw meshes
        (the clutch pressure builds up from zero on every new engagement); neutral: the jaw is out and the
        flywheel coasts.
    */
    void setSwitch(InertiaStarterSwitch position) {
        const InertiaStarterPhase next = position == InertiaStarterSwitch::wind ? InertiaStarterPhase::winding
                                       : position == InertiaStarterSwitch::engage ? InertiaStarterPhase::meshed
                                                                                  : InertiaStarterPhase::idle;
        if (next == InertiaStarterPhase::meshed && phase != InertiaStarterPhase::meshed) {
            meshTime_s = T(0);
        }
        phase = next;
    }

    /*
        Advances the flywheel by one step and returns the torque the jaw applies to the crankshaft during it.
        crankInertia_kgm2 is everything the crankshaft turns at its own speed (pistons and coupled driveshaft
        included); the sticking clutch matches the jaw and crank speeds over the step without overshoot.
    */
    T step(T timeStep_s, T crankSpeed_rad_s, T crankInertia_kgm2) {
        const T G = parameters.reductionRatio;
        const T Jf = parameters.flywheelInertia_kgm2;
        clutchTorque_Nm = slipSpeed_rad_s = engagement = T(0);

        if (phase == InertiaStarterPhase::meshed) {
            const T jawSpeed_rad_s = flywheelSpeed_rad_s / G;
            const T overrun_rad_s = jawSpeed_rad_s * parameters.overrunMargin + parameters.overrunSpeed_rad_s;
            if (crankSpeed_rad_s > jawSpeed_rad_s + overrun_rad_s) {
                meshTime_s = T(0);   // the overrunning crank kicks the jaw back; it slides in again when it can
            } else {
                meshTime_s += timeStep_s;
                engagement = parameters.engageTime_s > T(0)
                    ? std::min(T(1), meshTime_s / parameters.engageTime_s) : T(1);
                const T slip_rad_s = jawSpeed_rad_s - crankSpeed_rad_s;
                if (slip_rad_s > T(0) && timeStep_s > T(0)) {
                    const T breakaway = T(1) + (parameters.clutchBreakawayFactor - T(1))
                                               * std::exp(-slip_rad_s / parameters.clutchStribeckSpeed_rad_s);
                    const T capacity_Nm = parameters.clutchSlipTorque_Nm * breakaway * engagement;
                    // Torque that would just match the speeds in this step (the clutch sticks below its capacity).
                    const T reducedInertia_kgm2 = T(1) / (T(1) / (G * G * Jf) + T(1) / crankInertia_kgm2);
                    const T stickTorque_Nm = reducedInertia_kgm2 * slip_rad_s / timeStep_s;
                    clutchTorque_Nm = std::min(stickTorque_Nm, capacity_Nm);
                    if (stickTorque_Nm > capacity_Nm) {
                        slipSpeed_rad_s = slip_rad_s;
                    }
                }
            }
        }

        T flywheelTorque_Nm = -clutchTorque_Nm / G - parameters.flywheelDrag_Nms * flywheelSpeed_rad_s;
        if (phase == InertiaStarterPhase::winding) {
            const T noLoad_rad_s = rpmToRad(parameters.motorNoLoadSpeed_rpm);
            // A DC motor's torque line moves with its supply: T = T_stall * (V / V_nominal - w / w_noLoad).
            flywheelTorque_Nm += parameters.motorStallTorque_Nm
                                 * std::clamp(motorSupply - flywheelSpeed_rad_s / noLoad_rad_s, T(0), T(1.5));
        }
        // Coulomb friction stops the flywheel but never turns it backwards.
        const T frictionChange_rad_s = parameters.flywheelFriction_Nm / Jf * timeStep_s;
        T speed_rad_s = flywheelSpeed_rad_s + flywheelTorque_Nm / Jf * timeStep_s;
        speed_rad_s = speed_rad_s > frictionChange_rad_s ? speed_rad_s - frictionChange_rad_s : T(0);
        flywheelAngle_rad = std::fmod(flywheelAngle_rad + T(0.5) * (flywheelSpeed_rad_s + speed_rad_s) * timeStep_s,
                                      T(2) * std::numbers::pi_v<T>);
        flywheelSpeed_rad_s = speed_rad_s;
        return clutchTorque_Nm;
    }

    InertiaStarterPhase getPhase() const { return phase; }
    T getFlywheelSpeed_rad_s() const { return flywheelSpeed_rad_s; }
    T getClutchTorque_Nm() const { return clutchTorque_Nm; }

    // The winding motor's supply voltage over its nominal one (1 without an electrical system).
    void setMotorSupply(T fractionOfNominal) { motorSupply = std::max(T(0), fractionOfNominal); }
    T getMotorSupply() const { return motorSupply; }

    InertiaStarterStatus<T> getStatus() const {
        return {.phase = phase,
                .flywheelSpeed_rpm = flywheelSpeed_rad_s * T(30) / std::numbers::pi_v<T>,
                .flywheelEnergy_J = parameters.flywheelInertia_kgm2 * flywheelSpeed_rad_s * flywheelSpeed_rad_s / T(2),
                .engagement = engagement,
                .clutchTorque_Nm = clutchTorque_Nm,
                .loadFraction = parameters.clutchSlipTorque_Nm > T(0)
                    ? clutchTorque_Nm / parameters.clutchSlipTorque_Nm : T(0),
                .slipSpeed_rad_s = slipSpeed_rad_s,
                .slipPower_W = clutchTorque_Nm * slipSpeed_rad_s,
                .flywheelAngle_rad = flywheelAngle_rad};
    }

private:
    static T rpmToRad(T rpm) { return rpm * std::numbers::pi_v<T> / T(30); }

    InertiaStarterParameters<T> parameters;
    InertiaStarterPhase phase = InertiaStarterPhase::idle;
    T flywheelSpeed_rad_s = T(0);
    T flywheelAngle_rad = T(0);
    T meshTime_s = T(0);
    T engagement = T(0);
    T clutchTorque_Nm = T(0);
    T slipSpeed_rad_s = T(0);
    T motorSupply = T(1);
};

} // namespace SimulatorSandbox
