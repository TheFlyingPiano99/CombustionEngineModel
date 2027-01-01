#pragma once
#include <cmath>
#include <cstddef>
#include <numbers>
#include <stdexcept>

namespace SimulatorSandbox {

template<class T>
class Crankshaft;

/*
    Aircraft magneto with a distributor. A rotating magnet sweeps past a coil and builds up the primary current.
    When the breaker points open the collapsing field induces a high-voltage pulse that stays available for
    pulseDuration_rad of crank rotation, or until a spark plug discharges it. The breaker cam opens
    sparksPerCycle times per engine cycle (cycleLength_rad of crank rotation: 4 pi for a four-stroke), every
    cycleLength / sparksPerCycle from breakerAngle_rad (measured in the cycle, where the crank angle at assembly
    is the cycle angle). The distributor rotor sends pulse k (k = 0 at breakerAngle_rad) to output k only, so one
    magneto serves every cylinder, each through its own output. With the defaults it gives one pulse per turn to
    output 0.
    The induced EMF grows with the speed, but so does the coil's impedance, so the pulse voltage saturates:
        V = maxVoltage * w / sqrt(w^2 + cornerSpeed^2),   cornerSpeed = R / L of the primary coil (crank speed).
    At low cranking speed the voltage stays below the spark plug's jump voltage.
    The coil current dissipated in the primary resistance brakes the crankshaft:
        torque = -2 * peakDragTorque * (w / cornerSpeed) / (1 + (w / cornerSpeed)^2),
    largest at the corner speed. A disabled magneto (kill switch shorting the primary) still brakes.
*/
template<typename T>
class Magneto {
public:
    explicit Magneto(T breakerAngle_rad = T(0), T pulseDuration_rad = T(20) * std::numbers::pi_v<T> / T(180),
                     T maxVoltage_V = T(20000), T cornerSpeed_rad_s = T(36), T peakDragTorque_Nm = T(0.05),
                     std::size_t sparksPerCycle = 1, T cycleLength_rad = T(2) * std::numbers::pi_v<T>)
        : breakerAngle_rad(breakerAngle_rad), pulseDuration_rad(pulseDuration_rad),
          maxVoltage_V(maxVoltage_V), cornerSpeed_rad_s(cornerSpeed_rad_s), peakDragTorque_Nm(peakDragTorque_Nm),
          sparksPerCycle(sparksPerCycle), cycleLength_rad(cycleLength_rad) {
        if (!std::isfinite(breakerAngle_rad) || !std::isfinite(pulseDuration_rad) || pulseDuration_rad < T(0)
            || !std::isfinite(maxVoltage_V) || maxVoltage_V <= T(0) || !std::isfinite(cornerSpeed_rad_s)
            || cornerSpeed_rad_s <= T(0) || !std::isfinite(peakDragTorque_Nm) || peakDragTorque_Nm < T(0)
            || sparksPerCycle == 0 || !std::isfinite(cycleLength_rad) || cycleLength_rad <= T(0)
            || pulseDuration_rad >= getSparkInterval_rad()) {
            throw std::invalid_argument("Magneto needs pulses shorter than their interval, positive voltage and "
                                        "corner speed");
        }
    }

    void setCrankshaft(Crankshaft<T>* crankshaft) {
        this->crankshaft = crankshaft;
    }

    // Voltage currently available for a spark at the given distributor output.
    T getVoltage(std::size_t output = 0) const {
        return output == activeOutput ? voltage : T(0);
    }

    // A spark plug draws the stored energy; the coil recharges only after the pulse window has passed.
    void discharge() {
        voltage = T(0);
        charged = false;
    }

    // Open-circuit pulse voltage at the given crank speed.
    T getPulseVoltage(T speed_rad_s) const {
        const T speed = std::abs(speed_rad_s);
        return maxVoltage_V * speed / std::hypot(speed, cornerSpeed_rad_s);
    }

    // Electromagnetic drag at the given crank speed; it always opposes the rotation.
    T getDragTorque_Nm(T speed_rad_s) const {
        const T ratio = speed_rad_s / cornerSpeed_rad_s;
        return -T(2) * peakDragTorque_Nm * ratio / (T(1) + ratio * ratio);
    }

    // Force phase: loads the crankshaft with the drag of the current speed.
    void calculateForces() {
        if (crankshaft) {
            crankshaft->applyTorque_Nm(getDragTorque_Nm(crankshaft->getSpeed_rad_s()));
        }
    }

    void setAdditionalAdvance_rad(T angle) { additionalAdvance_rad = angle; }
    T getAdditionalAdvance_rad() const { return additionalAdvance_rad; }

    void applyCrankshaftAngle_rad(T angle_rad) {
        if (!initialized) {
            cycleAngle_rad = wrap(angle_rad, cycleLength_rad);
            initialized = true;
        } else {
            constexpr T fullTurn = T(2) * std::numbers::pi_v<T>;
            cycleAngle_rad = wrap(cycleAngle_rad + std::remainder(angle_rad - previousCrankAngle_rad, fullTurn),
                                  cycleLength_rad);
        }
        previousCrankAngle_rad = angle_rad;
        if (!isEnabled) {
            voltage = T(0); // No voltage if the magneto is disabled
            return;
        }

        // Angle travelled past the latest breaker opening, so a pulse may span the end of the cycle.
        const T interval = getSparkInterval_rad();
        const T sinceBreaker = wrap(cycleAngle_rad + additionalAdvance_rad - breakerAngle_rad, cycleLength_rad);
        const T angleDifference = std::fmod(sinceBreaker, interval);
        if (angleDifference > pulseDuration_rad) {
            charged = true;
            voltage = T(0);
            return;
        }
        activeOutput = std::size_t(sinceBreaker / interval) % sparksPerCycle;
        voltage = charged && crankshaft ? getPulseVoltage(crankshaft->getSpeed_rad_s()) : T(0);
    }

    // Distributor output whose pulse starts at the given cycle angle (rounded to the nearest pulse).
    std::size_t getDistributorOutput(T cycleAngle_rad) const {
        const T sinceBreaker = wrap(cycleAngle_rad - breakerAngle_rad, cycleLength_rad);
        return std::size_t(std::llround(sinceBreaker / getSparkInterval_rad())) % sparksPerCycle;
    }

    T getBreakerAngle_rad() const { return breakerAngle_rad; }
    T getPulseDuration_rad() const { return pulseDuration_rad; }
    T getMaxVoltage_V() const { return maxVoltage_V; }
    T getCornerSpeed_rad_s() const { return cornerSpeed_rad_s; }
    T getPeakDragTorque_Nm() const { return peakDragTorque_Nm; }
    std::size_t getSparksPerCycle() const { return sparksPerCycle; }
    T getCycleLength_rad() const { return cycleLength_rad; }
    T getSparkInterval_rad() const { return cycleLength_rad / T(sparksPerCycle); }

    void setEnabled(bool enabled) { isEnabled = enabled; }
    bool getEnabled() const { return isEnabled; }

private:
    static T wrap(T angle, T length) {
        const T wrapped = std::fmod(angle, length);
        return wrapped < T(0) ? wrapped + length : wrapped;
    }

    T additionalAdvance_rad{};
    T breakerAngle_rad;
    T pulseDuration_rad;
    T maxVoltage_V;
    T cornerSpeed_rad_s;
    T peakDragTorque_Nm;
    std::size_t sparksPerCycle;
    T cycleLength_rad;
    T voltage = T(0);
    std::size_t activeOutput = 0;
    T cycleAngle_rad = T(0);
    T previousCrankAngle_rad = T(0);
    bool initialized = false;
    // The primary coil has been recharged since the last discharge.
    bool charged = true;
    Crankshaft<T>* crankshaft = nullptr;
    bool isEnabled = true;
};

} // namespace SimulatorSandbox
