#pragma once
#include <cmath>
#include <numbers>
#include <stdexcept>

template<class T>
class Crankshaft;

/*
    Flywheel magneto: a magnet on the crankshaft sweeps past a coil and builds up the primary current.
    When the breaker points open (breakerAngle_rad) the collapsing field induces a high-voltage pulse that
    stays available for pulseDuration_rad of crank rotation, or until a spark plug discharges it.
    The induced EMF grows with the speed, but so does the coil's impedance, so the pulse voltage saturates:
        V = maxVoltage * w / sqrt(w^2 + cornerSpeed^2),   cornerSpeed = R / L of the primary coil.
    At low cranking speed the voltage stays below the spark plug's jump voltage.
    The coil current dissipated in the primary resistance brakes the crankshaft:
        torque = -2 * peakDragTorque * (w / cornerSpeed) / (1 + (w / cornerSpeed)^2),
    largest at the corner speed. A disabled magneto (kill switch shorting the primary) still brakes.
*/
template<typename T>
class Magneto {
public:
    explicit Magneto(T breakerAngle_rad = T(0), T pulseDuration_rad = T(20) * std::numbers::pi_v<T> / T(180),
                     T maxVoltage_V = T(20000), T cornerSpeed_rad_s = T(36), T peakDragTorque_Nm = T(0.05))
        : breakerAngle_rad(breakerAngle_rad), pulseDuration_rad(pulseDuration_rad),
          maxVoltage_V(maxVoltage_V), cornerSpeed_rad_s(cornerSpeed_rad_s), peakDragTorque_Nm(peakDragTorque_Nm) {
        if (!std::isfinite(breakerAngle_rad) || !std::isfinite(pulseDuration_rad) || pulseDuration_rad < T(0)
            || pulseDuration_rad >= T(2) * std::numbers::pi_v<T> || !std::isfinite(maxVoltage_V)
            || maxVoltage_V <= T(0) || !std::isfinite(cornerSpeed_rad_s) || cornerSpeed_rad_s <= T(0)
            || !std::isfinite(peakDragTorque_Nm) || peakDragTorque_Nm < T(0)) {
            throw std::invalid_argument("Magneto needs a pulse shorter than a turn, positive voltage and corner speed");
        }
    }

    void setCrankshaft(Crankshaft<T>* crankshaft) {
        this->crankshaft = crankshaft;
    }

    /*
    Returns the voltage currently available for a spark.
    */
    T getVoltage() const {
        return voltage;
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

    void applyCrankshaftAngle_rad(T angle_rad) {
        if (!isEnabled) {
            voltage = T(0); // No voltage if the magneto is disabled
            return;
        }
        
        // Angle travelled past the breaker opening, in [0, 2*pi), so the pulse may span the 2*pi -> 0 wrap.
        constexpr T fullTurn = T(2) * std::numbers::pi_v<T>;
        T angleDifference = std::fmod(angle_rad - breakerAngle_rad, fullTurn);
        if (angleDifference < T(0)) {
            angleDifference += fullTurn;
        }
        if (angleDifference > pulseDuration_rad) {
            charged = true;
            voltage = T(0);
            return;
        }
        voltage = charged && crankshaft ? getPulseVoltage(crankshaft->getSpeed_rad_s()) : T(0);
    }

    T getBreakerAngle_rad() const { return breakerAngle_rad; }
    T getPulseDuration_rad() const { return pulseDuration_rad; }
    T getMaxVoltage_V() const { return maxVoltage_V; }
    T getCornerSpeed_rad_s() const { return cornerSpeed_rad_s; }
    T getPeakDragTorque_Nm() const { return peakDragTorque_Nm; }

    void setEnabled(bool enabled) { isEnabled = enabled; }
    bool getEnabled() const { return isEnabled; }

private:
    T breakerAngle_rad;
    T pulseDuration_rad;
    T maxVoltage_V;
    T cornerSpeed_rad_s;
    T peakDragTorque_Nm;
    T voltage = T(0);
    // The primary coil has been recharged since the last discharge.
    bool charged = true;
    Crankshaft<T>* crankshaft = nullptr;
    bool isEnabled = true;
};
