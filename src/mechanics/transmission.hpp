#pragma once
#include <cmath>
#include <numbers>
#include <stdexcept>

namespace SimulatorSandbox {

template<class T>
class Crankshaft;

template<class T>
class Driveshaft;

/*
    Clutch and gearbox between the crankshaft and the driveshaft.
    gearRatio = crankshaft speed / driveshaft speed. While connected the driveshaft is locked to the
    crankshaft: its torques reach the crankshaft divided by the ratio and its inertia adds as I / ratio^2.
    Engaging the clutch or changing gear locks the shafts with conserved angular momentum.
*/
template<class T>
class Transmission {
public:
    explicit Transmission(T gearRatio = T(1)) {
        validateGearRatio(gearRatio);
        this->gearRatio = gearRatio;
    }

    // Torque acting on the driveshaft side, transmitted to the crankshaft.
    void applyTorque_Nm(T torque_Nm) {
        if (crankshaft && connected) {
            crankshaft->applyTorque_Nm(torque_Nm / gearRatio);
        }
    }

    // Drives the connected driveshaft; the crank angle is wrapped, so only its change is passed on.
    void applyCrankshaftAngle_rad(T angle_rad) {
        if (driveshaft && connected) {
            const T crankDelta = std::remainder(angle_rad - previousCrankAngle_rad,
                                                T(2) * std::numbers::pi_v<T>);
            driveshaft->setAngle_rad(driveshaft->getAngle_rad() + crankDelta / gearRatio);
        }
        previousCrankAngle_rad = angle_rad;
    }

    void setCrankshaft(Crankshaft<T>* crankshaft) {
        this->crankshaft = crankshaft;
        if (crankshaft) {
            previousCrankAngle_rad = crankshaft->getAngle_rad();
        }
    }

    void setDriveshaft(Driveshaft<T>* driveshaft) {
        this->driveshaft = driveshaft;
    }

    // Shifting while connected re-locks the shafts at the new ratio.
    void setGearRatio(T ratio) {
        validateGearRatio(ratio);
        gearRatio = ratio;
        if (connected) {
            lockShafts();
        }
    }

    T getGearRatio() const {
        return gearRatio;
    }

    T getOutputSpeed_rad_s() const {
        if (crankshaft) {
            return crankshaft->getSpeed_rad_s() / gearRatio;
        }
        return T(0);
    }

    // Driveshaft inertia seen by the crankshaft.
    T getMomentOfInertia_kgm2() const {
        if (connected && driveshaft) {
            return driveshaft->getMomentOfInertia_kgm2() / (gearRatio * gearRatio);
        }
        return T(0);
    }

    bool isConnected() const {
        return connected;
    }

    // Clutch: engaging locks the shafts with conserved angular momentum; disengaging frees the driveshaft.
    void setConnected(bool isConnected) {
        const bool engaging = isConnected && !connected;
        connected = isConnected;
        if (engaging) {
            lockShafts();
        }
    }

private:
    static void validateGearRatio(T ratio) {
        if (!std::isfinite(ratio) || ratio == T(0)) {
            throw std::invalid_argument("Gear ratio must be finite and nonzero");
        }
    }

    void lockShafts() {
        if (!crankshaft || !driveshaft) {
            return;
        }
        const T crankInertia = crankshaft->getEffectiveMomentOfInertia_kgm2();
        const T shaftInertia = driveshaft->getMomentOfInertia_kgm2();
        const T momentum = crankInertia * crankshaft->getSpeed_rad_s()
                           + shaftInertia * driveshaft->getSpeed_rad_s() / gearRatio;
        const T crankSpeed = momentum / (crankInertia + shaftInertia / (gearRatio * gearRatio));
        const T shaftSpeed = crankSpeed / gearRatio;
        crankshaft->applyClutchSpeed_rad_s(crankSpeed, shaftInertia * (shaftSpeed - driveshaft->getSpeed_rad_s()));
        driveshaft->setSpeed_rad_s(shaftSpeed);
        previousCrankAngle_rad = crankshaft->getAngle_rad();
    }

    T gearRatio = T(1);
    Crankshaft<T>* crankshaft = nullptr;
    Driveshaft<T>* driveshaft = nullptr;
    bool connected = false;
    T previousCrankAngle_rad = T(0);
};

} // namespace SimulatorSandbox
