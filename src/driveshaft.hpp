#pragma once
#include <cmath>
#include <numbers>
#include <stdexcept>
#include "mechanical_component.hpp"
#include "transmission.hpp"

/*
    Output shaft behind the transmission. While the clutch is engaged it is locked to the crankshaft and
    every torque on it (load, friction) is passed through the transmission; otherwise it spins freely.
*/
template<class T>
class Driveshaft : public MechanicalComponent<T> {
public:
    explicit Driveshaft(T momentOfInertia_kgm2 = T(1), T frictionCoefficient_Nms = T(0))
        : momentOfInertia_kgm2(momentOfInertia_kgm2), frictionCoefficient_Nms(frictionCoefficient_Nms) {
        if (!std::isfinite(momentOfInertia_kgm2) || momentOfInertia_kgm2 <= T(0)
            || !std::isfinite(frictionCoefficient_Nms) || frictionCoefficient_Nms < T(0)) {
            throw std::invalid_argument("Driveshaft needs positive inertia and nonnegative friction");
        }
    }

    void setFrictionCoefficient_Nms(T frictionCoefficient) {
        this->frictionCoefficient_Nms = frictionCoefficient;
    }

    void setTransmission(Transmission<T>* transmission) {
        this->transmission = transmission;
    }

    // Called by the connected transmission; the speed follows the crankshaft.
    void setAngle_rad(T angle) {
        angle_rad = std::fmod(angle, T(2) * std::numbers::pi_v<T>);
        if (isConnected()) {
            speed_rad_s = transmission->getOutputSpeed_rad_s();
        }
    }

    T getAngle_rad() const { return angle_rad; }
    T getSpeed_rad_s() const { return speed_rad_s; }
    void setSpeed_rad_s(T speed) { speed_rad_s = speed; }
    T getMomentOfInertia_kgm2() const { return momentOfInertia_kgm2; }
    T getFrictionCoefficient_Nms() const { return frictionCoefficient_Nms; }

    // External torque on the driveshaft (e.g. a load, which is negative while the shaft turns forward).
    void applyTorque_Nm(T torque_Nm) {
        if (isConnected()) {
            transmission->applyTorque_Nm(torque_Nm);
        }
        else {
            this->torque_Nm += torque_Nm;
        }
    }

    // While connected the friction brakes the crankshaft, which integrates the locked shafts.
    void calculateForces() override {
        if (isConnected()) {
            transmission->applyTorque_Nm(-frictionCoefficient_Nms * speed_rad_s);
        }
    }

    void updateConfiguration(T deltaTime_s) override {
        if (isConnected()) {
            torque_Nm = T(0);
            return;
        }
        torque_Nm -= frictionCoefficient_Nms * speed_rad_s;
        speed_rad_s += deltaTime_s * torque_Nm / momentOfInertia_kgm2;

        angle_rad += speed_rad_s * deltaTime_s;
        angle_rad = std::fmod(angle_rad, T(2) * std::numbers::pi_v<T>);

        torque_Nm = T(0);
    }

private:
    bool isConnected() const { return transmission && transmission->isConnected(); }

    Transmission<T>* transmission = nullptr;
    T momentOfInertia_kgm2 = T(1);
    T frictionCoefficient_Nms = T(0);
    T torque_Nm = T(0);
    T speed_rad_s = T(0);
    T angle_rad = T(0);
};
