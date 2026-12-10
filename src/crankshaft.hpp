#pragma once
#include "mechanical_component.hpp"
#include "crankshaft_connection.hpp"
#include "valve_connection.hpp"
#include <cmath>
#include <numbers>
#include <stdexcept>
#include <vector>


template<class T>
class Crankshaft : public MechanicalComponent<T> {
public:
    explicit Crankshaft(T momentOfInertia_kgm2 = T(1), T frictionCoefficient_Nms = T(0))
        : momentOfInertia_kgm2(momentOfInertia_kgm2), frictionCoefficient_Nms(frictionCoefficient_Nms) {
        if (!std::isfinite(momentOfInertia_kgm2) || momentOfInertia_kgm2 <= T(0)
            || !std::isfinite(frictionCoefficient_Nms) || frictionCoefficient_Nms < T(0)) {
            throw std::invalid_argument("Crankshaft needs positive inertia and nonnegative friction");
        }
    }

    void addCrankshaftConnection(CrankshaftConnection<T>* crankshaftConnection) {
        crankshaftConnections.push_back(crankshaftConnection);
    }

    // The valve immediately takes the position of the current crank angle.
    void addValveConnection(ValveConnection<T>* valveConnection) {
        valveConnections.push_back(valveConnection);
        valveConnection->applyCrankshaftAngle_rad(angle_rad);
    }

    T getSpeed_rad_s() const { return speed_rad_s; }

    void setSpeed_rad_s(T newSpeed_rad_s) { speed_rad_s = newSpeed_rad_s; }

    // Only meant for assembly, before valve connections are attached; it does not move the pistons.
    void setAngle_rad(T newAngle_rad) { angle_rad = newAngle_rad; }

    void calculateForces() override {
    }

    void applyTorque_Nm(T torque_Nm) {
        this->torque_Nm += torque_Nm;
    }

    void updateConfiguration(T deltaTime_s) override {
        torque_Nm -= frictionCoefficient_Nms * speed_rad_s;
        speed_rad_s += deltaTime_s * torque_Nm / momentOfInertia_kgm2;

        angle_rad += speed_rad_s * deltaTime_s;
        angle_rad = std::fmod(angle_rad, T(2) * std::numbers::pi_v<T>);
        for (auto* crankshaftConnection : crankshaftConnections) {
            crankshaftConnection->applyCrankShaftAngle_rad(angle_rad);
        }
        for (auto* valveConnection : valveConnections) {
            valveConnection->applyCrankshaftAngle_rad(angle_rad);
        }
        torque_Nm = T(0);
    }

    T getAngle_rad() const { return angle_rad; }



private:
    T torque_Nm = T(0);
    std::vector<CrankshaftConnection<T>*> crankshaftConnections;
    std::vector<ValveConnection<T>*> valveConnections;
    T angle_rad = T(0);
    T speed_rad_s = T(0);
    T momentOfInertia_kgm2 = T(1);
    T frictionCoefficient_Nms = T(0);
};