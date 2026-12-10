#pragma once
#include "mechanical_component.hpp"
#include "crankshaft_connection.hpp"
#include "valve_connection.hpp"
#include "sparkplug_connection.hpp"
#include "transmission.hpp"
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

    // The spark plug immediately takes the firing state of the current crank angle.
    void addSparkplugConnection(SparkplugConnection<T>* sparkplugConnection) {
        sparkplugConnections.push_back(sparkplugConnection);
        sparkplugConnection->setCrankshaft(this);
        sparkplugConnection->applyCrankshaftAngle_rad(angle_rad);
    }

    // Magnetos are updated before the spark plugs, so a plug sees the voltage of the current angle.
    void addMagneto(Magneto<T>* magneto) {
        magnetos.push_back(magneto);
        magneto->setCrankshaft(this);
        magneto->applyCrankshaftAngle_rad(angle_rad);
    }

    void setTransmission(Transmission<T>* transmission) {
        this->transmission = transmission;
        if (transmission) {
            transmission->setCrankshaft(this);
        }
    }

    T getSpeed_rad_s() const { return speed_rad_s; }

    T getMomentOfInertia_kgm2() const { return momentOfInertia_kgm2; }

    void setSpeed_rad_s(T newSpeed_rad_s) { speed_rad_s = newSpeed_rad_s; }

    // Only meant for assembly, before valve connections are attached; it does not move the pistons.
    void setAngle_rad(T newAngle_rad) { angle_rad = newAngle_rad; }

    void calculateForces() override {
        for (auto* magneto : magnetos) {
            magneto->calculateForces();
        }
    }

    void applyTorque_Nm(T torque_Nm) {
        this->torque_Nm += torque_Nm;
    }

    void updateConfiguration(T deltaTime_s) override {
        torque_Nm -= frictionCoefficient_Nms * speed_rad_s;
        // A connected driveshaft turns with the crankshaft, so its reflected inertia is integrated here.
        const T totalMomentOfInertia_kgm2
            = momentOfInertia_kgm2 + (transmission ? transmission->getMomentOfInertia_kgm2() : T(0));
        speed_rad_s += deltaTime_s * torque_Nm / totalMomentOfInertia_kgm2;

        angle_rad += speed_rad_s * deltaTime_s;
        angle_rad = std::fmod(angle_rad, T(2) * std::numbers::pi_v<T>);
        for (auto* crankshaftConnection : crankshaftConnections) {
            crankshaftConnection->applyCrankShaftAngle_rad(angle_rad);
        }
        for (auto* valveConnection : valveConnections) {
            valveConnection->applyCrankshaftAngle_rad(angle_rad);
        }
        for (auto* magneto : magnetos) {
            magneto->applyCrankshaftAngle_rad(angle_rad);
        }
        for (auto* sparkplugConnection : sparkplugConnections) {
            sparkplugConnection->applyCrankshaftAngle_rad(angle_rad);
        }
        if (transmission) {
            transmission->applyCrankshaftAngle_rad(angle_rad);
        }
        
        torque_Nm = T(0);
    }

    T getAngle_rad() const { return angle_rad; }



private:
    T torque_Nm = T(0);
    std::vector<CrankshaftConnection<T>*> crankshaftConnections;
    std::vector<ValveConnection<T>*> valveConnections;
    std::vector<SparkplugConnection<T>*> sparkplugConnections;
    std::vector<Magneto<T>*> magnetos;
    Transmission<T>* transmission = nullptr;
    T angle_rad = T(0);
    T speed_rad_s = T(0);
    T momentOfInertia_kgm2 = T(1);
    T frictionCoefficient_Nms = T(0);
};