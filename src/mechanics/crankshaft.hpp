#pragma once
#include "mechanics/mechanical_component.hpp"
#include "mechanics/crankshaft_connection.hpp"
#include "gas/valve_connection.hpp"
#include "electrical/sparkplug_connection.hpp"
#include "mechanics/transmission.hpp"
#include <cmath>
#include <numbers>
#include <stdexcept>
#include <vector>

namespace SimulatorSandbox {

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
        sparkplugConnection->clearSpark();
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

    T getEffectiveMomentOfInertia_kgm2() const {
        T inertia = momentOfInertia_kgm2;
        for (const auto* connection : crankshaftConnections) {
            const T slope = connection->getPistonMotion(angle_rad).drop_m_per_rad;
            inertia += connection->getPistonMass_kg() * slope * slope;
        }
        return inertia;
    }

    void setEngineBlock(EngineBlock<T>& block) { engineBlock = &block; }

    void setSpeed_rad_s(T newSpeed_rad_s) { speed_rad_s = newSpeed_rad_s; }

    // coupledMomentumChange_Nms: angular momentum the other shaft gains in the same event (e.g. the clutch).
    void applyClutchSpeed_rad_s(T newSpeed_rad_s, T coupledMomentumChange_Nms = T(0)) {
        if (engineBlock) {
            const T change_rad_s = newSpeed_rad_s - speed_rad_s;
            typename EngineBlock<T>::Load impulse;
            impulse.torque[0] = -(momentOfInertia_kgm2 * change_rad_s + coupledMomentumChange_Nms);
            for (const auto* connection : crankshaftConnections) {
                const T slope = connection->getPistonMotion(angle_rad).drop_m_per_rad;
                connection->addBlockReaction(impulse, connection->getPistonMass_kg() * slope * change_rad_s);
            }
            engineBlock->applyImpulse(impulse);
        }
        setSpeed_rad_s(newSpeed_rad_s);
    }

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
        T totalMomentOfInertia_kgm2
            = momentOfInertia_kgm2 + (transmission ? transmission->getMomentOfInertia_kgm2() : T(0));
        const T speedSquared = speed_rad_s * speed_rad_s;
        typename EngineBlock<T>::Load accelerationLoad, speedLoad;
        for (const auto* connection : crankshaftConnections) {
            const auto [slope, curvature] = connection->getPistonMotion(angle_rad);
            const T mass = connection->getPistonMass_kg();
            const T speedReaction_N = mass * curvature * speedSquared;
            // Virtual work: the rod transmits pressure minus m*x''*omega^2, with m*x'^2 reflected as inertia.
            torque_Nm += slope * (connection->getPistonForce_N() - speedReaction_N);
            totalMomentOfInertia_kgm2 += mass * slope * slope;
            if (engineBlock) {
                connection->addBlockReaction(accelerationLoad, mass * slope);
                connection->addBlockReaction(speedLoad, speedReaction_N);
            }
        }
        const T acceleration_rad_s2 = torque_Nm / totalMomentOfInertia_kgm2;
        speed_rad_s += deltaTime_s * acceleration_rad_s2;

        if (engineBlock) {
            for (std::size_t axis = 0; axis < 3; ++axis) {
                speedLoad.force[axis] += accelerationLoad.force[axis] * acceleration_rad_s2;
                speedLoad.torque[axis] += accelerationLoad.torque[axis] * acceleration_rad_s2;
            }
            // Mounts carry every reaction except the load torque on the air, which the driveshaft adds:
            // roll = -(dL/dt of the crankshaft and the locked driveshaft, which turns at 1/ratio).
            const T driveshaftMomentumInertia_kgm2
                = transmission ? transmission->getMomentOfInertia_kgm2() * transmission->getGearRatio() : T(0);
            speedLoad.torque[0] = -(momentOfInertia_kgm2 + driveshaftMomentumInertia_kgm2) * acceleration_rad_s2;
            engineBlock->updateConfiguration(deltaTime_s, speedLoad);
        }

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
            sparkplugConnection->clearSpark();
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
    EngineBlock<T>* engineBlock = nullptr;
    T angle_rad = T(0);
    T speed_rad_s = T(0);
    T momentOfInertia_kgm2 = T(1);
    T frictionCoefficient_Nms = T(0);
};

} // namespace SimulatorSandbox
