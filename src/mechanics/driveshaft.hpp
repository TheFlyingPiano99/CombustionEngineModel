#pragma once
#include <array>
#include <cmath>
#include <memory>
#include <numbers>
#include <optional>
#include <stdexcept>
#include "mechanics/engine_block.hpp"
#include "mechanics/mechanical_component.hpp"
#include "mechanics/propeller.hpp"
#include "mechanics/transmission.hpp"

namespace SimulatorSandbox {

/*
    Output shaft behind the transmission. While the clutch is engaged it is locked to the crankshaft and
    every torque on it (propeller, bearing friction) is passed through the transmission; otherwise it spins
    freely. An optional propeller (blade element theory) loads it with its aerodynamic torque.
    With an engine block, the propeller thrust and the airflow's pressure force react on the block, and so does
    the aerodynamic torque while the shaft is locked to the crankshaft (the crankshaft integrates it and its
    reaction derives from the angular momentum change). A free-wheeling shaft passes only its bearing
    friction to the block.
*/
template<class T>
class Driveshaft : public MechanicalComponent<T> {
public:
    explicit Driveshaft(T momentOfInertia_kgm2 = T(1), T bearingFriction_Nms = T(0))
        : momentOfInertia_kgm2(momentOfInertia_kgm2), frictionCoefficient_Nms(bearingFriction_Nms) {
        if (!std::isfinite(momentOfInertia_kgm2) || momentOfInertia_kgm2 <= T(0)
            || !std::isfinite(bearingFriction_Nms) || bearingFriction_Nms < T(0)) {
            throw std::invalid_argument("Driveshaft needs positive inertia and nonnegative friction");
        }
    }

    // Viscous bearing friction (N m s) of the shaft.
    void setFrictionCoefficient_Nms(T frictionCoefficient) {
        if (!std::isfinite(frictionCoefficient) || frictionCoefficient < T(0)) {
            throw std::invalid_argument("Driveshaft friction must be finite and nonnegative");
        }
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
    // The gearbox reflects this complete output inertia, not the bare shaft, to the crank.
    T getMomentOfInertia_kgm2() const {
        return momentOfInertia_kgm2 + (propeller ? propeller->getBladeInertia_kgm2() : T(0));
    }
    void setBareInertia_kgm2(T inertia) { momentOfInertia_kgm2 = inertia; }
    T getFrictionCoefficient_Nms() const { return frictionCoefficient_Nms; }

    void setEngineBlock(EngineBlock<T>* block) { engineBlock = block; }
    // A stern-mounted pusher drives the bearings toward the crankshaft.
    // The blade solver reports positive thrust along the travel direction.
    void setPusher(bool aft) { pusher = aft; }

    void setPropeller(const std::optional<PropellerParameters<T>>& parameters) {
        propeller.reset();
        if (parameters) {
            propeller.emplace(*parameters);
            propeller->setAirflowCoupling(airflow);
        }
    }

    const Propeller<T>* getPropeller() const { return propeller ? &*propeller : nullptr; }
    Propeller<T>* getPropeller() { return propeller ? &*propeller : nullptr; }

    void setAirflowCoupling(std::shared_ptr<PropellerAirflowCoupling> coupling) {
        airflow = std::move(coupling);
        if (propeller) {
            propeller->setAirflowCoupling(airflow);
        }
    }

    T getThrust_N() const { return propeller ? propeller->getThrust_N() : T(0); }
    T getAerodynamicTorque_Nm() const { return propeller ? propeller->getTorque_Nm() : T(0); }
    // Power taken by the propeller and the bearing friction.
    T getLoadPower_W() const {
        return (frictionCoefficient_Nms * speed_rad_s - getAerodynamicTorque_Nm()) * speed_rad_s;
    }

    // External torque on the driveshaft (e.g. a load, which is negative while the shaft turns forward).
    void applyTorque_Nm(T torque_Nm) {
        if (isConnected()) {
            transmission->applyTorque_Nm(torque_Nm);
        }
        else {
            this->torque_Nm += torque_Nm;
        }
    }

    // While connected the loads brake the crankshaft, which integrates the locked shafts.
    void calculateForces() override {
        T aerodynamic_Nm = T(0);
        if (propeller) {
            propeller->calculateLoads(speed_rad_s);
            aerodynamic_Nm = propeller->getTorque_Nm() - propeller->governorTorque_Nm();
        }
        applyTorque_Nm(aerodynamic_Nm - frictionCoefficient_Nms * speed_rad_s);
        if (engineBlock) {
            // The bearings carry the blade weight. Only the output shaft owns the spin inertia.
            engineBlock->setRotorPayload(propeller ? propeller->getBladeMass_kg() : T(0),
                                         propeller ? propeller->getBladeInertia_kgm2() : T(0),
                                         propeller ? propeller->getHubPosition_m() : T(0));
            typename EngineBlock<T>::Load load;
            load.torque[0] = isConnected() ? aerodynamic_Nm : frictionCoefficient_Nms * speed_rad_s;
            if (propeller) {
                const auto force = propeller->getBlockAirForce_N();
                const auto torque = propeller->getBlockAirTorque_Nm();
                for (std::size_t k = 0; k < 3; ++k) {
                    load.force[k] += force[k];
                    load.torque[k] += torque[k];
                }
                load.force[0] += pusher ? -propeller->getThrust_N() : propeller->getThrust_N();
            }
            engineBlock->addLoad(load);
        }
    }

    void updateConfiguration(T deltaTime_s) override {
        if (propeller) {
            propeller->advance(deltaTime_s);
        }
        if (isConnected()) {
            torque_Nm = T(0);
            return;
        }
        speed_rad_s += deltaTime_s * torque_Nm / getMomentOfInertia_kgm2();

        angle_rad += speed_rad_s * deltaTime_s;
        angle_rad = std::fmod(angle_rad, T(2) * std::numbers::pi_v<T>);

        torque_Nm = T(0);
    }

private:
    bool isConnected() const { return transmission && transmission->isConnected(); }

    Transmission<T>* transmission = nullptr;
    EngineBlock<T>* engineBlock = nullptr;
    bool pusher = false;
    std::optional<Propeller<T>> propeller;
    std::shared_ptr<PropellerAirflowCoupling> airflow;
    T momentOfInertia_kgm2 = T(1);
    T frictionCoefficient_Nms = T(0);
    T torque_Nm = T(0);
    T speed_rad_s = T(0);
    T angle_rad = T(0);
};

} // namespace SimulatorSandbox
