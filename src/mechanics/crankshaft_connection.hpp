#pragma once
#include <cmath>
#include "mechanics/articulated_rod.hpp"
#include <stdexcept>
#include "mechanics/engine_block.hpp"

namespace SimulatorSandbox {

template<typename T>
class Cylinder;

template<typename T>
class Crankshaft;

/*
    Slider-crank link (connecting rod) between a cylinder's piston and a crankshaft throw.
    Piston drop is normalized by the stroke: 0 at top dead centre, 1 at bottom dead centre.
    The rod length is normalized by the stroke as well (crank radius = 0.5).
*/
template<typename T>
class CrankshaftConnection {
public:
    CrankshaftConnection(Cylinder<T>& cylinder, Crankshaft<T>& crankshaft,
                    T crankShaftAngleOffset_rad = T(0), T normalizedConnetingRodLength = T(2),
                    T bankAngle_rad = T(0), T axialPosition_m = T(0), T knuckleRadius_m = T(0))
        : crankShaftAngleOffset_rad(crankShaftAngleOffset_rad), cylinder(&cylinder), crankshaft(&crankshaft) {
        if (!std::isfinite(bankAngle_rad) || !std::isfinite(axialPosition_m)) {
            throw std::invalid_argument("Piston mount geometry must be finite");
        }
        setNormalizedConnetingRodLength(normalizedConnetingRodLength);
        this->bankAngle_rad = bankAngle_rad;
        lateralDirection = std::sin(bankAngle_rad);
        verticalDirection = std::cos(bankAngle_rad);
        this->axialPosition_m = axialPosition_m;
        knuckle = knuckleRadius_m / cylinder.getCylinderHeight_m();
        cylinder.initializeNormalizedPistonDrop(getNormalizedPistonDrop());
        crankshaft.addCrankshaftConnection(this);
    }

    CrankshaftConnection(const CrankshaftConnection&) = delete;
    CrankshaftConnection& operator=(const CrankshaftConnection&) = delete;

    T getNormalizedPistonDrop() const { return pistonDrop(cylinderAngle(crankshaft->getAngle_rad())); }

    struct PistonMotion {
        T drop_m_per_rad;
        T drop_m_per_rad2;
    };

    PistonMotion getPistonMotion(T crankAngle_rad) const {
        const T angle_rad = cylinderAngle(crankAngle_rad);
        if (knuckle != 0) {
            const auto pose = articulated(angle_rad);
            const T stroke = cylinder->getCylinderHeight_m();
            return {stroke*pose.dropSlope,stroke*pose.dropCurvature};
        }
        const T sine = std::sin(angle_rad);
        const T cosine = std::cos(angle_rad);
        const T root = rodRoot(sine);
        const T rodSlope = T(0.25) * sine * cosine / root;
        const T stroke = cylinder->getCylinderHeight_m();
        return {stroke * (T(0.5) * sine + rodSlope),
                stroke * (T(0.5) * cosine + (T(0.25) * (cosine * cosine - sine * sine)
                                             + rodSlope * rodSlope) / root)};
    }

    T getKnuckleRadius_m() const { return knuckle * cylinder->getCylinderHeight_m(); }
    T getPistonMass_kg() const { return cylinder->getPistonMass_kg(); }
    T getPistonForce_N() const { return cylinder->getPistonForce_N(); }
    Cylinder<T>& getCylinder() const { return *cylinder; }
    T getBankAngle_rad() const { return bankAngle_rad; }
    T getAxialPosition_m() const { return axialPosition_m; }
    T getCrankShaftAngleOffset_rad() const { return crankShaftAngleOffset_rad; }
    T getNormalizedConnetingRodLength() const { return normalizedConnetingRodLength; }

    // Drop is toward the crankshaft; the block reaction is along the opposite (outward) direction.
    void addBlockReaction(typename EngineBlock<T>::Load& load, T reaction) const {
        const T lateral = reaction * lateralDirection;
        const T vertical = reaction * verticalDirection;
        load.force[1] += lateral;
        load.force[2] += vertical;
        load.torque[1] -= axialPosition_m * vertical;
        load.torque[2] += axialPosition_m * lateral;
    }

    void applyCrankShaftAngle_rad(T angle_rad) {
        cylinder->changeNormalizedPistonDrop(pistonDrop(cylinderAngle(angle_rad)));
    }

    void setNormalizedConnetingRodLength(T length) {
        if (!std::isfinite(length) || length <= T(0.5)) {
            throw std::invalid_argument("The connecting rod must be longer than the crank radius");
        }
        normalizedConnetingRodLength = length;
    }

private:
    T cylinderAngle(T crankAngle_rad) const { return crankAngle_rad + crankShaftAngleOffset_rad; }

    T rodRoot(T sine) const {
        return std::sqrt(normalizedConnetingRodLength * normalizedConnetingRodLength - T(0.25) * sine * sine);
    }

    T knuckle{};
    ArticulatedRod<T> articulated(T local) const {
        return ArticulatedRod<T>::solve(local-crankShaftAngleOffset_rad,local,normalizedConnetingRodLength,knuckle);
    }

    T pistonDrop(T angle_rad) const {
        if (knuckle != 0) return T(.5)+normalizedConnetingRodLength-articulated(angle_rad).wrist;
        return T(0.5) + normalizedConnetingRodLength - (T(0.5) * std::cos(angle_rad) + rodRoot(std::sin(angle_rad)));
    }

    T crankShaftAngleOffset_rad;
    T bankAngle_rad;
    T lateralDirection;
    T verticalDirection;
    T axialPosition_m;
    T normalizedConnetingRodLength = T(2);
    Cylinder<T>* cylinder;
    Crankshaft<T>* crankshaft;
};

} // namespace SimulatorSandbox

#include "mechanics/cylinder.hpp"
#include "mechanics/crankshaft.hpp"
