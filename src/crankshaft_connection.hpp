#pragma once
#include <cmath>
#include <stdexcept>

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
                    T crankShaftAngleOffset_rad = T(0), T normalizedConnetingRodLength = T(2))
        : crankShaftAngleOffset_rad(crankShaftAngleOffset_rad), cylinder(&cylinder), crankshaft(&crankshaft) {
        setNormalizedConnetingRodLength(normalizedConnetingRodLength);
        cylinder.setCrankshaftConnection(this);
        cylinder.initializeNormalizedPistonDrop(getNormalizedPistonDrop());
        crankshaft.addCrankshaftConnection(this);
    }

    CrankshaftConnection(const CrankshaftConnection&) = delete;
    CrankshaftConnection& operator=(const CrankshaftConnection&) = delete;

    T getNormalizedPistonDrop() const { return pistonDrop(cylinderAngle(crankshaft->getAngle_rad())); }

    // Converts the net piston force into crankshaft torque using virtual work: torque = F * dx/dtheta.
    void applyPistonForce(T force_N) {
        const T angle_rad = cylinderAngle(crankshaft->getAngle_rad());
        const T sine = std::sin(angle_rad);
        const T torque_Nm = force_N * cylinder->getCylinderHeight_m() * T(0.5) * sine
            * (T(1) + T(0.5) * std::cos(angle_rad) / rodRoot(sine));
        crankshaft->applyTorque_Nm(torque_Nm);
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

    T pistonDrop(T angle_rad) const {
        return T(0.5) + normalizedConnetingRodLength - (T(0.5) * std::cos(angle_rad) + rodRoot(std::sin(angle_rad)));
    }

    T crankShaftAngleOffset_rad;
    T normalizedConnetingRodLength = T(2);
    Cylinder<T>* cylinder;
    Crankshaft<T>* crankshaft;
};

#include "cylinder.hpp"
#include "crankshaft.hpp"
