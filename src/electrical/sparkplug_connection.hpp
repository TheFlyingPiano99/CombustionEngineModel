#pragma once
#include <cmath>
#include <cstddef>
#include <numbers>
#include "gas/pipe_component.hpp"
#include "electrical/magneto.hpp"

namespace SimulatorSandbox {

template<class T>
class Crankshaft;

/*
    Spark plug in a cylinder pipe, fed by one distributor output of a magneto. It sparks while the crank is
    within firingAngleWindow_rad after firingAngle_rad (crank angle in one turn) and its magneto output carries
    at least the jump voltage. A cylinder may hold several plugs (dual ignition): the crankshaft clears the
    cylinders' spark state with clearSpark before applying the plugs, so any firing plug ignites the charge.
*/
template<class T>
class SparkplugConnection {
public:
    SparkplugConnection(T firingAngle_rad = T(0), T firingAngleWindow_rad = std::numbers::pi_v<T> / T(3))
        : firingAngle_rad(firingAngle_rad), firingAngleWindow_rad(firingAngleWindow_rad) {}

    void setCylinderPipeComponent(PipeComponent<T>* component) {
        pipeComponent = component;
    }

    void setCrankshaft(Crankshaft<T>* crankshaft) {
        this->crankshaft = crankshaft;
    }

    void setMagneto(Magneto<T>* magneto, std::size_t distributorOutput = 0) {
        this->magneto = magneto;
        this->distributorOutput = distributorOutput;
    }

    std::size_t getDistributorOutput() const { return distributorOutput; }

    bool connectedTo(const Magneto<T>* source, const PipeComponent<T>* chamber) const {
        return source == magneto && chamber == pipeComponent;
    }

    bool isFiring() {
        return firing;
    }

    // True if the plug sparked at the last applied angle.
    bool isSparking() const { return sparking; }

    void clearSpark() {
        if (pipeComponent) {
            pipeComponent->setSpark(false);
        }
    }

    void applyCrankshaftAngle_rad(T angle_rad) {
        // Angle travelled past the firing angle, in [0, 2*pi), so the window may span the 2*pi -> 0 wrap.
        constexpr T fullTurn = T(2) * std::numbers::pi_v<T>;
        T angleDifference = std::fmod(angle_rad + (magneto ? magneto->getAdditionalAdvance_rad() : T(0)) - firingAngle_rad, fullTurn);
        if (angleDifference < T(0)) {
            angleDifference += fullTurn;
        }
        firing = angleDifference <= firingAngleWindow_rad;
        const T voltage = magneto ? magneto->getVoltage(distributorOutput) : T(0);
        sparking = pipeComponent && firing && voltage >= jumpVoltage;
        if (sparking) {
            magneto->discharge();
            pipeComponent->setSpark(true);
        }
    }

private:
    PipeComponent<T>* pipeComponent = nullptr;

    T firingAngle_rad;
    T firingAngleWindow_rad;
    bool firing = false;
    bool sparking = false;
    Crankshaft<T>* crankshaft = nullptr;
    Magneto<T>* magneto = nullptr;
    std::size_t distributorOutput = 0;
    T jumpVoltage = T(8000);
};

} // namespace SimulatorSandbox
