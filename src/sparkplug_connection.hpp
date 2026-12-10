#pragma once
#include <cmath>
#include <numbers>
#include "pipe_component.hpp"
#include "magneto.hpp"

template<class T>
class Crankshaft;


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

    void setMagneto(Magneto<T>* magneto) {
        this->magneto = magneto;
    }

    bool isFiring() {
        return firing;
    }

    void applyCrankshaftAngle_rad(T angle_rad) {
        // Angle travelled past the firing angle, in [0, 2*pi), so the window may span the 2*pi -> 0 wrap.
        constexpr T fullTurn = T(2) * std::numbers::pi_v<T>;
        T angleDifference = std::fmod(angle_rad - firingAngle_rad, fullTurn);
        if (angleDifference < T(0)) {
            angleDifference += fullTurn;
        }
        firing = angleDifference <= firingAngleWindow_rad;
        T voltage = T(0);
        if (magneto) {
            voltage = magneto->getVoltage();
        }
        if (pipeComponent) {
            if (firing && voltage >= jumpVoltage) {   // Only create spark if the voltage exceeds the jump voltage
                magneto->discharge();
                pipeComponent->setSpark(true);
                return;
            }
            pipeComponent->setSpark(false);
        }
    }

private:
    PipeComponent<T>* pipeComponent = nullptr;

    T firingAngle_rad;
    T firingAngleWindow_rad;
    bool firing = false;
    Crankshaft<T>* crankshaft = nullptr;
    Magneto<T>* magneto = nullptr;
    T jumpVoltage = T(8000);
};