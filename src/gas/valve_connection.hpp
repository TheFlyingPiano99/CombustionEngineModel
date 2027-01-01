#pragma once
#include <algorithm>
#include <cmath>
#include <numbers>
#include <stdexcept>
#include "gas/gas_connection.hpp"

namespace SimulatorSandbox {

/*
    Cam-driven poppet valve that sets the flow area of a gas connection from the crankshaft angle.

    Valve timing is given in crankshaft angle within one valve cycle: openingAngle_rad is where the valve
    starts to lift, openDuration_rad how long it stays open. The cycle lasts one camshaft turn, i.e.
    2*pi / camToCrankRatio of crank rotation (4*pi for a four-stroke engine, where the cam turns at half speed).

    Lift follows a smooth sin^2 profile peaking at maxLift_m. The flow area is the smaller of the curtain
    area (pi * d * lift) and the throat area (pi * d^2 / 4). The connection's discharge coefficient stays the
    loss factor of this geometric area.

    The crankshaft reports its angle wrapped to [0, 2*pi), so the valve unwraps it to follow multi-turn cycles;
    this requires less than half a turn of rotation between updates.
*/
template<class T>
class ValveConnection {
public:
    ValveConnection(T valveDiameter_m, T maxLift_m, T openingAngle_rad, T openDuration_rad,
                    T crankshaftAngleOffset_rad = T(0), T camToCrankRatio = T(0.5))
        : valveDiameter_m(valveDiameter_m), maxLift_m(maxLift_m), openingAngle_rad(openingAngle_rad),
          openDuration_rad(openDuration_rad), crankshaftAngleOffset_rad(crankshaftAngleOffset_rad),
          cycleLength_rad(T(2) * std::numbers::pi_v<T> / camToCrankRatio) {
        if (!std::isfinite(valveDiameter_m) || valveDiameter_m <= T(0)
            || !std::isfinite(maxLift_m) || maxLift_m <= T(0)
            || !std::isfinite(openingAngle_rad) || !std::isfinite(crankshaftAngleOffset_rad)
            || !std::isfinite(camToCrankRatio) || camToCrankRatio <= T(0)
            || !std::isfinite(openDuration_rad) || openDuration_rad <= T(0)
            || openDuration_rad > cycleLength_rad) {
            throw std::invalid_argument(
                "Valve needs positive diameter, lift and cam ratio, and an open duration within one cycle");
        }
    }

    ValveConnection(const ValveConnection&) = delete;
    ValveConnection& operator=(const ValveConnection&) = delete;

    void applyCrankshaftAngle_rad(T angle_rad) {
        if (!std::isfinite(angle_rad)) {
            throw std::invalid_argument("Crankshaft angle must be finite");
        }
        if (!initialized) {
            cycleAngle_rad = wrap(crankshaftAngleOffset_rad + angle_rad, cycleLength_rad);
            initialized = true;
        } else {
            constexpr T fullTurn = T(2) * std::numbers::pi_v<T>;
            T delta = std::remainder(angle_rad - previousCrankAngle_rad, fullTurn);
            cycleAngle_rad = wrap(cycleAngle_rad + delta, cycleLength_rad);
        }
        previousCrankAngle_rad = angle_rad;
        lift_m = liftAt(cycleAngle_rad);
        if (gasConnection) {
            gasConnection->setOpeningArea_m2(getFlowArea_m2());
        }
    }

    void setGasConnection(GasConnection<T>* connection) {
        gasConnection = connection;
        if (gasConnection) {
            gasConnection->setOpeningArea_m2(getFlowArea_m2());
        }
    }

    T getLift_m() const { return lift_m; }
    T getCamToCrankRatio() const { return T(2) * std::numbers::pi_v<T> / cycleLength_rad; }
    // The timing it was made with (see the constructor), for drawing its cam lobe and valve.
    T getValveDiameter_m() const { return valveDiameter_m; }
    T getMaxLift_m() const { return maxLift_m; }
    T getOpeningAngle_rad() const { return openingAngle_rad; }
    T getOpenDuration_rad() const { return openDuration_rad; }
    T getCrankshaftAngleOffset_rad() const { return crankshaftAngleOffset_rad; }
    T getCycleLength_rad() const { return cycleLength_rad; }
    const GasConnection<T>* getGasConnection() const { return gasConnection; }

    // Angle within the valve cycle, in crankshaft radians in [0, cycle length).
    T getCycleAngle_rad() const { return cycleAngle_rad; }

    T getFlowArea_m2() const {
        const T curtainArea = std::numbers::pi_v<T> * valveDiameter_m * lift_m;
        const T throatArea = T(0.25) * std::numbers::pi_v<T> * valveDiameter_m * valveDiameter_m;
        return std::min(curtainArea, throatArea);
    }

private:
    static T wrap(T angle, T period) {
        angle = std::fmod(angle, period);
        return angle < T(0) ? angle + period : angle;
    }

    T liftAt(T cycleAngle) const {
        const T sinceOpening = wrap(cycleAngle - openingAngle_rad, cycleLength_rad);
        if (sinceOpening >= openDuration_rad) {
            return T(0);
        }
        const T s = std::sin(std::numbers::pi_v<T> * sinceOpening / openDuration_rad);
        return maxLift_m * s * s;
    }

    T valveDiameter_m;
    T maxLift_m;
    T openingAngle_rad;
    T openDuration_rad;
    T crankshaftAngleOffset_rad = T(0);
    T cycleLength_rad;
    T cycleAngle_rad = T(0);
    T previousCrankAngle_rad = T(0);
    T lift_m = T(0);
    bool initialized = false;
    GasConnection<T>* gasConnection = nullptr;
};

} // namespace SimulatorSandbox
