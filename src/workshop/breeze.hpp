#pragma once
#include <cmath>

namespace SimulatorSandbox {

namespace workshop {
// Horizontal air velocity in m/s. Both solvers and the canal use simulation
// time, so the slow variations are independent of frame rate and pause.
struct Breeze {
    float x, y;

    static Breeze at(double seconds) {
        const float t = float(seconds);
        return {-.32f + .16f*std::sin(.093f*t) + .065f*std::sin(.23f*t),
                 .77f + .32f*std::cos(.071f*t) + .13f*std::sin(.17f*t)};
    }

    // The two open ends face +/-X. The long walls shelter the test stand
    // from the along-quay component, even in the fine grid without walls.
    static float throughDoors(double seconds) { return at(seconds).x; }

    float speedSquared() const { return x*x + y*y; }
};
}

} // namespace SimulatorSandbox
