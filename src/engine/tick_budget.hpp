#pragma once
#include "engine/engine_timeline.hpp"
#include <cmath>
#include <numbers>

namespace SimulatorSandbox {

namespace cycle {
// Measured cost is supplied by the host. Dwell is in simulation time.
// Each level divides a 2 ms coupling window on the 20 us engine grid.
class TickBudget {
    static constexpr std::array levels{1,2,4,5,10};
    std::size_t level{};
    Time sustained{};
public:
    static constexpr Time base = std::chrono::microseconds(20);
    void reset() { level = 0; sustained = {}; }
    int stride() const { return levels[level]; }

    void observe(Time cost, Time budget, Time elapsed, double omega, int maximum = 10,
                 bool flight = false) {
        if (cost < Time{} || budget <= Time{} || elapsed <= Time{} || !std::isfinite(omega))
            throw std::invalid_argument("Invalid engine tick budget");
        constexpr auto dwell = std::chrono::milliseconds(60);
        // Bound predicted crank travel at the current speed. The cycle
        // schedule still splits at every valve, spark and injection edge.
        const auto allowed = [&](int n) {
            return n <= maximum && std::abs(omega)*n*std::chrono::duration<double>(base).count()
                                   <= (flight ? 3.5 : 2.5)*std::numbers::pi/180;
        };
        if (level && !allowed(stride())) {
            do { --level; } while (level && !allowed(stride()));
            sustained = {};
        } else if (cost > budget && level+1 < levels.size() && allowed(levels[level+1])) {
            sustained = std::max(Time{},sustained)+elapsed;
            if (sustained >= (flight ? std::chrono::milliseconds(2) : dwell)) { ++level; sustained = {}; }
        } else if (level && cost < budget*4/5) {
            sustained = std::min(Time{},sustained)-elapsed;
            if (sustained <= -dwell) { --level; sustained = {}; }
        } else sustained = {};
    }
};
}

} // namespace SimulatorSandbox
