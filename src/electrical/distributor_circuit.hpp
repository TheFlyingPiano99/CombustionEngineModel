#pragma once
#include <algorithm>
#include <cmath>
#include <numbers>
#include <stdexcept>
#include <string>
#include <vector>

namespace SimulatorSandbox {

// One distributor's terminals in firing sequence. Cylinder numbers are stable
// identifiers, not offsets in the drawing (deletion may change those).
struct DistributorCircuit {
    enum class Datum { degreesBTDC, inchesBTDC };
    std::string name;
    Datum datum;
    double setting;
    unsigned page;
    std::vector<unsigned> outputs;

    double advanceRadians(double stroke_m, double rodRatio) const {
        if (!(setting >= 0)) throw std::invalid_argument("Invalid spark advance");
        if (datum == Datum::degreesBTDC) {
            if (setting >= 180) throw std::invalid_argument("Invalid spark angle");
            return setting * std::numbers::pi / 180;
        }
        // Invert the solver's slider crank, with all lengths in strokes.
        const double drop = setting * .0254 / stroke_m;
        if (!(drop >= 0 && drop <= 1 && rodRatio > .5)) throw std::invalid_argument("Invalid spark piston drop");
        const double s = rodRatio + .5 - drop;
        return std::acos(std::clamp((s*s + .25 - rodRatio*rodRatio)/s, -1., 1.));
    }

    template<class Phase>
    void checkOrder(double period, Phase phase) const {
        if (name.empty() || outputs.empty() || outputs.size() > 32)
            throw std::invalid_argument("Invalid distributor");
        const double origin = phase(outputs.front());
        for (std::size_t k = 0; k < outputs.size(); ++k) {
            const double expected = origin + k * period / outputs.size();
            if (std::ranges::count(outputs,outputs[k]) != 1 ||
                std::abs(std::remainder(phase(outputs[k])-expected,period)) > period*1e-5)
                throw std::invalid_argument("Cylinder order incompatible with distributor spacing");
        }
    }
};

} // namespace SimulatorSandbox
