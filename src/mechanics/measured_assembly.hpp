#pragma once
#include "electrical/distributor_circuit.hpp"
#include <cmath>
#include <numbers>
#include <optional>
#include <string>
#include <vector>

namespace SimulatorSandbox {

namespace engine_document {
// Partially dimensioned assemblies can be motored through a cycle without
// inventing mass, rod lengths, gas paths, or a load for the combustion solver.
// Angles increase in the engine's normal direction, starting at compression
// TDC on the first cylinder. Bank axes are clockwise from up, seen from rear.
struct MeasuredAssembly {
    enum class Arrangement { vee, radial, single };
    struct Cylinder {
        unsigned number;
        std::string id;
        double axis_deg, phase_deg;
    };
    struct Drive {
        std::string name;
        double turnsPerCrank;
        unsigned page;
    };
    struct Timing {
        double inletBeforeTDC, inletAfterBDC, exhaustBeforeBDC, exhaustAfterTDC;
        unsigned page;
    };
    struct Limit {
        std::string part, unit;
        double low, high;
        unsigned page;
    };
    struct Detail {
        std::string part, specification;
        unsigned page;
    };
    struct Plate {
        std::string label;
        unsigned page;
        int quarterTurns;
        std::string pngHex;
        std::vector<unsigned char> png() const;
    };

    std::string name, source;
    Arrangement arrangement;
    enum class Rotation { unknown, clockwise, counterclockwise };
    Rotation rotation;
    unsigned strokes, dataPage, orderPage;
    double bore_in, stroke_in, ratedRPM, ratedHP;
    std::vector<Cylinder> cylinders;
    std::vector<Drive> drives;
    std::vector<DistributorCircuit> distributors;
    std::optional<Timing> timing;
    std::vector<Limit> limits;
    std::vector<Detail> details;
    std::vector<Plate> plates;

    void validate() const;
    double displacementLitres() const {
        return cylinders.size() * std::numbers::pi / 4 * bore_in * bore_in * stroke_in * .016387064;
    }
    double meanPistonSpeed(double rpm) const { return 2 * stroke_in * .0254 * rpm / 60; }
    double ratedTorqueNm() const { return ratedHP * 745.69987158227 * 30 / (std::numbers::pi * ratedRPM); }
    double period() const { return 180. * strokes; }
    double wrap(double degrees) const {
        const double r = std::fmod(degrees, period());
        return r < 0 ? r + period() : r;
    }
    // Projection onto the plane normal to the crank. Axial stations are not
    // inferred from firing order. A radial uses just its single master throw.
    std::optional<double> throwAzimuth(const Cylinder& c, double crankDegrees) const {
        if (rotation == Rotation::unknown) return {};
        const auto& base = arrangement == Arrangement::radial ? cylinders.front() : c;
        return (base.axis_deg + (rotation == Rotation::clockwise ? 1 : -1) *
                (crankDegrees-base.phase_deg)) * std::numbers::pi / 180;
    }
    struct Events { bool inlet, exhaust; };
    // These are the specified checking windows, not estimated cam lift curves.
    Events events(const Cylinder& c, double crankDegrees) const {
        if (!timing) return {};
        const double a = wrap(crankDegrees - c.phase_deg);
        return {a >= 360 - timing->inletBeforeTDC && a < 540 + timing->inletAfterBDC,
                a >= 180 - timing->exhaustBeforeBDC && a < 360 + timing->exhaustAfterTDC};
    }
};
}

} // namespace SimulatorSandbox
