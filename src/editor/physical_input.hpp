#pragma once
#include "engine/duct_profile.hpp"
#include <cstddef>
#include <compare>
#include <map>
#include <string>
#include <vector>

namespace SimulatorSandbox {

namespace engine_document {
// Component IDs are passage and cam indices, or stamped cylinder numbers.
// Plug slot identifies the magneto circuit. Global dimensions use ID zero.
enum class Quantity {
    bore, stroke, rodRatio, compression, pistonMass,
    ductLength, inletArea, outletArea, wallThickness, roughness,
    valveDiameter, valveLift, portArea,
    headArea, plugX, plugY, plugDepth,
    density, specificHeat, conductivity, ringWidth, journalRadius, bearingClearance,
    pistonArea, displacement, clearanceVolume, ductVolume,
    premixRatio, oilDensity, oilViscosity40, oilViscosity100, oilSpecificHeat, oilVogelTemperature,
    journalLength, journalDensity, journalSpecificHeat, journalConductivity, journalStart,
    journalCapacity, journalConductance, caseCapacity, caseConductance, caseGasRate
};
enum class Origin { measured, documented, derived, estimated, userDefined };

struct InputId {
    Quantity quantity;
    std::size_t component = 0, slot = 0;
    auto operator<=>(const InputId&) const = default;
};

struct PhysicalInput {
    InputId id;
    double value;
    std::string unit;
    Origin origin;
    std::string source;
    bool overrideValue = false;
    bool operator==(const PhysicalInput&) const = default;
};

struct PhysicalDrawing {
    unsigned version = 1;
    std::vector<PhysicalInput> inputs;
    bool operator==(const PhysicalDrawing&) const = default;
};

struct ResolvedInput {
    PhysicalInput input;  // Always SI, including values supplied in drawing units.
    std::vector<InputId> dependencies;
    bool supported;
};

struct ResolvedDrawing {
    struct Runner {
        std::size_t owner, route; // lumped gas volume and physical route
        std::vector<std::size_t> passages; // parallel valves share one duct
    };
    std::vector<Runner> runners;
    std::map<std::size_t,DuctProfile> profiles; // primary passage ID
    struct Exhaust {
        std::size_t tail{}, branches{};
        double volume_m3{}, collector_m3{}, outletArea_m2{};
    };
    std::map<std::size_t,Exhaust> exhaust; // owner volume ID
    std::vector<ResolvedInput> fields;
    std::map<InputId, std::size_t> index;
    const ResolvedInput& at(InputId id) const { return fields.at(index.at(id)); }
    double value(InputId id) const { return at(id).input.value; }
};

std::string inputName(InputId id);
}

} // namespace SimulatorSandbox
