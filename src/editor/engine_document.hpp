#pragma once
#include <filesystem>
#include "engine/combustion_engine.hpp"
#include "editor/engine_schematic.hpp"
#include "layout/gauge_ranges.hpp"

// A cold-start assembly, not a save of a running solver. All references are
// indices in this document. The scene model selects stand dimensions only.
namespace engine_document {
    struct Volume {
        FuelComposition<float> charge;
        float volume_m3, wall_K, capacity_J_K, conductance_W_K, ambient_K;
        bool reservoir;
    };
    struct Passage {
        std::size_t from, to;
        float area_m2, discharge;
    };
    struct Cam {
        std::size_t passage;
        float diameter_m, lift_m, opening_rad, duration_rad, offset_rad, ratio;
    };
    struct Scavenging {
        std::size_t crankcase, transfer;
        float compression, width_m, edgeDrop;
    };
    struct Blower {
        SuperchargerParameters<float> parameters;
        std::size_t first, second;
    };
    struct Ignition {
        unsigned magnetos;
        float cycle_rad, advance_rad, duration_rad, voltage_V, corner_rad_s, drag_Nm;
    };

    struct Document {
        std::string name;
        EngineSceneModel model;
        EngineGaugeRanges ranges;
        std::array<std::size_t, 2> exhaustPipes, tailpipes;
        std::size_t intake, throttle;
        std::vector<Volume> volumes;
        std::vector<Passage> passages;
        std::vector<Cam> cams;
        std::optional<Scavenging> scavenging;
        InjectionSystemParameters<float> carburettor;
        float throttleOpening, mixture;
        std::optional<Blower> blower;
        EngineBlockParameters<float> block;
        engine_editor::Design<float> design;
        float crankInertia, crankFriction, crankAngle_rad, crankSpeed_rad_s;
        Ignition ignition;
        std::optional<StarterMotorParameters<float>> starter;
        std::optional<InertiaStarterParameters<float>> inertiaStarter;
        float hubShaftInertia, shaftFriction, ratio;
        PropellerParameters<float> propeller;
        float hubX_m;
        PropellerPitchMode pitchMode;
        float governorRPM, commandedOffset_rad;
        std::optional<OilSystemParameters<float>> oil;
        std::optional<CoolantSystemParameters<float>> coolant;
        std::optional<ElectricalParameters<float>> electrical;
        EngineLayout<float> layout;
        std::vector<engine_schematic::CardEdit> drawing;

        CombustionEngine<float> assemble(const engine_editor::Design<float>& dimensions) const;
    };

    Document load(const std::filesystem::path& path);
    void save(const Document& document, const std::filesystem::path& path);
}
