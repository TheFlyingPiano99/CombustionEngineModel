#pragma once
#include <array>
#include <filesystem>
#include <string_view>
#include "engine/combustion_engine.hpp"
#include "editor/engine_schematic.hpp"
#include "layout/gauge_ranges.hpp"

// A cold-start assembly, not a save of a running solver. All references are
// indices in this document. The scene model selects stand dimensions only.
namespace engine_document {
    template<class T>
    struct BasicDocument {
        struct Volume {
            FuelComposition<T> charge;
            T volume_m3, wall_K, capacity_J_K, conductance_W_K, ambient_K;
            bool reservoir;
        };
        struct Passage {
            std::size_t from, to;
            T area_m2, discharge;
        };
        struct Cam {
            std::size_t passage;
            T diameter_m, lift_m, opening_rad, duration_rad, offset_rad, ratio;
        };
        struct Scavenging {
            std::size_t crankcase, transfer;
            T compression, width_m, edgeDrop;
        };
        struct Blower {
            SuperchargerParameters<T> parameters;
            std::size_t first, second;
        };
        struct Ignition {
            unsigned magnetos;
            T cycle_rad, advance_rad, duration_rad, voltage_V, corner_rad_s, drag_Nm;
        };

        std::string name;
        EngineSceneModel model;
        EngineGaugeRanges ranges;
        std::array<std::size_t, 2> exhaustPipes, tailpipes;
        std::size_t intake, throttle;
        std::vector<Volume> volumes;
        std::vector<Passage> passages;
        std::vector<Cam> cams;
        std::optional<Scavenging> scavenging;
        InjectionSystemParameters<T> carburettor;
        T throttleOpening, mixture;
        std::optional<Blower> blower;
        EngineBlockParameters<T> block;
        engine_editor::Design<T> design;
        T crankInertia, crankFriction, crankAngle_rad, crankSpeed_rad_s;
        Ignition ignition;
        std::optional<StarterMotorParameters<T>> starter;
        std::optional<InertiaStarterParameters<T>> inertiaStarter;
        T hubShaftInertia, shaftFriction, ratio;
        PropellerParameters<T> propeller;
        T hubX_m;
        PropellerPitchMode pitchMode;
        T governorRPM, commandedOffset_rad;
        std::optional<OilSystemParameters<T>> oil;
        std::optional<CoolantSystemParameters<T>> coolant;
        std::optional<ElectricalParameters<T>> electrical;
        EngineLayout<T> layout;
        std::vector<engine_schematic::CardEdit> drawing;

        CombustionEngine<T> assemble(const engine_editor::Design<T>& dimensions) const;
    };

    using Document = BasicDocument<float>;

    template<class T = float>
    BasicDocument<T> load(const std::filesystem::path& path);
    // Only the order and file names are built in. Never cache a drawing between desk selections.
    inline constexpr std::array<std::string_view, 3> stockNames{"v8", "v12", "two-stroke"};
    inline Document loadStock(const std::filesystem::path& directory, std::size_t index) {
        return load(directory / (std::string(stockNames.at(index)) + ".xml"));
    }

    void save(const Document& document, const std::filesystem::path& path);
}
