#pragma once
#include <array>
#include <filesystem>
#include <string_view>
#include <variant>
#include "mechanics/measured_assembly.hpp"
#include "engine/combustion_engine.hpp"
#include "editor/engine_schematic.hpp"
#include "editor/physical_input.hpp"
#include "layout/gauge_ranges.hpp"

namespace SimulatorSandbox {

// A cold-start assembly, not a save of a running solver. All references are
// indices in this document. The scene model selects stand dimensions only.
namespace engine_document {
    template<class T>
    struct BasicDocument {
        struct Volume {
            FuelComposition<T> charge;
            T volume_m3, wall_K, capacity_J_K, conductance_W_K, ambient_K;
            bool reservoir;
            T gasWallRate_per_s = T(10);
        };
        struct Passage {
            std::size_t from, to;
            T area_m2, discharge;
        };
        struct Cam {
            std::size_t passage;
            T diameter_m;
            std::optional<T> lift_m;
            T opening_rad, duration_rad, offset_rad, ratio;
        };
        struct Scavenging {
            std::size_t crankcase, transfer;
            T compression, width_m, edgeDrop;
            // Piston-controlled exhaust and pressure-operated reed, when fitted.
            std::optional<std::size_t> exhaustPort, reed;
            T exhaustWidth_m{}, exhaustEdgeDrop{};
        };
        struct Blower {
            SuperchargerParameters<T> parameters;
            std::size_t first, second;
            std::optional<CoolantSystemParameters<T>> chargeCooling;
        };
        struct Ignition {
            unsigned magnetos;
            T cycle_rad, advance_rad, duration_rad, voltage_V, corner_rad_s, drag_Nm;
            std::vector<DistributorCircuit> distributors;
            T additionalAdvance_rad{}, fullAdvanceThrottle = T(1);
        };

        std::string name;
        SceneModel model;
        EngineGaugeRanges ranges;
        std::array<std::size_t, 2> exhaustPipes, tailpipes;
        std::size_t intake, throttle;
        std::vector<Volume> volumes;
        std::vector<Passage> passages;
        std::vector<Cam> cams;
        std::optional<Scavenging> scavenging;
        InjectionSystemParameters<T> carburettor;
        std::optional<DieselParameters<T>> diesel;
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
        std::shared_ptr<const MeasuredAssembly> reference;
        PhysicalDrawing physical;

        ResolvedDrawing resolve(const engine_editor::Design<T>& dimensions) const;
        CombustionEngine<T> assemble(const engine_editor::Design<T>& dimensions) const;
    };

    using Document = BasicDocument<float>;

    template<class T = float>
    BasicDocument<T> load(const std::filesystem::path& path);
    // Only the order and file names are built in. Never cache a drawing between desk selections.
    inline constexpr std::array<std::string_view, 14> stockNames{
        "v8", "v12", "two-stroke", "ford-gaa", "allison-v1710-f3r", "continental-r975-c4", "jacobsen-ge12b",
        "packard-v1650-7", "canal-launch", "danube-t4", "om352", "seven", "balilla", "170v"};
    inline Document loadStock(const std::filesystem::path& directory, std::size_t index) {
        return load(directory / (std::string(stockNames.at(index)) + ".xml"));
    }

    using Drawing = std::variant<Document, MeasuredAssembly>;
    Drawing loadDrawing(const std::filesystem::path& path, bool inspect = false);
    void save(const MeasuredAssembly& document, const std::filesystem::path& path);
    void save(const Document& document, const std::filesystem::path& path);
}

} // namespace SimulatorSandbox
