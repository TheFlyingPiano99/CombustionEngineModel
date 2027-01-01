#pragma once
#include "layout/propeller_geometry.hpp"
#include "hydraulics/fluid_loss.hpp"
#include <array>
#include <memory>
#include <optional>
#include <vector>
#include "mechanics/engine_block.hpp"
#include "layout/engine_layout.hpp"

namespace SimulatorSandbox {

// 3D model the scene draws for the engine.
enum class SceneModel { v8, v12, singleTwoStroke, inlineSix, inlineFour };

template<class T>
struct SceneState {
    struct Exhaust {
        T wallTemperature_K{};
        T gasTemperature_K{};
        T exhaustFraction{};
        double dischargedMass_kg{};
        double burnedFuel_kg{};
    };

    // What fills a gas volume, as mass fractions: fuel (liquid, vapour and gas), burnt exhaust gas and air (the
    // rest); burning while a flame front runs through it.
    struct Gas {
        T fuelFraction{};
        T exhaustFraction{};
        T temperature_K = T(293);
        T wallTemperature_K = T(293);
        bool burning = false;
    };

    struct Governor {
        T targetRPM{}, bladeAngle_rad{}, command_rad{}, pumpFlow_m3_s{}, ramFlow_m3_s{};
        bool automatic{};
    };
    std::optional<Governor> governor;

    struct Lubrication {
        T temperature_K{};
        T pressure_kPa{};
        T flow_m3_s{};
        FluidInventory inventory;
    };

    struct Coolant {
        T temperature_K{};
        T flow_m3_s{};           // through the radiator
        T radiatorOpening{};
        bool boiling = false;
        FluidInventory inventory;
    };

    struct LiquidSpan {
        T from_m{}, to_m{};        // stations along the layout polyline
        T fromPressure_Pa{}, toPressure_Pa{};
        T flow_m3_s{};             // positive along the route
        T speed_m_s{};
    };

    struct GasLink {
        std::size_t fromPipe{}, toPipe{}; // simulated gas volumes, not layout routes
        double transferredMass_kg{};    // signed, positive from first to second
        std::optional<std::size_t> valve;
    };

    struct PipeFitting {
        struct LiquidFlow {
            std::size_t pipe;
            T start_m, junction_m;
        };
        PipeRoute<T> route;
        std::optional<std::size_t> layoutPipe; // parent route, absent for generated fuel lines
        std::optional<LiquidFlow> liquidFlow;
    };

    struct RadiatorValve {
        static constexpr engine_components::Valve hardware{engine_components::Valve::Motion::butterfly};
        LayoutPoint<T> inlet_m, upstream_m;
        T diameter_m;
        std::size_t pipe, vessel;
        bool atBack;
    };

    // Per layout electric device and wire (EngineLayout::electricDevices, wires).
    struct Electrics {
        std::vector<T> deviceVoltage_V;
        std::vector<bool> deviceEnergised;
        std::vector<T> wireCurrent_A;
        std::vector<T> wireVoltageFrom_V, wireVoltageTo_V;
        std::vector<T> deviceMotorSpeed;    // a pump's speed over its rated speed
        T nominalVoltage_V{};
        T groundPowerCurrent_A{};
        bool generatorOnline = false;
        engine_components::Switch groundPower;
    };

    struct FuelSupply {
        T tankCapacity_m3{};
        T tankFill{};
        double pumpedVolume_m3{};
        double boostVolume_m3{};
    };

    struct Starter {
        T flywheelAngle_rad{};
        T flywheelSpeed_rad_s{};
        T engagement{};          // clutch pressure while the jaw is meshed
        bool meshed = false;
        bool winding = false;
    };

    struct Supercharger {
        T impellerAngle_rad{};
        T impellerSpeed_rad_s{};
        bool engaged = false;
        bool highGear = false;
        bool slipping = false;
    };

    SceneModel model = SceneModel::v8;
    double time_s{};
    std::vector<bool> leadSparking;
    EngineBlockPose<T> block;
    T crankshaftAngle_rad{};
    // The crank angle within the valve cycle: crankshaftAngle_rad plus whole turns, over two turns for a four-stroke,
    // so the camshafts and valves (EngineLayout::valves) stand where the physics has them.
    T crankCycleAngle_rad{};
    T crankshaftSpeed_rad_s{};              // for the view's motion blur of the moving parts
    T propellerAngle_rad{};
    T propellerSpeed_rad_s{};               // for the view's motion blur between frames
    T propellerDiameter_m{}; // zero without a propeller
    unsigned propellerBladeCount = 3;
    T propellerPitchToDiameter = T(0.8);    // design pitch of the blade twist
    T propellerChordScale = T(1);
    BladeType bladeType = BladeType::standard;
    BladeMaterial bladeMaterial = BladeMaterial::aluminium;
    bool socketedWood = false;
    SpinnerShape spinner = SpinnerShape::ogive;
    bool variablePitch = true;
    T propellerHubX_m{};
    T propellerPitchOffset_rad{};           // pitch control angle, added to every blade section
    std::array<Exhaust, 2> exhaust;
    std::array<std::size_t, 2> exhaustPipes{};   // the gas volumes of the two exhaust banks
    // The engine's inner arrangement (null if unknown) and what is in it now, for the X-ray view.
    std::shared_ptr<const EngineLayout<T>> layout;
    std::vector<T> pistonDrop;              // per layout cylinder: 0 at top dead centre, 1 at bottom
    std::vector<Gas> cylinderGas;           // per layout cylinder
    std::vector<Gas> pipeGas;               // per layout pipe; unused for oil and coolant pipes
    std::vector<GasLink> gasLinks;          // populated on request for the schematic
    std::vector<std::vector<LiquidSpan>> liquidSpans; // per layout pipe, split at junctions
    std::vector<T> radiatorFlow_m3_s;       // signed core flow, indexed by layout vessel
    std::shared_ptr<const std::vector<PipeFitting>> pipeFittings;
    std::shared_ptr<const std::vector<PipeRoute<T>>> oilGallery;
    std::shared_ptr<const std::vector<RadiatorValve>> radiatorValves;
    std::vector<T> valveLift_m;             // per layout valve, the physics' lift (EngineLayout::valves)
    std::optional<Lubrication> lubrication;
    std::optional<Coolant> coolant;
    std::optional<Coolant> chargeCoolant;
    std::optional<FuelSupply> fuelSupply;
    std::optional<Starter> starter;
    std::optional<T> pullStroke; // 1 on pull, 0 once rewound
    std::optional<Supercharger> supercharger;
    std::optional<Electrics> electrics;
    // The hangar lamp's light over its rated light: it hangs on the ground power cart, which the engine's loads
    // pull down (see ElectricalSystem).
    T hangarLampLight = T(1);
    T hangarLampCurrent_A = T(0);
    T radioCurrent_A = T(0), primary_A{}, secondary_A{};
};

} // namespace SimulatorSandbox
