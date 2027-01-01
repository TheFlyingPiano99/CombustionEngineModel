# How the workshop fits together

[Back to the simulator](../README.md) · [Open the package diagram at full size](packages.svg)

![UML packages. The application connects the editor, rendering and audio to the engine. The model combines mechanics, gas, electrical and liquid systems with airflow.](packages.svg)

The folder names describe responsibilities, not separate executables. For example, a piston is in **mechanics** because it changes cylinder volume and applies force. Its gas parcel is in **gas**. The parts' dimensions and placement belong to **layout**, so neither the renderer nor the editor needs its own engine model.

## SimulatorSandbox and Passing Through

Passing Through is the game. Its CMake project and root C++ namespace are both named `SimulatorSandbox`. The global `main` delegates to `SimulatorSandbox::run`. The diagrams omit the common namespace prefix. For example, `Scene` means [SimulatorSandbox::Scene](../src/render/scene.hpp), and the renderer is [SimulatorSandbox::VulkanView](../src/render/vulkan_view.hpp). Subsystem names such as `SimulatorSandbox::world` and `SimulatorSandbox::delivery` follow the same convention.

## System class diagram

Each box groups types by subsystem. A filled diamond means ownership, a hollow triangle means inheritance, a solid arrow is a reference and a dashed arrow is a dependency. Template parameters, helper types and most fields are omitted. The application entry point is a free function, not a controller class.

```mermaid
classDiagram
    direction TB
    namespace Application {
        class AvatarOptions
        class Run
    }
    namespace TestConditions {
        class Atmosphere
        class Archive
        class Profile
        class Point
    }
    namespace Editor {
        class Document
        class Panel
        class Design
        class PartRef
    }
    namespace Layout {
        class EngineLayout
    }
    namespace Engine {
        class CombustionEngine {
            +evolveState()
            +getSceneState()
            +startExhaustRecording()
        }
        class SceneState
    }
    namespace Gas {
        class PipeComponent
        class GasConnection
    }
    namespace Mechanics {
        class MechanicalComponent
        class Driveshaft
        class Propeller
        class PropellerAirflowCoupling
    }
    namespace Electrical {
        class ElectricalSystem
    }
    namespace Hydraulics {
        class LubricationSystem
        class CoolantSystem
        class HydraulicLayout
    }
    namespace Common {
        class CircuitBranch
        class CircuitSolution
    }
    namespace Audio {
        class ExhaustAudioPump
        class EngineAudioSynthesis
    }
    namespace Airflow {
        class CFD_simulation
        class AirflowField
    }
    namespace Workshop {
        class AirSampler
        class SmokeRake
    }
    namespace Rendering {
        class VulkanView
        class Scene
    }
    namespace Character {
        class EngineerGirl
        class EngineerAnimator
    }
    namespace Interface {
        class GUI
        class DashboardData
        class ControlInput
    }
    Document *-- Design
    Document *-- EngineLayout
    Document ..> CombustionEngine : assembles from XML
    Panel --> PartRef : follows
    Panel ..> Design : edits
    Panel ..> CombustionEngine : rebuilds
    CombustionEngine *-- EngineLayout
    CombustionEngine ..> SceneState : snapshots
    SceneState --> EngineLayout
    CombustionEngine *-- PipeComponent
    CombustionEngine *-- GasConnection
    CombustionEngine *-- MechanicalComponent
    MechanicalComponent <|-- Driveshaft
    Driveshaft *-- Propeller
    Propeller --> PropellerAirflowCoupling
    CFD_simulation --> PropellerAirflowCoupling
    CFD_simulation ..> AirflowField : publishes
    AirSampler --> AirflowField
    MechanicalComponent <|-- LubricationSystem
    MechanicalComponent <|-- CoolantSystem
    CombustionEngine *-- HydraulicLayout
    CombustionEngine *-- ElectricalSystem
    HydraulicLayout ..> CircuitSolution
    ElectricalSystem ..> CircuitSolution
    ElectricalSystem ..> CircuitBranch
    ExhaustAudioPump --> CombustionEngine : samples
    ExhaustAudioPump *-- EngineAudioSynthesis
    VulkanView *-- Scene
    VulkanView ..> GUI
    VulkanView ..> PartRef : picks
    AvatarOptions ..> VulkanView : avatar path
    Run ..> CombustionEngine : sweep and integrate
    Run ..> Atmosphere : test pressure
    Run ..> Archive : completed run
    Archive *-- Profile
    Profile *-- Point
    GUI ..> Archive : paper charts
    CombustionEngine ..> Atmosphere
    CFD_simulation ..> Atmosphere
    GUI ..> ControlInput : returns
    GUI ..> DashboardData : displays
    DashboardData --> SceneState : borrows
    Scene ..> SceneState : draws
    Scene ..> AirSampler : advects smoke
    Scene ..> SmokeRake
    Scene *-- EngineerGirl
    Scene *-- EngineerAnimator
```

[The application loop](../src/app/main.cpp) chooses the engine profile and wires the systems together. The V8, V12 and two-stroke are different assemblies of the same [engine class](../src/engine/combustion_engine.hpp). A design change can replace the assembly. The application stops the workers that read it before replacement, restores the selection where possible, and reconnects the new assembly.

## Gas, ignition and mechanical work

```mermaid
classDiagram
    direction LR
    namespace GasExchange {
        class PipeComponent
        class FuelComposition
        class GasConnection
        class InjectionSystem
        class ValveConnection
        class Supercharger
    }
    namespace Drive {
        class Cylinder
        class CrankshaftConnection
        class Crankshaft
        class Transmission
        class Driveshaft
        class EngineBlock
        class InertiaStarter
        class Propeller
    }
    namespace Ignition {
        class Magneto
        class SparkplugConnection
    }
    PipeComponent *-- FuelComposition
    GasConnection --> "2" PipeComponent : exchanges gas
    ValveConnection --> GasConnection : sets opening
    InjectionSystem --> GasConnection : meters fuel
    Supercharger ..> GasConnection : impeller work
    Cylinder --> PipeComponent : changes volume
    CrankshaftConnection --> Cylinder
    CrankshaftConnection --> Crankshaft
    Crankshaft --> ValveConnection : times
    SparkplugConnection --> Magneto
    SparkplugConnection --> Crankshaft
    SparkplugConnection --> PipeComponent : ignites
    InertiaStarter ..> Crankshaft : starting torque
    Transmission --> Crankshaft
    Transmission --> Driveshaft
    Driveshaft *-- Propeller
    Driveshaft ..> EngineBlock : reaction load
```

The [gas connection](../src/gas/gas_connection.hpp) transfers mass and energy. A passive opening has no momentum state, so a nearly equalized pair should not alternate flow direction from one numerical step to the next. The pressure-head limit uses the adiabatic response of the two volumes. Fixed reservoirs contribute no pressure change. This is a local approximation, not an acoustic wave solver.

## Electrical and hydraulic networks

The [electrical solver](../src/electrical/electrical_system.hpp) and [liquid network](../src/hydraulics/hydraulic_network.hpp) both call [solveCircuitNetwork](../src/common/circuit_network.hpp). They share the linear algebra, not the physical state. Electrical branches carry current driven by voltages. Liquid branches carry flow driven by pressure differences. The [plumbing check](../src/hydraulics/fluid_circuit.hpp) tests whether the routed parts actually form a circuit.

```mermaid
classDiagram
    direction LR
    namespace Geometry {
        class EngineLayout
        class WireLayout
        class ElectricDeviceLayout
        class VesselLayout
        class PipeRoute
    }
    namespace Electrics {
        class WorkshopPower
        class ElectricalSystem
        class ElectricalStatus
        class ElectricDeviceStatus
    }
    namespace Liquids {
        class HydraulicLayout
        class Topology
        class Solution
        class Report
        class Port
    }
    namespace SharedSolver {
        class CircuitBranch
        class CircuitSolution
    }
    EngineLayout *-- WireLayout
    EngineLayout *-- ElectricDeviceLayout
    EngineLayout *-- PipeRoute
    EngineLayout *-- VesselLayout
    ElectricalSystem ..> EngineLayout : wires and loads
    ElectricalSystem ..> WorkshopPower
    ElectricalSystem ..> ElectricalStatus : reports
    ElectricalStatus *-- ElectricDeviceStatus
    ElectricalSystem ..> CircuitBranch
    ElectricalSystem ..> CircuitSolution
    Topology ..> EngineLayout : routes
    Report ..> Port : connectivity
    HydraulicLayout *-- Topology
    HydraulicLayout *-- Solution
    Solution ..> CircuitBranch : solver input
    Solution ..> CircuitSolution : solver output
```

`HydraulicLayout` is nested in `CombustionEngine`. The two instances track oil and coolant separately. `Topology` and `Solution` are in `hydraulic_network`. Their dependencies above include the free functions that build and solve them.

## Sound and playback

```mermaid
classDiagram
    direction LR
    namespace Sampling {
        class PressureRecording
        class AudioRateGovernor
        class ExhaustAudioPump
        class ExhaustRadiation
    }
    namespace Synthesis {
        class EngineAudioSynthesis
        class PropellerSound
        class StarterSound
        class SuperchargerSound
        class AtmosphericPropagation
        class AudioOutput
    }
    namespace Radio {
        class Player
        class Receiver
        class Tuner
        class RadioStream
        class Directory
    }
    Tuner --> Directory : dial and station selection
    Player *-- RadioStream : live source
    RadioStream --> Directory : geographic ranking
    AudioRateGovernor ..> ExhaustAudioPump : queue feedback
    ExhaustAudioPump ..> PressureRecording : drains via engine
    ExhaustAudioPump ..> ExhaustRadiation : worker state
    ExhaustAudioPump *-- EngineAudioSynthesis
    EngineAudioSynthesis *-- PropellerSound
    EngineAudioSynthesis *-- StarterSound
    EngineAudioSynthesis *-- SuperchargerSound
    EngineAudioSynthesis *-- AtmosphericPropagation
    EngineAudioSynthesis *-- AudioOutput
    Player ..> Receiver
    Player ..> AudioOutput : separate stream
```

The [pump](../src/audio/exhaust_audio_pump.hpp) reads two synchronized signals. The recorder displays **internal pipe pressure**. [Exhaust radiation](../src/audio/engine_audio_synthesis.hpp) differentiates **summed outlet mass flow** after smoothing, at a one-metre reference. The listener model is separate from the camera. The [radio](../src/audio/workshop_radio.cpp) has its own receiver, noise, volume and supply-dependent behavior. The [tuner](../src/audio/radio_stations.cpp) remembers separate AM and FM positions for local and live playback. The [stream worker](../src/audio/radio_stream.cpp) downloads a geotagged catalog once, ranks it locally, then decodes the tuned HTTPS MP3 stream into a bounded mono queue at 24 kHz. A tuning generation invalidates obsolete requests and buffered samples. Only one source feeds the receiver; ambience and dialogue remain independent. The offline radio test uses a bundled recording. Run `radio_stream_tests --live` explicitly to exercise real station discovery and decoding on both bands.

## Workshop and editor

```mermaid
classDiagram
    direction LR
    namespace View {
        class VulkanView
        class Scene
        class Canvas
        class Frame
        class GUI
    }
    namespace Drafting {
        class Panel
        class PartRef
        class PartKey
        class Graph
        class Node
        class Link
        class Placement
        class EditorReading
    }
    namespace Stand {
        class AirSampler
        class SmokeLine
        class SmokePuff
        class SmokeSpan
        class Model
        class Rig
        class EngineerAnimator
    }
    VulkanView *-- Canvas
    VulkanView *-- Chrome
    Chrome *-- Document
    GUI *-- Document
    Document ..> Canvas
    VulkanView *-- Scene
    Frame --> Canvas
    VulkanView ..> GUI : routes input
    GUI ..> Graph
    GUI ..> Placement
    Graph *-- Node
    Graph *-- Link
    Panel ..> EditorReading : properties
    GUI ..> EditorReading
    Panel *-- PartKey : survives rebuild
    Panel *-- PartRef : current selection
    VulkanView ..> PartRef : X-ray selection
    Scene *-- SmokeLine
    SmokeLine *-- SmokePuff
    Scene ..> SmokeSpan : draws spline
    Scene ..> AirSampler : transports puffs
    Scene *-- Model
    Scene *-- Rig
    Scene *-- EngineerAnimator
```

The [Vulkan view](../src/render/vulkan_view.cpp) maps input to the active station. The [GUI](../src/ui/gui.cpp) and workshop menus bind simulation state to [RmlUi documents](ui.md). The renderer submits their geometry to the same canvas as the instrument drawings. The [editor panel](../src/editor/engine_editor_panel.hpp) and [schematic](../src/editor/engine_schematic.hpp) use the same part identities as the 3D picker.

The [stand solver](../src/airflow/CFD_simulation.hpp) and the [scene's hall solver](../src/render/scene.cpp) share propeller loads but produce separate fields. The [air sampler](../src/workshop/hangar.hpp) blends their velocities near the open faces. Collision checks use the local solid mask, not a blend. Only actual emitted puffs advance in time. Hermite spline points exist only in the rendered mesh.

### Delivery state

The application opens one delivery store on the long-lived world scene. Stand transfers and Vulkan recovery retain this scene. The board and carousel derive their contents from the same state. A serial worker writes an entire transaction to a sibling temporary file and replaces `deliveries.json` in the player data directory. Only a successful write publishes an acceptance, handover or payment. The previous valid snapshot is kept as `deliveries.json.bak`. A newer save version disables writes. Benchmarks and terrain preparation scenes never open the store.

Delivery content lives in `assets/delivery/catalogue.xml`. Add e.g. `<trade name="Stationer">sealing wax|writing paper|envelopes</trade>` inside `catalogue`. Each trade owns its goods directly. Use unique trade names, separate choices with pipes and include both `{name}` and `{goods}` in each description. Rebuild to refresh packaged resources. Issued jobs retain the original printed text.
