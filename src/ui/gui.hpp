#pragma once
#include "common/game_identity.hpp"
#include <array>
#include <memory>
namespace ui { class Document; struct Instrument; }
#include "common/performance.hpp"
#include "common/frame_monitor.hpp"
#include "audio/radio_stations.hpp"
#include <chrono>
#include <cstddef>
#include <deque>
#include <map>
#include <optional>
#include <string>
#include <vector>
#include "mechanics/engine_block.hpp"
#include "mechanics/propeller.hpp"
#include "layout/gauge_ranges.hpp"
#include "workshop/view_settings.hpp"
#include "world/world_clock.hpp"
#include "electrical/workshop_power.hpp"
#include "editor/engine_schematic.hpp"
#include "editor/engine_toolbox.hpp"
#ifdef ENGINE_VULKAN_VIEW
#include "ui/place_search.hpp"
#endif

// Blade angles at 0.75 radius of a variable-pitch propeller, in degrees.
struct PropellerPitchReading {
    float bladeAngle_deg = 0;                     // where the actuator has the blades now
    float commanded_deg = 0;                      // where the pitch buttons have set them
    float fineStop_deg = 0;
    float coarseStop_deg = 0;
    float design_deg = 0;                         // the propeller's design pitch
    float governorRPM = 0;                       // retained while the governor is off
    bool governorEnabled = false;
};

// Inertia starter: the flywheel winding up and the jaw cranking the engine.
struct InertiaStarterReading {
    float flywheelRPM = 0;
    float flywheelFraction = 0;                   // of the winding motor's no-load speed
    bool winding = false;                         // the motor winds the flywheel
    bool meshed = false;                          // the jaw cranks the engine
    bool slipping = false;                        // the slip clutch slips
};

// Two-stage supercharger: its clutch, gear and the pressures through both stages.
struct SuperchargerReading {
    bool fixedDrive = false, permanentDrive = false;
    bool singleStage = false;
    bool engaged = false;                         // the clutch couples the impellers to the crankshaft
    bool highGear = false;                        // full-supercharge (high) gear instead of moderate (low)
    bool slipping = false;                        // the clutch slips while the impellers catch up
    float impellerRPM = 0;
    float inletPressure_kPa = 0;                  // the first stage's eye, behind the throttle
    float interstagePressure_kPa = 0;
    float deliveryPressure_kPa = 0;               // in the induction manifold
    float power_kW = 0;                           // work both stages do on the charge
};

// One device of the DC electrical system: its terminal voltage and the current it delivers (negative: draws).
struct ElectricDeviceReading {
    std::string name;
    float voltage_V = 0;
    float current_A = 0;
    bool energised = false;
    bool switchable = false;                      // a load with its own switch in the electrics dialog
    bool switchedOn = false;
    float motorSpeed = -1;                        // a pump motor's speed over its rated speed; < 0 for other devices
};

// The DC electrical system: battery, ground power, generator and the bus they feed.
struct ElectricsReading {
    float gridPower_W{}, mains_A{}, winding_A{}, bridge_V{}, target_V{}, cart_V{}, radio_W{};
    float nominalVoltage_V = 24;
    float busVoltage_V = 0;
    float batteryCharge = 0;                      // state of charge (0..1)
    float batteryCurrent_A = 0;                   // discharging positive
    bool hasGenerator = false;
    float generatorRPM = 0;
    float generatorCurrent_A = 0;
    bool generatorOnline = false;                 // the cut-out has closed
    bool currentLimited = false;                  // the generator runs at its current limit
    bool batteryMaster = true;
    bool groundPower = false;
    bool generatorField = true;
    std::vector<ElectricDeviceReading> devices;
};

// One row of the engine editor dialog: a reading, a value stepped with its arrows, or a button.
struct EditorRow {
    enum class Kind { readout, stepper, button };
    std::string label;
    std::string value;                            // the reading, the stepped value or the button caption
    Kind kind = Kind::readout;
    int state = 0;                                // a readout's colour: > 0 amber (a warning), < 0 dim
};

// The engine editor: the selected part (or the whole engine block) and what can be changed about it.
struct EditorReading {
    std::string title;
    std::vector<EditorRow> rows;
};

struct AudioReading {
    float volume = 0;                             // master volume (0..1)
    float ambience = 0;                           // quay and workshop volume (0..1)
    bool liveRadio = false;
    workshop_radio::Location radioLocation;
    bool muted = false;
    bool tipVortexSound = true;                   // propeller tip vortex sound switched on
    bool propwashSound = true;                    // propwash sound switched on
    bool available = true;
    float buffer_ms = 100;                   // audio queued ahead of playback; longer rides out stutter
    float sampleRate_kHz = 25;               // exhaust pressure sampling rate = simulation step rate
    bool sampleRateReduced = false;          // lowered automatically below the chosen rate against stutter
};

// Engine readings shown on the dashboard in one frame.
struct EngineDashboardData {
    struct WorldReading {
        std::string location = "Budapest / Danube shipyard";
        double latitude = 47.4979;
        double longitude = 19.0402;
        world::LocalTime clock;
        float solarElevation_deg = 0;
        float temperature_C = 15;
        float relativeHumidity = 0.5f;
        float pressure_kPa = 101.325f;
        float windSpeed_m_s = 0;
        float windDirection_deg = 0;
        float cloudCover = 0;
        float precipitation_mm_h = 0;
        float snowfall_mm_h = 0;
        bool weatherValid = false;
         std::string weatherStatus = "WAITING FOR WEATHER";
        bool planetOverview = false;
        bool freeCamera = false;
        std::size_t locationIndex = 0;
        std::size_t locationCount = 1;
    } world;
    Atmosphere air;
    performance::Progress capture;
    const performance::Archive* profiles = nullptr;
    WorkshopPower workshopPower;
    std::string engineName = "V8 AIRCRAFT ENGINE";
    std::string avatarName;                       // engineer avatar on the 3D test stand, shown in the avatar dialog
    EngineGaugeRanges ranges;
    bool hasLubricationSystem = true;             // false hides the oil gauge (a two-stroke burns its oil)
    bool hasCoolingSystem = true;                 // false hides the coolant gauge (air-cooled engines)
    double simulatedTime_s = 0;
    double skippedRealTime_s = 0;                 // real time the simulation could not keep up with
    float crankshaftRPM = 0;
    float propellerRPM = 0;
    float manifoldPressure_kPa = 0;
    float power_kW = 0;                           // power absorbed by the propeller
    float fuelFlow_kg_h = 0;
    float airFuelRatio = 0;                       // 0 at mixture cut-off
    float exhaustTemperature_K = 0;
    float cylinderHeadTemperature_K = 0;
    float oilTemperature_K = 0;                   // oil sump temperature
    struct FluidReading {
        double level = 1, loss_kg_s = 0;
    } oilTank, coolantTank;
    float oilPressure_kPa = 0;                    // oil gallery gauge pressure
    float coolantTemperature_K = 0;               // coolant jacket temperature
    float radiatorFlow_m3_s = 0;
    float radiatorOpening = 0;
    bool coolantBoiling = false;
    std::optional<EngineBlockPose<float>> engineBlockPose;
    float throttle = 0;
    bool diesel = false;
    float mixture = 0;
    float gearRatio = 1;                          // crankshaft speed / propeller speed
    float fuelReserve_kg = 0;                     // fuel left in the tank
    float fuelCapacity_kg = 0;                    // tank capacity; 0 hides the fuel reserve reading
    AudioReading audio;
    std::optional<view_settings::Settings> viewSettings;   // the 3D view's; empty hides its dialog buttons
    view_settings::Ranges viewRanges;
    std::optional<PropellerPitchReading> propellerPitch;   // empty for a fixed-pitch propeller: no pitch plate
    int starterSwitch = 0;                        // starter switch held up (+1, engage) / down (-1, wind) / 0
    std::optional<InertiaStarterReading> inertiaStarter;   // empty for an electric starter
    bool overspeed = false;
    bool instrumentBusPowered = true;            // the feed for electrically driven gauges
    std::optional<ElectricsReading> electrics;    // empty without an electrical system
    std::optional<PropellerParameters<float>> propellerDesign;
    float hubX_m = 0, shaftStart_m = 0;
    bool independentIgnition = false, pullStarter = false;
    std::optional<EditorReading> editor;          // the editor dialog's rows; empty while the editor is closed
    const EngineSceneState<float>* schematicScene = nullptr; // borrowed for draw()
    std::optional<engine_editor::PartRef> editorSelection;
    bool canUndo = false, canRedo = false, incomplete = false;
    std::optional<SuperchargerReading> supercharger;   // empty without a supercharger: no boost gauges
    bool slowCrank = false;                       // the slow-cranking drive turns the propeller
    bool paused = false;
    std::vector<bool> magnetosEnabled;
    std::vector<float> exhaustPressureWave_kPa;   // most recent exhaust pressure samples, oldest first
    double exhaustPressureSamplePeriod_s = 1e-5;
    std::string status;                           // message line, e.g. a simulation error
};

// Operator commands read from the keyboard and mouse in one frame.
struct EngineControlInput {
    std::optional<Atmosphere> atmosphere;
    bool startProfile = false, cancelProfile = false, deleteProfile = false;
    int profileStep = 0;
    float throttleChange = 0;                     // change of the throttle position (0..1) this frame
    float mixtureChange = 0;                      // change of the mixture setting (0..1) this frame
    float volumeChange = 0;                       // change of the volume lever (0..1) this frame
    int audioBufferChange = 0;                    // steps up / down the audio buffer sizes this frame
    int audioSampleRateChange = 0;                // steps up / down the audio sample rates this frame
    bool toggleGovernor = false;
    float governorRPMChange = 0;
    bool fitToBoat = false;
    float appliedHubX_m = 0;
    float appliedRatio = 1;                       // only consumed with applyPropeller
    float appliedGovernorMaximum_rpm = 0;
    float pitchChange_deg = 0;                    // change of the commanded propeller blade angle this frame
    std::optional<float> throttlePosition;        // set while a lever is dragged with the mouse
    std::optional<float> mixturePosition;
    bool replenishOil = false, replenishCoolant = false;
    std::optional<float> radiatorPosition;
    std::optional<float> volumePosition;
    std::optional<float> ambiencePosition;
    bool switchClicked = false;
    bool toggleLiveRadio = false;
    std::optional<float> radioLatitude, radioLongitude;
    int workshopLocationChange = 0;
    bool showWorkshops = false, returnToWorkshop = false;
    bool openPlaceSearch = false;
    std::optional<world::LocalDateTime> localTime;
    bool useRealTime = false;
#ifdef ENGINE_VULKAN_VIEW
    std::optional<navigation::Place> flyTo;
#endif
    bool planetViewToggle = false;
    bool toggleMute = false;
    bool toggleTipVortexSound = false;
    bool togglePropwashSound = false;
    int starterSwitch = 0;                        // +1 held up (engage / crank), -1 held down (wind), 0 released
    std::vector<std::size_t> toggledMagnetos;
    bool toggleAllMagnetos = false;
    bool togglePause = false;
    enum class SupplyControl { none, lamp, tap, diode, regulator };
    SupplyControl supplyControl = SupplyControl::none;
    bool decreaseSupply = false;
    bool toggleBatteryMaster = false;             // electrics dialog switches
    bool toggleGroundPower = false;
    bool toggleGeneratorField = false;
    std::optional<std::size_t> toggleElectricDevice;   // a load switch of the electrics dialog (device index)
    bool toggleSupercharger = false;              // supercharger clutch in / out
    bool toggleSuperchargerGear = false;          // supercharger low / high gear
    bool toggleSlowCrank = false;                 // slow-cranking drive on / off
    bool reset = false;
    int engineChange = 0;                         // +1 / -1: switch to the next / previous engine
    int avatarChange = 0;                         // +1 / -1: swap the engineer for the next / previous avatar
    std::optional<view_settings::Settings> viewSettings;   // set when a dialog changed the 3D view's settings
    std::optional<std::pair<std::size_t, int>> editorStep;  // an editor row (index) stepped -1 / +1, or its button
    std::optional<engine_editor::PartRef> schematicSelection; // PartKind::none clears selection
    std::optional<engine_editor::ToolboxEdit> toolboxEdit;
    bool deleteSelection = false;
    int historyStep = 0; // -1 undo, +1 redo
    std::optional<std::vector<engine_schematic::CardEdit>> drawingBefore;
    bool saveEngine = false, loadEngine = false, inspectEngine = false;
    std::optional<PropellerParameters<float>> applyPropeller;
};

/*
    Instrument console and engine blueprint for the fullscreen Vulkan workshop, or a standalone raylib
    dashboard in a non-Vulkan build. Call every method from the UI thread.

    Keyboard bindings:
        Up / Down          throttle open / close (hold; Shift for fine steps), PageUp / PageDown full / idle
        Right / Left       mixture richer / leaner (hold; Shift for fine steps)
        + / -              volume up / down (also on the numeric keypad), V mute
        ] / [              propeller blade pitch coarser / finer (hold; Shift for slow) on a variable-pitch
                           propeller: from the fine stop, the blades near zero lift and almost no drag, to the
                           coarse stop, the blades stalled and absorbing about twice the design power
        B / Shift+B        audio buffer longer / shorter (against playback stutter)
        K / Shift+K        audio sample rate higher / lower; a lower rate also lengthens the simulation step, so a
                           busy CPU keeps up with real time. The rate drops below the chosen one automatically
                           while the sound would stutter (shown in amber as AUTO) and climbs back once it is smooth
        T / W              propeller tip vortex / propwash sound on / off
        S / D              inertia starter switch held down / up: S winds the flywheel up, D meshes the jaw and
                           cranks the engine with it; released, the switch springs back to neutral and the
                           flywheel coasts. Either key cranks an electric starter while held
        M                  all magnetos on / off;  1-9 toggle a single magneto
        U / H              supercharger clutch in / out, supercharger low / high gear (engines with one)
        N                  slow cranking on / off: a drive turns the propeller at a few rpm, to watch the
                           engine's insides move
        P or Space         pause / resume
        R                  reset the engine
        E / Shift+E        next / previous engine type
        A / Shift+A        next / previous engineer avatar
        Esc                open the pause menu in the workshop; quit the standalone dashboard
    Mouse: drag the levers, click the magneto switches, hold the starter
    switch up or down (or the electric starter button), click the arrows on the engine name plate, the AUDIO menu buffer and sample rate controls (or turn
    the mouse wheel over them), toggle the governor and hold the active pair of push buttons.

    PLOTS and ELECTRIC replace the instrument face. RETURN restores the instruments.
    The CAMERA, SMOKE, AVATAR, OBSTACLE and AUDIO buttons in the header open floating dialogs for the 3D view: drag them by
    their title bars, close them with their X. Their sliders are dragged (or turned with the mouse wheel), their
    lamps and buttons clicked. Several can be open at once; the one clicked last is on top. ELECTRIC shows the
    electrical system and its switches. The desk shows the blueprint and inspector. X-ray lets you select parts in 3D.
*/
class GUI {
public:
#ifdef ENGINE_VULKAN_VIEW
    GUI() = default;
#else
    explicit GUI(int width = 1280, int height = 800, const char* title = game::title);
    ~GUI();
    bool isOpen() const;
#endif
    GUI(const GUI&) = delete;
    GUI& operator=(const GUI&) = delete;

    performance::FrameMonitor frameMonitor;
    void drawFrameStats() const;

    EngineControlInput readInput(std::size_t magnetoCount, bool hasCoolingSystem, bool desk = true,
                                 bool editing = false, bool console = false);

    // Record the readings once, then draw whichever surfaces are visible.
    void update(const EngineDashboardData& data, float seconds);
    void draw(const EngineDashboardData& data, bool desk = true, bool active = true);
    void cancelInteraction();
    void showProfiles() { consolePage = ConsolePage::profiles; pressureAxis = false; slice = 0; confirmDeletion = false; }
#ifdef ENGINE_VULKAN_VIEW
    enum class WorkshopMenu { camera, smoke, avatar, obstacle, audio, atmosphere, world };
    void toggleWorkshopMenu(WorkshopMenu menu);
    bool workshopMenuOpen(WorkshopMenu menu) const;
    bool readWorkshopMenus(EngineControlInput& input);
    navigation::PlaceSearch placeSearch;
    void drawWorkshopMenus(const EngineDashboardData& data);
#endif

    void clearHistory() { history.clear(); }
    using SchematicEdit = engine_schematic::CardEdit;
    std::vector<SchematicEdit> drawing() const;
    void restoreDrawing(const std::string& name, std::vector<SchematicEdit> edits);
    void resetSchematic();
    void removeSchematicParts(const std::vector<engine_editor::PartRef>& removed,
                              const std::vector<std::size_t>& vesselInSnapshot);

private:
    struct HistoryPoint {
        double time_s;
        float crankshaftRPM;
        float propellerRPM;
        float manifoldPressure_kPa;
        float power_kW;
        float fuelFlow_kg_h;
        float exhaustTemperature_K;
        float cylinderHeadTemperature_K;
        float oilTemperature_K;
        float coolantTemperature_K;
        float x_mm = 0, y_mm = 0, z_mm = 0;
    };

    // The floating configuration dialogs of the 3D view.
    enum class Dialog { camera, smoke, avatar, obstacle, audio, atmosphere, editor, world };
    static constexpr std::size_t dialogCount = 8;
    struct DialogState {
        std::shared_ptr<ui::Document> view;
        bool open = false;
        bool placed = false;
        float x = 0, y = 0;
    };

    // Handles the mouse over the open dialogs; true when they took it, so the panel underneath ignores it.
    bool readDialogInput(EngineControlInput& input, bool desk, bool workshop = false);
    void drawDialogs(const EngineDashboardData& data, bool desk, bool workshop = false);
    std::shared_ptr<ui::Document> consoleView, dashboardView, electricView;
    ui::Document& consoleMenu();
    void drawConsolePage(const EngineDashboardData& data);
    void drawProfiles(const EngineDashboardData& data);
    enum class ConsolePage { instruments, electric, plots, profiles };
    bool confirmDeletion = false, pressureAxis = false;
    bool capturing = false;
    bool canUndo = false, canRedo = false, movingCard = false;
    int slice = 0;
    const performance::Archive* shownProfiles = nullptr;
    ConsolePage consolePage = ConsolePage::instruments;
    float breakerScroll = 0;
    bool dialogAvailable(std::size_t dialog) const;
    void setEditorOpen(bool open);
    void drawPlots(float x, float y, float width, float height, const EngineDashboardData& data) const;
    std::shared_ptr<ui::Document> paperView, deskView, propellerView;
    ui::Document& deskMenu();
    ui::Document& propellerMenu();
    void drawSchematic(const EngineDashboardData& data, const ui::Instrument& face);
    void readSchematicInput(EngineControlInput& input);

    SchematicEdit& schematicEditFor(const engine_schematic::Node& component);
    std::map<std::string, std::vector<SchematicEdit>> schematicEdits;
    std::string schematicEngine;
    std::optional<std::size_t> schematicDragged, schematicRenamed;
    std::array<float, 2> schematicGrab{}, lastClickPosition{};
    std::optional<std::size_t> lastCardClick;
    std::chrono::steady_clock::time_point lastClickTime;
    std::optional<PropellerParameters<float>> shownPropeller, propellerDraft;
    void drawPropellerPage(const ui::Instrument& face);
    void readPropellerPage(EngineControlInput& input);
    std::string schematicNameDraft;
    std::optional<engine_editor::Tool> schematicTool;
    std::optional<engine_editor::PartKey> toolStart;
    DevicePin toolStartPin = DevicePin::a;
    bool schematicNameSelected = false, schematicPanning = false;
    std::shared_ptr<const EngineLayout<float>> schematicLayout;
    engine_schematic::Graph schematicGraph;
    engine_schematic::Placement schematicPlacement;
    std::vector<double> schematicPhase;
    double schematicTime = 0;
    float schematicScrollX = 0, schematicScrollY = 0;
    int schematicWidth = 0;
    view_settings::XRayGroups schematicGroups;
    std::optional<engine_editor::PartRef> schematicShownSelection;

    std::deque<HistoryPoint> history;
    struct ServiceButton { float x{}, y{}, width{}, height{}; };
    ServiceButton oilService, coolantService;
    int draggedLever = -1;
    Atmosphere shownAir;
    AudioReading shownAudio;
    EngineDashboardData::WorldReading shownWorld;
    bool choosingWorkshop = false;
    std::optional<world::LocalDateTime> clockDraft;
    std::array<DialogState, dialogCount> dialogs{};
    std::vector<Dialog> dialogOrder;              // open dialogs, the topmost last
    int draggedDialog = -1;                       // dialog dragged by its title bar
    float dragOffsetX = 0, dragOffsetY = 0;
    int activeDialog = -1, activeControl = -1;    // slider held by the mouse
    std::optional<view_settings::Settings> shownSettings;   // as the last frame drew them
    view_settings::Ranges shownRanges;
    std::string shownAvatarName;
    std::optional<ElectricsReading> shownElectrics;
    std::optional<EditorReading> shownEditor;
    float shownRatio = 1, draftRatio = 1;
    float shownHubX = 0, draftHubX = 0, shaftStart = 0;
    bool independentIgnition = false;
    EngineGaugeRanges shownGauges;
    float draftGovernorMaximum_rpm = 0;
    bool governorOn = false;
    bool pitchShown = false;                      // the last frame drew the propeller pitch plate
    bool blowerClutchShown = false;
    bool superchargerShown = false;               // the last frame drew the supercharger switches
    std::array<float, 12> needles{};               // damped instrument needle positions
    bool needlesPrimed = false;
};
