#pragma once
#include <array>
#include <cstddef>
#include <deque>
#include <optional>
#include <string>
#include <vector>
#include "engine_block.hpp"

// Scales of the engine-dependent instruments, so each engine's normal range fills the dials.
struct EngineGaugeRanges {
    float tachometerMaximum_rpm = 2500;
    float tachometerStep_rpm = 500;
    float tachometerGreenFrom_rpm = 900;
    float tachometerGreenTo_rpm = 1700;
    float tachometerRedFrom_rpm = 2000;
    float overspeedTrip_rpm = 2300;               // well into the red arc: the ignition is cut here
    float powerMaximum_kW = 200;
    float powerStep_kW = 50;
    float fuelFlowMaximum_kg_h = 50;
    float fuelFlowStep_kg_h = 10;
};

// Blade angles at 0.75 radius of a variable-pitch propeller, in degrees.
struct PropellerPitchReading {
    float bladeAngle_deg = 0;                     // where the actuator has the blades now
    float commanded_deg = 0;                      // where the pitch buttons have set them
    float fineStop_deg = 0;
    float coarseStop_deg = 0;
    float design_deg = 0;                         // the propeller's design pitch
};

// Inertia starter: the flywheel winding up and the jaw cranking the engine.
struct InertiaStarterReading {
    float flywheelRPM = 0;
    float flywheelFraction = 0;                   // of the winding motor's no-load speed
    bool winding = false;                         // the motor winds the flywheel
    bool meshed = false;                          // the jaw cranks the engine
    bool slipping = false;                        // the slip clutch slips
};

// Engine readings shown on the dashboard in one frame.
struct EngineDashboardData {
    std::string engineName = "V8 AIRCRAFT ENGINE";
    std::string avatarName;                       // engineer avatar on the 3D test stand; empty hides the selector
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
    float oilPressure_kPa = 0;                    // oil gallery gauge pressure
    float coolantTemperature_K = 0;               // coolant jacket temperature
    std::optional<EngineBlockPose<float>> engineBlockPose;
    float throttle = 0;
    float mixture = 0;
    float volume = 0;                             // volume lever position (0..1)
    float gearRatio = 1;                          // crankshaft speed / propeller speed
    float fuelReserve_kg = 0;                     // fuel left in the tank
    float fuelCapacity_kg = 0;                    // tank capacity; 0 hides the fuel reserve reading
    bool muted = false;
    bool tipVortexSound = true;                   // propeller tip vortex sound switched on
    bool propwashSound = true;                    // propwash sound switched on
    bool audioAvailable = true;
    float audioBuffer_ms = 100;                   // audio queued ahead of playback; longer rides out stutter
    float audioSampleRate_kHz = 25;               // exhaust pressure sampling rate = simulation step rate
    bool audioSampleRateReduced = false;          // lowered automatically below the chosen rate against stutter
    std::optional<float> smokeRakePosition;       // smoke rake across the stand (-1 left .. 1 right); empty hides it
    std::optional<PropellerPitchReading> propellerPitch;   // empty for a fixed-pitch propeller: no pitch plate
    bool starterEngaged = false;                  // the starter button is held
    std::optional<InertiaStarterReading> inertiaStarter;   // empty for an electric starter
    bool overspeed = false;                       // over the red line: the ignition has been switched off
    bool clutchEngaged = false;
    bool paused = false;
    std::vector<bool> magnetosEnabled;
    std::vector<float> exhaustPressureWave_kPa;   // most recent exhaust pressure samples, oldest first
    double exhaustPressureSamplePeriod_s = 1e-5;
    std::string status;                           // message line, e.g. a simulation error
};

// Operator commands read from the keyboard and mouse in one frame.
struct EngineControlInput {
    float throttleChange = 0;                     // change of the throttle position (0..1) this frame
    float mixtureChange = 0;                      // change of the mixture setting (0..1) this frame
    float volumeChange = 0;                       // change of the volume lever (0..1) this frame
    float gearRatioChange = 0;                    // change of the propeller gear ratio this frame
    int audioBufferChange = 0;                    // steps up / down the audio buffer sizes this frame
    int audioSampleRateChange = 0;                // steps up / down the audio sample rates this frame
    float smokeRakeChange = 0;                    // nudge of the smoke rake position (-1..1) this frame
    std::optional<float> smokeRakePosition;       // set while the smoke rake slider is dragged
    float pitchChange_deg = 0;                    // change of the commanded propeller blade angle this frame
    std::optional<float> throttlePosition;        // set while a lever is dragged with the mouse
    std::optional<float> mixturePosition;
    std::optional<float> volumePosition;
    bool toggleMute = false;
    bool toggleTipVortexSound = false;
    bool togglePropwashSound = false;
    bool starterHeld = false;
    std::vector<std::size_t> toggledMagnetos;
    bool toggleAllMagnetos = false;
    bool toggleClutch = false;
    bool togglePause = false;
    bool reset = false;
    int engineChange = 0;                         // +1 / -1: switch to the next / previous engine
    bool nextAvatar = false;                      // swap the engineer for the next avatar
};

/*
    Retro instrument panel for the engine simulation (raylib, Windows and Linux): brass-bezel gauges, a throttle /
    mixture / volume lever quadrant, magneto toggle switches, jewel lamps and green phosphor CRT screens with strip
    charts of the last 30 s and the exhaust pressure. Only one window can be open at a time; call every method
    from the thread that created the GUI.

    Keyboard bindings:
        Up / Down          throttle open / close (hold; Shift for fine steps), PageUp / PageDown full / idle
        Right / Left       mixture richer / leaner (hold; Shift for fine steps)
        + / -              volume up / down (also on the numeric keypad), V mute
        G / Shift+G        propeller gear ratio up / down
        ] / [              propeller blade pitch coarser / finer (hold; Shift for slow) on a variable-pitch
                           propeller: from the fine stop, the blades near zero lift and almost no drag, to the
                           coarse stop, the blades stalled and absorbing about twice the design power
        B / Shift+B        audio buffer longer / shorter (against playback stutter)
        K / Shift+K        audio sample rate higher / lower; a lower rate also lengthens the simulation step, so a
                           busy CPU keeps up with real time. The rate drops below the chosen one automatically
                           while the sound would stutter (shown in amber as AUTO) and climbs back once it is smooth
        T / W              propeller tip vortex / propwash sound on / off
        S                  starter (hold); an inertia starter winds its flywheel up while held and cranks the
                           engine with it when released
        M                  all magnetos on / off;  1-9 toggle a single magneto
        C                  clutch engage / disengage
        P or Space         pause / resume
        R                  reset the engine
        E / Shift+E        next / previous engine type
        A                  next engineer avatar
        Esc                quit
    Mouse: drag the levers, click the magneto switches, the mute lamp and the propeller sound lamps, hold the starter
    button, click the gear ratio arrows or turn the mouse wheel over the gear ratio window, click the arrows on the
    engine name plate, the avatar plate, the audio buffer and sample rate plates (or turn the mouse wheel over
    them), drag the smoke rake slider or turn the mouse wheel over it, hold the pitch plate's arrows (or turn the
    mouse wheel over it).
*/
class GUI {
public:
    explicit GUI(int width = 1280, int height = 800, const char* title = "Combustion Engine Model");
    ~GUI();
    GUI(const GUI&) = delete;
    GUI& operator=(const GUI&) = delete;

    // False once the user closed the window (close button or Esc).
    bool isOpen() const;

    EngineControlInput readInput(std::size_t magnetoCount);

    // Draws one frame and records the readings in the strip chart history.
    void draw(const EngineDashboardData& data);

    void clearHistory() { history.clear(); }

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
    };

    std::deque<HistoryPoint> history;
    int draggedLever = -1;                        // lever held by the mouse: throttle, mixture, volume
    bool draggingSmokeRake = false;               // smoke rake slider knob held by the mouse
    bool smokeRakeShown = false;                  // the last frame drew the smoke rake slider
    bool pitchShown = false;                      // the last frame drew the propeller pitch plate
    std::array<float, 10> needles{};               // damped instrument needle positions
    bool needlesPrimed = false;
};
