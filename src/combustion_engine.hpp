#pragma once
#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <deque>
#include <exception>
#include <memory>
#include <mutex>
#include <numbers>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>
#include "pipe_component.hpp"
#include "pipe_factory.hpp"
#include "mechanical_component.hpp"
#include "cylinder.hpp"
#include "crankshaft.hpp"
#include "crankshaft_connection.hpp"
#include "valve_connection.hpp"
#include "sparkplug_connection.hpp"
#include "transmission.hpp"
#include "driveshaft.hpp"
#include "engine_block.hpp"
#include "engine_scene_state.hpp"
#include "injection_system.hpp"
#include "inertia_starter.hpp"
#include "lubrication.hpp"
#include "coolant_system.hpp"
#include "constants.hpp"

/*
    Geared electric starter motor of a DC series/permanent-magnet type: its torque at the crankshaft falls
    linearly from the stall torque at standstill to zero at the no-load cranking speed. An overrunning
    (Bendix) clutch disconnects it once the engine turns faster, so it never drives the crankshaft beyond a
    slow cranking speed and never brakes a running engine.
*/
template<class T>
struct StarterMotorParameters {
    T stallTorque_Nm = T(1500);
    T noLoadSpeed_rpm = T(300);                   // aircraft starters crank at roughly 100..300 rpm

    T torque_Nm(T crankshaftSpeed_rad_s) const {
        const T noLoadSpeed_rad_s = noLoadSpeed_rpm * std::numbers::pi_v<T> / T(30);
        return stallTorque_Nm * std::clamp(T(1) - crankshaftSpeed_rad_s / noLoadSpeed_rad_s, T(0), T(1));
    }
};

/*
    Represents a generic combustion engine with exhaust pipes and a crankshaft.
    Provides methods to access exhaust properties and crankshaft speed.
    Components reference each other by address, so pipes and connections live in deques (stable on growth),
    mechanical parts are heap-owned, and the engine can be moved but not copied.

    Threading: once assembled, the engine can run on its own work thread (startWorkThread), which advances it
    in real time measured by the steady system clock. Every public getter and setter locks the engine state, so
    it may be called from any thread while the work thread runs. Assembly methods, manual stepping and the
    accessors returning references into the engine (getPipeComponent, getGasConnection, getCrankshaft, ...)
    are only allowed while the work thread is stopped; use the snapshot getters (getPipeComponentState) instead.
    A running engine cannot be moved.
*/
template<class T>
class CombustionEngine {

public:
    explicit CombustionEngine(const FuelComposition<T>& initialComposition = {},
                              T wallTemperature_Kelvin = T(Constants::roomTemperature_Kelvin),
                              T initialVolume_m3 = T(0.001))
        : CombustionEngine(4, initialComposition, wallTemperature_Kelvin, initialVolume_m3) {}

    explicit CombustionEngine(std::size_t pipeCount, const FuelComposition<T>& initialComposition = {},
                              T wallTemperature_Kelvin = T(Constants::roomTemperature_Kelvin),
                              T initialVolume_m3 = T(0.001))
        : pipeComponents(pipeCount, PipeComponent<T>(initialComposition, wallTemperature_Kelvin, initialVolume_m3)) {}

    CombustionEngine(const CombustionEngine&) = delete;
    CombustionEngine& operator=(const CombustionEngine&) = delete;
    CombustionEngine(CombustionEngine&&) = default;
    CombustionEngine& operator=(CombustionEngine&&) = default;

    ~CombustionEngine() { stopWorkThreadNoThrow(); }

    T getExhaustTemperature() const {
        const auto lock = lockState();
        return pipeComponents.at(0).getTemperature_Kelvin();
    }

    T getExhaustPressure(int exhaustPipeId) const {
        const auto lock = lockState();
        return pipeComponents.at(exhaustPipeId).getPressure_kPa();
    }

    T getExhaustFlowRate(int exhaustPipeId) const {
        const auto pipeId = static_cast<std::size_t>(exhaustPipeId);
        if (exhaustPipeId < 0) {
            throw std::out_of_range("Exhaust pipe index is out of range");
        }
        const auto lock = lockState();
        const auto& pipe = pipeComponents.at(pipeId);
        T netInflow = T(0);
        for (const auto& connection : connections) {
            if (&connection.getFirstComponent() == &pipe) {
                netInflow -= connection.getMassFlowRate_kg_s();
            }
            if (&connection.getSecondComponent() == &pipe) {
                netInflow += connection.getMassFlowRate_kg_s();
            }
        }
        return netInflow;
    }

    T getPipeConnectionFlowRate(std::size_t connectionId) const {
        const auto lock = lockState();
        return connections.at(connectionId).getMassFlowRate_kg_s();
    }

    T getPipeConnectionOpeningArea_m2(std::size_t connectionId) const {
        const auto lock = lockState();
        return connections.at(connectionId).getOpeningArea_m2();
    }

    std::size_t getGasConnectionCount() const {
        const auto lock = lockState();
        return connections.size();
    }

    // Reference into the engine: only while the work thread is stopped.
    const GasConnection<T>& getGasConnection(std::size_t connectionId) const {
        const auto lock = lockStopped("getGasConnection");
        return connections.at(connectionId);
    }

    FuelComposition<T> getExhaustComposition() const {
        const auto lock = lockState();
        return pipeComponents.at(0).getComposition();
    }

    T getCranckshaftSpeed_rad_s() const {
        const auto lock = lockState();
        return crankshaft ? crankshaft->getSpeed_rad_s() : T(0);
    }

    T getCranckshaftRPM() const {
        const auto lock = lockState();
        return crankshaft ? crankshaft->getSpeed_rad_s() * T(30) / std::numbers::pi_v<T> : T(0);
    }

    T getCrankshaftAngle_rad() const {
        const auto lock = lockState();
        return crankshaft ? crankshaft->getAngle_rad() : T(0);
    }

    std::optional<EngineBlockPose<T>> getEngineBlockPose() const {
        const auto lock = lockState();
        return engineBlock ? std::optional{engineBlock->getPose()} : std::nullopt;
    }

    EngineSceneState<T> getEngineSceneState(const std::array<std::size_t, 2>& exhaustPipes,
                                           const std::array<std::size_t, 2>& outlets) const {
        const auto lock = lockState();
        if (!engineBlock || !driveshaft) {
            throw std::logic_error("Engine view requires a block and output shaft");
        }
        EngineSceneState<T> state{};
        state.time_s = simulatedTime_s;
        state.block = engineBlock->getPose();
        state.propellerAngle_rad = driveshaft->getAngle_rad();
        state.propellerSpeed_rad_s = driveshaft->getSpeed_rad_s();
        state.crankshaftAngle_rad = crankshaft ? crankshaft->getAngle_rad() : T(0);
        if (const auto* propeller = driveshaft->getPropeller()) {
            const auto& parameters = propeller->getParameters();
            state.propellerDiameter_m = parameters.diameter_m;
            state.propellerBladeCount = parameters.bladeCount;
            state.propellerPitchToDiameter = parameters.pitchToDiameter;
            state.propellerChordScale = parameters.chordScale;
            state.propellerPitchOffset_rad = propeller->getPitchOffset_rad();
        }
        for (std::size_t bank = 0; bank < exhaustPipes.size(); ++bank) {
            const auto& pipe = pipeComponents.at(exhaustPipes[bank]);
            state.exhaust[bank] = {pipe.getWallTemperature_Kelvin(), pipe.getTemperature_Kelvin(),
                                   pipe.getComposition().exhaustGasFraction,
                                   transferredMass_kg.at(outlets[bank]), pipe.getTotalFuelBurned_kg()};
        }
        return state;
    }

    // References into the engine: only while the work thread is stopped.
    Crankshaft<T>* getCrankshaft() const {
        const auto lock = lockStopped("getCrankshaft");
        return crankshaft;
    }

    Driveshaft<T>* getDriveshaft() const {
        const auto lock = lockStopped("getDriveshaft");
        return driveshaft;
    }

    Transmission<T>* getTransmission() const {
        const auto lock = lockStopped("getTransmission");
        return transmission.get();
    }

    T getDriveshaftSpeed_rad_s() const {
        const auto lock = lockState();
        return driveshaft ? driveshaft->getSpeed_rad_s() : T(0);
    }

    T getDriveshaftRPM() const { return getDriveshaftSpeed_rad_s() * T(30) / std::numbers::pi_v<T>; }

    std::size_t getPipeComponentCount() const {
        const auto lock = lockState();
        return pipeComponents.size();
    }

    // Reference into the engine for assembly and offline use: only while the work thread is stopped.
    PipeComponent<T>& getPipeComponent(std::size_t exhaustPipeId) {
        const auto lock = lockStopped("getPipeComponent");
        return pipeComponents.at(exhaustPipeId);
    }

    // Consistent copy of a pipe's gas, wall and volume state; safe while the work thread runs.
    PipeComponent<T> getPipeComponentState(std::size_t pipeId) const {
        const auto lock = lockState();
        return pipeComponents.at(pipeId);
    }

    std::size_t addPipeComponent(const PipeComponent<T>& pipe) {
        const auto lock = lockStopped("addPipeComponent");
        pipeComponents.push_back(pipe);
        return pipeComponents.size() - 1;
    }

    GasConnection<T>& connecttPipeComponents(std::size_t first, std::size_t second,
                             T openingArea_m2, T dischargeCoefficient = T(0.7)) {
        const auto lock = lockStopped("connecttPipeComponents");
        if (first == second) {
            throw std::invalid_argument("A gas connection must join two different pipes");
        }
        auto& connection = connections.emplace_back(pipeComponents.at(first), pipeComponents.at(second),
                                                    openingArea_m2, dischargeCoefficient);
        transferredMass_kg.push_back(0);
        return connection;
    }

    // The engine has at most one crankshaft; it is updated after every other mechanical component's forces.
    Crankshaft<T>& addCrankshaft(T momentOfInertia_kgm2, T frictionCoefficient_Nms = T(0)) {
        const auto lock = lockStopped("addCrankshaft");
        if (crankshaft) {
            throw std::logic_error("The engine already has a crankshaft");
        }
        crankshaft = &addMechanicalComponent<Crankshaft<T>>(momentOfInertia_kgm2, frictionCoefficient_Nms);
        if (engineBlock) {
            crankshaft->setEngineBlock(*engineBlock);
        }
        return *crankshaft;
    }

    void addEngineBlock(const EngineBlockParameters<T>& parameters) {
        const auto lock = lockStopped("addEngineBlock");
        if (engineBlock) {
            throw std::logic_error("The engine already has an engine block");
        }
        engineBlock = std::make_unique<EngineBlock<T>>(parameters);
        if (crankshaft) {
            crankshaft->setEngineBlock(*engineBlock);
        }
        if (driveshaft) {
            driveshaft->setEngineBlock(engineBlock.get());
        }
    }

    Cylinder<T>& addCylinder(std::size_t combustionChamberPipe, T cylinderHeight_m, T pistonArea_m2,
                             T clearanceVolume_m3, std::optional<std::size_t> crankcasePipe = std::nullopt,
                             T crankcaseClearanceVolume_m3 = T(0), T pistonMass_kg = T(0)) {
        const auto lock = lockStopped("addCylinder");
        PipeComponent<T>* crankcase = crankcasePipe ? &pipeComponents.at(*crankcasePipe) : nullptr;
        return addMechanicalComponent<Cylinder<T>>(pipeComponents.at(combustionChamberPipe), cylinderHeight_m,
                                                   pistonArea_m2, clearanceVolume_m3, crankcase,
                                                   crankcaseClearanceVolume_m3, pistonMass_kg);
    }

    // Links a piston to the crankshaft; the piston moves to the position given by the current crank angle.
    CrankshaftConnection<T>& connectPiston(Cylinder<T>& cylinder, T crankShaftAngleOffset_rad = T(0),
                                      T normalizedConnetingRodLength = T(2), T bankAngle_rad = T(0),
                                      T axialPosition_m = T(0)) {
        const auto lock = lockStopped("connectPiston");
        if (!crankshaft) {
            throw std::logic_error("Add a crankshaft before connecting pistons");
        }
        crankshaftConnections.push_back(std::make_unique<CrankshaftConnection<T>>(
            cylinder, *crankshaft, crankShaftAngleOffset_rad, normalizedConnetingRodLength,
            bankAngle_rad, axialPosition_m));
        return *crankshaftConnections.back();
    }

    // Drives an existing gas connection with a cam-actuated valve; timing angles are in crankshaft radians.
    ValveConnection<T>& addValve(std::size_t connectionId, T valveDiameter_m, T maxLift_m, T openingAngle_rad,
                                 T openDuration_rad, T crankshaftAngleOffset_rad = T(0),
                                 T camToCrankRatio = T(0.5)) {
        const auto lock = lockStopped("addValve");
        if (!crankshaft) {
            throw std::logic_error("Add a crankshaft before adding valves");
        }
        auto& connection = connections.at(connectionId);
        auto valve = std::make_unique<ValveConnection<T>>(valveDiameter_m, maxLift_m, openingAngle_rad,
                                                          openDuration_rad, crankshaftAngleOffset_rad,
                                                          camToCrankRatio);
        valve->setGasConnection(&connection);
        crankshaft->addValveConnection(valve.get());
        valveConnections.push_back(std::move(valve));
        return *valveConnections.back();
    }

    // Adds a magneto driven by the crankshaft; the voltage pulse starts when the breaker points open.
    // Its electromagnetic drag brakes the crankshaft, peaking at peakDragTorque_Nm at the corner speed.
    // With a distributor it gives sparksPerCycle pulses per cycleLength_rad (see Magneto).
    Magneto<T>& addMagneto(T breakerAngle_rad, T pulseDuration_rad, T maxVoltage_V = T(20000),
                           T cornerSpeed_rad_s = T(36), T peakDragTorque_Nm = T(0.05),
                           std::size_t sparksPerCycle = 1, T cycleLength_rad = T(2) * std::numbers::pi_v<T>) {
        const auto lock = lockStopped("addMagneto");
        if (!crankshaft) {
            throw std::logic_error("Add a crankshaft before adding magnetos");
        }
        auto magneto = std::make_unique<Magneto<T>>(breakerAngle_rad, pulseDuration_rad, maxVoltage_V,
                                                    cornerSpeed_rad_s, peakDragTorque_Nm, sparksPerCycle,
                                                    cycleLength_rad);
        crankshaft->addMagneto(magneto.get());
        magnetos.push_back(std::move(magneto));
        return *magnetos.back();
    }

    // Fires into the given pipe while the crank is within the window after firingAngle_rad and the magneto's
    // distributor output supplies at least the plug's jump voltage.
    SparkplugConnection<T>& addSparkplug(std::size_t pipeId, T firingAngle_rad,
                                         T firingAngleWindow_rad = std::numbers::pi_v<T> / T(3),
                                         Magneto<T>* magneto = nullptr, std::size_t distributorOutput = 0) {
        const auto lock = lockStopped("addSparkplug");
        if (!crankshaft) {
            throw std::logic_error("Add a crankshaft before adding spark plugs");
        }
        auto& pipe = pipeComponents.at(pipeId);
        auto sparkplug = std::make_unique<SparkplugConnection<T>>(firingAngle_rad, firingAngleWindow_rad);
        sparkplug->setCylinderPipeComponent(&pipe);
        sparkplug->setMagneto(magneto, distributorOutput);
        crankshaft->addSparkplugConnection(sparkplug.get());
        sparkplugConnections.push_back(std::move(sparkplug));
        return *sparkplugConnections.back();
    }

    // Manual stepping (tests, offline runs): only while the work thread is stopped.
    void exchangeGas(T timeStep_s) {
        const auto lock = lockStopped("exchangeGas");
        exchangeGasUnlocked(timeStep_s);
    }

    // Each pipe uses its own spark state, which spark plugs set as the crankshaft turns.
    void evolveThermodynamics(T timeStep_s) {
        const auto lock = lockStopped("evolveThermodynamics");
        evolveThermodynamicsUnlocked(timeStep_s);
    }

    void evolveState(T timeStep_s) {
        const auto lock = lockStopped("evolveState");
        evolveStateUnlocked(timeStep_s);
    }

    /*
        Launches the work thread, which continuously calls evolveState with the real time elapsed since its
        previous call (steady system clock). The explicit gas exchange needs short steps, so each elapsed
        interval is split into equal substeps no longer than maxTimeStep_s. If the simulation falls behind (a
        slow debug build, the OS pausing the thread) at most maxCatchUp_s of real time is simulated per
        iteration; the rest is skipped and counted in getSkippedRealTime_s(), so the engine slows down instead
        of the backlog growing without bound.
        With maxStepStretch > 1 the step adapts to the machine: when one step costs more than about 75 % of the
        real time it simulates (a heavy engine, other threads competing for the CPU), the step limit grows up to
        maxStepStretch * maxTimeStep_s, so the simulation keeps up with real time (and the exhaust sound does
        not run dry) at slightly lower accuracy; it shrinks back once the steps become cheap again.
        Assemble the engine completely first: the assembly methods are rejected while the thread runs.
    */
    void startWorkThread(T maxTimeStep_s = T(1e-5), T maxCatchUp_s = T(0.02), T maxStepStretch = T(1)) {
        if (!std::isfinite(maxTimeStep_s) || maxTimeStep_s <= T(0) || !std::isfinite(maxStepStretch)
            || maxStepStretch < T(1) || !std::isfinite(maxCatchUp_s)
            || maxCatchUp_s < maxTimeStep_s * maxStepStretch) {
            throw std::invalid_argument("Work thread needs a positive time step, a stretch of at least 1 and a "
                                        "catch-up limit at least as long as the longest step");
        }
        std::scoped_lock lifecycle(control.lifecycleMutex);
        if (control.thread.joinable()) {
            throw std::logic_error("The work thread was already started; stop it before starting it again");
        }
        {
            const auto lock = lockState();
            if (!crankshaft || pipeComponents.empty()) {
                throw std::logic_error("Assemble the engine (pipes and crankshaft) before starting its work thread");
            }
            maxWorkTimeStep_s = maxTimeStep_s;
            maxWorkCatchUp_s = maxCatchUp_s;
            maxWorkStepStretch = maxStepStretch;
            workTimeStepLimit_s = double(maxTimeStep_s);
            control.error = nullptr;
            control.stopRequested = false;
            control.running = true;
        }
        try {
            control.thread = std::thread(&CombustionEngine::workThreadLoop, this);
        } catch (...) {
            control.running = false;
            throw;
        }
    }

    // Requests the work thread to stop after its current step and waits for it. If the thread stopped because
    // the simulation failed, that error is rethrown here (once). Safe to call when no thread runs.
    void stopWorkThread() {
        std::exception_ptr error;
        {
            std::scoped_lock lifecycle(control.lifecycleMutex);
            control.stopRequested = true;
            if (control.thread.joinable()) {
                control.thread.join();
            }
            control.running = false;
            const auto lock = lockState();
            error = std::exchange(control.error, nullptr);
        }
        if (error) {
            std::rethrow_exception(error);
        }
    }

    // False once stopped, or when the simulation failed (stopWorkThread then rethrows the error).
    bool isWorkThreadRunning() const { return control.running.load(); }

    // Simulated time advanced by evolveState, in seconds.
    double getSimulatedTime_s() const {
        const auto lock = lockState();
        return simulatedTime_s;
    }

    // Current step limit of the work thread (s); above maxTimeStep_s while the adaptive step is stretched.
    double getWorkTimeStepLimit_s() const {
        const auto lock = lockState();
        return workTimeStepLimit_s;
    }

    // Real time the work thread could not keep up with and skipped.
    double getSkippedRealTime_s() const {
        const auto lock = lockState();
        return skippedRealTime_s;
    }

    // Applies the torque for the next step only.
    void applyCrankShaftTorque_Nm(T torque_Nm) {
        const auto lock = lockState();
        if (crankshaft) {
            crankshaft->applyTorque_Nm(torque_Nm);
        }
        else {
            throw std::logic_error("No crankshaft to apply torque to!");
        }
    }

    // External torque applied at every step until changed (e.g. the electric starter); with the work thread
    // running, a one-step torque from applyCrankShaftTorque_Nm would only act for a few microseconds.
    void setCrankshaftExternalTorque_Nm(T torque_Nm) {
        if (!std::isfinite(torque_Nm)) {
            throw std::invalid_argument("External torque must be finite");
        }
        const auto lock = lockState();
        if (!crankshaft) {
            throw std::logic_error("No crankshaft to apply torque to!");
        }
        crankshaftExternalTorque_Nm = torque_Nm;
    }

    T getCrankshaftExternalTorque_Nm() const {
        const auto lock = lockState();
        return crankshaftExternalTorque_Nm;
    }

    // Electric starter (see StarterMotorParameters); it acts at every step while engaged.
    void configureStarter(const StarterMotorParameters<T>& parameters) {
        if (!std::isfinite(parameters.stallTorque_Nm) || parameters.stallTorque_Nm < T(0)
            || !std::isfinite(parameters.noLoadSpeed_rpm) || parameters.noLoadSpeed_rpm <= T(0)) {
            throw std::invalid_argument("Starter needs a nonnegative stall torque and a positive no-load speed");
        }
        const auto lock = lockState();
        starter = parameters;
    }

    StarterMotorParameters<T> getStarterParameters() const {
        const auto lock = lockState();
        return starter;
    }

    void setStarterEngaged(bool engaged) {
        const auto lock = lockState();
        if (engaged && !crankshaft) {
            throw std::logic_error("No crankshaft for the starter to turn!");
        }
        starterEngaged = engaged;
    }

    bool isStarterEngaged() const {
        const auto lock = lockState();
        return starterEngaged;
    }

    // Torque the starter currently delivers to the crankshaft (0 when disengaged or overrun by the engine).
    T getStarterTorque_Nm() const {
        const auto lock = lockState();
        return starterTorqueUnlocked();
    }

    // Inertia starter (see InertiaStarterParameters), an alternative to the electric starter.
    void configureInertiaStarter(const InertiaStarterParameters<T>& parameters) {
        const auto lock = lockState();
        inertiaStarter.emplace(parameters);
    }

    bool hasInertiaStarter() const {
        const auto lock = lockState();
        return inertiaStarter.has_value();
    }

    // Spring-loaded starter switch: wind the flywheel up, mesh the jaw to crank, or (neutral) let it coast.
    void setInertiaStarterSwitch(InertiaStarterSwitch position) {
        const auto lock = lockState();
        if (!inertiaStarter) {
            throw std::logic_error("The engine has no inertia starter");
        }
        if (position != InertiaStarterSwitch::neutral && !crankshaft) {
            throw std::logic_error("No crankshaft for the starter to turn!");
        }
        inertiaStarter->setSwitch(position);
    }

    std::optional<InertiaStarterStatus<T>> getInertiaStarterStatus() const {
        const auto lock = lockState();
        return inertiaStarter ? std::optional(inertiaStarter->getStatus()) : std::nullopt;
    }

    InertiaStarterParameters<T> getInertiaStarterParameters() const {
        const auto lock = lockState();
        if (!inertiaStarter) {
            throw std::logic_error("The engine has no inertia starter");
        }
        return inertiaStarter->getParameters();
    }

    // Adds the driveshaft behind a transmission; the clutch starts disengaged so the engine can be started.
    Driveshaft<T>& addDriveshaft(T momentOfInertia_kgm2, T frictionCoefficient_Nms = T(0), T gearRatio = T(1)) {
        const auto lock = lockStopped("addDriveshaft");
        if (!crankshaft) {
            throw std::logic_error("Add a crankshaft before adding a driveshaft");
        }
        if (driveshaft) {
            throw std::logic_error("The engine already has a driveshaft");
        }
        transmission = std::make_unique<Transmission<T>>(gearRatio);
        driveshaft = &addMechanicalComponent<Driveshaft<T>>(momentOfInertia_kgm2, frictionCoefficient_Nms);
        driveshaft->setTransmission(transmission.get());
        driveshaft->setEngineBlock(engineBlock.get());
        transmission->setDriveshaft(driveshaft);
        crankshaft->setTransmission(transmission.get());
        return *driveshaft;
    }

    // Pressure lubrication of the pistons, bearings, valve train, reduction gear and propeller bearing (see
    // LubricationSystem); its friction replaces a lumped shaft friction. Add it after the cylinders, valves and
    // driveshaft it lubricates.
    LubricationSystem<T>& addLubricationSystem(const OilSystemParameters<T>& parameters) {
        const auto lock = lockStopped("addLubricationSystem");
        if (!crankshaft) {
            throw std::logic_error("Add a crankshaft before adding a lubrication system");
        }
        if (lubrication) {
            throw std::logic_error("The engine already has a lubrication system");
        }
        if (coolant) {
            throw std::logic_error("Add the lubrication system before the coolant system that cools its oil");
        }
        std::vector<CrankshaftConnection<T>*> pistons;
        for (const auto& link : crankshaftConnections) {
            pistons.push_back(link.get());
        }
        std::vector<ValveConnection<T>*> valves;
        for (const auto& valve : valveConnections) {
            valves.push_back(valve.get());
        }
        lubrication = &addMechanicalComponent<LubricationSystem<T>>(parameters, *crankshaft, pistons, valves,
                                                                     driveshaft, transmission.get());
        return *lubrication;
    }

    // Liquid cooling loop around the given cylinder pipes, whose walls give their external heat to the coolant
    // (see CoolantSystem). It also takes the oil cooler's heat if the engine is lubricated.
    CoolantSystem<T>& addCoolantSystem(const CoolantSystemParameters<T>& parameters,
                                       const std::vector<std::size_t>& jacketPipeIds) {
        const auto lock = lockStopped("addCoolantSystem");
        if (!crankshaft) {
            throw std::logic_error("Add a crankshaft before adding a coolant system");
        }
        if (coolant) {
            throw std::logic_error("The engine already has a coolant system");
        }
        std::vector<PipeComponent<T>*> jackets;
        for (const std::size_t id : jacketPipeIds) {
            jackets.push_back(&pipeComponents.at(id));
        }
        coolant = &addMechanicalComponent<CoolantSystem<T>>(parameters, std::move(jackets), *crankshaft,
                                                             driveshaft, lubrication);
        return *coolant;
    }

    std::optional<LubricationState<T>> getLubricationState() const {
        const auto lock = lockState();
        return lubrication ? std::optional(lubrication->getState()) : std::nullopt;
    }

    std::optional<CoolantState<T>> getCoolantState() const {
        const auto lock = lockState();
        return coolant ? std::optional(coolant->getState()) : std::nullopt;
    }

    // Soaks the oil, the lubricated parts, the coolant and the cylinder jacket walls at one temperature,
    // e.g. an engine that has just been run up to its operating temperature.
    void soakAtTemperature_K(T kelvin) {
        const auto lock = lockState();
        if (lubrication) {
            lubrication->setOilTemperature_K(kelvin);
        }
        if (coolant) {
            coolant->setTemperature_K(kelvin);
            for (const auto& link : crankshaftConnections) {
                link->getCylinder().getCombustionChamber().setWallTemperature_Kelvin(kelvin);
            }
        }
    }

    void setClutchEngaged(bool engaged) {
        const auto lock = lockState();
        requireTransmission().setConnected(engaged);
    }

    bool isClutchEngaged() const {
        const auto lock = lockState();
        return transmission && transmission->isConnected();
    }

    void setTransmissionGearRatio(T gearRatio) {
        const auto lock = lockState();
        requireTransmission().setGearRatio(gearRatio);
    }

    T getTransmissionGearRatio() const {
        const auto lock = lockState();
        return requireTransmission().getGearRatio();
    }

    // Load on the driveshaft for the next step only; while the clutch is engaged it reaches the crankshaft
    // through the gearing.
    void applyDriveshaftTorque_Nm(T torque_Nm) {
        const auto lock = lockState();
        if (!driveshaft) {
            throw std::logic_error("No driveshaft to apply torque to!");
        }
        driveshaft->applyTorque_Nm(torque_Nm);
    }

    // External driveshaft torque applied at every step until changed (e.g. a load or a brake).
    void setDriveshaftExternalTorque_Nm(T torque_Nm) {
        if (!std::isfinite(torque_Nm)) {
            throw std::invalid_argument("External torque must be finite");
        }
        const auto lock = lockState();
        if (!driveshaft) {
            throw std::logic_error("No driveshaft to apply torque to!");
        }
        driveshaftExternalTorque_Nm = torque_Nm;
    }

    T getDriveshaftExternalTorque_Nm() const {
        const auto lock = lockState();
        return driveshaftExternalTorque_Nm;
    }

    void setMagnetoEnabled(std::size_t magnetoId, bool enabled) {
        const auto lock = lockState();
        if (magnetoId >= magnetos.size()) {
            throw std::out_of_range("Invalid magneto ID");
        }
        magnetos[magnetoId]->setEnabled(enabled);
    }
    
    std::size_t getMagnetoCount() const {
        const auto lock = lockState();
        return magnetos.size();
    }

    bool getMagnetoEnabled(std::size_t magnetoId) const {
        const auto lock = lockState();
        if (magnetoId >= magnetos.size()) {
            throw std::out_of_range("Invalid magneto ID");
        }
        return magnetos[magnetoId]->getEnabled();
    }

    /*
        Throttle: the opening area of a gas connection (e.g. carburettor -> intake manifold) moves from the idle
        stop (idleOpening times the full area, throttle 0) to fullOpenArea_m2 (wide open, throttle 1).
    */
    void configureThrottle(std::size_t connectionId, T fullOpenArea_m2, T idleOpening = T(0.05),
                           T throttle = T(1)) {
        if (!std::isfinite(fullOpenArea_m2) || fullOpenArea_m2 <= T(0) || !isFraction(idleOpening)
            || !isFraction(throttle)) {
            throw std::invalid_argument("Throttle needs a positive area and idle opening and position in [0, 1]");
        }
        const auto lock = lockStopped("configureThrottle");
        if (injectionSystem) {
            throw std::logic_error("The injection system already controls the throttle");
        }
        if (connectionId >= connections.size()) {
            throw std::out_of_range("Invalid gas connection ID for the throttle");
        }
        throttleControl = ThrottleControl{connectionId, fullOpenArea_m2, idleOpening, throttle};
        applyThrottle();
    }

    bool hasThrottle() const {
        const auto lock = lockState();
        return throttleControl.has_value() || injectionSystem != nullptr;
    }

    // Throttle position from 0 (closed against the idle stop) to 1 (wide open).
    void setThrottle(T throttle) {
        if (!isFraction(throttle)) {
            throw std::invalid_argument("Throttle position must be in [0, 1]");
        }
        const auto lock = lockState();
        if (injectionSystem) {
            injectionSystem->setThrottle(throttle);
            return;
        }
        requireThrottle().position = throttle;
        applyThrottle();
    }

    T getThrottle() const {
        const auto lock = lockState();
        return injectionSystem ? injectionSystem->getThrottle() : requireThrottle().position;
    }

    /*
        Mixture control of a fixed-state carburettor pipe: its premixed charge keeps its temperature, pressure
        and octane rating, but holds mixture * fullRichFuelMassFraction fuel (1 is full rich, 0 is idle cut-off,
        which leaves pure air).
    */
    void configureMixture(std::size_t carburettorPipeId, T fullRichFuelMassFraction, T mixture = T(1)) {
        if (!std::isfinite(fullRichFuelMassFraction) || fullRichFuelMassFraction <= T(0)
            || fullRichFuelMassFraction >= T(1) || !isFraction(mixture)) {
            throw std::invalid_argument("Mixture needs a full rich fuel mass fraction in (0, 1) and a setting in [0, 1]");
        }
        const auto lock = lockStopped("configureMixture");
        if (injectionSystem) {
            throw std::logic_error("The injection system already meters the mixture");
        }
        if (carburettorPipeId >= pipeComponents.size()) {
            throw std::out_of_range("Invalid carburettor pipe ID");
        }
        if (!pipeComponents[carburettorPipeId].hasFixedState()) {
            throw std::invalid_argument("The mixture control needs a fixed-state carburettor pipe");
        }
        mixtureControl = MixtureControl{carburettorPipeId, fullRichFuelMassFraction, mixture};
        applyMixture();
    }

    bool hasMixtureControl() const {
        const auto lock = lockState();
        return mixtureControl.has_value() || injectionSystem != nullptr;
    }

    // 1 is full rich, 0 is idle cut-off.
    void setMixture(T mixture) {
        if (!isFraction(mixture)) {
            throw std::invalid_argument("Mixture setting must be in [0, 1]");
        }
        const auto lock = lockState();
        if (injectionSystem) {
            injectionSystem->setMixture(mixture);
            return;
        }
        requireMixture().setting = mixture;
        applyMixture();
    }

    T getMixture() const {
        const auto lock = lockState();
        return injectionSystem ? injectionSystem->getMixture() : requireMixture().setting;
    }

    // Fuel mass fraction of the charge the mixture control prepares: the premixed carburettor charge, or the
    // fuel-air mixture the injection system's main jet meters at the current setting.
    T getMixtureFuelMassFraction() const {
        const auto lock = lockState();
        if (injectionSystem) {
            const T fuelPerAir = injectionSystem->getMeteredFuelAirRatio();
            return fuelPerAir / (T(1) + fuelPerAir);
        }
        const auto& control = requireMixture();
        return control.setting * control.fullRichFuelMassFraction;
    }

    /*
        Carburetted fuel system (see InjectionSystem): the given gas connection, from an air inlet to the
        intake manifold, becomes its throttle, and every step the main jet sprays the fuel metered for the air
        that flowed through it into the manifold as liquid. It replaces the throttle and mixture controls.
        The returned reference is for assembly: only while the work thread is stopped.
    */
    InjectionSystem<T>& configureInjectionSystem(std::size_t throttleConnectionId,
                                                 const InjectionSystemParameters<T>& parameters = {}) {
        const auto lock = lockStopped("configureInjectionSystem");
        if (throttleConnectionId >= connections.size()) {
            throw std::out_of_range("Invalid gas connection ID for the injection system");
        }
        if (connections[throttleConnectionId].getSecondComponent().hasFixedState()) {
            throw std::invalid_argument("The injection system must feed a pipe that can hold the fuel");
        }
        injectionSystem = std::make_unique<InjectionSystem<T>>(connections[throttleConnectionId], parameters);
        throttleControl.reset();
        mixtureControl.reset();
        return *injectionSystem;
    }

    bool hasInjectionSystem() const {
        const auto lock = lockState();
        return injectionSystem != nullptr;
    }

    // Reference into the engine: only while the work thread is stopped.
    InjectionSystem<T>& getInjectionSystem() {
        const auto lock = lockStopped("getInjectionSystem");
        return requireInjectionSystem();
    }

    T getFuelTank_kg() const {
        const auto lock = lockState();
        return requireInjectionSystem().getTankFuel_kg();
    }

    T getFuelTankCapacity_kg() const {
        const auto lock = lockState();
        return requireInjectionSystem().getParameters().tankCapacity_kg;
    }

    T getFloatBowlFuel_kg() const {
        const auto lock = lockState();
        return requireInjectionSystem().getFloatBowlFuel_kg();
    }

    // Total fuel the main jet has sprayed; differences over an interval give the mean fuel flow.
    T getTotalFuelConsumed_kg() const {
        const auto lock = lockState();
        return requireInjectionSystem().getTotalFuelConsumed_kg();
    }

    void setFuelPumpEnabled(bool enabled) {
        const auto lock = lockState();
        requireInjectionSystem().setFuelPumpEnabled(enabled);
    }

    bool isFuelPumpEnabled() const {
        const auto lock = lockState();
        return requireInjectionSystem().isFuelPumpEnabled();
    }

    // Adds fuel to the tank up to its capacity; returns the mass actually taken.
    T refuel(T fuelMass_kg) {
        const auto lock = lockState();
        return requireInjectionSystem().refuel(fuelMass_kg);
    }

    // Total mass that has passed through a gas connection, positive toward its second component. Differences
    // over an interval give the exact mean flow, free of aliasing of the pulsating instantaneous flow.
    double getPipeConnectionTransferredMass_kg(std::size_t connectionId) const {
        const auto lock = lockState();
        return transferredMass_kg.at(connectionId);
    }

    // Power absorbed by the driveshaft's load: the propeller and the shaft bearing friction.
    T getDriveshaftLoadPower_W() const {
        const auto lock = lockState();
        return driveshaft ? driveshaft->getLoadPower_W() : T(0);
    }

    // Static thrust of the driveshaft's propeller (N, along +X); zero without a propeller.
    T getPropellerThrust_N() const {
        const auto lock = lockState();
        return driveshaft ? driveshaft->getThrust_N() : T(0);
    }

    bool hasPropeller() const {
        const auto lock = lockState();
        return driveshaft && driveshaft->getPropeller();
    }

    // Pitch control of the propeller (see Propeller); offsets are from the design blade angle.
    struct PropellerPitchStatus {
        PropellerPitchMode mode = PropellerPitchMode::manual;
        T pitchOffset_rad{};
        T commandedPitchOffset_rad{};
        T bladeAngle75_rad{};
        T effectivePitchToDiameter{};
        T governorSpeed_rad_s{};
        T fineStop_rad{};
        T coarseStop_rad{};
        bool variablePitch = true;      // false: a fixed-pitch propeller, the rest stays at the design angle
    };

    std::optional<PropellerPitchStatus> getPropellerPitchStatus() const {
        const auto lock = lockState();
        const auto* propeller = driveshaft ? std::as_const(*driveshaft).getPropeller() : nullptr;
        if (!propeller) {
            return std::nullopt;
        }
        const auto& control = propeller->getParameters().pitchControl;
        return PropellerPitchStatus{propeller->getPitchMode(), propeller->getPitchOffset_rad(),
                                    propeller->getCommandedPitchOffset_rad(), propeller->getBladeAngle75_rad(),
                                    propeller->getEffectivePitchToDiameter(), propeller->getGovernorSpeed_rad_s(),
                                    control.fineStop_rad, control.coarseStop_rad, propeller->hasVariablePitch()};
    }

    void setPropellerPitchMode(PropellerPitchMode mode) {
        const auto lock = lockState();
        requirePropeller().setPitchMode(mode);
    }

    void setPropellerCommandedPitchOffset_rad(T offset) {
        const auto lock = lockState();
        requirePropeller().setCommandedPitchOffset_rad(offset);
    }

    void setPropellerPitchOffset_rad(T offset) {
        const auto lock = lockState();
        requirePropeller().setPitchOffset_rad(offset);
    }

    // Governor set speed in crankshaft rpm (the transmission ratio converts it to propeller speed).
    void setPropellerGovernorEngineRPM(T rpm) {
        const auto lock = lockState();
        auto& propeller = requirePropeller();
        const T ratio = transmission ? transmission->getGearRatio() : T(1);
        propeller.setGovernorSpeed_rad_s(rpm * std::numbers::pi_v<T> / T(30) / ratio);
    }

    T getPropellerGovernorEngineRPM() const {
        const auto lock = lockState();
        const auto* propeller = driveshaft ? std::as_const(*driveshaft).getPropeller() : nullptr;
        const T ratio = transmission ? transmission->getGearRatio() : T(1);
        return propeller ? propeller->getGovernorSpeed_rad_s() * ratio * T(30) / std::numbers::pi_v<T> : T(0);
    }

    void setPropellerAirflowCoupling(std::shared_ptr<PropellerAirflowCoupling> coupling) {
        const auto lock = lockStopped("setPropellerAirflowCoupling");
        if (driveshaft) {
            driveshaft->setAirflowCoupling(std::move(coupling));
        }
    }

    /*
        Records the mean pressure (kPa) of the given pipes every samplePeriod_s of simulated time, linearly
        interpolated within each step, so variable real-time steps still give an evenly sampled signal (e.g. the
        exhaust pressure for EngineAudioSynthesis). Collect the samples with takeRecordedPressureSamples; at
        most maxBufferedSamples are kept, newer samples are dropped while the buffer is full.
    */
    void startPressureRecording(std::vector<std::size_t> pipeIds, double samplePeriod_s,
                                std::size_t maxBufferedSamples = std::size_t(1) << 20) {
        if (!std::isfinite(samplePeriod_s) || samplePeriod_s <= 0 || pipeIds.empty() || maxBufferedSamples == 0) {
            throw std::invalid_argument("Pressure recording needs pipes, a positive sample period and buffer size");
        }
        const auto lock = lockState();
        for (const auto pipeId : pipeIds) {
            if (pipeId >= pipeComponents.size()) {
                throw std::out_of_range("Invalid pipe ID for pressure recording");
            }
        }
        PressureRecording recording{std::move(pipeIds), samplePeriod_s, simulatedTime_s, 0, maxBufferedSamples, 0, {}};
        recording.samples.reserve(std::min<std::size_t>(maxBufferedSamples, 65536));
        pressureRecording = std::move(recording);
        recordPressureSamples(T(0), meanRecordedPressure(), T(0));
    }

    void stopPressureRecording() {
        const auto lock = lockState();
        pressureRecording.reset();
    }

    // Appends the samples recorded since the previous call to destination and returns how many were added.
    std::size_t takeRecordedPressureSamples(std::vector<float>& destination) {
        const auto lock = lockState();
        if (!pressureRecording) {
            return 0;
        }
        auto& samples = pressureRecording->samples;
        destination.insert(destination.end(), samples.begin(), samples.end());
        const std::size_t count = samples.size();
        samples.clear();
        return count;
    }

    std::size_t getDroppedPressureSampleCount() const {
        const auto lock = lockState();
        return pressureRecording ? pressureRecording->droppedSamples : 0;
    }

    private:
    // Synchronisation of the work thread. It is the first member, so moving a running engine throws before
    // any other member is touched. Moving creates fresh mutexes: only stopped engines can be moved.
    struct WorkThreadControl {
        mutable std::mutex stateMutex;
        std::mutex lifecycleMutex;
        mutable std::atomic<int> waitingCallers{0};
        std::atomic<bool> stopRequested{false};
        std::atomic<bool> running{false};
        std::thread thread;
        std::exception_ptr error;

        WorkThreadControl() = default;
        WorkThreadControl(WorkThreadControl&& other) { other.requireIdle(); }
        WorkThreadControl& operator=(WorkThreadControl&& other) {
            requireIdle();
            other.requireIdle();
            return *this;
        }

        void requireIdle() const {
            if (thread.joinable()) {
                throw std::logic_error("A started engine cannot be moved; stop its work thread first");
            }
        }
    };

    struct PressureRecording {
        std::vector<std::size_t> pipeIds;
        double samplePeriod_s;
        double startTime_s;
        std::size_t nextSampleIndex;
        std::size_t maxBufferedSamples;
        std::size_t droppedSamples = 0;
        std::vector<float> samples;
    };

    struct ThrottleControl {
        std::size_t connectionId;
        T fullOpenArea_m2;
        T idleOpening;
        T position;
    };

    struct MixtureControl {
        std::size_t carburettorPipeId;
        T fullRichFuelMassFraction;
        T setting;
    };

    static bool isFraction(T value) { return std::isfinite(value) && value >= T(0) && value <= T(1); }

    ThrottleControl& requireThrottle() {
        if (!throttleControl) {
            throw std::logic_error("The engine has no throttle");
        }
        return *throttleControl;
    }

    const ThrottleControl& requireThrottle() const {
        return const_cast<CombustionEngine*>(this)->requireThrottle();
    }

    MixtureControl& requireMixture() {
        if (!mixtureControl) {
            throw std::logic_error("The engine has no mixture control");
        }
        return *mixtureControl;
    }

    const MixtureControl& requireMixture() const {
        return const_cast<CombustionEngine*>(this)->requireMixture();
    }

    InjectionSystem<T>& requireInjectionSystem() const {
        if (!injectionSystem) {
            throw std::logic_error("The engine has no injection system");
        }
        return *injectionSystem;
    }

    void applyThrottle() {
        const auto& t = *throttleControl;
        connections[t.connectionId].setOpeningArea_m2(
            t.fullOpenArea_m2 * (t.idleOpening + (T(1) - t.idleOpening) * t.position));
    }

    void applyMixture() {
        const auto& m = *mixtureControl;
        auto& carburettor = pipeComponents[m.carburettorPipeId];
        const auto& charge = carburettor.getComposition();
        carburettor.setComposition(PipeFactory::createPremixedCharge(
            charge.getTemperature_Kelvin(), carburettor.getVolume_m3(), carburettor.getPressure_kPa(),
            m.setting * m.fullRichFuelMassFraction, charge.octaneRating));
    }

    // Public accessors announce themselves, so the busy work thread lets them in between two steps.
    std::unique_lock<std::mutex> lockState() const {
        ++control.waitingCallers;
        std::unique_lock lock(control.stateMutex);
        --control.waitingCallers;
        return lock;
    }

    std::unique_lock<std::mutex> lockStopped(const char* operation) const {
        auto lock = lockState();
        if (control.running) {
            throw std::logic_error(std::string(operation)
                                   + " is not allowed while the work thread runs; stop the work thread first");
        }
        return lock;
    }

    void stopWorkThreadNoThrow() noexcept {
        try {
            stopWorkThread();
        } catch (...) {
        }
    }

    void workThreadLoop() {
        using Clock = std::chrono::steady_clock;
        auto previous = Clock::now();
        // Adaptive step: wall time per step, averaged over about adaptationSteps steps.
        constexpr double targetLoad = 0.75;
        constexpr std::size_t adaptationSteps = 2000;
        const double baseStep_s = double(maxWorkTimeStep_s);
        double stepLimit_s = baseStep_s;
        double measuredWall_s = 0;
        std::size_t measuredSteps = 0;
        try {
            while (!control.stopRequested) {
                const auto now = Clock::now();
                double elapsed_s = std::chrono::duration<double>(now - previous).count();
                previous = now;
                if (elapsed_s <= 0) {
                    std::this_thread::yield();
                    continue;
                }
                if (elapsed_s > double(maxWorkCatchUp_s)) {
                    const auto lock = lockState();
                    skippedRealTime_s += elapsed_s - double(maxWorkCatchUp_s);
                    elapsed_s = double(maxWorkCatchUp_s);
                }
                const auto substeps = static_cast<std::size_t>(std::ceil(elapsed_s / stepLimit_s));
                const T timeStep_s = T(elapsed_s / double(substeps));
                const auto batchStart = Clock::now();
                std::size_t stepsTaken = 0;
                for (std::size_t substep = 0; substep < substeps && !control.stopRequested; ++substep) {
                    {
                        std::scoped_lock lock(control.stateMutex);
                        evolveStateUnlocked(timeStep_s);
                    }
                    ++stepsTaken;
                    while (control.waitingCallers > 0 && !control.stopRequested) {
                        std::this_thread::yield();
                    }
                }
                if (maxWorkStepStretch > T(1)) {
                    // The waits for other threads count too: they take real time from the simulation as well.
                    measuredWall_s += std::chrono::duration<double>(Clock::now() - batchStart).count();
                    measuredSteps += stepsTaken;
                    if (measuredSteps >= adaptationSteps) {
                        const double stepCost_s = measuredWall_s / double(measuredSteps);
                        stepLimit_s = std::clamp(stepCost_s / targetLoad, baseStep_s,
                                                 baseStep_s * double(maxWorkStepStretch));
                        {
                            const auto lock = lockState();
                            workTimeStepLimit_s = stepLimit_s;
                        }
                        measuredWall_s = 0;
                        measuredSteps = 0;
                    }
                }
            }
        } catch (...) {
            std::scoped_lock lock(control.stateMutex);
            control.error = std::current_exception();
        }
        control.running = false;
    }

    void exchangeGasUnlocked(T timeStep_s) {
        for (std::size_t i = 0; i < connections.size(); ++i) {
            // exchangeGas returns the mass entering the first component
            transferredMass_kg[i] -= double(connections[i].exchangeGas(timeStep_s));
        }
    }

    // The jaw torque drives the crankshaft; the flywheel's change of momentum reacts on the starter housing.
    void stepInertiaStarterUnlocked(T timeStep_s) {
        const T flywheelSpeedBefore_rad_s = inertiaStarter->getFlywheelSpeed_rad_s();
        const T crankInertia_kgm2 = crankshaft->getEffectiveMomentOfInertia_kgm2()
                                    + (transmission ? transmission->getMomentOfInertia_kgm2() : T(0));
        const T torque_Nm = inertiaStarter->step(timeStep_s, crankshaft->getSpeed_rad_s(), crankInertia_kgm2);
        if (torque_Nm != T(0)) {
            crankshaft->applyTorque_Nm(torque_Nm);
        }
        if (engineBlock) {
            typename EngineBlock<T>::Load impulse;
            impulse.torque[0] = -inertiaStarter->getParameters().flywheelInertia_kgm2
                                * (inertiaStarter->getFlywheelSpeed_rad_s() - flywheelSpeedBefore_rad_s);
            if (impulse.torque[0] != T(0)) {
                engineBlock->applyImpulse(impulse);
            }
        }
    }

    T starterTorqueUnlocked() const {
        return starterEngaged && crankshaft ? starter.torque_Nm(crankshaft->getSpeed_rad_s()) : T(0);
    }

    Propeller<T>& requirePropeller() {
        auto* propeller = driveshaft ? driveshaft->getPropeller() : nullptr;
        if (!propeller) {
            throw std::logic_error("The engine has no propeller");
        }
        return *propeller;
    }

    void evolveThermodynamicsUnlocked(T timeStep_s) {
        for (auto& pipe : pipeComponents) {
            pipe.evolve(timeStep_s);
        }
    }

    void evolveStateUnlocked(T timeStep_s) {
        const T pressureBefore = pressureRecording ? meanRecordedPressure() : T(0);
        if (crankshaft && crankshaftExternalTorque_Nm != T(0)) {
            crankshaft->applyTorque_Nm(crankshaftExternalTorque_Nm);
        }
        if (const T starterTorque_Nm = starterTorqueUnlocked(); starterTorque_Nm != T(0)) {
            crankshaft->applyTorque_Nm(starterTorque_Nm);
        }
        if (inertiaStarter && crankshaft) {
            stepInertiaStarterUnlocked(timeStep_s);
        }
        if (driveshaft && driveshaftExternalTorque_Nm != T(0)) {
            driveshaft->applyTorque_Nm(driveshaftExternalTorque_Nm);
        }
        exchangeGasUnlocked(timeStep_s);
        // The carburettor meters fuel for the air that just flowed through the throttle.
        if (injectionSystem) {
            injectionSystem->update(timeStep_s);
        }
        evolveThermodynamicsUnlocked(timeStep_s);
        for (auto& component : mechanicalComponents) {
            component->calculateForces();
        }
        for (auto& component : mechanicalComponents) {
            component->updateConfiguration(timeStep_s);
        }
        simulatedTime_s += double(timeStep_s);
        if (pressureRecording) {
            recordPressureSamples(pressureBefore, meanRecordedPressure(), timeStep_s);
        }
    }

    T meanRecordedPressure() const {
        T sum = T(0);
        for (const auto pipeId : pressureRecording->pipeIds) {
            sum += pipeComponents[pipeId].getPressure_kPa();
        }
        return sum / T(pressureRecording->pipeIds.size());
    }

    // Emits the samples falling into the step that just ended at simulatedTime_s.
    void recordPressureSamples(T pressureBefore, T pressureAfter, T timeStep_s) {
        auto& recording = *pressureRecording;
        const double stepStart_s = simulatedTime_s - double(timeStep_s);
        while (true) {
            const double sampleTime_s = recording.startTime_s
                                        + double(recording.nextSampleIndex) * recording.samplePeriod_s;
            if (sampleTime_s > simulatedTime_s) {
                break;
            }
            const double fraction = timeStep_s > T(0)
                ? std::clamp((sampleTime_s - stepStart_s) / double(timeStep_s), 0.0, 1.0) : 1.0;
            const double pressure = double(pressureBefore) + (double(pressureAfter) - double(pressureBefore)) * fraction;
            if (recording.samples.size() < recording.maxBufferedSamples) {
                recording.samples.push_back(static_cast<float>(pressure));
            } else {
                ++recording.droppedSamples;
            }
            ++recording.nextSampleIndex;
        }
    }

    Transmission<T>& requireTransmission() const {
        if (!transmission) {
            throw std::logic_error("The engine has no transmission");
        }
        return *transmission;
    }

    template<class Component, class... Args>
    Component& addMechanicalComponent(Args&&... args) {
        auto component = std::make_unique<Component>(std::forward<Args>(args)...);
        auto& result = *component;
        mechanicalComponents.push_back(std::move(component));
        // The crankshaft integrates the torques gathered from all other components, so it updates last.
        if (crankshaft) {
            std::stable_partition(mechanicalComponents.begin(), mechanicalComponents.end(),
                                  [this](const auto& c) { return c.get() != crankshaft; });
        }
        return result;
    }

    WorkThreadControl control;

    std::deque<PipeComponent<T>> pipeComponents;
    std::deque<GasConnection<T>> connections;
    std::vector<double> transferredMass_kg;    // per connection, positive toward the second component
    std::vector<std::unique_ptr<MechanicalComponent<T>>> mechanicalComponents;
    std::vector<std::unique_ptr<CrankshaftConnection<T>>> crankshaftConnections;
    std::vector<std::unique_ptr<ValveConnection<T>>> valveConnections;
    std::vector<std::unique_ptr<SparkplugConnection<T>>> sparkplugConnections;
    std::vector<std::unique_ptr<Magneto<T>>> magnetos;

    std::unique_ptr<Transmission<T>> transmission;
    std::unique_ptr<EngineBlock<T>> engineBlock;
    
    Crankshaft<T>* crankshaft = nullptr;
    Driveshaft<T>* driveshaft = nullptr;
    LubricationSystem<T>* lubrication = nullptr;
    CoolantSystem<T>* coolant = nullptr;

    T crankshaftExternalTorque_Nm = T(0);
    T driveshaftExternalTorque_Nm = T(0);
    StarterMotorParameters<T> starter;
    bool starterEngaged = false;
    std::optional<InertiaStarter<T>> inertiaStarter;
    // Long runs need more resolution than a float simulation time provides.
    double simulatedTime_s = 0;
    double skippedRealTime_s = 0;
    T maxWorkTimeStep_s = T(1e-5);
    T maxWorkCatchUp_s = T(0.02);
    T maxWorkStepStretch = T(1);
    double workTimeStepLimit_s = 1e-5;
    std::optional<PressureRecording> pressureRecording;
    std::optional<ThrottleControl> throttleControl;
    std::optional<MixtureControl> mixtureControl;
    // Points into connections, whose elements never move.
    std::unique_ptr<InjectionSystem<T>> injectionSystem;
};

// Pipe indices of the engine built by createTwoStrokeEngine.
namespace TwoStrokePipe {
    inline constexpr std::size_t exhaust = 0;
    inline constexpr std::size_t cylinder = 1;
    inline constexpr std::size_t crankcase = 2;
    inline constexpr std::size_t intake = 3;          // fuel injector, or the manifold behind the carburettor
    inline constexpr std::size_t atmosphere = 4;
    inline constexpr std::size_t airInlet = 5;        // only with a carburettor
}

// Gas connection indices of the engine built by createTwoStrokeEngine.
namespace TwoStrokeConnection {
    inline constexpr std::size_t exhaustValve = 0;
    inline constexpr std::size_t transferPort = 1;
    inline constexpr std::size_t intakeValve = 2;
    inline constexpr std::size_t tailpipe = 3;
    inline constexpr std::size_t throttle = 4;        // only with a carburettor: air inlet -> intake
}

// Default geometry: a 50 cc, crankcase-scavenged single-cylinder engine with uniflow scavenging. Valve timings
// are crank angles after top dead centre; both valves are driven once per crank turn.
template<class T>
struct TwoStrokeEngineParameters {
    static constexpr T degree = std::numbers::pi_v<T> / T(180);
    T bore_m = T(0.04);
    T stroke_m = T(0.04);
    T compressionRatio = T(8);
    T crankcaseCompressionRatio = T(1.4);
    T normalizedConnetingRodLength = T(2);       // rod length / stroke
    T transferPortEdgeDrop = T(0.78);            // transfer ports open ~125 degrees after TDC
    T transferPortWidth_m = T(0.03);             // combined width of the transfer ports
    T exhaustValveDiameter_m = T(0.02);
    T exhaustValveMaxLift_m = T(0.005);
    T exhaustValveOpening_rad = T(100) * degree; // opens before the transfer ports, so blowdown precedes scavenging
    T exhaustValveDuration_rad = T(140) * degree;
    T intakeValveDiameter_m = T(0.02);
    T intakeValveMaxLift_m = T(0.005);
    T intakeValveOpening_rad = T(230) * degree;  // crankcase intake while the rising piston expands the crankcase
    T intakeValveDuration_rad = T(190) * degree;
    T exhaustPipeVolume_m3 = T(0.0005);
    T tailpipeArea_m2 = T(0.0003);
    T cylinderWallTemperature_Kelvin = T(400);   // initial temperature of the (warm) cylinder wall
    // Wall thermal masses (mass * specific heat) and conductances (h*A) to the surrounding air.
    // A zero heat capacity keeps that wall at a constant temperature.
    T cylinderWallHeatCapacity_J_K = T(540);      // ~0.6 kg aluminium barrel and head
    T cylinderCoolingConductance_W_K = T(4);      // cooling fins in the fan air flow
    T crankcaseWallHeatCapacity_J_K = T(900);     // ~1 kg aluminium crankcase
    T crankcaseCoolingConductance_W_K = T(2);
    T exhaustWallHeatCapacity_J_K = T(200);       // ~0.4 kg steel exhaust pipe
    T exhaustCoolingConductance_W_K = T(1);
    T ambientTemperature_Kelvin = T(Constants::roomTemperature_Kelvin);
    T flywheelInertia_kgm2 = T(0.005);
    T frictionCoefficient_Nms = T(0.001);
    T ignitionAdvance_rad = T(25) * degree;
    T sparkDuration_rad = T(20) * degree;         // magneto pulse and spark plug window
    T magnetoMaxVoltage_V = T(20000);
    T magnetoCornerSpeed_rad_s = T(36);           // the 8 kV jump voltage is reached at ~150 rpm
    T magnetoPeakDragTorque_Nm = T(0.05);         // electromagnetic drag at the corner speed
    T driveshaftInertia_kgm2 = T(0.1);
    T driveshaftFrictionCoefficient_Nms = T(0.0005);
    T transmissionGearRatio = T(3);               // crankshaft speed / driveshaft speed
    T initialSpeed_rad_s = T(0);                // starter speed, ~2900 rpm
    T pistonMass_kg = T(0.06);
    EngineBlockParameters<T> block{T(4), {T(0.025), T(0.04), T(0.04)}};
    // Optional parts, all off by default: the bare engine breathes from a fuel injector that always holds
    // fresh premixed charge and drives a geared output shaft.
    std::optional<InjectionSystemParameters<T>> carburettor;   // a slide carburettor feeding the intake manifold
    T intakeManifoldVolume_m3 = T(0.0001);
    T throttle = T(1);
    T mixture = T(0.8);
    std::optional<PropellerParameters<T>> propeller;           // driven through the transmission, clutch engaged
    T propellerHubX_m = T(0.12);
    std::optional<StarterMotorParameters<T>> starter;          // an electric starter on the crankshaft
    std::optional<InertiaStarterParameters<T>> inertiaStarter; // a flywheel starter on the crankshaft
};

/*
    Test-stand fit of the 50 cc single: a model-aircraft slide carburettor with a small fuel tank, a direct
    drive two-blade 22 x 9 inch wooden propeller and a small electric starter.
*/
template<class T>
TwoStrokeEngineParameters<T> twoStrokePropellerEngineParameters() {
    TwoStrokeEngineParameters<T> p;
    // The jet to venturi ratio of the V8 carburettor, so the full-rich air-fuel ratio is about 11.5 as well.
    p.carburettor = InjectionSystemParameters<T>{
        .tankCapacity_kg = T(3), .initialTankFuel_kg = T(2.5), .pumpMaxFlowRate_kg_s = T(0.002),
        .floatBowlCapacity_kg = T(0.02), .throttleBoreDiameter_m = T(0.016),
        // The bore is generous for 50 cc: a narrow idle stop, so the closed throttle really throttles.
        .idleThrottleOpening = T(0.02), .venturiDiameter_m = T(0.012), .mainJetDiameter_m = T(0.00083)};
    p.propeller = PropellerParameters<T>{.diameter_m = T(0.56), .bladeCount = 2, .pitchToDiameter = T(0.41),
                                         .variablePitch = false};   // one-piece wooden propeller
    p.transmissionGearRatio = T(1);
    p.driveshaftInertia_kgm2 = T(0.006);           // ~0.15 kg wooden blades
    p.driveshaftFrictionCoefficient_Nms = T(0);
    // Compression peaks near 20 N m on the crank, so the starter is a strong hobby starter.
    p.starter = StarterMotorParameters<T>{.stallTorque_Nm = T(20), .noLoadSpeed_rpm = T(1500)};
    // A scaled-down inertia starter for the dashboard: the jaw turns at up to ~1400 rpm, ~200 J stored.
    p.inertiaStarter = InertiaStarterParameters<T>{
        .flywheelInertia_kgm2 = T(0.0003), .reductionRatio = T(8), .motorStallTorque_Nm = T(0.04),
        .motorNoLoadSpeed_rpm = T(16000), .flywheelDrag_Nms = T(0.00001), .flywheelFriction_Nm = T(0.0005),
        .clutchSlipTorque_Nm = T(25), .clutchStribeckSpeed_rad_s = T(10), .engageTime_s = T(0.05)};
    return p;
}

/*
    Cycle: as the piston rises it compresses the charge above it while the crankcase volume grows and
    draws fresh charge through the intake valve. The spark fires before TDC; on the way down the burnt gas
    drives the piston and pre-compresses the crankcase charge. The exhaust valve in the cylinder head opens
    first (blowdown), then the piston uncovers the transfer ports and the pressurized crankcase charge
    scavenges the cylinder from the bottom up towards the exhaust valve.
    The crankshaft starts at BDC with every volume full of charge at ambient pressure.
*/
template<class T>
CombustionEngine<T> createTwoStrokeEngine(const TwoStrokeEngineParameters<T>& parameters = {}) {
    const auto& p = parameters;
    if (!(p.compressionRatio > T(1)) || !(p.crankcaseCompressionRatio > T(1))) {
        throw std::invalid_argument("Compression ratios must exceed one");
    }
    const T pistonArea_m2 = std::numbers::pi_v<T> * p.bore_m * p.bore_m / T(4);
    const T sweptVolume_m3 = pistonArea_m2 * p.stroke_m;
    const T clearanceVolume_m3 = sweptVolume_m3 / (p.compressionRatio - T(1));
    const T crankcaseClearanceVolume_m3 = sweptVolume_m3 / (p.crankcaseCompressionRatio - T(1));

    CombustionEngine<T> engine(std::size_t(0));
    engine.addPipeComponent(PipeFactory::createExhaustPipe<T>(p.exhaustPipeVolume_m3));
    engine.addPipeComponent(PipeFactory::createCylinder<T>(clearanceVolume_m3 + sweptVolume_m3,
                                                           p.cylinderWallTemperature_Kelvin));
    engine.addPipeComponent(PipeFactory::createCylinder<T>(crankcaseClearanceVolume_m3));
    const T roomTemperature_Kelvin = T(Constants::roomTemperature_Kelvin);
    if (p.carburettor) {
        engine.addPipeComponent(PipeComponent<T>(
            FuelComposition<T>::createEnvironmentAir(roomTemperature_Kelvin, p.intakeManifoldVolume_m3),
            roomTemperature_Kelvin, p.intakeManifoldVolume_m3));
    } else {
        engine.addPipeComponent(PipeFactory::createFuelInjector<T>());
    }
    engine.addPipeComponent(PipeFactory::createRoom<T>());
    if (p.carburettor) {
        engine.addPipeComponent(PipeFactory::createAirInlet<T>());
    }
    engine.getPipeComponent(TwoStrokePipe::exhaust).setWallThermalProperties(
        p.exhaustWallHeatCapacity_J_K, p.exhaustCoolingConductance_W_K, p.ambientTemperature_Kelvin);
    engine.getPipeComponent(TwoStrokePipe::cylinder).setWallThermalProperties(
        p.cylinderWallHeatCapacity_J_K, p.cylinderCoolingConductance_W_K, p.ambientTemperature_Kelvin);
    engine.getPipeComponent(TwoStrokePipe::crankcase).setWallThermalProperties(
        p.crankcaseWallHeatCapacity_J_K, p.crankcaseCoolingConductance_W_K, p.ambientTemperature_Kelvin);

    // Flow areas start closed; the piston opens the transfer ports and the crankshaft drives the valves.
    engine.connecttPipeComponents(TwoStrokePipe::cylinder, TwoStrokePipe::exhaust, T(0));
    auto& transferPort = engine.connecttPipeComponents(TwoStrokePipe::crankcase, TwoStrokePipe::cylinder, T(0));
    engine.connecttPipeComponents(TwoStrokePipe::intake, TwoStrokePipe::crankcase, T(0));
    engine.connecttPipeComponents(TwoStrokePipe::exhaust, TwoStrokePipe::atmosphere, p.tailpipeArea_m2);
    if (p.carburettor) {
        const T throttleBoreArea_m2 = std::numbers::pi_v<T> * p.carburettor->throttleBoreDiameter_m
                                      * p.carburettor->throttleBoreDiameter_m / T(4);
        engine.connecttPipeComponents(TwoStrokePipe::airInlet, TwoStrokePipe::intake, throttleBoreArea_m2,
                                      p.carburettor->throttleDischargeCoefficient);
        auto& carburettor = engine.configureInjectionSystem(TwoStrokeConnection::throttle, *p.carburettor);
        carburettor.setThrottle(p.throttle);
        carburettor.setMixture(p.mixture);
        const T fuelMassFraction = engine.getMixtureFuelMassFraction();
        engine.getPipeComponent(TwoStrokePipe::intake).setComposition(PipeFactory::createPremixedCharge(
            roomTemperature_Kelvin, p.intakeManifoldVolume_m3, PipeFactory::ambientPressure_kPa<T>(),
            fuelMassFraction, p.carburettor->octaneRating));
        for (const std::size_t pipe : {TwoStrokePipe::cylinder, TwoStrokePipe::crankcase}) {
            auto& volume = engine.getPipeComponent(pipe);
            volume.setComposition(PipeFactory::createPremixedCharge(
                T(Constants::engineInitialTemperature_Kelvin), volume.getVolume_m3(),
                PipeFactory::ambientPressure_kPa<T>(), fuelMassFraction, p.carburettor->octaneRating));
        }
    }

    auto& crankshaft = engine.addCrankshaft(p.flywheelInertia_kgm2, p.frictionCoefficient_Nms);
    engine.addEngineBlock(p.block);
    crankshaft.setAngle_rad(std::numbers::pi_v<T>);
    crankshaft.setSpeed_rad_s(p.initialSpeed_rad_s);

    auto& cylinder = engine.addCylinder(TwoStrokePipe::cylinder, p.stroke_m, pistonArea_m2, clearanceVolume_m3,
                                        TwoStrokePipe::crankcase, crankcaseClearanceVolume_m3, p.pistonMass_kg);
    cylinder.addPort(transferPort, p.transferPortWidth_m, p.transferPortEdgeDrop, true);
    engine.connectPiston(cylinder, T(0), p.normalizedConnetingRodLength);
    engine.addValve(TwoStrokeConnection::exhaustValve, p.exhaustValveDiameter_m, p.exhaustValveMaxLift_m,
                    p.exhaustValveOpening_rad, p.exhaustValveDuration_rad, T(0), T(1));
    engine.addValve(TwoStrokeConnection::intakeValve, p.intakeValveDiameter_m, p.intakeValveMaxLift_m,
                    p.intakeValveOpening_rad, p.intakeValveDuration_rad, T(0), T(1));

    const T ignitionAngle_rad = T(2) * std::numbers::pi_v<T> - p.ignitionAdvance_rad;
    auto& magneto = engine.addMagneto(ignitionAngle_rad, p.sparkDuration_rad, p.magnetoMaxVoltage_V,
                                      p.magnetoCornerSpeed_rad_s, p.magnetoPeakDragTorque_Nm);
    engine.addSparkplug(TwoStrokePipe::cylinder, ignitionAngle_rad, p.sparkDuration_rad, &magneto);
    auto& driveshaft = engine.addDriveshaft(p.driveshaftInertia_kgm2, p.driveshaftFrictionCoefficient_Nms,
                                            p.transmissionGearRatio);
    if (p.propeller) {
        driveshaft.setPropeller(*p.propeller);
        driveshaft.getPropeller()->setHubPosition_m(p.propellerHubX_m);
        engine.setClutchEngaged(true);
    }
    if (p.starter) {
        engine.configureStarter(*p.starter);
    }
    if (p.inertiaStarter) {
        engine.configureInertiaStarter(*p.inertiaStarter);
    }
    return engine;
}

// Pipe indices of the engine built by createV12AircraftEngine. Cylinders 0-5 are A1-A6 (bank A),
// cylinders 6-11 are B1-B6 (bank B); cylinder 1 of each bank sits at the propeller end.
namespace V12Pipe {
    inline constexpr std::size_t exhaustBankA = 0;
    inline constexpr std::size_t exhaustBankB = 1;
    inline constexpr std::size_t intake = 2;          // intake manifold behind the throttle
    inline constexpr std::size_t atmosphere = 3;
    inline constexpr std::size_t cylinderCount = 12;
    constexpr std::size_t cylinder(std::size_t cylinderIndex) { return 4 + cylinderIndex; }
    constexpr std::size_t exhaust(std::size_t cylinderIndex) {
        return cylinderIndex < cylinderCount / 2 ? exhaustBankA : exhaustBankB;
    }
    inline constexpr std::size_t airInlet = cylinder(cylinderCount);   // air scoop ahead of the carburettor
}

// Gas connection indices of the engine built by createV12AircraftEngine.
namespace V12Connection {
    inline constexpr std::size_t tailpipeBankA = 0;
    inline constexpr std::size_t tailpipeBankB = 1;
    constexpr std::size_t intakeValve(std::size_t cylinderIndex) { return 2 + 2 * cylinderIndex; }
    constexpr std::size_t exhaustValve(std::size_t cylinderIndex) { return 3 + 2 * cylinderIndex; }
    // Twin-choke updraught carburettor venturi and throttle: air inlet -> intake manifold
    inline constexpr std::size_t throttle = intakeValve(V12Pipe::cylinderCount);
}

/*
    Dual ignition of a four-stroke aircraft engine: two distributor magnetos (left and right), each with one
    output per cylinder, and two spark plugs per cylinder, one on each magneto, timed at the same advance.
    Either magneto alone keeps the engine running. ignitionCycleAngle_rad holds every cylinder's ignition angle
    in the 720-degree cycle; the distributor cam is evenly spaced, so the firing must be even too.
*/
template<class T, class Parameters, std::size_t cylinderCount, class CylinderPipe>
void addDualIgnition(CombustionEngine<T>& engine, const Parameters& p,
                     const std::array<T, cylinderCount>& ignitionCycleAngle_rad, CylinderPipe cylinderPipe) {
    constexpr T fullTurn = T(2) * std::numbers::pi_v<T>;
    constexpr T cycle = T(2) * fullTurn;
    const auto wrap = [](T angle, T length) {
        const T wrapped = std::fmod(angle, length);
        return wrapped < T(0) ? wrapped + length : wrapped;
    };
    const T interval = cycle / T(cylinderCount);
    const T breakerAngle_rad = wrap(ignitionCycleAngle_rad[0], cycle);
    for (const T angle : ignitionCycleAngle_rad) {
        const T slots = wrap(angle - breakerAngle_rad, cycle) / interval;
        if (std::abs(slots - std::round(slots)) * interval > T(1e-6)) {
            throw std::invalid_argument("Distributor magnetos need evenly spaced firing");
        }
    }
    for (std::size_t side = 0; side < 2; ++side) {
        auto& magneto = engine.addMagneto(breakerAngle_rad, p.sparkDuration_rad, p.magnetoMaxVoltage_V,
                                          p.magnetoCornerSpeed_rad_s, p.magnetoPeakDragTorque_Nm, cylinderCount,
                                          cycle);
        for (std::size_t i = 0; i < cylinderCount; ++i) {
            engine.addSparkplug(cylinderPipe(i), wrap(ignitionCycleAngle_rad[i], fullTurn), p.sparkDuration_rad,
                                &magneto, magneto.getDistributorOutput(ignitionCycleAngle_rad[i]));
        }
    }
}
/*
    Default geometry: a naturally aspirated 60-degree V12 four-stroke aircraft engine sized like the
    Rolls-Royce Merlin (27 litres). Valve timing angles are measured in the 720-degree cycle of each cylinder,
    from its firing top dead centre. Every cylinder has two intake and two exhaust valves, modelled as one
    equivalent valve each: diameter and lift scaled by sqrt(2) keep both the throat and the curtain area.
*/
template<class T>
struct V12AircraftEngineParameters {
    static constexpr T degree = std::numbers::pi_v<T> / T(180);
    T bore_m = T(0.1372);
    T stroke_m = T(0.1524);
    T compressionRatio = T(6);
    T normalizedConnetingRodLength = T(1.7);      // rod length / stroke
    T bankAngle_rad = T(60) * degree;
    T intakeValveDiameter_m = T(0.05) * std::numbers::sqrt2_v<T>;
    T intakeValveMaxLift_m = T(0.011) * std::numbers::sqrt2_v<T>;
    T intakeValveOpening_rad = T(330) * degree;   // 30 degrees before the exhaust top dead centre
    T intakeValveDuration_rad = T(270) * degree;  // closes 60 degrees after bottom dead centre
    T exhaustValveDiameter_m = T(0.046) * std::numbers::sqrt2_v<T>;
    T exhaustValveMaxLift_m = T(0.011) * std::numbers::sqrt2_v<T>;
    T exhaustValveOpening_rad = T(120) * degree;  // 60 degrees before bottom dead centre
    T exhaustValveDuration_rad = T(265) * degree; // closes 25 degrees after top dead centre
    T intakeManifoldVolume_m3 = T(0.012);
    // Fuel tanks, pump and the twin-choke carburettor, scaled from the V8 by the swept volume: the jet to
    // venturi ratio matches, so the full-rich air-fuel ratio is about 11.5 as well.
    InjectionSystemParameters<T> carburettor{
        .tankCapacity_kg = T(300), .initialTankFuel_kg = T(280), .pumpMaxFlowRate_kg_s = T(0.15),
        .floatBowlCapacity_kg = T(0.6), .throttleBoreDiameter_m = T(0.11), .venturiDiameter_m = T(0.082),
        .mainJetDiameter_m = T(0.00565)};
    T throttle = T(1);                            // initial position, 1 is wide open
    T mixture = T(0.8);                           // initial setting: air-fuel ratio about 14.4
    T exhaustManifoldVolume_m3 = T(0.004);        // per bank
    T exhaustOutletArea_m2 = T(0.012);            // ejector stubs of one bank
    T cylinderWallTemperature_Kelvin = T(360);    // initial temperature of the liquid-cooled cylinder walls
    // Liquid cooling: each cylinder wall gives heat through its jacket to the glycol coolant loop.
    T cylinderWallHeatCapacity_J_K = T(4000);     // liner and head of one cylinder
    T coolantConductance_W_K = T(150);            // wall to jacket coolant, per cylinder
    // 70/30 water-glycol under pressure, header tank and two radiators in the slipstream; starts cold.
    CoolantSystemParameters<T> coolantSystem{
        .coolantMass_kg = T(55), .coolantSpecificHeat_J_kgK = T(3600), .blockHeatCapacity_J_K = T(90000),
        .pumpDisplacement_m3_per_rad = T(2.2e-5), .thermostatOpening_K = T(360), .thermostatFullyOpen_K = T(373),
        .radiatorFaceArea_m2 = T(0.6), .radiatorConductance_W_K = T(8000), .surfaceConductance_W_K = T(30),
        .boilingTemperature_K = T(400)};
    // Ground shells (about 0.4 um roughness) touch only below a film of about 3 roughnesses, near Sommerfeld 0.004.
    static constexpr T journalTransition = T(0.004);
    // Dry sump pressure lubrication with SAE 50 aviation oil; starts cold.
    OilSystemParameters<T> oilSystem{
        .oilMass_kg = T(25), .pumpDisplacement_m3_per_rad = T(5e-6), .galleryConductance_m3 = T(6e-11),
        .reliefPressure_kPa = T(620), .coolerConductance_W_K = T(1600), .crankcaseConductance_W_K = T(20),
        // Forged aero pistons in a 137 mm bore are fitted loose (about 0.5 mm diametral) so the hot skirt never touches.
        .piston = {.ringTension_N = T(180), .skirtArea_m2 = T(0.006), .coldClearance_m = T(0.00026), .oilShare = T(0.02)},
        .mainBearings = JournalBearingParameters<T>{.radius_m = T(0.044), .length_m = T(0.04),
                                                    .clearance_m = T(5e-5), .count = T(7), .oilShare = T(0.3),
                                                    .transition = journalTransition, .thermal = {T(600), T(5)}},
        .rodBearing = JournalBearingParameters<T>{.radius_m = T(0.038), .length_m = T(0.05),
                                                  .clearance_m = T(4e-5), .oilShare = T(0.05),
                                                  .transition = journalTransition, .thermal = {T(350), T(3)}},
        .valveTrain = ValveTrainParameters<T>{.oilShare = T(0.006)},
        .propellerBearing = RollingBearingParameters<T>{.pitchDiameter_m = T(0.14), .oilShare = T(0.05),
                                                        .thermal = {T(3000), T(8)}},
        // Wide, ground and case-hardened spur pinion under jets: an elastohydrodynamic film at full power, near 1.5 % loss.
        .reductionGear = GearMeshParameters<T>{.faceWidth_m = T(0.09), .transition = T(4e-7), .oilShare = T(0.3)}};
    T exhaustWallHeatCapacity_J_K = T(3000);      // steel stubs and manifold of one bank
    T exhaustCoolingConductance_W_K = T(15);      // in the slipstream
    T ambientTemperature_Kelvin = T(Constants::roomTemperature_Kelvin);
    T crankshaftInertia_kgm2 = T(1.5);            // crankshaft, rods and reduction gear pinion
    StarterMotorParameters<T> starter{.stallTorque_Nm = T(2500)};
    // Eclipse-type inertia starter: ~11,600 rpm flywheel (~30 kJ); the jaw cranks at ~200 rpm, enough for the
    // magnetos to spark.
    std::optional<InertiaStarterParameters<T>> inertiaStarter = InertiaStarterParameters<T>{
        .flywheelInertia_kgm2 = T(0.04), .reductionRatio = T(50), .motorStallTorque_Nm = T(6),
        .flywheelDrag_Nms = T(0.0008), .flywheelFriction_Nm = T(0.04), .clutchSlipTorque_Nm = T(3000)};
    T frictionCoefficient_Nms = T(0.05);          // windage and seals; the oil system models the bearings
    T ignitionAdvance_rad = T(30) * degree;
    T sparkDuration_rad = T(20) * degree;
    T magnetoMaxVoltage_V = T(20000);
    T magnetoCornerSpeed_rad_s = T(36);           // the 8 kV jump voltage is reached at ~150 rpm
    T magnetoPeakDragTorque_Nm = T(1.2);          // per magneto; the engine has two
    T propellerInertia_kgm2 = T(80);              // three-blade constant-speed propeller
    T propellerBearingFriction_Nms = T(0);        // the oil system models the propeller thrust bearing
    // Rotol three-blade, ~14 kN static thrust at full power (blade element theory).
    PropellerParameters<T> propeller{.diameter_m = T(3.3), .pitchToDiameter = T(0.8), .chordScale = T(1)};
    T propellerHubX_m = T(0.85);  // propeller disc ahead of the block centre, reduction gear nose included
    PropellerPitchMode propellerPitchMode = PropellerPitchMode::manual;
    T propellerGovernorEngineRPM = T(2850);
    T reductionGearRatio = T(1) / T(0.42);        // crankshaft speed / propeller speed
    T initialSpeed_rad_s = T(0);
    T pistonMass_kg = T(1.0);
    EngineBlockParameters<T> block{T(650), {T(45), T(140), T(150)}};
};

/*
    Four-stroke cycle of each cylinder (720 degrees of crank rotation, the camshafts turn at half speed):
    power stroke from the firing top dead centre, exhaust, intake from the shared carburettor, compression.
    The crankshaft is a mirror-symmetric six-throw crank shared by both banks; bank B reaches top dead centre
    one bank angle after bank A on the same throw. The firing order 1A-6B-4A-3B-2A-5B-6A-1B-3A-4B-5A-2B fires
    one cylinder every 60 degrees. Dual ignition: two distributor magnetos (left and right) each fire one of the
    two plugs in every cylinder, so the engine keeps running on either magneto alone.
    The propeller is bolted to the reduction gearbox, so the clutch starts engaged. The crankshaft starts
    with A1 at firing top dead centre and every cylinder full of charge at ambient pressure.
*/
template<class T>
CombustionEngine<T> createV12AircraftEngine(const V12AircraftEngineParameters<T>& parameters = {}) {
    const auto& p = parameters;
    if (!(p.compressionRatio > T(1))) {
        throw std::invalid_argument("Compression ratio must exceed one");
    }
    constexpr T degree = V12AircraftEngineParameters<T>::degree;
    const T pistonArea_m2 = std::numbers::pi_v<T> * p.bore_m * p.bore_m / T(4);
    const T sweptVolume_m3 = pistonArea_m2 * p.stroke_m;
    const T clearanceVolume_m3 = sweptVolume_m3 / (p.compressionRatio - T(1));

    // Firing top dead centre of each cylinder in the 720-degree cycle. Bank A follows the inline-six order
    // 1-4-2-6-3-5 on throws 1/6 = 0, 3/4 = 120 and 2/5 = 240 degrees; bank B fires 60 degrees later.
    constexpr std::array<T, V12Pipe::cylinderCount> firingCycleAngle_deg{
        0, 240, 480, 120, 600, 360,      // A1-A6
        420, 660, 180, 540, 300, 60};    // B1-B6
    const T bankAngleShift_rad = p.bankAngle_rad - T(60) * degree;

    CombustionEngine<T> engine(std::size_t(0));
    for (std::size_t bank = 0; bank < 2; ++bank) {
        auto& manifold = engine.getPipeComponent(
            engine.addPipeComponent(PipeFactory::createExhaustPipe<T>(p.exhaustManifoldVolume_m3)));
        manifold.setWallThermalProperties(p.exhaustWallHeatCapacity_J_K, p.exhaustCoolingConductance_W_K,
                                          p.ambientTemperature_Kelvin);
    }
    const T roomTemperature_Kelvin = T(Constants::roomTemperature_Kelvin);
    // The manifold starts with the charge the carburettor meters; it is refilled once the jet is configured.
    engine.addPipeComponent(PipeComponent<T>(
        FuelComposition<T>::createEnvironmentAir(roomTemperature_Kelvin, p.intakeManifoldVolume_m3),
        roomTemperature_Kelvin, p.intakeManifoldVolume_m3));
    engine.addPipeComponent(PipeFactory::createRoom<T>());
    for (std::size_t i = 0; i < V12Pipe::cylinderCount; ++i) {
        auto& chamber = engine.getPipeComponent(engine.addPipeComponent(
            PipeFactory::createCylinder<T>(clearanceVolume_m3 + sweptVolume_m3, p.cylinderWallTemperature_Kelvin)));
        chamber.setWallThermalProperties(p.cylinderWallHeatCapacity_J_K, p.coolantConductance_W_K,
                                         p.coolantSystem.initialTemperature_K);
    }
    engine.addPipeComponent(PipeFactory::createAirInlet<T>());

    engine.connecttPipeComponents(V12Pipe::exhaustBankA, V12Pipe::atmosphere, p.exhaustOutletArea_m2);
    engine.connecttPipeComponents(V12Pipe::exhaustBankB, V12Pipe::atmosphere, p.exhaustOutletArea_m2);
    for (std::size_t i = 0; i < V12Pipe::cylinderCount; ++i) {
        engine.connecttPipeComponents(V12Pipe::intake, V12Pipe::cylinder(i), T(0));
        engine.connecttPipeComponents(V12Pipe::cylinder(i), V12Pipe::exhaust(i), T(0));
    }
    const T throttleBoreArea_m2 = std::numbers::pi_v<T> * p.carburettor.throttleBoreDiameter_m
                                  * p.carburettor.throttleBoreDiameter_m / T(4);
    engine.connecttPipeComponents(V12Pipe::airInlet, V12Pipe::intake, throttleBoreArea_m2,
                                  p.carburettor.throttleDischargeCoefficient);
    auto& carburettor = engine.configureInjectionSystem(V12Connection::throttle, p.carburettor);
    carburettor.setThrottle(p.throttle);
    carburettor.setMixture(p.mixture);
    const T fuelMassFraction = engine.getMixtureFuelMassFraction();
    engine.getPipeComponent(V12Pipe::intake).setComposition(PipeFactory::createPremixedCharge(
        roomTemperature_Kelvin, p.intakeManifoldVolume_m3, PipeFactory::ambientPressure_kPa<T>(), fuelMassFraction,
        p.carburettor.octaneRating));

    auto& crankshaft = engine.addCrankshaft(p.crankshaftInertia_kgm2, p.frictionCoefficient_Nms);
    engine.addEngineBlock(p.block);
    crankshaft.setAngle_rad(T(0));
    crankshaft.setSpeed_rad_s(p.initialSpeed_rad_s);
    engine.configureStarter(p.starter);
    if (p.inertiaStarter) {
        engine.configureInertiaStarter(*p.inertiaStarter);
    }

    std::array<T, V12Pipe::cylinderCount> ignitionCycleAngle_rad{};
    for (std::size_t i = 0; i < V12Pipe::cylinderCount; ++i) {
        const bool bankB = i >= V12Pipe::cylinderCount / 2;
        const T firingAngle_rad = firingCycleAngle_deg[i] * degree + (bankB ? bankAngleShift_rad : T(0));
        auto& cylinder = engine.addCylinder(V12Pipe::cylinder(i), p.stroke_m, pistonArea_m2, clearanceVolume_m3,
                                            std::nullopt, T(0), p.pistonMass_kg);
        const T axialPosition_m = (T(i % 6) - T(2.5)) * (p.bore_m + T(0.025));
        engine.connectPiston(cylinder, -firingAngle_rad, p.normalizedConnetingRodLength,
                             (bankB ? T(0.5) : T(-0.5)) * p.bankAngle_rad, axialPosition_m);
        // Refill the chamber at its starting piston position, so every cylinder starts at ambient pressure.
        auto& chamber = engine.getPipeComponent(V12Pipe::cylinder(i));
        chamber.setComposition(PipeFactory::createPremixedCharge(
            T(Constants::engineInitialTemperature_Kelvin), chamber.getVolume_m3(), PipeFactory::ambientPressure_kPa<T>(),
            fuelMassFraction));

        engine.addValve(V12Connection::intakeValve(i), p.intakeValveDiameter_m, p.intakeValveMaxLift_m,
                        p.intakeValveOpening_rad, p.intakeValveDuration_rad, -firingAngle_rad, T(0.5));
        engine.addValve(V12Connection::exhaustValve(i), p.exhaustValveDiameter_m, p.exhaustValveMaxLift_m,
                        p.exhaustValveOpening_rad, p.exhaustValveDuration_rad, -firingAngle_rad, T(0.5));

        ignitionCycleAngle_rad[i] = firingAngle_rad - p.ignitionAdvance_rad;
    }
    addDualIgnition(engine, p, ignitionCycleAngle_rad,
                    [](std::size_t i) { return V12Pipe::cylinder(i); });

    auto& driveshaft = engine.addDriveshaft(p.propellerInertia_kgm2, p.propellerBearingFriction_Nms, p.reductionGearRatio);
    driveshaft.setPropeller(p.propeller);
    driveshaft.getPropeller()->setHubPosition_m(p.propellerHubX_m);
    engine.setPropellerPitchMode(p.propellerPitchMode);
    engine.setPropellerGovernorEngineRPM(p.propellerGovernorEngineRPM);
    engine.setClutchEngaged(true);
    engine.addLubricationSystem(p.oilSystem);
    std::vector<std::size_t> jackets;
    for (std::size_t i = 0; i < V12Pipe::cylinderCount; ++i) {
        jackets.push_back(V12Pipe::cylinder(i));
    }
    engine.addCoolantSystem(p.coolantSystem, jackets);
    return engine;
}

// Pipe indices of the engine built by createV8AircraftEngine. Cylinders 0-3 are odd-numbered bank A
// cylinders 1/3/5/7; cylinders 4-7 are even-numbered bank B cylinders 2/4/6/8.
namespace V8Pipe {
    inline constexpr std::size_t exhaustBankA = 0;
    inline constexpr std::size_t exhaustBankB = 1;
    inline constexpr std::size_t intake = 2;          // intake manifold behind the throttle
    inline constexpr std::size_t atmosphere = 3;
    inline constexpr std::size_t cylinderCount = 8;
    constexpr std::size_t cylinder(std::size_t cylinderIndex) { return 4 + cylinderIndex; }
    constexpr std::size_t exhaust(std::size_t cylinderIndex) {
        return cylinderIndex < cylinderCount / 2 ? exhaustBankA : exhaustBankB;
    }
    inline constexpr std::size_t airInlet = cylinder(cylinderCount);   // air scoop ahead of the carburettor
}

// Gas connection indices of the engine built by createV8AircraftEngine.
namespace V8Connection {
    inline constexpr std::size_t tailpipeBankA = 0;
    inline constexpr std::size_t tailpipeBankB = 1;
    constexpr std::size_t intakeValve(std::size_t cylinderIndex) { return 2 + 2 * cylinderIndex; }
    constexpr std::size_t exhaustValve(std::size_t cylinderIndex) { return 3 + 2 * cylinderIndex; }
    // Carburettor venturi and throttle: air inlet -> intake manifold
    inline constexpr std::size_t throttle = intakeValve(V8Pipe::cylinderCount);
}

/*
    A naturally aspirated, liquid-cooled 90-degree V8 aircraft engine, using the 8.2 L Curtiss OX-5
    displacement as a reference. Valve events are measured from each cylinder's firing TDC over its
    720-degree four-stroke cycle. Each modeled intake/exhaust valve represents a pair of real valves.
*/
template<class T>
struct V8AircraftEngineParameters {
    static constexpr T degree = std::numbers::pi_v<T> / T(180);
    T bore_m = T(0.1143);                         // 4.5 in
    T stroke_m = T(0.127);                        // 5 in, approximately 8.2 L total displacement
    T compressionRatio = T(4.5);
    T normalizedConnetingRodLength = T(1.7);
    T bankAngle_rad = T(90) * degree;
    T intakeValveDiameter_m = T(0.04) * std::numbers::sqrt2_v<T>;
    T intakeValveMaxLift_m = T(0.009) * std::numbers::sqrt2_v<T>;
    T intakeValveOpening_rad = T(330) * degree;
    T intakeValveDuration_rad = T(270) * degree;
    T exhaustValveDiameter_m = T(0.037) * std::numbers::sqrt2_v<T>;
    T exhaustValveMaxLift_m = T(0.009) * std::numbers::sqrt2_v<T>;
    T exhaustValveOpening_rad = T(120) * degree;
    T exhaustValveDuration_rad = T(265) * degree;
    T intakeManifoldVolume_m3 = T(0.004);
    // Fuel tank, pump and carburettor; the main jet gives an air-fuel ratio of about 11.5 at full rich.
    InjectionSystemParameters<T> carburettor{.mainJetDiameter_m = T(0.0031)};
    T throttle = T(1);                            // initial position, 1 is wide open
    T mixture = T(0.8);                           // initial setting: air-fuel ratio about 14.4, near stoichiometric
    T exhaustManifoldVolume_m3 = T(0.0025);       // per bank
    T exhaustOutletArea_m2 = T(0.006);
    T cylinderWallTemperature_Kelvin = T(360);
    T cylinderWallHeatCapacity_J_K = T(3000);     // liner and head of one cylinder
    T coolantConductance_W_K = T(120);            // wall to jacket coolant, per cylinder
    // Water-glycol loop with a nose radiator in the propeller slipstream; starts cold.
    CoolantSystemParameters<T> coolantSystem{
        .coolantMass_kg = T(18), .blockHeatCapacity_J_K = T(35000), .pumpDisplacement_m3_per_rad = T(1.5e-5),
        .radiatorFaceArea_m2 = T(0.3), .radiatorConductance_W_K = T(3000), .boilingTemperature_K = T(390)};
    // Ground shells (about 0.4 um roughness) touch only below a film of about 3 roughnesses, near Sommerfeld 0.004.
    static constexpr T journalTransition = T(0.004);
    // Pressure lubrication with SAE 50 aviation oil; direct drive, so no reduction gear. Starts cold.
    OilSystemParameters<T> oilSystem{
        .oilMass_kg = T(10), .coolerConductance_W_K = T(250), .crankcaseConductance_W_K = T(10),
        .piston = {.ringTension_N = T(130), .skirtArea_m2 = T(0.005)},
        .mainBearings = JournalBearingParameters<T>{.radius_m = T(0.03), .length_m = T(0.035),
                                                    .clearance_m = T(3.5e-5), .count = T(5), .oilShare = T(0.25),
                                                    .transition = journalTransition},
        .rodBearing = JournalBearingParameters<T>{.radius_m = T(0.027), .length_m = T(0.03),
                                                  .clearance_m = T(3e-5), .oilShare = T(0.06),
                                                  .transition = journalTransition, .thermal = {T(250), T(2.5)}},
        .valveTrain = ValveTrainParameters<T>{.springPreload_N = T(250), .oilShare = T(0.009)},
        .propellerBearing = RollingBearingParameters<T>{.pitchDiameter_m = T(0.09), .oilShare = T(0.05)}};
    T exhaustWallHeatCapacity_J_K = T(2000);      // one bank manifold
    T exhaustCoolingConductance_W_K = T(12);
    T ambientTemperature_Kelvin = T(Constants::roomTemperature_Kelvin);
    T crankshaftInertia_kgm2 = T(0.8);
    StarterMotorParameters<T> starter{};          // 1500 N m stall torque, cranks at up to 300 rpm
    // ~11,600 rpm flywheel (~15 kJ); the jaw cranks at ~200 rpm, enough for the magnetos to spark.
    std::optional<InertiaStarterParameters<T>> inertiaStarter = InertiaStarterParameters<T>{
        .flywheelInertia_kgm2 = T(0.02), .reductionRatio = T(45), .motorStallTorque_Nm = T(3),
        .flywheelDrag_Nms = T(0.0004), .flywheelFriction_Nm = T(0.02), .clutchSlipTorque_Nm = T(1800)};
    T frictionCoefficient_Nms = T(0.02);          // windage and seals; the oil system models the bearings
    T ignitionAdvance_rad = T(30) * degree;
    T sparkDuration_rad = T(20) * degree;
    T magnetoMaxVoltage_V = T(20000);
    T magnetoCornerSpeed_rad_s = T(36);
    T magnetoPeakDragTorque_Nm = T(0.48);         // per magneto; the engine has two
    T propellerInertia_kgm2 = T(8);
    T propellerBearingFriction_Nms = T(0);        // the oil system models the propeller thrust bearing
    PropellerParameters<T> propeller{.diameter_m = T(2.1), .pitchToDiameter = T(0.8), .chordScale = T(1)};
    T propellerHubX_m = T(0.506); // propeller disc ahead of the block centre
    PropellerPitchMode propellerPitchMode = PropellerPitchMode::manual;
    T propellerGovernorEngineRPM = T(2400);
    T reductionGearRatio = T(1);                  // direct drive
    T initialSpeed_rad_s = T(0);
    T pistonMass_kg = T(0.65);
    EngineBlockParameters<T> block{T(175), {T(11), T(22), T(24)}};
};

/*
    The firing order is 1-8-4-3-6-5-7-2, with cylinders 1/3/5/7 on bank A and 2/4/6/8 on bank B.
    Throws are phased to fire evenly every 90 crank degrees. Dual ignition: two distributor magnetos (left and
    right) each fire one of the two plugs in every cylinder.
    A carburettor (InjectionSystem) draws ambient air from the air inlet through its venturi and throttle into
    the intake manifold, spraying fuel from the tank, pump and float bowl into it in proportion to the air
    flow; the manifold vaporises the fuel and feeds the intake valves.
    The propeller is directly driven and the clutch starts engaged. All cylinders start at ambient pressure.
*/
template<class T>
CombustionEngine<T> createV8AircraftEngine(const V8AircraftEngineParameters<T>& parameters = {}) {
    const auto& p = parameters;
    if (!(p.compressionRatio > T(1))) {
        throw std::invalid_argument("Compression ratio must exceed one");
    }
    constexpr T degree = V8AircraftEngineParameters<T>::degree;
    const T pistonArea_m2 = std::numbers::pi_v<T> * p.bore_m * p.bore_m / T(4);
    const T sweptVolume_m3 = pistonArea_m2 * p.stroke_m;
    const T clearanceVolume_m3 = sweptVolume_m3 / (p.compressionRatio - T(1));

    // Bank A indices are cylinders 1/3/5/7; bank B indices are 2/4/6/8.
    // Firing order 1-8-4-3-6-5-7-2, evenly spaced over 720 crank degrees.
    constexpr std::array<T, V8Pipe::cylinderCount> firingCycleAngle_deg{
        0, 270, 450, 540, 630, 180, 360, 90};
    const T bankAngleShift_rad = p.bankAngle_rad - T(90) * degree;

    CombustionEngine<T> engine(std::size_t(0));
    for (std::size_t bank = 0; bank < 2; ++bank) {
        auto& manifold = engine.getPipeComponent(
            engine.addPipeComponent(PipeFactory::createExhaustPipe<T>(p.exhaustManifoldVolume_m3)));
        manifold.setWallThermalProperties(p.exhaustWallHeatCapacity_J_K, p.exhaustCoolingConductance_W_K,
                                          p.ambientTemperature_Kelvin);
    }
    const T roomTemperature_Kelvin = T(Constants::roomTemperature_Kelvin);
    // The manifold starts with the charge the carburettor meters; it is refilled once the jet is configured.
    engine.addPipeComponent(PipeComponent<T>(
        FuelComposition<T>::createEnvironmentAir(roomTemperature_Kelvin, p.intakeManifoldVolume_m3),
        roomTemperature_Kelvin, p.intakeManifoldVolume_m3));
    engine.addPipeComponent(PipeFactory::createRoom<T>());
    for (std::size_t i = 0; i < V8Pipe::cylinderCount; ++i) {
        auto& chamber = engine.getPipeComponent(engine.addPipeComponent(
            PipeFactory::createCylinder<T>(clearanceVolume_m3 + sweptVolume_m3, p.cylinderWallTemperature_Kelvin)));
        chamber.setWallThermalProperties(p.cylinderWallHeatCapacity_J_K, p.coolantConductance_W_K,
                                         p.coolantSystem.initialTemperature_K);
    }
    engine.addPipeComponent(PipeFactory::createAirInlet<T>());

    engine.connecttPipeComponents(V8Pipe::exhaustBankA, V8Pipe::atmosphere, p.exhaustOutletArea_m2);
    engine.connecttPipeComponents(V8Pipe::exhaustBankB, V8Pipe::atmosphere, p.exhaustOutletArea_m2);
    for (std::size_t i = 0; i < V8Pipe::cylinderCount; ++i) {
        engine.connecttPipeComponents(V8Pipe::intake, V8Pipe::cylinder(i), T(0));
        engine.connecttPipeComponents(V8Pipe::cylinder(i), V8Pipe::exhaust(i), T(0));
    }
    const T throttleBoreArea_m2 = std::numbers::pi_v<T> * p.carburettor.throttleBoreDiameter_m
                                  * p.carburettor.throttleBoreDiameter_m / T(4);
    engine.connecttPipeComponents(V8Pipe::airInlet, V8Pipe::intake, throttleBoreArea_m2,
                                  p.carburettor.throttleDischargeCoefficient);
    auto& carburettor = engine.configureInjectionSystem(V8Connection::throttle, p.carburettor);
    carburettor.setThrottle(p.throttle);
    carburettor.setMixture(p.mixture);
    const T fuelMassFraction = engine.getMixtureFuelMassFraction();
    engine.getPipeComponent(V8Pipe::intake).setComposition(PipeFactory::createPremixedCharge(
        roomTemperature_Kelvin, p.intakeManifoldVolume_m3, PipeFactory::ambientPressure_kPa<T>(), fuelMassFraction,
        p.carburettor.octaneRating));

    auto& crankshaft = engine.addCrankshaft(p.crankshaftInertia_kgm2, p.frictionCoefficient_Nms);
    engine.addEngineBlock(p.block);
    crankshaft.setAngle_rad(T(0));
    crankshaft.setSpeed_rad_s(p.initialSpeed_rad_s);
    engine.configureStarter(p.starter);
    if (p.inertiaStarter) {
        engine.configureInertiaStarter(*p.inertiaStarter);
    }

    std::array<T, V8Pipe::cylinderCount> ignitionCycleAngle_rad{};
    for (std::size_t i = 0; i < V8Pipe::cylinderCount; ++i) {
        const bool bankB = i >= V8Pipe::cylinderCount / 2;
        const T firingAngle_rad = firingCycleAngle_deg[i] * degree + (bankB ? bankAngleShift_rad : T(0));
        auto& cylinder = engine.addCylinder(V8Pipe::cylinder(i), p.stroke_m, pistonArea_m2, clearanceVolume_m3,
                                            std::nullopt, T(0), p.pistonMass_kg);
        const T axialPosition_m = (T(i % 4) - T(1.5)) * (p.bore_m + T(0.025));
        engine.connectPiston(cylinder, -firingAngle_rad, p.normalizedConnetingRodLength,
                             (bankB ? T(0.5) : T(-0.5)) * p.bankAngle_rad, axialPosition_m);
        auto& chamber = engine.getPipeComponent(V8Pipe::cylinder(i));
        chamber.setComposition(PipeFactory::createPremixedCharge(
            T(Constants::engineInitialTemperature_Kelvin), chamber.getVolume_m3(), PipeFactory::ambientPressure_kPa<T>(),
            fuelMassFraction));

        engine.addValve(V8Connection::intakeValve(i), p.intakeValveDiameter_m, p.intakeValveMaxLift_m,
                        p.intakeValveOpening_rad, p.intakeValveDuration_rad, -firingAngle_rad, T(0.5));
        engine.addValve(V8Connection::exhaustValve(i), p.exhaustValveDiameter_m, p.exhaustValveMaxLift_m,
                        p.exhaustValveOpening_rad, p.exhaustValveDuration_rad, -firingAngle_rad, T(0.5));

        ignitionCycleAngle_rad[i] = firingAngle_rad - p.ignitionAdvance_rad;
    }
    addDualIgnition(engine, p, ignitionCycleAngle_rad,
                    [](std::size_t i) { return V8Pipe::cylinder(i); });

    auto& driveshaft = engine.addDriveshaft(p.propellerInertia_kgm2, p.propellerBearingFriction_Nms, p.reductionGearRatio);
    driveshaft.setPropeller(p.propeller);
    driveshaft.getPropeller()->setHubPosition_m(p.propellerHubX_m);
    engine.setPropellerPitchMode(p.propellerPitchMode);
    engine.setPropellerGovernorEngineRPM(p.propellerGovernorEngineRPM);
    engine.setClutchEngaged(true);
    engine.addLubricationSystem(p.oilSystem);
    std::vector<std::size_t> jackets;
    for (std::size_t i = 0; i < V8Pipe::cylinderCount; ++i) {
        jackets.push_back(V8Pipe::cylinder(i));
    }
    engine.addCoolantSystem(p.coolantSystem, jackets);
    return engine;
}