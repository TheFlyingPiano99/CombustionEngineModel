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
#include <unordered_map>
#include <utility>
#include <vector>
#include "gas/pipe_component.hpp"
#include "gas/pipe_factory.hpp"
#include "mechanics/mechanical_component.hpp"
#include "mechanics/cylinder.hpp"
#include "mechanics/crankshaft.hpp"
#include "mechanics/crankshaft_connection.hpp"
#include "gas/valve_connection.hpp"
#include "electrical/sparkplug_connection.hpp"
#include "mechanics/transmission.hpp"
#include "mechanics/driveshaft.hpp"
#include "mechanics/engine_block.hpp"
#include "engine/engine_scene_state.hpp"
#include "gas/injection_system.hpp"
#include "mechanics/inertia_starter.hpp"
#include "gas/supercharger.hpp"
#include "hydraulics/lubrication.hpp"
#include "hydraulics/coolant_system.hpp"
#include "electrical/electrical_system.hpp"
#include "hydraulics/fluid_circuit.hpp"
#include "hydraulics/hydraulic_network.hpp"
#include "layout/layout_mass.hpp"
#include "layout/layout_design.hpp"
#include "common/constants.hpp"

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
                                           const std::array<std::size_t, 2>& outlets,
                                           bool includeGasLinks = false) const {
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
        state.crankshaftSpeed_rad_s = crankshaft ? crankshaft->getSpeed_rad_s() : T(0);
        state.crankCycleAngle_rad = state.crankshaftAngle_rad;
        if (!valveConnections.empty()) {
            // The crank angle wraps every turn; a valve's cycle angle runs over its whole cycle.
            const auto& valve = *valveConnections.front();
            const T period = valve.getCycleLength_rad();
            T angle = std::fmod(valve.getCycleAngle_rad() - valve.getCrankshaftAngleOffset_rad(), period);
            state.crankCycleAngle_rad = angle < T(0) ? angle + period : angle;
        }
        if (const auto* propeller = driveshaft->getPropeller()) {
            const auto& parameters = propeller->getParameters();
            state.propellerDiameter_m = parameters.diameter_m;
            state.propellerBladeCount = parameters.bladeCount;
            state.propellerPitchToDiameter = parameters.pitchToDiameter;
            state.propellerChordScale = parameters.chordScale;
            state.bladeType = parameters.bladeType;
            state.bladeMaterial = parameters.material;
            state.spinner = parameters.spinner;
            state.variablePitch = parameters.variablePitch;
            state.propellerHubX_m = propeller->getHubPosition_m();
            state.propellerPitchOffset_rad = propeller->getPitchOffset_rad();
            if (propeller->hasVariablePitch()) {
                const T ratio = transmission ? transmission->getGearRatio() : T(1);
                state.governor = typename EngineSceneState<T>::Governor{
                    propeller->getGovernorSpeed_rad_s() * ratio * T(30) / std::numbers::pi_v<T>,
                    propeller->getBladeAngle75_rad(), propeller->getDesignBladeAngle75_rad()
                        + propeller->getCommandedPitchOffset_rad(),
                    propeller->governorDelivery_m3_s(), propeller->ramFlow_m3_s(),
                    propeller->getPitchMode() == PropellerPitchMode::constantSpeed};
            }
        }
        for (std::size_t bank = 0; bank < exhaustPipes.size(); ++bank) {
            const auto& pipe = pipeComponents.at(exhaustPipes[bank]);
            state.exhaust[bank] = {pipe.getWallTemperature_Kelvin(), pipe.getTemperature_Kelvin(),
                                   pipe.getComposition().exhaustGasFraction,
                                   transferredMass_kg.at(outlets[bank]), pipe.getTotalFuelBurned_kg()};
        }
        state.layout = layoutUnlocked();
        if (includeGasLinks) {
            state.gasLinks = gasTopologyUnlocked();
            for (std::size_t i = 0; i < state.gasLinks.size(); ++i) {
                state.gasLinks[i].transferredMass_kg = transferredMass_kg[i];
            }
        }
        state.pipeFittings = pipeFittings;
        state.oilGallery = oilGallery;
        state.radiatorValves = radiatorValves;
        state.exhaustPipes = exhaustPipes;
        const auto gasIn = [](const PipeComponent<T>& pipe) {
            const auto& composition = pipe.getComposition();
            return typename EngineSceneState<T>::Gas{
                composition.liquidFuelFraction + composition.vaporisedFuelFraction + composition.gasFuelFraction,
                composition.exhaustGasFraction, pipe.getTemperature_Kelvin(), pipe.getWallTemperature_Kelvin(),
                composition.flameIgnited};
        };
        for (const auto& link : crankshaftConnections) {
            const auto& cylinder = link->getCylinder();
            state.pistonDrop.push_back(cylinder.getNormalizedPistonDrop());
            state.cylinderGas.push_back(gasIn(cylinder.getCombustionChamber()));
        }
        for (const auto& route : state.layout->pipes) {
            state.pipeGas.push_back(route.pipeId && *route.pipeId < pipeComponents.size()
                                        ? gasIn(pipeComponents[*route.pipeId])
                                        : typename EngineSceneState<T>::Gas{});
        }
        state.liquidSpans.resize(state.layout->pipes.size());
        const auto appendLiquid = [&](const HydraulicLayout& network) {
            for (std::size_t i = 0; i < network.solution.segments.size(); ++i) {
                const auto& segment = network.solution.segments[i];
                T volume_m3 = T(0);
                for (const auto& bore : network.topology.segments[i].bores) {
                    const T a = bore.fromDiameter_m, b = bore.toDiameter_m;
                    volume_m3 += bore.length_m * std::numbers::pi_v<T> / T(12) * (a * a + a * b + b * b);
                }
                state.liquidSpans[segment.pipe].push_back({segment.from_m, segment.to_m, segment.fromPressure_Pa,
                    segment.toPressure_Pa, segment.flow_m3_s,
                    segment.flow_m3_s * (segment.to_m - segment.from_m) / volume_m3});
            }
        };
        appendLiquid(oilNetwork);
        appendLiquid(coolantNetwork);
        for (const std::size_t source : layoutValveSources) {
            state.valveLift_m.push_back(valveConnections[source]->getLift_m());
        }
        if (lubrication) {
            const auto oil = lubrication->getState();
            state.lubrication = {oil.oilTemperature_K, oil.oilPressure_kPa, oil.oilFlow_m3_s};
        }
        if (coolant) {
            const auto water = coolant->getState();
            state.coolant = {water.temperature_K, water.radiatorFlow_m3_s, water.radiatorOpening, water.boiling};
            state.radiatorFlow_m3_s.resize(state.layout->vessels.size());
            for (const auto& core : coolantNetwork.solution.vessels) {
                if (state.layout->vessels[core.vessel].role == VesselRole::radiator) {
                    state.radiatorFlow_m3_s[core.vessel] = core.flow_m3_s;
                }
            }
        }
        if (injectionSystem) {
            const auto& p = injectionSystem->getParameters();
            state.fuelSupply = {p.tankCapacity_kg / p.fuelDensity_kg_m3,
                                injectionSystem->getTankFuel_kg() / p.tankCapacity_kg,
                                injectionSystem->getPumpedVolume_m3(), injectionSystem->getBoostVolume_m3()};
        }
        if (inertiaStarter) {
            const auto status = inertiaStarter->getStatus();
            state.starter = {status.flywheelAngle_rad, status.flywheelSpeed_rpm * std::numbers::pi_v<T> / T(30),
                             status.engagement, status.phase == InertiaStarterPhase::meshed,
                             status.phase == InertiaStarterPhase::winding};
        }
        if (supercharger) {
            const auto status = supercharger->getStatus();
            state.supercharger = {status.impellerAngle_rad, supercharger->getImpellerSpeed_rad_s(), status.engaged,
                                  status.highGear, status.slipping};
        }
        if (electrics) {
            const auto status = electrics->getStatus();
            typename EngineSceneState<T>::Electrics drawn;
            for (const auto& device : status.devices) {
                drawn.deviceVoltage_V.push_back(device.voltage_V);
                drawn.deviceEnergised.push_back(device.energised);
                drawn.deviceMotorSpeed.push_back(device.motorSpeed);
            }
            drawn.wireCurrent_A = status.wireCurrents_A;
            drawn.wireVoltageFrom_V = status.wireVoltageFrom_V;
            drawn.wireVoltageTo_V = status.wireVoltageTo_V;
            drawn.nominalVoltage_V = electrics->getParameters().nominalVoltage_V;
            drawn.generatorOnline = status.generatorOnline;
            drawn.groundPowerCurrent_A = status.groundPowerCurrent_A;
            drawn.groundPower.set(status.groundPower);
            state.electrics = std::move(drawn);
            state.hangarLampLight = status.hangarLampLight;
            state.hangarLampCurrent_A = status.hangarLampCurrent_A;
            state.radioCurrent_A = status.radioCurrent_A;
            state.primary_A = status.primary_A;
            state.secondary_A = status.secondary_A;
        }
        return state;
    }

    /*
        The engine's 3D arrangement (see EngineLayout). The cylinders come from the piston links that drive the
        physics; everything else is what the factory placed with setLayout.
    */
    std::shared_ptr<const EngineLayout<T>> getEngineLayout() const {
        const auto lock = lockState();
        return layoutUnlocked();
    }

    /*
        Places the pipes, shafts, bearings, vessels, gears, starter and shell; its cylinders and valves are ignored. The shell
        goes to the engine block and the radiator vessels to the coolant system (fixing its radiator face area),
        so add those first. Returns the mapping from input vessel indices to their positions in the new snapshot.
    */
    std::vector<std::size_t> setLayout(EngineLayout<T> layout) {
        const auto lock = lockStopped("setLayout");
        for (const auto& route : layout.pipes) {
            if (route.pipeId && *route.pipeId >= pipeComponents.size()) {
                throw std::out_of_range("A pipe route's gas volume does not exist");
            }
            if (route.path_m.size() < 2) {
                throw std::invalid_argument("A pipe route needs at least two points");
            }
        }
        // The engine's own cylinders, and a shell grown to enclose whatever the interior now needs.
        layout.cylinders = layoutUnlocked()->cylinders;
        if (engineBlock && !layout.shell.empty()) {
            layout_design::encloseInterior(layout);
        }
        // The oil and coolant must be plumbed soundly; only the radiators and the oil cooler the fluid flows
        // through cool it.
        const auto oilCircuit = fluid_circuit::analyse(layout, fluid_circuit::Circuit::oil);
        const auto coolantCircuit = fluid_circuit::analyse(layout, fluid_circuit::Circuit::coolant);
        fluid_circuit::require(oilCircuit);
        fluid_circuit::require(coolantCircuit);
        auto oilTopology = hydraulic_network::build(layout, oilCircuit);
        auto coolantTopology = hydraulic_network::build(layout, coolantCircuit);
        auto gallery = makeOilGallery(layout, oilTopology);
        auto fittings = std::make_shared<std::vector<PipeFitting>>();
        appendLiquidFittings(layout, oilTopology, *fittings);
        appendLiquidFittings(layout, coolantTopology, *fittings);
        appendGasFittings(layout, *fittings);
        if (const auto fuel = fuelSupplyRoutes(layout)) {
            appendContactFitting(fuel->mechanical, true, fuel->delivery, *fittings);
            if (fuel->boost) {
                appendContactFitting(*fuel->boost, true, fuel->delivery, *fittings);
                appendContactFitting(*fuel->boost, false, fuel->mechanical, *fittings);
            }
        }
        auto valves = std::make_shared<std::vector<typename EngineSceneState<T>::RadiatorValve>>();
        for (const auto& vessel : coolantTopology.vessels) {
            if (vessel.role == VesselRole::radiator) {
                for (const auto& segment : coolantTopology.segments) {
                    if (segment.to == vessel.inlet || segment.from == vessel.inlet) {
                        const auto& pipe = layout.pipes[segment.pipe];
                        const bool back = segment.to == vessel.inlet;
                        const T d = back ? segment.bores.back().toDiameter_m : segment.bores.front().fromDiameter_m;
                        const T station = back ? segment.to_m : segment.from_m;
                        const T reach = std::min(T(1.5) * d, segment.to_m - segment.from_m);
                        valves->push_back({pipe.pointAt_m(station), pipe.pointAt_m(station + (back ? -reach : reach)),
                                           d, segment.pipe, vessel.vessel, back});
                    }
                }
            }
        }
        // The block weighs what is placed on it.
        MassProperties<T> mass;
        if (engineBlock && !layout.shell.empty()) {
            mass = layout_mass::of(layout);
        }
        std::vector<VesselLayout<T>> radiators;
        std::vector<VesselLayout<T>> kept;
        std::vector<std::size_t> vesselInSnapshot(layout.vessels.size());
        bool oilCooled = false;
        for (std::size_t i = 0; i < layout.vessels.size(); ++i) {
            const auto& vessel = layout.vessels[i];
            oilCooled = oilCooled || (vessel.role == VesselRole::oilCooler && oilCircuit.flowsThrough(i));
            if (vessel.role == VesselRole::radiator && coolantCircuit.flowsThrough(i)) {
                vesselInSnapshot[i] = radiators.size();
                radiators.push_back(vessel);
            } else {
                vesselInSnapshot[i] = kept.size();
                kept.push_back(vessel);
            }
        }
        for (std::size_t i = 0; i < layout.vessels.size(); ++i) {
            if (layout.vessels[i].role == VesselRole::radiator && coolantCircuit.flowsThrough(i)) {
                vesselInSnapshot[i] += kept.size();
            }
        }
        for (auto& vessel : coolantTopology.vessels) {
            vessel.vessel = vesselInSnapshot[vessel.vessel];
        }
        for (auto& valve : *valves) {
            valve.vessel = vesselInSnapshot[valve.vessel];
        }
        layout.vessels = std::move(kept);
        if (!layout.shell.empty() && !engineBlock) {
            throw std::logic_error("An engine shell needs an engine block");
        }
        if (!radiators.empty() && !coolant) {
            throw std::logic_error("Radiators need a coolant system");
        }
        if (engineBlock) {
            engineBlock->setShell(std::move(layout.shell));
        }
        if (coolant) {
            coolant->setRadiators(std::move(radiators));
        }
        if (!layout.electricDevices.empty() && !electrics) {
            throw std::logic_error("Electric devices need an electrical system");
        }
        if (lubrication && !oilCircuit.empty()) {
            lubrication->setCoolerConnected(oilCooled);
        }
        if (mass.mass_kg > T(0)) {
            engineBlock->setMassProperties(mass.mass_kg, mass.momentOfInertia_kgm2, mass.centre_m);
        }
        if (injectionSystem) {
            configureFuelFeed(layout);
        }
        if (electrics) {
            electrics->setLayout(std::move(layout.electricDevices), std::move(layout.wires));
        }
        layout.electricDevices.clear();
        layout.wires.clear();
        layout.shell.clear();
        layout.cylinders.clear();
        layout.valves.clear();
        layoutParts = std::move(layout);
        pipeFittings = std::move(fittings);
        oilGallery = std::move(gallery);
        radiatorValves = std::move(valves);
        oilNetwork = {std::move(oilTopology)};
        fitGovernor();
        coolantNetwork = {std::move(coolantTopology)};
        if (lubrication) {
            lubrication->setNetworkSupply(std::nullopt);
        }
        if (coolant) {
            coolant->setNetworkRadiatorFlow(std::nullopt);
        }
        layoutCache.reset();
        return vesselInSnapshot;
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
        // Numbered in the order linked unless set otherwise (setCylinderNumbers).
        if (cylinder.getNumber() == 0) {
            unsigned number = 1;
            while (std::any_of(crankshaftConnections.begin(), crankshaftConnections.end(),
                               [&](const auto& link) { return link->getCylinder().getNumber() == number; })) {
                ++number;
            }
            cylinder.setNumber(number);
        }
        layoutCache.reset();
        return *crankshaftConnections.back();
    }

    /*
        Renumbers the cylinders as stamped on the block, in the order their pistons were linked (e.g. a V8's
        bank A as 1/3/5/7 and bank B as 2/4/6/8). The numbers must be unique and start from 1.
    */
    void setCylinderNumbers(const std::vector<unsigned>& numbers) {
        const auto lock = lockStopped("setCylinderNumbers");
        if (numbers.size() != crankshaftConnections.size()) {
            throw std::invalid_argument("Give every linked cylinder a number");
        }
        for (std::size_t i = 0; i < numbers.size(); ++i) {
            if (numbers[i] == 0 || std::count(numbers.begin(), numbers.end(), numbers[i]) != 1) {
                throw std::invalid_argument("Cylinder numbers must be unique and start from 1");
            }
        }
        for (std::size_t i = 0; i < numbers.size(); ++i) {
            crankshaftConnections[i]->getCylinder().setNumber(numbers[i]);
        }
        layoutCache.reset();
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
        layoutCache.reset();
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
        The work thread accumulates elapsed wall time and consumes whole simulation steps. The
        remainder carries over, so thread scheduling cannot modulate the gas solver's timestep.
        The catch-up backlog is limited to maxCatchUp_s. Excess wall time is counted by
        getSkippedRealTime_s() rather than building up unbounded latency.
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

    /*
        A barring drive (the ground crew's turning motor on the propeller hub) for slow cranking: it holds the
        crankshaft at least at the target speed, up to its torque, so the mechanism can be watched turning.
        It only ever drives: a firing engine overruns it. Its reaction goes to the ground, not the block.
    */
    void setCrankingDrive(T targetSpeed_rad_s, T maxTorque_Nm) {
        if (!std::isfinite(targetSpeed_rad_s) || targetSpeed_rad_s < T(0) || !std::isfinite(maxTorque_Nm)
            || maxTorque_Nm < T(0)) {
            throw std::invalid_argument("A cranking drive needs a nonnegative speed and torque");
        }
        const auto lock = lockState();
        if (!crankshaft) {
            throw std::logic_error("No crankshaft for the cranking drive to turn!");
        }
        crankingDrive = CrankingDrive{targetSpeed_rad_s, maxTorque_Nm, T(0)};
    }

    void releaseCrankingDrive() {
        const auto lock = lockState();
        crankingDrive.reset();
    }

    bool isCrankingDriveEngaged() const {
        const auto lock = lockState();
        return crankingDrive.has_value();
    }

    // The torque the cranking drive delivered in the last step (0 when released or overrun).
    T getCrankingDriveTorque_Nm() const {
        const auto lock = lockState();
        return crankingDrive ? crankingDrive->torque_Nm : T(0);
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

    /*
        A two-stage supercharger (see Supercharger) whose impellers pump in the given gas connections: the first
        stage from the throttle's downstream volume into the interstage volume, the second from there into the
        induction manifold. It starts disengaged, in low gear.
    */
    void configureSupercharger(const SuperchargerParameters<T>& parameters, std::size_t firstStageConnection,
                               std::size_t secondStageConnection) {
        const auto lock = lockStopped("configureSupercharger");
        const std::array<std::size_t, 2> stages{firstStageConnection, secondStageConnection};
        for (const std::size_t stage : stages) {
            if (stage >= connections.size()) {
                throw std::out_of_range("No such gas connection for a supercharger stage");
            }
        }
        if (stages[0] == stages[1]) {
            throw std::invalid_argument("The supercharger's stages need their own connections");
        }
        supercharger.emplace(parameters);
        superchargerStages = stages;
        for (const std::size_t stage : stages) {
            connections[stage].setImpeller(parameters.workCoefficient, parameters.efficiency);
            connections[stage].setImpellerTipSpeed_m_s(T(0));
        }
    }

    bool hasSupercharger() const {
        const auto lock = lockState();
        return supercharger.has_value();
    }

    // Engages or releases the supercharger's drive clutch (released, the impellers coast down).
    void setSuperchargerEngaged(bool engaged) {
        const auto lock = lockState();
        requireSupercharger().setEngaged(engaged);
    }

    // Low (moderate supercharge) or high (full supercharge) gear; the clutch slips until the impellers match it.
    void setSuperchargerHighGear(bool high) {
        const auto lock = lockState();
        requireSupercharger().setHighGear(high);
    }

    std::optional<SuperchargerStatus<T>> getSuperchargerStatus() const {
        const auto lock = lockState();
        if (!supercharger) {
            return std::nullopt;
        }
        auto status = supercharger->getStatus();
        const auto& first = connections[superchargerStages[0]];
        const auto& second = connections[superchargerStages[1]];
        status.inletPressure_kPa = first.getFirstComponent().getPressure_kPa();
        status.interstagePressure_kPa = second.getFirstComponent().getPressure_kPa();
        status.deliveryPressure_kPa = second.getSecondComponent().getPressure_kPa();
        return status;
    }

    SuperchargerParameters<T> getSuperchargerParameters() const {
        const auto lock = lockState();
        if (!supercharger) {
            throw std::logic_error("The engine has no supercharger");
        }
        return supercharger->getParameters();
    }

    // The DC electrical system (see ElectricalSystem); setLayout places and wires its devices.
    void addElectricalSystem(const ElectricalParameters<T>& parameters) {
        const auto lock = lockStopped("addElectricalSystem");
        electrics.emplace(parameters);
        layoutCache.reset();
    }

    bool hasElectricalSystem() const {
        const auto lock = lockState();
        return electrics.has_value();
    }

    std::optional<ElectricalStatus<T>> getElectricalStatus() const {
        const auto lock = lockState();
        return electrics ? std::optional(electrics->getStatus()) : std::nullopt;
    }

    ElectricalParameters<T> getElectricalParameters() const {
        const auto lock = lockState();
        return requireElectrics().getParameters();
    }

    void setBatteryMaster(bool on) {
        const auto lock = lockState();
        requireElectrics().setBatteryMaster(on);
    }

    void setGroundPower(bool connected) {
        const auto lock = lockState();
        requireElectrics().setGroundPower(connected);
    }

    void setWorkshopPower(const WorkshopPower& settings) {
        const auto lock = lockState();
        if (electrics) electrics->setWorkshopPower(settings);
    }

    void setWorkshopRadio(bool on) {
        const auto lock = lockState();
        if (electrics) electrics->setWorkshopRadio(on);
    }

    void setGeneratorField(bool on) {
        const auto lock = lockState();
        requireElectrics().setGeneratorField(on);
    }

    void setBatteryCharge(T fraction) {
        const auto lock = lockState();
        requireElectrics().setBatteryCharge(fraction);
    }

    // A load's own switch: the winding motor, the instruments or one of the electric pumps.
    void setElectricLoadSwitch(ElectricDeviceRole role, bool on) {
        const auto lock = lockState();
        requireElectrics().setLoadSwitch(role, on);
    }

    // Cold-and-dark simulator start, before stepping the engine.
    void switchOffElectricalSystems() {
        const auto lock = lockStopped("switchOffElectricalSystems");
        if (electrics) {
            electrics->switchOff();
        }
        for (auto& magneto : magnetos) {
            magneto->setEnabled(false);
        }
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

    void setRadiatorOpening(T opening) {
        const auto lock = lockState();
        if (!coolant) {
            throw std::logic_error("This engine has no radiator valves");
        }
        if (opening != coolant->getRadiatorOpening()) {
            coolant->setRadiatorOpening(opening);
            coolantNetwork.nextUpdate_s = simulatedTime_s;
        }
    }

    // How the current layout's oil or coolant is plumbed (indices refer to getEngineLayout()).
    fluid_circuit::Report getFluidCircuit(fluid_circuit::Circuit circuit) const {
        return fluid_circuit::analyse(*getEngineLayout(), circuit);
    }

    // The face area of the radiators the coolant flows through (0 without a coolant system).
    T getRadiatorFaceArea_m2() const {
        const auto lock = lockState();
        return coolant ? coolant->getRadiatorFaceArea_m2() : T(0);
    }

    bool isOilCoolerConnected() const {
        const auto lock = lockState();
        return lubrication && lubrication->isCoolerConnected();
    }

    // What the engine block moves with (see layout_mass); empty without a block.
    std::optional<MassProperties<T>> getBlockMassProperties() const {
        const auto lock = lockState();
        if (!engineBlock) {
            return std::nullopt;
        }
        return MassProperties<T>{engineBlock->getMass_kg(), engineBlock->getCentreOfMass_m(),
                                 engineBlock->getMomentOfInertia_kgm2()};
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
        oilNetwork.nextUpdate_s = coolantNetwork.nextUpdate_s = simulatedTime_s;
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
        auto& gear = requireTransmission();
        auto* prop = driveshaft ? driveshaft->getPropeller() : nullptr;
        const T previous = gear.getGearRatio();
        gear.setGearRatio(gearRatio);
        // Keep a crankshaft RPM command through a reduction gear change.
        if (prop && prop->getGovernorSpeed_rad_s() > T(0)) {
            prop->setGovernorSpeed_rad_s(prop->getGovernorSpeed_rad_s() * std::abs(previous / gearRatio));
        }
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

    // One coherent snapshot per audio block, not one engine lock per voice or sample.
    std::array<float, 6> pumpSoundSpeeds() const {
        const auto lock = lockState();
        const auto motor = [&](ElectricDeviceRole role) {
            return electrics ? float(electrics->pumpSpeed(role).value_or(T(0))) : 0.f;
        };
        const float rpm = crankshaft ? std::max(0.f, float(crankshaft->getSpeed_rad_s()) * 30 / std::numbers::pi_v<float>) : 0;
        return {motor(ElectricDeviceRole::fuelPump), motor(ElectricDeviceRole::primingPump),
                motor(ElectricDeviceRole::coolantPump),
                injectionSystem && injectionSystem->isFuelPumpEnabled() ? rpm / 3000 : 0,
                lubrication && lubrication->mechanicalPumpFlow_m3_s() > 0 ? rpm / 3000 : 0,
                coolant && coolant->mechanicalPumpFlow_m3_s() > 0 ? rpm / 3000 : 0};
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

    std::optional<PropellerParameters<T>> getPropellerParameters() const {
        const auto lock = lockState();
        const auto* propeller = driveshaft ? std::as_const(*driveshaft).getPropeller() : nullptr;
        if (!propeller) return std::nullopt;
        return propeller->getParameters();
    }

    std::optional<PropellerPitchStatus> getPropellerPitchStatus() const {
        const auto lock = lockState();
        const auto* propeller = driveshaft ? std::as_const(*driveshaft).getPropeller() : nullptr;
        if (!propeller) {
            return std::nullopt;
        }
        return PropellerPitchStatus{propeller->getPitchMode(), propeller->getPitchOffset_rad(),
                                    propeller->getCommandedPitchOffset_rad(), propeller->getBladeAngle75_rad(),
                                    propeller->getEffectivePitchToDiameter(), propeller->getGovernorSpeed_rad_s(),
                                    propeller->fineStopOffset_rad(), propeller->coarseStopOffset_rad(),
                                    propeller->hasVariablePitch()};
    }

    void reconfigurePropeller(const PropellerParameters<T>& parameters) {
        const auto lock = lockState();
        requirePropeller().reconfigure(parameters);
        fitGovernor();
        layoutCache.reset();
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
        startExhaustRecording(std::move(pipeIds), {}, samplePeriod_s, maxBufferedSamples);
    }

    // Sample internal pressure and the signed sum of distinct outward flows on the same clock.
    void startExhaustRecording(std::vector<std::size_t> pipeIds, std::vector<std::size_t> outlets,
                                double samplePeriod_s,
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
        PressureRecording recording{std::move(pipeIds), samplePeriod_s, simulatedTime_s, 0, maxBufferedSamples};
        for (auto id : outlets) {
            if (id >= connections.size()) throw std::out_of_range("Invalid exhaust outlet");
            auto& ids = recording.outlets;
            if (std::find(ids.begin(), ids.end(), id) == ids.end()) ids.push_back(id);
        }
        if (!outlets.empty()) recording.flow.reserve(std::min<std::size_t>(maxBufferedSamples, 65536));
        if (recording.outlets.size() == 2) recording.firstBank.reserve(std::min<std::size_t>(maxBufferedSamples, 65536));
        recording.samples.reserve(std::min<std::size_t>(maxBufferedSamples, 65536));
        pressureRecording = std::move(recording);
        recordPressureSamples(T(0), meanRecordedPressure(), T(0));
    }

    void stopPressureRecording() {
        const auto lock = lockState();
        pressureRecording.reset();
    }

    // Appends the samples recorded since the previous call to destination and returns how many were added.
    std::size_t takeRecordedPressureSamples(std::vector<float>& destination,
                                            std::vector<float>* outletFlow_kg_s = nullptr,
                                            std::vector<float>* firstBank_kg_s = nullptr) {
        const auto lock = lockState();
        if (!pressureRecording) {
            return 0;
        }
        auto& samples = pressureRecording->samples;
        destination.insert(destination.end(), samples.begin(), samples.end());
        const std::size_t count = samples.size();
        samples.clear();
        auto& flow = pressureRecording->flow;
        if (outletFlow_kg_s) outletFlow_kg_s->insert(outletFlow_kg_s->end(), flow.begin(), flow.end());
        flow.clear();
        auto& first = pressureRecording->firstBank;
        if (firstBank_kg_s) firstBank_kg_s->insert(firstBank_kg_s->end(), first.begin(), first.end());
        first.clear();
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
        std::vector<std::size_t> outlets;
        std::vector<float> flow;
        std::vector<float> firstBank; // optional synchronized stem, total flow remains unchanged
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
        double pending_s = 0;
        std::size_t measuredSteps = 0;
        try {
            while (!control.stopRequested) {
                const auto now = Clock::now();
                pending_s += std::chrono::duration<double>(now - previous).count();
                previous = now;
                // The old loop divided each scheduling interval into different-sized
                // steps. A tiny remainder could cost a whole extra engine update.
                const T timeStep_s = T(stepLimit_s);
                if (pending_s < double(timeStep_s)) {
                    // Batch short steps instead of spinning for every audio sample.
                    std::this_thread::sleep_for(std::chrono::microseconds(500));
                    continue;
                }
                if (pending_s > double(maxWorkCatchUp_s)) {
                    const auto lock = lockState();
                    skippedRealTime_s += pending_s - double(maxWorkCatchUp_s);
                    pending_s = double(maxWorkCatchUp_s);
                }
                const auto substeps = static_cast<std::size_t>(pending_s / double(timeStep_s));
                pending_s -= double(substeps) * double(timeStep_s);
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

    /*
        The impeller shaft takes the work its stages did on the gas in the last exchange; its drive's torque
        brakes (or, coasting faster than the gear, pushes) the crankshaft and its change of momentum reacts on the
        casing. The stages then pump at the new tip speeds.
    */
    void stepSuperchargerUnlocked(T timeStep_s) {
        const T speedBefore_rad_s = supercharger->getImpellerSpeed_rad_s();
        const T crankInertia_kgm2 = crankshaft->getEffectiveMomentOfInertia_kgm2()
                                    + (transmission ? transmission->getMomentOfInertia_kgm2() : T(0));
        const T gasPower_W = connections[superchargerStages[0]].getImpellerPower_W()
                             + connections[superchargerStages[1]].getImpellerPower_W();
        const T torque_Nm = supercharger->step(timeStep_s, crankshaft->getSpeed_rad_s(), crankInertia_kgm2, gasPower_W);
        if (torque_Nm != T(0)) {
            crankshaft->applyTorque_Nm(torque_Nm);
        }
        if (engineBlock) {
            typename EngineBlock<T>::Load impulse;
            impulse.torque[0] = -supercharger->getParameters().impellerInertia_kgm2
                                * (supercharger->getImpellerSpeed_rad_s() - speedBefore_rad_s);
            if (impulse.torque[0] != T(0)) {
                engineBlock->applyImpulse(impulse);
            }
        }
        for (std::size_t stage = 0; stage < 2; ++stage) {
            connections[superchargerStages[stage]].setImpellerTipSpeed_m_s(supercharger->tipSpeed_m_s(stage));
        }
    }

    Supercharger<T>& requireSupercharger() {
        if (!supercharger) {
            throw std::logic_error("The engine has no supercharger");
        }
        return *supercharger;
    }

    /*
        The generator's load brakes the crankshaft (its stator reacts on the block through the crankshaft's own
        reaction); the bus voltage at the winding motor sets the inertia starter's torque line.
    */
    void stepElectricsUnlocked(T timeStep_s) {
        const bool winding = inertiaStarter && inertiaStarter->getPhase() == InertiaStarterPhase::winding;
        if (inertiaStarter) {
            const auto& starterParameters = inertiaStarter->getParameters();
            electrics->setStarterMotor(starterParameters.motorStallTorque_Nm, starterParameters.motorNoLoadSpeed_rpm);
        }
        const T torque_Nm = electrics->step(timeStep_s, crankshaft->getSpeed_rad_s(), winding,
                                            inertiaStarter ? inertiaStarter->getFlywheelSpeed_rad_s() : T(0));
        if (torque_Nm != T(0)) {
            crankshaft->applyTorque_Nm(torque_Nm);
        }
        if (inertiaStarter && electrics->hasStarterMotor()) {
            inertiaStarter->setMotorSupply(electrics->starterSupplyFraction());
        }
        // The electric priming and auxiliary coolant pumps deliver according to their speed.
        if (lubrication) {
            lubrication->setPrimingPumpSpeed(electrics->pumpSpeed(ElectricDeviceRole::primingPump).value_or(T(0)));
        }
        if (coolant) {
            coolant->setAuxiliaryPumpSpeed(electrics->pumpSpeed(ElectricDeviceRole::coolantPump).value_or(T(0)));
        }
    }
    static constexpr T engineFuelPumpRatedSpeed_rad_s = T(1200) * std::numbers::pi_v<T> / T(30);

    struct HydraulicLayout {
        hydraulic_network::Topology<T> topology;
        hydraulic_network::Solution<T> solution;
        double nextUpdate_s = 0;
        bool pumping = false;
    };

    using PipeFitting = typename EngineSceneState<T>::PipeFitting;

    static std::shared_ptr<const std::vector<PipeRoute<T>>> makeOilGallery(
        const EngineLayout<T>& layout, const hydraulic_network::Topology<T>& network) {
        using Point = LayoutPoint<T>;
        struct Connection {
            Point point;
            T bore;
        };
        struct Junction {
            std::size_t node;
            std::vector<Connection> ends;
        };
        std::vector<Junction> junctions;
        const auto addEnd = [](std::vector<Connection>& ends, Point point, T bore) {
            const auto end = std::ranges::find(ends, point, &Connection::point);
            if (end == ends.end()) ends.push_back({point, bore});
            else end->bore = std::max(end->bore, bore);
        };
        const auto add = [&](std::size_t node, Point point, T bore) {
            auto group = std::ranges::find(junctions, node, &Junction::node);
            if (group == junctions.end()) {
                junctions.push_back({node, {{point, bore}}});
            } else {
                addEnd(group->ends, point, bore);
            }
        };
        for (const auto& port : network.enginePorts) {
            const auto& pipe = layout.pipes[port.pipe];
            const auto point = port.end == 0 ? 0 : pipe.path_m.size() - 1;
            add(port.drain, pipe.path_m[point], pipe.diameterAt_m(point));
        }
        auto routes = std::make_shared<std::vector<PipeRoute<T>>>();
        for (auto& group : junctions) {
            auto& ends = group.ends;
            const T bore = std::ranges::max(ends, {}, &Connection::bore).bore;
            if (group.node == network.engineDrain) {
                for (const auto& tank : network.vessels) {
                    if (tank.role != VesselRole::oilTank || tank.inlet != group.node) continue;
                    const auto& vessel = layout.vessels[tank.vessel];
                    const T tankBore = std::min(bore, T(2) * std::ranges::min(vessel.halfSize_m));
                    addEnd(ends, vessel.centre_m, tankBore);
                }
            }
            if (ends.size() < 2) continue;
            std::ranges::sort(ends, {}, &Connection::point);
            if (group.node != network.engineDrain) {
                PipeRoute<T> passage{PipeRole::oil, std::nullopt, {}, bore};
                for (const auto& end : ends) {
                    passage.path_m.push_back(end.point);
                    passage.diameters_m.push_back(end.bore);
                }
                routes->push_back(std::move(passage));
                continue;
            }
            // Centre the manifold between the ports and put its crown at the lowest port's lower edge.
            const auto [left, right] = std::ranges::minmax_element(ends, {}, [](const Connection& c) { return c.point[1]; });
            const T y = std::midpoint(left->point[1], right->point[1]);
            const auto lowerEdge = [](const Connection& c) { return c.point[2] - c.bore / T(2); };
            const T z = lowerEdge(*std::ranges::min_element(ends, {}, lowerEdge)) - bore / T(2);
            PipeRoute<T> manifold{PipeRole::oil, std::nullopt, {}, bore};
            for (const auto& end : ends) {
                const Point tap{end.point[0], y, z};
                if (manifold.path_m.empty() || tap != manifold.path_m.back()) manifold.path_m.push_back(tap);
                routes->push_back({PipeRole::oil, std::nullopt, {end.point, tap}, end.bore});
            }
            if (manifold.path_m.size() > 1) routes->push_back(std::move(manifold));
        }
        return routes;
    }

    static bool appendContactFitting(const PipeRoute<T>& branch, bool back, const PipeRoute<T>& host,
                                     std::vector<PipeFitting>& fittings,
                                     std::optional<std::size_t> layoutPipe = std::nullopt) {
        const T length = branch.length_m();
        const auto& joint = back ? branch.path_m.back() : branch.path_m.front();
        const T d = branch.diameterAt_m(back ? branch.path_m.size() - 1 : 0);
        const T reach = std::min(T(1.5) * d, length / T(2));
        const auto upstream = branch.pointAt_m(back ? length - reach : reach);
        std::vector<T> stations{T(0)};
        for (std::size_t i = 1; i < host.path_m.size(); ++i) {
            stations.push_back(stations.back() + hydraulic_network::detail::norm(
                hydraulic_network::detail::difference(host.path_m[i], host.path_m[i - 1])));
        }
        const auto tap = hydraulic_network::detail::project(joint, host, stations);
        if (tap.distance_m > d / T(2) + tap.radius_m || reach <= T(0)) {
            return false;
        }
        const T half = stations.back() / T(2);
        const T side = tap.along_m <= half ? T(1) : T(-1);
        const auto centre = host.pointAt_m(tap.along_m);
        const T downstreamStation = tap.along_m + side * std::min(reach, half);
        const auto downstream = host.pointAt_m(downstreamStation);
        const T from = branch.diameterAtStation_m(back ? length - reach : reach);
        const T to = host.diameterAtStation_m(downstreamStation);
        fittings.push_back({{branch.role, branch.pipeId, {upstream, centre, downstream}, from,
                             {from, std::midpoint(from, to), to},
                             branch.exterior || host.exterior}, layoutPipe});
        return true;
    }

    void appendGasFittings(const EngineLayout<T>& layout, std::vector<PipeFitting>& fittings) const {
        const auto connected = [&](std::size_t a, std::size_t b) {
            if (a == b) {
                return true;
            }
            return std::ranges::any_of(connections, [&](const auto& link) {
                const auto* from = &link.getFirstComponent();
                const auto* to = &link.getSecondComponent();
                return (from == &pipeComponents[a] && to == &pipeComponents[b])
                    || (from == &pipeComponents[b] && to == &pipeComponents[a]);
            });
        };
        for (std::size_t i = 0; i < layout.pipes.size(); ++i) {
            const auto& a = layout.pipes[i];
            if (!isGasPipe(a.role) || !a.pipeId) {
                continue;
            }
            for (std::size_t j = i + 1; j < layout.pipes.size(); ++j) {
                const auto& b = layout.pipes[j];
                if (!isGasPipe(b.role) || !b.pipeId || !connected(*a.pipeId, *b.pipeId)) {
                    continue;
                }
                const auto bMaterial = b.exterior || !a.exterior ? j : i;
                const bool front = appendContactFitting(b, false, a, fittings, bMaterial);
                const bool back = !b.outlet && appendContactFitting(b, true, a, fittings, bMaterial);
                if (!front && !back) {
                    const auto aMaterial = a.exterior || !b.exterior ? i : j;
                    appendContactFitting(a, false, b, fittings, aMaterial);
                    if (!a.outlet) {
                        appendContactFitting(a, true, b, fittings, aMaterial);
                    }
                }
            }
        }
    }

    static void appendLiquidFittings(const EngineLayout<T>& layout, const hydraulic_network::Topology<T>& network,
                                     std::vector<PipeFitting>& fittings) {
        struct Leg {
            LayoutPoint<T> joint, away;
            T station, awayStation, diameter;
            PipeRole role;
            bool exterior;
            std::size_t pipe;
        };
        for (const auto node : network.pipeJunctions) {
            std::vector<Leg> legs;
            for (const auto& span : network.segments) {
                const auto& pipe = layout.pipes[span.pipe];
                for (const bool forward : {true, false}) {
                    if ((forward ? span.from : span.to) != node) {
                        continue;
                    }
                    const T d = forward ? span.bores.front().fromDiameter_m : span.bores.back().toDiameter_m;
                    const T station = forward ? span.from_m : span.to_m;
                    const T length = std::min(T(1.8) * d, (span.to_m - span.from_m) / T(2));
                    const T away = station + (forward ? length : -length);
                    legs.push_back({pipe.pointAt_m(station), pipe.pointAt_m(away), station, away,
                                    pipe.diameterAtStation_m(away), pipe.role, pipe.exterior, span.pipe});
                }
            }
            if (legs.size() < 2) {
                continue;
            }
            // A tee uses the centreline of its through pipe, even when a branch was snapped onto its wall.
            const auto host = std::ranges::find_if(legs, [&](const Leg& leg) {
                return std::ranges::count(legs, leg.pipe, &Leg::pipe) > 1;
            });
            const auto& hub = host == legs.end() ? legs.front() : *host;
            for (const auto& leg : legs) {
                if (&leg == &hub || leg.pipe == hub.pipe) {
                    continue;
                }
                fittings.push_back({{leg.role, std::nullopt, {leg.away, hub.joint, hub.away}, leg.diameter,
                                     {leg.diameter, std::midpoint(leg.diameter, hub.diameter), hub.diameter},
                                     leg.exterior || hub.exterior},
                                    leg.exterior || !hub.exterior ? leg.pipe : hub.pipe,
                                    typename PipeFitting::LiquidFlow{leg.pipe, leg.awayStation, leg.station}});
            }
        }
    }

    void fitGovernor() {
        auto& mount = layoutParts.governor;
        mount.reset();
        auto* prop = driveshaft ? driveshaft->getPropeller() : nullptr;
        if (!prop || !prop->hasVariablePitch()) return;
        auto& g = mount.emplace();
        const T x = prop->getHubPosition_m();
        const T r = g.radius_m = std::clamp(prop->getParameters().diameter_m * T(.021), T(.018), T(.055));
        g.hub_m = {x, 0, 0};
        g.drive_m = {x - T(3.2)*r, 0, 0};
        for (std::size_t i = 0; i < layoutParts.shafts.size(); ++i) {
            const auto& shaft = layoutParts.shafts[i];
            if (shaft.role != ShaftRole::propeller && shaft.role != ShaftRole::crankshaft) continue;
            g.shaft = i;
            g.drive_m[0] = std::lerp(shaft.from_m[0], shaft.to_m[0], T(.45));
            if (shaft.role == ShaftRole::propeller) break;
        }
        // Keep the entire stationary housing aft of the rotating backplate and blade shoulders.
        // The drive still picks up on the shaft; oil enters the ram through the hollow spindle.
        const auto& blades = prop->getParameters();
        const auto hub = blades.hubGeometry();
        const T tip = blades.diameter_m / T(2);
        const T clearance = tip * std::max(T(hub.rear) + T(.012), T(.09) * blades.chordScale);
        const T mountX = std::min(g.drive_m[0], x - clearance - r);
        g.centre_m = {mountX, -std::max(T(2.8)*r, T(.126)*tip), T(2.6)*r};
        // Tee into the foremost live pressure feed, never a scavenge return.
        const auto& ports = oilNetwork.topology.enginePorts;
        for (std::size_t i = 0; i < ports.size(); ++i) {
            if (!ports[i].feed) continue;
            const auto& path = layoutParts.pipes[ports[i].pipe].path_m;
            const auto& point = ports[i].end ? path.back() : path.front();
            if (!g.oilPort || point[0] > g.oilFeed_m[0]) {
                g.oilPort = i;
                g.oilFeed_m = point;
            }
        }
        // A premix engine has no sump; a variable replacement hub carries its own oil.
        prop->setGovernorSupply(lubrication ? std::optional<T>{T(0)} : std::nullopt);
        oilNetwork.nextUpdate_s = simulatedTime_s;
    }

    void stepLiquidNetworksUnlocked() {
        const auto solve = [&](HydraulicLayout& network, T flow_m3_s, hydraulic_network::Parameters<T> p) {
            const bool pumping = flow_m3_s > T(0);
            if (simulatedTime_s < network.nextUpdate_s && pumping == network.pumping) {
                return false;
            }
            p.referenceFlow_m3_s = flow_m3_s;
            if (pumping) {
                p.pumpResistance_Pa_s_m3 = std::max(p.pumpResistance_Pa_s_m3, p.pumpPressureRise_Pa / flow_m3_s);
            } else {
                p.pumpPressureRise_Pa = T(0);
            }
            network.solution = hydraulic_network::solve(network.topology, p);
            network.nextUpdate_s = simulatedTime_s + 0.002;
            network.pumping = pumping;
            return true;
        };
        if (lubrication && oilNetwork.topology.nodeCount != 0) {
            hydraulic_network::Parameters<T> p;
            p.viscosity_Pas = lubrication->oilViscosity_Pas();
            p.density_kg_m3 = lubrication->oilDensity_kg_m3();
            p.pumpPressureRise_Pa = lubrication->reliefPressure_Pa();
            p.oilGalleryConductance_m3 = p.viscosity_Pas / lubrication->galleryResistance_Pa_s_m3();
            auto* governor = layoutParts.governor ? driveshaft->getPropeller() : nullptr;
            if (governor) {
                p.governorPort = layoutParts.governor->oilPort;
                const T delivery = governor->governorCapacity_m3_s();
                // Metering restriction sized for the rated flow at 100 kPa inlet head.
                if (delivery > T(1e-12)) p.governorResistance_Pa_s_m3 = T(100000) / delivery;
            }
            p.exchangerResistance_Pa_s_m3 = T(1e7) * p.viscosity_Pas / T(0.03);
            if (solve(oilNetwork, lubrication->mechanicalPumpFlow_m3_s() + lubrication->auxiliaryPumpFlow_m3_s(), p)) {
                const auto& result = oilNetwork.solution;
                if (governor) governor->setGovernorSupply(result.governorFlow_m3_s);
                lubrication->setNetworkSupply(typename LubricationSystem<T>::NetworkSupply{
                    result.enginePressure_Pa, result.engineFlow_m3_s, result.exchangerFlow_m3_s});
            }
        }
        if (coolant && coolantNetwork.topology.nodeCount != 0) {
            hydraulic_network::Parameters<T> p;
            p.viscosity_Pas = coolant->viscosity_Pas();
            p.density_kg_m3 = coolant->density_kg_m3();
            p.pumpPressureRise_Pa = T(120000);
            p.jacketResistancePerMetre_Pa_s_m4 = T(3e6);
            p.exchangerResistance_Pa_s_m3 = T(6e6);
            const T share = coolant->getRadiatorOpening();
            p.exchangerResistanceMultiplier = share > T(0) ? std::optional(T(1) / share) : std::nullopt;
            if (share < T(1)) {
                p.coolantBypassResistancePerMetre_Pa_s_m4 = T(6e6) / (T(1) - share);
            }
            if (solve(coolantNetwork, coolant->mechanicalPumpFlow_m3_s() + coolant->auxiliaryPumpFlow_m3_s(), p)) {
                coolant->setNetworkRadiatorFlow(coolantNetwork.solution.exchangerFlow_m3_s);
            }
        }
    }

    void configureFuelFeed(const EngineLayout<T>& layout) {
        const auto routes = fuelSupplyRoutes(layout);
        if (!routes) {
            injectionSystem->setFeedPlumbing(T(0), T(0), T(0), T(0));
            return;
        }
        const auto& p = injectionSystem->getParameters();
        const auto resistancePerMetre = [&](T diameter) {
            return hydraulic_network::circularPipeResistancePerMetre(
                diameter, T(0.00055), p.pumpMaxFlowRate_kg_s / p.fuelDensity_kg_m3, p.fuelDensity_kg_m3);
        };
        const auto resistance = [&](const PipeRoute<T>& route) {
            return route.length_m() * resistancePerMetre(route.diameter_m);
        };
        injectionSystem->setFeedPlumbing(
            resistance(routes->mechanical), routes->boost ? resistance(*routes->boost) : T(0),
            resistance(routes->delivery) + p.tankHoseLength_m * resistancePerMetre(routes->mechanical.diameter_m),
            p.tankToCrankLift_m + routes->delivery.path_m.back()[2]);
    }

    T starterTorqueUnlocked() const {
        return starterEngaged && crankshaft ? starter.torque_Nm(crankshaft->getSpeed_rad_s()) : T(0);
    }

    const std::vector<typename EngineSceneState<T>::GasLink>& gasTopologyUnlocked() const {
        if (gasLinkTopology.size() != connections.size()) {
            std::unordered_map<const PipeComponent<T>*, std::size_t> pipes;
            pipes.reserve(pipeComponents.size());
            for (std::size_t i = 0; i < pipeComponents.size(); ++i) pipes.emplace(&pipeComponents[i], i);
            std::unordered_map<const GasConnection<T>*, std::size_t> valves;
            valves.reserve(layoutValveSources.size());
            for (std::size_t i = 0; i < layoutValveSources.size(); ++i) {
                valves.try_emplace(valveConnections[layoutValveSources[i]]->getGasConnection(), i);
            }
            std::vector<typename EngineSceneState<T>::GasLink> links;
            links.reserve(connections.size());
            for (const auto& connection : connections) {
                const auto valve = valves.find(&connection);
                links.push_back({pipes.at(&connection.getFirstComponent()), pipes.at(&connection.getSecondComponent()), 0,
                                 valve == valves.end() ? std::nullopt : std::optional{valve->second}});
            }
            gasLinkTopology.swap(links);
        }
        return gasLinkTopology;
    }

    std::shared_ptr<const EngineLayout<T>> layoutUnlocked() const {
        if (!layoutCache) {
            auto layout = std::make_shared<EngineLayout<T>>(layoutParts);
            if (engineBlock) {
                layout->shell = engineBlock->getShell();
            }
            if (coolant) {
                const auto& radiators = coolant->getRadiators();
                layout->vessels.insert(layout->vessels.end(), radiators.begin(), radiators.end());
            }
            if (electrics) {
                layout->electricDevices = electrics->getDevices();
                layout->wires = electrics->getWires();
            }
            for (const auto& link : crankshaftConnections) {
                const auto& cylinder = link->getCylinder();
                CylinderLayout<T> placed;
                for (std::size_t id = 0; id < pipeComponents.size(); ++id) {
                    if (&pipeComponents[id] == &cylinder.getCombustionChamber()) {
                        placed.chamberPipe = id;
                    }
                }
                const T area_m2 = cylinder.getPistonArea_m2();
                placed.axialPosition_m = link->getAxialPosition_m();
                placed.bankAngle_rad = link->getBankAngle_rad();
                placed.bore_m = std::sqrt(T(4) * area_m2 / std::numbers::pi_v<T>);
                placed.stroke_m = cylinder.getCylinderHeight_m();
                placed.rodLength_m = link->getNormalizedConnetingRodLength() * placed.stroke_m;
                placed.crankOffset_rad = link->getCrankShaftAngleOffset_rad();
                placed.clearanceHeight_m = cylinder.getChamberVolume_m3(T(0)) / area_m2;
                placed.number = cylinder.getNumber();
                layout->cylinders.push_back(placed);
            }
            const auto pipeIdOf = [&](const PipeComponent<T>* pipe) -> std::optional<std::size_t> {
                for (std::size_t id = 0; id < pipeComponents.size(); ++id) {
                    if (&pipeComponents[id] == pipe) {
                        return id;
                    }
                }
                return std::nullopt;
            };
            layoutValveSources.clear();
            gasLinkTopology.clear();
            for (std::size_t source = 0; source < valveConnections.size(); ++source) {
                const auto& valve = valveConnections[source];
                const auto* connection = valve->getGasConnection();
                if (!connection) {
                    continue;
                }
                const auto first = pipeIdOf(&connection->getFirstComponent());
                const auto second = pipeIdOf(&connection->getSecondComponent());
                for (std::size_t c = 0; c < layout->cylinders.size(); ++c) {
                    const auto chamber = layout->cylinders[c].chamberPipe;
                    if (first != chamber && second != chamber) {
                        continue;
                    }
                    const auto other = first == chamber ? second : first;
                    ValveLayout<T> placed;
                    placed.cylinder = c;
                    placed.exhaust = std::any_of(layout->pipes.begin(), layout->pipes.end(), [&](const auto& route) {
                        return route.role == PipeRole::exhaust && route.pipeId && route.pipeId == other;
                    });
                    placed.diameter_m = valve->getValveDiameter_m();
                    placed.maxLift_m = valve->getMaxLift_m();
                    placed.opening_rad = valve->getOpeningAngle_rad();
                    placed.duration_rad = valve->getOpenDuration_rad();
                    placed.crankOffset_rad = valve->getCrankshaftAngleOffset_rad();
                    placed.camToCrankRatio = valve->getCamToCrankRatio();
                    layout->valves.push_back(placed);
                    layoutValveSources.push_back(source);
                    break;
                }
            }
            layoutCache = std::move(layout);
        }
        return layoutCache;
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
        const auto flowBefore = pressureRecording ? recordedFlow() : OutletFlow{};
        const T pressureBefore = pressureRecording ? meanRecordedPressure() : T(0);
        if (crankshaft && crankshaftExternalTorque_Nm != T(0)) {
            crankshaft->applyTorque_Nm(crankshaftExternalTorque_Nm);
        }
        if (const T starterTorque_Nm = starterTorqueUnlocked(); starterTorque_Nm != T(0)) {
            crankshaft->applyTorque_Nm(starterTorque_Nm);
        }
        if (crankingDrive && crankshaft) {
            // The torque that brings the crank (and what it drives) to the target speed within this step.
            const T inertia_kgm2 = crankshaft->getEffectiveMomentOfInertia_kgm2()
                                   + (transmission ? transmission->getMomentOfInertia_kgm2() : T(0));
            const T needed_Nm = timeStep_s > T(0)
                ? (crankingDrive->targetSpeed_rad_s - crankshaft->getSpeed_rad_s()) * inertia_kgm2 / timeStep_s : T(0);
            crankingDrive->torque_Nm = std::clamp(needed_Nm, T(0), crankingDrive->maxTorque_Nm);
            if (crankingDrive->torque_Nm > T(0)) {
                crankshaft->applyTorque_Nm(crankingDrive->torque_Nm);
            }
        }
        if (electrics && crankshaft) {
            stepElectricsUnlocked(timeStep_s);
        }
        if (inertiaStarter && crankshaft) {
            stepInertiaStarterUnlocked(timeStep_s);
        }
        if (supercharger && crankshaft) {
            stepSuperchargerUnlocked(timeStep_s);
        }
        if (driveshaft && driveshaftExternalTorque_Nm != T(0)) {
            driveshaft->applyTorque_Nm(driveshaftExternalTorque_Nm);
        }
        exchangeGasUnlocked(timeStep_s);
        // The carburettor meters fuel for the air that just flowed through the throttle.
        if (injectionSystem) {
            const T mechanical = crankshaft
                ? engine_components::Pump::speedFraction(crankshaft->getSpeed_rad_s(), engineFuelPumpRatedSpeed_rad_s) : T(0);
            const T boost = electrics ? electrics->pumpSpeed(ElectricDeviceRole::fuelPump).value_or(T(0)) : T(0);
            injectionSystem->setFuelPumpDelivery(mechanical, boost);
            injectionSystem->update(timeStep_s);
        }
        evolveThermodynamicsUnlocked(timeStep_s);
        stepLiquidNetworksUnlocked();
        for (auto& component : mechanicalComponents) {
            component->calculateForces();
        }
        for (auto& component : mechanicalComponents) {
            component->updateConfiguration(timeStep_s);
        }
        simulatedTime_s += double(timeStep_s);
        if (pressureRecording) {
            recordPressureSamples(pressureBefore, meanRecordedPressure(), timeStep_s, flowBefore);
        }
    }

    T meanRecordedPressure() const {
        T sum = T(0);
        for (const auto pipeId : pressureRecording->pipeIds) {
            sum += pipeComponents[pipeId].getPressure_kPa();
        }
        return sum / T(pressureRecording->pipeIds.size());
    }

    struct OutletFlow { T total{}, first{}; };
    OutletFlow recordedFlow() const {
        OutletFlow result;
        for (auto id : pressureRecording->outlets) {
            const T value = connections[id].getMassFlowRate_kg_s();
            if (id == pressureRecording->outlets.front()) result.first = value;
            result.total += value;
        }
        return result;
    }

    // Emits the samples falling into the step that just ended at simulatedTime_s.
    void recordPressureSamples(T pressureBefore, T pressureAfter, T timeStep_s, OutletFlow flowBefore = {}) {
        const auto flowAfter = recordedFlow();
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
                if (!recording.outlets.empty()) {
                    recording.flow.push_back(float(flowBefore.total + (flowAfter.total - flowBefore.total) * fraction));
                    if (recording.outlets.size() == 2) {
                        recording.firstBank.push_back(float(flowBefore.first + (flowAfter.first - flowBefore.first) * fraction));
                    }
                }
            } else {
                ++recording.droppedSamples;
            }
            ++recording.nextSampleIndex;
        }
    }

    ElectricalSystem<T>& requireElectrics() {
        if (!electrics) {
            throw std::logic_error("The engine has no electrical system");
        }
        return *electrics;
    }

    const ElectricalSystem<T>& requireElectrics() const {
        if (!electrics) {
            throw std::logic_error("The engine has no electrical system");
        }
        return *electrics;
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
    HydraulicLayout oilNetwork, coolantNetwork;
    std::shared_ptr<const std::vector<PipeFitting>> pipeFittings;
    std::shared_ptr<const std::vector<PipeRoute<T>>> oilGallery;
    std::shared_ptr<const std::vector<typename EngineSceneState<T>::RadiatorValve>> radiatorValves;

    T crankshaftExternalTorque_Nm = T(0);
    T driveshaftExternalTorque_Nm = T(0);
    StarterMotorParameters<T> starter;
    bool starterEngaged = false;
    std::optional<InertiaStarter<T>> inertiaStarter;
    std::optional<Supercharger<T>> supercharger;
    struct CrankingDrive {
        T targetSpeed_rad_s;
        T maxTorque_Nm;
        T torque_Nm;
    };
    std::optional<CrankingDrive> crankingDrive;
    std::array<std::size_t, 2> superchargerStages{};
    std::optional<ElectricalSystem<T>> electrics;
    EngineLayout<T> layoutParts;               // without the cylinders, which come from crankshaftConnections
    mutable std::shared_ptr<const EngineLayout<T>> layoutCache;
    mutable std::vector<std::size_t> layoutValveSources;   // per layout valve, its index in valveConnections
    mutable std::vector<typename EngineSceneState<T>::GasLink> gasLinkTopology;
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
    EngineBlockParameters<T> block{T(4), {T(0.02), T(0.03), T(0.03)}};
    // 12 V: a small 2 Ah battery and a ground power socket for the starter's winding motor; no generator.
    std::optional<ElectricalParameters<T>> electrical = ElectricalParameters<T>{
        .nominalVoltage_V = T(12), .batteryCells = 6, .batteryCapacity_Ah = T(2), .batteryInternalResistance_Ohm = T(0.05),
        .groundPowerVoltage_V = T(13.8), .groundPowerResistance_Ohm = T(0.05), .instrumentsLoad_W = T(2)};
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
                                         .bladeType = BladeType::wooden, .variablePitch = false, .material = BladeMaterial::wood};
    p.transmissionGearRatio = T(1);
    p.driveshaftInertia_kgm2 = T(0.0046);          // output shaft and hub only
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
    The single's 3D layout around its upright cylinder: the head exhaust valve feeding the expansion chamber that
    curls aft along the left side, the reed intake and the slide carburettor on the right, the transfer duct up
    the barrel, the head camshaft, the output shaft (through the reduction gear when it is geared) and the inertia
    starter's flywheel behind the crankcase.
*/
template<class T>
EngineLayout<T> twoStrokeEngineLayout(const std::vector<CylinderLayout<T>>& cylinders,
                                      const TwoStrokeEngineParameters<T>& p) {
    using P = LayoutPoint<T>;
    EngineLayout<T> layout;
    layout.plumeSize = T(.3);
    layout.exhaustFlowScale = T(12);
    const auto& c = cylinders.at(0);
    const T head = c.headDistance_m();
    const T bore = c.bore_m;
    // Expansion chamber: header, diffuser cone, belly, baffle cone and stinger (diameters at every point).
    layout.pipes.push_back({PipeRole::exhaust, TwoStrokePipe::exhaust,
                            {P{T(0), T(-0.008), head + T(0.006)}, P{T(0), -(T(0.5) * bore + T(0.004)), head - T(0.01)},
                             P{T(0), T(-0.062), T(0.062)}, P{T(-0.022), T(-0.078), T(0.030)},
                             P{T(-0.045), T(-0.082), T(0)}, P{T(-0.13), T(-0.085), T(-0.025)},
                             P{T(-0.21), T(-0.085), T(-0.030)}, P{T(-0.27), T(-0.085), T(-0.034)},
                             P{T(-0.31), T(-0.085), T(-0.036)}},
                            T(0.022),
                            {T(0.016), T(0.022), T(0.024), T(0.026), T(0.028), T(0.068), T(0.068), T(0.024), T(0.014)},
                            true, true});
    layout.pipes.push_back({PipeRole::intake, TwoStrokePipe::intake,
                            {P{T(0), T(0.09), T(-0.005)}, P{T(0), T(0.045), T(-0.005)}}, T(0.024), {}, true});
    if (p.carburettor) {
        layout.pipes.push_back({PipeRole::airInlet, TwoStrokePipe::airInlet,
                                {P{T(0), T(0.125), T(-0.005)}, P{T(0), T(0.09), T(-0.005)}}, T(0.03), {}, true});
        layout.vessels.push_back({VesselRole::carburettor, P{T(0), T(0.09), T(-0.005)},
                                  P{T(0.015), T(0.015), T(0.02)}});
        layout.vessels.push_back({VesselRole::fuelPump, P{T(-0.045), T(0.073), T(-0.041)},
                                  P{T(0.012), T(0.008), T(0.008)}});
    }
    // The transfer duct leaves the crankcase and enters the cylinder at the top edge of the transfer ports.
    const T portTop = c.stroke_m * (T(0.5) + c.rodLength_m / c.stroke_m - p.transferPortEdgeDrop) + c.crownHeight_m();
    const T duct = T(0.5) * bore + T(0.006);
    layout.pipes.push_back({PipeRole::transfer, TwoStrokePipe::crankcase,
                            {P{T(0.6) * duct, T(0), T(0.01)}, P{duct, T(0), T(0.03)}, P{duct, T(0), portTop - T(0.004)},
                             P{T(0.5) * bore, T(0), portTop}},
                            T(0.009)});
    layout.shafts.push_back({ShaftRole::camshaft, P{T(-0.02), T(0), head + T(0.008)}, P{T(0.02), T(0), head + T(0.008)},
                             T(0.004), T(1)});
    const T crankEnd = T(0.035);
    layout.shafts.push_back({ShaftRole::crankshaft, P{-crankEnd, T(0), T(0)}, P{crankEnd, T(0), T(0)}, T(0.008)});
    layout.bearings = mainBearingLayout(crankThrowStations(cylinders), T(0.026), T(0.011), T(0.01));
    const T shaftEnd = p.propeller ? p.propellerHubX_m - T(0.02) : T(0.10);
    if (std::abs(p.transmissionGearRatio - T(1)) > T(1e-6) && p.transmissionGearRatio > T(1)) {
        const T ring = T(0.02);
        layout.reductionGear = ReductionGearLayout<T>{T(0.055), ring / (p.transmissionGearRatio - T(1)), ring, T(0.01)};
        layout.shafts.push_back({ShaftRole::crankshaft, P{crankEnd, T(0), T(0)}, P{T(0.055), T(0), T(0)}, T(0.006)});
        layout.shafts.push_back({ShaftRole::propeller, P{T(0.055), T(0), T(0)}, P{shaftEnd, T(0), T(0)}, T(0.008)});
    } else {
        layout.shafts.push_back({ShaftRole::propeller, P{crankEnd, T(0), T(0)}, P{shaftEnd, T(0), T(0)}, T(0.008)});
    }
    layout.bearings.push_back({P{T(0.07), T(0), T(0)}, T(0.012), T(0.01)});
    if (p.inertiaStarter) {
        const T width = T(0.01);
        layout.starter = StarterLayout<T>{P{T(-0.043), T(0), T(0)},
                                          steelDiscRadius_m(p.inertiaStarter->flywheelInertia_kgm2, width), width,
                                          P{-crankEnd, T(0), T(0)}};
    }

    /*
        The shell: the round crankcase with its mounting feet, the finned barrel (its fins reach well beyond the
        bore, so the transfer duct runs inside them) and the head, the spark plug, the drive nose round the
        output shaft and bearing with the propeller driver, the ignition module and the starter housing.
    */
    using S = ShellPart<T>;
    const T caseRadius = c.crankRadius_m() + T(0.035);
    layout.shell.push_back(S::cylinder(P{-crankEnd - T(0.002), T(0), T(0)}, P{crankEnd + T(0.002), T(0), T(0)},
                                       caseRadius, caseRadius));
    layout.shell.push_back(S::box(P{T(0), T(0), T(0.03)}, P{T(0.035), T(0.04), T(0.03)}));
    layout.shell.push_back(S::box(P{T(0), T(0), -caseRadius}, P{T(0.03), T(0.06), T(0.006)}, ShellFinish::dark));
    layout.shell.push_back(S::cylinder(P{T(0), T(0), T(0.04)}, P{T(0), T(0), head}, T(0.05), T(0.05),
                                       ShellFinish::fins));
    layout.shell.push_back(S::cylinder(P{T(0), T(0), head}, P{T(0), T(0), head + T(0.019)}, T(0.042), T(0.036),
                                       ShellFinish::steel));
    layout.shell.push_back(S::cylinder(P{T(0), T(0), head + T(0.019)}, P{T(0), T(0), head + T(0.036)}, T(0.007),
                                       T(0.007), ShellFinish::steel));
    layout.shell.push_back(S::cylinder(P{T(0), T(0), head + T(0.034)}, P{T(0), T(0), head + T(0.054)}, T(0.010),
                                       T(0.009), ShellFinish::dark));
    layout.shell.push_back(S::cylinder(P{crankEnd, T(0), T(0)}, P{T(0.08), T(0), T(0)}, T(0.026), T(0.017)));
    layout.shell.push_back(S::cylinder(P{T(0.08), T(0), T(0)}, P{shaftEnd, T(0), T(0)}, T(0.011), T(0.011),
                                       ShellFinish::steel));
    layout.shell.push_back(S::cylinder(P{shaftEnd - T(0.01), T(0), T(0)}, P{shaftEnd, T(0), T(0)}, T(0.022), T(0.022),
                                       ShellFinish::steel));
    layout.shell.push_back(S::box(P{T(-0.045), T(0.045), T(0.045)}, P{T(0.01), T(0.015), T(0.02)}, ShellFinish::dark));
    addStarterHousing(layout);
    // Electrics on the stand behind the carburettor side: battery, ground socket, junction and tacho sender.
    if (p.electrical) {
        using R = ElectricDeviceRole;
        const auto bus = addElectricDevice(layout, R::bus, P{T(-0.075), T(0.06), T(-0.03)}, P{T(0.01), T(0.008), T(0.01)});
        const auto battery = addElectricDevice(layout, R::battery, P{T(-0.06), T(0.09), T(-0.05)},
                                               P{T(0.03), T(0.015), T(0.015)});
        const auto socket = addElectricDevice(layout, R::groundPower, P{T(-0.06), T(0.111), T(-0.05)},
                                              P{T(0.006), T(0.006), T(0.006)});
        const auto instruments = addElectricDevice(layout, R::instruments, P{T(-0.075), T(0.06), T(0.02)},
                                                   P{T(0.008), T(0.008), T(0.008)});
        addWirePair(layout, battery, bus, T(2.5));
        addWirePair(layout, socket, bus, T(2.5));
        addWirePair(layout, instruments, bus, T(0.5));
        if (p.inertiaStarter) {
            const auto motor = addElectricDevice(layout, R::starterMotor, P{T(-0.07), T(0), T(0)},
                                                 P{T(0.012), T(0.014), T(0.014)});
            addWirePair(layout, motor, bus, T(1.5));
        }
    }
    // Effective density of the two-stroke's die-cast aluminium case and finned cylinder over the shell's space: with the fittings, the dry mass.
    layout.castingDensity_kg_m3 = T(1700);
    return layout;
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
    if (p.electrical) {
        engine.addElectricalSystem(*p.electrical);
    }
    engine.setLayout(twoStrokeEngineLayout(engine.getEngineLayout()->cylinders, p));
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
    // The supercharger's first stage eye behind the carburettor's throttle and the passage between its stages.
    inline constexpr std::size_t blowerEye = airInlet + 1;
    inline constexpr std::size_t interstage = airInlet + 2;
}

// Gas connection indices of the engine built by createV12AircraftEngine.
namespace V12Connection {
    inline constexpr std::size_t tailpipeBankA = 0;
    inline constexpr std::size_t tailpipeBankB = 1;
    constexpr std::size_t intakeValve(std::size_t cylinderIndex) { return 2 + 2 * cylinderIndex; }
    constexpr std::size_t exhaustValve(std::size_t cylinderIndex) { return 3 + 2 * cylinderIndex; }
    // Twin-choke updraught carburettor venturi and throttle: air inlet -> supercharger eye
    inline constexpr std::size_t throttle = intakeValve(V12Pipe::cylinderCount);
    // The supercharger's stages: eye -> interstage -> intake manifold, plain passages while it is disengaged.
    inline constexpr std::size_t firstStage = throttle + 1;
    inline constexpr std::size_t secondStage = throttle + 2;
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
    /*
        Two-speed two-stage supercharger (Merlin 61): 11.5 in and 10.1 in impellers geared 6.39 (MS) or 8.03 (FS)
        to the crankshaft, about 2.7 times atmospheric pressure at full throttle and 3000 rpm in MS. The
        eye and interstage passages are its volumes; each stage passage is plain while the drive is released.
    */
    SuperchargerParameters<T> supercharger{};
    T blowerEyeVolume_m3 = T(0.006);
    T interstageVolume_m3 = T(0.005);
    T superchargerPassageArea_m2 = T(0.02);
    T superchargerPassageDischargeCoefficient = T(0.9);
    // Fuel tanks, pump and the twin-choke carburettor, scaled from the V8 by the swept volume: the jet to
    // venturi ratio matches, so the full-rich air-fuel ratio is about 11.5 as well.
    InjectionSystemParameters<T> carburettor{
        .tankCapacity_kg = T(300), .initialTankFuel_kg = T(280), .pumpMaxFlowRate_kg_s = T(0.15),
        .floatBowlCapacity_kg = T(0.6), .throttleBoreDiameter_m = T(0.11),
        .idleThrottleOpening = T(0.02), .venturiDiameter_m = T(0.082),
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
        .pumpDisplacement_m3_per_rad = T(2.2e-5),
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
    T hubShaftInertia_kgm2 = T(3);  // output shaft and hub only; blades are integrated separately
    T propellerBearingFriction_Nms = T(0);        // the oil system models the propeller thrust bearing
    // Merlin 61 installation: four blades designed for about 30 degrees at 75% radius. The broad
    // chord and actuator response are fitted to the stand load, not measured Rotol data.
    PropellerParameters<T> propeller{.diameter_m = T(3.3), .bladeCount = 4,
        .pitchToDiameter = T(1.36), .chordScale = T(1.35),
        .pitchControl = {.actuatorRate_rad_s = T(35) * degree, .governorGain = T(0.035)},
        .material = BladeMaterial::composite};
    T propellerHubX_m = T(0.85);
    PropellerPitchMode propellerPitchMode = PropellerPitchMode::constantSpeed;
    T propellerGovernorEngineRPM = T(2850);
    T reductionGearRatio = T(1) / T(0.42);        // crankshaft speed / propeller speed
    T initialSpeed_rad_s = T(0);
    T pistonMass_kg = T(1.0);
    EngineBlockParameters<T> block{T(650), {T(80), T(160), T(140)}};
    // 24 V: a 12-cell 25 Ah battery, a 28 V ground power socket and a 60 A generator on the wheelcase.
    std::optional<ElectricalParameters<T>> electrical = ElectricalParameters<T>{};
};

/*
    The V12's 3D layout: two banks of six under overhead camshafts, an ejector stub per cylinder, the intake
    manifold in the vee fed by the supercharger's two delivery pipes behind the block and the updraught
    carburettor's air trunk under it, the epicyclic reduction gear in the nose, the dry-sump oil circuit
    (pump, cooler, tank, gallery and bearing feeds), the pressurised glycol loop to the header tank and the
    belly radiator, and the inertia starter under the supercharger.
*/
template<class T>
EngineLayout<T> v12EngineLayout(const std::vector<CylinderLayout<T>>& cylinders, const V12AircraftEngineParameters<T>& p) {
    using P = LayoutPoint<T>;
    EngineLayout<T> layout;
    layout.plumeSize = T(.45);
    layout.exhaustFlowScale = T(.21);
    layout.separateEjectors = true;
    const T head = cylinders.at(0).headDistance_m();
    const T bore = cylinders.at(0).bore_m;
    const auto throws = crankThrowStations(cylinders);
    const T rear = throws.front(), front = throws.back();
    const auto at = [](const CylinderLayout<T>& c, T along, T out, T x) { return c.point(along, out, x - c.axialPosition_m); };
    const auto sideOf = [](const CylinderLayout<T>& c) { return c.bankAngle_rad < T(0) ? T(-1) : T(1); };

    // Crankshaft, main bearings, reduction gear and propeller shaft.
    const T gearX = T(0.62);
    const T timingGearWidth = T(0.022);
    const T pitch = throws.size() > 1 ? (front - rear) / T(throws.size() - 1) : bore;
    if (p.oilSystem.mainBearings) {
        layout.bearings = mainBearingLayout(throws, T(0.5) * pitch, p.oilSystem.mainBearings->radius_m,
                                            p.oilSystem.mainBearings->length_m);
    }
    // Far enough aft to carry the timing train behind the rear main bearing.
    const T crankRear = std::min(rear - T(0.11), timingTrainTail_m(cylinders, layout.bearings, timingGearWidth));
    layout.shafts.push_back({ShaftRole::crankshaft, P{crankRear, T(0), T(0)}, P{gearX, T(0), T(0)}, T(0.04)});
    const T ring = T(0.16);
    layout.reductionGear = ReductionGearLayout<T>{gearX, ring / (p.reductionGearRatio - T(1)), ring, T(0.06)};
    layout.shafts.push_back({ShaftRole::propeller, P{gearX, T(0), T(0)}, P{p.propellerHubX_m, T(0), T(0)}, T(0.05)});
    const T propellerBearingX = T(0.76);
    if (p.oilSystem.propellerBearing) {
        layout.bearings.push_back({P{propellerBearingX, T(0), T(0)}, T(0.5) * p.oilSystem.propellerBearing->pitchDiameter_m,
                                   T(0.05)});
    }
    addBankCamshafts(layout, cylinders, head + T(0.10), T(0.08), T(0.015), T(0.5));
    addTimingGears(layout, cylinders, timingGearWidth);

    // Exhaust: a short ejector stub from every exhaust port, blowing aft into the slipstream.
    for (std::size_t i = 0; i < cylinders.size(); ++i) {
        const auto& c = cylinders[i];
        layout.pipes.push_back({PipeRole::exhaust, V12Pipe::exhaust(i),
                                {c.point(head - T(0.005), T(0.5) * bore + T(0.005)), c.point(head + T(0.02), T(0.10)),
                                 c.point(head, T(0.20), T(-0.06))},
                                T(0.055), {T(0.05), T(0.052), T(0.062)}, true, true});
    }
    // Intake: the manifold in the vee, a runner to every intake port, fed by the supercharger's deliveries.
    layout.pipes.push_back({PipeRole::intake, V12Pipe::intake, {P{T(-0.55), T(0), T(0.30)}, P{T(0.45), T(0), T(0.30)}},
                            T(0.09)});
    for (std::size_t i = 0; i < cylinders.size(); ++i) {
        const auto& c = cylinders[i];
        const T s = sideOf(c);
        layout.pipes.push_back({PipeRole::intake, V12Pipe::intake,
                                {P{c.axialPosition_m, T(0), T(0.30)}, P{c.axialPosition_m, T(0.05) * s, T(0.30)},
                                 c.point(head + T(0.02), -(T(0.5) * bore + T(0.006)))},
                                T(0.04), {}, true});
    }
    /*
        The two-stage supercharger behind the wheelcase on the crankshaft's axis: the carburettor's throat turns
        up into the first stage's eye at the back, the interstage duct crosses over the top from the first
        stage's volute to the second's eye, and the second's volute delivers up both sides to the manifold.
    */
    const auto& blower = p.supercharger;
    const T blowerZ = T(-0.02);
    const T impellerWidth = T(0.05);
    layout.supercharger = SuperchargerLayout<T>{{P{T(-0.82), T(0), blowerZ}, P{T(-0.715), T(0), blowerZ}},
                                                {blower.tipRadius_m[0], blower.tipRadius_m[1]}, impellerWidth,
                                                blower.bladeCount};
    layout.pipes.push_back({PipeRole::intake, V12Pipe::blowerEye,
                            {P{T(-0.80), T(0), T(-0.22)}, P{T(-0.93), T(0), T(-0.20)}, P{T(-0.93), T(0), blowerZ},
                             P{layout.supercharger->impellerCentre_m[0][0] - impellerWidth / T(2), T(0), blowerZ}},
                            T(0.10), {}, true});
    layout.pipes.push_back({PipeRole::intake, V12Pipe::interstage,
                            {P{T(-0.82), T(0), blowerZ + blower.tipRadius_m[0]}, P{T(-0.82), T(0), T(0.24)}, P{T(-0.715), T(0), T(0.24)},
                             P{T(-0.715), T(0), blowerZ + blower.tipRadius_m[1]}},
                            T(0.08), {T(0.05), T(0.08), T(0.08), T(0.05)}, true});
    // Narrow the necks where they enter the casing so the pipes stay between the two end plates.
    for (const T s : {T(-1), T(1)}) {
        layout.pipes.push_back({PipeRole::intake, V12Pipe::intake,
                                {P{T(-0.715), T(0.10) * s, T(0.08)}, P{T(-0.715), T(0.10) * s, T(0.25)},
                                 P{T(-0.62), T(0.10) * s, T(0.25)}, P{T(-0.55), T(0.05) * s, T(0.30)},
                                 P{T(-0.55), T(0), T(0.30)}},
                                T(0.09), {T(0.045), T(0.09), T(0.09), T(0.09), T(0.09)}, true});
    }
    layout.pipes.push_back({PipeRole::airInlet, V12Pipe::airInlet,
                            {P{T(0.30), T(0), T(-0.37)}, P{T(-0.72), T(0), T(-0.33)}, P{T(-0.80), T(0), T(-0.29)}},
                            T(0.12), {T(0.11), T(0.13), T(0.13)}, true});
    layout.vessels.push_back({VesselRole::carburettor, P{T(-0.80), T(0), T(-0.29)}, P{T(0.08), T(0.10), T(0.07)}});
    layout.vessels.push_back({VesselRole::fuelPump, P{T(-0.64), T(0.17), T(-0.43)},
                              P{T(0.032), T(0.025), T(0.026)}});

    // Glycol loop: pump -> block jackets -> heads -> header tank -> radiators -> pump. A radiator hangs on either
    // side under the banks in the slipstream, each with half the face area.
    const P pump{T(0.50), T(0), T(-0.20)};
    const P pumpInlet{pump[0], pump[1], pump[2] - T(0.04)};
    const P headerTank{T(0.60), T(0), T(0.36)};
    const P headerOutlet{headerTank[0], T(0), headerTank[2] - T(0.07)};
    const T radiatorHalfHeight = T(0.30);
    const P radiatorHalf{T(0.06), radiatorHalfWidth_m(p.coolantSystem.radiatorFaceArea_m2, 2, radiatorHalfHeight),
                         radiatorHalfHeight};
    const T radiatorX = T(-0.30), radiatorInner = T(0.30), radiatorZ = T(-0.45);
    const T radiatorY = radiatorInner + radiatorHalf[1];
    const T radiatorTop = radiatorZ + radiatorHalf[2], radiatorBottom = radiatorZ - radiatorHalf[2];
    layout.vessels.push_back({VesselRole::coolantPump, pump, P{T(0.04), T(0.04), T(0.04)}});
    layout.vessels.push_back({VesselRole::headerTank, headerTank, P{T(0.07), T(0.20), T(0.07)}});
    for (const T s : {T(-1), T(1)}) {
        layout.vessels.push_back({VesselRole::radiator, P{radiatorX, radiatorY * s, radiatorZ}, radiatorHalf});
    }
    for (std::size_t bank = 0; bank < 2; ++bank) {
        const auto& c = cylinders.at(bank * cylinders.size() / 2);
        const T s = sideOf(c);
        const T jacket = T(0.5) * bore + T(0.015);
        const P jacketInlet = at(c, T(0.16), jacket, rear - T(0.08));
        const T headReturnX = timingTrainX_m(cylinders, layout.bearings, timingGearWidth);
        const P jacketOutlet = at(c, head + T(0.05), T(-0.10), headReturnX);
        layout.pipes.push_back({PipeRole::coolant, std::nullopt,
                                {pump, P{T(0.48), T(0.12) * s, T(-0.10)}, at(c, T(0.16), jacket, front + T(0.08)),
                                 jacketInlet},
                                T(0.035)});
        layout.pipes.push_back({PipeRole::coolantJacket, std::nullopt,
                                {jacketInlet, at(c, head - T(0.04), jacket, jacketInlet[0]),
                                 at(c, head - T(0.04), T(-0.10), headReturnX), jacketOutlet}, T(0.035)});
        // The brass return pipe from the timing case along the outside of the head, up to the header tank.
        layout.pipes.push_back({PipeRole::coolant, std::nullopt,
                                {jacketOutlet,
                                 at(c, head + T(0.05), T(-0.10), front + T(0.14)),
                                 P{headerTank[0], T(0.10) * s, headerTank[2]}},
                                T(0.036), {}, true});
    }
    for (const T s : {T(-1), T(1)}) {
        layout.pipes.push_back({PipeRole::coolant, std::nullopt,
                                {P{T(0.55), T(0.18) * s, T(0.33)}, P{T(0.52), T(0.30) * s, T(0.05)},
                                 P{T(0.45), radiatorY * s, radiatorTop + T(0.05)},
                                 P{radiatorX, radiatorY * s, radiatorTop + T(0.05)}, P{radiatorX, radiatorY * s, radiatorTop}},
                                T(0.035)});
        layout.pipes.push_back({PipeRole::coolant, std::nullopt,
                                {P{radiatorX, radiatorY * s, radiatorBottom}, P{radiatorX, radiatorY * s, radiatorBottom - T(0.04)},
                                 P{T(0.48), T(0.26) * s, radiatorBottom - T(0.04)}, P{T(0.48), T(0.26) * s, T(-0.20)},
                                 pumpInlet},
                                T(0.035)});
    }
    layout.pipes.push_back({PipeRole::coolantBypass, std::nullopt,
                            {headerOutlet, P{T(0.60), T(0), T(-0.26)}, P{pumpInlet[0], T(0), T(-0.26)}, pumpInlet},
                            T(0.030)});

    // Dry-sump oil: tank -> pressure pump -> cooler -> gallery -> bearings, gears and camshafts; the scavenge
    // returns it from the sump to the tank.
    const P oilTank{T(0.35), T(0), T(-0.52)};
    const P oilPump{T(-0.45), T(0), T(-0.30)};
    const P oilCooler{T(0.05), T(0), T(-0.56)};
    layout.vessels.push_back({VesselRole::oilTank, oilTank, P{T(0.10), T(0.14), T(0.08)}});
    layout.vessels.push_back({VesselRole::oilPump, oilPump, P{T(0.03), T(0.03), T(0.03)}});
    layout.vessels.push_back({VesselRole::oilCooler, oilCooler, P{T(0.04), T(0.14), T(0.08)}});
    layout.pipes.push_back({PipeRole::oil, std::nullopt,
                            {P{T(0.30), T(-0.10), T(-0.44)}, P{T(-0.45), T(-0.10), T(-0.44)}, oilPump}, T(0.02)});
    layout.pipes.push_back({PipeRole::oil, std::nullopt,
                            {oilPump, P{T(-0.45), T(0.10), T(-0.44)}, P{T(0.05), T(0.10), T(-0.47)}}, T(0.018)});
    const T galleryY = T(-0.08), galleryZ = T(-0.14);
    layout.pipes.push_back({PipeRole::oil, std::nullopt,
                            {P{T(0.05), T(-0.16), T(-0.56)}, P{T(0.05), T(-0.16), T(-0.20)},
                             P{T(0.0), galleryY, galleryZ}},
                            T(0.018)});
    layout.pipes.push_back({PipeRole::oil, std::nullopt,
                            {P{crankRear, galleryY, galleryZ}, P{front + T(0.15), galleryY, galleryZ}}, T(0.02)});
    for (const auto& bearing : layout.bearings) {
        if (bearing.centre_m[0] < front + T(0.15)) {
            layout.pipes.push_back({PipeRole::oil, std::nullopt,
                                    {P{bearing.centre_m[0], galleryY, galleryZ},
                                     P{bearing.centre_m[0], T(0), -bearing.radius_m}},
                                    T(0.01)});
        }
    }
    layout.pipes.push_back({PipeRole::oil, std::nullopt,
                            {P{front + T(0.15), galleryY, galleryZ}, P{gearX - T(0.04), T(0), -ring - T(0.01)}}, T(0.01)});
    layout.pipes.push_back({PipeRole::oil, std::nullopt,
                            {P{front + T(0.15), galleryY, galleryZ}, P{propellerBearingX, T(0), T(-0.08)}}, T(0.01)});
    for (const auto& shaft : layout.shafts) {
        if (shaft.role == ShaftRole::camshaft) {
            const T s = shaft.from_m[1] < T(0) ? T(-1) : T(1);
            layout.pipes.push_back({PipeRole::oil, std::nullopt,
                                    {P{crankRear, galleryY, galleryZ}, P{crankRear - T(0.02), T(0.12) * s, T(0.10)},
                                     shaft.from_m},
                                    T(0.01)});
            layout.pipes.push_back({PipeRole::oil, std::nullopt,
                                    {shaft.to_m, P{front + T(0.08), T(0.10) * s, T(0)}, P{T(0.30), T(0.05) * s, T(-0.22)}},
                                    T(0.016), {}, false, false, {OilCasePort::drain, OilCasePort::drain}});
        }
    }
    layout.pipes.push_back({PipeRole::oil, std::nullopt, {P{T(0.30), T(0), T(-0.22)}, P{T(0.35), T(0), T(-0.44)}},
                            T(0.02), {}, false, false, {OilCasePort::drain, OilCasePort::drain}});

    if (p.inertiaStarter) {
        const T width = T(0.04);
        layout.starter = StarterLayout<T>{P{T(-0.60), T(0), T(-0.24)},
                                          steelDiscRadius_m(p.inertiaStarter->flywheelInertia_kgm2, width), width,
                                          P{crankRear, T(0), T(0)}};
    }

    /*
        The shell: the crankcase round the crank's sweep and the sump under it, each bank's cylinder block, head,
        twin-cam cover and its ridge on its cylinders' axes, the intake manifold in the vee, the reduction gear
        casing tapering into the nose, the wheelcase behind with the supercharger, the two magnetos and the
        starter housing, and the radiators' struts.
    */
    using S = ShellPart<T>;
    const T sweep = cylinders.at(0).crankRadius_m() + T(0.26) * bore + T(0.012);
    const T caseFront = front + T(0.15);
    layout.shell.push_back(S::box(P{T(0.5) * (crankRear + caseFront), T(0), T(-0.02)},
                                  P{T(0.5) * (caseFront - crankRear) + T(0.006), sweep + T(0.03), sweep + T(0.03)}));
    layout.shell.push_back(S::box(P{T(0), T(0), T(-0.20)}, P{T(0.46), T(0.13), T(0.05)}, ShellFinish::dark));
    addBankShell(layout.shell, cylinders, T(0.10), head, T(0.5) * bore + T(0.03), T(0.5) * bore + T(0.02));
    addBankShell(layout.shell, cylinders, head, head + T(0.07), T(0.12), T(0.5) * bore + T(0.02), ShellFinish::steel);
    addBankShell(layout.shell, cylinders, head + T(0.07), head + T(0.138), T(0.085), T(0.096));
    addBankShell(layout.shell, cylinders, head + T(0.138), head + T(0.152), T(0.02), T(0.08), ShellFinish::steel);
    layout.shell.push_back(S::box(P{T(-0.05), T(0), T(0.30)}, P{T(0.52), T(0.06), T(0.055)}, ShellFinish::dark));
    layout.shell.push_back(S::cylinder(P{front + T(0.10), T(0), T(0)}, P{T(0.74), T(0), T(0)}, ring + T(0.07),
                                       ring + T(0.01)));
    layout.shell.push_back(S::cylinder(P{T(0.74), T(0), T(0)}, P{p.propellerHubX_m - T(0.10), T(0), T(0)}, T(0.10),
                                       T(0.09), ShellFinish::dark));
    layout.shell.push_back(S::box(P{T(-0.60), T(0), T(0.02)}, P{T(0.06), T(0.22), T(0.20)}));
    // The supercharger's casing: each stage's volute round its impeller, the diffuser ring between them.
    for (std::size_t stage = 0; stage < 2; ++stage) {
        const auto& c = layout.supercharger->impellerCentre_m[stage];
        const T r = layout.supercharger->impellerRadius_m[stage];
        const T half = T(0.5) * impellerWidth + T(0.012);
        layout.shell.push_back(S::cylinder(P{c[0] - half, c[1], c[2]}, P{c[0] + half, c[1], c[2]}, r + T(0.045),
                                           r + T(0.045), ShellFinish::steel));
        // Concentric casing band; leave both end plates proud of the band.
        layout.shell.push_back(S::cylinder(P{c[0] - half + T(0.006), c[1], c[2]},
                                           P{c[0] + half - T(0.006), c[1], c[2]}, r + T(0.055),
                                           r + T(0.055), ShellFinish::steel));
    }
    layout.shell.push_back(S::cylinder(P{T(-0.79), T(0), blowerZ}, P{T(-0.745), T(0), blowerZ}, T(0.12), T(0.12),
                                       ShellFinish::dark));
    layout.shell.push_back(S::cylinder(P{T(-0.69), T(0), blowerZ}, P{T(-0.62), T(0), blowerZ}, T(0.10), T(0.12),
                                       ShellFinish::dark));
    for (const T s : {T(-1), T(1)}) {
        layout.shell.push_back(S::cylinder(P{T(-0.62), T(0.20) * s, T(0.16)}, P{T(-0.74), T(0.20) * s, T(0.16)},
                                           T(0.04), T(0.04), ShellFinish::dark));
        layout.shell.push_back(S::cylinder(P{T(-0.74), T(0.20) * s, T(0.16)}, P{T(-0.77), T(0.20) * s, T(0.16)},
                                           T(0.028), T(0.02), ShellFinish::brass));
        // Radiator struts from the crankcase and the sump.
        layout.shell.push_back(S::cylinder(P{radiatorX, (sweep + T(0.02)) * s, T(-0.06)},
                                           P{radiatorX, (radiatorInner + T(0.04)) * s, radiatorTop},
                                           T(0.012), T(0.012), ShellFinish::steel));
        layout.shell.push_back(S::cylinder(P{radiatorX, T(0.12) * s, T(-0.22)},
                                           P{radiatorX, radiatorInner * s, radiatorZ - T(0.10)},
                                           T(0.012), T(0.012), ShellFinish::steel));
    }
    addStarterHousing(layout);
    /*
        24 V electrics: the generator on a pad on the wheelcase's left side, driven by an accessory shaft; the
        battery and ground power socket under the left of the crankcase; the junction box on the crankcase side;
        the instruments' senders on the right; the winding motor behind the starter flywheel.
    */
    if (p.electrical) {
        using R = ElectricDeviceRole;
        const P generatorAt{T(-0.73), T(-0.26), T(-0.12)};
        const auto bus = addElectricDevice(layout, R::bus, P{T(-0.10), T(-0.24), T(-0.22)}, P{T(0.06), T(0.03), T(0.05)});
        const auto battery = addElectricDevice(layout, R::battery, P{T(0.15), T(-0.32), T(-0.50)},
                                               P{T(0.11), T(0.07), T(0.09)});
        const auto socket = addElectricDevice(layout, R::groundPower, P{T(0.15), T(-0.405), T(-0.45)},
                                              P{T(0.03), T(0.015), T(0.03)});
        const auto generator = addElectricDevice(layout, R::generator, generatorAt, P{T(0.11), T(0.065), T(0.065)});
        const auto instruments = addElectricDevice(layout, R::instruments, P{T(0.30), T(0.22), T(-0.26)},
                                                   P{T(0.05), T(0.02), T(0.04)});
        addWirePair(layout, battery, bus, T(35));
        addWirePair(layout, socket, bus, T(35));
        addWirePair(layout, generator, bus, T(16));
        addWirePair(layout, instruments, bus, T(1.5));
        // The electric pumps: the fuel boost pump beside the carburettor, the oil priming pump beside the oil
        // tank and the auxiliary coolant pump beside the engine's own.
        addWirePair(layout, addElectricDevice(layout, R::fuelPump, P{T(-0.80), T(0.18), T(-0.33)},
                                          P{T(0.035), T(0.03), T(0.03)}), bus, T(2.5));
        addWirePair(layout, addElectricDevice(layout, R::primingPump, P{T(0.35), T(0.20), T(-0.52)},
                                          P{T(0.04), T(0.035), T(0.035)}), bus, T(6));
        addWirePair(layout, addElectricDevice(layout, R::coolantPump, P{T(0.50), T(-0.12), T(-0.30)},
                                          P{T(0.035), T(0.03), T(0.03)}), bus, T(4));
        if (p.inertiaStarter) {
            const auto motor = addElectricDevice(layout, R::starterMotor, P{T(-0.675), T(0), T(-0.24)},
                                                 P{T(0.04), T(0.045), T(0.045)});
            addWirePair(layout, motor, bus, T(25));
        }
        layout.shafts.push_back({ShaftRole::accessory, P{T(-0.57), generatorAt[1], generatorAt[2]},
                                 P{generatorAt[0] - T(0.11), generatorAt[1], generatorAt[2]}, T(0.012),
                                 p.electrical->generatorDriveRatio});
        layout.shell.push_back(S::box(P{T(-0.60), T(-0.235), generatorAt[2]}, P{T(0.035), T(0.04), T(0.05)}));
        layout.shell.back().mount = ShellMount::generatorDrive;
    }
    // Effective density of the V12's aluminium crankcase, blocks and nose case over the shell's space: with the fittings, the dry mass.
    layout.castingDensity_kg_m3 = T(880);
    return layout;
}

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
    for (const T volume_m3 : {p.blowerEyeVolume_m3, p.interstageVolume_m3}) {
        engine.addPipeComponent(PipeComponent<T>(
            FuelComposition<T>::createEnvironmentAir(roomTemperature_Kelvin, volume_m3), roomTemperature_Kelvin,
            volume_m3));
    }

    engine.connecttPipeComponents(V12Pipe::exhaustBankA, V12Pipe::atmosphere, p.exhaustOutletArea_m2);
    engine.connecttPipeComponents(V12Pipe::exhaustBankB, V12Pipe::atmosphere, p.exhaustOutletArea_m2);
    for (std::size_t i = 0; i < V12Pipe::cylinderCount; ++i) {
        engine.connecttPipeComponents(V12Pipe::intake, V12Pipe::cylinder(i), T(0));
        engine.connecttPipeComponents(V12Pipe::cylinder(i), V12Pipe::exhaust(i), T(0));
    }
    const T throttleBoreArea_m2 = std::numbers::pi_v<T> * p.carburettor.throttleBoreDiameter_m
                                  * p.carburettor.throttleBoreDiameter_m / T(4);
    engine.connecttPipeComponents(V12Pipe::airInlet, V12Pipe::blowerEye, throttleBoreArea_m2,
                                  p.carburettor.throttleDischargeCoefficient);
    engine.connecttPipeComponents(V12Pipe::blowerEye, V12Pipe::interstage, p.superchargerPassageArea_m2,
                                  p.superchargerPassageDischargeCoefficient);
    engine.connecttPipeComponents(V12Pipe::interstage, V12Pipe::intake, p.superchargerPassageArea_m2,
                                  p.superchargerPassageDischargeCoefficient);
    auto& carburettor = engine.configureInjectionSystem(V12Connection::throttle, p.carburettor);
    carburettor.setThrottle(p.throttle);
    carburettor.setMixture(p.mixture);
    const T fuelMassFraction = engine.getMixtureFuelMassFraction();
    for (const auto& [pipe, volume_m3] : {std::pair{V12Pipe::intake, p.intakeManifoldVolume_m3},
                                          std::pair{V12Pipe::blowerEye, p.blowerEyeVolume_m3},
                                          std::pair{V12Pipe::interstage, p.interstageVolume_m3}}) {
        engine.getPipeComponent(pipe).setComposition(PipeFactory::createPremixedCharge(
            roomTemperature_Kelvin, volume_m3, PipeFactory::ambientPressure_kPa<T>(), fuelMassFraction,
            p.carburettor.octaneRating));
    }
    engine.configureSupercharger(p.supercharger, V12Connection::firstStage, V12Connection::secondStage);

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
        // The crankshaft turns right-handed about +x (from +z toward -y): with bank A on the +y side, each bank B
        // cylinder on the same crank pin reaches top dead centre one bank angle after its bank A partner.
        engine.connectPiston(cylinder, -firingAngle_rad, p.normalizedConnetingRodLength,
                             (bankB ? T(-0.5) : T(0.5)) * p.bankAngle_rad, axialPosition_m);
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

    auto& driveshaft = engine.addDriveshaft(p.hubShaftInertia_kgm2, p.propellerBearingFriction_Nms, p.reductionGearRatio);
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
    if (p.electrical) {
        engine.addElectricalSystem(*p.electrical);
    }
    engine.setLayout(v12EngineLayout(engine.getEngineLayout()->cylinders, p));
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
    T bankStagger_m = T(0.015);                   // half a big-end width: side-by-side rods on shared pins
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
    T hubShaftInertia_kgm2 = T(2.25);  // output shaft and hub only
    T propellerBearingFriction_Nms = T(0);        // the oil system models the propeller thrust bearing
    PropellerParameters<T> propeller{.diameter_m = T(2.1), .pitchToDiameter = T(0.8), .chordScale = T(1)};
    T propellerHubX_m = T(0.506); // propeller disc ahead of the block centre
    PropellerPitchMode propellerPitchMode = PropellerPitchMode::manual;
    T propellerGovernorEngineRPM = T(1700);        // top of the V8 continuous range
    T reductionGearRatio = T(1);                  // direct drive
    T initialSpeed_rad_s = T(0);
    T pistonMass_kg = T(0.65);
    EngineBlockParameters<T> block{T(175), {T(14), T(16), T(14)}};
    // 12 V: a 6-cell 30 Ah battery, a 14 V ground power socket and a 35 A dynamo behind the accessory case.
    std::optional<ElectricalParameters<T>> electrical = ElectricalParameters<T>{
        .nominalVoltage_V = T(12), .batteryCells = 6, .batteryCapacity_Ah = T(30),
        .batteryInternalResistance_Ohm = T(0.012), .groundPowerVoltage_V = T(14), .groundPowerResistance_Ohm = T(0.008),
        .generatorRegulatedVoltage_V = T(14.2), .generatorRegulationSpeed_rpm = T(2400), .generatorMaxCurrent_A = T(35),
        .generatorArmatureResistance_Ohm = T(0.03), .generatorDriveRatio = T(1.6), .instrumentsLoad_W = T(40)};
};

/*
    The V8's 3D layout: two banks of four, an overhead camshaft each, every bank's stubs gathered into one
    collector running aft to its tailpipe, the intake manifold and carburettor in the vee, the direct-drive
    propeller shaft, the wet-sump oil circuit, the water loop to the nose radiator and the inertia starter's
    flywheel in the rear housing.
*/
template<class T>
EngineLayout<T> v8EngineLayout(const std::vector<CylinderLayout<T>>& cylinders, const V8AircraftEngineParameters<T>& p) {
    using P = LayoutPoint<T>;
    EngineLayout<T> layout;
    const T head = cylinders.at(0).headDistance_m();
    const T bore = cylinders.at(0).bore_m;
    const auto throws = crankThrowStations(cylinders);
    const T rear = throws.front(), front = throws.back();
    const auto at = [](const CylinderLayout<T>& c, T along, T out, T x) { return c.point(along, out, x - c.axialPosition_m); };
    const auto sideOf = [](const CylinderLayout<T>& c) { return c.bankAngle_rad < T(0) ? T(-1) : T(1); };

    const T pitch = throws.size() > 1 ? (front - rear) / T(throws.size() - 1) : bore;
    const T timingGearWidth = T(0.016);
    if (p.oilSystem.mainBearings) {
        layout.bearings = mainBearingLayout(throws, T(0.5) * pitch, p.oilSystem.mainBearings->radius_m,
                                            p.oilSystem.mainBearings->length_m);
    }
    // Far enough aft to carry the timing train behind the rear main bearing.
    const T crankRear = std::min(rear - T(0.08), timingTrainTail_m(cylinders, layout.bearings, timingGearWidth));
    const T crankFront = front + T(0.09);
    layout.shafts.push_back({ShaftRole::crankshaft, P{crankRear, T(0), T(0)}, P{crankFront, T(0), T(0)}, T(0.026)});
    layout.shafts.push_back({ShaftRole::propeller, P{crankFront, T(0), T(0)}, P{p.propellerHubX_m, T(0), T(0)}, T(0.032)});
    const T propellerBearingX = T(0.40);
    if (p.oilSystem.propellerBearing) {
        layout.bearings.push_back({P{propellerBearingX, T(0), T(0)}, T(0.5) * p.oilSystem.propellerBearing->pitchDiameter_m,
                                   T(0.05)});
    }
    addBankCamshafts(layout, cylinders, head + T(0.085), T(0.06), T(0.012), T(0.5));
    addTimingGears(layout, cylinders, timingGearWidth);

    // Exhaust: a bent stub from every port into its bank's collector, which runs aft to the tailpipe.
    const T stubOut = T(0.5) * bore;
    for (std::size_t i = 0; i < cylinders.size(); ++i) {
        const auto& c = cylinders[i];
        layout.pipes.push_back({PipeRole::exhaust, V8Pipe::exhaust(i),
                                {c.point(head + T(0.005), stubOut), c.point(head + T(0.02), stubOut + T(0.02)),
                                 c.point(head - T(0.03), stubOut + T(0.065), T(-0.017)),
                                 c.point(head - T(0.09), stubOut + T(0.123), T(-0.04))},
                                T(0.039), {T(0.036), T(0.039), T(0.039), T(0.043)}, true});
    }
    for (std::size_t bank = 0; bank < 2; ++bank) {
        const auto& c = cylinders.at(bank * cylinders.size() / 2);
        const auto collector = c.point(head - T(0.09), stubOut + T(0.123));
        const T s = sideOf(c);
        layout.pipes.push_back({PipeRole::exhaust, bank == 0 ? V8Pipe::exhaustBankA : V8Pipe::exhaustBankB,
                                {P{front + T(0.07), collector[1], collector[2]}, P{T(-0.313), collector[1], collector[2]},
                                 P{T(-0.424), collector[1] + T(0.025) * s, collector[2] - T(0.025)}},
                                T(0.06), {T(0.042), T(0.062), T(0.06)}, true, true});
    }
    // Intake: the manifold and carburettor in the vee, a runner to every intake port.
    layout.pipes.push_back({PipeRole::intake, V8Pipe::intake, {P{T(-0.24), T(0), T(0.20)}, P{T(0.24), T(0), T(0.20)}},
                            T(0.07)});
    for (std::size_t i = 0; i < cylinders.size(); ++i) {
        const auto& c = cylinders[i];
        layout.pipes.push_back({PipeRole::intake, V8Pipe::intake,
                                {P{c.axialPosition_m, T(0), T(0.20)},
                                 P{c.axialPosition_m, T(0.05) * sideOf(c), T(0.21)},
                                 c.point(head + T(0.02), -(T(0.5) * bore + T(0.006)))},
                                T(0.032), {}, true});
    }
    layout.pipes.push_back({PipeRole::airInlet, V8Pipe::airInlet, {P{T(0), T(0), T(0.34)}, P{T(0), T(0), T(0.28)}},
                            T(0.05), {T(0.06), T(0.05)}, true});
    layout.vessels.push_back({VesselRole::carburettor, P{T(0), T(0), T(0.276)}, P{T(0.09), T(0.057), T(0.031)}});
    layout.vessels.push_back({VesselRole::fuelPump, P{T(-0.25), T(-0.18), T(0.08)},
                              P{T(0.025), T(0.022), T(0.022)}});

    // Water loop: radiator -> pump -> block jackets -> heads -> radiator. The radiator stands above the nose in
    // the slipstream, as wide as its face area needs.
    const P pump{T(0.31), T(0), T(-0.06)};
    const P pumpInlet{pump[0], pump[1], pump[2] - T(0.03)};
    const P hotTee{T(0.36), T(0), T(0.14)};
    const T radiatorHalfHeight = T(0.20);
    const P radiatorHalf{T(0.035), radiatorHalfWidth_m(p.coolantSystem.radiatorFaceArea_m2, 1, radiatorHalfHeight),
                         radiatorHalfHeight};
    const P radiator{T(0.36), T(0), T(0.40)};
    const T radiatorBottom = radiator[2] - radiatorHalf[2], radiatorTop = radiator[2] + radiatorHalf[2];
    layout.vessels.push_back({VesselRole::coolantPump, pump, P{T(0.03), T(0.03), T(0.03)}});
    layout.vessels.push_back({VesselRole::radiator, radiator, radiatorHalf});
    layout.pipes.push_back({PipeRole::coolant, std::nullopt,
                            {P{radiator[0], T(0.12), radiatorBottom}, P{radiator[0], T(0.12), T(-0.09)}, pumpInlet}, T(0.03)});
    for (std::size_t bank = 0; bank < 2; ++bank) {
        const auto& c = cylinders.at(bank * cylinders.size() / 2);
        const T s = sideOf(c);
        const T jacket = T(0.5) * bore + T(0.012);
        const P jacketInlet = at(c, T(0.10), jacket, rear - T(0.05));
        const P jacketOutlet = at(c, head + T(0.05), T(0.5) * bore - T(0.01), rear - T(0.04));
        layout.pipes.push_back({PipeRole::coolant, std::nullopt,
                                {pump, P{T(0.27), T(0.10) * s, T(0.02)}, at(c, T(0.10), jacket, front + T(0.05)),
                                 jacketInlet},
                                T(0.028)});
        layout.pipes.push_back({PipeRole::coolantJacket, std::nullopt,
                                {jacketInlet, jacketOutlet}, T(0.028)});
        layout.pipes.push_back({PipeRole::coolant, std::nullopt,
                                {jacketOutlet,
                                 at(c, head + T(0.05), T(0.5) * bore - T(0.01), front + T(0.04)),
                                 P{T(0.26), T(0.10) * s, hotTee[2]}, hotTee},
                                T(0.03)});
    }
    // Return up the back of the radiator, clear of the rotating roots and the centre strut.
    const T returnX = radiator[0] - radiatorHalf[0] - T(.03);
    layout.pipes.push_back({PipeRole::coolant, std::nullopt,
                            {hotTee, P{returnX, T(.075), hotTee[2]}, P{returnX, T(.075), radiatorTop + T(.04)},
                             P{radiator[0], T(0), radiatorTop + T(.04)}, P{radiator[0], T(0), radiatorTop}}, T(0.03)});
    layout.pipes.push_back({PipeRole::coolantBypass, std::nullopt,
                            {hotTee, P{T(0.36), T(0), T(-0.09)}, pumpInlet}, T(0.024)});

    // Wet-sump oil: sump -> pump -> cooler -> gallery -> bearings and camshafts, which drain back to the sump.
    const P sump{T(0), T(0), T(-0.105)};
    const P oilPump{T(-0.235), T(0), T(-0.10)};
    const P oilCooler{T(0.33), T(0), T(-0.14)};
    layout.vessels.push_back({VesselRole::oilTank, sump, P{T(0.20), T(0.07), T(0.03)}});
    layout.vessels.push_back({VesselRole::oilPump, oilPump, P{T(0.025), T(0.025), T(0.025)}});
    layout.vessels.push_back({VesselRole::oilCooler, oilCooler, P{T(0.03), T(0.10), T(0.035)}});
    layout.pipes.push_back({PipeRole::oil, std::nullopt,
                            {P{T(-0.17), T(0), T(-0.12)}, P{oilPump[0], T(0), T(-0.12)}, oilPump}, T(0.016)});
    layout.pipes.push_back({PipeRole::oil, std::nullopt,
                            {oilPump, P{oilPump[0], T(0), T(-0.15)}, P{T(0.30), T(0), T(-0.15)}}, T(0.014)});
    const T galleryY = T(-0.06), galleryZ = T(-0.08);
    layout.pipes.push_back({PipeRole::oil, std::nullopt,
                            {P{T(0.33), galleryY, T(-0.105)}, P{crankFront - T(0.02), galleryY, galleryZ},
                             P{crankRear, galleryY, galleryZ}},
                            T(0.016)});
    for (const auto& bearing : layout.bearings) {
        if (bearing.centre_m[0] < crankFront) {
            layout.pipes.push_back({PipeRole::oil, std::nullopt,
                                    {P{bearing.centre_m[0], galleryY, galleryZ},
                                     P{bearing.centre_m[0], T(0), -bearing.radius_m}},
                                    T(0.009)});
        }
    }
    layout.pipes.push_back({PipeRole::oil, std::nullopt,
                            {P{crankFront - T(0.02), galleryY, galleryZ}, P{propellerBearingX, T(0), T(-0.045)}},
                            T(0.009)});
    for (const auto& shaft : layout.shafts) {
        if (shaft.role == ShaftRole::camshaft) {
            const T s = shaft.from_m[1] < T(0) ? T(-1) : T(1);
            layout.pipes.push_back({PipeRole::oil, std::nullopt,
                                    {P{crankRear, galleryY, galleryZ}, P{crankRear - T(0.02), T(0.10) * s, T(0)},
                                     shaft.from_m},
                                    T(0.009)});
            layout.pipes.push_back({PipeRole::oil, std::nullopt,
                                    {shaft.to_m, P{T(0.24), T(0.08) * s, T(0)}, P{T(0.18), T(0.04) * s, T(-0.09)}},
                                    T(0.014), {}, false, false, {OilCasePort::drain, OilCasePort::drain}});
        }
    }

    if (p.inertiaStarter) {
        const T width = T(0.024);
        layout.starter = StarterLayout<T>{P{crankRear - T(0.022), T(0), T(0)},
                                          steelDiscRadius_m(p.inertiaStarter->flywheelInertia_kgm2, width), width,
                                          P{crankRear, T(0), T(0)}};
    }

    /*
        The shell: the crankcase round the crank's sweep, the wet sump under it, each bank's cylinder block,
        head and rocker cover on its cylinders' axes, the intake manifold housing in the vee, the nose round the
        propeller shaft and its bearing, the accessory case behind with the two magnetos and the fuel pump, the
        oil filler, the starter housing and the radiator's struts.
    */
    using S = ShellPart<T>;
    const T sweep = cylinders.at(0).crankRadius_m() + T(0.26) * bore + T(0.012);
    layout.shell.push_back(S::box(P{T(0.5) * (crankRear + crankFront), T(0), T(0)},
                                  P{T(0.5) * (crankFront - crankRear) + T(0.006), sweep + T(0.012), sweep}));
    layout.shell.push_back(S::box(P{sump[0], T(0), sump[2] - T(0.008)}, P{T(0.215), T(0.085), T(0.045)},
                                  ShellFinish::dark));
    addBankShell(layout.shell, cylinders, T(0.07), head, T(0.5) * bore + T(0.018), T(0.5) * bore + T(0.012));
    addBankShell(layout.shell, cylinders, head, head + T(0.06), T(0.5) * bore + T(0.012), T(0.5) * bore + T(0.008),
                 ShellFinish::steel);
    addBankShell(layout.shell, cylinders, head + T(0.06), head + T(0.122), T(0.048), T(0.078), ShellFinish::dark);
    layout.shell.push_back(S::box(P{T(0), T(0), T(0.20)}, P{T(0.265), T(0.05), T(0.048)}));
    const T noseEnd = p.propellerHubX_m - T(0.07);
    layout.shell.push_back(S::cylinder(P{crankFront - T(0.02), T(0), T(0)}, P{noseEnd, T(0), T(0)}, sweep + T(0.01),
                                       T(0.06), ShellFinish::steel));
    layout.shell.push_back(S::cylinder(P{crankRear - T(0.055), T(0), T(0)}, P{crankRear + T(0.01), T(0), T(0)},
                                       sweep, sweep + T(0.01)));
    for (const T s : {T(-1), T(1)}) {
        layout.shell.push_back(S::cylinder(P{crankRear - T(0.01), T(0.075) * s, T(0.095)},
                                           P{crankRear - T(0.10), T(0.075) * s, T(0.095)}, T(0.034), T(0.034),
                                           ShellFinish::dark));
        layout.shell.push_back(S::cylinder(P{crankRear - T(0.10), T(0.075) * s, T(0.095)},
                                           P{crankRear - T(0.12), T(0.075) * s, T(0.095)}, T(0.024), T(0.018),
                                           ShellFinish::brass));
    }
    layout.shell.push_back(S::cylinder(P{crankRear - T(0.01), T(-0.06), T(-0.065)},
                                       P{crankRear - T(0.075), T(-0.06), T(-0.065)}, T(0.024), T(0.024),
                                       ShellFinish::dark));
    layout.shell.push_back(S::cylinder(P{T(-0.16), T(-0.10), T(-0.02)}, P{T(-0.16), T(-0.15), T(0.03)}, T(0.016),
                                       T(0.016), ShellFinish::brass));
    addStarterHousing(layout);
    // Struts from the rocker covers' front ends and the vee to the radiator's foot.
    for (std::size_t bank = 0; bank < 2; ++bank) {
        const auto& c = cylinders.at(bank * cylinders.size() / 2 + cylinders.size() / 2 - 1);
        const T s = sideOf(c);
        layout.shell.push_back(S::cylinder(at(c, head + T(0.09), T(0), c.axialPosition_m + T(0.06)),
                                           P{radiator[0], T(0.6) * radiatorHalf[1] * s, radiatorBottom}, T(0.008),
                                           T(0.008), ShellFinish::steel));
    }
    layout.shell.push_back(S::cylinder(P{T(0.25), T(0), T(0.22)}, P{radiator[0], T(0), radiatorBottom}, T(0.01),
                                       T(0.01), ShellFinish::steel));
    /*
        12 V electrics: the dynamo behind the accessory case on the right, opposite the fuel pump, on its own
        drive; the battery and ground socket beside the sump on the left; the junction box on the crankcase
        side; the instruments' senders on the right; the winding motor behind the starter flywheel.
    */
    if (p.electrical) {
        using R = ElectricDeviceRole;
        const P generatorAt{crankRear - T(0.10), T(0.09), T(-0.07)};
        const auto bus = addElectricDevice(layout, R::bus, P{T(-0.12), T(-0.14), T(-0.08)}, P{T(0.04), T(0.025), T(0.035)});
        const auto battery = addElectricDevice(layout, R::battery, P{T(0.05), T(-0.20), T(-0.20)},
                                               P{T(0.09), T(0.06), T(0.07)});
        const auto socket = addElectricDevice(layout, R::groundPower, P{T(0.05), T(-0.272), T(-0.16)},
                                              P{T(0.02), T(0.012), T(0.02)});
        const auto generator = addElectricDevice(layout, R::generator, generatorAt, P{T(0.05), T(0.035), T(0.035)});
        const auto instruments = addElectricDevice(layout, R::instruments, P{T(0.12), T(0.15), T(-0.10)},
                                                   P{T(0.03), T(0.02), T(0.025)});
        addWirePair(layout, battery, bus, T(25));
        addWirePair(layout, socket, bus, T(25));
        addWirePair(layout, generator, bus, T(10));
        addWirePair(layout, instruments, bus, T(1.5));
        // The electric pumps: the fuel boost pump under the battery's end, the oil priming pump beside the oil
        // pump and the auxiliary coolant pump behind the water pump.
        addWirePair(layout, addElectricDevice(layout, R::fuelPump, P{T(-0.10), T(-0.22), T(-0.20)},
                                          P{T(0.03), T(0.025), T(0.025)}), bus, T(4));
        addWirePair(layout, addElectricDevice(layout, R::primingPump, P{T(-0.235), T(0.07), T(-0.13)},
                                          P{T(0.03), T(0.025), T(0.025)}), bus, T(10));
        addWirePair(layout, addElectricDevice(layout, R::coolantPump, P{T(0.26), T(-0.12), T(-0.10)},
                                          P{T(0.025), T(0.02), T(0.02)}), bus, T(6));
        if (p.inertiaStarter) {
            const auto motor = addElectricDevice(layout, R::starterMotor, P{crankRear - T(0.07), T(0), T(0)},
                                                 P{T(0.025), T(0.03), T(0.03)});
            addWirePair(layout, motor, bus, T(16));
        }
        layout.shafts.push_back({ShaftRole::accessory, P{crankRear - T(0.01), generatorAt[1], generatorAt[2]},
                                 P{generatorAt[0] - T(0.05), generatorAt[1], generatorAt[2]}, T(0.008),
                                 p.electrical->generatorDriveRatio});
        layout.shell.push_back(S::cylinder(P{crankRear + T(0.005), generatorAt[1], generatorAt[2]},
                                           P{generatorAt[0] + T(0.05), generatorAt[1], generatorAt[2]}, T(0.022),
                                           T(0.022)));
        layout.shell.back().mount = ShellMount::generatorDrive;
    }
    // Effective density of the V8's aluminium crankcase and blocks over the shell's space: with the fittings, the dry mass.
    layout.castingDensity_kg_m3 = T(700);
    return layout;
}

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
    // Firing order 1-8-4-3-6-5-7-2, evenly spaced over 720 crank degrees. The crankshaft turns right-handed
    // about +x (from +z toward -y), bank A leans to -y and each bank B cylinder reaches top dead centre one bank
    // angle before its bank A partner on the same crank pin (1-2, 3-4, 5-6, 7-8): a cross-plane crankshaft with
    // four throws.
    constexpr std::array<T, V8Pipe::cylinderCount> firingCycleAngle_deg{
        0, 270, 450, 540, 630, 180, 360, 90};
    const T bankAngleShift_rad = T(90) * degree - p.bankAngle_rad;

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
        // Side-by-side rods: bank A's big end runs ahead of its bank B partner's on the shared crank pin.
        const T axialPosition_m = (T(i % 4) - T(1.5)) * (p.bore_m + T(0.025))
                                  + (bankB ? -p.bankStagger_m : p.bankStagger_m);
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
    engine.setCylinderNumbers({1, 3, 5, 7, 2, 4, 6, 8});

    auto& driveshaft = engine.addDriveshaft(p.hubShaftInertia_kgm2, p.propellerBearingFriction_Nms, p.reductionGearRatio);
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
    if (p.electrical) {
        engine.addElectricalSystem(*p.electrical);
    }
    engine.setLayout(v8EngineLayout(engine.getEngineLayout()->cylinders, p));
    return engine;
}