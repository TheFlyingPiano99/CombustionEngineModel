#pragma once
#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <cmath>
#include <deque>
#include <exception>
#include <memory>
#include <mutex>
#include "common/atmosphere.hpp"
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
#include "engine/engine_timeline.hpp"
#include "engine/stand_budget.hpp"
#include "engine/exhaust_stream.hpp"
#include "engine/cycle_geometry.hpp"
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
    T pullDuration_s{}; // Nonzero for a self-retracting cord, one stroke per press.

    T torque_Nm(T crankshaftSpeed_rad_s, T supply = T(1)) const {
        const T noLoadSpeed_rad_s = noLoadSpeed_rpm * std::numbers::pi_v<T> / T(30);
        return stallTorque_Nm * std::clamp(supply - std::max(T(0), crankshaftSpeed_rad_s) / noLoadSpeed_rad_s,
                                           T(0), T(1.5));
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
namespace cycle { template<class T> class MountedDrive; }
template<class T>
class CombustionEngine {
    friend class cycle::MountedDrive<T>;
    // The predictive installation owns its drawing and shaft. Never keep
    // pointers back into the movable stand or launch.
    struct Mounted {
        cycle::ExhaustPoint exhaust{};
        T tank{},bowl{},consumed{},oilK{},waterK{},oilPa{};
        virtual ~Mounted() = default;
        virtual void step(CombustionEngine&,T)=0;
        virtual void pose(EngineSceneState<T>&) const=0;
        virtual void readPipe(std::size_t,PipeComponent<T>&) const=0;
    };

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

    bool predictiveInstalled() const {
        const auto lock=lockState();
        return bool(mounted);
    }

    void setCycleGeometry(CycleGeometry<T> data) {
        const auto lock = lockStopped("setCycleGeometry");
        geometry = std::make_shared<const CycleGeometry<T>>(std::move(data));
    }

    std::shared_ptr<const CycleGeometry<T>> getCycleGeometry() const {
        const auto lock = lockState();
        return geometry;
    }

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

    typename EngineBlock<T>::Load mountReaction() const {
        const auto lock = lockState();
        return engineBlock ? engineBlock->mountReaction() : typename EngineBlock<T>::Load{};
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
        if (starter.pullDuration_s>0) state.pullStroke = pullRemaining_s/starter.pullDuration_s;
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
            state.socketedWood = parameters.socketedWood;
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
        for (const auto& lead : state.layout->ignitionLeads) {
            const auto& cylinders = state.layout->cylinders;
            const auto cylinder = std::ranges::find(cylinders, lead.cylinderNumber, &CylinderLayout<T>::number);
            state.leadSparking.push_back(cylinder != cylinders.end() && lead.magneto < magnetos.size() &&
                std::ranges::any_of(sparkplugConnections, [&](const auto& plug) {
                    return plug->isSparking() && plug->connectedTo(magnetos[lead.magneto].get(),
                                                                   &pipeComponents.at(cylinder->chamberPipe));
                }));
        }

        if (state.layout->incomplete) {
            // Never project the old assembly's flows onto renumbered components.
            state.propellerSpeed_rad_s = state.crankshaftSpeed_rad_s = 0;
            if (includeGasLinks) state.gasLinks = gasTopologyUnlocked();
            if (!state.layout->governor) state.governor.reset();
            state.liquidSpans.resize(state.layout->pipes.size());
            state.pipeGas.resize(state.layout->pipes.size());
            state.cylinderGas.resize(state.layout->cylinders.size());
            for (const auto& c : state.layout->cylinders)
                state.pistonDrop.push_back((c.pistonPinDistance_m(-c.crankOffset_rad) -
                    c.pistonPinDistance_m(state.crankCycleAngle_rad)) / c.stroke_m);
            for (const auto& valve : state.layout->valves)
                state.valveLift_m.push_back(valve.lift_m(state.crankCycleAngle_rad));
            return state;
        }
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
            state.lubrication = {oil.oilTemperature_K, oil.oilPressure_kPa, oil.oilFlow_m3_s, oil.inventory};
        }
        if (chargeCooling) {
            const auto w = chargeCooling->getState();
            state.chargeCoolant = {w.temperature_K,w.radiatorFlow_m3_s,w.radiatorOpening,w.boiling,w.inventory};
        }
        if (coolant) {
            const auto water = coolant->getState();
            state.coolant = {water.temperature_K, water.radiatorFlow_m3_s, water.radiatorOpening, water.boiling, water.inventory};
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
        if(mounted && !state.layout->incomplete) mounted->pose(state);
        return state;
    }

    /*
        The engine's 3D arrangement (see EngineLayout). The cylinders come from the piston links that drive the
        physics; everything else is what the document supplied to setLayout.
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
        if (layout.supercharger && (layout.supercharger->stageCount < 1 ||
            layout.supercharger->stageCount > layout.supercharger->impellerCentre_m.size()))
            throw std::invalid_argument("Invalid supercharger stage count");
        for (const auto& route : layout.pipes) {
            if (route.pipeId && *route.pipeId >= pipeComponents.size()) {
                throw std::out_of_range("A pipe route's gas volume does not exist");
            }
            if (route.path_m.size() < 2) {
                throw std::invalid_argument("A pipe route needs at least two points");
            }
        }
        if (layout.incomplete) {
            // Keep the dismantled layout verbatim. It no longer has a one-to-one
            // mapping to the live piston links, cams or hydraulic solver indices.
            std::vector<std::size_t> identity(layout.vessels.size());
            for (std::size_t i = 0; i < identity.size(); ++i) identity[i] = i;
            std::vector<std::size_t> sources;
            for (const auto& valve : layout.valves) {
                if (valve.source >= valveConnections.size() || valve.cylinder >= layout.cylinders.size())
                    throw std::invalid_argument("Invalid draft valve connection");
                sources.push_back(valve.source);
            }
            if (electrics) electrics->setLayout(layout.electricDevices, layout.wires);
            layoutValveSources = std::move(sources);
            gasLinkTopology.clear();
            layoutParts = std::move(layout);
            layoutCache.reset();
            return identity;
        }
        // The engine's own cylinders, and a shell grown to enclose whatever the interior now needs.
        // When undoing a dismantling, the checkpoint (not the partial layout)
        // has the intact engine's matching cylinder set.
        if (!layoutParts.incomplete) layout.cylinders = layoutUnlocked()->cylinders;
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
        auto result=pipeComponents.at(pipeId);
        if(mounted) mounted->readPipe(pipeId,result);
        return result;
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
                                      T axialPosition_m = T(0), T knuckleRadius_m = T(0)) {
        const auto lock = lockStopped("connectPiston");
        if (!crankshaft) {
            throw std::logic_error("Add a crankshaft before connecting pistons");
        }
        crankshaftConnections.push_back(std::make_unique<CrankshaftConnection<T>>(
            cylinder, *crankshaft, crankShaftAngleOffset_rad, normalizedConnetingRodLength,
            bankAngle_rad, axialPosition_m, knuckleRadius_m));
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

    // The one-step laboratory API accepts arbitrary intervals. Return to
    // the host grid at the end of that interval, with the same live state.
    void evolveState(T timeStep_s) {
        const auto lock = lockStopped("evolveState");
        if (layoutParts.incomplete) throw std::logic_error("Cannot run a dismantled engine");
        acquireOwner(cycle::Owner::replay);
        evolveStateUnlocked(timeStep_s, double(timeStep_s));
        timeline.synchronize(timeline.owner(), clockTime(simulatedTime_s), timeline.interval());
    }

    struct HostInput {
        std::optional<T> throttle, mixture, crank_Nm, shaft_Nm, airSpeed_m_s;
        std::optional<bool> starter, ignition;
        std::optional<Atmosphere> air;
    };

    // Stamp a live control change at the first unconsumed boundary, even
    // while paused. A batch cannot straddle a simulation tick.
    cycle::Time setHostInput(const HostInput& input) {
        const auto lock = lockState();
        return submitUnlocked(input);
    }

    cycle::Exchange advanceVehicle(cycle::Time duration, const HostInput& input) {
        const auto lock = lockStopped("advanceVehicle");
        if (layoutParts.incomplete || !crankshaft || pipeComponents.empty())
            throw std::logic_error("Assemble the engine before driving");
        if (duration <= cycle::Time{} || duration % timeline.interval() != cycle::Time{})
            throw std::invalid_argument("Chassis interval must cover whole engine ticks");
        const auto owner = acquireOwner(cycle::Owner::vehicle);
        const auto at = submitUnlocked(input);
        return advanceUnlocked(owner,at+duration);
    }

    cycle::Exchange takeStandExchange() {
        const auto lock = lockState();
        return std::exchange(standExchange,{});
    }

    // The host grid stays fixed even when a live stand combines ticks.
    void setHostInterval(cycle::Time tick) {
        const auto lock = lockStopped("setHostInterval");
        if (simulatedTime_s != 0) throw std::logic_error("Set the integration grid at assembly");
        timeline.synchronize(timeline.owner(), timeline.simulated(), tick);
    }

    void startWorkThread() { startWorkThread(T(getWorkTimeStepLimit_s())); }
    void startWorkThread(T maxTimeStep_s, T maxCatchUp_s = T(0.02), bool allowSkip = false,
                         bool adaptiveV12 = false, void (*prepareWorker)() = nullptr) {
        if (!std::isfinite(maxTimeStep_s) || maxTimeStep_s < T(1e-9)
            || !std::isfinite(maxCatchUp_s) || maxCatchUp_s < maxTimeStep_s) {
            throw std::invalid_argument("Invalid physical step or work budget");
        }
        std::scoped_lock lifecycle(control.lifecycleMutex);
        if (control.thread.joinable()) {
            throw std::logic_error("The work thread was already started; stop it before starting it again");
        }
        {
            const auto lock = lockState();
            if (layoutParts.incomplete) throw std::logic_error("Cannot run a dismantled engine");
            if (!crankshaft || pipeComponents.empty()) {
                throw std::logic_error("Assemble the engine (pipes and crankshaft) before starting its work thread");
            }
            const auto tick = clockTime(maxTimeStep_s);
            timeline.synchronize(timeline.owner(), timeline.simulated(), tick);
            acquireOwner(cycle::Owner::stand);
            // Amortize reader handoffs when a mounted shaft falls behind.
            // Bound lock ownership to at most one 2 ms chassis exchange.
            const cycle::Time limit=mounted ? std::chrono::microseconds(2000) : std::chrono::microseconds(500);
            workBatch = std::clamp(clockTime(maxCatchUp_s), tick, std::max(tick,limit));
            control.adaptiveV12 = adaptiveV12 && allowSkip && tick==std::chrono::microseconds(40);
            control.error = nullptr;
            control.stopRequested = false;
            control.running = true;
        }
        try {
            control.thread = std::thread(&CombustionEngine::workThreadLoop, this, timeline.owner(),
                                         allowSkip ? clockTime(maxCatchUp_s) : cycle::Time{},prepareWorker);
        } catch (...) {
            const auto lock = lockState();
            acquireOwner(cycle::Owner::replay);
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
            if (timeline.owner().owner == cycle::Owner::stand) acquireOwner(cycle::Owner::replay);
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

    // Base grid of the work thread (s). Live timing reports combined ticks separately.
    double getWorkTimeStepLimit_s() const {
        const auto lock = lockState();
        return std::chrono::duration<double>(timeline.interval()).count();
    }

    // Real time the work thread could not keep up with and skipped.
    double getSkippedRealTime_s() const {
        const auto lock = lockState();
        return skippedRealTime_s;
    }

    // Benchmark only. Measure batches, not individual microsecond-scale ticks.
    struct WorkerTiming {
        double simulated_s = 0, skipped_s = 0, busy_s = 0, backlog_s = 0;
        std::uint64_t steps = 0;
        std::uint64_t scaledSteps = 0, changes = 0;
        int tick_us = 0;
    };
    void enableWorkerTiming() {
        const auto lock = lockStopped("enableWorkerTiming");
        measureWorker = true;
    }
    WorkerTiming workerTiming() const {
        const auto lock = lockState();
        return timing;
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
            || !std::isfinite(parameters.noLoadSpeed_rpm) || parameters.noLoadSpeed_rpm <= T(0)
            || !std::isfinite(parameters.pullDuration_s) || parameters.pullDuration_s < T(0)) {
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
        starterUnlocked(engaged);
    }

private:
    void starterUnlocked(bool engaged) {
        if (engaged && !crankshaft) {
            throw std::logic_error("No crankshaft for the starter to turn!");
        }
        if (engaged && !starterEngaged && pullRemaining_s <= 0) pullRemaining_s = starter.pullDuration_s;
        starterEngaged = engaged;
    }

public:
    void cancelStarterPull() {
        const auto lock = lockState();
        starterEngaged = false;
        pullRemaining_s = 0;
    }

    bool isStarterEngaged() const {
        const auto lock = lockState();
        return starter.pullDuration_s>0 ? pullRemaining_s>0 : starterEngaged;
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
        One stage pumps directly into the induction manifold. Two stages use an intermediate volume.
        A fixed drive starts coupled; a selectable drive starts disengaged in low gear.
    */
    void configureSupercharger(const SuperchargerParameters<T>& parameters, std::size_t firstStageConnection,
                               std::size_t secondStageConnection) {
        const auto lock = lockStopped("configureSupercharger");
        parameters.validate();
        std::vector<std::size_t> stages{firstStageConnection};
        if (parameters.stageCount == 2) stages.push_back(secondStageConnection);
        for (const std::size_t stage : stages) {
            if (stage >= connections.size()) {
                throw std::out_of_range("No such gas connection for a supercharger stage");
            }
        }
        if (stages.size() == 2 && stages[0] == stages[1]) {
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
        const auto& second = connections[superchargerStages.back()];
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

    void setFilament(std::size_t device,T ratedWatts,bool closed) {
        const auto lock = lockState();
        requireElectrics().setFilament(device,ratedWatts,closed);
    }

    void setAccessoryMotor(std::size_t device,T resistance,T emf,bool closed) {
        const auto lock=lockState();
        requireElectrics().setAccessoryMotor(device,resistance,emf,closed);
    }

    T motorDraw(std::size_t device) const {
        const auto lock=lockState();
        return requireElectrics().motorDraw(device);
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
        if(!lubrication) return {};
        auto oil=lubrication->getState();
        if(mounted) {
            oil.oilTemperature_K=mounted->oilK;
            oil.oilPressure_kPa=mounted->oilPa/T(1000);
        }
        return oil;
    }

    // Independent low-temperature circuit: the walls of the stage discharge
    // volumes exchange heat with their own liquid charge, not the block loop.
    void addChargeCooling(const CoolantSystemParameters<T>& parameters) {
        const auto lock = lockStopped("addChargeCooling");
        if (!supercharger || chargeCooling || !crankshaft)
            throw std::invalid_argument("Invalid charge cooling circuit");
        std::vector<PipeComponent<T>*> jackets;
        for (auto stage : superchargerStages) {
            auto* wall = &connections.at(stage).getSecondComponent();
            if (std::ranges::find(jackets, wall) != jackets.end() || wall->getExternalHeatTransfer_W_K() <= 0)
                throw std::invalid_argument("Charge coolers require distinct jacketed delivery volumes");
            jackets.push_back(wall);
        }
        chargeCooling = &addMechanicalComponent<CoolantSystem<T>>(parameters, std::move(jackets), *crankshaft,
                                                                   driveshaft, nullptr);
        chargeCooling->setRadiatorOpening(T(1));
    }

    std::optional<CoolantState<T>> getChargeCoolingState() const {
        const auto lock = lockState();
        return chargeCooling ? std::optional(chargeCooling->getState()) : std::nullopt;
    }

    std::optional<CoolantState<T>> getCoolantState() const {
        const auto lock = lockState();
        if(!coolant) return {};
        auto water=coolant->getState();
        if(mounted) water.temperature_K=mounted->waterK;
        return water;
    }

    void replenishFluids(bool oil, bool water) {
        const auto lock = lockState();
        if (oil && lubrication) {
            lubrication->refill();
            oilNetwork.nextUpdate_s = simulatedTime_s;
        }
        if (water && chargeCooling) chargeCooling->refill();
        if (water && coolant) {
            coolant->refill();
            coolantNetwork.nextUpdate_s = simulatedTime_s;
        }
    }

    std::array<FluidInventory, 2> fluidSoundState() const {
        const auto lock = lockState();
        return {lubrication ? lubrication->fluid() : FluidInventory{},
                coolant ? coolant->fluid() : FluidInventory{}};
    }

    void setAtmosphere(Atmosphere air) {
        const auto lock = lockState();
        atmosphereUnlocked(air);
    }

private:
    void atmosphereUnlocked(Atmosphere air) {
        if (!(air.pressure_kPa >= 20 && air.pressure_kPa <= 115 &&
              air.temperature_C >= -70 && air.temperature_C <= 65))
            throw std::invalid_argument("Atmosphere outside workshop range");
        if (outsideAir == air) return;
        // Forced convection at the same air speed scales with Reynolds number.
        const T scale = T(std::pow(air.density() / outsideAir.value_or(Atmosphere{}).density(), .8f));
        for (auto& pipe : pipeComponents) {
            if (pipe.hasFixedState()) {
                auto gas = pipe.getComposition();
                gas.equilibrate(air.kelvin(), air.pressure_kPa, pipe.getVolume_m3());
                pipe.setComposition(gas);
                pipe.setWallTemperature_Kelvin(air.kelvin());
            }
            pipe.setExternalTemperature_Kelvin(air.kelvin());
            pipe.setExternalHeatTransfer_W_K(pipe.getExternalHeatTransfer_W_K() * scale);
        }
        for (auto& link : crankshaftConnections) link->getCylinder().setVentPressure(air.pressure_kPa);
        if (chargeCooling) chargeCooling->setAmbient(air.kelvin(), air.density(), air.pressure_kPa);
        if (coolant) coolant->setAmbient(air.kelvin(), air.density(), air.pressure_kPa);
        if (lubrication) lubrication->setAmbient(air.kelvin(), air.pressure_kPa);
        if (driveshaft && driveshaft->getPropeller())
            driveshaft->getPropeller()->setAir(air.density(), air.soundSpeed());
        outsideAir = air;
    }

public:
    void setRadiatorRamAirSpeed_m_s(T speed) {
        const auto lock = lockState();
        if (coolant) coolant->setRamAirSpeed_m_s(speed);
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
        if (chargeCooling) chargeCooling->setTemperature_K(kelvin);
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
    void configureIgnitionAdvance(T additional, T fullThrottle) {
        const auto lock = lockStopped("configureIgnitionAdvance");
        if (!(additional >= 0 && additional < std::numbers::pi_v<T> && fullThrottle > 0 && fullThrottle <= 1))
            throw std::invalid_argument("Invalid throttle advance linkage");
        throttleAdvance_rad = additional;
        fullAdvanceThrottle = fullThrottle;
        for (auto& m : magnetos)
            m->setAdditionalAdvance_rad(additional * std::min(T(1), (injectionSystem ? injectionSystem->getThrottle() : T(0)) / fullThrottle));
    }

    T getAdditionalAdvance_rad() const {
        const auto lock = lockState();
        return magnetos.empty() ? T(0) : magnetos.front()->getAdditionalAdvance_rad();
    }

    void setThrottle(T throttle) {
        const auto lock = lockState();
        throttleUnlocked(throttle);
    }

private:
    void throttleUnlocked(T throttle) {
        if (!isFraction(throttle)) {
            throw std::invalid_argument("Throttle position must be in [0, 1]");
        }
        if (injectionSystem) {
            injectionSystem->setThrottle(throttle);
            for (auto& m : magnetos)
                m->setAdditionalAdvance_rad(throttleAdvance_rad * std::min(T(1), throttle / fullAdvanceThrottle));
            return;
        }
        requireThrottle().position = throttle;
        applyThrottle();
    }

public:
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
        const auto lock = lockState();
        mixtureUnlocked(mixture);
    }

private:
    void mixtureUnlocked(T mixture) {
        if (!isFraction(mixture)) {
            throw std::invalid_argument("Mixture setting must be in [0, 1]");
        }
        if (injectionSystem) {
            injectionSystem->setMixture(mixture);
            return;
        }
        requireMixture().setting = mixture;
        applyMixture();
    }

public:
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
        if(mounted) return mounted->tank;
        return requireInjectionSystem().getTankFuel_kg();
    }

    T getFuelTankCapacity_kg() const {
        const auto lock = lockState();
        return requireInjectionSystem().getParameters().tankCapacity_kg;
    }

    T getFloatBowlFuel_kg() const {
        const auto lock = lockState();
        if(mounted) return mounted->bowl;
        return requireInjectionSystem().getFloatBowlFuel_kg();
    }

    // Total fuel the main jet has sprayed; differences over an interval give the mean fuel flow.
    T getTotalFuelConsumed_kg() const {
        const auto lock = lockState();
        if(mounted) return mounted->consumed;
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

    // Integrated on the solver clock so render cadence cannot alias combustion pulses.
    struct DynoTotals {
        double time{}, fuel{}, crank{}, prop{}, work{}, impulse{}, manifold{}, pitch{};
    };
    void recordPerformance(std::optional<std::size_t> intake) {
        const auto lock = lockState();
        if (intake) (void)pipeComponents.at(*intake);
        dynoIntake = intake;
        dyno = {};
    }
    DynoTotals performanceTotals() const {
        const auto lock = lockState();
        auto result = dyno;
        result.time = simulatedTime_s;
        if (mounted) result.fuel=mounted->consumed;
        else if (injectionSystem) result.fuel = injectionSystem->getTotalFuelConsumed_kg();
        return result;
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

    void reconfigurePropeller(const PropellerParameters<T>& parameters,
                              std::optional<std::pair<T,T>> shaft = {}) {
        const auto lock = lockState();
        if (shaft && (!std::isfinite(shaft->first) || !std::isfinite(shaft->second) || shaft->second <= 0))
            throw std::invalid_argument("Invalid output shaft");
        requirePropeller().reconfigure(parameters);
        control.adaptiveV12=false;
        if (shaft) {
            requirePropeller().setHubPosition_m(shaft->first);
            driveshaft->setBareInertia_kgm2(shaft->second);
            for (auto& part : layoutParts.shafts)
                if (part.role == ShaftRole::propeller) part.to_m[0] = shaft->first;
        }
        if (outsideAir) requirePropeller().setAir(outsideAir->density(), outsideAir->soundSpeed());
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
        const auto lock = lockState();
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
        PressureRecording recording{std::move(pipeIds), {}, {simulatedTime_s,samplePeriod_s,maxBufferedSamples}};
        for (auto id : outlets) {
            if (id >= connections.size()) throw std::out_of_range("Invalid exhaust outlet");
            auto& ids = recording.outlets;
            if (std::find(ids.begin(), ids.end(), id) == ids.end()) ids.push_back(id);
        }
        pressureRecording = std::move(recording);
        const auto initial = exhaustPoint();
        pressureRecording->stream.capture(initial,initial);
    }

    void stopPressureRecording() {
        const auto lock = lockState();
        pressureRecording.reset();
    }

    // Appends the samples recorded since the previous call to destination and returns how many were added.
    std::size_t takeRecordedPressureSamples(std::vector<float>& destination,
                                            std::vector<float>* outletFlow_kg_s = nullptr,
                                            std::vector<float>* firstBank_kg_s = nullptr) {
        auto lock = lockState();
        if (!pressureRecording) return 0;
        const auto outlets = pressureRecording->outlets.size();
        const auto batch = pressureRecording->stream.take();
        lock.unlock();
        batch.render([&](const cycle::ExhaustPoint& point) {
            destination.push_back(float(point.pressure_kPa));
            if (outletFlow_kg_s && outlets) outletFlow_kg_s->push_back(float(point.flow_kg_s));
            if (firstBank_kg_s && outlets == 2) firstBank_kg_s->push_back(float(point.firstBank_kg_s));
        });
        return batch.count;
    }

    std::size_t getDroppedPressureSampleCount() const {
        const auto lock = lockState();
        return pressureRecording ? pressureRecording->stream.dropped() : 0;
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
        bool adaptiveV12=false; // protected by stateMutex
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
        std::vector<std::size_t> outlets;
        cycle::ExhaustStream stream;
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

    static cycle::Time clockTime(double seconds) {
        return std::chrono::round<cycle::Time>(std::chrono::duration<double>(seconds));
    }

    cycle::Lease acquireOwner(cycle::Owner owner) {
        const auto lease = timeline.owner();
        return lease.owner == owner ? lease : timeline.handoff(lease,owner);
    }

    cycle::Time submitUnlocked(const HostInput& input) {
        const auto at = timeline.requested();
        timeline.submit(timeline.owner(),at,input);
        advanceUnlocked(timeline.owner(),at);
        return at;
    }

    void applyUnlocked(const HostInput& input) {
        if (input.crank_Nm && (!crankshaft || !std::isfinite(*input.crank_Nm)))
            throw std::invalid_argument("Invalid crank boundary");
        if (input.shaft_Nm && (!driveshaft || !std::isfinite(*input.shaft_Nm)))
            throw std::invalid_argument("Invalid shaft boundary");
        if (input.air) atmosphereUnlocked(*input.air);
        if (input.airSpeed_m_s && coolant) coolant->setRamAirSpeed_m_s(*input.airSpeed_m_s);
        if (input.throttle) throttleUnlocked(*input.throttle);
        if (input.mixture) mixtureUnlocked(*input.mixture);
        if (input.starter) starterUnlocked(*input.starter);
        if (input.ignition)
            for (auto& magneto : magnetos) magneto->setEnabled(*input.ignition);
        if (input.crank_Nm) crankshaftExternalTorque_Nm = *input.crank_Nm;
        if (input.shaft_Nm) driveshaftExternalTorque_Nm = *input.shaft_Nm;
    }

    cycle::Exchange advanceUnlocked(cycle::Lease owner, cycle::Time target, int stride=1) {
        return timeline.advanceTo(owner,target,
            [this](const HostInput& input) { applyUnlocked(input); },
            [this](double dt, cycle::Exchange& out) {
                evolveStateUnlocked(T(dt),dt);
                out.crank_Nms += crankshaftExternalTorque_Nm*dt;
                out.shaft_Nms += driveshaftExternalTorque_Nm*dt;
                if (driveshaft) {
                    out.propeller_Nms += driveshaft->getAerodynamicTorque_Nm()*dt;
                    out.thrust_Ns += driveshaft->getThrust_N()*dt;
                    out.work_J += driveshaft->getLoadPower_W()*dt;
                }
                if (engineBlock) {
                    const auto load = engineBlock->mountReaction();
                    for (int i = 0; i < 3; ++i) {
                        out.force_Ns[i] += load.force[i]*dt;
                        out.moment_Nms[i] += load.torque[i]*dt;
                    }
                }
            },[stride]{return stride;});
    }

    void workThreadLoop(cycle::Lease lease, cycle::Time catchUpLimit,void (*prepareWorker)()) {
        using Clock = std::chrono::steady_clock;
        const auto tick = timeline.interval();
        cycle::StandBudget budget;
        cycle::Time done{};
        try {
            if(prepareWorker) prepareWorker();
            const auto origin = Clock::now();
            while (!control.stopRequested) {
                const auto now = Clock::now();
                auto due = std::chrono::duration_cast<cycle::Time>(now-origin)-done;
                // A short wake-up must not turn a 120 us request into a
                // sequence of expensive 40 us ticks. Carry the remainder.
                const auto group=std::min(tick*budget.stride(),tick*(workBatch/tick));
                if (due < group) {
                    std::this_thread::sleep_for(std::chrono::microseconds(500));
                    continue;
                }
                // Discard only wall-clock demand. The physical timeline and
                // timed outputs advance solely by completed integration.
                const auto skipped = catchUpLimit.count() && due > catchUpLimit ?
                    tick*((due-catchUpLimit)/tick) : cycle::Time{};
                due -= skipped;
                const auto span = group*(std::min(due,workBatch)/group);
                {
                    std::scoped_lock lock(control.stateMutex);
                    const int stride=control.adaptiveV12 ? budget.stride() : 1;
                    const auto batch = advanceUnlocked(lease,timeline.requested()+span,stride);
                    done += batch.elapsed+skipped;
                    skippedRealTime_s += std::chrono::duration<double>(skipped).count();
                    standExchange.add(batch);
                    const auto busy = Clock::now()-now;
                    if(control.adaptiveV12) {
                        const double rpm=crankshaft->getSpeed_rad_s()*30/std::numbers::pi;
                        budget.observe(batch.elapsed,std::chrono::duration_cast<cycle::Time>(busy),rpm);
                    }
                    if (measureWorker) {
                        const int us=int(std::chrono::duration_cast<std::chrono::microseconds>(tick*stride).count());
                        timing = {simulatedTime_s, skippedRealTime_s,
                                  timing.busy_s + std::chrono::duration<double>(busy).count(),
                                  std::chrono::duration<double>(due-span+busy).count(),
                                  timing.steps + batch.steps,timing.scaledSteps+batch.scaledSteps,
                                  timing.changes+(timing.tick_us!=0 && timing.tick_us!=us),us};
                    }
                }
                while (control.waitingCallers > 0 && !control.stopRequested) std::this_thread::yield();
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
        T gasPower_W = 0;
        for (auto index : superchargerStages) gasPower_W += connections[index].getImpellerPower_W();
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
        for (std::size_t stage = 0; stage < superchargerStages.size(); ++stage) {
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
    T stepElectricsUnlocked(T timeStep_s) {
        // A direct starter's torque and no-load speed are already referred to the crank.
        // Its back EMF and stall current must use the same reference as its torque.
        const bool winding = inertiaStarter ? inertiaStarter->getPhase() == InertiaStarterPhase::winding
                                            : starterEngaged;
        if (inertiaStarter) {
            const auto& starterParameters = inertiaStarter->getParameters();
            electrics->setStarterMotor(starterParameters.motorStallTorque_Nm, starterParameters.motorNoLoadSpeed_rpm);
        } else if (winding) {
            electrics->setStarterMotor(starter.stallTorque_Nm, starter.noLoadSpeed_rpm);
        }
        const T motorSpeed = inertiaStarter ? inertiaStarter->getFlywheelSpeed_rad_s()
                                            : std::max(T(0), crankshaft->getSpeed_rad_s());
        const T torque_Nm = electrics->step(timeStep_s, crankshaft->getSpeed_rad_s(), winding, motorSpeed);
        if (!mounted && torque_Nm != T(0)) {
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
        return torque_Nm;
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
        if (layoutParts.incomplete) return;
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
            g.hub_m[2] = g.drive_m[2] = shaft.from_m[2];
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
        g.centre_m = {mountX, -std::max(T(2.8)*r, T(.126)*tip), g.hub_m[2] + T(2.6)*r};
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
            p.pumpPressureRise_Pa = lubrication->pumpHead_Pa();
            p.oilGalleryConductance_m3 = p.viscosity_Pas / lubrication->galleryResistance_Pa_s_m3();
            auto* governor = layoutParts.governor ? driveshaft->getPropeller() : nullptr;
            if (governor) {
                p.governorPort = layoutParts.governor->oilPort;
                const T delivery = governor->governorCapacity_m3_s();
                // Metering restriction sized for the rated flow at 100 kPa inlet head.
                if (delivery > T(1e-12)) p.governorResistance_Pa_s_m3 = T(100000) / delivery;
            }
            p.exchangerResistance_Pa_s_m3 = T(1e7) * p.viscosity_Pas / T(0.03);
            if (solve(oilNetwork, lubrication->pumpDelivery_m3_s(), p)) {
                const auto& result = oilNetwork.solution;
                if (governor) governor->setGovernorSupply(result.governorFlow_m3_s);
                lubrication->setNetworkSupply(typename LubricationSystem<T>::NetworkSupply{
                    result.enginePressure_Pa, result.engineFlow_m3_s, result.exchangerFlow_m3_s, result.pumpFlow_m3_s});
            }
        }
        if (coolant && coolantNetwork.topology.nodeCount != 0) {
            hydraulic_network::Parameters<T> p;
            p.viscosity_Pas = coolant->viscosity_Pas();
            p.density_kg_m3 = coolant->density_kg_m3();
            p.pumpPressureRise_Pa = T(120000 * coolant->fluid().pickup());
            p.jacketResistancePerMetre_Pa_s_m4 = T(3e6);
            p.exchangerResistance_Pa_s_m3 = T(6e6);
            const T share = coolant->getRadiatorOpening();
            p.exchangerResistanceMultiplier = share > T(0) ? std::optional(T(1) / share) : std::nullopt;
            if (share < T(1)) {
                p.coolantBypassResistancePerMetre_Pa_s_m4 = T(6e6) / (T(1) - share);
            }
            if (solve(coolantNetwork, coolant->pumpDelivery_m3_s(), p)) {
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
        if (!crankshaft || (starter.pullDuration_s > 0 ? pullRemaining_s <= 0 : !starterEngaged)) return T(0);
        const T supply = electrics && !inertiaStarter ? electrics->starterSupplyFraction() : T(1);
        return starter.torque_Nm(crankshaft->getSpeed_rad_s(), supply);
    }

    const std::vector<typename EngineSceneState<T>::GasLink>& gasTopologyUnlocked() const {
        if (layoutParts.incomplete ? gasLinkTopology.empty() : gasLinkTopology.size() != connections.size()) {
            std::unordered_map<const PipeComponent<T>*, std::size_t> pipes;
            pipes.reserve(pipeComponents.size());
            for (std::size_t i = 0; i < pipeComponents.size(); ++i) pipes.emplace(&pipeComponents[i], i);
            std::unordered_map<const GasConnection<T>*, std::size_t> valves;
            valves.reserve(layoutValveSources.size());
            for (std::size_t i = 0; i < layoutValveSources.size(); ++i) {
                valves.try_emplace(valveConnections[layoutValveSources[i]]->getGasConnection(), i);
            }
            // The draft has no live flows, but its remaining gas routes still
            // belong on the drawing. A removed valve must not become an open link.
            std::vector<bool> present(pipeComponents.size(), !layoutParts.incomplete);
            if (layoutParts.incomplete) {
                for (const auto& c : layoutParts.cylinders) present.at(c.chamberPipe) = true;
                for (const auto& p : layoutParts.pipes) if (p.pipeId) present.at(*p.pipeId) = true;
                for (const auto& v : valveConnections)
                    valves.try_emplace(v->getGasConnection(), layoutValveSources.size());
            }
            std::vector<typename EngineSceneState<T>::GasLink> links;
            links.reserve(connections.size());
            for (const auto& connection : connections) {
                const auto valve = valves.find(&connection);
                if (valve != valves.end() && valve->second == layoutValveSources.size()) continue;
                const auto from = pipes.at(&connection.getFirstComponent());
                const auto to = pipes.at(&connection.getSecondComponent());
                if (present[from] && present[to])
                    links.push_back({from, to, 0, valve == valves.end() ? std::nullopt : std::optional{valve->second}});
            }
            gasLinkTopology.swap(links);
        }
        return gasLinkTopology;
    }

    std::shared_ptr<const EngineLayout<T>> layoutUnlocked() const {
        if (!layoutCache) {
            auto layout = std::make_shared<EngineLayout<T>>(layoutParts);
            if (layout->incomplete) return layoutCache = std::move(layout);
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
                placed.knuckleRadius_m = link->getKnuckleRadius_m();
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
                    placed.source = source;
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
        const auto* diesel = injectionSystem ? injectionSystem->dieselSettings() : nullptr;
        for (auto& pipe : pipeComponents) {
            if (diesel) pipe.evolveDiesel(timeStep_s, *diesel);
            else pipe.evolve(timeStep_s);
        }
    }

    void evolveStateUnlocked(T timeStep_s, double clockStep_s) {
        const auto before = pressureRecording ? exhaustPoint() : cycle::ExhaustPoint{};
        if(mounted) {
            mounted->step(*this,timeStep_s);
            finishTick(timeStep_s,clockStep_s,before);
            return;
        }
        if (crankshaft && crankshaftExternalTorque_Nm != T(0)) {
            crankshaft->applyTorque_Nm(crankshaftExternalTorque_Nm);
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
        if (const T starterTorque_Nm = starterTorqueUnlocked(); starterTorque_Nm != T(0)) {
            crankshaft->applyTorque_Nm(starterTorque_Nm);
        }
        if (pullRemaining_s > 0) pullRemaining_s = std::max(T(0),pullRemaining_s-timeStep_s);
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
            if (injectionSystem->dieselSettings() && crankshaft && !valveConnections.empty()) {
                const auto& cam = *valveConnections.front();
                injectionSystem->deliverDiesel(cam.getCycleAngle_rad() - cam.getCrankshaftAngleOffset_rad(),
                                               crankshaft->getSpeed_rad_s() * T(30) / std::numbers::pi_v<T>);
            }
            if (supercharger && injectionSystem->getParameters().fullBoost_kPa > 0)
                injectionSystem->regulateBoost(connections[superchargerStages.back()].getSecondComponent().getPressure_kPa(),
                                               timeStep_s);
        }
        evolveThermodynamicsUnlocked(timeStep_s);
        stepLiquidNetworksUnlocked();
        for (auto& component : mechanicalComponents) {
            component->calculateForces();
        }
        for (auto& component : mechanicalComponents) {
            component->updateConfiguration(timeStep_s);
        }
        finishTick(timeStep_s,clockStep_s,before);
    }

    void finishTick(T timeStep_s,double clockStep_s,cycle::ExhaustPoint before) {
        simulatedTime_s += clockStep_s;
        if (dynoIntake) {
            const double dt = timeStep_s;
            auto pipe=pipeComponents[*dynoIntake];
            if(mounted) mounted->readPipe(*dynoIntake,pipe);
            dyno.manifold += pipe.getPressure_kPa() * dt;
            dyno.crank += crankshaft->getSpeed_rad_s() * dt;
            if (driveshaft) {
                dyno.prop += driveshaft->getSpeed_rad_s() * dt;
                dyno.work += driveshaft->getLoadPower_W() * dt;
                dyno.impulse += driveshaft->getThrust_N() * dt;
                if (const auto* prop = driveshaft->getPropeller()) dyno.pitch += prop->getBladeAngle75_rad() * dt;
            }
        }
        if (pressureRecording) pressureRecording->stream.capture(before,exhaustPoint());
    }

    cycle::ExhaustPoint exhaustPoint() const {
        if(mounted) {
            auto point=mounted->exhaust;
            point.time_s=simulatedTime_s;
            return point;
        }
        cycle::ExhaustPoint result{simulatedTime_s};
        for (auto id : pressureRecording->pipeIds)
            result.pressure_kPa += pipeComponents[id].getPressure_kPa();
        result.pressure_kPa /= double(pressureRecording->pipeIds.size());
        for (auto id : pressureRecording->outlets) {
            const T value = connections[id].getMassFlowRate_kg_s();
            if (id == pressureRecording->outlets.front()) result.firstBank_kg_s = value;
            result.flow_kg_s += value;
        }
        return result;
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
    std::unique_ptr<Mounted> mounted;

    std::deque<PipeComponent<T>> pipeComponents;
    std::deque<GasConnection<T>> connections;
    std::vector<double> transferredMass_kg;    // per connection, positive toward the second component
    std::vector<std::unique_ptr<MechanicalComponent<T>>> mechanicalComponents;
    std::vector<std::unique_ptr<CrankshaftConnection<T>>> crankshaftConnections;
    std::vector<std::unique_ptr<ValveConnection<T>>> valveConnections;
    std::shared_ptr<const CycleGeometry<T>> geometry;
    std::vector<std::unique_ptr<SparkplugConnection<T>>> sparkplugConnections;
    T throttleAdvance_rad{}, fullAdvanceThrottle = T(1);
    std::vector<std::unique_ptr<Magneto<T>>> magnetos;

    std::unique_ptr<Transmission<T>> transmission;
    std::unique_ptr<EngineBlock<T>> engineBlock;
    
    Crankshaft<T>* crankshaft = nullptr;
    Driveshaft<T>* driveshaft = nullptr;
    LubricationSystem<T>* lubrication = nullptr;
    std::optional<Atmosphere> outsideAir;
    CoolantSystem<T>* coolant = nullptr;
    HydraulicLayout oilNetwork, coolantNetwork;
    std::shared_ptr<const std::vector<PipeFitting>> pipeFittings;
    std::shared_ptr<const std::vector<PipeRoute<T>>> oilGallery;
    std::shared_ptr<const std::vector<typename EngineSceneState<T>::RadiatorValve>> radiatorValves;

    T crankshaftExternalTorque_Nm = T(0);
    T driveshaftExternalTorque_Nm = T(0);
    StarterMotorParameters<T> starter;
    bool starterEngaged = false;
    T pullRemaining_s{};
    std::optional<InertiaStarter<T>> inertiaStarter;
    CoolantSystem<T>* chargeCooling = nullptr;
    std::optional<Supercharger<T>> supercharger;
    struct CrankingDrive {
        T targetSpeed_rad_s;
        T maxTorque_Nm;
        T torque_Nm;
    };
    std::optional<CrankingDrive> crankingDrive;
    std::vector<std::size_t> superchargerStages;
    std::optional<ElectricalSystem<T>> electrics;
    EngineLayout<T> layoutParts;               // without the cylinders, which come from crankshaftConnections
    mutable std::shared_ptr<const EngineLayout<T>> layoutCache;
    mutable std::vector<std::size_t> layoutValveSources;   // per layout valve, its index in valveConnections
    mutable std::vector<typename EngineSceneState<T>::GasLink> gasLinkTopology;
    // Long runs need more resolution than a float simulation time provides.
    std::optional<std::size_t> dynoIntake;
    DynoTotals dyno;
    double simulatedTime_s = 0;
    double skippedRealTime_s = 0;
    bool measureWorker = false;
    WorkerTiming timing;
    cycle::Timeline<HostInput> timeline;
    cycle::Exchange standExchange;
    cycle::Time workBatch{};
    std::optional<PressureRecording> pressureRecording;
    std::optional<ThrottleControl> throttleControl;
    std::optional<MixtureControl> mixtureControl;
    // Points into connections, whose elements never move.
    std::unique_ptr<InjectionSystem<T>> injectionSystem;
};
