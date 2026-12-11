#pragma once
#include <algorithm>
#include <cmath>
#include <deque>
#include <memory>
#include <numbers>
#include <optional>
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
#include "constants.hpp"

/*
    Represents a generic combustion engine with exhaust pipes and a crankshaft.
    Provides methods to access exhaust properties and crankshaft speed.
    Components reference each other by address, so pipes and connections live in deques (stable on growth),
    mechanical parts are heap-owned, and the engine can be moved but not copied.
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

    T getExhaustTemperature() { return pipeComponents[0].getTemperature_Kelvin(); }

    T getExhaustPressure(int exhaustPipeId) { return pipeComponents.at(exhaustPipeId).getPressure_kPa(); }

    T getExhaustFlowRate(int exhaustPipeId) {
        const auto pipeId = static_cast<std::size_t>(exhaustPipeId);
        if (exhaustPipeId < 0) {
            throw std::out_of_range("Exhaust pipe index is out of range");
        }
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
        return connections.at(connectionId).getMassFlowRate_kg_s();
    }

    const GasConnection<T>& getGasConnection(std::size_t connectionId) const {
        return connections.at(connectionId);
    }

    FuelComposition<T> getExhaustComposition() { return pipeComponents[0].getComposition(); }

    T getCranckshaftSpeed_rad_s() { return crankshaft ? crankshaft->getSpeed_rad_s() : T(0); }

    T getCranckshaftRPM() { return crankshaft ? crankshaft->getSpeed_rad_s() * 30.0 / std::numbers::pi : T(0); }

    Crankshaft<T>* getCrankshaft() const { return crankshaft; }

    Driveshaft<T>* getDriveshaft() const { return driveshaft; }

    Transmission<T>* getTransmission() const { return transmission.get(); }

    T getDriveshaftSpeed_rad_s() const { return driveshaft ? driveshaft->getSpeed_rad_s() : T(0); }

    T getDriveshaftRPM() const { return getDriveshaftSpeed_rad_s() * T(30) / std::numbers::pi_v<T>; }

    std::size_t getPipeComponentCount() const { return pipeComponents.size(); }

    PipeComponent<T>& getPipeComponent(std::size_t exhaustPipeId) {
        return pipeComponents.at(exhaustPipeId);
    }

    std::size_t addPipeComponent(const PipeComponent<T>& pipe) {
        pipeComponents.push_back(pipe);
        return pipeComponents.size() - 1;
    }

    GasConnection<T>& connecttPipeComponents(std::size_t first, std::size_t second,
                             T openingArea_m2, T dischargeCoefficient = T(0.7)) {
        if (first == second) {
            throw std::invalid_argument("A gas connection must join two different pipes");
        }
        return connections.emplace_back(pipeComponents.at(first), pipeComponents.at(second),
                                        openingArea_m2, dischargeCoefficient);
    }

    // The engine has at most one crankshaft; it is updated after every other mechanical component's forces.
    Crankshaft<T>& addCrankshaft(T momentOfInertia_kgm2, T frictionCoefficient_Nms = T(0)) {
        if (crankshaft) {
            throw std::logic_error("The engine already has a crankshaft");
        }
        crankshaft = &addMechanicalComponent<Crankshaft<T>>(momentOfInertia_kgm2, frictionCoefficient_Nms);
        return *crankshaft;
    }

    Cylinder<T>& addCylinder(std::size_t combustionChamberPipe, T cylinderHeight_m, T pistonArea_m2,
                             T clearanceVolume_m3, std::optional<std::size_t> crankcasePipe = std::nullopt,
                             T crankcaseClearanceVolume_m3 = T(0)) {
        PipeComponent<T>* crankcase = crankcasePipe ? &pipeComponents.at(*crankcasePipe) : nullptr;
        return addMechanicalComponent<Cylinder<T>>(pipeComponents.at(combustionChamberPipe), cylinderHeight_m,
                                                   pistonArea_m2, clearanceVolume_m3, crankcase,
                                                   crankcaseClearanceVolume_m3);
    }

    // Links a piston to the crankshaft; the piston moves to the position given by the current crank angle.
    CrankshaftConnection<T>& connectPiston(Cylinder<T>& cylinder, T crankShaftAngleOffset_rad = T(0),
                                      T normalizedConnetingRodLength = T(2)) {
        if (!crankshaft) {
            throw std::logic_error("Add a crankshaft before connecting pistons");
        }
        crankshaftConnections.push_back(std::make_unique<CrankshaftConnection<T>>(
            cylinder, *crankshaft, crankShaftAngleOffset_rad, normalizedConnetingRodLength));
        return *crankshaftConnections.back();
    }

    // Drives an existing gas connection with a cam-actuated valve; timing angles are in crankshaft radians.
    ValveConnection<T>& addValve(std::size_t connectionId, T valveDiameter_m, T maxLift_m, T openingAngle_rad,
                                 T openDuration_rad, T crankshaftAngleOffset_rad = T(0),
                                 T camToCrankRatio = T(0.5)) {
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
    Magneto<T>& addMagneto(T breakerAngle_rad, T pulseDuration_rad, T maxVoltage_V = T(20000),
                           T cornerSpeed_rad_s = T(36), T peakDragTorque_Nm = T(0.05)) {
        if (!crankshaft) {
            throw std::logic_error("Add a crankshaft before adding magnetos");
        }
        auto magneto = std::make_unique<Magneto<T>>(breakerAngle_rad, pulseDuration_rad, maxVoltage_V,
                                                    cornerSpeed_rad_s, peakDragTorque_Nm);
        crankshaft->addMagneto(magneto.get());
        magnetos.push_back(std::move(magneto));
        return *magnetos.back();
    }

    // Fires into the given pipe while the crank is within the window after firingAngle_rad and the magneto
    // supplies at least the plug's jump voltage.
    SparkplugConnection<T>& addSparkplug(std::size_t pipeId, T firingAngle_rad,
                                         T firingAngleWindow_rad = std::numbers::pi_v<T> / T(3),
                                         Magneto<T>* magneto = nullptr) {
        if (!crankshaft) {
            throw std::logic_error("Add a crankshaft before adding spark plugs");
        }
        auto& pipe = pipeComponents.at(pipeId);
        auto sparkplug = std::make_unique<SparkplugConnection<T>>(firingAngle_rad, firingAngleWindow_rad);
        sparkplug->setCylinderPipeComponent(&pipe);
        sparkplug->setMagneto(magneto);
        crankshaft->addSparkplugConnection(sparkplug.get());
        sparkplugConnections.push_back(std::move(sparkplug));
        return *sparkplugConnections.back();
    }

    void exchangeGas(T timeStep_s) {
        for (auto& connection : connections) {
            connection.exchangeGas(timeStep_s);
        }
    }

    // Each pipe uses its own spark state, which spark plugs set as the crankshaft turns.
    void evolveThermodynamics(T timeStep_s) {
        for (auto& pipe : pipeComponents) {
            pipe.evolve(timeStep_s);
        }
    }

    void evolveState(T timeStep_s) {
        exchangeGas(timeStep_s);
        evolveThermodynamics(timeStep_s);
        for (auto& component : mechanicalComponents) {
            component->calculateForces();
        }
        for (auto& component : mechanicalComponents) {
            component->updateConfiguration(timeStep_s);
        }
    }

    void applyCrankShaftTorque_Nm(T torque_Nm) {
        if (crankshaft) {
            crankshaft->applyTorque_Nm(torque_Nm);
        }
        else {
            throw std::logic_error("No crankshaft to apply torque to!");
        }
    }

    // Adds the driveshaft behind a transmission; the clutch starts disengaged so the engine can be started.
    Driveshaft<T>& addDriveshaft(T momentOfInertia_kgm2, T frictionCoefficient_Nms = T(0), T gearRatio = T(1)) {
        if (!crankshaft) {
            throw std::logic_error("Add a crankshaft before adding a driveshaft");
        }
        if (driveshaft) {
            throw std::logic_error("The engine already has a driveshaft");
        }
        transmission = std::make_unique<Transmission<T>>(gearRatio);
        driveshaft = &addMechanicalComponent<Driveshaft<T>>(momentOfInertia_kgm2, frictionCoefficient_Nms);
        driveshaft->setTransmission(transmission.get());
        transmission->setDriveshaft(driveshaft);
        crankshaft->setTransmission(transmission.get());
        return *driveshaft;
    }

    void setClutchEngaged(bool engaged) { requireTransmission().setConnected(engaged); }

    bool isClutchEngaged() const { return transmission && transmission->isConnected(); }

    void setTransmissionGearRatio(T gearRatio) { transmission->setGearRatio(gearRatio); }

    T getTransmissionGearRatio() const { return transmission->getGearRatio(); }

    // Load on the driveshaft; while the clutch is engaged it reaches the crankshaft through the gearing.
    void applyDriveshaftTorque_Nm(T torque_Nm) {
        if (!driveshaft) {
            throw std::logic_error("No driveshaft to apply torque to!");
        }
        driveshaft->applyTorque_Nm(torque_Nm);
    }

    void setMagnetoEnabled(std::size_t magnetoId, bool enabled) {
        if (magnetoId >= magnetos.size()) {
            throw std::out_of_range("Invalid magneto ID");
        }
        magnetos[magnetoId]->setEnabled(enabled);
    }
    
    bool getMagnetoEnabled(std::size_t magnetoId) const {
        if (magnetoId >= magnetos.size()) {
            throw std::out_of_range("Invalid magneto ID");
        }
        return magnetos[magnetoId]->getEnabled();
    }

    private:
    Transmission<T>& requireTransmission() {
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

    std::deque<PipeComponent<T>> pipeComponents;
    std::deque<GasConnection<T>> connections;
    std::vector<std::unique_ptr<MechanicalComponent<T>>> mechanicalComponents;
    std::vector<std::unique_ptr<CrankshaftConnection<T>>> crankshaftConnections;
    std::vector<std::unique_ptr<ValveConnection<T>>> valveConnections;
    std::vector<std::unique_ptr<SparkplugConnection<T>>> sparkplugConnections;
    std::vector<std::unique_ptr<Magneto<T>>> magnetos;

    std::unique_ptr<Transmission<T>> transmission;
    
    Crankshaft<T>* crankshaft = nullptr;
    Driveshaft<T>* driveshaft = nullptr;
};

// Pipe indices of the engine built by createTwoStrokeEngine.
namespace TwoStrokePipe {
    inline constexpr std::size_t exhaust = 0;
    inline constexpr std::size_t cylinder = 1;
    inline constexpr std::size_t crankcase = 2;
    inline constexpr std::size_t intake = 3;
    inline constexpr std::size_t atmosphere = 4;
}

// Gas connection indices of the engine built by createTwoStrokeEngine.
namespace TwoStrokeConnection {
    inline constexpr std::size_t exhaustValve = 0;
    inline constexpr std::size_t transferPort = 1;
    inline constexpr std::size_t intakeValve = 2;
    inline constexpr std::size_t tailpipe = 3;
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
};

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
    engine.addPipeComponent(PipeFactory::createFuelInjector<T>());
    engine.addPipeComponent(PipeFactory::createRoom<T>());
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

    auto& crankshaft = engine.addCrankshaft(p.flywheelInertia_kgm2, p.frictionCoefficient_Nms);
    crankshaft.setAngle_rad(std::numbers::pi_v<T>);
    crankshaft.setSpeed_rad_s(p.initialSpeed_rad_s);

    auto& cylinder = engine.addCylinder(TwoStrokePipe::cylinder, p.stroke_m, pistonArea_m2, clearanceVolume_m3,
                                        TwoStrokePipe::crankcase, crankcaseClearanceVolume_m3);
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
    engine.addDriveshaft(p.driveshaftInertia_kgm2, p.driveshaftFrictionCoefficient_Nms, p.transmissionGearRatio);
    return engine;
}
