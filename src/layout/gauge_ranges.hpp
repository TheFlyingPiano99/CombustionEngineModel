#pragma once

namespace SimulatorSandbox {

// Scales of the engine-dependent instruments, so each engine's normal range fills the dials.
struct EngineGaugeRanges {
    float tachometerMaximum_rpm = 5500;
    float tachometerStep_rpm = 500;
    float tachometerGreenFrom_rpm = 900;
    float tachometerGreenTo_rpm = 1700;
    float tachometerRedFrom_rpm = 2000;
    float overspeedWarning_rpm = 2300;            // well into the red arc
    float powerMaximum_kW = 200;
    float powerStep_kW = 50;
    float fuelFlowMaximum_kg_h = 50;
    float fuelFlowStep_kg_h = 10;
    float governorMaximum_rpm = 5000;            // crankshaft setpoint stop, independent of the red arc
};

} // namespace SimulatorSandbox
