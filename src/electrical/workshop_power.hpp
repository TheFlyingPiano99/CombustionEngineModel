#pragma once

namespace SimulatorSandbox {

struct WorkshopPower {
    bool lamp = true;
    float volume = 0.7f;
    static constexpr float gridVoltage_V = 230;
    static constexpr float gridFrequency_Hz = 230;
    float tap = 1, diode = 0.8f, trim = 1;
    bool operator==(const WorkshopPower&) const = default;
};

} // namespace SimulatorSandbox
