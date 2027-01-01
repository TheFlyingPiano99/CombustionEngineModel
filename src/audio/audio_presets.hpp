#pragma once
#include <array>
#include <cstddef>

namespace SimulatorSandbox {

/*
    Audio sample rates (Hz), highest first. The consumer interpolates native exhaust observations.
    A lower rate reduces synthesis cost and bandwidth. Physics keeps its assembly clock.
*/
inline constexpr std::array<double, 9> audioSampleRates_Hz{
    100000, 200000.0 / 3, 50000, 100000.0 / 3, 25000, 20000, 16000, 12500, 10000};
constexpr std::size_t defaultAudioSampleRate = 4;     // 25 kHz

inline constexpr std::array bufferSizes_s{0.02, 0.03, 0.05, 0.075, 0.1, 0.15, 0.2, 0.3, 0.5, 0.75, 1.0};

} // namespace SimulatorSandbox
