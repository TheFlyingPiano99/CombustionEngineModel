#pragma once
#include <array>
#include <cstddef>

/*
    Audio sample rates (Hz), highest first: the engine records pressure and flow at this rate and its work
    thread steps one sample period. A lower rate costs less CPU per simulated second, so a busy machine keeps
    up with real time and the exhaust sound does not run dry; the sound gets duller (the synthesizer's
    anti-alias filter follows the rate) and the shortest pressure pulses are resolved less sharply.
*/
inline constexpr std::array<double, 9> audioSampleRates_Hz{
    100000, 200000.0 / 3, 50000, 100000.0 / 3, 25000, 20000, 16000, 12500, 10000};
constexpr std::size_t defaultAudioSampleRate = 4;     // 25 kHz: a 40 us step, light enough for a busy CPU

inline constexpr std::array bufferSizes_s{0.02, 0.03, 0.05, 0.075, 0.1, 0.15, 0.2, 0.3, 0.5, 0.75, 1.0};
