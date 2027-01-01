#pragma once
#include <cstdint>
#include <filesystem>
#include <vector>

namespace SimulatorSandbox {

namespace workshop_radio {
struct AudioFile {
    unsigned rate{}, channels{}, bits{};
    std::vector<std::int16_t> samples;
};
AudioFile loadAudio(const std::filesystem::path& path);
std::vector<std::int16_t> decode(const std::filesystem::path& path);
}

} // namespace SimulatorSandbox
