#pragma once
#include <filesystem>

namespace SimulatorSandbox::paths {
    const std::filesystem::path& resources();
    void checkResources();
    std::filesystem::path data();
    std::filesystem::path config();
    std::filesystem::path cache();
}
