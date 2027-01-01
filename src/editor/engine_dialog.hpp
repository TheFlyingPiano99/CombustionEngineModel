#pragma once
#include <filesystem>
#include <optional>

namespace SimulatorSandbox::engine_document {
    bool retrySimulation(const char* message);
    std::optional<std::filesystem::path> chooseFile(bool save);
}
