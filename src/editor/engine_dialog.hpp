#pragma once
#include <filesystem>
#include <optional>

namespace engine_document {
    bool retrySimulation(const char* message);
    std::optional<std::filesystem::path> chooseFile(bool save);
}
