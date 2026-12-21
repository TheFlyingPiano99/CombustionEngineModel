#pragma once
#include <filesystem>
#include <optional>

namespace engine_document {
    std::optional<std::filesystem::path> chooseFile(bool save);
}
