#include "common/paths.hpp"
#include <stdexcept>
#ifdef ENGINE_VULKAN_VIEW
#include "character/character_model.hpp"
#include "render/fbx_model.hpp"
#endif

void engine_paths::checkResources() {
    static constexpr const char* files[] = {
#include "runtime_files.inc"
    };
    for (const auto* name : files) {
        const auto file = resources() / std::filesystem::u8path(name);
        if (!std::filesystem::is_regular_file(file) || !std::filesystem::file_size(file))
            throw std::runtime_error(std::string("Missing or empty resource: ") + name);
#ifdef ENGINE_VULKAN_VIEW
        if (file.extension() == ".fbx") fbx::load(file);
        if (file.extension() == ".vrm") {
            const auto model = character::Model::load(file);
            if (model.vertices.empty() || model.bone("hips") < 0)
                throw std::runtime_error(std::string("Invalid packaged avatar: ") + name);
        }
#endif
    }
}
