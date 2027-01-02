#include "common/paths.hpp"
#include "delivery/catalogue.hpp"
#include "ui/rml_document.hpp"
#include <stdexcept>
#include "character/character_model.hpp"
#include "railway/models.hpp"

namespace SimulatorSandbox {

void paths::checkResources() {
    static constexpr const char* files[] = {
#include "runtime_files.inc"
    };
    for (const auto* name : files) {
        const auto file = resources() / std::filesystem::u8path(name);
        if (!std::filesystem::is_regular_file(file) || !std::filesystem::file_size(file))
            throw std::runtime_error(std::string("Missing or empty resource: ") + name);
        if (file.extension() == ".rml") {
            ui::Document document(file.generic_string().c_str());
            document.update(1280, 800, {});
        }
        if (file.extension() == ".fbx") trains::validateParts(fbx::load(file));
        if (file.filename()=="catalogue.xml") (void)delivery::Catalogue(file);
        if (file.extension() == ".vrm") {
            const auto model = character::Model::load(file);
            if (model.vertices.empty() || model.bone("hips") < 0)
                throw std::runtime_error(std::string("Invalid packaged avatar: ") + name);
        }
    }
}

} // namespace SimulatorSandbox
