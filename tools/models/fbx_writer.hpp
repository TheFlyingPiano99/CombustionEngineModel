#pragma once
#include "render/fbx_model.hpp"

namespace SimulatorSandbox::fbx {
void write(const std::filesystem::path& path,const Parts& parts,double metresPerUnit=1);
}
