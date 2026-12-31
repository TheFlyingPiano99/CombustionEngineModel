#pragma once
#include "render/fbx_model.hpp"

namespace fbx {
void write(const std::filesystem::path& path,const Parts& parts,double metresPerUnit=1);
}
