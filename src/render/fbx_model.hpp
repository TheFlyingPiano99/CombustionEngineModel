#pragma once
#include "render/scene_vertex.hpp"
#include <filesystem>
#include <map>
#include <string>
#include <vector>

namespace SimulatorSandbox {

namespace fbx {
using Triangles = std::vector<SceneVertex>;
using Parts = std::map<std::string,Triangles,std::less<>>;

struct Model {
    std::filesystem::path path;
    Parts parts;
    const Triangles& require(std::string_view name) const;
    void append(Triangles& out,std::string_view name,Vector3 offset={},Matrix rotation=MatrixIdentity()) const;
};

Model load(const std::filesystem::path& path);
std::filesystem::path assetPath(std::string_view name);
const Model& asset(std::string_view name);
}

} // namespace SimulatorSandbox
