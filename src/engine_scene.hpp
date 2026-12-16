#pragma once
#include <array>
#include <vector>
#include <raymath.h>
#include "engine_scene_state.hpp"

struct EngineSceneVertex {
    Vector3 position;
    Vector3 normal;
    Vector4 material;
};

class EngineScene {
public:
    const std::vector<EngineSceneVertex>& build(const EngineSceneState<float>& state);

private:
    struct Plume {
        float smoke{};
        float flame{};
    };
    void buildMesh(const EngineSceneState<float>& state);

    EngineSceneState<float> previous;
    bool sampled = false;
    std::array<Plume, 2> plumes{};
    std::vector<EngineSceneVertex> vertices;
};
