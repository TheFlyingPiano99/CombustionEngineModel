#pragma once
#include <memory>
#include "engine_scene_state.hpp"

// Create after the GLFW-backed dashboard, and destroy before it shuts GLFW down.
class VulkanEngineView {
public:
    VulkanEngineView();
    ~VulkanEngineView();
    bool isOpen() const;
    void draw(const EngineSceneState<float>& state);

private:
    struct Impl;
    std::unique_ptr<Impl> impl;
};
