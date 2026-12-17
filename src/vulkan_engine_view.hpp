#pragma once
#include <filesystem>
#include <memory>
#include <optional>
#include <string>
#include "engine_scene_state.hpp"

class CFD_simulation;

// Create after the GLFW-backed dashboard, and destroy before it shuts GLFW down.
class VulkanEngineView {
public:
    // The engineer is the VRM avatar at avatarPath (the bundled one when empty); see EngineScene. Dropping a
    // .vrm file onto the window swaps her for that avatar.
    explicit VulkanEngineView(const std::filesystem::path& avatarPath = {}, std::optional<bool> clothSkirt = {});
    ~VulkanEngineView();
    bool isOpen() const;
    // The airflow, if given, blows the engineer's clothes.
    void draw(const EngineSceneState<float>& state, CFD_simulation* airflow = nullptr);
    // Swaps the engineer for the VRM avatar at path; returns the error, or empty when she was swapped.
    std::string loadAvatar(const std::filesystem::path& path);
    // The current avatar's title, or empty for the procedural engineer.
    std::string getAvatarName() const;
    // Moves the smoke rake across the front of the propeller: -1 left, 0 centre, +1 right (seen from the front).
    void setSmokeRakePosition(float position);
    float getSmokeRakePosition() const;

private:
    struct Impl;
    std::unique_ptr<Impl> impl;
};
