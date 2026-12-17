#pragma once
#include <filesystem>
#include <memory>
#include <optional>
#include <string>
#include "engine_editor.hpp"
#include "engine_scene_state.hpp"
#include "view_settings.hpp"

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
    // The camera, smoke rake, engineer and flow obstacle; the engineer and the obstacle are kept inside the
    // current stand's ranges.
    view_settings::Settings getSettings() const;
    void setSettings(const view_settings::Settings& settings);
    view_settings::Ranges getRanges() const;
    // In editor mode (Settings::editor) a click on the engine selects one of its layout parts; leaving it clears
    // the selection.
    std::optional<engine_editor::PartRef> getSelection() const;
    void setSelection(std::optional<engine_editor::PartRef> part);

private:
    struct Impl;
    std::unique_ptr<Impl> impl;
};
