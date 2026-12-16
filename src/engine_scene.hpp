#pragma once
#include <array>
#include <filesystem>
#include <memory>
#include <optional>
#include <random>
#include <string>
#include <vector>
#include <raymath.h>
#include "character_animation.hpp"
#include "engine_scene_state.hpp"
#include "test_stand.hpp"

struct EngineSceneVertex {
    Vector3 position;
    Vector3 normal;
    Vector4 material;
};

// A skinned vertex of the engineer's avatar in scene units, with its texture coordinate.
struct CharacterVertex {
    Vector3 position;
    Vector3 normal;
    float u, v;
};

class EngineScene {
public:
    // Loads the engineer's VRM avatar - the given file, or the bundled one when empty; without an avatar a
    // procedural engineer stands on the test stand. The avatar's own clothes are blown by the wind; the extra
    // simulated cloth skirt is only sewn to her hips when clothSkirt asks for it.
    explicit EngineScene(const std::filesystem::path& avatarPath = {}, std::optional<bool> clothSkirt = {});
    ~EngineScene();

    // Swaps in another VRM 0.x or 1.0 avatar; on failure keeps the current one and returns the error.
    std::string loadAvatar(const std::filesystem::path& path, std::optional<bool> clothSkirt = {});
    // The avatar's title (or file name), empty without an avatar.
    const std::string& getAvatarName() const { return avatarName; }
    // The extra CFD cloth skirt over the avatar, off unless asked for.
    void setClothSkirt(bool enabled);
    bool getClothSkirt() const { return clothSkirt; }

    // With an airflow, the engineer's skirt and hair are blown by it and push back on it. The vertices are the
    // engine and stand, then the engineer's extras (procedural engineer, cloth skirt), then the translucent dust,
    // whose alpha is its material's w.
    const std::vector<EngineSceneVertex>& build(const EngineSceneState<float>& state,
                                                CFD_simulation* airflow = nullptr);
    std::size_t getMeshVertexCount() const { return meshVertexCount; }
    std::size_t getDustVertexStart() const { return dustVertexStart; }
    // Only the engine and stand (the first getMeshVertexCount() vertices of build) for another moment between
    // two builds - the propeller angle and block pose of a motion-blur sub-frame - without advancing anything.
    const std::vector<EngineSceneVertex>& buildSubframe(const EngineSceneState<float>& state);

    // The avatar, or null when it is unavailable; its vertices are skinned by the last build, in the order of
    // the model's vertex array, so the model's indices, primitives and materials draw them.
    const character::Model* getCharacterModel() const { return avatar.get(); }
    const std::vector<CharacterVertex>& getCharacterVertices() const { return characterVertices; }
    // The engineer's chest, in scene units, for a camera looking at her.
    Vector3 getEngineerFocus() const;

private:
    struct Plume {
        float smoke{};
        float flame{};
    };
    void buildMesh(const EngineSceneState<float>& state, std::vector<EngineSceneVertex>& mesh) const;
    void buildDust(const EngineSceneState<float>& state);
    void buildEngineer();
    void buildSkirt();
    void buildCharacter();
    void resetEngineer(EngineSceneModel model, float propellerDiameter_m);
    void dressSkirt();
    void advanceAirflow(float dt, CFD_simulation* airflow);
    void advanceDust(float dt, CFD_simulation* airflow);

    struct Dust {
        std::array<float, 3> position_m;
        float age_s;
        float life_s;
        float spin;
    };
    static constexpr float dustFadeIn_s = 3;
    static constexpr float dustFadeOut_s = 4;

    EngineSceneState<float> previous;
    bool sampled = false;
    std::array<Plume, 2> plumes{};
    std::optional<EngineerGirl> engineer;
    EngineSceneModel engineerModel = EngineSceneModel::v8;
    float engineerPropellerDiameter_m = 0;
    std::vector<EngineSceneVertex> vertices;
    std::vector<EngineSceneVertex> subframeVertices;
    std::size_t meshVertexCount = 0, dustVertexStart = 0;
    std::vector<Dust> dust;
    float dustSpawnClock = 0;
    std::minstd_rand dustRandom{20250601};

    std::unique_ptr<character::Model> avatar;
    std::string avatarName;
    bool clothSkirt = false;
    std::unique_ptr<character::Rig> rig;
    std::unique_ptr<character::EngineerAnimator> animator;
    std::vector<character::Rig::SkinnedVertex> skinned;
    std::vector<CharacterVertex> characterVertices;
};