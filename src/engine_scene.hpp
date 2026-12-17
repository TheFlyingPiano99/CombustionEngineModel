#pragma once
#include <algorithm>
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
    // The cutaway wing behind the engine, drawn and put into the airflow; on unless switched off.
    void setWing(bool enabled) { wing = enabled; }
    bool getWing() const { return wing; }
    // The smoke lines blown from the rake ahead of the propeller and carried by the airflow; on unless switched off.
    void setSmokeLines(bool enabled);
    bool getSmokeLines() const { return smokeLines; }
    // Where the smoke rake stands across the front of the propeller: -1 left, 0 centre, +1 right (from the front).
    void setSmokeRakePosition(float position) { smokeRakePosition = std::clamp(position, -1.0f, 1.0f); }
    float getSmokeRakePosition() const { return smokeRakePosition; }

    // With an airflow, the engineer's skirt and hair are blown by it and push back on it, and the wing is put into
    // it or taken out. The vertices are the engine and stand, then the engineer's extras (procedural engineer,
    // cloth skirt), then the translucent dust and smoke lines, whose alpha is their material's w. The engine and
    // stand's vertices end with the propeller's, from getPropellerVertexStart() to getMeshVertexCount().
    const std::vector<EngineSceneVertex>& build(const EngineSceneState<float>& state,
                                                CFD_simulation* airflow = nullptr);
    std::size_t getMeshVertexCount() const { return meshVertexCount; }
    std::size_t getDustVertexStart() const { return dustVertexStart; }
    std::size_t getPropellerVertexStart() const { return propellerVertexStart; }
    // The last build's propeller at angle zero in the engine block's frame, and the transform that turns it to
    // a state's angle and places it with that state's block pose - for motion-blur sub-frames between builds.
    const std::vector<EngineSceneVertex>& getPropellerVertices() const { return propellerVertices; }
    Matrix getPropellerTransform(const EngineSceneState<float>& state) const;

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
    void buildPropeller(const EngineSceneState<float>& state, std::vector<EngineSceneVertex>& mesh) const;
    void buildDust(const EngineSceneState<float>& state);
    void buildEngineer();
    void buildSkirt();
    void buildCharacter();
    void resetEngineer(EngineSceneModel model, float propellerDiameter_m);
    void dressSkirt();
    void advanceAirflow(float dt, CFD_simulation* airflow);
    void advanceDust(float dt, CFD_simulation* airflow);
    void buildSmoke();
    void advanceSmoke(float dt, const EngineSceneState<float>& state, CFD_simulation* airflow);

    struct Dust {
        std::array<float, 3> position_m;
        float age_s;
        float life_s;
        float spin;
    };
    static constexpr float dustFadeIn_s = 3;
    static constexpr float dustFadeOut_s = 4;

    // A streakline: the puffs from one nozzle, newest first. A smooth tube runs through them, broken where a puff
    // was lost in an obstacle.
    struct SmokePuff {
        std::array<float, 3> position_m;
        float age_s;
        bool joinedToOlder;
        float speed_m_s = 0;   // the air's, which stretches and so thins the line
        float fade_s = 0;      // age weighted by speed: fast air spreads the smoke thin, and it fades sooner
    };
    struct SmokeLine {
        std::array<float, 3> nozzle_m;
        std::vector<SmokePuff> puffs;
        float travel_m = 0;
    };
    static constexpr float smokeLife_s = 3;          // in still air
    static constexpr float smokeFastFade_m_s = 6;    // at this air speed, smoke fades twice as fast
    static float smokeFadeRate(float speed_m_s) { return 1 + std::max(speed_m_s, 0.0f) / smokeFastFade_m_s; }

    EngineSceneState<float> previous;
    bool sampled = false;
    std::array<Plume, 2> plumes{};
    std::optional<EngineerGirl> engineer;
    EngineSceneModel engineerModel = EngineSceneModel::v8;
    float engineerPropellerDiameter_m = 0;
    std::vector<EngineSceneVertex> vertices;
    std::vector<EngineSceneVertex> propellerVertices;
    std::size_t propellerVertexStart = 0, meshVertexCount = 0, dustVertexStart = 0;
    std::vector<Dust> dust;
    float dustSpawnClock = 0;
    std::minstd_rand dustRandom{20250601};
    std::vector<SmokeLine> smoke;
    float smokeCell_m = 0.085f;
    bool wing = true;
    bool smokeLines = true;
    float smokeRakePosition = test_stand::defaultSmokeRakePosition;

    std::unique_ptr<character::Model> avatar;
    std::string avatarName;
    bool clothSkirt = false;
    std::unique_ptr<character::Rig> rig;
    std::unique_ptr<character::EngineerAnimator> animator;
    std::vector<character::Rig::SkinnedVertex> skinned;
    std::vector<CharacterVertex> characterVertices;
};