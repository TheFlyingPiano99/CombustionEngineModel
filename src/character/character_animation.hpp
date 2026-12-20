#pragma once
#include <functional>
#include <map>
#include <string>
#include <vector>
#include "character/character_model.hpp"

namespace character {
    /*
        The avatar's skeleton in motion. Humanoid bones are posed with VRM's normalized rotations: rotations in
        model space about the bone, as if every bone had the identity rest orientation, so a pose means the same
        on any avatar. Node constraints (the twist and roll helper bones) follow the pose as VRMC_node_constraint
        specifies, spring bones swing as VRMC_springBone specifies plus the air flowing past them - drag on the
        hair, and on the avatar's own clothes a blade-element-style model: every cloth segment is a panel of the
        garment's mesh loaded by the local wind - and the mesh is skinned on the CPU with its expression morphs
        applied.
    */
    class Rig {
    public:
        struct SkinnedVertex {
            Vec3 position, normal;
        };
        struct AirForce {
            Vec3 point, force_N;  // model space
        };
        using Wind = std::function<Vec3(const Vec3& modelPoint)>;  // air velocity in model space, m/s

        explicit Rig(const Model& model);

        const Model& model() const { return *avatar; }
        // The avatar's size relative to the avatar the animation was tuned on: rest hips height / 0.908 m.
        float bodyScale() const { return scale; }

        // Rest pose: identity normalized rotations, no hips offset, no expressions.
        void resetPose();
        void setRotation(const std::string& humanBone, const Quat& normalized);
        void setHipsOffset(const Vec3& offset_m) { hipsOffset = offset_m; }
        const Vec3& getHipsOffset() const { return hipsOffset; }
        void setExpression(const std::string& name, float weight);

        // Evaluates the skeleton from the pose and applies the node constraints. Spring bones keep the
        // orientation the last simulation gave them.
        void solve();
        // Advances the spring bones by dt in the wind; their joints settle at the current pose on the first call.
        void simulateSprings(float dt, const Wind& wind, float airDensity_kg_m3 = 1.225f);
        /*
            Ruffles the loose fabric of the avatar's clothes that no spring bone carries (shorts, trousers, a
            loose shirt): every welded garment vertex is a small surface element loaded by the wind at its bone,
            like a panel, and moves along that load by at most its clearance from the body - a few millimetres
            where the fabric is tight, up to 2 cm where it hangs loose - fluttering gently downstream. Spring-bone
            cloth keeps its own swing. This load is not fed back to the airflow.
        */
        void simulateGarments(float dt, const Wind& wind, float airDensity_kg_m3 = 1.225f);
        // Garment vertices kept off the body, and how many of them the wind can ruffle.
        std::size_t garmentVertexCount() const { return garment.size(); }
        std::size_t looseGarmentPointCount() const;
        // Deepest a garment vertex of the skinned mesh sits under the skin of its skinned body (the body's own
        // triangles are the collider); skin() pushes clothes out, so this is 0 for its output.
        float clothPenetration_m(const std::vector<SkinnedVertex>& skinned) const;
        // Clothes are kept this far outside the skin, so the depth buffer never lets skin show through them.
        float clothMargin_m() const { return 0.002f * scale; }

        const Transform& world(int node) const { return worlds.at(node); }
        const Transform& restWorld(int node) const { return restWorlds.at(node); }
        Vec3 position(const std::string& humanBone) const;
        // The bone's normalized world rotation: its posed world orientation relative to its rest orientation.
        Quat normalizedWorld(const std::string& humanBone) const;

        // Skins the mesh in the current pose with the expressions and the garments' wind offsets, then pushes the
        // clothes out of the body: every garment point under (or within clothMargin_m of) the skinned skin mesh
        // is moved out along the skin's normal, whatever the pose, the wind or the avatar's own fit put it there.
        void skin(std::vector<SkinnedVertex>& out) const;

        // Mean air forces on the spring-bone segments (hair, clothes) over the last simulation.
        const std::vector<AirForce>& airForces() const { return forces; }

        /*
            What a spring chain swings: told from the avatar's own tags - the spring's name and its bones' names
            (VRoid's "Skirt", "TopsUpperLeg", "Hair", ...; Japanese names too), then the materials of the
            triangles skinned to it (VRoid's "_CLOTH" / "_HAIR" suffixes).
        */
        enum class SpringKind { hair, cloth, other };

        // One spring segment of the avatar's own clothing as an aerodynamic element: the part of the garment's
        // mesh skinned to the segment's bone, measured in the bind pose. Fabric is so light that its swing
        // follows the balance of the air load and the seams holding it.
        struct ClothPanel {
            int node = -1;
            float area_m2 = 0;
            float flatness = 0;  // |area-weighted normal| / area: 1 for a flat panel, 0 for a closed sleeve
            Vec3 normal;         // area-weighted normal in the bone's rest frame
        };
        const std::vector<ClothPanel>& clothPanels() const { return panels; }
        SpringKind springKind(std::size_t spring) const { return kinds.at(spring); }  // index into model().springs

        // Furthest a cloth segment swings away from where its spring bone would hang: the garment is
        // anchored along its seams, so the wind ruffles it rather than lifting it.
        static constexpr float maxClothSwing_rad = 0.45f;

    private:
        struct SpringState {
            int node = -1, tail = -1;
            const SpringJoint* joint = nullptr;
            const Spring* spring = nullptr;
            Vec3 boneAxis;
            float length = 0;
            Vec3 current, previous;
            int panel = -1;  // into panels, for a cloth segment
        };

        void measureCloth();
        void fitGarments();
        void updateWorld(int node);
        void applyConstraint(const Constraint& constraint);
        Vec3 parentPosition(int node, const Vec3& localTranslation) const;

        const Model* avatar;
        std::vector<int> order;  // parents before children
        std::vector<Transform> locals, worlds, restWorlds;
        std::vector<Quat> normalized;
        std::vector<bool> human;
        std::vector<const Constraint*> constraints;  // shallow before deep
        std::vector<SpringState> springs;
        std::vector<SpringKind> kinds;
        std::vector<ClothPanel> panels;
        // The wind on a garment is sampled once per bone carrying it, at the middle of the fabric it carries.
        struct GarmentBone {
            int node = -1;
            Vec3 local;  // centroid of its garment vertices in the bone's frame
            Vec3 wind;
        };
        // Coincident garment vertices (split at UV seams) move as one point, so the fabric never tears.
        struct GarmentPoint {
            uint32_t vertex = 0;  // bind position of the point
            int bone = -1;        // into garmentBones
            Vec3 normal;          // bind pose
            float area_m2 = 0, amplitude_m = 0;
            Vec3 offset;          // posed, model space
        };
        struct GarmentVertex {
            uint32_t vertex = 0;
            int point = -1;
        };
        // Pushes the garment points of a skinned mesh out of its skinned body.
        void keepClothOutsideBody(std::vector<SkinnedVertex>& out) const;

        std::vector<uint32_t> bodyTriangles;  // the collider: the skin mesh's triangles, 3 vertex indices each
        std::vector<GarmentBone> garmentBones;
        std::vector<GarmentPoint> garmentPoints;
        std::vector<GarmentVertex> garment;
        float garmentClock = 0;
        std::vector<AirForce> forces;
        std::map<std::string, float> expressions;
        Vec3 hipsOffset;
        int hips = -1;
        float scale = 1;
        bool springsSettled = false;
        std::vector<bool> springNode;
    };

    /*
        The engineer's performance on the windy test stand, played on a Rig every frame: a living idle loop -
        breathing, weight shifting from leg to leg, glancing around, blinking - that turns into bracing against
        the slipstream once the propeller's wind at her chest picks up: leaning into it, wider stance, eyes
        narrowed. Only in a strong gale does she raise her hands - one holding her hair, the other pressing the
        front of her skirt down with its palm on her lap. The pose is kept standing on the ground, then the spring
        bones swing in the CFD wind.
    */
    class EngineerAnimator {
    public:
        explicit EngineerAnimator(Rig& rig);

        void update(float dt, const Rig::Wind& wind, float airDensity_kg_m3 = 1.225f);

        // 0 when idle, 1 when fully braced against the wind.
        float brace() const { return braced; }
        // 0 with her arms down, 1 with both hands holding her hair and skirt.
        float reach() const { return reaching; }
        float time() const { return clock; }

    private:
        struct Pose {
            std::map<std::string, Quat> bones;
            Vec3 hips;
        };
        Pose idlePose() const;
        Pose bracePose(const Vec3& windDirection) const;
        void ground();
        Vec3 sampleWind(const Rig::Wind& wind) const;

        Rig& rig;
        float clock = 0;
        float braced = 0;
        float reaching = 0;
        float nextBlink = 1.7f, blinkStart = -1;
        uint32_t random = 0x9E3779B9u;
        Vec3 windDirection{0, 0, -1};
        std::vector<std::pair<int, float>> feetRest;
    };
}
