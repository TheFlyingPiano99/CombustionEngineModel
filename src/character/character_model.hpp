#pragma once
#include <cstdint>
#include <filesystem>
#include <map>
#include <string>
#include <vector>
#include "character/character_math.hpp"

namespace SimulatorSandbox {

/*
    A VRM avatar read from its binary glTF (.vrm/.glb): skeleton, skinned meshes flattened into one vertex
    and index array, morph targets, MToon materials with their encoded images, and the VRM extensions the rig
    animates - humanoid bones, expressions, node constraints and spring bones. Both VRM 1.0 (VRMC_*) and VRM 0.x
    ("VRM") avatars load into the VRM 1.0 structures; a 0.x avatar is turned around to face +Z. Model space is
    glTF's: metres, Y up, the avatar facing +Z with her left hand toward +X.
*/
namespace character {
    struct Node {
        std::string name;
        int parent = -1;
        std::vector<int> children;
        Transform rest;
    };

    // Every vertex is skinned: an unskinned mesh is bound fully to its node.
    struct Vertex {
        Vec3 position, normal;
        float u = 0, v = 0;
        std::array<uint16_t, 4> joints{};
        std::array<float, 4> weights{};
    };

    struct Joint {
        int node = -1;
        Mat4 inverseBind;
    };

    struct MorphTarget {
        std::vector<uint32_t> vertices;
        std::vector<Vec3> positionDeltas, normalDeltas;
    };

    struct Primitive {
        int material = -1;
        uint32_t firstIndex = 0, indexCount = 0;
    };

    struct Material {
        std::string name;
        std::array<float, 4> baseColor{1, 1, 1, 1};
        std::array<float, 3> shadeColor{1, 1, 1};
        std::array<float, 3> emissive{0, 0, 0};
        std::array<float, 3> outlineColor{0, 0, 0};
        int baseImage = -1, shadeImage = -1, emissiveImage = -1;
        float shadingToony = 0.9f, shadingShift = 0, outlineWidth_m = 0;
        bool doubleSided = false;
    };

    struct Image {
        std::string mimeType;
        std::vector<uint8_t> bytes;
    };

    struct Expression {
        std::vector<std::pair<int, float>> morphs;  // morph target and its weight at full expression
    };

    struct Constraint {
        enum class Kind { aim, roll };
        Kind kind = Kind::aim;
        int node = -1, source = -1;
        float weight = 1;
        Vec3 axis;  // aim axis of the node, or roll axis
    };

    struct Collider {
        int node = -1;
        bool capsule = false;
        Vec3 offset, tail;
        float radius = 0;
    };

    struct SpringJoint {
        int node = -1;
        float hitRadius = 0, stiffness = 1, dragForce = 0.5f, gravityPower = 0;
        Vec3 gravityDirection{0, -1, 0};
    };

    struct Spring {
        std::string name;
        std::vector<SpringJoint> joints;
        std::vector<int> colliders;
    };

    struct Model {
        std::vector<Node> nodes;
        std::vector<Vertex> vertices;
        std::vector<uint32_t> indices;
        std::vector<Primitive> primitives;
        std::vector<Joint> joints;
        std::vector<MorphTarget> morphs;
        std::vector<Material> materials;
        std::vector<Image> images;
        std::map<std::string, int> humanBones;
        std::map<std::string, Expression> expressions;
        std::vector<Constraint> constraints;
        std::vector<Collider> colliders;
        std::vector<Spring> springs;
        std::string title, authors, licence;
        int vrmVersion = 1;  // 0 for VRM 0.x

        // Throws std::runtime_error on a file that is not a readable VRM binary glTF with humanoid hips.
        static Model load(const std::filesystem::path& path);

        int bone(const std::string& humanBone) const {
            const auto found = humanBones.find(humanBone);
            return found == humanBones.end() ? -1 : found->second;
        }
    };
}

} // namespace SimulatorSandbox
