#include "character/character_model.hpp"
#include <cmath>
#include <cstring>
#include <fstream>
#include <functional>
#include <set>
#include <stdexcept>
#include <nlohmann/json.hpp>

namespace SimulatorSandbox::character {
    namespace {
        using Json = nlohmann::json;

        struct Gltf {
            Json json;
            std::vector<uint8_t> binary;

            const uint8_t* view(int index, std::size_t& size) const {
                const auto& view = json.at("bufferViews").at(index);
                const std::size_t offset = view.value("byteOffset", std::size_t(0));
                size = view.at("byteLength").get<std::size_t>();
                if (view.value("buffer", 0) != 0 || offset + size > binary.size()) {
                    throw std::runtime_error("glTF buffer view outside the binary chunk");
                }
                return binary.data() + offset;
            }

            static int components(const std::string& type) {
                if (type == "SCALAR") return 1;
                if (type == "VEC2") return 2;
                if (type == "VEC3") return 3;
                if (type == "VEC4") return 4;
                if (type == "MAT4") return 16;
                throw std::runtime_error("Unsupported glTF accessor type " + type);
            }

            static int componentSize(int type) {
                switch (type) {
                case 5120: case 5121: return 1;
                case 5122: case 5123: return 2;
                case 5125: case 5126: return 4;
                default: throw std::runtime_error("Unsupported glTF component type");
                }
            }

            static float component(const uint8_t* p, int type, bool normalized) {
                switch (type) {
                case 5126: { float f; std::memcpy(&f, p, 4); return f; }
                case 5125: { uint32_t u; std::memcpy(&u, p, 4); return float(u); }
                case 5123: { uint16_t u; std::memcpy(&u, p, 2); return normalized ? u / 65535.0f : float(u); }
                case 5122: { int16_t s; std::memcpy(&s, p, 2); return normalized ? std::max(s / 32767.0f, -1.0f) : float(s); }
                case 5121: return normalized ? *p / 255.0f : float(*p);
                case 5120: { const auto s = int8_t(*p); return normalized ? std::max(s / 127.0f, -1.0f) : float(s); }
                default: throw std::runtime_error("Unsupported glTF component type");
                }
            }

            // All elements of an accessor as floats, element after element, sparse substitutions applied.
            std::vector<float> floats(int index, int& width) const {
                const auto& accessor = json.at("accessors").at(index);
                width = components(accessor.at("type").get<std::string>());
                const std::size_t count = accessor.at("count").get<std::size_t>();
                const int type = accessor.at("componentType").get<int>();
                const bool normalized = accessor.value("normalized", false);
                std::vector<float> values(count * width, 0.0f);
                if (accessor.contains("bufferView")) {
                    std::size_t size;
                    const uint8_t* data = view(accessor["bufferView"].get<int>(), size);
                    const auto& viewJson = json["bufferViews"][accessor["bufferView"].get<int>()];
                    const std::size_t offset = accessor.value("byteOffset", std::size_t(0));
                    const std::size_t element = std::size_t(width) * componentSize(type);
                    const std::size_t stride = viewJson.value("byteStride", element);
                    if (count && offset + (count - 1) * stride + element > size) {
                        throw std::runtime_error("glTF accessor outside its buffer view");
                    }
                    for (std::size_t i = 0; i < count; ++i) {
                        for (int c = 0; c < width; ++c) {
                            values[i * width + c] = component(data + offset + i * stride + c * componentSize(type),
                                                              type, normalized);
                        }
                    }
                }
                if (accessor.contains("sparse")) {
                    const auto& sparse = accessor["sparse"];
                    const std::size_t n = sparse.at("count").get<std::size_t>();
                    std::size_t indexSize, valueSize;
                    const auto& indices = sparse.at("indices");
                    const auto& replacements = sparse.at("values");
                    const int indexType = indices.at("componentType").get<int>();
                    const uint8_t* indexData = view(indices.at("bufferView").get<int>(), indexSize)
                                               + indices.value("byteOffset", std::size_t(0));
                    const uint8_t* valueData = view(replacements.at("bufferView").get<int>(), valueSize)
                                               + replacements.value("byteOffset", std::size_t(0));
                    for (std::size_t i = 0; i < n; ++i) {
                        const auto target = std::size_t(component(indexData + i * componentSize(indexType), indexType, false));
                        if (target >= count) {
                            throw std::runtime_error("glTF sparse index out of range");
                        }
                        for (int c = 0; c < width; ++c) {
                            values[target * width + c] = component(
                                valueData + (i * width + c) * componentSize(type), type, normalized);
                        }
                    }
                }
                return values;
            }

            std::vector<uint32_t> integers(int index) const {
                int width;
                const auto values = floats(index, width);
                std::vector<uint32_t> result(values.size());
                for (std::size_t i = 0; i < values.size(); ++i) {
                    result[i] = uint32_t(values[i]);
                }
                return result;
            }
        };

        Gltf readGlb(const std::filesystem::path& path) {
            std::ifstream input(path, std::ios::binary);
            if (!input) {
                throw std::runtime_error("Cannot open character model " + path.string());
            }
            std::vector<uint8_t> file((std::istreambuf_iterator<char>(input)), std::istreambuf_iterator<char>());
            const auto word = [&](std::size_t offset) {
                uint32_t value;
                if (offset + 4 > file.size()) {
                    throw std::runtime_error("Truncated binary glTF");
                }
                std::memcpy(&value, file.data() + offset, 4);
                return value;
            };
            if (word(0) != 0x46546C67u || word(4) != 2) {
                throw std::runtime_error(path.string() + " is not a binary glTF 2.0 file");
            }
            Gltf gltf;
            std::size_t offset = 12;
            while (offset + 8 <= file.size()) {
                const uint32_t length = word(offset), type = word(offset + 4);
                if (offset + 8 + length > file.size()) {
                    throw std::runtime_error("Truncated binary glTF chunk");
                }
                const auto begin = file.begin() + std::ptrdiff_t(offset + 8);
                if (type == 0x4E4F534Au) {
                    gltf.json = Json::parse(begin, begin + length);
                } else if (type == 0x004E4942u) {
                    gltf.binary.assign(begin, begin + length);
                }
                offset += 8 + ((length + 3) & ~3u);
            }
            if (gltf.json.is_null()) {
                throw std::runtime_error("Binary glTF without a JSON chunk");
            }
            return gltf;
        }

        Vec3 vec3(const Json& j, Vec3 fallback = {}) {
            return j.is_array() && j.size() >= 3 ? Vec3{j[0].get<float>(), j[1].get<float>(), j[2].get<float>()} : fallback;
        }

        Vec3 axis(const std::string& name) {
            if (name == "PositiveX" || name == "X") return {1, 0, 0};
            if (name == "NegativeX") return {-1, 0, 0};
            if (name == "PositiveY" || name == "Y") return {0, 1, 0};
            if (name == "NegativeY") return {0, -1, 0};
            if (name == "PositiveZ" || name == "Z") return {0, 0, 1};
            if (name == "NegativeZ") return {0, 0, -1};
            throw std::runtime_error("Unknown VRM constraint axis " + name);
        }

        int textureSource(const Json& json, int texture) {
            const auto& textures = json.value("textures", Json::array());
            return texture >= 0 && std::size_t(texture) < textures.size() ? textures[texture].value("source", -1) : -1;
        }

        int textureImage(const Json& json, const Json& textureInfo) {
            if (!textureInfo.is_object() || !textureInfo.contains("index")) {
                return -1;
            }
            return textureSource(json, textureInfo["index"].get<int>());
        }

        // VRM 0.x writes vectors as {"x", "y", "z"} objects.
        Vec3 object3(const Json& j, Vec3 fallback = {}) {
            return j.is_object() ? Vec3{j.value("x", fallback.x), j.value("y", fallback.y), j.value("z", fallback.z)} : fallback;
        }

        float srgbToLinear(float c) {
            return c <= 0.04045f ? c / 12.92f : std::pow((c + 0.055f) / 1.055f, 2.4f);
        }

        /*
            VRM 0.x avatars face -Z. Turning the whole model half a turn about Y, S = diag(-1, 1, -1), makes it
            face +Z like VRM 1.0: points and directions become S p, node rotations S q S, inverse binds S M S.
        */
        Vec3 turned(const Vec3& v) { return {-v.x, v.y, -v.z}; }

        void turnAround(Model& model) {
            for (auto& node : model.nodes) {
                node.rest.translation = turned(node.rest.translation);
                const Quat q = node.rest.rotation;
                node.rest.rotation = {-q.x, q.y, -q.z, q.w};
            }
            for (auto& vertex : model.vertices) {
                vertex.position = turned(vertex.position);
                vertex.normal = turned(vertex.normal);
            }
            for (auto& morph : model.morphs) {
                for (auto& delta : morph.positionDeltas) delta = turned(delta);
                for (auto& delta : morph.normalDeltas) delta = turned(delta);
            }
            constexpr float sign[] = {-1, 1, -1, 1};
            for (auto& joint : model.joints) {
                for (int column = 0; column < 4; ++column) {
                    for (int row = 0; row < 4; ++row) {
                        joint.inverseBind.m[column * 4 + row] *= sign[row] * sign[column];
                    }
                }
            }
        }

        // VRM 0.x expression presets under their VRM 1.0 names.
        std::string expressionName(const Json& group) {
            static const std::map<std::string, std::string> presets{
                {"joy", "happy"}, {"angry", "angry"}, {"sorrow", "sad"}, {"fun", "relaxed"}, {"a", "aa"},
                {"i", "ih"}, {"u", "ou"}, {"e", "ee"}, {"o", "oh"}, {"blink", "blink"}, {"blink_l", "blinkLeft"},
                {"blink_r", "blinkRight"}, {"lookup", "lookUp"}, {"lookdown", "lookDown"}, {"lookleft", "lookLeft"},
                {"lookright", "lookRight"}, {"neutral", "neutral"}};
            const auto found = presets.find(group.value("presetName", "unknown"));
            return found != presets.end() ? found->second : group.value("name", "");
        }

        // VRM 0.x thumbs start one bone further out than VRM 1.0's.
        std::string humanBoneName(std::string bone) {
            for (const char* side : {"left", "right"}) {
                const std::string thumb = std::string(side) + "Thumb";
                if (bone == thumb + "Proximal") return thumb + "Metacarpal";
                if (bone == thumb + "Intermediate") return thumb + "Proximal";
            }
            return bone;
        }

        /*
            The VRM 0.x extension: meta, humanoid, blend shape groups, MToon material properties and secondary
            animation, read into the VRM 1.0 structures of the model, which has already been turned around.
        */
        void readVrm0(const Json& json, const Json& vrm, Model& model,
                      std::map<int, std::vector<std::vector<int>>>& meshMorphs) {
            const auto& meta = vrm.value("meta", Json::object());
            model.title = meta.value("title", "");
            model.authors = meta.value("author", "");
            model.licence = meta.value("otherLicenseUrl", "");
            if (model.licence.empty()) {
                model.licence = meta.value("licenseName", "");
            }
            for (const auto& bone : vrm.value("humanoid", Json::object()).value("humanBones", Json::array())) {
                if (bone.contains("bone") && bone.contains("node")) {
                    model.humanBones[humanBoneName(bone["bone"].get<std::string>())] = bone["node"].get<int>();
                }
            }

            for (const auto& group : vrm.value("blendShapeMaster", Json::object()).value("blendShapeGroups", Json::array())) {
                Expression result;
                for (const auto& bind : group.value("binds", Json::array())) {
                    const int index = bind.value("index", -1);
                    const auto found = meshMorphs.find(bind.value("mesh", -1));
                    if (found == meshMorphs.end()) {
                        continue;
                    }
                    for (const auto& primitiveTargets : found->second) {
                        if (index >= 0 && index < int(primitiveTargets.size())) {
                            result.morphs.emplace_back(primitiveTargets[index], bind.value("weight", 100.0f) / 100);
                        }
                    }
                }
                if (const std::string name = expressionName(group); !name.empty()) {
                    model.expressions[name] = std::move(result);
                }
            }

            const auto& properties = vrm.value("materialProperties", Json::array());
            for (std::size_t i = 0; i < model.materials.size(); ++i) {
                Material& material = model.materials[i];
                const Json* match = i < properties.size() && properties[i].value("name", "") == material.name
                                        ? &properties[i] : nullptr;
                for (std::size_t k = 0; !match && k < properties.size(); ++k) {
                    if (properties[k].value("name", "") == material.name) {
                        match = &properties[k];
                    }
                }
                if (!match || match->value("shader", "").find("MToon") == std::string::npos) {
                    continue;
                }
                const auto& floats = match->value("floatProperties", Json::object());
                const auto& vectors = match->value("vectorProperties", Json::object());
                const auto& textures = match->value("textureProperties", Json::object());
                const auto color = [&](const char* name, std::array<float, 4> fallback) {
                    if (vectors.contains(name) && vectors[name].size() >= 3) {
                        for (int c = 0; c < 3; ++c) fallback[c] = srgbToLinear(vectors[name][c].get<float>());
                        if (vectors[name].size() >= 4) fallback[3] = vectors[name][3].get<float>();
                    }
                    return fallback;
                };
                const auto image = [&](const char* name) {
                    return textures.contains(name) ? textureSource(json, textures[name].get<int>()) : -1;
                };
                material.baseColor = color("_Color", {1, 1, 1, 1});
                const auto shade = color("_ShadeColor", {1, 1, 1, 1});
                const auto emission = color("_EmissionColor", {0, 0, 0, 1});
                const auto outline = color("_OutlineColor", {0, 0, 0, 1});
                material.shadeColor = {shade[0], shade[1], shade[2]};
                material.emissive = {emission[0], emission[1], emission[2]};
                material.outlineColor = {outline[0], outline[1], outline[2]};
                if (const int base = image("_MainTex"); base >= 0) material.baseImage = base;
                material.shadeImage = image("_ShadeTexture");
                material.emissiveImage = image("_EmissionMap");
                // MToon 0.x steps the light at smoothstep(shift, shift + 1 - toony, N.L); 1.0 at
                // linearstep(-1 + toony, 1 - toony, N.L + shift). Same centre and width:
                const float toony = floats.value("_ShadeToony", 0.9f), shift = floats.value("_ShadeShift", 0.0f);
                material.shadingToony = (1 + toony) / 2;
                material.shadingShift = -(shift + (1 - toony) / 2);
                material.outlineWidth_m = floats.value("_OutlineWidthMode", 0.0f) > 0.5f
                                              ? 0.01f * floats.value("_OutlineWidth", 0.0f) : 0.0f;  // centimetres
                material.doubleSided = floats.value("_CullMode", 2.0f) < 0.5f;
            }

            // Secondary animation: every listed bone roots a chain down its first children; side branches start
            // chains of their own, and each leaf gets the 7 cm tail UniVRM gives it.
            const auto& secondary = vrm.value("secondaryAnimation", Json::object());
            std::vector<std::vector<int>> groupColliders;
            std::set<int> claimed;  // a bone swings in one chain only
            for (const auto& group : secondary.value("colliderGroups", Json::array())) {
                std::vector<int> ids;
                for (const auto& c : group.value("colliders", Json::array())) {
                    Collider collider;
                    collider.node = group.at("node").get<int>();
                    // Offsets are in Unity's left-handed axes (z reversed), then turned around.
                    const Vec3 offset = object3(c.value("offset", Json()));
                    collider.offset = {-offset.x, offset.y, offset.z};
                    collider.radius = c.value("radius", 0.0f);
                    ids.push_back(int(model.colliders.size()));
                    model.colliders.push_back(collider);
                }
                groupColliders.push_back(std::move(ids));
            }
            for (const auto& group : secondary.value("boneGroups", Json::array())) {
                SpringJoint params;
                params.stiffness = group.value("stiffiness", 1.0f);  // sic, VRM 0.x's spelling
                params.dragForce = group.value("dragForce", 0.4f);
                params.gravityPower = group.value("gravityPower", 0.0f);
                params.hitRadius = group.value("hitRadius", 0.02f);
                const Vec3 gravity = object3(group.value("gravityDir", Json()), {0, -1, 0});
                params.gravityDirection = normalize(Vec3{-gravity.x, gravity.y, gravity.z}, {0, -1, 0});
                std::vector<int> colliders;
                for (const auto& index : group.value("colliderGroups", Json::array())) {
                    const int g = index.get<int>();
                    if (g >= 0 && std::size_t(g) < groupColliders.size()) {
                        colliders.insert(colliders.end(), groupColliders[g].begin(), groupColliders[g].end());
                    }
                }
                const std::string name = group.value("comment", "");
                const std::function<void(int)> chain = [&](int start) {
                    Spring spring;
                    spring.name = name;
                    spring.colliders = colliders;
                    for (int node = start; claimed.insert(node).second;) {
                        SpringJoint joint = params;
                        joint.node = node;
                        spring.joints.push_back(joint);
                        const std::vector<int> children = model.nodes[node].children;
                        if (children.empty()) {
                            const Node& leaf = model.nodes[node];
                            Node tail;
                            tail.name = leaf.name + "_end";
                            tail.parent = node;
                            tail.rest.translation =
                                normalize(leaf.rest.rotation.conjugate() * leaf.rest.translation, {0, -1, 0}) * 0.07f;
                            joint.node = int(model.nodes.size());
                            model.nodes[node].children.push_back(joint.node);
                            model.nodes.push_back(tail);
                            spring.joints.push_back(joint);
                            break;
                        }
                        for (std::size_t k = 1; k < children.size(); ++k) {
                            chain(children[k]);
                        }
                        node = children.front();
                    }
                    if (spring.joints.size() >= 2) {
                        model.springs.push_back(std::move(spring));
                    }
                };
                for (const auto& bone : group.value("bones", Json::array())) {
                    const int root = bone.get<int>();
                    if (root >= 0 && std::size_t(root) < model.nodes.size()) {
                        chain(root);
                    }
                }
            }
        }
    }

    Model Model::load(const std::filesystem::path& path) {
        const Gltf gltf = readGlb(path);
        const Json& json = gltf.json;
        const auto& extensions = json.value("extensions", Json::object());
        if (!extensions.contains("VRMC_vrm") && !extensions.contains("VRM")) {
            throw std::runtime_error(path.string() + " is not a VRM avatar (neither VRM 1.0 nor 0.x)");
        }
        Model model;
        model.vrmVersion = extensions.contains("VRMC_vrm") ? 1 : 0;

        const auto& nodes = json.at("nodes");
        model.nodes.resize(nodes.size());
        for (std::size_t i = 0; i < nodes.size(); ++i) {
            const auto& n = nodes[i];
            Node& node = model.nodes[i];
            node.name = n.value("name", "");
            if (n.contains("matrix")) {
                throw std::runtime_error("Character nodes with matrices are not supported");
            }
            node.rest.translation = vec3(n.value("translation", Json()));
            if (n.contains("rotation")) {
                const auto& r = n["rotation"];
                node.rest.rotation = normalize(Quat{r[0].get<float>(), r[1].get<float>(), r[2].get<float>(), r[3].get<float>()});
            }
            for (const auto& child : n.value("children", Json::array())) {
                node.children.push_back(child.get<int>());
            }
        }
        for (std::size_t i = 0; i < model.nodes.size(); ++i) {
            for (const int child : model.nodes[i].children) {
                model.nodes.at(child).parent = int(i);
            }
        }

        for (const auto& image : json.value("images", Json::array())) {
            Image result;
            result.mimeType = image.value("mimeType", "");
            if (image.contains("bufferView")) {
                std::size_t size;
                const uint8_t* data = gltf.view(image["bufferView"].get<int>(), size);
                result.bytes.assign(data, data + size);
            }
            model.images.push_back(std::move(result));
        }

        for (const auto& m : json.value("materials", Json::array())) {
            Material material;
            material.name = m.value("name", "");
            material.doubleSided = m.value("doubleSided", false);
            const auto& pbr = m.value("pbrMetallicRoughness", Json::object());
            if (pbr.contains("baseColorFactor")) {
                for (int c = 0; c < 4; ++c) {
                    material.baseColor[c] = pbr["baseColorFactor"][c].get<float>();
                }
            }
            material.baseImage = textureImage(json, pbr.value("baseColorTexture", Json()));
            const Vec3 emissive = vec3(m.value("emissiveFactor", Json()));
            material.emissive = {emissive.x, emissive.y, emissive.z};
            material.emissiveImage = textureImage(json, m.value("emissiveTexture", Json()));
            const auto& mtoon = m.value("extensions", Json::object()).value("VRMC_materials_mtoon", Json::object());
            if (!mtoon.empty()) {
                const Vec3 shade = vec3(mtoon.value("shadeColorFactor", Json()), {1, 1, 1});
                material.shadeColor = {shade.x, shade.y, shade.z};
                material.shadeImage = textureImage(json, mtoon.value("shadeMultiplyTexture", Json()));
                material.shadingToony = mtoon.value("shadingToonyFactor", 0.9f);
                material.shadingShift = mtoon.value("shadingShiftFactor", 0.0f);
                if (mtoon.value("outlineWidthMode", "none") != "none") {
                    material.outlineWidth_m = mtoon.value("outlineWidthFactor", 0.0f);
                    const Vec3 outline = vec3(mtoon.value("outlineColorFactor", Json()));
                    material.outlineColor = {outline.x, outline.y, outline.z};
                }
            }
            model.materials.push_back(material);
        }

        // Joint tables: one block per skin, and one rigid joint per node carrying an unskinned mesh.
        std::vector<int> skinJointBase;
        for (const auto& skin : json.value("skins", Json::array())) {
            skinJointBase.push_back(int(model.joints.size()));
            const auto& joints = skin.at("joints");
            std::vector<float> inverseBinds;
            if (skin.contains("inverseBindMatrices")) {
                int width;
                inverseBinds = gltf.floats(skin["inverseBindMatrices"].get<int>(), width);
            }
            for (std::size_t k = 0; k < joints.size(); ++k) {
                Joint joint;
                joint.node = joints[k].get<int>();
                if (inverseBinds.size() >= (k + 1) * 16) {
                    std::copy_n(inverseBinds.begin() + std::ptrdiff_t(k * 16), 16, joint.inverseBind.m.begin());
                }
                model.joints.push_back(joint);
            }
        }

        // Morph targets of each mesh, for the expressions' (node, index) bindings.
        std::map<int, std::vector<std::vector<int>>> meshMorphs;  // mesh -> per primitive -> target ids
        const auto& meshes = json.value("meshes", Json::array());
        for (std::size_t n = 0; n < nodes.size(); ++n) {
            if (!nodes[n].contains("mesh")) {
                continue;
            }
            const int meshIndex = nodes[n]["mesh"].get<int>();
            const int skin = nodes[n].value("skin", -1);
            int rigidJoint = -1;
            if (skin < 0) {
                rigidJoint = int(model.joints.size());
                model.joints.push_back({int(n), Mat4{}});
            }
            auto& morphIds = meshMorphs[meshIndex];
            for (const auto& primitive : meshes.at(meshIndex).at("primitives")) {
                if (primitive.value("mode", 4) != 4) {
                    continue;
                }
                const auto& attributes = primitive.at("attributes");
                int width;
                const auto positions = gltf.floats(attributes.at("POSITION").get<int>(), width);
                const std::size_t count = positions.size() / 3;
                std::vector<float> normals, uvs, joints, weights;
                if (attributes.contains("NORMAL")) normals = gltf.floats(attributes["NORMAL"].get<int>(), width);
                if (attributes.contains("TEXCOORD_0")) uvs = gltf.floats(attributes["TEXCOORD_0"].get<int>(), width);
                int jointWidth = 4, weightWidth = 4;
                if (skin >= 0 && attributes.contains("JOINTS_0") && attributes.contains("WEIGHTS_0")) {
                    joints = gltf.floats(attributes["JOINTS_0"].get<int>(), jointWidth);
                    weights = gltf.floats(attributes["WEIGHTS_0"].get<int>(), weightWidth);
                }
                const auto base = uint32_t(model.vertices.size());
                for (std::size_t i = 0; i < count; ++i) {
                    Vertex v;
                    v.position = {positions[3 * i], positions[3 * i + 1], positions[3 * i + 2]};
                    if (normals.size() >= 3 * (i + 1)) v.normal = {normals[3 * i], normals[3 * i + 1], normals[3 * i + 2]};
                    if (uvs.size() >= 2 * (i + 1)) {
                        v.u = uvs[2 * i];
                        v.v = uvs[2 * i + 1];
                    }
                    if (rigidJoint >= 0 || joints.empty()) {
                        v.joints = {uint16_t(rigidJoint >= 0 ? rigidJoint : skinJointBase.at(skin)), 0, 0, 0};
                        v.weights = {1, 0, 0, 0};
                    } else {
                        float total = 0;
                        for (int k = 0; k < 4; ++k) {
                            v.joints[k] = uint16_t(skinJointBase.at(skin) + int(joints[i * jointWidth + k]));
                            v.weights[k] = weights[i * weightWidth + k];
                            total += v.weights[k];
                        }
                        for (float& w : v.weights) {
                            w = total > 0 ? w / total : 0.25f;
                        }
                    }
                    model.vertices.push_back(v);
                }
                Primitive result;
                result.material = primitive.value("material", -1);
                result.firstIndex = uint32_t(model.indices.size());
                if (primitive.contains("indices")) {
                    for (const uint32_t index : gltf.integers(primitive["indices"].get<int>())) {
                        if (index >= count) {
                            throw std::runtime_error("glTF index out of range");
                        }
                        model.indices.push_back(base + index);
                    }
                } else {
                    for (uint32_t i = 0; i < count; ++i) model.indices.push_back(base + i);
                }
                result.indexCount = uint32_t(model.indices.size()) - result.firstIndex;
                model.primitives.push_back(result);

                std::vector<int> targets;
                for (const auto& target : primitive.value("targets", Json::array())) {
                    MorphTarget morph;
                    std::vector<float> dp, dn;
                    if (target.contains("POSITION")) dp = gltf.floats(target["POSITION"].get<int>(), width);
                    if (target.contains("NORMAL")) dn = gltf.floats(target["NORMAL"].get<int>(), width);
                    for (std::size_t i = 0; i < count; ++i) {
                        const Vec3 p = dp.size() >= 3 * (i + 1) ? Vec3{dp[3 * i], dp[3 * i + 1], dp[3 * i + 2]} : Vec3{};
                        const Vec3 q = dn.size() >= 3 * (i + 1) ? Vec3{dn[3 * i], dn[3 * i + 1], dn[3 * i + 2]} : Vec3{};
                        if (dot(p, p) > 1e-14f || dot(q, q) > 1e-14f) {
                            morph.vertices.push_back(base + uint32_t(i));
                            morph.positionDeltas.push_back(p);
                            morph.normalDeltas.push_back(q);
                        }
                    }
                    targets.push_back(int(model.morphs.size()));
                    model.morphs.push_back(std::move(morph));
                }
                morphIds.push_back(std::move(targets));
            }
        }

        if (model.vrmVersion == 0) {
            turnAround(model);
            readVrm0(json, extensions["VRM"], model, meshMorphs);
            if (model.bone("hips") < 0) {
                throw std::runtime_error(path.string() + " has no humanoid hips bone");
            }
            return model;
        }

        const auto& vrm = extensions["VRMC_vrm"];
        const auto& meta = vrm.value("meta", Json::object());
        model.title = meta.value("name", "");
        for (const auto& author : meta.value("authors", Json::array())) {
            model.authors += (model.authors.empty() ? "" : ", ") + author.get<std::string>();
        }
        model.licence = meta.value("licenseUrl", "");
        // items() borrows the JSON object. Keep it alive on toolchains without
        // C++23 lifetime extension for temporaries in range expressions.
        const auto bones = vrm.value("humanoid", Json::object()).value("humanBones", Json::object());
        for (const auto& [name, bone] : bones.items()) {
            model.humanBones[name] = bone.at("node").get<int>();
        }
        const auto& expressions = vrm.value("expressions", Json::object());
        for (const char* group : {"preset", "custom"}) {
            const auto entries = expressions.value(group, Json::object());
            for (const auto& [name, expression] : entries.items()) {
                Expression result;
                for (const auto& bind : expression.value("morphTargetBinds", Json::array())) {
                    const auto& node = nodes.at(bind.at("node").get<int>());
                    if (!node.contains("mesh")) {
                        continue;
                    }
                    const int index = bind.at("index").get<int>();
                    for (const auto& primitiveTargets : meshMorphs[node["mesh"].get<int>()]) {
                        if (index >= 0 && index < int(primitiveTargets.size())) {
                            result.morphs.emplace_back(primitiveTargets[index], bind.value("weight", 1.0f));
                        }
                    }
                }
                model.expressions[name] = std::move(result);
            }
        }

        for (std::size_t n = 0; n < nodes.size(); ++n) {
            const auto& nodeExtensions = nodes[n].value("extensions", Json::object());
            if (!nodeExtensions.contains("VRMC_node_constraint")) {
                continue;
            }
            const auto& constraint = nodeExtensions["VRMC_node_constraint"].at("constraint");
            Constraint result;
            result.node = int(n);
            if (constraint.contains("aim")) {
                result.kind = Constraint::Kind::aim;
                result.axis = axis(constraint["aim"].at("aimAxis").get<std::string>());
                result.source = constraint["aim"].at("source").get<int>();
                result.weight = constraint["aim"].value("weight", 1.0f);
            } else if (constraint.contains("roll")) {
                result.kind = Constraint::Kind::roll;
                result.axis = axis(constraint["roll"].at("rollAxis").get<std::string>());
                result.source = constraint["roll"].at("source").get<int>();
                result.weight = constraint["roll"].value("weight", 1.0f);
            } else {
                continue;  // rotation constraints are not used by the avatar
            }
            model.constraints.push_back(result);
        }

        if (extensions.contains("VRMC_springBone")) {
            const auto& springBone = extensions["VRMC_springBone"];
            for (const auto& c : springBone.value("colliders", Json::array())) {
                Collider collider;
                collider.node = c.at("node").get<int>();
                const auto& shape = c.at("shape");
                if (shape.contains("capsule")) {
                    collider.capsule = true;
                    collider.offset = vec3(shape["capsule"].value("offset", Json()));
                    collider.tail = vec3(shape["capsule"].value("tail", Json()));
                    collider.radius = shape["capsule"].value("radius", 0.0f);
                } else {
                    collider.offset = vec3(shape.at("sphere").value("offset", Json()));
                    collider.radius = shape["sphere"].value("radius", 0.0f);
                }
                model.colliders.push_back(collider);
            }
            const auto& groups = springBone.value("colliderGroups", Json::array());
            for (const auto& s : springBone.value("springs", Json::array())) {
                Spring spring;
                spring.name = s.value("name", "");
                for (const auto& j : s.at("joints")) {
                    SpringJoint joint;
                    joint.node = j.at("node").get<int>();
                    joint.hitRadius = j.value("hitRadius", 0.0f);
                    joint.stiffness = j.value("stiffness", 1.0f);
                    joint.dragForce = j.value("dragForce", 0.5f);
                    joint.gravityPower = j.value("gravityPower", 0.0f);
                    joint.gravityDirection = vec3(j.value("gravityDir", Json()), {0, -1, 0});
                    spring.joints.push_back(joint);
                }
                for (const auto& group : s.value("colliderGroups", Json::array())) {
                    for (const auto& collider : groups.at(group.get<int>()).at("colliders")) {
                        spring.colliders.push_back(collider.get<int>());
                    }
                }
                model.springs.push_back(std::move(spring));
            }
        }
        if (model.bone("hips") < 0) {
            throw std::runtime_error(path.string() + " has no humanoid hips bone");
        }
        return model;
    }
}
