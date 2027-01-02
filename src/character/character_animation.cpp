#include "character/character_animation.hpp"
#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <initializer_list>
#include <limits>
#include <numbers>
#include <stdexcept>
#include <string>
#include <tuple>

namespace SimulatorSandbox::character {
    namespace {
        constexpr float tau = 2 * std::numbers::pi_v<float>;
        constexpr float springStep_s = 1.0f / 60;
        constexpr float hairWindResponse = 0.012f;  // spring-bone tail displacement per step per (m/s)^2 * s
        constexpr float hairDragCoefficient = 1.1f;

        Vec3 closestOnSegment(const Vec3& p, const Vec3& a, const Vec3& b) {
            const Vec3 ab = b - a;
            const float l2 = dot(ab, ab);
            const float t = l2 > 1e-12f ? std::clamp(dot(p - a, ab) / l2, 0.0f, 1.0f) : 0.0f;
            return a + ab * t;
        }

        float smoothstep(float edge0, float edge1, float x) {
            const float t = std::clamp((x - edge0) / (edge1 - edge0), 0.0f, 1.0f);
            return t * t * (3 - 2 * t);
        }

        // Barycentric weights of the point of triangle abc closest to p (Ericson, Real-Time Collision Detection).
        std::array<float, 3> closestOnTriangle(const Vec3& p, const Vec3& a, const Vec3& b, const Vec3& c) {
            const Vec3 ab = b - a, ac = c - a, ap = p - a;
            const float d1 = dot(ab, ap), d2 = dot(ac, ap);
            if (d1 <= 0 && d2 <= 0) {
                return {1, 0, 0};
            }
            const Vec3 bp = p - b;
            const float d3 = dot(ab, bp), d4 = dot(ac, bp);
            if (d3 >= 0 && d4 <= d3) {
                return {0, 1, 0};
            }
            const float vc = d1 * d4 - d3 * d2;
            if (vc <= 0 && d1 >= 0 && d3 <= 0) {
                const float v = d1 / (d1 - d3);
                return {1 - v, v, 0};
            }
            const Vec3 cp = p - c;
            const float d5 = dot(ab, cp), d6 = dot(ac, cp);
            if (d6 >= 0 && d5 <= d6) {
                return {0, 0, 1};
            }
            const float vb = d5 * d2 - d1 * d6;
            if (vb <= 0 && d2 >= 0 && d6 <= 0) {
                const float w = d2 / (d2 - d6);
                return {1 - w, 0, w};
            }
            const float va = d3 * d6 - d5 * d4;
            if (va <= 0 && d4 - d3 >= 0 && d5 - d6 >= 0) {
                const float w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
                return {0, 1 - w, w};
            }
            const float denominator = 1 / (va + vb + vc);
            const float v = vb * denominator, w = vc * denominator;
            return {1 - v - w, v, w};
        }

        /*
            The body's collider: its own skin triangles, as skinned in the current pose, binned in a uniform grid
            of cells twice as wide as the reach of a query, so the skin nearest a point lies in the 8 cells around it.
        */
        class SkinCollider {
        public:
            struct Contact {
                Vec3 point, normal;  // the skin's smooth outward normal there
                float distance = std::numeric_limits<float>::infinity();
                float height = 0;    // signed along the normal: negative under the skin
            };

            // Binned are the triangles reaching into the box from low to high (where the clothes are).
            SkinCollider(const std::vector<uint32_t>& triangles, const std::vector<Rig::SkinnedVertex>& mesh, float reach,
                         const Vec3& low, const Vec3& high)
                : triangles(triangles), mesh(mesh), reach(reach), cell(2 * reach), buffers(scratch()), start(buffers.start),
                  binned(buffers.binned), bounds(buffers.bounds) {
                // Triangles counting-sorted into a hash table of cells; a hash collision only adds candidates.
                auto& entries = buffers.entries;  // bucket, triangle
                entries.clear();
                bounds.resize(triangles.size() / 3);
                for (uint32_t t = 0; t + 3 <= triangles.size(); t += 3) {
                    const Vec3& a = mesh[triangles[t]].position;
                    const Vec3& b = mesh[triangles[t + 1]].position;
                    const Vec3& c = mesh[triangles[t + 2]].position;
                    const Vec3 lo{std::min({a.x, b.x, c.x}), std::min({a.y, b.y, c.y}), std::min({a.z, b.z, c.z})};
                    const Vec3 hi{std::max({a.x, b.x, c.x}), std::max({a.y, b.y, c.y}), std::max({a.z, b.z, c.z})};
                    if (hi.x < low.x - reach || hi.y < low.y - reach || hi.z < low.z - reach || lo.x > high.x + reach
                        || lo.y > high.y + reach || lo.z > high.z + reach || !(dot(cross(b - a, c - a), cross(b - a, c - a)) > 1e-24f)) {
                        continue;
                    }
                    const Vec3 centre = (a + b + c) * (1.0f / 3);
                    const Vec3 da = a - centre, db = b - centre, dc = c - centre;
                    bounds[t / 3] = {centre, std::sqrt(std::max({dot(da, da), dot(db, db), dot(dc, dc)}))};
                    const auto from = coordinates(lo), to = coordinates(hi);
                    for (int z = from[2]; z <= to[2]; ++z) {
                        for (int y = from[1]; y <= to[1]; ++y) {
                            for (int x = from[0]; x <= to[0]; ++x) {
                                entries.emplace_back(bucket(x, y, z), t);
                            }
                        }
                    }
                }
                start.assign(buckets + 1, 0);
                for (const auto& e : entries) {
                    ++start[e.first + 1];
                }
                for (std::size_t i = 0; i < buckets; ++i) {
                    start[i + 1] += start[i];
                }
                binned.resize(entries.size());
                auto& fill = buffers.fill;
                fill.assign(start.begin(), start.end() - 1);
                for (const auto& e : entries) {
                    binned[fill[e.first]++] = e.second;
                }
            }
            SkinCollider(const SkinCollider&) = delete;
            bool empty() const { return binned.empty(); }

            // Stop a long step at the first inward crossing. An endpoint query alone would miss a
            // hem blown deeper than the contact grid's reach, or all the way through a thin limb.
            Vec3 sweep(const Vec3& startPoint, const Vec3& endPoint, float margin) const {
                const Vec3 delta = endPoint - startPoint;
                const float distance2 = dot(delta, delta);
                if (distance2 < 0.25f * reach * reach || empty()) {
                    return endPoint;
                }
                const auto aCell = coordinates(startPoint), bCell = coordinates(endPoint);
                float stop = 1;
                for (int z = std::min(aCell[2], bCell[2]); z <= std::max(aCell[2], bCell[2]); ++z) {
                    for (int y = std::min(aCell[1], bCell[1]); y <= std::max(aCell[1], bCell[1]); ++y) {
                        for (int x = std::min(aCell[0], bCell[0]); x <= std::max(aCell[0], bCell[0]); ++x) {
                            const uint32_t k = bucket(x, y, z);
                            for (uint32_t e = start[k]; e < start[k + 1]; ++e) {
                                const uint32_t t = binned[e];
                                const auto& bound = bounds[t / 3];
                                const Vec3 d = bound.centre - startPoint;
                                const Vec3 separation = d - delta * std::clamp(dot(d, delta) / distance2, 0.0f, stop);
                                if (dot(separation, separation) > bound.radius * bound.radius) {
                                    continue;
                                }
                                const Vec3& a = mesh[triangles[t]].position;
                                const Vec3 ab = mesh[triangles[t + 1]].position - a;
                                const Vec3 ac = mesh[triangles[t + 2]].position - a;
                                const Vec3 h = cross(delta, ac);
                                const float det = dot(ab, h);
                                if (det <= 1e-12f) {
                                    continue;
                                }
                                const Vec3 from = startPoint - a, q = cross(from, ab);
                                const float u = dot(from, h), v = dot(delta, q), time = dot(ac, q);
                                if (u >= 0 && v >= 0 && u + v <= det && time >= 0 && time < stop * det) {
                                    stop = std::max(0.0f, (time - margin * length(cross(ab, ac))) / det);
                                }
                            }
                        }
                    }
                }
                return startPoint + delta * stop;
            }

            // The nearest skin within the reach; an infinite distance where there is none.
            Contact nearest(const Vec3& p) const {
                Contact best;
                best.distance = reach;
                bool found = false;
                uint32_t bestTriangle = 0;
                std::array<float, 3> bestWeights{};
                const std::array<float, 3> g{p.x / cell - 0.5f, p.y / cell - 0.5f, p.z / cell - 0.5f};
                const std::array<int, 3> at{int(std::floor(g[0])), int(std::floor(g[1])), int(std::floor(g[2]))};
                for (int z = at[2]; z <= at[2] + 1; ++z) {
                    for (int y = at[1]; y <= at[1] + 1; ++y) {
                        for (int x = at[0]; x <= at[0] + 1; ++x) {
                            const uint32_t k = bucket(x, y, z);
                            for (uint32_t e = start[k]; e < start[k + 1]; ++e) {
                                const uint32_t t = binned[e];
                                const Bound& bound = bounds[t / 3];
                                const Vec3 toCentre = p - bound.centre;
                                const float within = best.distance + bound.radius;
                                if (dot(toCentre, toCentre) >= within * within) {
                                    continue;
                                }
                                const Vec3& a = mesh[triangles[t]].position;
                                const Vec3& b = mesh[triangles[t + 1]].position;
                                const Vec3& c = mesh[triangles[t + 2]].position;
                                const auto w = closestOnTriangle(p, a, b, c);
                                const Vec3 q = a * w[0] + b * w[1] + c * w[2];
                                const float d = length(p - q);
                                if (d < best.distance) {
                                    best.distance = d;
                                    best.point = q;
                                    bestTriangle = t;
                                    bestWeights = w;
                                    found = true;
                                }
                            }
                        }
                    }
                }
                if (!found) {
                    best.distance = std::numeric_limits<float>::infinity();
                    return best;
                }
                const Vec3& a = mesh[triangles[bestTriangle]].position;
                const Vec3& b = mesh[triangles[bestTriangle + 1]].position;
                const Vec3& c = mesh[triangles[bestTriangle + 2]].position;
                const Vec3 face = normalize(cross(b - a, c - a));
                const Vec3 smooth = mesh[triangles[bestTriangle]].normal * bestWeights[0]
                                    + mesh[triangles[bestTriangle + 1]].normal * bestWeights[1]
                                    + mesh[triangles[bestTriangle + 2]].normal * bestWeights[2];
                best.normal = normalize(smooth, face);
                if (dot(best.normal, face) < 0) {
                    best.normal = face;  // vertex normals flipped against the winding: trust the face
                }
                best.height = dot(p - best.point, best.normal);
                return best;
            }

        private:
            std::array<int, 3> coordinates(const Vec3& p) const {
                return {int(std::floor(p.x / cell)), int(std::floor(p.y / cell)), int(std::floor(p.z / cell))};
            }
            static uint32_t bucket(int x, int y, int z) {
                return (uint32_t(x) * 73856093u ^ uint32_t(y) * 19349663u ^ uint32_t(z) * 83492791u) & (buckets - 1);
            }

            static constexpr uint32_t buckets = 1u << 12;
            struct Bound {
                Vec3 centre;
                float radius = 0;
            };
            // The grid's storage, kept from frame to frame (one collider at a time per thread).
            struct Buffers {
                std::vector<std::pair<uint32_t, uint32_t>> entries;
                std::vector<uint32_t> start, fill, binned;
                std::vector<Bound> bounds;
            };
            static Buffers& scratch() {
                thread_local Buffers buffers;
                return buffers;
            }

            const std::vector<uint32_t>& triangles;
            const std::vector<Rig::SkinnedVertex>& mesh;
            float reach, cell;  // a cell is twice the reach, so a query looks in the 8 cells around one corner
            Buffers& buffers;
            std::vector<uint32_t>& start;
            std::vector<uint32_t>& binned;
            std::vector<Bound>& bounds;  // per triangle
        };

        // Local search radii for measuring slack and resolving contacts. Longer motion is swept.
        constexpr float clearanceReach_m = 0.03f;
        constexpr float colliderReach_m = 0.015f;

        // Garment panels' flat-plate and bluff-body coefficients.
        constexpr float clothFriction = 0.02f;
        constexpr float clothBluffDrag = 1.2f;  // of a closed sleeve or tube, on its projected area/pi
        // Effective seam stiffness per unit area. Loads soften into the travel stop instead of
        // pinning a panel at one angle throughout the upper half of the throttle range.
        constexpr float clothSeamStiffness_N_m2_rad = 105;
        constexpr float clothResponse_s = 0.06f;
        constexpr float garmentPressure_Pa = 105;
        constexpr float garmentWavelength_m = 0.32f;

        std::string lowered(std::string text) {
            std::transform(text.begin(), text.end(), text.begin(), [](unsigned char c) { return char(std::tolower(c)); });
            return text;
        }

        bool mentions(const std::string& text, std::initializer_list<const char*> words) {
            return std::any_of(words.begin(), words.end(), [&](const char* w) { return text.find(w) != std::string::npos; });
        }

        // Tag words: English VRoid/UniVRM names and common Japanese ones (髪 hair, スカート skirt, 服 clothes,
        // 袖 sleeve, 裾 hem, リボン ribbon, マント cape, 上着 jacket).
        bool hairWords(const std::string& t) {
            return mentions(t, {"hair", "bang", "ahoge", "ponytail", "twintail", "\xE9\xAB\xAA", "\xE9\xAB\xAE"});
        }
        bool clothWords(const std::string& t) {
            return mentions(t, {"skirt", "cloth", "tops", "bottoms", "dress", "coat", "cape", "cloak", "mantle",
                                "sleeve", "hem", "frill", "ribbon", "apron", "scarf", "jacket", "shirt", "onepiece",
                                "kimono", "hood", "\xE3\x82\xB9\xE3\x82\xAB\xE3\x83\xBC\xE3\x83\x88",
                                "\xE6\x9C\x8D", "\xE8\xA2\x96", "\xE8\xA3\xBE",
                                "\xE3\x83\xAA\xE3\x83\x9C\xE3\x83\xB3", "\xE3\x83\x9E\xE3\x83\xB3\xE3\x83\x88",
                                "\xE4\xB8\x8A\xE7\x9D\x80"});
        }
        // Worn things that keep their shape: they follow their bone and are neither blown nor pushed.
        bool rigidWearWords(const std::string& t) {
            return mentions(t, {"shoe", "boot", "sock", "glove", "hat", "helmet", "glass", "belt", "button",
                                "zipper", "buckle", "armor", "armour", "accessor", "jewel", "earring", "necklace"});
        }

        /*
            The air load on one garment panel, the way blade element theory loads a blade section with its local
            inflow: a flat plate takes a normal force rising like thin-airfoil lift (2 pi sin a) until it stalls
            at about CN = 0.9 + 0.27 sin a (1.17 face-on), plus skin friction along it; a closed tube (a sleeve
            all round the arm) takes bluff-body drag. Panels are blended by their flatness.
        */
        Vec3 panelForce(float area, float flatness, const Vec3& normal, const Vec3& relative, float airDensity) {
            const float speed = length(relative);
            if (speed < 1e-4f || area <= 0) {
                return {};
            }
            const float q = 0.5f * airDensity * speed * speed;
            const float normalSpeed = dot(relative, normal);
            const float s = std::abs(normalSpeed) / speed;
            const float cn = std::min(tau * s, 0.9f + 0.27f * s);
            const Vec3 plate = normal * ((normalSpeed >= 0 ? 1.0f : -1.0f) * q * area * cn)
                               + (relative - normal * normalSpeed) * (0.5f * airDensity * clothFriction * area * speed);
            const Vec3 bluff = relative * (0.5f * airDensity * clothBluffDrag * (area / std::numbers::pi_v<float>) * speed);
            return plate * flatness + bluff * (1 - flatness);
        }
    }

    Rig::Rig(const Model& model) : avatar(&model) {
        const std::size_t n = model.nodes.size();
        locals.resize(n);
        worlds.resize(n);
        restWorlds.resize(n);
        normalized.assign(n, Quat{});
        human.assign(n, false);
        springNode.assign(n, false);
        for (const auto& [name, node] : model.humanBones) {
            if (node >= 0 && std::size_t(node) < n) {
                human[node] = true;
            }
        }
        hips = model.bone("hips");
        const std::function<void(int)> visit = [&](int node) {
            order.push_back(node);
            for (const int child : model.nodes[node].children) {
                visit(child);
            }
        };
        for (std::size_t i = 0; i < n; ++i) {
            if (model.nodes[i].parent < 0) {
                visit(int(i));
            }
        }
        for (const int node : order) {
            const int parent = model.nodes[node].parent;
            restWorlds[node] = parent >= 0 ? restWorlds[parent] * model.nodes[node].rest : model.nodes[node].rest;
        }
        if (hips >= 0) {
            constexpr float referenceHipsHeight_m = 0.908f;
            scale = std::clamp(restWorlds[hips].translation.y / referenceHipsHeight_m, 0.25f, 4.0f);
        }
        const auto depth = [&](int node) {
            int d = 0;
            for (int p = model.nodes[node].parent; p >= 0; p = model.nodes[p].parent) {
                ++d;
            }
            return d;
        };
        for (const auto& constraint : model.constraints) {
            if (constraint.node >= 0 && constraint.source >= 0) {
                constraints.push_back(&constraint);
            }
        }
        std::stable_sort(constraints.begin(), constraints.end(),
                         [&](const Constraint* a, const Constraint* b) { return depth(a->node) < depth(b->node); });
        for (const auto& spring : model.springs) {
            for (std::size_t j = 0; j + 1 < spring.joints.size(); ++j) {
                SpringState state;
                state.node = spring.joints[j].node;
                state.tail = spring.joints[j + 1].node;
                state.joint = &spring.joints[j];
                state.spring = &spring;
                const Vec3 local = restWorlds[state.node].inverse() * restWorlds[state.tail].translation;
                state.length = length(local);
                if (state.length < 1e-5f) {
                    continue;
                }
                state.boneAxis = local * (1 / state.length);
                springNode[state.node] = true;
                springs.push_back(state);
            }
        }
        measureCloth();
        fitGarments();
        resetPose();
        solve();
    }

    void Rig::measureCloth() {
        const auto& model = *avatar;
        std::vector<int> segmentOf(model.nodes.size(), -1);
        for (std::size_t i = 0; i < springs.size(); ++i) {
            segmentOf[springs[i].node] = int(i);
        }
        // The bind-pose triangles skinned to each segment's bone, shared out by the skinning weights.
        struct Tally {
            float area = 0, clothArea = 0, hairArea = 0;
            Vec3 normal;
        };
        std::vector<Tally> tally(springs.size());
        for (const auto& primitive : model.primitives) {
            const std::string material = primitive.material >= 0 && std::size_t(primitive.material) < model.materials.size()
                                             ? lowered(model.materials[primitive.material].name) : "";
            const bool clothMaterial = clothWords(material), hairMaterial = hairWords(material);
            for (uint32_t k = primitive.firstIndex; k + 3 <= primitive.firstIndex + primitive.indexCount; k += 3) {
                const Vertex* corner[3] = {&model.vertices[model.indices[k]], &model.vertices[model.indices[k + 1]],
                                           &model.vertices[model.indices[k + 2]]};
                const Vec3 c = cross(corner[1]->position - corner[0]->position, corner[2]->position - corner[0]->position);
                const float area = 0.5f * length(c);
                if (!(area > 0)) {
                    continue;
                }
                const Vec3 normal = c * (0.5f / area);
                for (const Vertex* v : corner) {
                    for (int j = 0; j < 4; ++j) {
                        if (v->weights[j] <= 0 || v->joints[j] >= model.joints.size()) {
                            continue;
                        }
                        const int node = model.joints[v->joints[j]].node;
                        const int segment = node >= 0 && std::size_t(node) < segmentOf.size() ? segmentOf[node] : -1;
                        if (segment < 0) {
                            continue;
                        }
                        const float share = v->weights[j] * area / 3;
                        Tally& t = tally[segment];
                        t.area += share;
                        t.normal += normal * share;
                        t.clothArea += clothMaterial ? share : 0;
                        t.hairArea += hairMaterial ? share : 0;
                    }
                }
            }
        }

        kinds.assign(model.springs.size(), SpringKind::other);
        for (std::size_t k = 0; k < model.springs.size(); ++k) {
            const Spring& spring = model.springs[k];
            std::string names = lowered(spring.name);
            for (const auto& joint : spring.joints) {
                names += ' ' + lowered(model.nodes[joint.node].name);
            }
            float area = 0, clothArea = 0, hairArea = 0;
            for (std::size_t i = 0; i < springs.size(); ++i) {
                if (springs[i].spring == &spring) {
                    area += tally[i].area;
                    clothArea += tally[i].clothArea;
                    hairArea += tally[i].hairArea;
                }
            }
            if (hairWords(names)) {
                kinds[k] = SpringKind::hair;
            } else if (clothWords(names) || (area > 0 && clothArea > 0.5f * area)) {
                kinds[k] = SpringKind::cloth;
            } else if (area > 0 && hairArea > 0.5f * area) {
                kinds[k] = SpringKind::hair;
            }
        }

        for (std::size_t i = 0; i < springs.size(); ++i) {
            SpringState& s = springs[i];
            if (kinds[std::size_t(s.spring - model.springs.data())] != SpringKind::cloth) {
                continue;
            }
            ClothPanel panel;
            panel.node = s.node;
            // A segment with no mesh of its own still catches the air of a strip of cloth along it.
            panel.area_m2 = std::max(tally[i].area, 0.03f * s.length);
            const float normalLength = length(tally[i].normal);
            panel.flatness = tally[i].area > 0 ? std::clamp(normalLength / tally[i].area, 0.0f, 1.0f) : 0.0f;
            panel.normal = restWorlds[s.node].rotation.conjugate() * normalize(tally[i].normal, {0, 0, 1});
            s.panel = int(panels.size());
            panels.push_back(panel);
        }
    }

    void Rig::fitGarments() {
        const auto& model = *avatar;
        const std::size_t vertexCount = model.vertices.size();
        enum : char { none, cloth, skin };
        std::vector<char> role(vertexCount, none);
        std::vector<float> area(vertexCount, 0), attachment(vertexCount, 1);
        std::vector<std::array<uint32_t, 3>> faces;
        std::vector<Vec3> normalSum(vertexCount);
        for (const auto& primitive : model.primitives) {
            const std::string material = primitive.material >= 0 && std::size_t(primitive.material) < model.materials.size()
                                             ? lowered(model.materials[primitive.material].name) : "";
            const bool isCloth = clothWords(material) && !hairWords(material) && !rigidWearWords(material);
            const bool isSkin = !clothWords(material) && mentions(material, {"skin", "body"});
            if (!isCloth && !isSkin) {
                continue;
            }
            // Waistbands and shoulder seams stay fitted even on avatars with the skin underneath
            // the clothes removed. Do not fasten the outer ends of horizontal T-pose sleeves.
            const bool bottoms = mentions(material, {"bottoms", "skirt"});
            const bool top = mentions(material, {"tops", "shirt", "jacket", "dress", "coat"});
            float highest = -std::numeric_limits<float>::max();
            if (isCloth && (bottoms || top)) {
                for (uint32_t k = primitive.firstIndex; k < primitive.firstIndex + primitive.indexCount; ++k) {
                    highest = std::max(highest, model.vertices[model.indices[k]].position.y);
                }
            }
            for (uint32_t k = primitive.firstIndex; k + 3 <= primitive.firstIndex + primitive.indexCount; k += 3) {
                const uint32_t corner[3] = {model.indices[k], model.indices[k + 1], model.indices[k + 2]};
                const Vec3 c = cross(model.vertices[corner[1]].position - model.vertices[corner[0]].position,
                                     model.vertices[corner[2]].position - model.vertices[corner[0]].position);
                const float a = 0.5f * length(c);
                for (const uint32_t v : corner) {
                    if (isCloth) {
                        role[v] = cloth;
                        const Vec3 at = model.vertices[v].position;
                        if (bottoms || top) {
                            const float drop = (highest - at.y) / scale;
                            const float sleeve = top ? smoothstep(0.13f, 0.29f, std::abs(at.x) / scale) : 0;
                            attachment[v] = std::min(attachment[v], std::max(sleeve, smoothstep(0.025f, 0.16f, drop)));
                        }
                        if (a > 0) {
                            area[v] += a / 3;
                            normalSum[v] += c * (1.0f / 6);
                        }
                    } else if (role[v] == none) {
                        role[v] = skin;
                    }
                }
                if (isCloth && a > 0) {
                    faces.push_back({corner[0], corner[1], corner[2]});
                }
                if (isSkin) {
                    bodyTriangles.insert(bodyTriangles.end(), corner, corner + 3);
                }
            }
        }
        const auto dominant = [&](const Vertex& v) {
            int node = -1;
            float best = 0;
            for (int k = 0; k < 4; ++k) {
                if (v.weights[k] > best && v.joints[k] < model.joints.size()) {
                    best = v.weights[k];
                    node = model.joints[v.joints[k]].node;
                }
            }
            return node;
        };

        // The collider in the bind pose, for each garment point's clearance over the skin.
        std::vector<SkinnedVertex> bind(vertexCount);
        for (std::size_t i = 0; i < vertexCount; ++i) {
            bind[i] = {model.vertices[i].position, model.vertices[i].normal};
        }
        constexpr float everywhere = std::numeric_limits<float>::max() / 4;
        const SkinCollider body(bodyTriangles, bind, clearanceReach_m * scale, Vec3{-everywhere, -everywhere, -everywhere},
                                Vec3{everywhere, everywhere, everywhere});

        // Garment vertices, welded into points, each with its clearance over the skin at rest.
        std::map<std::tuple<long, long, long>, int> weld;
        std::map<std::tuple<int, int, int, int>, int> patchSlot;
        std::vector<int> welded(vertexCount, -1);
        std::vector<Vec3> centroid;
        std::vector<float> spread;
        for (std::size_t i = 0; i < vertexCount; ++i) {
            if (role[i] != cloth) {
                continue;
            }
            const Vertex& v = model.vertices[i];
            GarmentVertex g;
            g.vertex = uint32_t(i);
            const auto contact = body.nearest(v.position);
            const float clearance = std::isfinite(contact.distance) ? contact.height : clearanceReach_m * scale;
            constexpr float weldGrid_m = 5e-4f;
            const auto key = std::make_tuple(std::lround(v.position.x / weldGrid_m), std::lround(v.position.y / weldGrid_m),
                                             std::lround(v.position.z / weldGrid_m));
            const auto found = weld.find(key);
            if (found != weld.end()) {
                g.point = found->second;
            } else {
                const int node = dominant(v);
                if (node < 0) {
                    garment.push_back(g);
                    continue;
                }
                const Vec3 cell = v.position * (1 / (0.09f * scale));
                const auto patch = std::make_tuple(node, int(std::floor(cell.x)), int(std::floor(cell.y)), int(std::floor(cell.z)));
                const auto [slot, added] = patchSlot.try_emplace(patch, int(garmentPatches.size()));
                if (added) {
                    garmentPatches.push_back({node, {}, {}});
                    centroid.emplace_back();
                    spread.push_back(0);
                }
                GarmentPoint point;
                point.vertex = uint32_t(i);
                point.patch = slot->second;
                // Spring-bone cloth already swings in the wind.
                float carried = 0;
                for (int k = 0; k < 4; ++k) {
                    if (v.joints[k] < model.joints.size()) {
                        const int n = model.joints[v.joints[k]].node;
                        carried += n >= 0 && springNode[n] ? v.weights[k] : 0;
                    }
                }
                // Rest clearance estimates slack, not how far fabric may travel *away* from the body.
                const float slack = smoothstep(0.002f, clearanceReach_m, clearance / scale);
                point.amplitude_m = (0.006f + 0.079f * slack) * scale * attachment[i]
                                    * std::clamp(1 - carried, 0.0f, 1.0f);
                centroid[point.patch] += v.position;
                spread[point.patch] += 1;
                g.point = int(garmentPoints.size());
                weld.emplace(key, g.point);
                garmentPoints.push_back(point);
            }
            welded[i] = g.point;
            garmentPoints[g.point].area_m2 += area[i];
            garmentPoints[g.point].normal += normalSum[i];
            garment.push_back(g);
        }
        for (const auto& face : faces) {
            const int a = welded[face[0]], b = welded[face[1]], c = welded[face[2]];
            if (a < 0 || b < 0 || c < 0 || a == b || b == c || c == a) {
                continue;
            }
            garmentFaces.push_back({a, b, c});
            garmentEdges.push_back(std::minmax(a, b));
            garmentEdges.push_back(std::minmax(b, c));
            garmentEdges.push_back(std::minmax(c, a));
        }
        std::sort(garmentEdges.begin(), garmentEdges.end());
        garmentEdges.erase(std::unique(garmentEdges.begin(), garmentEdges.end()), garmentEdges.end());
        for (auto& point : garmentPoints) {
            point.normal = normalize(point.normal, model.vertices[point.vertex].normal);
            point.area_m2 = std::max(point.area_m2, 1e-6f);
        }
        for (std::size_t b = 0; b < garmentPatches.size(); ++b) {
            garmentPatches[b].local = restWorlds[garmentPatches[b].node].inverse() * (centroid[b] * (1 / spread[b]));
        }
    }

    void Rig::resetPose() {
        std::fill(normalized.begin(), normalized.end(), Quat{});
        hipsOffset = {};
        expressions.clear();
    }

    void Rig::setRotation(const std::string& humanBone, const Quat& rotation) {
        const int node = avatar->bone(humanBone);
        if (node >= 0) {
            normalized[node] = normalize(rotation);
        }
    }

    void Rig::setExpression(const std::string& name, float weight) {
        if (avatar->expressions.contains(name)) {
            expressions[name] = std::clamp(weight, 0.0f, 1.0f);
        }
    }

    void Rig::solve() {
        for (const int node : order) {
            const auto& source = avatar->nodes[node];
            Transform local = source.rest;
            if (human[node]) {
                const Quat parentRest = source.parent >= 0 ? restWorlds[source.parent].rotation : Quat{};
                local.rotation = normalize(parentRest.conjugate() * normalized[node] * parentRest * local.rotation);
                if (node == hips) {
                    local.translation += parentRest.conjugate() * hipsOffset;
                }
            }
            locals[node] = local;
            worlds[node] = source.parent >= 0 ? worlds[source.parent] * local : local;
        }
        for (const Constraint* constraint : constraints) {
            applyConstraint(*constraint);
        }
    }

    void Rig::updateWorld(int node) {
        const int parent = avatar->nodes[node].parent;
        worlds[node] = parent >= 0 ? worlds[parent] * locals[node] : locals[node];
        for (const int child : avatar->nodes[node].children) {
            updateWorld(child);
        }
    }

    Vec3 Rig::parentPosition(int node, const Vec3& localTranslation) const {
        const int parent = avatar->nodes[node].parent;
        return parent >= 0 ? worlds[parent] * localTranslation : localTranslation;
    }

    void Rig::applyConstraint(const Constraint& c) {
        const Quat rest = avatar->nodes[c.node].rest.rotation;
        Quat target = rest;
        if (c.kind == Constraint::Kind::aim) {
            const int parent = avatar->nodes[c.node].parent;
            const Quat parentWorld = parent >= 0 ? worlds[parent].rotation : Quat{};
            const Vec3 from = (parentWorld * rest) * c.axis;
            const Vec3 to = normalize(worlds[c.source].translation - parentPosition(c.node, locals[c.node].translation), from);
            target = normalize(parentWorld.conjugate() * fromTo(from, to) * parentWorld * rest);
        } else {
            const Quat sourceRest = avatar->nodes[c.source].rest.rotation;
            const Quat deltaInParent = locals[c.source].rotation * sourceRest.conjugate();
            const Quat deltaInDestination = rest.conjugate() * deltaInParent * rest;
            const Quat swing = fromTo(c.axis, deltaInDestination * c.axis);
            target = normalize(rest * swing.conjugate() * deltaInDestination);
        }
        locals[c.node].rotation = slerp(rest, target, std::clamp(c.weight, 0.0f, 1.0f));
        updateWorld(c.node);
    }

    void Rig::simulateSprings(float dt, const Wind& wind, float airDensity) {
        forces.assign(springs.size(), {});
        if (!springsSettled) {
            for (auto& s : springs) {
                s.current = s.previous = worlds[s.tail].translation;
            }
            springsSettled = true;
        }
        dt = std::clamp(dt, 0.0f, 0.1f);
        if (dt <= 0) {
            return;
        }
        const int steps = std::max(1, int(std::ceil(dt / springStep_s - 1e-4f)));
        const float h = dt / float(steps);
        // Steps longer or shorter than VRM's nominal frame scale the inertia like a per-frame decay would.
        const float frames = h / springStep_s;
        std::vector<Vec3> windAt(springs.size());
        for (std::size_t i = 0; i < springs.size(); ++i) {
            const Vec3 head = worlds[springs[i].node].translation;
            windAt[i] = wind ? wind(lerp(head, springs[i].current, 0.5f)) : Vec3{};
        }
        const auto& model = *avatar;
        for (int step = 0; step < steps; ++step) {
            for (std::size_t i = 0; i < springs.size(); ++i) {
                SpringState& s = springs[i];
                const SpringJoint& joint = *s.joint;
                const int parent = model.nodes[s.node].parent;
                const Quat parentWorld = parent >= 0 ? worlds[parent].rotation : Quat{};
                const Quat initial = model.nodes[s.node].rest.rotation;
                const Quat frame = normalize(parentWorld * initial);
                const Vec3 head = parentPosition(s.node, locals[s.node].translation);

                const Vec3 velocity = (s.current - s.previous) * (1 / h);
                const Vec3 hang = frame * s.boneAxis;
                const Vec3 along = normalize(s.current - head, hang);
                Vec3 windPush;
                forces[i].point = lerp(head, s.current, 0.5f);
                if (s.panel >= 0) {
                    // The panel's centre moves at about half its tail's speed.
                    const ClothPanel& panel = panels[s.panel];
                    const Vec3 load = panelForce(panel.area_m2, panel.flatness, worlds[s.node].rotation * panel.normal,
                                                 windAt[i] - velocity * 0.5f, airDensity);
                    forces[i].force_N += load * (1 / float(steps));
                    const Vec3 across = load - hang * dot(load, hang);
                    const float pressure = length(across) / panel.area_m2;
                    const float swing = maxClothSwing_rad * std::tanh(pressure / (clothSeamStiffness_N_m2_rad * maxClothSwing_rad));
                    const Vec3 side = normalize(across, along);
                    const Vec3 settled = head + (hang * std::cos(swing) + side * std::sin(swing)) * s.length;
                    windPush = (settled - s.current) * (1 - std::exp(-h / clothResponse_s));
                } else {
                    const Vec3 relative = windAt[i] - velocity;
                    const Vec3 crossFlow = relative - along * dot(relative, along);
                    const float crossSpeed = length(crossFlow);
                    const float width = s.spring->name.find("Hair") != std::string::npos ? 0.035f : 0.07f;
                    forces[i].force_N += crossFlow * (0.5f * airDensity * hairDragCoefficient * width * s.length
                                                      * crossSpeed / float(steps));
                    windPush = crossFlow * (hairWindResponse * crossSpeed * h);
                }

                const float keep = std::pow(std::clamp(1 - joint.dragForce, 0.0f, 1.0f), frames);
                Vec3 next = s.current + (s.current - s.previous) * keep
                            + hang * (joint.stiffness * h)
                            + joint.gravityDirection * (joint.gravityPower * h)
                            + windPush;
                next = head + normalize(next - head, hang) * s.length;
                if (s.panel >= 0) {
                    const Vec3 direction = normalize(next - head, hang);
                    const float c = dot(direction, hang);
                    const float limit = std::cos(maxClothSwing_rad);
                    if (c < limit) {
                        const Vec3 side = normalize(direction - hang * c, normalize(cross(hang, {0, 1, 0}), {1, 0, 0}));
                        next = head + (hang * limit + side * std::sin(maxClothSwing_rad)) * s.length;
                    }
                }
                for (const int index : s.spring->colliders) {
                    const Collider& collider = model.colliders.at(index);
                    const Transform& at = worlds[collider.node];
                    const Vec3 centre = at * collider.offset;
                    const Vec3 nearest = collider.capsule ? closestOnSegment(next, centre, at * collider.tail) : centre;
                    const float reach = collider.radius + joint.hitRadius;
                    const Vec3 d = next - nearest;
                    const float l = length(d);
                    if (l < reach) {
                        next = nearest + normalize(d, along) * reach;
                        next = head + normalize(next - head, along) * s.length;
                    }
                }
                s.previous = s.current;
                s.current = next;
                const Vec3 to = frame.conjugate() * (next - head);
                locals[s.node].rotation = normalize(initial * fromTo(s.boneAxis, to));
                updateWorld(s.node);
            }
        }
    }

    Vec3 Rig::position(const std::string& humanBone) const {
        const int node = avatar->bone(humanBone);
        return node >= 0 ? worlds[node].translation : Vec3{};
    }

    Quat Rig::normalizedWorld(const std::string& humanBone) const {
        const int node = avatar->bone(humanBone);
        return node >= 0 ? normalize(worlds[node].rotation * restWorlds[node].rotation.conjugate()) : Quat{};
    }

    void Rig::skin(std::vector<SkinnedVertex>& out) const {
        const auto& model = *avatar;
        out.resize(model.vertices.size());
        for (std::size_t i = 0; i < model.vertices.size(); ++i) {
            out[i] = {model.vertices[i].position, model.vertices[i].normal};
        }
        for (const auto& [name, weight] : expressions) {
            if (weight <= 0) {
                continue;
            }
            for (const auto& [target, bindWeight] : model.expressions.at(name).morphs) {
                const auto& morph = model.morphs.at(target);
                const float w = weight * bindWeight;
                for (std::size_t k = 0; k < morph.vertices.size(); ++k) {
                    out[morph.vertices[k]].position += morph.positionDeltas[k] * w;
                    out[morph.vertices[k]].normal += morph.normalDeltas[k] * w;
                }
            }
        }
        std::vector<Mat4> matrices(model.joints.size());
        for (std::size_t j = 0; j < model.joints.size(); ++j) {
            matrices[j] = Mat4::from(worlds[model.joints[j].node]) * model.joints[j].inverseBind;
        }
        // The same animated pose without the secondary spring rotations is the start of the
        // cloth sweep. Preserve morphs and joint blending, including at a VRM spring's root.
        std::vector<Vec3> anchor(garmentPoints.size());
        if (!garmentPoints.empty()) {
            std::vector<Transform> hanging(worlds.size());
            for (const int node : order) {
                const int parent = model.nodes[node].parent;
                const auto& local = springNode[node] ? model.nodes[node].rest : locals[node];
                hanging[node] = parent >= 0 ? hanging[parent] * local : local;
            }
            std::vector<Mat4> attached(model.joints.size());
            for (std::size_t j = 0; j < model.joints.size(); ++j) {
                attached[j] = Mat4::from(hanging[model.joints[j].node]) * model.joints[j].inverseBind;
            }
            for (std::size_t i = 0; i < garmentPoints.size(); ++i) {
                const uint32_t id = garmentPoints[i].vertex;
                const auto& v = model.vertices[id];
                for (int k = 0; k < 4; ++k) {
                    if (v.weights[k] > 0) {
                        anchor[i] += attached[v.joints[k]].point(out[id].position) * v.weights[k];
                    }
                }
            }
        }
        for (std::size_t i = 0; i < model.vertices.size(); ++i) {
            const auto& v = model.vertices[i];
            Vec3 p{}, n{};
            for (int k = 0; k < 4; ++k) {
                if (v.weights[k] <= 0) {
                    continue;
                }
                const Mat4& m = matrices[v.joints[k]];
                p += m.point(out[i].position) * v.weights[k];
                n += m.direction(out[i].normal) * v.weights[k];
            }
            out[i] = {p, normalize(n)};
        }
        drapeGarments(out, anchor);
    }

    void Rig::drapeGarments(std::vector<SkinnedVertex>& out, const std::vector<Vec3>& anchor) const {
        if (garmentPoints.empty()) {
            return;
        }
        Vec3 low = anchor.front(), high = low;
        std::vector<Vec3> position(anchor.size());
        std::vector<float> mobility(anchor.size());
        for (std::size_t i = 0; i < anchor.size(); ++i) {
            const auto& point = garmentPoints[i];
            const Vec3 sprung = out[point.vertex].position;
            position[i] = sprung + point.offset;
            mobility[i] = point.amplitude_m + length(sprung - anchor[i]);
            const Vec3 p = position[i];
            low = {std::min({low.x, p.x, anchor[i].x}), std::min({low.y, p.y, anchor[i].y}), std::min({low.z, p.z, anchor[i].z})};
            high = {std::max({high.x, p.x, anchor[i].x}), std::max({high.y, p.y, anchor[i].y}), std::max({high.z, p.z, anchor[i].z})};
        }

        // Limit stretching and folding between welded neighbours, rather than letting each
        // vertex fly independently. A fitted seam yields less than the free end of a sleeve.
        const auto relax = [&] {
            for (const auto& [a, b] : garmentEdges) {
                const Vec3 edge = position[b] - position[a];
                const float dist = length(edge), rest = length(anchor[b] - anchor[a]);
                const float weight = mobility[a] + mobility[b];
                if (dist < 1e-7f || weight < 1e-7f) {
                    continue;
                }
                const float error = dist - std::clamp(dist, 0.78f * rest, 1.06f * rest);
                const Vec3 correction = edge * (error / (dist * weight));
                position[a] += correction * mobility[a];
                position[b] -= correction * mobility[b];
            }
        };
        relax();
        relax();
        const SkinCollider body(bodyTriangles, out, colliderReach_m * scale, low, high);
        const float margin = clothMargin_m();
        for (std::size_t i = 0; i < position.size(); ++i) {
            const Vec3 stopped = body.sweep(anchor[i], position[i], margin);
            if (length(stopped - position[i]) > 1e-6f) {
                mobility[i] *= 0.1f;  // let the fabric slide, but put most tension on free neighbours
                position[i] = stopped;
            }
        }
        const auto swept = position;
        relax();
        relax();
        if (!body.empty()) {
            // Moving the endpoints apart is not enough where a coarse edge cuts across a curved
            // limb. Check the middle of long spans before the final point contacts.
            for (const auto& [a, b] : garmentEdges) {
                const Vec3 edge = position[b] - position[a];
                const float span = 0.035f * scale;
                if (dot(edge, edge) < span * span) {
                    continue;
                }
                const auto contact = body.nearest((position[a] + position[b]) * 0.5f);
                if (std::isfinite(contact.distance) && contact.height < margin) {
                    const Vec3 lift = contact.normal * (margin - contact.height);
                    position[a] += lift;
                    position[b] += lift;
                }
            }
            // Spread the lift into the surrounding fabric rather than making a sharp ridge.
            relax();
            relax();
            for (std::size_t i = 0; i < position.size(); ++i) {
                Vec3& p = position[i];
                p = body.sweep(swept[i], p, margin);
                // In a narrow pinch (arm against torso), the full margin may not fit. Retain the
                // best clearance instead of alternating between two surfaces on successive passes.
                Vec3 best = p;
                float clearance = -std::numeric_limits<float>::infinity();
                for (int pass = 0; pass < 10; ++pass) {
                    const auto contact = body.nearest(p);
                    if (!std::isfinite(contact.distance) || contact.height >= margin - 1e-6f) {
                        best = p;
                        break;
                    }
                    if (contact.height > clearance) {
                        clearance = contact.height;
                        best = p;
                    }
                    const float gap = pass < 4 ? margin : margin * 0.25f;
                    if (contact.height >= gap) {
                        break;
                    }
                    p += contact.normal * (gap - contact.height);
                }
                p = best;
            }
        }

        // Carry the artist's split normals with the new folds, without smoothing over UV seams.
        std::vector<Vec3> before(position.size()), after(position.size());
        for (const auto& face : garmentFaces) {
            const auto [a, b, c] = face;
            const Vec3 from = out[garmentPoints[a].vertex].position;
            const Vec3 original = cross(out[garmentPoints[b].vertex].position - from, out[garmentPoints[c].vertex].position - from);
            const Vec3 deformed = cross(position[b] - position[a], position[c] - position[a]);
            for (const int i : face) {
                before[i] += original;
                after[i] += deformed;
            }
        }
        for (const auto& g : garment) {
            if (g.point >= 0) {
                auto& v = out[g.vertex];
                v.position = position[g.point];
                v.normal = fromTo(before[g.point], after[g.point]) * v.normal;
            }
        }
    }

    void Rig::simulateGarments(float dt, const Wind& wind, float airDensity) {
        dt = std::clamp(dt, 0.0f, 0.1f);
        if (dt <= 0 || garmentPoints.empty()) {
            return;
        }
        for (auto& patch : garmentPatches) {
            patch.wind = wind ? wind(worlds[patch.node] * patch.local) : Vec3{};
            const float frequency = std::min(1.2f + 0.18f * length(patch.wind), 6.0f);
            patch.phase = std::fmod(patch.phase + tau * frequency * dt, tau);
        }
        // Damped elastic response, with substeps to keep a long render frame from injecting energy.
        const int steps = std::max(1, int(std::ceil(dt * 120 - 1e-4f)));
        const float h = dt / steps;
        constexpr float omega = 27.0f;
        for (auto& point : garmentPoints) {
            if (point.amplitude_m <= 0) {
                continue;
            }
            const auto& patch = garmentPatches[point.patch];
            const Quat turn = worlds[patch.node].rotation * restWorlds[patch.node].rotation.conjugate();
            const Vec3 normal = turn * point.normal;
            const Vec3 relative = patch.wind - point.velocity;
            const Vec3 load = panelForce(point.area_m2, 0.55f, normal, relative, airDensity);
            const float size = length(load);
            Vec3 target;
            if (size > 0 && dot(patch.wind, patch.wind) > 0.0025f) {
                const Vec3 along = normalize(patch.wind);
                const Vec3 at = worlds[patch.node] * (restWorlds[patch.node].inverse() * avatar->vertices[point.vertex].position);
                const float phase = tau * dot(at, along) / (garmentWavelength_m * scale) - patch.phase;
                const float pushed = std::tanh(size / (point.area_m2 * garmentPressure_Pa));
                // Flow carries the whole panel downstream; its normal load billows it out.
                const Vec3 direction = normalize(along + load * (1 / size), along);
                target = direction * (point.amplitude_m * pushed * (0.82f + 0.18f * std::sin(phase)));
            }
            for (int step = 0; step < steps; ++step) {
                point.velocity += ((target - point.offset) * (omega * omega) - point.velocity * (1.3f * omega)) * h;
                point.offset += point.velocity * h;
            }
        }
    }

    std::size_t Rig::looseGarmentPointCount() const {
        return std::size_t(std::count_if(garmentPoints.begin(), garmentPoints.end(),
                                         [](const GarmentPoint& p) { return p.amplitude_m > 0; }));
    }

    float Rig::clothPenetration_m(const std::vector<SkinnedVertex>& skinned) const {
        float deepest = 0;
        if (garment.empty() || bodyTriangles.empty()) {
            return deepest;
        }
        Vec3 low{std::numeric_limits<float>::max(), std::numeric_limits<float>::max(), std::numeric_limits<float>::max()};
        Vec3 high = -low;
        for (const auto& g : garment) {
            const Vec3& p = skinned.at(g.vertex).position;
            low = {std::min(low.x, p.x), std::min(low.y, p.y), std::min(low.z, p.z)};
            high = {std::max(high.x, p.x), std::max(high.y, p.y), std::max(high.z, p.z)};
        }
        const SkinCollider body(bodyTriangles, skinned, colliderReach_m * scale, low, high);
        for (const auto& g : garment) {
            const auto contact = body.nearest(skinned.at(g.vertex).position);
            if (std::isfinite(contact.distance)) {
                deepest = std::max(deepest, -contact.height);
            }
        }
        return deepest;
    }

    EngineerAnimator::EngineerAnimator(Rig& rig) : rig(rig) {
        for (const char* foot : {"leftFoot", "rightFoot", "leftToes", "rightToes"}) {
            const int node = rig.model().bone(foot);
            if (node >= 0) {
                feetRest.emplace_back(node, rig.restWorld(node).translation.y);
            }
        }
    }

    EngineerAnimator::Pose EngineerAnimator::idlePose() const {
        const float t = clock;
        const float breath = std::sin(tau * t / 4.2f);
        const float weight = std::sin(tau * t / 7.5f);  // + puts her weight on her left leg
        const float look = 0.28f * std::sin(tau * t / 11.0f) + 0.08f * std::sin(tau * t / 4.7f + 1.3f);
        const float nod = -0.04f + 0.05f * std::sin(tau * t / 6.3f + 0.4f);
        const float tilt = 0.07f * std::sin(tau * t / 8.9f + 2.0f);
        const float roll = 0.035f * weight;
        const float legLean = 0.014f * weight / 0.82f;
        const float shift = 0.014f * weight * rig.bodyScale();
        const float freeLeft = std::max(0.0f, -weight), freeRight = std::max(0.0f, weight);

        Pose pose;
        pose.hips = {shift, 0, 0};
        auto& b = pose.bones;
        b["hips"] = rotateZ(roll);
        b["spine"] = rotateZ(-0.6f * roll) * rotateX(-0.010f * breath);
        b["chest"] = rotateZ(-0.5f * roll) * rotateX(-0.012f * breath);
        b["upperChest"] = rotateX(-0.010f * breath);
        b["neck"] = rotateY(0.35f * look) * rotateX(0.4f * nod);
        b["head"] = rotateY(0.65f * look) * rotateX(0.6f * nod) * rotateZ(tilt);
        b["leftUpperLeg"] = rotateZ(-roll - legLean) * rotateX(-0.12f * freeLeft);
        b["leftLowerLeg"] = rotateX(0.24f * freeLeft);
        b["leftFoot"] = rotateX(-0.12f * freeLeft) * rotateZ(legLean);
        b["rightUpperLeg"] = rotateZ(-roll - legLean) * rotateX(-0.12f * freeRight);
        b["rightLowerLeg"] = rotateX(0.24f * freeRight);
        b["rightFoot"] = rotateX(-0.12f * freeRight) * rotateZ(legLean);
        b["leftShoulder"] = rotateZ(0.02f * breath);
        b["rightShoulder"] = rotateZ(-0.02f * breath);
        b["leftUpperArm"] = rotateZ(-1.22f + 0.015f * breath) * rotateY(-0.14f);
        b["rightUpperArm"] = rotateZ(1.22f - 0.015f * breath) * rotateY(0.14f);
        b["leftLowerArm"] = rotateY(-0.28f);
        b["rightLowerArm"] = rotateY(0.28f);
        for (const char* finger : {"Index", "Middle", "Ring", "Little"}) {
            const float curl[] = {0.22f, 0.32f, 0.22f};
            const char* joints[] = {"Proximal", "Intermediate", "Distal"};
            for (int k = 0; k < 3; ++k) {
                b[std::string("left") + finger + joints[k]] = rotateZ(-curl[k]);
                b[std::string("right") + finger + joints[k]] = rotateZ(curl[k]);
            }
        }
        return pose;
    }

    EngineerAnimator::Pose EngineerAnimator::bracePose(const Vec3& wind) const {
        const float t = clock;
        const Vec3 into = normalize(Vec3{-wind.x, 0, -wind.z}, {0, 0, 1});
        const Vec3 axis = normalize(cross({0, 1, 0}, into), {1, 0, 0});
        const auto lean = [&](float angle) { return axisAngle(axis, angle); };
        const float tremble = 0.018f * std::sin(tau * 5.3f * t) + 0.012f * std::sin(tau * 7.9f * t + 1);
        // She turns her face away from where the wind comes from.
        const float away = -std::clamp(into.x / 0.3f, -1.0f, 1.0f);

        Pose pose;
        auto& b = pose.bones;
        b["hips"] = lean(0.05f);
        b["spine"] = lean(0.09f + tremble);
        b["chest"] = lean(0.07f);
        b["upperChest"] = lean(0.04f - 0.5f * tremble);
        b["neck"] = rotateY(0.16f * away) * rotateX(0.10f);
        b["head"] = rotateY(0.28f * away) * rotateX(0.18f + tremble) * rotateZ(0.07f * away);
        b["leftUpperLeg"] = lean(-0.05f) * rotateZ(0.09f) * rotateX(-0.18f);
        b["leftLowerLeg"] = rotateX(0.22f);
        b["leftFoot"] = rotateX(-0.04f) * rotateZ(-0.09f);
        b["rightUpperLeg"] = lean(-0.05f) * rotateZ(-0.09f) * rotateX(0.12f);
        b["rightLowerLeg"] = rotateX(0.05f);
        b["rightFoot"] = rotateX(-0.17f) * rotateZ(0.09f);
        return pose;
    }

    Vec3 EngineerAnimator::sampleWind(const Rig::Wind& wind) const {
        if (!wind) {
            return {};
        }
        const auto& model = rig.model();
        const char* torso = model.bone("upperChest") >= 0 ? "upperChest" : model.bone("chest") >= 0 ? "chest" : "spine";
        const Vec3 chest = rig.position(torso);
        Vec3 sum{};
        float speed = 0;
        for (const Vec3 offset : {Vec3{0.3f, 0, 0}, Vec3{-0.3f, 0, 0}, Vec3{0, 0, 0.3f}, Vec3{0, 0, -0.3f}}) {
            const Vec3 v = wind(chest + offset);
            sum += v;
            speed += length(v);
        }
        return normalize(sum, {0, 0, -1}) * (speed / 4);
    }

    // Lifts or lowers the hips so her lower foot stands where it stands at rest.
    void EngineerAnimator::ground() {
        rig.solve();
        if (feetRest.size() < 2) {
            return;
        }
        float lowest = 1e9f;
        for (std::size_t side = 0; side < 2; ++side) {
            float foot = rig.world(feetRest[side].first).translation.y - feetRest[side].second;
            if (side + 2 < feetRest.size()) {
                foot = std::min(foot, rig.world(feetRest[side + 2].first).translation.y - feetRest[side + 2].second);
            }
            lowest = std::min(lowest, foot);
        }
        Vec3 offset = rig.getHipsOffset();
        offset.y -= lowest;
        rig.setHipsOffset(offset);
        rig.solve();
    }

    void EngineerAnimator::update(float dt, const Rig::Wind& wind, float airDensity) {
        dt = std::clamp(dt, 0.0f, 0.1f);
        clock += dt;
        const Vec3 air = sampleWind(wind);
        const float speed = length(air);
        if (speed > 1) {
            const float follow = float(-std::expm1(-dt / 0.5f));
            windDirection = normalize(lerp(windDirection, air * (1 / speed), follow), windDirection);
        }
        const float target = smoothstep(5, 14, speed);
        const float response = float(-std::expm1(-dt / (target > braced ? 0.35f : 1.5f)));
        braced += (target - braced) * response;
        // Her hands only come up in a real gale, well after she has started leaning into the wind.
        const float reachTarget = smoothstep(13, 21, speed);
        const float reachResponse = float(-std::expm1(-dt / (reachTarget > reaching ? 0.35f : 1.5f)));
        reaching += (reachTarget - reaching) * reachResponse;

        const Pose idle = idlePose();
        const Pose brace = bracePose(windDirection);
        rig.resetPose();
        for (const auto& [bone, rotation] : idle.bones) {
            const auto found = brace.bones.find(bone);
            rig.setRotation(bone, found == brace.bones.end() ? rotation : slerp(rotation, found->second, braced));
        }
        for (const auto& [bone, rotation] : brace.bones) {
            if (!idle.bones.contains(bone)) {
                rig.setRotation(bone, slerp(Quat{}, rotation, braced));
            }
        }
        rig.setHipsOffset(lerp(idle.hips, brace.hips, braced));
        ground();

        if (reaching > 0.01f) {
            // Two-bone reaches: her right hand holds her hair at the side of her head, her left presses the
            // front of her skirt down.
            const Quat headRotation = rig.normalizedWorld("head");
            const Quat hipsRotation = rig.normalizedWorld("hips");
            const float s = rig.bodyScale();
            const struct {
                const char* side;
                Vec3 target, pole;
                Quat idleUpper, idleLower;
            } reaches[] = {
                {"right", rig.position("head") + headRotation * (Vec3{-0.10f, 0.10f, 0.01f} * s),
                 Vec3{-0.35f, 0.05f, 0.02f}, idle.bones.at("rightUpperArm"), idle.bones.at("rightLowerArm")},
                {"left", rig.position("hips") + hipsRotation * (Vec3{0.02f, -0.19f, 0.17f} * s),
                 Vec3{0.30f, -0.05f, -0.20f}, idle.bones.at("leftUpperArm"), idle.bones.at("leftLowerArm")}};
            for (const auto& reach : reaches) {
                const std::string side = reach.side;
                const int upper = rig.model().bone(side + "UpperArm"), lower = rig.model().bone(side + "LowerArm");
                const int hand = rig.model().bone(side + "Hand");
                if (upper < 0 || lower < 0 || hand < 0) {
                    continue;
                }
                const Vec3 restUpper = rig.restWorld(upper).translation, restLower = rig.restWorld(lower).translation;
                const Vec3 restHand = rig.restWorld(hand).translation;
                const float a = length(restLower - restUpper), c = length(restHand - restLower);
                const Vec3 shoulder = rig.world(upper).translation;
                const Vec3 toTarget = reach.target - shoulder;
                const float d = std::clamp(length(toTarget), 0.05f, 0.999f * (a + c));
                const Vec3 dir = normalize(toTarget);
                const Vec3 poleOffset = reach.pole - dir * dot(reach.pole, dir);
                const Vec3 bend = normalize(poleOffset, {0, -1, 0});
                const float cosShoulder = std::clamp((a * a + d * d - c * c) / (2 * a * d), -1.0f, 1.0f);
                const Vec3 elbow = shoulder + dir * (a * cosShoulder) + bend * (a * std::sqrt(1 - cosShoulder * cosShoulder));
                const Vec3 handAt = shoulder + dir * d;
                const Quat upperWorld = fromTo(normalize(restLower - restUpper), normalize(elbow - shoulder));
                const Quat lowerWorld = normalize(
                    fromTo(upperWorld * normalize(restHand - restLower), normalize(handAt - elbow)) * upperWorld);
                const Quat parent = rig.normalizedWorld(side + "Shoulder");
                rig.setRotation(side + "UpperArm", slerp(reach.idleUpper, normalize(parent.conjugate() * upperWorld), reaching));
                rig.setRotation(side + "LowerArm", slerp(reach.idleLower, normalize(upperWorld.conjugate() * lowerWorld), reaching));
            }
            rig.solve();
            // The left palm lies flat on the front of her skirt, facing her lap, fingers down along the thigh.
            // In the VRM T-pose the palms face down and the fingers point out along the arm.
            const int leftHand = rig.model().bone("leftHand"), leftLower = rig.model().bone("leftLowerArm");
            if (leftHand >= 0 && leftLower >= 0) {
                const int finger = rig.model().bone("leftMiddleProximal");
                const Vec3 restHand = rig.restWorld(leftHand).translation;
                const Vec3 restFingers = normalize(
                    (finger >= 0 ? rig.restWorld(finger).translation : restHand * 2 - rig.restWorld(leftLower).translation)
                    - restHand, {1, 0, 0});
                const Vec3 restPalm = normalize(Vec3{0, -1, 0} - restFingers * dot(Vec3{0, -1, 0}, restFingers));
                const Quat hipsRotation = rig.normalizedWorld("hips");
                const Vec3 fingers = normalize(hipsRotation * Vec3{-0.30f, -1, 0.12f});
                Vec3 palm = hipsRotation * Vec3{-0.15f, 0.25f, -1};
                palm = normalize(palm - fingers * dot(palm, fingers));
                const Quat aim = fromTo(restFingers, fingers);
                const Vec3 turned = aim * restPalm;
                const float roll = std::atan2(dot(cross(turned, palm), fingers), dot(turned, palm));
                const Quat handWorld = normalize(axisAngle(fingers, roll) * aim);
                const auto idleHand = idle.bones.find("leftHand");
                const Quat idleLocal = idleHand == idle.bones.end() ? Quat{} : idleHand->second;
                rig.setRotation("leftHand", slerp(idleLocal, normalize(rig.normalizedWorld("leftLowerArm").conjugate()
                                                                       * handWorld), reaching));
                rig.solve();
            }
        }

        // Expressions: a soft smile and blinks when idle, narrowed eyes and gritted teeth in the gale.
        if (clock >= nextBlink && blinkStart < 0) {
            blinkStart = clock;
        }
        float blink = 0;
        if (blinkStart >= 0) {
            const float s = clock - blinkStart;
            blink = s < 0.06f ? s / 0.06f : std::max(0.0f, 1 - (s - 0.06f) / 0.10f);
            if (s > 0.16f) {
                blinkStart = -1;
                random = random * 1664525u + 1013904223u;
                nextBlink = clock + 1.8f + 3.2f * float(random >> 8) / float(1u << 24);
            }
        }
        rig.setExpression("blink", std::max(blink, 0.5f * braced));
        rig.setExpression("relaxed", 0.3f * (1 - braced));
        rig.setExpression("ih", 0.3f * braced);
        rig.simulateSprings(dt, wind, airDensity);
        rig.simulateGarments(dt, wind, airDensity);
    }
}
