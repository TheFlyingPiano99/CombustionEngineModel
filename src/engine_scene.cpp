#include "engine_scene.hpp"
#include <algorithm>
#include <cmath>
#include <numbers>

namespace {
    constexpr float tau = 2 * std::numbers::pi_v<float>;
    constexpr Vector4 casting{0.20f, 0.43f, 0.57f, 0};
    constexpr Vector4 dark{0.07f, 0.10f, 0.13f, 0};
    constexpr Vector4 steel{0.43f, 0.52f, 0.54f, 0};
    constexpr Vector4 brass{0.77f, 0.48f, 0.16f, 0};

    using Mesh = std::vector<EngineSceneVertex>;

    void tri(Mesh& mesh, Vector3 a, Vector3 b, Vector3 c, Vector4 material) {
        const auto n = Vector3Normalize(Vector3CrossProduct(Vector3Subtract(b, a), Vector3Subtract(c, a)));
        mesh.insert(mesh.end(), {{a, n, material}, {b, n, material}, {c, n, material}});
    }

    void quad(Mesh& mesh, Vector3 a, Vector3 b, Vector3 c, Vector3 d, Vector4 material) {
        tri(mesh, a, b, c, material);
        tri(mesh, a, c, d, material);
    }

    void box(Mesh& mesh, Vector3 c, Vector3 half, Vector4 material, Matrix rotation = MatrixIdentity()) {
        std::array<Vector3, 8> points;
        for (std::size_t i = 0; i < points.size(); ++i) {
            const Vector3 p{(i & 1) ? half.x : -half.x, (i & 2) ? half.y : -half.y, (i & 4) ? half.z : -half.z};
            points[i] = Vector3Add(c, Vector3Transform(p, rotation));
        }
        constexpr int faces[][4] = {{0, 4, 6, 2}, {1, 3, 7, 5}, {0, 1, 5, 4},
                                    {2, 6, 7, 3}, {0, 2, 3, 1}, {4, 5, 7, 6}};
        for (const auto& face : faces) {
            quad(mesh, points[face[0]], points[face[1]], points[face[2]], points[face[3]], material);
        }
    }

    void tube(Mesh& mesh, Vector3 a, Vector3 b, float r0, float r1, Vector4 material, bool caps = true) {
        const auto axis = Vector3Normalize(Vector3Subtract(b, a));
        const auto radial = Vector3Normalize(Vector3Perpendicular(axis));
        const auto tangent = Vector3CrossProduct(axis, radial);
        const auto ring = [&](int i, Vector3 c, float r) {
            const float angle = tau * float(i) / 10;
            return Vector3Add(c, Vector3Scale(Vector3Add(Vector3Scale(radial, std::cos(angle)),
                                                        Vector3Scale(tangent, std::sin(angle))), r));
        };
        for (int i = 0; i < 10; ++i) {
            const auto p = ring(i, a, r0), q = ring(i + 1, a, r0), s = ring(i, b, r1), t = ring(i + 1, b, r1);
            if (r1 > 0) {
                quad(mesh, p, q, t, s, material);
            } else {
                tri(mesh, p, q, b, material);
            }
            if (caps) {
                tri(mesh, a, q, p, material);
                if (r1 > 0) {
                    tri(mesh, b, s, t, material);
                }
            }
        }
    }

    Vector4 pipeColor(float kelvin) {
        const float warmth = std::clamp((kelvin - 300) / 360, 0.0f, 1.0f);
        const float glow = std::clamp((kelvin - 660) / 420, 0.0f, 1.0f);
        return {0.25f + 0.65f * warmth, 0.31f - 0.17f * warmth + 0.32f * glow,
                0.39f - 0.33f * warmth, 0.8f * glow};
    }
}

const std::vector<EngineSceneVertex>& EngineScene::build(const EngineSceneState<float>& state) {
    if (!sampled || state.time_s < previous.time_s) {
        plumes = {};
    } else if (state.time_s > previous.time_s) {
        const double dt = state.time_s - previous.time_s;
        const float response = float(-std::expm1(-dt / 0.075));
        for (std::size_t bank = 0; bank < plumes.size(); ++bank) {
            const auto& pipe = state.exhaust[bank];
            const double flow = std::max(0.0, (pipe.dischargedMass_kg - previous.exhaust[bank].dischargedMass_kg) / dt);
            const double burn = std::max(0.0, (pipe.burnedFuel_kg - previous.exhaust[bank].burnedFuel_kg) / dt);
            const float hot = std::clamp((pipe.gasTemperature_K - 300) / 400, 0.0f, 1.0f);
            const float smoke = float(std::clamp(34 * flow * pipe.exhaustFraction, 0.0, 1.0)) * (0.5f + 0.5f * hot);
            const float flame = flow > 0 ? float(std::clamp(3000 * burn, 0.0, 1.0)) : 0.0f;
            plumes[bank].smoke += response * (smoke - plumes[bank].smoke);
            plumes[bank].flame += response * (flame - plumes[bank].flame);
        }
    }
    sampled = true;
    previous = state;
    vertices.clear();
    buildMesh(state);
    return vertices;
}

void EngineScene::buildMesh(const EngineSceneState<float>& state) {
    auto& mesh = vertices;
    // The local longitudinal axis is X, matching the engine block's roll axis.
    box(mesh, {0, 0, -0.07f}, {1.02f, 0.40f, 0.27f}, casting);
    box(mesh, {0, 0, -0.36f}, {0.81f, 0.30f, 0.14f}, dark);
    box(mesh, {0, 0, 0.43f}, {0.85f, 0.21f, 0.16f}, casting);
    box(mesh, {0, 0, 0.64f}, {0.32f, 0.20f, 0.11f}, brass);
    tube(mesh, {-1.14f, 0, 0}, {-1.01f, 0, 0}, 0.30f, 0.38f, steel);
    tube(mesh, {1.00f, 0, 0}, {1.31f, 0, 0}, 0.35f, 0.20f, steel);
    tube(mesh, {1.31f, 0, 0}, {1.57f, 0, 0}, 0.10f, 0.10f, dark);

    for (std::size_t bank = 0; bank < state.exhaust.size(); ++bank) {
        const float side = bank == 0 ? -1.0f : 1.0f;
        const auto tint = pipeColor(state.exhaust[bank].wallTemperature_K);
        const auto tilt = MatrixRotateX(-side * tau / 8);
        for (int cylinder = 0; cylinder < 4; ++cylinder) {
            const float x = (float(cylinder) - 1.5f) * 0.49f + 0.055f * side;
            const Vector3 boreBase{x, 0.22f * side, 0.14f};
            const Vector3 head{x, 0.63f * side, 0.58f};
            tube(mesh, boreBase, Vector3Lerp(boreBase, head, 0.82f), 0.21f, 0.21f, casting);
            box(mesh, head, {0.226f, 0.226f, 0.12f}, steel, tilt);
            box(mesh, {x, 0.76f * side, 0.71f}, {0.215f, 0.20f, 0.08f}, dark, tilt);
            const Vector3 flange{x, 0.81f * side, 0.51f};
            const Vector3 bend{x - 0.06f, 0.97f * side, 0.43f};
            const Vector3 collector{x - 0.15f, 1.04f * side, 0.22f};
            tube(mesh, flange, bend, 0.068f, 0.068f, tint);
            tube(mesh, bend, collector, 0.068f, 0.075f, tint);
        }
        const Vector3 end{-1.49f, 1.13f * side, 0.13f};
        const Vector3 elbow{-1.10f, 1.04f * side, 0.22f};
        tube(mesh, {0.74f, 1.04f * side, 0.22f}, elbow, 0.073f, 0.11f, tint);
        tube(mesh, elbow, end, 0.11f, 0.105f, tint, false);
        const auto outletAxis = Vector3Normalize(Vector3Subtract(end, elbow));
        const auto rim = Vector3Add(end, Vector3Scale(outletAxis, 0.05f));
        tube(mesh, end, rim, 0.112f, 0.112f, steel, false);
        tube(mesh, Vector3Subtract(end, Vector3Scale(outletAxis, 0.025f)), end, 0.105f, 0.104f, dark);

        const float smoke = plumes[bank].smoke;
        const float flame = plumes[bank].flame;
        const float time = float(std::fmod(state.time_s, 1000.0));
        const float flameLength = std::sqrt(flame) * 0.75f * (0.88f + 0.18f * std::sin(time * 89 + side));
        if (smoke > 0.018f) {
            for (int i = 0; i < 8; ++i) {
                const float phase = std::fmod(time * 2.0f + float(i) / 8, 1.0f);
                const float radius = (0.067f + 0.19f * phase) * std::sqrt(smoke)
                    * std::min(1.0f, 6 * (1 - phase));
                const float distance = (0.2f + 1.15f * phase) * std::sqrt(smoke) + flameLength * 0.8f;
                Vector3 p = Vector3Add(rim, Vector3Scale(outletAxis, distance));
                p.y += 0.10f * phase * std::sin(17 * phase + float(i));
                p.z += 0.20f * phase * phase;
                const float shade = 0.24f + 0.36f * phase;
                const Vector4 ash{shade, shade + 0.035f, shade + 0.065f, 0.45f};
                tube(mesh, {p.x, p.y, p.z - radius * 0.55f}, {p.x, p.y, p.z + radius * 0.18f},
                     radius * 0.55f, radius, ash);
                tube(mesh, {p.x, p.y, p.z + radius * 0.18f}, {p.x, p.y, p.z + radius * 0.68f},
                     radius, radius * 0.37f, ash);
            }
        }
        if (flame > 0.012f) {
            const Vector3 tip = Vector3Add(rim, Vector3Scale(outletAxis, flameLength));
            const Vector3 root = Vector3Add(rim, Vector3Scale(outletAxis, 0.015f));
            tube(mesh, root, tip, 0.082f * std::sqrt(flame), 0, {1, 0.25f, 0.025f, 1});
            tube(mesh, Vector3Add(root, {0, 0, 0.035f}),
                 Vector3Add(Vector3Lerp(root, tip, 0.62f), {0, 0, 0.035f}),
                 0.037f * std::sqrt(flame), 0, {1, 0.80f, 0.22f, 1});
        }
    }

    const Vector3 hub{1.60f, 0, 0};
    for (int blade = 0; blade < 3; ++blade) {
        const float angle = state.propellerAngle_rad + tau * float(blade) / 3;
        const auto spin = MatrixRotateX(angle);
        const auto bladePoint = [&](float radius, float sweep) {
            return Vector3Add(hub, Vector3Transform({0, sweep, radius}, spin));
        };
        box(mesh, bladePoint(0.59f, 0), {0.041f, 0.088f, 0.44f}, dark, spin);
        box(mesh, bladePoint(1.08f, -0.021f), {0.035f, 0.062f, 0.085f}, brass, spin);
    }
    tube(mesh, {1.49f, 0, 0}, {1.77f, 0, 0}, 0.18f, 0.14f, steel);
    tube(mesh, {1.77f, 0, 0}, {1.90f, 0, 0}, 0.14f, 0.025f, brass);

    const auto& [roll, pitch, yaw] = state.block.orientation_rad;
    const auto& [x, y, z] = state.block.position_m;
    // Small mount movements are exaggerated for readability, without accumulating a second animation.
    const auto rotation = MatrixRotateXYZ({roll * 6, pitch * 6, yaw * 6});
    const Vector3 offset{std::tanh(45 * x) * 0.40f, std::tanh(45 * y) * 0.40f, std::tanh(45 * z) * 0.40f};
    for (auto& vertex : mesh) {
        vertex.position = Vector3Add(Vector3Transform(vertex.position, rotation), offset);
        vertex.normal = Vector3Transform(vertex.normal, rotation);
    }
    box(mesh, {0, 0, -1.48f}, {2.30f, 1.65f, 0.08f}, {0.19f, 0.23f, 0.26f, 0});
    for (const float xMount : {-0.68f, 0.68f}) {
        for (const float yMount : {-0.40f, 0.40f}) {
            const Vector3 foot{xMount, 1.6f * yMount, -1.39f};
            const Vector3 block = Vector3Add(Vector3Transform({xMount, yMount, -0.24f}, rotation), offset);
            tube(mesh, foot, block, 0.052f, 0.052f, steel);
            box(mesh, foot, {0.15f, 0.13f, 0.025f}, dark);
        }
    }
}
