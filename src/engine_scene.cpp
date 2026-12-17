#include "engine_scene.hpp"
#include <algorithm>
#include <cmath>
#include <iostream>
#include <numbers>
#include <string>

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

    constexpr float unitsPerMeter = test_stand::unitsPerMeter;

    // Faces of a closed surface wound so their normals point away from an interior point.
    void outwardQuad(Mesh& mesh, Vector3 a, Vector3 b, Vector3 c, Vector3 d, Vector3 inside, Vector4 material) {
        const auto n = Vector3CrossProduct(Vector3Subtract(b, a), Vector3Subtract(c, a));
        if (Vector3DotProduct(n, Vector3Subtract(a, inside)) < 0) {
            std::swap(b, d);
        }
        quad(mesh, a, b, c, d, material);
    }

    void outwardTri(Mesh& mesh, Vector3 a, Vector3 b, Vector3 c, Vector3 inside, Vector4 material) {
        const auto n = Vector3CrossProduct(Vector3Subtract(b, a), Vector3Subtract(c, a));
        if (Vector3LengthSqr(n) < 1e-14f) {
            return;
        }
        if (Vector3DotProduct(n, Vector3Subtract(a, inside)) < 0) {
            std::swap(b, c);
        }
        tri(mesh, a, b, c, material);
    }

    /*
        A tractor blade along +Z of the hub frame, turning toward -Y and pulling toward +X. Stations give a
        round shank, a planform widest at 60% radius and a rounded tip; the pitch angle follows the constant
        geometric pitch of the propeller's design, every section turned by the pitch control's offset as the hub
        turns the blade about its span, and the sections are cambered airfoils thinning toward the tip.
    */
    void blade(Mesh& mesh, Vector3 hub, Matrix spin, float radius, float pitchToDiameter, float pitchOffset_rad,
               Vector4 paint, Vector4 tipPaint) {
        struct Station {
            float r, chord, thickness;
        };
        constexpr Station stations[] = {
            {0.10f, 0.075f, 0.95f}, {0.18f, 0.085f, 0.70f}, {0.26f, 0.125f, 0.36f}, {0.36f, 0.160f, 0.22f},
            {0.48f, 0.178f, 0.15f}, {0.60f, 0.182f, 0.12f}, {0.72f, 0.172f, 0.10f}, {0.82f, 0.152f, 0.085f},
            {0.90f, 0.124f, 0.075f}, {0.95f, 0.096f, 0.07f}, {0.985f, 0.058f, 0.07f}, {1.0f, 0.020f, 0.07f}};
        constexpr float profile[] = {0.0f, 0.02f, 0.07f, 0.16f, 0.30f, 0.48f, 0.66f, 0.84f, 1.0f};
        constexpr int sides = std::size(profile);
        const float pitchPerRadius = 2 * pitchToDiameter;
        const auto section = [&](const Station& s) {
            std::array<Vector3, 2 * sides - 2> ring;
            const float beta = std::atan(pitchPerRadius / (tau * s.r)) + pitchOffset_rad;
            const float chord = s.chord * radius;
            const Vector3 alongChord{-std::sin(beta), std::cos(beta), 0}; // leading to trailing edge
            const Vector3 suction{std::cos(beta), std::sin(beta), 0};     // faces forward
            for (int i = 0; i < sides; ++i) {
                const float x = profile[i];
                const float half = 5 * s.thickness * (0.2969f * std::sqrt(x) - 0.126f * x - 0.3516f * x * x
                                                      + 0.2843f * x * x * x - 0.1036f * x * x * x * x);
                const float camber = 0.25f * s.thickness * 4 * x * (1 - x) * std::min(1.0f, 3 * (s.r - 0.1f));
                const auto at = [&](float normal) {
                    const Vector3 local = Vector3Add(Vector3Add({0, 0, s.r * radius},
                        Vector3Scale(alongChord, (x - 0.35f) * chord)), Vector3Scale(suction, normal * chord));
                    return Vector3Add(hub, Vector3Transform(local, spin));
                };
                ring[i] = at(camber + half);
                if (i > 0 && i < sides - 1) {
                    ring[2 * sides - 2 - i] = at(camber - half);
                }
            }
            return std::pair{ring, Vector3Add(hub, Vector3Transform({0, 0, s.r * radius}, spin))};
        };
        auto [inner, innerCenter] = section(stations[0]);
        for (std::size_t k = 1; k < std::size(stations); ++k) {
            const auto [outer, outerCenter] = section(stations[k]);
            const Vector4 material = stations[k].r > 0.93f ? tipPaint : paint;
            const auto center = Vector3Lerp(innerCenter, outerCenter, 0.5f);
            for (std::size_t i = 0; i < inner.size(); ++i) {
                const std::size_t j = (i + 1) % inner.size();
                outwardQuad(mesh, inner[i], inner[j], outer[j], outer[i], center, material);
            }
            inner = outer;
            innerCenter = outerCenter;
        }
        for (std::size_t i = 0; i < inner.size(); ++i) {
            const std::size_t j = (i + 1) % inner.size();
            const auto n = Vector3CrossProduct(Vector3Subtract(inner[i], innerCenter),
                                               Vector3Subtract(inner[j], innerCenter));
            const auto radial = Vector3Subtract(innerCenter, hub);
            if (Vector3DotProduct(n, radial) > 0) {
                tri(mesh, innerCenter, inner[i], inner[j], tipPaint);
            } else {
                tri(mesh, innerCenter, inner[j], inner[i], tipPaint);
            }
        }
    }

    // Ogive spinner from the backplate at x0 to the point at x1.
    void spinner(Mesh& mesh, float x0, float x1, float radius, Vector4 material) {
        constexpr int segments = 7;
        const auto profile = [&](int i) {
            const float t = float(i) / segments;
            return std::pair{x0 + (x1 - x0) * t, radius * std::sqrt(std::max(0.0f, 1 - t * t * t))};
        };
        for (int i = 0; i < segments; ++i) {
            const auto [xa, ra] = profile(i);
            const auto [xb, rb] = profile(i + 1);
            tube(mesh, {xa, 0, 0}, {xb, 0, 0}, ra, i + 1 == segments ? 0 : rb, material, i == 0);
        }
    }
}

namespace {
    // An exhaust outlet in the block frame (scene units), with its plume size relative to the V8's.
    struct Outlet {
        Vector3 rim;
        Vector3 axis;
        std::size_t bank;
        float size;
        float seed;
    };

    Vector3 meters(float x, float y, float z) { return {x * unitsPerMeter, y * unitsPerMeter, z * unitsPerMeter}; }

    // Exhaust smoke puffs drifting from the outlet and rising, and the flame of fuel burning in the pipe.
    void plume(Mesh& mesh, const Outlet& outlet, float smoke, float flame, float time, int puffs) {
        const float s = outlet.size;
        const auto& rim = outlet.rim;
        const auto& axis = outlet.axis;
        const float flameLength = std::sqrt(flame) * 0.75f * s * (0.88f + 0.18f * std::sin(time * 89 + outlet.seed));
        if (smoke > 0.018f) {
            for (int i = 0; i < puffs; ++i) {
                const float phase = std::fmod(time * 2.0f + float(i) / float(puffs) + 0.37f * outlet.seed, 1.0f);
                const float radius = s * (0.067f + 0.19f * phase) * std::sqrt(smoke)
                    * std::min(1.0f, 6 * (1 - phase));
                const float distance = s * (0.2f + 1.15f * phase) * std::sqrt(smoke) + flameLength * 0.8f;
                Vector3 p = Vector3Add(rim, Vector3Scale(axis, distance));
                p.y += s * 0.10f * phase * std::sin(17 * phase + float(i) + outlet.seed);
                p.z += s * 0.20f * phase * phase;
                const float shade = 0.24f + 0.36f * phase;
                const Vector4 ash{shade, shade + 0.035f, shade + 0.065f, 0.45f};
                tube(mesh, {p.x, p.y, p.z - radius * 0.55f}, {p.x, p.y, p.z + radius * 0.18f},
                     radius * 0.55f, radius, ash);
                tube(mesh, {p.x, p.y, p.z + radius * 0.18f}, {p.x, p.y, p.z + radius * 0.68f},
                     radius, radius * 0.37f, ash);
            }
        }
        if (flame > 0.012f) {
            const Vector3 tip = Vector3Add(rim, Vector3Scale(axis, flameLength));
            const Vector3 root = Vector3Add(rim, Vector3Scale(axis, 0.015f * s));
            tube(mesh, root, tip, 0.082f * s * std::sqrt(flame), 0, {1, 0.25f, 0.025f, 1});
            tube(mesh, Vector3Add(root, {0, 0, 0.035f * s}),
                 Vector3Add(Vector3Lerp(root, tip, 0.62f), {0, 0, 0.035f * s}),
                 0.037f * s * std::sqrt(flame), 0, {1, 0.80f, 0.22f, 1});
        }
    }

    // The 8.2 litre 90-degree V8: four cylinders a bank, each bank's stubs gathered into one collector.
    void v8Engine(Mesh& mesh, const EngineSceneState<float>& state, std::vector<Outlet>& outlets) {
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
            outlets.push_back({rim, outletAxis, bank, 1.0f, side});
        }
    }

    /*
        The 27 litre 60-degree V12, Merlin-like: six cylinders a bank under twin overhead cam covers, a short
        ejector stub per cylinder, the spur reduction gear nose with the coolant header tank above it, the
        supercharger behind the block and the updraught carburettor and intake trunk underneath.
    */
    void v12Engine(Mesh& mesh, const EngineSceneState<float>& state, std::vector<Outlet>& outlets) {
        const auto& m = meters;
        constexpr float u = unitsPerMeter;
        box(mesh, m(0, 0, -0.06f), m(0.56f, 0.21f, 0.16f), casting);
        box(mesh, m(0, 0, -0.27f), m(0.46f, 0.15f, 0.06f), dark);
        tube(mesh, m(0.56f, 0, 0), m(0.74f, 0, 0), 0.23f * u, 0.17f * u, casting);
        tube(mesh, m(0.74f, 0, 0), m(0.80f, 0, 0), 0.08f * u, 0.08f * u, dark);
        box(mesh, m(0.60f, 0, 0.36f), m(0.07f, 0.20f, 0.07f), brass);
        box(mesh, m(-0.60f, 0, 0.02f), m(0.05f, 0.22f, 0.20f), casting);
        tube(mesh, m(-0.65f, 0, -0.02f), m(-0.87f, 0, -0.02f), 0.20f * u, 0.18f * u, steel);
        box(mesh, m(-0.80f, 0, -0.29f), m(0.08f, 0.10f, 0.07f), brass);
        tube(mesh, m(-0.72f, 0, -0.33f), m(0.30f, 0, -0.37f), 0.055f * u, 0.065f * u, dark);
        box(mesh, m(0, 0, 0.30f), m(0.50f, 0.06f, 0.05f), dark);
        constexpr float bankHalfAngle = tau / 12;
        constexpr float cylinderPitch_m = 0.1372f + 0.025f;
        for (std::size_t bank = 0; bank < state.exhaust.size(); ++bank) {
            const float side = bank == 0 ? -1.0f : 1.0f;
            const float c = std::cos(bankHalfAngle), s = std::sin(bankHalfAngle);
            // along: up the cylinder axis; out: across the bank, away from the vee.
            const auto at = [&](float along, float out, float x) {
                return m(x, side * (s * along + c * out), c * along - s * out);
            };
            const auto tilt = MatrixRotateX(-side * bankHalfAngle);
            box(mesh, at(0.24f, 0, 0), m(0.52f, 0.11f, 0.13f), casting, tilt);
            box(mesh, at(0.40f, 0, 0), m(0.52f, 0.12f, 0.04f), steel, tilt);
            box(mesh, at(0.47f, 0, 0), m(0.50f, 0.085f, 0.035f), casting, tilt);
            box(mesh, at(0.51f, 0, 0), m(0.46f, 0.02f, 0.012f), steel, tilt);
            tube(mesh, at(0.42f, -0.10f, -0.50f), at(0.42f, -0.10f, 0.55f), 0.018f * u, 0.018f * u, brass);
            tube(mesh, at(0.42f, -0.10f, 0.55f), m(0.60f, 0.10f * side, 0.36f), 0.018f * u, 0.018f * u, brass);
            tube(mesh, m(-0.62f, 0.12f * side, 0.25f), m(-0.75f, 0.12f * side, 0.25f), 0.045f * u, 0.045f * u,
                 dark);
            const auto tint = pipeColor(state.exhaust[bank].wallTemperature_K);
            for (int cylinder = 0; cylinder < 6; ++cylinder) {
                const float x = (float(cylinder) - 2.5f) * cylinderPitch_m;
                const Vector3 base = at(0.33f, 0.10f, x);
                const Vector3 end = at(0.31f, 0.20f, x - 0.06f);
                tube(mesh, base, end, 0.026f * u, 0.031f * u, tint, false);
                const auto axis = Vector3Normalize(Vector3Subtract(end, base));
                tube(mesh, Vector3Subtract(end, Vector3Scale(axis, 0.01f * u)), end, 0.028f * u, 0.028f * u, dark);
                outlets.push_back({end, axis, bank, 0.45f, side * 3 + float(cylinder) * 1.7f});
            }
        }
    }

    /*
        The 50 cc single: a round crankcase with the drive nose ahead, the finned barrel and head with its spark
        plug on top, the tuned expansion chamber curling aft along the left side and the slide carburettor on the
        right.
    */
    void twoStrokeEngine(Mesh& mesh, const EngineSceneState<float>& state, std::vector<Outlet>& outlets) {
        const auto& m = meters;
        constexpr float u = unitsPerMeter;
        const Vector4 fins{0.30f, 0.53f, 0.66f, 0};
        tube(mesh, m(-0.035f, 0, 0), m(0.035f, 0, 0), 0.055f * u, 0.055f * u, casting);
        box(mesh, m(0, 0, 0.03f), m(0.035f, 0.04f, 0.03f), casting);
        tube(mesh, m(0.035f, 0, 0), m(0.075f, 0, 0), 0.024f * u, 0.017f * u, casting);
        tube(mesh, m(0.075f, 0, 0), m(0.10f, 0, 0), 0.008f * u, 0.008f * u, steel);
        tube(mesh, m(0.096f, 0, 0), m(0.106f, 0, 0), 0.022f * u, 0.022f * u, steel);
        tube(mesh, m(-0.035f, 0, 0), m(-0.05f, 0, 0), 0.046f * u, 0.046f * u, dark);
        box(mesh, m(-0.045f, 0.045f, 0.045f), m(0.01f, 0.015f, 0.02f), dark);
        tube(mesh, m(0, 0, 0.04f), m(0, 0, 0.12f), 0.026f * u, 0.026f * u, casting);
        for (int fin = 0; fin < 8; ++fin) {
            const float z = 0.047f + 0.0095f * float(fin);
            tube(mesh, m(0, 0, z), m(0, 0, z + 0.0035f), 0.05f * u, 0.05f * u, fins);
        }
        tube(mesh, m(0, 0, 0.12f), m(0, 0, 0.132f), 0.042f * u, 0.036f * u, steel);
        tube(mesh, m(0, 0, 0.132f), m(0, 0, 0.152f), 0.007f * u, 0.007f * u, {0.92f, 0.92f, 0.88f, 0});
        tube(mesh, m(0, 0, 0.150f), m(0, 0, 0.170f), 0.010f * u, 0.009f * u, dark);
        tube(mesh, m(0, 0.045f, -0.005f), m(0, 0.075f, -0.005f), 0.012f * u, 0.012f * u, dark);
        box(mesh, m(0, 0.09f, -0.005f), m(0.015f, 0.015f, 0.02f), brass);
        tube(mesh, m(0, 0.105f, -0.005f), m(0, 0.125f, -0.005f), 0.012f * u, 0.019f * u, steel, false);

        const auto tint = pipeColor(state.exhaust[0].wallTemperature_K);
        struct Station {
            Vector3 p;
            float r;
        };
        const Station pipe[] = {{m(0, -0.030f, 0.075f), 0.011f}, {m(0, -0.062f, 0.062f), 0.012f},
                                {m(-0.022f, -0.078f, 0.030f), 0.013f}, {m(-0.045f, -0.082f, 0.0f), 0.014f},
                                {m(-0.13f, -0.085f, -0.025f), 0.034f}, {m(-0.21f, -0.085f, -0.030f), 0.034f},
                                {m(-0.27f, -0.085f, -0.034f), 0.012f}};
        for (std::size_t i = 0; i + 1 < std::size(pipe); ++i) {
            tube(mesh, pipe[i].p, pipe[i + 1].p, pipe[i].r * u, pipe[i + 1].r * u, tint);
        }
        const Vector3 stingerEnd = m(-0.31f, -0.085f, -0.036f);
        tube(mesh, pipe[6].p, stingerEnd, 0.007f * u, 0.007f * u, tint, false);
        outlets.push_back({stingerEnd, Vector3Normalize(Vector3Subtract(stingerEnd, pipe[6].p)), 0, 0.3f, 0});
    }

    // Exhaust gas flow of the model relative to a V8 bank: the plume gains are tuned on the V8.
    float exhaustFlowScale(EngineSceneModel model) {
        switch (model) {
        case EngineSceneModel::v12: return 0.21f;
        case EngineSceneModel::singleTwoStroke: return 12.0f;
        default: return 1.0f;
        }
    }

    /*
        The fixed test stand under the engine mounts: a deck, two bearers on four splayed posts with diagonal
        braces, and rubber isolators up to the moving lugs. Members scale with the engine, sized on the V8's.
    */
    void testStand(Mesh& mesh, const test_stand::Layout& stand, float deckTop, Matrix rotation, Vector3 offset) {
        const float s = stand.size;
        const float t = std::max(s, 0.45f);
        const Vector3 lug = meters(stand.mount_m[0], stand.mount_m[1], stand.mount_m[2]);
        const Vector4 standPaint{0.30f, 0.34f, 0.30f, 0};
        const float deckX0 = stand.deckX_m[0] * unitsPerMeter, deckX1 = stand.deckX_m[1] * unitsPerMeter;
        box(mesh, {0.5f * (deckX0 + deckX1), 0, deckTop - 0.08f},
            {0.5f * (deckX1 - deckX0), stand.deckHalfWidth_m * unitsPerMeter, 0.08f}, {0.19f, 0.23f, 0.26f, 0});
        const float bearerZ = lug.z - 0.26f * s;
        const float postX = lug.x + 0.17f * s;
        const float footY = lug.y + 0.61f * s;
        for (const float side : {-1.0f, 1.0f}) {
            box(mesh, {0, lug.y * side, bearerZ}, {lug.x + 0.27f * s, 0.06f * t, 0.06f * t}, standPaint);
            for (const float xPost : {-postX, postX}) {
                const Vector3 top{xPost, lug.y * side, bearerZ - 0.06f * t};
                const Vector3 foot{xPost * 1.25f, footY * side, deckTop};
                tube(mesh, foot, top, 0.075f * t, 0.06f * t, standPaint);
                box(mesh, foot, {0.18f * t, 0.15f * t, 0.025f * t}, dark);
            }
            tube(mesh, {-1.25f * postX, footY * side, deckTop + 0.1f * t}, {postX, lug.y * side, bearerZ - 0.08f * t},
                 0.035f * t, 0.035f * t, standPaint);
        }
        for (const float xMount : {-lug.x, lug.x}) {
            for (const float yMount : {-lug.y, lug.y}) {
                const Vector3 moving = Vector3Add(Vector3Transform({xMount, yMount, lug.z - 0.05f * s}, rotation), offset);
                tube(mesh, {xMount, yMount, bearerZ + 0.06f * t}, moving, 0.06f * t, 0.05f * t, dark);
            }
        }
    }
}

const std::vector<EngineSceneVertex>& EngineScene::build(const EngineSceneState<float>& state,
                                                       CFD_simulation* airflow) {
    const float propellerDiameter_m = state.propellerDiameter_m > 0 ? state.propellerDiameter_m : 2.1f;
    if (!sampled || state.time_s < previous.time_s || !engineer
        || propellerDiameter_m != engineerPropellerDiameter_m || state.model != engineerModel) {
        // A new run: the engineer's clothes settle again from rest. A new stand puts her back on her spot.
        if (engineer && state.model != engineerModel) {
            engineerFeet_m.reset();
            engineerHeading_rad.reset();
        }
        resetEngineer(state.model, propellerDiameter_m);
        setFlowObstaclePose(flowObstaclePose);
        dust.clear();
        smoke.clear();
    }
    if (airflow) {
        airflow->setSwitchableObstaclesEnabled(wing);
        if (airflow->getInstanceId() != syncedAirflow || obstacleVersion != syncedObstacleVersion) {
            syncedAirflow = airflow->getInstanceId();
            syncedObstacleVersion = obstacleVersion;
            airflow->setObstacleGroup(test_stand::engineerObstacleGroup,
                                      engineerEnabled ? engineer->airflowObstacles()
                                                      : std::vector<CFD_simulation::Obstacle>{});
            airflow->setObstacleGroup(test_stand::flowObstacleGroup,
                                      {test_stand::flowObstacle(state.model, propellerDiameter_m, flowObstaclePose)
                                           .airflowObstacle()});
        }
    }
    if (sampled && state.time_s > previous.time_s) {
        if (engineerEnabled) {
            advanceAirflow(float(state.time_s - previous.time_s), airflow);
        } else if (airflow) {
            airflow->setBodyForces({});
        }
        advanceDust(float(state.time_s - previous.time_s), airflow);
        advanceSmoke(float(state.time_s - previous.time_s), state, airflow);
    }
    if (!sampled || state.time_s < previous.time_s) {
        plumes = {};
    } else if (state.time_s > previous.time_s) {
        const double dt = state.time_s - previous.time_s;
        const float response = float(-std::expm1(-dt / 0.075));
        const double scale = exhaustFlowScale(state.model);
        for (std::size_t bank = 0; bank < plumes.size(); ++bank) {
            const auto& pipe = state.exhaust[bank];
            const double flow = std::max(0.0, (pipe.dischargedMass_kg - previous.exhaust[bank].dischargedMass_kg) / dt);
            const double burn = std::max(0.0, (pipe.burnedFuel_kg - previous.exhaust[bank].burnedFuel_kg) / dt);
            const float hot = std::clamp((pipe.gasTemperature_K - 300) / 400, 0.0f, 1.0f);
            const float smoke = float(std::clamp(34 * scale * flow * pipe.exhaustFraction, 0.0, 1.0))
                                * (0.5f + 0.5f * hot);
            const float flame = flow > 0 ? float(std::clamp(3000 * scale * burn, 0.0, 1.0)) : 0.0f;
            plumes[bank].smoke += response * (smoke - plumes[bank].smoke);
            plumes[bank].flame += response * (flame - plumes[bank].flame);
        }
    }
    sampled = true;
    previous = state;
    vertices.clear();
    buildMesh(state, vertices);
    propellerVertexStart = vertices.size();
    propellerVertices.clear();
    buildPropeller(state, propellerVertices);
    const Matrix spin = getPropellerTransform(state);
    Matrix turn = spin;
    turn.m12 = turn.m13 = turn.m14 = 0;
    for (auto vertex : propellerVertices) {
        vertex.position = Vector3Transform(vertex.position, spin);
        vertex.normal = Vector3Transform(vertex.normal, turn);
        vertices.push_back(vertex);
    }
    meshVertexCount = vertices.size();
    if (!engineerEnabled) {
        characterVertices.clear();
    } else if (rig) {
        if (clothSkirt) {
            buildSkirt();
        }
        buildCharacter();
    } else {
        buildEngineer();
    }
    dustVertexStart = vertices.size();
    buildDust(state);
    buildSmoke();
    return vertices;
}

namespace {
    // The engine block's mount pose: small mount movements are exaggerated for readability, without
    // accumulating a second animation; the exaggeration saturates so a violently shaking small engine stays on
    // its stand.
    std::pair<Matrix, Vector3> blockPose(const EngineSceneState<float>& state) {
        const auto stand = test_stand::layout(state.model);
        const auto& [roll, pitch, yaw] = state.block.orientation_rad;
        const auto& [x, y, z] = state.block.position_m;
        const auto exaggerate = [](float angle) { return 0.3f * std::tanh(20 * angle); };
        const float reach = 0.40f * stand.size;
        return {MatrixRotateXYZ({exaggerate(roll), exaggerate(pitch), exaggerate(yaw)}),
                {std::tanh(45 * x) * reach, std::tanh(45 * y) * reach, std::tanh(45 * z) * reach}};
    }

    // A matrix turning a box's local axes onto an obstacle's frame: x along forward, y along the span, z up.
    Matrix frameMatrix(const test_stand::FlowObstacle& o) {
        Matrix m = MatrixIdentity();
        m.m0 = o.forward[0]; m.m1 = o.forward[1]; m.m2 = o.forward[2];
        m.m4 = o.span[0]; m.m5 = o.span[1]; m.m6 = o.span[2];
        m.m8 = o.up[0]; m.m9 = o.up[1]; m.m10 = o.up[2];
        return m;
    }

    Vector3 toScene(const std::array<float, 3>& world_m) {
        return {world_m[0] * unitsPerMeter, world_m[1] * unitsPerMeter, world_m[2] * unitsPerMeter};
    }

    void sphere(Mesh& mesh, Vector3 centre, float radius, Vector4 material, int slices = 18, int stacks = 10) {
        const auto point = [&](int stack, int slice) {
            const float polar = std::numbers::pi_v<float> * float(stack) / float(stacks);
            const float azimuth = tau * float(slice) / float(slices);
            return Vector3Add(centre, Vector3Scale({std::sin(polar) * std::cos(azimuth),
                                                    std::sin(polar) * std::sin(azimuth), std::cos(polar)}, radius));
        };
        for (int stack = 0; stack < stacks; ++stack) {
            for (int slice = 0; slice < slices; ++slice) {
                const auto a = point(stack, slice), b = point(stack + 1, slice), c = point(stack + 1, slice + 1),
                           d = point(stack, slice + 1);
                if (stack == 0) {
                    outwardTri(mesh, a, b, c, centre, material);
                } else if (stack + 1 == stacks) {
                    outwardTri(mesh, a, b, d, centre, material);
                } else {
                    outwardQuad(mesh, a, b, c, d, centre, material);
                }
            }
        }
    }

    /*
        A wing section as on a cutaway drawing: an aluminium skin over the airfoil, sawn off square at both ends
        where the red cut faces show the front and rear spars. The airfoil, chord and frame are those the CFD
        voxelises.
    */
    void cutawayWing(Mesh& mesh, const test_stand::FlowObstacle& wing) {
        constexpr Vector4 skin{0.80f, 0.82f, 0.85f, 0};
        constexpr Vector4 cut{0.82f, 0.20f, 0.13f, 0};
        constexpr Vector4 spar{0.30f, 0.32f, 0.36f, 0};
        // Chord fraction x and height y, in chords, at a fraction of the span.
        const auto point = [&](float x, float y, float spanFraction) { return toScene(wing.wingPoint(x, y, spanFraction)); };
        constexpr int stations = 28;
        std::array<float, stations + 1> x;
        for (int i = 0; i <= stations; ++i) {
            x[i] = 0.5f * (1 - std::cos(std::numbers::pi_v<float> * float(i) / stations));
        }
        const auto upper = [&](int i, float end) {
            return point(x[i], wing.airfoil.camberLine(x[i]) + wing.airfoil.halfThickness(x[i]), end);
        };
        const auto lower = [&](int i, float end) {
            return point(x[i], wing.airfoil.camberLine(x[i]) - wing.airfoil.halfThickness(x[i]), end);
        };
        const Vector3 spanDirection{wing.span[0], wing.span[1], wing.span[2]};
        for (int i = 0; i < stations; ++i) {
            const float xm = 0.5f * (x[i] + x[i + 1]);
            const auto inside = point(xm, wing.airfoil.camberLine(xm), 0.5f);
            outwardQuad(mesh, upper(i, 0), upper(i + 1, 0), upper(i + 1, 1), upper(i, 1), inside, skin);
            outwardQuad(mesh, lower(i, 0), lower(i + 1, 0), lower(i + 1, 1), lower(i, 1), inside, skin);
            // The cut faces, strip by strip between the surfaces.
            for (const float end : {0.0f, 1.0f}) {
                const Vector3 into = Vector3Scale(spanDirection, end == 0 ? 1.0f : -1.0f);
                const auto a = upper(i, end), b = upper(i + 1, end), d = lower(i + 1, end), e = lower(i, end);
                if (i == 0) {
                    outwardTri(mesh, a, b, d, Vector3Add(b, into), cut);
                } else {
                    outwardQuad(mesh, a, b, d, e, Vector3Add(b, into), cut);
                }
            }
        }
        // Spars standing just proud of the cut faces.
        const float spanHalf = (0.5f * wing.span_m + 0.006f) * unitsPerMeter;
        for (const float xs : {0.25f, 0.68f}) {
            const float height = 0.86f * wing.airfoil.halfThickness(xs) * wing.chord_m * unitsPerMeter;
            box(mesh, point(xs, wing.airfoil.camberLine(xs), 0.5f),
                {0.018f * wing.chord_m * unitsPerMeter, spanHalf, height}, spar, frameMatrix(wing));
        }
    }

    // The flow obstacle behind the engine on a post from the deck: a wing section, a flat plate, a cylinder
    // (rounded at its ends like the CFD's capsule), a sphere or a cube.
    void flowObstacleMesh(Mesh& mesh, const test_stand::FlowObstacle& obstacle, float deckTop) {
        using Type = test_stand::FlowObstacleType;
        constexpr Vector4 skin{0.80f, 0.82f, 0.85f, 0};
        constexpr Vector4 spar{0.30f, 0.32f, 0.36f, 0};
        const Vector3 centre = toScene(obstacle.centre_m);
        switch (obstacle.type) {
        case Type::camberedWing:
        case Type::symmetricWing:
            cutawayWing(mesh, obstacle);
            break;
        case Type::flatPlate:
        case Type::cube:
            box(mesh, centre, Vector3Scale({0.5f * obstacle.chord_m, 0.5f * obstacle.span_m, 0.5f * obstacle.thickness_m},
                                           unitsPerMeter), skin, frameMatrix(obstacle));
            break;
        case Type::cylinder: {
            const float radius = 0.5f * obstacle.thickness_m;
            const float half = std::max(0.5f * obstacle.span_m - radius, 0.0f);
            const auto a = toScene(obstacle.at(0, -half, 0)), b = toScene(obstacle.at(0, half, 0));
            tube(mesh, a, b, radius * unitsPerMeter, radius * unitsPerMeter, skin, false);
            sphere(mesh, a, radius * unitsPerMeter, skin);
            sphere(mesh, b, radius * unitsPerMeter, skin);
            break;
        }
        case Type::sphere:
            sphere(mesh, centre, 0.5f * obstacle.thickness_m * unitsPerMeter, skin);
            break;
        }
        // The post up into its middle from the deck.
        const float post = 0.035f * obstacle.chord_m * unitsPerMeter;
        if (centre.z > deckTop + post) {
            tube(mesh, {centre.x, centre.y, deckTop}, centre, post, post, spar);
            box(mesh, {centre.x, centre.y, deckTop + 0.4f * post}, {3 * post, 3 * post, 0.4f * post}, spar);
        }
    }

    // The smoke rake ahead of the propeller with one nozzle per smoke line pointing aft: an upright pipe, or a
    // level one between two posts.
    void smokeRakeMesh(Mesh& mesh, const test_stand::SmokeRake& rake, float nozzleLength_m, float deckTop,
                       float propellerDiameter_m) {
        constexpr Vector4 pipe{0.55f, 0.57f, 0.58f, 0};
        const float radius = 0.011f * propellerDiameter_m * unitsPerMeter;
        const float overhang = 0.03f * propellerDiameter_m;
        const auto post = [&](float y_m, float top_m) {
            const Vector3 foot = meters(rake.x_m, y_m, 0);
            tube(mesh, {foot.x, foot.y, deckTop}, {foot.x, foot.y, top_m * unitsPerMeter}, radius, radius, pipe);
            box(mesh, {foot.x, foot.y, deckTop + 0.5f * radius}, {4 * radius, 4 * radius, 0.5f * radius}, dark);
        };
        if (rake.horizontal) {
            const float z = rake.first_m[1];
            const float y0 = rake.first_m[0] - overhang, y1 = rake.last_m[0] + overhang;
            post(y0, z + 0.5f * overhang);
            post(y1, z + 0.5f * overhang);
            tube(mesh, meters(rake.x_m, y0, z), meters(rake.x_m, y1, z), radius, radius, pipe);
        } else {
            post(rake.first_m[0], rake.last_m[1] + overhang);
        }
        for (int i = 0; i < rake.count; ++i) {
            const auto [y, z] = rake.nozzle(i);
            tube(mesh, meters(rake.x_m, y, z), meters(rake.x_m - nozzleLength_m, y, z), 0.4f * radius,
                 0.3f * radius, brass);
        }
    }

    // One unbroken streakline as a single smooth translucent tube without caps. Neighbouring segments share their
    // rings, so nothing overlaps or gaps at the joints. Each ring faces along the line's averaged direction, and
    // its frame is carried along the line so it does not twist. Normals point radially and colour varies per
    // vertex, so the shading and the fade run smoothly from end to end.
    struct SmokeNode {
        Vector3 position;
        float radius;
        Vector4 material;
    };
    void smokeTube(Mesh& mesh, const std::vector<SmokeNode>& nodes) {
        if (nodes.size() < 2) {
            return;
        }
        constexpr int sides = 8;
        std::array<Vector3, sides + 1> previousRing{}, previousNormal{};
        Vector3 radial{};
        for (std::size_t i = 0; i < nodes.size(); ++i) {
            const auto ahead = nodes[std::min(i + 1, nodes.size() - 1)].position;
            const auto behind = nodes[i == 0 ? 0 : i - 1].position;
            auto direction = Vector3Subtract(ahead, behind);
            direction = Vector3LengthSqr(direction) > 1e-12f ? Vector3Normalize(direction) : Vector3{1, 0, 0};
            if (i == 0) {
                radial = Vector3CrossProduct(direction, {0, 0, 1});
                if (Vector3LengthSqr(radial) < 1e-4f) {
                    radial = Vector3CrossProduct(direction, {0, 1, 0});
                }
            } else {
                radial = Vector3Subtract(radial, Vector3Scale(direction, Vector3DotProduct(radial, direction)));
                if (Vector3LengthSqr(radial) < 1e-8f) {
                    radial = Vector3CrossProduct(direction, {0, 0, 1});
                    if (Vector3LengthSqr(radial) < 1e-4f) {
                        radial = Vector3CrossProduct(direction, {0, 1, 0});
                    }
                }
            }
            radial = Vector3Normalize(radial);
            const auto tangent = Vector3CrossProduct(direction, radial);
            std::array<Vector3, sides + 1> ring, normal;
            for (int k = 0; k <= sides; ++k) {
                const float angle = tau * float(k) / sides;
                normal[k] = Vector3Add(Vector3Scale(radial, std::cos(angle)), Vector3Scale(tangent, std::sin(angle)));
                ring[k] = Vector3Add(nodes[i].position, Vector3Scale(normal[k], nodes[i].radius));
            }
            if (i > 0) {
                const auto& ma = nodes[i - 1].material;
                const auto& mb = nodes[i].material;
                for (int k = 0; k < sides; ++k) {
                    mesh.insert(mesh.end(), {{previousRing[k], previousNormal[k], ma},
                                             {previousRing[k + 1], previousNormal[k + 1], ma},
                                             {ring[k + 1], normal[k + 1], mb},
                                             {previousRing[k], previousNormal[k], ma},
                                             {ring[k + 1], normal[k + 1], mb},
                                             {ring[k], normal[k], mb}});
                }
            }
            previousRing = ring;
            previousNormal = normal;
        }
    }

    constexpr float smokeNozzleLength_m = 0.06f;
}

Matrix EngineScene::getPropellerTransform(const EngineSceneState<float>& state) const {
    const auto [rotation, offset] = blockPose(state);
    return MatrixMultiply(MatrixMultiply(MatrixRotateX(state.propellerAngle_rad), rotation),
                          MatrixTranslate(offset.x, offset.y, offset.z));
}

void EngineScene::buildMesh(const EngineSceneState<float>& state, std::vector<EngineSceneVertex>& mesh) const {
    const auto stand = test_stand::layout(state.model);
    // The local longitudinal axis is X, matching the engine block's roll axis.
    std::vector<Outlet> outlets;
    switch (state.model) {
    case EngineSceneModel::v12: v12Engine(mesh, state, outlets); break;
    case EngineSceneModel::singleTwoStroke: twoStrokeEngine(mesh, state, outlets); break;
    default: v8Engine(mesh, state, outlets); break;
    }
    const float time = float(std::fmod(state.time_s, 1000.0));
    const int puffs = outlets.size() > 2 ? 5 : 8;
    for (const auto& outlet : outlets) {
        plume(mesh, outlet, plumes[outlet.bank].smoke, plumes[outlet.bank].flame, time, puffs);
    }

    // Engine bearer lugs, moving with the block.
    const Vector3 lug = meters(stand.mount_m[0], stand.mount_m[1], stand.mount_m[2]);
    for (const float xMount : {-lug.x, lug.x}) {
        for (const float yMount : {-lug.y, lug.y}) {
            box(mesh, {xMount, yMount, lug.z}, Vector3Scale({0.10f, 0.07f, 0.05f}, stand.size), dark);
        }
    }

    const auto [rotation, offset] = blockPose(state);
    for (auto& vertex : mesh) {
        vertex.position = Vector3Add(Vector3Transform(vertex.position, rotation), offset);
        vertex.normal = Vector3Transform(vertex.normal, rotation);
    }
    // Fixed test stand: its deck sits a quarter metre below the propeller disc, worst-case block offset included.
    const float propellerDiameter_m = state.propellerDiameter_m > 0 ? state.propellerDiameter_m : 2.1f;
    const float deckTop = test_stand::deckHeight_m(state.model, propellerDiameter_m) * unitsPerMeter;
    testStand(mesh, stand, deckTop, rotation, offset);
    // The flow obstacle and the smoke rake stand on the deck, clear of the shaking block.
    if (wing) {
        flowObstacleMesh(mesh, test_stand::flowObstacle(state.model, propellerDiameter_m, flowObstaclePose), deckTop);
    }
    if (smokeLines) {
        smokeRakeMesh(mesh, test_stand::smokeRake(state.model, propellerDiameter_m, smokeRakePosition, smokeRakeHorizontal),
                      smokeNozzleLength_m, deckTop, propellerDiameter_m);
    }
}

// The propeller at angle zero, in the block's own frame: getPropellerTransform turns and places it.
void EngineScene::buildPropeller(const EngineSceneState<float>& state, std::vector<EngineSceneVertex>& mesh) const {
    const auto stand = test_stand::layout(state.model);
    const float propellerDiameter_m = state.propellerDiameter_m > 0 ? state.propellerDiameter_m : 2.1f;
    const float bladeRadius = 0.5f * propellerDiameter_m * unitsPerMeter;
    const float hubX = stand.propellerHubX_m * unitsPerMeter;
    const Vector3 hub{hubX, 0, 0};
    const bool wooden = state.model == EngineSceneModel::singleTwoStroke;
    const Vector4 paint = wooden ? Vector4{0.62f, 0.38f, 0.17f, 0} : Vector4{0.10f, 0.11f, 0.12f, 0};
    const Vector4 tipPaint = wooden ? Vector4{0.50f, 0.29f, 0.12f, 0} : Vector4{0.95f, 0.78f, 0.10f, 0};
    const unsigned bladeCount = std::max(1u, state.propellerBladeCount);
    for (unsigned index = 0; index < bladeCount; ++index) {
        const float angle = tau * float(index) / float(bladeCount);
        blade(mesh, hub, MatrixRotateX(angle), bladeRadius, state.propellerPitchToDiameter,
              state.propellerPitchOffset_rad, paint, tipPaint);
    }
    // The spinner is sized on the V8's 2.1 m propeller.
    const float k = propellerDiameter_m / 2.1f;
    const float spinnerRadius = 0.56f * k;
    tube(mesh, {hubX - 0.28f * k, 0, 0}, {hubX - 0.18f * k, 0, 0}, spinnerRadius, spinnerRadius, steel);
    spinner(mesh, hubX - 0.18f * k, hubX + 0.77f * k, spinnerRadius,
            wooden ? Vector4{0.85f, 0.85f, 0.82f, 0} : Vector4{0.70f, 0.12f, 0.10f, 0});
}

// Dust specks carried by the air, in the fixed stand frame, fading in and out.
void EngineScene::buildDust(const EngineSceneState<float>& state) {
    const auto stand = test_stand::layout(state.model);
    const float speck = 0.0019f * stand.cameraDistance_m * unitsPerMeter;
    for (const auto& mote : dust) {
        const Vector3 p = meters(mote.position_m[0], mote.position_m[1], mote.position_m[2]);
        const float in = std::clamp(mote.age_s / dustFadeIn_s, 0.0f, 1.0f);
        const float out = std::clamp((mote.life_s - mote.age_s) / dustFadeOut_s, 0.0f, 1.0f);
        const float fade = in * in * (3 - 2 * in) * out * out * (3 - 2 * out);
        if (fade <= 0.01f) {
            continue;
        }
        box(vertices, p, Vector3Scale({1, 1, 1}, speck * (0.6f + 0.4f * fade)), {0.86f, 0.80f, 0.66f, 0.85f * fade},
            MatrixRotateXYZ({3 * mote.age_s + mote.spin, 2 * mote.age_s, mote.spin}));
    }
}

namespace {
    bool isOpenAir(const AirflowField& field, const std::array<float, 3>& p) {
        int cell[3];
        const int n[3] = {field.nx, field.ny, field.nz};
        for (int axis = 0; axis < 3; ++axis) {
            const float low = field.origin_m[axis];
            const float high = low + float(n[axis]) * field.cell_m;
            if (!(p[axis] > low && p[axis] < high)) {
                return false;
            }
            cell[axis] = std::min(int((p[axis] - low) / field.cell_m), n[axis] - 1);
        }
        return !field.solid[std::size_t(cell[0] + field.nx * (cell[1] + field.ny * cell[2]))];
    }

    // Carries a point with the air for dt while it sinks; substeps keep each move within half a cell, so it
    // threads the propeller disc, the slipstream and the gaps around the wing.
    void carry(const AirflowField& field, std::array<float, 3>& p, float dt, float sinking_m_s = 0) {
        if (!(dt > 0)) {
            return;
        }
        auto velocity = field.sampleAirVelocity(p);
        const float speed = std::hypot(velocity[0], velocity[1], velocity[2]);
        const int steps = std::clamp(int(std::ceil(speed * dt / (0.5f * field.cell_m))), 1, 16);
        const float h = dt / float(steps);
        for (int step = 0; step < steps; ++step) {
            if (step > 0) {
                velocity = field.sampleAirVelocity(p);
            }
            p[0] += velocity[0] * h;
            p[1] += velocity[1] * h;
            p[2] += (velocity[2] - sinking_m_s) * h;
        }
    }
}

/*
    Dust specks appear anywhere in the open air of the CFD domain, evenly spread, and are carried by the CFD air
    while slowly settling. Each slowly fades in, drifts for its life and fades out again before it vanishes; one
    blown out of the domain or into an obstacle fades out early.
*/
void EngineScene::advanceDust(float dt, CFD_simulation* airflow) {
    const auto field = airflow ? airflow->getField() : nullptr;
    if (!field || field->empty() || field->solid.size() != field->velocity_m_s.size()) {
        dust.clear();
        return;
    }
    dt = std::min(dt, 0.1f);
    const std::array<float, 3> low = field->origin_m;
    const std::array<float, 3> high{low[0] + float(field->nx) * field->cell_m, low[1] + float(field->ny) * field->cell_m,
                                    low[2] + float(field->nz) * field->cell_m};
    const auto open = [&](const std::array<float, 3>& p) { return isOpenAir(*field, p); };
    // About one speck per two cubic metres of air, whatever the size of the stand.
    const float volume_m3 = (high[0] - low[0]) * (high[1] - low[1]) * (high[2] - low[2]);
    const std::size_t maxDust = std::clamp<std::size_t>(std::size_t(0.75f * volume_m3), 12, 120);
    constexpr float meanLife_s = 15;
    std::uniform_real_distribution<float> unit(0, 1);
    dustSpawnClock += float(maxDust) / meanLife_s * dt;
    while (dustSpawnClock >= 1) {
        dustSpawnClock -= 1;
        if (dust.size() >= maxDust) {
            continue;
        }
        const std::array<float, 3> p{low[0] + (high[0] - low[0]) * unit(dustRandom),
                                     low[1] + (high[1] - low[1]) * unit(dustRandom),
                                     low[2] + (high[2] - low[2]) * unit(dustRandom)};
        if (open(p)) {
            dust.push_back({p, 0, meanLife_s * (0.7f + 0.6f * unit(dustRandom)), tau * unit(dustRandom)});
        }
    }
    constexpr float settling_m_s = 0.04f;
    for (auto& mote : dust) {
        mote.age_s += dt;
        carry(*field, mote.position_m, dt, settling_m_s);
        if (!open(mote.position_m)) {
            mote.life_s = std::min(mote.life_s, mote.age_s + dustFadeOut_s);
        }
    }
    std::erase_if(dust, [](const Dust& mote) { return mote.age_s >= mote.life_s; });
}

void EngineScene::setSmokeLines(bool enabled) {
    smokeLines = enabled;
    if (!enabled) {
        smoke.clear();
    }
}

/*
    Streaklines as in a smoke tunnel: every nozzle of the rake releases puffs at a spacing of a fraction of a CFD
    cell along the air leaving it, each released at its moment within the frame, and the CFD air carries them
    through the propeller, past the engine and over and under the wing. Where the air stretches a line, puffs are
    filled in between their neighbours. A puff that runs into an obstacle or out of the domain is lost and breaks
    its line there; the rest thin out and vanish with age.
*/
void EngineScene::advanceSmoke(float dt, const EngineSceneState<float>& state, CFD_simulation* airflow) {
    const auto field = airflow ? airflow->getField() : nullptr;
    if (!smokeLines || !field || field->empty() || field->solid.size() != field->velocity_m_s.size()) {
        smoke.clear();
        return;
    }
    dt = std::min(dt, 0.1f);
    const float propellerDiameter_m = state.propellerDiameter_m > 0 ? state.propellerDiameter_m : 2.1f;
    const auto rake = test_stand::smokeRake(state.model, propellerDiameter_m, smokeRakePosition, smokeRakeHorizontal);
    if (smoke.size() != std::size_t(rake.count)) {
        smoke.clear();
        smoke.resize(std::size_t(rake.count));
    }
    // The nozzles follow the rake as it is moved; the smoke already released drifts on with the air.
    for (int i = 0; i < rake.count; ++i) {
        const auto [y, z] = rake.nozzle(i);
        smoke[std::size_t(i)].nozzle_m = {rake.x_m - smokeNozzleLength_m, y, z};
    }
    const float life_s = smokeLife();
    smokeCell_m = field->cell_m;
    const float spacing_m = 0.6f * field->cell_m;
    constexpr std::size_t maxPuffs = 700;
    constexpr int maxReleases = 48;
    const auto speedAt = [&](const std::array<float, 3>& p) {
        const auto v = field->sampleAirVelocity(p);
        return std::hypot(v[0], v[1], v[2]);
    };
    for (auto& line : smoke) {
        std::vector<SmokePuff> next;
        next.reserve(std::min(maxPuffs, line.puffs.size() + maxReleases));
        const auto velocity = field->sampleAirVelocity(line.nozzle_m);
        line.travel_m += std::max(std::hypot(velocity[0], velocity[1], velocity[2]), 0.05f) * dt;
        const int releases = std::min(int(line.travel_m / spacing_m), maxReleases);
        line.travel_m = releases == maxReleases ? 0 : line.travel_m - float(releases) * spacing_m;
        // This frame's puffs, newest first: the earlier in the frame, the further the air has carried them.
        for (int j = 0; j < releases; ++j) {
            SmokePuff puff{line.nozzle_m, dt * float(j) / float(releases), true};
            carry(*field, puff.position_m, puff.age_s);
            puff.speed_m_s = speedAt(puff.position_m);
            puff.fade_s = puff.age_s * smokeFadeRate(puff.speed_m_s);
            next.push_back(puff);
        }
        for (auto puff : line.puffs) {
            puff.age_s += dt;
            puff.fade_s += dt * smokeFadeRate(puff.speed_m_s);
            if (puff.fade_s >= life_s || next.size() >= maxPuffs) {
                break;
            }
            carry(*field, puff.position_m, dt);
            if (!isOpenAir(*field, puff.position_m)) {
                if (!next.empty()) {
                    next.back().joinedToOlder = false;
                }
                continue;
            }
            puff.speed_m_s = speedAt(puff.position_m);
            next.push_back(puff);
        }
        // Where the air stretches the line, new puffs fill in between their neighbours, so the tube stays whole
        // through the swirl of the propeller and the eddies behind the engine.
        std::vector<SmokePuff> refined;
        refined.reserve(std::min(maxPuffs, 2 * next.size()));
        for (std::size_t i = 0; i < next.size() && refined.size() < maxPuffs; ++i) {
            refined.push_back(next[i]);
            if (i + 1 == next.size() || !next[i].joinedToOlder) {
                continue;
            }
            const auto& a = next[i].position_m;
            const auto& b = next[i + 1].position_m;
            const float gap = std::hypot(b[0] - a[0], b[1] - a[1], b[2] - a[2]);
            const int fill = std::min(int(gap / (2 * spacing_m)), 6);
            for (int k = 1; k <= fill && refined.size() < maxPuffs; ++k) {
                const float t = float(k) / float(fill + 1);
                const std::array<float, 3> p{a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t,
                                             a[2] + (b[2] - a[2]) * t};
                if (isOpenAir(*field, p)) {
                    refined.push_back({p, next[i].age_s + (next[i + 1].age_s - next[i].age_s) * t, true,
                                       next[i].speed_m_s + (next[i + 1].speed_m_s - next[i].speed_m_s) * t,
                                       next[i].fade_s + (next[i + 1].fade_s - next[i].fade_s) * t});
                } else {
                    refined.back().joinedToOlder = false;
                    break;
                }
            }
        }
        line.puffs = std::move(refined);
    }
}

// Each streakline as smooth translucent tubes from its nozzle through its puffs, one per unbroken run. They widen
// and fade with age. Like a stream tube, a line is thinner where the air is faster and stretches it. Diffused
// smoke leaves the nozzles wide and faint and is gone sooner.
void EngineScene::buildSmoke() {
    // Refinement keeps neighbouring puffs close; only a puff flung far within one frame breaks its line.
    const float breakLength = 24 * smokeCell_m;
    const float minStep = 0.05f * smokeCell_m;
    const float life_s = smokeLife();
    const float spread = 1 + 1.6f * smokeDiffusion;
    const float density = 1 - 0.55f * smokeDiffusion;
    const auto radius = [&](float age_s, float speed_m_s) {
        constexpr float calm_m_s = 4;
        const float stretch = std::sqrt(calm_m_s / (calm_m_s + std::max(speed_m_s, 0.0f)));
        return 0.09f * smokeCell_m * spread * (1 + 0.45f * age_s) * stretch * unitsPerMeter;
    };
    const auto material = [&](float fade_s) {
        const float left = std::max(1 - fade_s / life_s, 0.0f);
        return Vector4{0.93f, 0.93f, 0.90f, 0.72f * density * left * left};
    };
    std::vector<SmokeNode> run;
    for (const auto& line : smoke) {
        const float nozzleSpeed = line.puffs.empty() ? 0 : line.puffs.front().speed_m_s;
        run.assign(1, {meters(line.nozzle_m[0], line.nozzle_m[1], line.nozzle_m[2]), radius(0, nozzleSpeed),
                       material(0)});
        std::array<float, 3> from = line.nozzle_m;
        bool joined = true;
        for (std::size_t i = 0; i < line.puffs.size(); ++i) {
            const auto& puff = line.puffs[i];
            const float gap = std::hypot(puff.position_m[0] - from[0], puff.position_m[1] - from[1],
                                         puff.position_m[2] - from[2]);
            if (!joined || gap >= breakLength) {
                smokeTube(vertices, run);
                run.clear();
            } else if (gap < minStep && !run.empty()) {
                joined = puff.joinedToOlder;
                continue;
            }
            // Speed averaged with the neighbours, so the thickness follows the flow without flickering.
            const float before = i > 0 ? line.puffs[i - 1].speed_m_s : puff.speed_m_s;
            const float after = i + 1 < line.puffs.size() ? line.puffs[i + 1].speed_m_s : puff.speed_m_s;
            const float speed = 0.25f * before + 0.5f * puff.speed_m_s + 0.25f * after;
            run.push_back({meters(puff.position_m[0], puff.position_m[1], puff.position_m[2]),
                           radius(puff.age_s, speed), material(puff.fade_s)});
            from = puff.position_m;
            joined = puff.joinedToOlder;
        }
        smokeTube(vertices, run);
    }
}

namespace {
    // Cloth seen from both sides.
    void twoSidedQuad(Mesh& mesh, Vector3 a, Vector3 b, Vector3 c, Vector3 d, Vector4 material) {
        if (Vector3LengthSqr(Vector3CrossProduct(Vector3Subtract(c, a), Vector3Subtract(d, b))) < 1e-14f) {
            return;
        }
        quad(mesh, a, b, c, d, material);
        quad(mesh, a, d, c, b, material);
    }

    // Placed through the engineer's local frame (metres, feet at the origin, facing +X).
    struct Figure {
        Mesh& mesh;
        const EngineerGirl& girl;

        Vector3 at(Vector3 local) const { return toScene(girl.toWorld({local.x, local.y, local.z})); }

        void ellipsoid(Vector3 centre, Vector3 radii, Vector4 material, int slices = 12, int stacks = 7) const {
            const auto point = [&](int stack, int slice) {
                const float polar = std::numbers::pi_v<float> * float(stack) / float(stacks);
                const float azimuth = tau * float(slice) / float(slices);
                return at({centre.x + radii.x * std::sin(polar) * std::cos(azimuth),
                           centre.y + radii.y * std::sin(polar) * std::sin(azimuth),
                           centre.z + radii.z * std::cos(polar)});
            };
            const auto inside = at(centre);
            for (int stack = 0; stack < stacks; ++stack) {
                for (int slice = 0; slice < slices; ++slice) {
                    const auto a = point(stack, slice), b = point(stack, slice + 1);
                    const auto c = point(stack + 1, slice + 1), d = point(stack + 1, slice);
                    if (stack == 0) {
                        outwardTri(mesh, a, c, d, inside, material);
                    } else if (stack + 1 == stacks) {
                        outwardTri(mesh, a, b, c, inside, material);
                    } else {
                        outwardQuad(mesh, a, b, c, d, inside, material);
                    }
                }
            }
        }

        void limb(Vector3 a, Vector3 b, float r0, float r1, Vector4 material) const {
            tube(mesh, at(a), at(b), r0 * unitsPerMeter, r1 * unitsPerMeter, material);
        }

        void block(Vector3 centre, Vector3 half, Vector4 material) const {
            const auto rotation = MatrixRotateZ(girl.getHeading_rad());
            box(mesh, at(centre), Vector3Scale(half, unitsPerMeter), material, rotation);
        }
    };
}

namespace {
    // The avatar's model space (Y up, facing +Z, her left +X) is the engineer's local frame (facing +X, left +Y,
    // Z up) with its axes cycled.
    std::array<float, 3> modelToWorld(const EngineerGirl& girl, const character::Vec3& p) {
        return girl.toWorld({p.z, p.x, p.y});
    }

    std::array<float, 3> modelToWorldDirection(const EngineerGirl& girl, const character::Vec3& d) {
        const float c = std::cos(girl.getHeading_rad()), s = std::sin(girl.getHeading_rad());
        return {c * d.z - s * d.x, s * d.z + c * d.x, d.y};
    }

    character::Vec3 worldToModelDirection(const EngineerGirl& girl, const std::array<float, 3>& d) {
        const float c = std::cos(girl.getHeading_rad()), s = std::sin(girl.getHeading_rad());
        return {-s * d[0] + c * d[1], d[2], c * d[0] + s * d[1]};
    }
}

namespace {
#ifdef ENGINE_CHARACTER_MODEL
    const std::filesystem::path bundledAvatar{ENGINE_CHARACTER_MODEL};
#else
    const std::filesystem::path bundledAvatar;
#endif
}

EngineScene::EngineScene(const std::filesystem::path& avatarPath, std::optional<bool> clothSkirt) {
    const std::filesystem::path path = avatarPath.empty() ? bundledAvatar : avatarPath;
    if (path.empty()) {
        return;
    }
    if (const std::string error = loadAvatar(path, clothSkirt); !error.empty()) {
        std::cerr << "Engineer avatar unavailable (" << error << ")";
        if (!avatarPath.empty() && !bundledAvatar.empty() && loadAvatar(bundledAvatar, clothSkirt).empty()) {
            std::cerr << "; using the bundled avatar\n";
        } else {
            std::cerr << "; drawing the procedural engineer\n";
        }
    }
}

EngineScene::~EngineScene() = default;

std::string EngineScene::loadAvatar(const std::filesystem::path& path, std::optional<bool> clothSkirtEnabled) {
    std::unique_ptr<character::Model> next;
    try {
        next = std::make_unique<character::Model>(character::Model::load(path));
    } catch (const std::exception& error) {
        return error.what();
    }
    animator.reset();
    rig.reset();
    avatar = std::move(next);
    avatarName = avatar->title.empty() ? path.stem().string() : avatar->title;
    clothSkirt = clothSkirtEnabled.value_or(false);
    characterVertices.clear();
    if (engineer) {
        resetEngineer(engineerModel, engineerPropellerDiameter_m);
    }
    return {};
}

void EngineScene::setClothSkirt(bool enabled) {
    if (enabled == clothSkirt) {
        return;
    }
    clothSkirt = enabled;
    if (enabled && engineer && rig) {
        // A fresh skirt is hung below her waist where she stands now.
        engineer = test_stand::makeEngineer(engineerModel, engineerPropellerDiameter_m, getEngineerFeet_m(),
                                            getEngineerHeading_rad());
        engineer->setTailsEnabled(false);
        dressSkirt();
    }
}

void EngineScene::setFlowObstaclePose(const test_stand::FlowObstaclePose& pose) {
    flowObstaclePose = pose;
    const auto range = getFlowObstacleOffsetRange();
    for (int k = 0; k < 3; ++k) {
        flowObstaclePose.offset_m[k] = std::clamp(pose.offset_m[k], range[k][0], range[k][1]);
    }
    ++obstacleVersion;
}

void EngineScene::setSmokeRakeHorizontal(bool horizontal) {
    if (horizontal != smokeRakeHorizontal) {
        smokeRakeHorizontal = horizontal;
        smoke.clear();
    }
}

void EngineScene::setEngineerEnabled(bool enabled) {
    if (enabled != engineerEnabled) {
        engineerEnabled = enabled;
        ++obstacleVersion;
    }
}

test_stand::Area EngineScene::getEngineerArea() const {
    return test_stand::engineerArea(engineerModel, propellerDiameter());
}

std::array<std::array<float, 2>, 3> EngineScene::getFlowObstacleOffsetRange() const {
    return test_stand::flowObstacleOffsetRange(engineerModel, propellerDiameter());
}

std::array<float, 2> EngineScene::getEngineerFeet_m() const {
    if (engineer) {
        const auto feet = engineer->getFeet_m();
        return {feet[0], feet[1]};
    }
    return engineerFeet_m.value_or(test_stand::layout(engineerModel).engineer_m);
}

float EngineScene::getEngineerHeading_rad() const {
    return engineer ? engineer->getHeading_rad()
                    : engineerHeading_rad.value_or(test_stand::layout(engineerModel).engineerHeading_rad);
}

void EngineScene::placeEngineer(std::array<float, 2> feet_m, float heading_rad) {
    const auto area = getEngineerArea();
    feet_m = {std::clamp(feet_m[0], area.x_m[0], area.x_m[1]), std::clamp(feet_m[1], area.y_m[0], area.y_m[1])};
    engineerFeet_m = feet_m;
    engineerHeading_rad = heading_rad;
    if (engineer) {
        engineer->moveTo({feet_m[0], feet_m[1], engineer->getFeet_m()[2]}, heading_rad);
    }
    ++obstacleVersion;
}

Vector3 EngineScene::getEngineerFocus() const {
    if (engineer && rig) {
        const character::Vec3 chest = character::lerp(rig->position("hips"), rig->position("head"), 0.55f);
        return toScene(modelToWorld(*engineer, chest));
    }
    return engineer ? toScene(engineer->toWorld({0, 0, 1.1f})) : Vector3{};
}

void EngineScene::resetEngineer(EngineSceneModel model, float propellerDiameter_m) {
    engineerModel = model;
    engineerPropellerDiameter_m = propellerDiameter_m;
    std::optional<std::array<float, 2>> feet;
    if (engineerFeet_m) {
        const auto area = getEngineerArea();
        feet = {std::clamp((*engineerFeet_m)[0], area.x_m[0], area.x_m[1]),
                std::clamp((*engineerFeet_m)[1], area.y_m[0], area.y_m[1])};
    }
    engineer = test_stand::makeEngineer(model, propellerDiameter_m, feet, engineerHeading_rad);
    ++obstacleVersion;
    if (!avatar) {
        return;
    }
    // The avatar's own long hair replaces the twin tails; the pleated skirt is sewn to her hips.
    engineer->setTailsEnabled(false);
    animator.reset();
    rig = std::make_unique<character::Rig>(*avatar);
    animator = std::make_unique<character::EngineerAnimator>(*rig);
    animator->update(1.0f / 60, [](const character::Vec3&) { return character::Vec3{}; });
    if (clothSkirt) {
        dressSkirt();
    }
}

/*
    The skirt's waistband follows her hips, just below the hem of her oversized shirt, over her shorts. Her hips,
    thighs, shins and forearms are tapered capsules the cloth cannot pass through, so a hand pressing the skirt
    down holds it. The sizes were fitted to the bundled avatar and scale with the avatar's body.
*/
void EngineScene::dressSkirt() {
    const float s = rig->bodyScale();
    const EngineerGirl& girl = *engineer;
    const auto& model = rig->model();
    const int hips = model.bone("hips");
    const character::Quat turn = rig->normalizedWorld("hips");
    const character::Vec3 belowHips = character::Vec3{0, -0.028f, 0.0014f} * s;
    const character::Vec3 centre = rig->world(hips).translation + turn * belowHips;
    engineer->attachWaist({modelToWorld(girl, centre), modelToWorldDirection(girl, turn * character::Vec3{0, 0, 1}),
                           modelToWorldDirection(girl, turn * character::Vec3{1, 0, 0}),
                           modelToWorldDirection(girl, turn * character::Vec3{0, 1, 0}), 0.118f * s, 0.158f * s},
                          0.30f * s);
    std::vector<EngineerGirl::Capsule> body;
    const auto capsule = [&](const std::string& a, const std::string& b, float radiusA, float radiusB) {
        if (model.bone(a) >= 0 && model.bone(b) >= 0) {
            body.push_back({modelToWorld(girl, rig->position(a)), modelToWorld(girl, rig->position(b)), radiusA * s,
                            radiusB * s});
        }
    };
    capsule("leftUpperLeg", "rightUpperLeg", 0.10f, 0.10f);
    for (const std::string side : {"left", "right"}) {
        capsule(side + "UpperLeg", side + "LowerLeg", 0.085f, 0.065f);
        capsule(side + "LowerLeg", side + "Foot", 0.06f, 0.05f);
        capsule(side + "LowerArm", side + "Hand", 0.04f, 0.035f);
    }
    engineer->setBodyCapsules(std::move(body));
}

void EngineScene::advanceAirflow(float dt, CFD_simulation* airflow) {
    const auto field = airflow ? airflow->getField() : nullptr;
    const auto wind = [&](const std::array<float, 3>& position) {
        return field ? field->sampleVelocity(position) : std::array<float, 3>{};
    };
    if (animator) {
        // Her pose, hair and clothes answer the wind she stands in, read just outside her voxelised body (her
        // clothes lie on its surface); the skirt then follows her hips.
        const EngineerGirl& girl = *engineer;
        animator->update(std::min(dt, 0.1f), [&](const character::Vec3& point) {
            const auto at = girl.outsideAirflowObstacles(modelToWorld(girl, point), field ? 1.5f * field->cell_m : 0.0f);
            return worldToModelDirection(girl, field ? field->sampleAirVelocity(at) : std::array<float, 3>{});
        });
    }
    std::vector<CFD_simulation::BodyForce> forces;
    if (!rig || clothSkirt) {
        if (rig) {
            dressSkirt();
        }
        engineer->advance(dt, wind);
        forces = engineer->getAirForces();
    }
    if (airflow) {
        if (rig) {
            for (const auto& force : rig->airForces()) {
                forces.push_back({modelToWorld(*engineer, force.point), modelToWorldDirection(*engineer, force.force_N)});
            }
        }
        airflow->setBodyForces(std::move(forces));
    }
}

void EngineScene::buildCharacter() {
    rig->skin(skinned);
    const EngineerGirl& girl = *engineer;
    const auto& model = rig->model();
    characterVertices.resize(skinned.size());
    for (std::size_t i = 0; i < skinned.size(); ++i) {
        const auto n = modelToWorldDirection(girl, skinned[i].normal);
        characterVertices[i] = {toScene(modelToWorld(girl, skinned[i].position)), Vector3Normalize({n[0], n[1], n[2]}),
                                model.vertices[i].u, model.vertices[i].v};
    }
}

/*
    The toon engineer: lace-up boots, black thigh-high stockings, bike shorts under a pleated navy skirt, an
    orange mechanic's top with a tool belt, a wrench in her right hand, brass goggles pushed up on her rosy
    pink hair and twin tails. The skirt and the tails are her cloth and hair simulation.
*/
void EngineScene::buildEngineer() {
    const EngineerGirl& girl = *engineer;
    const Figure figure{vertices, girl};
    constexpr Vector4 skin{0.98f, 0.82f, 0.72f, 0};
    constexpr Vector4 hair{0.97f, 0.52f, 0.68f, 0};
    constexpr Vector4 boots{0.30f, 0.18f, 0.10f, 0};
    constexpr Vector4 stockings{0.06f, 0.06f, 0.08f, 0};
    constexpr Vector4 shorts{0.10f, 0.10f, 0.16f, 0};
    constexpr Vector4 top{0.96f, 0.50f, 0.12f, 0};
    constexpr Vector4 leather{0.40f, 0.24f, 0.12f, 0};
    constexpr Vector4 white{0.97f, 0.97f, 1.0f, 0};
    constexpr Vector4 iris{0.24f, 0.36f, 0.82f, 0};
    constexpr Vector4 highlight{1, 1, 1, 0.9f};
    constexpr Vector4 blush{0.98f, 0.58f, 0.62f, 0};
    constexpr Vector4 lens{0.25f, 0.90f, 0.95f, 0.6f};

    for (const float side : {-1.0f, 1.0f}) {
        const float y = 0.085f * side;
        figure.block({0.035f, y, 0.045f}, {0.105f, 0.048f, 0.045f}, boots);
        figure.limb({0, y, 0.06f}, {0, y, 0.33f}, 0.056f, 0.052f, boots);
        figure.limb({0.051f, y, 0.20f}, {0.053f, y, 0.30f}, 0.008f, 0.008f, white);  // laces
        figure.limb({0, y, 0.32f}, {0, y, 0.63f}, 0.050f, 0.064f, stockings);
        figure.limb({0, y, 0.61f}, {0, y, 0.645f}, 0.067f, 0.067f, white);           // stocking band
        figure.limb({0, y, 0.64f}, {0, y * 0.95f, 0.81f}, 0.066f, 0.072f, skin);
    }
    figure.ellipsoid({0, 0, 0.85f}, {0.105f, 0.155f, 0.085f}, shorts);
    figure.ellipsoid({0, 0, 1.00f}, {0.088f, 0.118f, 0.10f}, top);
    figure.ellipsoid({0.005f, 0, 1.16f}, {0.098f, 0.145f, 0.13f}, top);
    figure.limb({0, 0, 0.915f}, {0, 0, 0.955f}, 0.142f, 0.142f, leather);              // tool belt
    figure.block({0.05f, -0.11f, 0.90f}, {0.035f, 0.025f, 0.045f}, leather);           // pouch
    figure.block({0.14f, 0, 0.935f}, {0.004f, 0.022f, 0.016f}, {0.80f, 0.70f, 0.30f, 0}); // buckle
    figure.limb({0, 0, 1.26f}, {0, 0, 1.37f}, 0.036f, 0.034f, skin);

    // Arms: the right one holding a wrench, the left on her hip.
    figure.ellipsoid({0, -0.155f, 1.235f}, {0.05f, 0.05f, 0.05f}, top, 8, 5);
    figure.ellipsoid({0, 0.155f, 1.235f}, {0.05f, 0.05f, 0.05f}, top, 8, 5);
    figure.limb({0, -0.16f, 1.24f}, {0.03f, -0.20f, 1.03f}, 0.042f, 0.036f, top);
    figure.limb({0.03f, -0.20f, 1.03f}, {0.12f, -0.19f, 0.90f}, 0.034f, 0.028f, skin);
    figure.ellipsoid({0.135f, -0.19f, 0.88f}, {0.03f, 0.025f, 0.035f}, skin, 8, 5);
    figure.limb({0.14f, -0.19f, 0.92f}, {0.17f, -0.19f, 0.66f}, 0.012f, 0.012f, {0.62f, 0.68f, 0.70f, 0});
    figure.block({0.172f, -0.19f, 0.645f}, {0.012f, 0.032f, 0.022f}, {0.62f, 0.68f, 0.70f, 0});
    figure.limb({0, 0.16f, 1.24f}, {-0.02f, 0.235f, 1.06f}, 0.042f, 0.036f, top);
    figure.limb({-0.02f, 0.235f, 1.06f}, {0.03f, 0.15f, 0.96f}, 0.034f, 0.028f, skin);
    figure.ellipsoid({0.04f, 0.14f, 0.955f}, {0.03f, 0.025f, 0.035f}, skin, 8, 5);

    // Head: big anime eyes, blush, small smile, hair cap and bangs, goggles.
    constexpr float h = EngineerGirl::headHeight_m;
    figure.ellipsoid({0, 0, h}, {0.10f, 0.094f, 0.112f}, skin, 14, 8);
    for (const float side : {-1.0f, 1.0f}) {
        figure.ellipsoid({0.080f, 0.036f * side, h - 0.008f}, {0.016f, 0.024f, 0.031f}, white, 10, 6);
        figure.ellipsoid({0.090f, 0.035f * side, h - 0.010f}, {0.010f, 0.018f, 0.025f}, iris, 10, 6);
        figure.ellipsoid({0.097f, 0.030f * side, h - 0.001f}, {0.004f, 0.006f, 0.008f}, highlight, 6, 4);
        figure.ellipsoid({0.084f, 0.055f * side, h - 0.040f}, {0.008f, 0.016f, 0.007f}, blush, 8, 4);
        figure.limb({0.087f, 0.020f * side, h + 0.035f}, {0.086f, 0.052f * side, h + 0.030f}, 0.004f, 0.004f, hair);
    }
    figure.ellipsoid({0.090f, 0, h - 0.060f}, {0.006f, 0.014f, 0.004f}, {0.75f, 0.25f, 0.30f, 0}, 8, 4);
    figure.ellipsoid({-0.022f, 0, h + 0.018f}, {0.103f, 0.104f, 0.113f}, hair, 14, 8);
    for (int strand = 0; strand < 7; ++strand) {
        const float y = (float(strand) - 3) * 0.024f;
        const float length = 0.045f + 0.012f * float((strand * 5) % 3);
        const Vector3 root{0.065f, y * 1.1f, h + 0.085f};
        const Vector3 tip{0.098f, y * 1.25f, h + 0.085f - length};
        figure.limb(root, tip, 0.016f, 0.002f, hair);
    }
    figure.ellipsoid({-0.005f, 0, h + 0.075f}, {0.112f, 0.108f, 0.014f}, leather, 14, 3);  // goggle strap
    for (const float side : {-1.0f, 1.0f}) {
        figure.limb({0.078f, 0.040f * side, h + 0.075f}, {0.105f, 0.040f * side, h + 0.080f}, 0.026f, 0.026f,
                    brass);
        figure.limb({0.104f, 0.040f * side, h + 0.080f}, {0.108f, 0.040f * side, h + 0.081f}, 0.020f, 0.020f,
                    lens);
    }

    // Twin tails, from their hair ties down the simulated chains.
    for (int side = 0; side < 2; ++side) {
        const auto& tail = girl.getTail(side);
        const auto tie = toScene(tail[1]);
        tube(vertices, Vector3Subtract(tie, {0, 0, 0.02f * unitsPerMeter}), Vector3Add(tie, {0, 0, 0.02f * unitsPerMeter}),
             0.028f * unitsPerMeter, 0.028f * unitsPerMeter, {0.30f, 0.80f, 0.85f, 0});
        for (std::size_t i = 0; i + 1 < tail.size(); ++i) {
            const float t0 = float(i) / float(tail.size() - 1), t1 = float(i + 1) / float(tail.size() - 1);
            const float r0 = 0.032f - 0.026f * t0, r1 = 0.032f - 0.026f * t1;
            tube(vertices, toScene(tail[i]), toScene(tail[i + 1]), r0 * unitsPerMeter, r1 * unitsPerMeter, hair);
        }
    }
    buildSkirt();
}

// The pleated skirt: alternating pleat shades, a white hem stripe.
void EngineScene::buildSkirt() {
    const EngineerGirl& girl = *engineer;
    constexpr Vector4 white{0.97f, 0.97f, 1.0f, 0};
    constexpr Vector4 pleats[] = {{0.12f, 0.16f, 0.38f, 0}, {0.08f, 0.11f, 0.29f, 0}};
    constexpr int rows = EngineerGirl::skirtRows;
    for (int row = 0; row + 1 < rows; ++row) {
        for (int column = 0; column < EngineerGirl::skirtColumns; ++column) {
            const auto a = toScene(girl.getSkirtNode(row, column));
            const auto b = toScene(girl.getSkirtNode(row, column + 1));
            const auto c = toScene(girl.getSkirtNode(row + 1, column + 1));
            const auto d = toScene(girl.getSkirtNode(row + 1, column));
            const auto& material = pleats[column % 2];
            if (row + 2 < rows) {
                twoSidedQuad(vertices, a, b, c, d, material);
            } else {
                const auto e = Vector3Lerp(b, c, 0.82f), f = Vector3Lerp(a, d, 0.82f);
                twoSidedQuad(vertices, a, b, e, f, material);
                twoSidedQuad(vertices, f, e, c, d, white);
            }
        }
    }
}