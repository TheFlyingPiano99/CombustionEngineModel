#include "electrical/workshop_power.hpp"
#include "render/engine_scene.hpp"
#include "car/traffic.hpp"
#include "render/sky_lighting.hpp"
#include "render/sun_shadows.hpp"
#include "workshop/workshop_layout.hpp"
#include "render/xray_colors.hpp"
#include "render/pipe_joints.hpp"
#include "mechanics/propeller.hpp"
#include <algorithm>
#include <bit>
#include <cmath>
#include <cstring>
#include <future>
#include <iostream>
#include <limits>
#include <map>
#include <numbers>
#include <numeric>
#include <set>
#include <string>
#include <thread>
#include <tuple>

namespace {
    constexpr float tau = 2 * std::numbers::pi_v<float>;
    constexpr Vector4 casting{0.16f, 0.18f, 0.155f, -.55f};
    constexpr Vector4 dark{0.095f, 0.098f, 0.104f, 0};
    constexpr Vector4 steel{0.43f, 0.42f, 0.385f, -.95f};
    constexpr Vector4 brass{0.70f, 0.395f, 0.11f, -.75f};

    using Mesh = std::vector<EngineSceneVertex>;
    void wallPlateMesh(Mesh&,const std::vector<hangar::WallPlate>&);
    using Group = view_settings::XRayGroup;
    using Groups = view_settings::XRayGroups;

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

    void smoothQuad(Mesh& mesh, const EngineSceneVertex& a, const EngineSceneVertex& b,
                    const EngineSceneVertex& c, const EngineSceneVertex& d) {
        mesh.insert(mesh.end(), {a, b, c, a, c, d});
    }

    // Six inset flats with narrow, tangent-continuous edge and corner patches.
    // Project the outer grid onto a sphere swept around the inner box.
    void castBox(Mesh& mesh, Vector3 centre, Vector3 half, Vector4 paint, Matrix rotation = MatrixIdentity()) {
        const float radius = std::min({half.x, half.y, half.z}) * .22f;
        const float r = std::min(radius, .012f * test_stand::unitsPerMeter);
        if (r <= 0) return;
        const std::array<float, 3> h{half.x, half.y, half.z};
        for (int axis = 0; axis < 3; ++axis) {
            const int u = (axis + 1) % 3, v = (axis + 2) % 3;
            for (float sign : {-1.f, 1.f}) {
                EngineSceneVertex grid[4][4];
                for (int i = 0; i < 4; ++i) for (int j = 0; j < 4; ++j) {
                    std::array<float, 3> q{}, n{};
                    q[axis] = sign * (h[axis] - r);
                    q[u] = (i < 2 ? -1 : 1) * (h[u] - r);
                    q[v] = sign * (j < 2 ? -1 : 1) * (h[v] - r);
                    n[axis] = sign;
                    n[u] = i == 0 ? -1.f : i == 3 ? 1.f : 0.f;
                    n[v] = sign * (j == 0 ? -1.f : j == 3 ? 1.f : 0.f);
                    const auto normal = Vector3Normalize({n[0], n[1], n[2]});
                    const auto point = Vector3Add({q[0], q[1], q[2]}, Vector3Scale(normal, r));
                    grid[i][j] = {Vector3Add(centre, Vector3Transform(point, rotation)),
                                  Vector3Transform(normal, rotation), paint};
                }
                for (int i = 0; i < 3; ++i) for (int j = 0; j < 3; ++j)
                    smoothQuad(mesh, grid[i][j], grid[i+1][j], grid[i+1][j+1], grid[i][j+1]);
            }
        }
    }

    void tube(Mesh& mesh, Vector3 a, Vector3 b, float r0, float r1, Vector4 material, bool caps = true,
              int sides = 10, float rimWidth = 0) {
        const auto delta = Vector3Subtract(b, a);
        const float length = Vector3Length(delta);
        if (length < 1e-7f) return;
        const auto axis = Vector3Scale(delta, 1 / length);
        const auto radial = Vector3Normalize(Vector3Perpendicular(axis));
        const auto tangent = Vector3CrossProduct(axis, radial);
        const auto edge = [&](Vector3 spoke) {
            const auto n = Vector3Normalize(Vector3Add(Vector3Scale(spoke, length), Vector3Scale(axis, r0 - r1)));
            return std::array<EngineSceneVertex, 2>{{
                {Vector3Add(a, Vector3Scale(spoke, r0)), n, material},
                {Vector3Add(b, Vector3Scale(spoke, r1)), n, material}}};
        };
        auto prev = edge(radial);
        for (int i = 1; i <= sides; ++i) {
            const float angle = tau * float(i) / sides;
            const auto next = edge(i == sides ? radial : Vector3Add(Vector3Scale(radial, std::cos(angle)),
                                                                   Vector3Scale(tangent, std::sin(angle))));
            if (r1 > 0) smoothQuad(mesh, prev[0], next[0], next[1], prev[1]);
            else mesh.insert(mesh.end(), {prev[0], next[0], prev[1]});
            if (rimWidth > 0) {
                // A retaining lip is an annulus, not a second disc coplanar with the casing.
                auto inner = [=](Vector3 p, Vector3 center, float radius) {
                    return Vector3Lerp(p, center, rimWidth / radius);
                };
                const auto p = prev[0].position, q = next[0].position;
                const auto s = prev[1].position, t = next[1].position;
                quad(mesh, p, inner(p,a,r0), inner(q,a,r0), q, material);
                quad(mesh, s, t, inner(t,b,r1), inner(s,b,r1), material);
            } else if (caps) {
                tri(mesh, a, next[0].position, prev[0].position, material);
                if (r1 > 0) tri(mesh, b, prev[1].position, next[1].position, material);
            }
            prev = next;
        }
    }

    Vector4 pipeColor(float kelvin) {
        const float warmth = std::clamp((kelvin - 300) / 360, 0.0f, 1.0f);
        const float glow = std::clamp((kelvin - 660) / 420, 0.0f, 1.0f);
        return {0.30f + 0.60f * warmth, 0.265f - 0.125f * warmth + 0.32f * glow,
                0.235f - 0.175f * warmth, glow > 0 ? 0.8f * glow : -.48f};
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
        A tractor blade along +Z of the hub frame, turning toward -Y and pulling toward +X.
        Loft the drawing at its section stations and rotate each section around its pitch datum.
        Only the root blend depends on the type of fitting.
    */
    void blade(Mesh& mesh, Vector3 hub, Matrix spin, float radius, float pitchToDiameter, float pitchOffset_rad,
               Vector4 paint, Vector4 tipPaint, float chordScale, BladeType type, const PropellerHub& mount) {
        const auto stations = bladeSpans(type);
        constexpr int sides = std::size(prop_drawing::foil);
        const auto section = [&](std::size_t k) {
            const float span = k == 0 ? mount.rootStation() - (mount.integralWood ? .020f : .004f)
                             : k == 1 ? std::min(mount.shoulderStation(), stations[2]-.003f) : stations[k];
            const auto s = bladeSection(type, span);
            std::array<Vector3, 2 * sides - 2> ring;
            const float beta = bladeAngle(s, pitchToDiameter) + pitchOffset_rad;
            const float chord = s.chordFraction * radius * chordScale;
            const Vector3 alongChord{-std::sin(beta), std::cos(beta), 0}; // leading to trailing edge
            const Vector3 suction{std::cos(beta), std::sin(beta), 0};     // faces forward
            for (int i = 0; i < sides; ++i) {
                const float x = prop_drawing::foil[i].x;
                const auto [camber, half, shift] = bladeProfile(s, x);
                const auto at = [&](float normal, float face) {
                    const auto foil = Vector3Add(Vector3Scale(alongChord, (x + face * shift - s.axis) * chord),
                                                 Vector3Scale(suction, normal * chord));
                    // A round tenon can rotate in its bearing at any pitch. Blend into the
                    // twisted airfoil beyond the cuff instead of running a sharp edge through it.
                    const float phi = std::acos(1-2*x);
                    const auto tenon = Vector3Scale(Vector3Add(Vector3Scale(alongChord, -std::cos(phi)),
                        Vector3Scale(suction, face * std::sin(phi))), mount.rootRadius() * radius);
                    auto local = Vector3Lerp(tenon, foil, k == 0 ? 0.f : k == 1 ? .64f : 1.f);
                    local.z = span * radius;
                    return Vector3Add(hub, Vector3Transform(local, spin));
                };
                ring[i] = at(camber + half, 1);
                if (i > 0 && i < sides - 1) {
                    ring[2 * sides - 2 - i] = at(camber - half, -1);
                }
            }
            // The swept wooden tip no longer contains the shaft centreline.
            return std::pair{ring, Vector3Lerp(ring[0], ring[sides-1], .5f)};
        };
        // A shared normal across sections and the round leading edge, but
        // separate one-sided tangents on the two lips of the trailing edge.
        constexpr int count = 2 * sides - 2;
        std::array<decltype(section(0)), std::tuple_size_v<decltype(stations.radii)>> storage;
        std::span rings(storage.data(), stations.size());
        for (std::size_t k = 0; k < rings.size(); ++k) rings[k] = section(k);
        const auto vertex = [&](std::size_t k, int i, bool upper, Vector4 color) {
            const auto& ring = rings[k].first;
            const auto span = Vector3Subtract(rings[std::min(k+1, rings.size()-1)].first[i],
                                              rings[k ? k-1 : 0].first[i]);
            const auto before = ring[i == sides-1 && !upper ? i : (i+count-1)%count];
            const auto after = ring[i == sides-1 && upper ? i : (i+1)%count];
            const auto n = Vector3Normalize(Vector3CrossProduct(Vector3Subtract(after, before), span));
            return EngineSceneVertex{ring[i], n, color};
        };
        for (std::size_t k = 1; k < rings.size(); ++k) {
            const auto color = stations[k] > .93f ? tipPaint : paint;
            for (int i = 0; i < count; ++i) {
                const int j = (i+1)%count;
                const bool upper = i < sides-1;
                smoothQuad(mesh, vertex(k-1,i,upper,color), vertex(k-1,j,upper,color),
                           vertex(k,j,upper,color), vertex(k,i,upper,color));
            }
        }
        const auto& [inner, innerCenter] = rings.back();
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

    // One sector of a front-fitted spinner. Its inside edge starts on the rear
    // rim, follows a straight leg, a semicircle and the other leg back to the
    // rim. Only the cut edge gets a lip: the slot has no floor or rear bridge.
    constexpr int socketSteps = 12;
    void slottedSkirt(Mesh& mesh, Vector3 hub, float radius, const PropellerHub& mount,
                      float angle, float sector, Vector4 paint) {
        const float drum = radius * mount.radius, hole = radius * mount.bore;
        const float half = radius * mount.halfWidth;
        const auto rotation = MatrixRotateX(angle);
        const int rows = std::max(2, int(std::ceil(sector * 2.f)));
        constexpr int leg = 4;
        const auto strip = [&](int i) {
            float x, y, outerX, outerPhi;
            if (i < leg || i > leg + socketSteps) {
                const float side = i < leg ? -1.f : 1.f;
                const float t = float(i < leg ? i : 2*leg + socketSteps - i) / leg;
                x = (t-1)*half;
                y = side*hole;
                outerX = (2*t-1)*half;
                outerPhi = side*sector;
            } else {
                const float t = 2.f*(i-leg)/socketSteps - 1;
                x = hole*std::cos(t*tau/4);
                y = hole*std::sin(t*tau/4);
                outerX = half;
                outerPhi = t*sector;
            }
            const float phi = std::asin(y/drum);
            std::array<EngineSceneVertex, 8> points;
            for (int j = 0; j <= rows; ++j) {
                const float f = float(j)/rows;
                const float a = std::lerp(phi, outerPhi, f);
                const auto n = Vector3Transform({0, std::sin(a), std::cos(a)}, rotation);
                points[j] = {{hub.x + std::lerp(x, outerX, f), drum*n.y, drum*n.z}, n, paint};
            }
            return points;
        };
        const auto lip = [&](const EngineSceneVertex& v) {
            return Vector3Subtract(v.position, Vector3Scale(v.normal, .025f*drum));
        };
        auto prev = strip(0);
        for (int i = 1; i <= 2*leg + socketSteps; ++i) {
            const auto next = strip(i);
            for (int j = 0; j < rows; ++j)
                smoothQuad(mesh, prev[j], prev[j+1], next[j+1], next[j]);
            quad(mesh, lip(prev[0]), prev[0].position, next[0].position, lip(next[0]), dark);
            prev = next;
        }
    }

    // The bearing arm stays on the shaft when the fairing is removed.
    void bladeMount(Mesh& mesh, Vector3 hub, float radius, const PropellerHub& mount, float angle, bool wood) {
        const auto radial = Vector3{0, -std::sin(angle), std::cos(angle)};
        const auto axial = [&](float distance) { return Vector3Add(hub, Vector3Scale(radial, distance)); };
        const float drum = radius*mount.drumRadius, hole = radius*mount.bore;
        const float seat = radius*mount.rootStation();
        tube(mesh, axial(.76f*drum), axial(seat - .022f*radius), .80f*hole, .87f*hole, casting, true, 16);
        tube(mesh, axial(seat - .023f*radius), axial(seat), .94f*hole, .91f*hole, steel, true, 16);
        tube(mesh, axial(seat), axial(seat + .006f*radius), .88f*hole, .82f*hole,
             wood ? brass : dark, false, 16, .15f*hole);
    }

    // Fixed wooden blades share a laminated centre under a through-bolted crush plate.
    void woodenBoss(Mesh& mesh, Vector3 hub, float radius, const PropellerHub& mount, Vector4 paint) {
        const float r = radius * mount.radius, h = radius * mount.halfWidth;
        const auto at = [&](float x, float y = 0, float z = 0) { return Vector3Add(hub, {x, y, z}); };
        const Vector4 walnut{.42f, .20f, .076f, 0};
        for (int i = 0; i < 7; ++i) {
            const float x = h * (2.f*i/7 - 1);
            tube(mesh, at(x), at(x + 2*h/7), r, r, i % 2 ? walnut : paint, false, 32);
        }
        tube(mesh, at(h), at(h + .06f*r), r, .94f*r, paint, true, 32);
    }

    // Exposed hardware rotates with the opaque barrel. Coordinates below are
    // measured from its front face, in barrel radii, including on small props.
    void mountingFace(Mesh& mesh, Vector3 face, float r, const PropellerHub& mount, int sides, bool bare) {
        const auto at = [&](float x, float y = 0, float z = 0) {
            return Vector3Add(face, {x*r, y*r, z*r});
        };
        const auto bolts = [&](float x, float circle, int count, float size, Vector4 metal) {
            for (int i = 0; i < count; ++i) {
                const float y = circle*std::cos(i*tau/count), z = circle*std::sin(i*tau/count);
                tube(mesh, at(x-.01f,y,z), at(x+.30f*size,y,z), size*r, size*r, dark, true, 12);
                tube(mesh, at(x+.25f*size,y,z), at(x+.87f*size,y,z), .72f*size*r, .72f*size*r, metal, true, 6);
            }
        };
        const auto steps = mount.bareProfile();
        const auto plate = steps.front();
        if (mount.integralWood)
            tube(mesh, at(.05f), at(plate.end), .79f*r, plate.radius*r, steel, true, sides);
        else
            tube(mesh, face, at(plate.end), r, plate.radius*r, steel, true, sides);
        bolts(plate.end, mount.boltCircle(), mount.boltCount(), .115f, mount.variablePitch ? steel : brass);
        if (!bare) return; // the wooden crush plate is also visible with its centre cap fitted

        const auto band = [&](int i, Vector4 finish, int facets) {
            const float radius = steps[i].radius * r;
            tube(mesh, at(steps[i-1].end - .005f), at(steps[i].end), radius, radius, finish, true, facets);
        };
        band(1, dark, 32);
        if (mount.variablePitch) {
            // Oil-operated pitch-change cylinder with a retaining band and bolted cover.
            band(2, casting, 32);
            tube(mesh, at(.215f), at(.254f), .515f*r, .515f*r, brass, false, 32, .025f*r);
            band(3, steel, 32);
            band(4, casting, 32);
            bolts(steps.back().end, .34f, 6, .067f, steel);
            tube(mesh, at(.63f), at(.66f), .18f*r, .16f*r, dark, true, 20);
            tube(mesh, at(.65f), at(.70f), .11f*r, .11f*r, brass, true, 6);
        } else {
            // Retaining nut on the end of the drive shaft, no pitch piston.
            band(2, steel, 6);
            band(3, dark, 24);
            band(4, steel, 24);
            tube(mesh, at(steps.back().end - .005f), at(steps.back().end + .005f), .063f*r, .063f*r, dark, true, 12);
        }
    }

    // Sweep each meridian once. The pole normal is axial even on the slender nose.
    void spinner(Mesh& mesh, float x0, float radius, Vector4 material, SpinnerShape shape, int sides, float phase) {
        constexpr int segments = 12;
        const auto profile = spinnerProfile(shape);
        struct Sample { float x, r, nx, nr; };
        std::array<Sample, segments+1> curve;
        for (int i = 0; i <= segments; ++i) {
            const float t = std::sin((tau/4)*float(i)/segments);
            const float r = profile.radius(t);
            const auto n = Vector2Normalize({profile.normalX(t), r*profile.aspect});
            curve[i] = {x0 + t*radius*profile.aspect, radius*r, n.x, n.y};
        }
        const auto meridian = [&](int j) {
            const float a = phase + tau*float(j%sides)/sides;
            const float y = std::cos(a), z = std::sin(a);
            std::array<EngineSceneVertex, segments+1> line;
            for (int i = 0; i <= segments; ++i) {
                const auto& c = curve[i];
                line[i] = {{c.x, c.r*y, c.r*z}, {c.nx, c.nr*y, c.nr*z}, material};
            }
            return line;
        };
        auto prev = meridian(0);
        for (int j = 1; j <= sides; ++j) {
            const auto next = meridian(j);
            for (int i = 1; i < segments; ++i)
                smoothQuad(mesh, prev[i-1], next[i-1], next[i], prev[i]);
            mesh.insert(mesh.end(), {prev[segments-1], next[segments-1], next[segments]});
            prev = next;
        }
    }
}

namespace {
    // An exhaust outlet in the block frame (scene units), with its plume size relative to the V8's: the open end
    // of the layout pipe route (index into EngineLayout::pipes), whose own gas lights its flame.
    struct Outlet {
        Vector3 rim;
        Vector3 axis;
        std::size_t bank;
        float size;
        float seed;
        std::size_t route;
        Vector3 end;
        float radius;
    };

    Vector3 meters(float x, float y, float z) { return {x * unitsPerMeter, y * unitsPerMeter, z * unitsPerMeter}; }

    // Exhaust smoke puffs drifting from the outlet and rising (without an airflow to carry streaklines), and the
    // flame of fuel burning in the pipe.
    void plume(Mesh& mesh, Mesh& translucent, const Outlet& outlet, float smoke, float flame, float time, int puffs) {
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
                const float remaining = 1 - phase;
                const Vector4 ash{shade, shade + 0.035f, shade + 0.065f, 0.45f * smoke * remaining * remaining};
                tube(translucent, {p.x, p.y, p.z - radius * 0.55f}, {p.x, p.y, p.z + radius * 0.18f},
                     radius * 0.55f, radius, ash);
                tube(translucent, {p.x, p.y, p.z + radius * 0.18f}, {p.x, p.y, p.z + radius * 0.68f},
                     radius, radius * 0.37f, ash);
            }
        }
        if (flame > 0.012f) {
            const Vector3 tip = Vector3Add(rim, Vector3Scale(axis, flameLength));
            const Vector3 root = Vector3Add(rim, Vector3Scale(axis, 0.015f * s));
            // A lean, hot flame: pink at its edges, blue in its core.
            tube(mesh, root, tip, 0.082f * s * std::sqrt(flame), 0, {0.96f, 0.38f, 0.84f, 1});
            tube(mesh, Vector3Add(root, {0, 0, 0.035f * s}),
                 Vector3Add(Vector3Lerp(root, tip, 0.62f), {0, 0, 0.035f * s}),
                 0.037f * s * std::sqrt(flame), 0, {0.55f, 0.74f, 1.0f, 1});
        }
    }

    Vector3 at(const LayoutPoint<float>& p) { return meters(p[0], p[1], p[2]); }

    // A cylinder's point in scene units (see CylinderLayout::point).
    Vector3 at(const CylinderLayout<float>& c, float along, float out = 0, float x = 0) {
        return at(c.point(along, out, x));
    }

    // Turns a box's local z onto a cylinder axis leaning bankAngle from vertical toward +y.
    Matrix bankTilt(float bankAngle_rad) { return MatrixRotateX(-bankAngle_rad); }

    /*
        The engine's outside, drawn from the same shell parts the CFD blocks the air with and the layout test checks
        for enclosing the moving parts: rolled boxes for crankcase, banks, heads and covers, frustums for noses,
        housings and accessories. A finned part is a barrel at half its radius ringed by cooling fins.
    */
    void shellParts(Mesh& mesh, const EngineLayout<float>& layout) {
        const Vector4 fins{0.42f, 0.41f, 0.37f, 0};
        const auto material = [&](ShellFinish finish) {
            switch (finish) {
            case ShellFinish::dark: return dark;
            case ShellFinish::steel: return steel;
            case ShellFinish::brass: return brass;
            case ShellFinish::fins: return fins;
            default: return casting;
            }
        };
        for (const auto& part : layout.shell) {
            if (part.shape == ShellShape::box) {
                const auto centre = at(part.a_m), half = at(part.b_m);
                const auto rotation = bankTilt(part.roll_rad);
                const auto local = [&](float x, float y, float z) {
                    return Vector3Add(centre, Vector3Transform({x,y,z}, rotation));
                };
                const auto enamel = part.finish == ShellFinish::casting && part.roll_rad != 0
                    ? Vector4{.095f,.12f,.105f,-.5f} : material(part.finish);
                // Raised rocker covers follow the bank, even on an edited engine.
                const bool cover = part.roll_rad != 0 && std::none_of(layout.shell.begin(), layout.shell.end(),
                    [&](const auto& other) {
                        return other.shape == ShellShape::box && other.roll_rad == part.roll_rad && other.a_m[2] > part.a_m[2];
                    });
                if (cover) {
                    const float u = unitsPerMeter;
                    const Vector4 lacquer{.054f,.071f,.066f,-.58f};
                    castBox(mesh,centre,half,lacquer,rotation);
                    castBox(mesh,local(0,0,half.z),{.97f*half.x,.82f*half.y,.014f*u},lacquer,rotation);
                    for (float dy : {-.48f,0.f,.48f}) {
                        box(mesh,local(0,dy*half.y,half.z+.014f*u),{.83f*half.x,.003f*u,.002f*u},steel,rotation);
                    }
                    const int bays = std::max(2,int(layout.cylinders.size()/2));
                    for (float side : {-1.f,1.f}) for (int i=0; i<=bays; ++i) {
                        const float x = half.x*.90f*(2.f*i/bays-1), y = side*.9f*half.y;
                        tube(mesh,local(x,y,half.z-.002f*u),local(x,y,half.z+.006f*u),.006f*u,.006f*u,steel,true,6);
                    }
                    tube(mesh,local(-.72f*half.x,0,half.z),local(-.72f*half.x,0,half.z+.025f*u),
                         .022f*u,.022f*u,brass,true,12);
                    continue;
                }
                castBox(mesh, centre, half, enamel, rotation);
                // Split line, webbing and hex fasteners on the long castings.
                if (half.x > .17f * unitsPerMeter && half.z > .025f * unitsPerMeter
                    && (part.finish == ShellFinish::casting || part.finish == ShellFinish::dark)) {
                    const float lip = std::min(.006f * unitsPerMeter, half.z * .12f);
                    const int bays = std::max(3, int(layout.cylinders.size()/2));
                    for (float side : {-1.f,1.f}) {
                        const float y = side * half.y;
                        if (part.roll_rad == 0 && part.finish == ShellFinish::casting) {
                            // Inspection doors set between the crankcase webs.
                            const float spacing = half.x * 1.82f / bays;
                            for (int i=0; i<bays; ++i) {
                                const float x = spacing * (i+.5f-bays*.5f);
                                castBox(mesh, local(x,y,0), {spacing*.38f,lip,half.z*.44f}, dark, rotation);
                                castBox(mesh, local(x,y+side*lip,0),
                                        {spacing*.35f,lip*.55f,half.z*.39f},enamel,rotation);
                                for (float dx : {-.26f,.26f})
                                    tube(mesh, local(x+dx*spacing,y+side*lip,0),
                                         local(x+dx*spacing,y+side*lip*2,0),lip,lip,steel,true,6);
                            }
                        }
                        box(mesh, local(0,y,-.68f*half.z), {half.x*.99f,lip,lip}, steel, rotation);
                        for (int i = 0; i <= bays; ++i) {
                            const float x = half.x * .91f * (2.f*i/bays-1);
                            box(mesh, local(x,y,0), {lip,lip*.65f,half.z*.72f}, enamel, rotation);
                            tube(mesh, local(x,y,-.68f*half.z), local(x,y+side*lip*1.95f,-.68f*half.z),
                                 lip*1.3f,lip*1.3f,steel,true,6);
                        }
                    }
                }
                continue;
            }
            const auto a = at(part.a_m);
            const auto b = at(part.b_m);
            const float rA = part.radiusA_m * unitsPerMeter;
            const float rB = part.radiusB_m * unitsPerMeter;
            if (part.finish != ShellFinish::fins) {
                tube(mesh, a, b, rA, rB, material(part.finish), true, 20);
                if (rA > .085f * unitsPerMeter && Vector3Distance(a,b) > .04f * unitsPerMeter) {
                    const auto axis = Vector3Normalize(Vector3Subtract(b,a));
                    // Keep the inside shoulder clear of the volute's recessed face.
                    const float lip = .004f * unitsPerMeter;
                    tube(mesh, a, Vector3Add(a,Vector3Scale(axis,lip)), rA+lip, rA+lip, dark, false, 20, lip);
                    tube(mesh, Vector3Subtract(b,Vector3Scale(axis,lip)), b, rB+lip, rB+lip, steel, false, 20, lip);
                }
                continue;
            }
            tube(mesh, a, b, 0.52f * rA, 0.52f * rB, casting);
            const float length = Vector3Distance(a, b);
            const int count = std::max(2, int(length / (0.0095f * unitsPerMeter)));
            for (int fin = 0; fin < count; ++fin) {
                const float t0 = (float(fin) + 0.3f) / float(count);
                const float t1 = t0 + 0.37f / float(count);
                tube(mesh, Vector3Lerp(a, b, t0), Vector3Lerp(a, b, t1), rA + (rB - rA) * t0, rA + (rB - rA) * t1, fins, true, 20);
            }
        }
        // The stationary seal carrier seats in the nose over the output bearing.
        // Leave the shaft itself to the rotor, and the exposed bearing to X-ray.
        for (const auto& shaft : layout.shafts) {
            if (shaft.role != ShaftRole::propeller) continue;
            const auto& a = shaft.from_m;
            const auto& b = shaft.to_m;
            for (const auto& bearing : layout.bearings) {
                const auto& c = bearing.centre_m;
                if (c[0] < std::min(a[0], b[0]) || c[0] > std::max(a[0], b[0])
                    || std::hypot(c[1] - a[1], c[2] - a[2]) > 1e-4f) continue;
                const float r = bearing.radius_m * unitsPerMeter;
                const Vector3 face = Vector3Add(at(c), meters(.8f * bearing.length_m, 0, 0));
                tube(mesh, at(c), face, 1.32f*r, 1.26f*r, dark, true, 24);
                tube(mesh, face, Vector3Add(face, {.06f*r,0,0}), 1.08f*r, 1.08f*r, steel, true, 24);
            }
        }
    }

    // Flame colour and glow, flickering.
    Vector4 flame(float time, float seed) {
        const float flicker = 0.5f + 0.5f * std::sin(time * 97 + seed * 5.3f) * std::sin(time * 41 + seed);
        return {1.0f, 0.55f + 0.35f * flicker, 0.12f + 0.2f * flicker, 1.0f};
    }

    Vector3 lerpPoint(const LayoutPoint<float>& a, const LayoutPoint<float>& b, float t) {
        return Vector3Lerp(at(a), at(b), t);
    }

    constexpr int pipeSides = 10;
    struct PipeRing {
        Vector3 centre;
        Vector3 tangent;
        float radius;
        Vector3 inward{};
        float innerScale = 1;
        float station_m = 0;
    };

    std::vector<PipeRing> roundedPipe(const PipeRoute<float>& route) {
        std::vector<Vector3> points;
        std::vector<float> radii;
        for (std::size_t i = 0; i < route.path_m.size(); ++i) {
            const auto point = at(route.path_m[i]);
            if (points.empty() || Vector3DistanceSqr(points.back(), point) > 1e-10f) {
                points.push_back(point);
                radii.push_back(0.5f * route.outerDiameterAt_m(i) * unitsPerMeter);
            }
        }
        if (points.size() < 2) {
            return {};
        }
        std::vector<PipeRing> rings;
        rings.push_back({points.front(), Vector3Normalize(Vector3Subtract(points[1], points[0])), radii.front()});
        float station_m = 0;
        for (std::size_t i = 1; i + 1 < points.size(); ++i) {
            const auto corner = points[i];
            const auto incoming = Vector3Subtract(corner, points[i - 1]);
            const auto outgoing = Vector3Subtract(points[i + 1], corner);
            const float before = Vector3Length(incoming), after = Vector3Length(outgoing);
            station_m += before / unitsPerMeter;
            const auto in = Vector3Scale(incoming, 1 / before), out = Vector3Scale(outgoing, 1 / after);
            const float cosine = std::clamp(Vector3DotProduct(in, out), -1.0f, 1.0f);
            if (cosine > 0.9999f || cosine < -0.9999f) {
                rings.push_back({corner, in, radii[i], {}, 1, station_m});
                continue;
            }
            const float angle = std::acos(cosine);
            const float halfTurn = std::tan(0.5f * angle);
            // Leave room on both straight runs for the flattened inner wall to recover.
            const float trim = std::min(2.0f * radii[i] * halfTurn, 0.38f * std::min(before, after));
            const float bendRadius = trim / halfTurn;
            const auto entry = Vector3Subtract(corner, Vector3Scale(in, trim));
            const auto normal = Vector3Normalize(Vector3Subtract(out, Vector3Scale(in, cosine)));
            const int steps = int(std::ceil(angle / (tau / 48)));
            const float entryRadius = std::lerp(radii[i], radii[i - 1], trim / before);
            const float exitRadius = std::lerp(radii[i], radii[i + 1], trim / after);
            const float shoulder = std::min(std::max(entryRadius, exitRadius), 0.48f * std::min(before, after) - trim);
            const bool tight = 0.85f * bendRadius < std::max(entryRadius, exitRadius);
            if (tight && shoulder > 0) {
                rings.push_back({Vector3Subtract(entry, Vector3Scale(in, shoulder)), in,
                    std::lerp(radii[i], radii[i - 1], (trim + shoulder) / before), {}, 1,
                    station_m - (trim + shoulder) / unitsPerMeter});
            }
            for (int step = 0; step <= steps; ++step) {
                const float f = float(step) / float(steps);
                const float s = std::sin(angle * f), c = std::cos(angle * f);
                const auto centre = Vector3Add(entry, Vector3Scale(
                    Vector3Add(Vector3Scale(in, s), Vector3Scale(normal, 1 - c)), bendRadius));
                const auto tangent = Vector3Add(Vector3Scale(in, c), Vector3Scale(normal, s));
                const float radius = std::lerp(entryRadius, exitRadius, f);
                const auto inward = Vector3Subtract(Vector3Scale(normal, c), Vector3Scale(in, s));
                // Tight elbows flatten on the inside rather than folding through their centre of curvature.
                const float innerScale = radius > 0 ? std::min(1.0f, 0.85f * bendRadius / radius) : 1.0f;
                rings.push_back({centre, tangent, radius, inward, innerScale,
                                 station_m + (2 * f - 1) * trim / unitsPerMeter});
            }
            if (tight && shoulder > 0) {
                rings.push_back({Vector3Add(corner, Vector3Scale(out, trim + shoulder)), out,
                    std::lerp(radii[i], radii[i + 1], (trim + shoulder) / after), {}, 1,
                    station_m + (trim + shoulder) / unitsPerMeter});
            }
        }
        rings.push_back({points.back(), Vector3Normalize(Vector3Subtract(points.back(), points[points.size() - 2])),
                         radii.back(), {}, 1,
                         station_m + Vector3Distance(points.back(), points[points.size() - 2]) / unitsPerMeter});
        return rings;
    }

    using PipeLoop = std::array<Vector3, pipeSides>;

    PipeLoop pipeLoop(const PipeRing& ring, Vector3& radial, float scale) {
        const auto axis = ring.tangent;
        radial = Vector3Subtract(radial, Vector3Scale(axis, Vector3DotProduct(axis, radial)));
        radial = Vector3Normalize(Vector3LengthSqr(radial) > 1e-6f ? radial : Vector3Perpendicular(axis));
        const auto across = Vector3CrossProduct(axis, radial);
        PipeLoop loop;
        for (int i = 0; i < pipeSides; ++i) {
            const float a = tau * float(i) / pipeSides;
            const auto spoke = Vector3Add(Vector3Scale(radial, std::cos(a)), Vector3Scale(across, std::sin(a)));
            const float inside = std::max(0.0f, Vector3DotProduct(spoke, ring.inward));
            const auto shape = Vector3Add(spoke, Vector3Scale(ring.inward, (ring.innerScale - 1) * inside));
            loop[i] = Vector3Add(ring.centre, Vector3Scale(shape, ring.radius * scale));
        }
        return loop;
    }

    void pipeSpan(Mesh& mesh, const PipeLoop& a, const PipeLoop& b, Vector4 material, float from = 0, float to = 1) {
        const auto normal = [&](const PipeLoop& ring, int i) {
            const auto across = Vector3Subtract(ring[(i+1)%pipeSides], ring[(i+pipeSides-1)%pipeSides]);
            return Vector3Normalize(Vector3CrossProduct(across, Vector3Subtract(b[i], a[i])));
        };
        std::array<Vector3, pipeSides> na, nb;
        for (int i = 0; i < pipeSides; ++i) {
            na[i] = normal(a, i);
            nb[i] = normal(b, i);
        }
        const auto vertex = [&](int i, float t) {
            return EngineSceneVertex{Vector3Lerp(a[i], b[i], t), Vector3Lerp(na[i], nb[i], t), material};
        };
        for (int i = 0; i < pipeSides; ++i) {
            const int next = (i + 1) % pipeSides;
            smoothQuad(mesh, vertex(i,from), vertex(next,from), vertex(next,to), vertex(i,to));
        }
    }

    void routeTube(Mesh& mesh, const PipeRoute<float>& route, float scale, Vector4 material, bool capped = true) {
        const auto rings = roundedPipe(route);
        if (rings.empty()) {
            return;
        }
        auto radial = Vector3Perpendicular(rings.front().tangent);
        auto previous = pipeLoop(rings.front(), radial, scale);
        if (capped) {
            for (int i = 0; i < pipeSides; ++i) {
                tri(mesh, rings.front().centre, previous[(i + 1) % pipeSides], previous[i], material);
            }
        }
        for (std::size_t i = 1; i < rings.size(); ++i) {
            const auto next = pipeLoop(rings[i], radial, scale);
            pipeSpan(mesh, previous, next, material);
            previous = next;
        }
        if (capped && !route.outlet) {
            for (int i = 0; i < pipeSides; ++i) {
                tri(mesh, rings.back().centre, previous[i], previous[(i + 1) % pipeSides], material);
            }
        }
    }

    // Short slugs riding along a route, showing which way and how fast the liquid moves.
    void flowDashesAtDistance(Mesh& mesh, const std::vector<PipeRing>& rings, double distance_m, Vector4 material,
                              float spacing_m, float from_m, float to_m) {
        if (rings.empty() || to_m <= from_m) {
            return;
        }
        spacing_m = std::min(spacing_m, to_m - from_m);
        float phase = float(std::fmod(distance_m - from_m, spacing_m));
        const float dashLength = 0.30f * spacing_m;
        if (phase > 0) {
            phase -= spacing_m;
        }
        float dash = from_m + phase;
        auto radial = Vector3Perpendicular(rings.front().tangent);
        auto previous = pipeLoop(rings.front(), radial, 1.035f);
        for (std::size_t i = 1; i < rings.size(); ++i) {
            const auto next = pipeLoop(rings[i], radial, 1.035f);
            const float start = rings[i - 1].station_m, end = rings[i].station_m;
            const float length = end - start;
            if (start >= to_m) {
                break;
            }
            while (end > start && dash < end) {
                const float lo = std::max({start, dash, from_m});
                const float hi = std::min({end, dash + dashLength, to_m});
                if (hi > lo) {
                    pipeSpan(mesh, previous, next, material, (lo - start) / length, (hi - start) / length);
                }
                if (dash + dashLength > end || dash >= to_m) {
                    break;
                }
                dash += spacing_m;
            }
            previous = next;
        }
    }

    constexpr Vector4 fuelGreen{xray_colors::fuel[0], xray_colors::fuel[1], xray_colors::fuel[2], 0};
    constexpr Vector4 fuelHoseRubber{0.10f, 0.13f, 0.105f, 0};

    void fuelLine(Mesh& mesh, const PipeRoute<float>& route, double volume_m3, float spacing_m) {
        routeTube(mesh, route, 1, fuelGreen);
        const double area_m2 = std::numbers::pi * 0.25 * route.diameter_m * route.diameter_m;
        const auto rings = roundedPipe(route);
        if (!rings.empty()) {
            flowDashesAtDistance(mesh, rings, volume_m3 / area_m2, {0.52f, 1.0f, 0.38f, 0.5f}, spacing_m,
                                 0, rings.back().station_m);
        }
    }

    // Engine oil: dark brown cold, amber hot.
    Vector4 oilColor(const std::optional<EngineSceneState<float>::Lubrication>& oil, float brighten) {
        const auto [r, g, b] = xray_colors::oil(oil);
        return {std::min(1.0f, r * brighten), std::min(1.0f, g * brighten), std::min(1.0f, b * brighten), 0};
    }

    // Coolant: blue cold, red hot, white while boiling.
    Vector4 coolantColor(const std::optional<EngineSceneState<float>::Coolant>& water, float brighten) {
        const auto [r, g, b] = xray_colors::coolant(water);
        return {std::min(1.0f, r * brighten), std::min(1.0f, g * brighten), std::min(1.0f, b * brighten), 0};
    }

    // Every open exhaust end of the layout's pipes, an outlet of its bank.
    std::vector<Outlet> exhaustOutlets(const EngineSceneState<float>& state) {
        std::vector<Outlet> outlets;
        if (!state.layout) {
            return outlets;
        }
        const float plumeSize = state.layout->plumeSize;
        const auto& pipes = state.layout->pipes;
        for (std::size_t i = 0; i < pipes.size(); ++i) {
            const auto& route = pipes[i];
            if (!route.exterior || !route.outlet || route.path_m.size() < 2) {
                continue;
            }
            const auto end = at(route.path_m.back());
            const auto axis = Vector3Normalize(Vector3Subtract(end, at(route.path_m[route.path_m.size() - 2])));
            const float radius = 0.5f * route.diameterAt_m(route.path_m.size() - 1) * unitsPerMeter;
            const auto rim = Vector3Add(end, Vector3Scale(axis, 0.4f * radius));
            const bool bankB = route.pipeId && state.exhaustPipes[1] != state.exhaustPipes[0]
                               && *route.pipeId == state.exhaustPipes[1];
            outlets.push_back({rim, axis, bankB ? 1u : 0u, plumeSize,
                               float(outlets.size()) * 1.7f + (bankB ? 3.0f : -3.0f), i, end, radius});
        }
        return outlets;
    }

    // Hull-local metres, not scaled motor mesh coordinates. Only the hose
    // upstream of this through-transom fitting swivels with the long-tail.
    struct LaunchTailpipe {
        Vector3 rim;
        float radius;
    };

    LaunchTailpipe launchTailpipe(const Outlet& outlet, size_t index) {
        return {workshop::LaunchHull::exhaustRim(index),
                std::max(.014f, outlet.radius / unitsPerMeter)};
    }

    /*
        The layout's exterior pipes and vessels, part of the engine's outside: exhaust stubs, collectors and
        expansion chambers coloured by their wall temperature, intake pipes, coolant returns and the
        carburettor and header tank, and a steel rim on every exhaust outlet.
    */
    Vector4 exteriorPipeMaterial(PipeRole role, float wallTemperature_K) {
        if (role == PipeRole::exhaust) {
            return pipeColor(wallTemperature_K);
        }
        return isCoolantPipe(role) ? brass : dark;
    }

    constexpr float xrayWallOpacity = 0.03f;

    Vector4 xrayPipeWall(const PipeRoute<float>& route, float wallTemperature_K) {
        auto wall = route.exterior && route.role == PipeRole::exhaust
            ? exteriorPipeMaterial(route.role, wallTemperature_K) : Vector4{0.55f, 0.60f, 0.62f, 0.0f};
        wall.w = xrayWallOpacity;
        return wall;
    }

    void rod(Mesh&, std::array<float,3>, std::array<float,3>, float, Vector4);

    void recoilStarter(Mesh& mesh, float stroke) {
        rod(mesh,{-.065f,0,0},{-.036f,0,0},.058f,dark);
        rod(mesh,{-.07f,0,0},{-.065f,0,0},.046f,steel);
        const float reach=.097f+.48f*std::sin(tau*.5f*std::clamp(stroke,0.f,1.f));
        rod(mesh,{-.06f,.04f,0},{-.06f,reach,.03f},.003f,{.89f,.78f,.56f,0});
        rod(mesh,{-.10f,reach,.03f},{-.02f,reach,.03f},.011f,{.34f,.17f,.083f,0});
    }

    void exteriorParts(Mesh& mesh, Mesh& glass, const EngineSceneState<float>& state, const std::vector<Outlet>& outlets,
                       const Groups& groups, bool inside, const std::vector<PipeRoute<float>>& pipes) {
        if (!state.layout) return;
        for (std::size_t i = 0; i < pipes.size(); ++i) {
            const auto& route = pipes[i];
            const auto group = isGasPipe(route.role) ? Group::gas
                              : isOilPipe(route.role) ? Group::oil
                              : route.role == PipeRole::fuelSupply                                  ? Group::fuel
                                                                                                     : Group::coolant;
            if (!route.exterior || !groups[group] || inside) {
                continue;
            }
            const auto& gas = i < state.pipeGas.size() ? state.pipeGas[i] : EngineSceneState<float>::Gas{};
            routeTube(mesh, route, 1, exteriorPipeMaterial(route.role, gas.wallTemperature_K));
            // Seat the axial intake elbow in a bolted flange on the first impeller's end plate.
            if (const auto& blower = state.layout->supercharger;
                blower && route.role == PipeRole::intake && route.path_m.size() >= 2) {
                const auto& eye = blower->impellerCentre_m.front();
                const auto& end = route.path_m.back();
                if (end[0] < eye[0] && eye[0] - end[0] < blower->impellerWidth_m &&
                    std::hypot(end[1] - eye[1], end[2] - eye[2]) < .001f) {
                    const float r = .5f * route.diameterAt_m(route.path_m.size() - 1);
                    const float face = eye[0] - .5f * blower->impellerWidth_m - .012f;
                    const auto seat = [&](float depth, float y = 0, float z = 0) {
                        return meters(face - depth * r, eye[1] + y * r, eye[2] + z * r);
                    };
                    const float radius = r * unitsPerMeter;
                    tube(mesh, seat(-.05f), seat(.20f), 1.50f * radius, 1.45f * radius, dark, true, 28);
                    tube(mesh, seat(.19f), seat(.36f), 1.17f * radius, 1.09f * radius, steel, true, 24);
                    for (int k = 0; k < 8; ++k) {
                        const float angle = tau * k / 8;
                        const float y = 1.30f * std::cos(angle), z = 1.30f * std::sin(angle);
                        tube(mesh, seat(.19f, y, z), seat(.28f, y, z), .085f * radius, .085f * radius, steel, true, 6);
                    }
                }
            }
        }
        if (groups[Group::gas]) {
            for (const auto& outlet : outlets) {
                const auto& route = pipes[outlet.route];
                const auto gas = outlet.route < state.pipeGas.size() ? state.pipeGas[outlet.route] : EngineSceneState<float>::Gas{};
                const auto material = inside ? xrayPipeWall(route, gas.wallTemperature_K)
                                             : exteriorPipeMaterial(route.role, gas.wallTemperature_K);
                const float r = outlet.radius;
                tube(inside ? glass : mesh, outlet.end, outlet.rim, 1.06f*r, 1.06f*r, material, false, 16);
                if (!inside) {
                    // Rolled metal lip and an inward-facing, soot-darkened bore.
                    const auto u = Vector3Normalize(Vector3Perpendicular(outlet.axis));
                    const auto v = Vector3CrossProduct(outlet.axis,u);
                    const auto back = Vector3Subtract(outlet.end,Vector3Scale(outlet.axis,.55f*r));
                    const auto point = [&](float angle, float radius, Vector3 centre) {
                        return Vector3Add(centre,Vector3Add(Vector3Scale(u,radius*std::cos(angle)),
                                                           Vector3Scale(v,radius*std::sin(angle))));
                    };
                    constexpr Vector4 soot{.016f,.011f,.009f,0};
                    for (int k=0; k<16; ++k) {
                        const float a = tau*k/16, b = tau*(k+1)/16;
                        const auto left = point(a,.87f*r,outlet.rim), right = point(b,.87f*r,outlet.rim);
                        const auto inner = point(a,.82f*r,back), next = point(b,.82f*r,back);
                        quad(mesh,point(a,1.06f*r,outlet.rim),point(b,1.06f*r,outlet.rim),right,left,material);
                        quad(mesh,left,right,next,inner,soot);
                        tri(mesh,back,inner,next,soot);
                    }
                }
            }
        }
        for (const auto& vessel : state.layout->vessels) {
            if ((vessel.role == VesselRole::carburettor && groups[Group::fuel])
                || (vessel.role == VesselRole::headerTank && groups[Group::coolant])) {
                const auto c = at(vessel.centre_m), h = at(vessel.halfSize_m);
                castBox(mesh, c, h, brass);
                box(mesh, c, {h.x*1.025f,h.y*1.025f,.045f*h.z}, dark);
                const auto top = Vector3Add(c,{0,0,h.z});
                const float cap = .35f * std::min(h.x,h.y);
                tube(mesh, top, Vector3Add(top,{0,0,.4f*cap}), cap, cap, steel);
            }
        }
    }

    Vector4 xrayGas(const EngineSceneState<float>::Gas& gas) {
        const auto [r, g, b] = xray_colors::gas(gas);
        return {r, g, b, gas.burning ? 0.09f : 0.055f};
    }

    // A direction across the x axis, `angle` from +z toward +y.
    Vector3 radial(float angle) { return {0, std::sin(angle), std::cos(angle)}; }

    // A (y, z) offset of `radius` along radial(angle).
    Vector2 polar(float angle, float radius) { return {radius * std::sin(angle), radius * std::cos(angle)}; }

    // The convex hull of points, by the monotone chain.
    std::vector<Vector2> convexHull(std::vector<Vector2> points) {
        std::sort(points.begin(), points.end(),
                  [](Vector2 a, Vector2 b) { return a.x < b.x || (a.x == b.x && a.y < b.y); });
        if (points.size() < 3) {
            return points;
        }
        const auto cross = [](Vector2 o, Vector2 a, Vector2 b) {
            return (a.x - o.x) * (b.y - o.y) - (a.y - o.y) * (b.x - o.x);
        };
        std::vector<Vector2> hull(2 * points.size());
        std::size_t k = 0;
        for (const auto& p : points) {
            while (k >= 2 && cross(hull[k - 2], hull[k - 1], p) <= 0) {
                --k;
            }
            hull[k++] = p;
        }
        for (std::size_t i = points.size() - 1, lower = k + 1; i-- > 0;) {
            while (k >= lower && cross(hull[k - 2], hull[k - 1], points[i]) <= 0) {
                --k;
            }
            hull[k++] = points[i];
        }
        hull.resize(k - 1);
        return hull;
    }

    /*
        A prism along x from x0 to x1 over a polygon of (y, z) offsets from (y, z), all in metres. The polygon must
        be star-shaped about that centre: the end caps are fans from it.
    */
    void prismX(Mesh& mesh, float x0, float x1, float y, float z, std::vector<Vector2> polygon, Vector4 material) {
        float area = 0;
        for (std::size_t i = 0; i < polygon.size(); ++i) {
            const auto p = polygon[i], q = polygon[(i + 1) % polygon.size()];
            area += p.x * q.y - q.x * p.y;
        }
        if (area < 0) {
            std::reverse(polygon.begin(), polygon.end());
        }
        const auto point = [&](float x, Vector2 p) { return meters(x, y + p.x, z + p.y); };
        const Vector3 front = meters(x1, y, z), back = meters(x0, y, z);
        for (std::size_t i = 0; i < polygon.size(); ++i) {
            const auto p = polygon[i], q = polygon[(i + 1) % polygon.size()];
            quad(mesh, point(x0, p), point(x0, q), point(x1, q), point(x1, p), material);
            tri(mesh, front, point(x1, p), point(x1, q), material);
            tri(mesh, back, point(x0, q), point(x0, p), material);
        }
    }

    // A spur gear's outline about its centre: `teeth` teeth on the pitch circle, addendum one module.
    std::vector<Vector2> gearOutline(float radius, unsigned teeth) {
        const float module = 2 * radius / float(teeth);
        const float root = radius - 1.25f * module, tip = radius + module;
        const float pitch = tau / float(teeth);
        std::vector<Vector2> outline;
        for (unsigned k = 0; k < teeth; ++k) {
            const float a = pitch * float(k);
            outline.push_back(polar(a - 0.30f * pitch, root));
            outline.push_back(polar(a - 0.16f * pitch, tip));
            outline.push_back(polar(a + 0.16f * pitch, tip));
            outline.push_back(polar(a + 0.30f * pitch, root));
        }
        return outline;
    }

    // A key flat on a shaft, showing it turn.
    void shaftKey(Mesh& solid, Vector3 centre, float radius, float length, float angle, Vector4 material) {
        const auto d = radial(angle);
        box(solid, Vector3Add(centre, Vector3Scale(d, radius)), {0.5f * length, 0.35f * radius, 0.3f * radius},
            material, bankTilt(angle));
    }

    // Collects the moving parts at rest: the vertices added after begin() belong to that part.
    class Parts {
    public:
        Parts(Mesh& mesh, std::vector<MovingPart>& parts) : mesh(mesh), parts(parts), start(mesh.size()) {}
        Parts(const Parts&) = delete;
        ~Parts() { close(); }

        Mesh& begin(const MovingPart& part) {
            close();
            current = uint32_t(parts.size());
            parts.push_back(part);
            return mesh;
        }

    private:
        void close() {
            for (std::size_t i = start; i < mesh.size(); ++i) {
                mesh[i].part = current;
            }
            start = mesh.size();
        }

        Mesh& mesh;
        std::vector<MovingPart>& parts;
        std::size_t start;
        uint32_t current = 0;
    };

    using Motion = MovingPart::Motion;

    /*
        The crankshaft at angle zero: its journals, and per throw the crank pin between two webs, each web the
        hull of the journal and pin bosses with a counterweight forged on opposite the pin, a broad rounded sector
        that clears the pistons at bottom dead centre. The pins stand where the physics puts them
        (CylinderLayout::crankPin), so the rods meet them.
    */
    void crankshaftParts(Parts& parts, const EngineLayout<float>& layout) {
        auto& mesh = parts.begin({Motion::crank});
        float journal = 0;
        for (const auto& shaft : layout.shafts) {
            if (shaft.role == ShaftRole::crankshaft) {
                const float r = shaft.radius_m * unitsPerMeter;
                tube(mesh, at(shaft.from_m), at(shaft.to_m), r, r, steel);
                shaftKey(mesh, at(shaft.from_m), r, 0.4f * r, 0, dark);
                journal = shaft.radius_m;
            }
        }
        if (journal == 0) return;
        for (const float station : crankThrowStations(layout.cylinders)) {
            const CylinderLayout<float>* first = nullptr;
            float reach = 0;
            for (const auto& c : layout.cylinders) {
                if (std::abs(c.axialPosition_m - station) < 0.5f * c.bore_m) {
                    first = first ? first : &c;
                    reach = std::max(reach, std::abs(c.axialPosition_m - station));
                }
            }
            if (!first) {
                continue;
            }
            const float bore = first->bore_m;
            const float r = first->crankRadius_m();
            const float halfPin = reach + 0.17f * bore;
            const float web = 0.13f * bore;
            const auto pin = first->crankPin(0);
            const float angle = std::atan2(pin[1], pin[2]);
            const float pinRadius = std::max(0.22f * bore, 0.9f * journal);
            tube(mesh, meters(station - halfPin, pin[1], pin[2]), meters(station + halfPin, pin[1], pin[2]),
                 pinRadius * unitsPerMeter, pinRadius * unitsPerMeter, steel);
            std::vector<Vector2> bosses;
            for (int k = 0; k < 24; ++k) {
                const float a = tau * float(k) / 24;
                bosses.push_back(polar(a, 1.3f * journal));
                bosses.push_back(Vector2Add({pin[1], pin[2]}, polar(a, 1.25f * pinRadius)));
            }
            const auto webOutline = convexHull(std::move(bosses));
            const float opposite = angle + 0.5f * tau;
            const float outer = std::max(0.92f * r, 2.0f * journal);
            constexpr float spread = 1.15f;
            constexpr int arc = 16;
            std::vector<Vector2> weight;
            for (int k = 0; k <= arc; ++k) {
                const float t = float(k) / arc;
                const float edge = std::min(t, 1 - t) * arc;
                weight.push_back(polar(opposite - spread + 2 * spread * t, outer * (edge < 2 ? 0.86f + 0.07f * edge : 1.0f)));
            }
            for (int k = 1; k < 10; ++k) {
                weight.push_back(polar(opposite + spread + (tau - 2 * spread) * float(k) / 10, 1.3f * journal));
            }
            for (const float side : {-1.0f, 1.0f}) {
                const float a = station + side * halfPin, b = station + side * (halfPin + web);
                prismX(mesh, std::min(a, b), std::max(a, b), 0, 0, webOutline, steel);
                // Set in from the web's faces, so the faces never fight for the same pixels.
                const float c = station + side * (halfPin + 0.04f * web), d = station + side * (halfPin + 0.96f * web);
                prismX(mesh, std::min(c, d), std::max(c, d), 0, 0, weight, dark);
            }
        }
    }

    // Pistons at top dead centre (crank angle zero) with their rings and pins, and each connecting rod from its
    // small end on the pin to its big end on the crank pin.
    void pistonParts(Parts& parts, const EngineLayout<float>& layout) {
        const Vector4 pistonMetal{0.74f, 0.75f, 0.72f, 0};
        const float u = unitsPerMeter;
        for (std::size_t i = 0; i < layout.cylinders.size(); ++i) {
            const auto& c = layout.cylinders[i];
            const float bore = c.bore_m;
            const float pinDistance = c.pistonPinDistance_m(0);
            const float crown = pinDistance + c.crownHeight_m();
            const float skirt = crown - c.skirtLength_m();
            const float pistonRadius = 0.49f * bore * u;
            auto& piston = parts.begin({Motion::piston, {}, 1, i});
            tube(piston, at(c, skirt), at(c, crown - 0.01f * bore), pistonRadius, pistonRadius, pistonMetal);
            tube(piston, at(c, crown - 0.01f * bore), at(c, crown), pistonRadius, 0.96f * pistonRadius, steel);
            for (const float ring : {0.04f, 0.08f, 0.12f}) {
                tube(piston, at(c, crown - (ring + 0.012f) * bore), at(c, crown - ring * bore), 1.01f * pistonRadius,
                     1.01f * pistonRadius, dark, false);
            }
            const auto pin = at(c, pinDistance);
            const Vector3 pinHalf = meters(0.3f * bore, 0, 0);
            tube(piston, Vector3Subtract(pin, pinHalf), Vector3Add(pin, pinHalf), 0.07f * bore * u, 0.07f * bore * u,
                 steel);
            auto& rod = parts.begin({Motion::rod, {}, 1, i});
            const auto big = at(c.crankPin(0));
            const bool link = c.knuckleRadius_m > 0;
            if (!link && i == 0 && layout.cylinders.size() > 1 && layout.cylinders[1].knuckleRadius_m > 0) {
                const auto half = meters(.09f*bore,0,0);
                const float radius = (layout.cylinders[1].knuckleRadius_m+.12f*bore)*u;
                tube(rod,Vector3Subtract(big,half),Vector3Add(big,half),radius,radius,dark);
            }
            const Vector3 eye = meters(0.08f * bore, 0, 0), bigEnd = meters(0.14f * bore, 0, 0);
            if (layout.forkBank && !link) {
                // Both rods run at one crank station. The fork straddles the
                // blade's central eye rather than drawing two solid eyes through one another.
                const bool fork = c.bankAngle_rad * layout.forkBank > 0;
                const auto neck = Vector3Lerp(big, pin, .41f);
                const auto axial = [&](float k) { return Vector3Add(big, meters(k*bore,0,0)); };
                if (fork) {
                    for (float side : {-1.f,1.f}) {
                        tube(rod, axial(.075f*side), axial(.163f*side), .30f*bore*u, .30f*bore*u, steel);
                        tube(rod, axial(.12f*side), neck, .045f*bore*u, .057f*bore*u, steel);
                    }
                } else {
                    tube(rod, axial(-.07f), axial(.07f), .295f*bore*u, .295f*bore*u, brass);
                    tube(rod, big, neck, .064f*bore*u, .055f*bore*u, steel);
                }
                tube(rod, neck, pin, .078f*bore*u, .06f*bore*u, steel);
                tube(rod, Vector3Subtract(pin,eye), Vector3Add(pin,eye), .11f*bore*u, .11f*bore*u, steel);
                continue;
            }
            tube(rod, big, pin, 0.09f * bore * u, 0.06f * bore * u, steel);
            tube(rod, Vector3Subtract(pin, eye), Vector3Add(pin, eye), 0.11f * bore * u, 0.11f * bore * u, steel);
            tube(rod, Vector3Subtract(big, bigEnd), Vector3Add(big, bigEnd), (link?.10f:.26f)*bore*u, (link?.10f:.26f)*bore*u, steel);
        }
    }

    float camBaseRadius_m(const ShaftLayout<float>& camshaft) { return 1.5f * camshaft.radius_m; }

    void valveHead(Mesh& mesh, engine_components::Valve valve, Vector3 from, Vector3 to,
                   float radius, Vector4 material) {
        const float face = valve.motion == engine_components::Valve::Motion::poppet ? 0.92f * radius : radius;
        tube(mesh, from, to, face, radius, material);
    }

    void poppetSeat(Mesh& mesh, const CylinderLayout<float>& c, float x, float out, float head, float d) {
        constexpr int sides = 10;
        const auto axis = Vector3Normalize(Vector3Subtract(at(c, head + d, 0, x), at(c, head, 0, x)));
        const auto radial = Vector3Normalize(Vector3Perpendicular(axis));
        const auto tangent = Vector3CrossProduct(axis, radial);
        const auto ringPoint = [&](int i, float along, float radius) {
            const float a = tau * float(i) / sides;
            const auto spoke = Vector3Add(Vector3Scale(radial, std::cos(a)), Vector3Scale(tangent, std::sin(a)));
            return Vector3Add(at(c, along, out, x), Vector3Scale(spoke, radius * unitsPerMeter));
        };
        const float face = head + 0.04f * d;
        const float back = face + 0.08f * d;
        for (int i = 0; i < sides; ++i) {
            const auto inner = ringPoint(i, face, 0.505f * d);
            const auto nextInner = ringPoint(i + 1, face, 0.505f * d);
            quad(mesh, inner, nextInner, ringPoint(i + 1, face, 0.58f * d), ringPoint(i, face, 0.58f * d), brass);
            quad(mesh, inner, ringPoint(i, back, 0.425f * d), ringPoint(i + 1, back, 0.425f * d), nextInner, steel);
        }
    }

    /*
        The valve train: per overhead camshaft, a lobe over every valve on its bank, its profile the physics' lift
        curve (ValveLayout::lift_m) laid round the base circle at the camshaft's speed ratio and its nose turned to
        reach the follower at the valve's peak lift; per valve, the bucket tappet, the stem and the tulip head
        closing on the head face; and the timing gears from the crankshaft up to the camshafts.
    */
    void valvetrainParts(Mesh& solid, Parts& parts, const EngineLayout<float>& layout) {
        const float u = unitsPerMeter;
        constexpr float pi = 0.5f * tau;
        const Vector4 exhaustMetal{0.48f, 0.33f, 0.28f, 0};
        for (const auto& shaft : layout.shafts) {
            if (shaft.role != ShaftRole::camshaft) {
                continue;
            }
            const float base = camBaseRadius_m(shaft);
            auto& cam = parts.begin({Motion::crank, meters(0, shaft.from_m[1], shaft.from_m[2]), shaft.speedRatio});
            tube(cam, at(shaft.from_m), at(shaft.to_m), shaft.radius_m * u, shaft.radius_m * u, steel);
            std::vector<std::size_t> onBank;
            for (std::size_t v = 0; v < layout.valves.size(); ++v) {
                const auto& valve = layout.valves[v];
                if (camDrivesValve(layout, shaft, valve)) {
                    onBank.push_back(v);
                }
            }
            for (const std::size_t v : onBank) {
                const auto& valve = layout.valves[v];
                const auto& c = layout.cylinders[valve.cylinder];
                const float x = c.axialPosition_m + valveSpot(layout, v).first;
                const float ratio = valve.camToCrankRatio;
                const float nose = c.bankAngle_rad + pi + ratio * valve.peakCrankAngle_rad();
                const float span = ratio * valve.duration_rad;
                std::vector<Vector2> lobe;
                constexpr int samples = 96;
                for (int k = 0; k < samples; ++k) {
                    const float delta = tau * float(k) / samples - pi;
                    float radius = base;
                    if (std::abs(delta) < 0.5f * span) {
                        const float s = std::cos(pi * delta / span);
                        radius += valve.maxLift_m * s * s;
                    }
                    lobe.push_back(polar(nose + delta, radius));
                }
                const float width = 0.10f * c.bore_m;
                prismX(cam, x - 0.5f * width, x + 0.5f * width, shaft.from_m[1], shaft.from_m[2], lobe, brass);
            }
        }
        // Draw each valve once even when it is operated remotely by pushrods.
        for (std::size_t v = 0; v < layout.valves.size(); ++v) {
            const auto& valve = layout.valves[v];
            const auto& c = layout.cylinders[valve.cylinder];
            const auto [x, d] = valveSpot(layout, v);
            const float out = valveRowOffset(layout, v);
            const auto axis = c.axis();
            const float head = c.headDistance_m();
            const auto point = [&](float h) { return at(c, h, out, x); };
            const auto cam = std::ranges::find_if(layout.shafts, [&](const auto& shaft) {
                return camDrivesValve(layout, shaft, valve);
            });
            float tappetTop = head + 1.1f * d;
            if (cam != layout.shafts.end()) {
                tappetTop = cam->from_m[1] * axis[1] + cam->from_m[2] * axis[2] - camBaseRadius_m(*cam);
                const float across = cam->from_m[1] * c.outward()[1] + cam->from_m[2] * c.outward()[2];
                if (std::abs(across - out) > .10f * d) {
                    const float r = .085f * d * u;
                    tube(solid, at(c, tappetTop, across, x), point(tappetTop), r, r, steel);
                }
            }
            const float tappetBottom = tappetTop - 0.45f * d;
            const float tappet = std::min(0.34f * d, 0.06f * c.bore_m) * u;
            poppetSeat(solid, c, x, out, head, d);
            const float neck = head + 0.26f * d;
            if (tappetBottom > neck + 0.4f * d) {
                tube(solid, point(neck + 0.1f * d), point(neck + 0.4f * d),
                     0.13f * d * u, 0.13f * d * u, brass, false);
            }
            auto& part = parts.begin({Motion::valve, {}, 1, v});
            tube(part, point(tappetBottom), point(tappetTop), tappet, tappet, steel);
            const auto headMetal = valve.exhaust ? exhaustMetal : steel;
            const float bevel = head + 0.04f * d;
            const float shoulder = bevel + 0.08f * d;
            valveHead(part, ValveLayout<float>::hardware, point(head), point(bevel), 0.50f * d * u, headMetal);
            tube(part, point(bevel), point(shoulder), 0.50f * d * u, 0.42f * d * u, headMetal, false);
            tube(part, point(shoulder), point(neck), 0.42f * d * u, 0.07f * d * u, headMetal, false);
            if (tappetBottom > neck) {
                tube(part, point(neck), point(tappetBottom), 0.07f * d * u, 0.07f * d * u, steel, false);
            }
        }
        // Each gear turns at the crank gear's teeth over its own, so a whole valve cycle brings every gear back
        // to a tooth position.
        unsigned crankTeeth = 0;
        for (const auto& gear : layout.gears) {
            if (!crankTeeth && gear.speedRatio == 1) {
                crankTeeth = gear.teeth;
            }
        }
        for (const auto& gear : layout.gears) {
            const float ratio = crankTeeth ? std::copysign(float(crankTeeth) / float(gear.teeth), gear.speedRatio)
                                           : gear.speedRatio;
            const auto& c = gear.centre_m;
            auto& wheel = parts.begin({Motion::crank, at(c), ratio});
            prismX(wheel, c[0] - 0.5f * gear.width_m, c[0] + 0.5f * gear.width_m, c[1], c[2],
                   gearOutline(gear.radius_m, gear.teeth), brass);
            const float hub = 0.3f * gear.radius_m * u;
            const Vector3 half = meters(0.6f * gear.width_m, 0, 0);
            tube(wheel, Vector3Subtract(at(c), half), Vector3Add(at(c), half), hub, hub, dark);
            shaftKey(wheel, Vector3Add(at(c), half), hub, 0.2f * gear.width_m * u, 0, steel);
        }
    }

    /*
        Accessory drive, reduction gear and bearings: the toothed sun on the crankshaft, a fixed segmented ring,
        the planets rolling round on the carrier, which turns with the propeller.
    */
    void driveParts(Mesh& solid, Parts& parts, const EngineLayout<float>& layout) {
        const float u = unitsPerMeter;
        for (const auto& shaft : layout.shafts) {
            if (shaft.role == ShaftRole::accessory) {
                // The generator's drive, turning at its ratio to the crankshaft
                auto& mesh = parts.begin({Motion::crank, meters(0, shaft.from_m[1], shaft.from_m[2]), shaft.speedRatio});
                const float r = shaft.radius_m * u;
                tube(mesh, at(shaft.from_m), at(shaft.to_m), r, r, steel);
                shaftKey(mesh, lerpPoint(shaft.from_m, shaft.to_m, 0.25f), r,
                         0.2f * Vector3Distance(at(shaft.from_m), at(shaft.to_m)), 0, dark);
            }
        }
        for (const auto& bearing : layout.bearings) {
            const auto c = at(bearing.centre_m);
            const Vector3 half{0.5f * bearing.length_m * u, 0, 0};
            const float r = 1.18f * bearing.radius_m * u;
            tube(solid, Vector3Subtract(c, half), Vector3Add(c, half), r, r, brass);
        }
        if (const auto& gear = layout.reductionGear) {
            const float x0 = gear->x_m - 0.5f * gear->width_m, x1 = gear->x_m + 0.5f * gear->width_m;
            const float sun = gear->sunRadius_m, planet = gear->planetRadius_m(), ring = gear->ringRadius_m;
            if (gear->pinionTeeth) {
                const float height = gear->outputHeight_m();
                auto& pinion = parts.begin({Motion::crank});
                prismX(pinion, x0, x1, 0, 0, gearOutline(sun, gear->pinionTeeth), steel);
                auto& wheel = parts.begin({Motion::propellerShaft});
                auto teeth = gearOutline(ring, gear->drivenTeeth);
                // Face a gap, rather than a second tooth, towards the pinion at TDC.
                if (gear->drivenTeeth % 2 == 0)
                    for (auto& vertex : teeth) vertex = Vector2Rotate(vertex, tau / (2 * gear->drivenTeeth));
                prismX(wheel, x0, x1, 0, height, std::move(teeth), steel);
                for (int k = 0; k < 8; ++k) {
                    const auto p = polar(tau * k / 8, .63f * ring);
                    tube(wheel, meters(x1,p.x,height+p.y), meters(x1+.006f,p.x,height+p.y),
                         .009f*u, .009f*u, dark, true, 6);
                }
                return;
            }
            constexpr unsigned sunTeeth = 24;
            const auto planetTeeth = std::max(8u, unsigned(std::lround(float(sunTeeth) * planet / sun)));
            auto& sunGear = parts.begin({Motion::crank});
            prismX(sunGear, x0, x1, 0, 0, gearOutline(sun, sunTeeth), steel);
            shaftKey(sunGear, meters(x1, 0, 0), 0.5f * sun * u, 0.2f * gear->width_m * u, 0, dark);
            constexpr int segments = 24;
            for (int k = 0; k < segments; ++k) {
                const float a = tau * float(k) / segments;
                const auto d = radial(a);
                box(solid, meters(gear->x_m, d.y * (ring + 0.06f * ring), d.z * (ring + 0.06f * ring)),
                    meters(0.5f * gear->width_m, 0.14f * ring, 0.06f * ring), dark, bankTilt(a));
            }
            const float orbit = sun + planet;
            auto& carrier = parts.begin({Motion::propellerShaft});
            tube(carrier, meters(x1, 0, 0), meters(x1 + 0.2f * gear->width_m, 0, 0), (orbit + 0.4f * planet) * u,
                 (orbit + 0.4f * planet) * u, steel);
            for (unsigned k = 0; k < gear->planetCount; ++k) {
                const auto p = polar(tau * float(k) / float(gear->planetCount), orbit);
                const Vector3 centre = meters(gear->x_m, p.x, p.y);
                auto& wheel = parts.begin({Motion::planet, centre, sun / planet, k});
                prismX(wheel, gear->x_m - 0.48f * gear->width_m, gear->x_m + 0.48f * gear->width_m, p.x, p.y,
                       gearOutline(0.96f * planet, planetTeeth), brass);
                shaftKey(wheel, centre, 0.6f * planet * u, 1.02f * gear->width_m * u, 0, dark);
            }
        }
    }

    // The inertia starter: its flywheel and spokes turn as a part, glowing brass while meshed; the drive shaft
    // and the jaw on the crankshaft's end stand still.
    void starterParts(Mesh& solid, Parts& parts, const EngineSceneState<float>& state) {
        const auto& starter = state.layout->starter;
        if (!starter) {
            return;
        }
        const float u = unitsPerMeter;
        const bool meshed = state.starter && state.starter->meshed;
        const auto centre = at(starter->flywheelCentre_m);
        const Vector3 half{0.5f * starter->flywheelWidth_m * u, 0, 0};
        const float r = starter->flywheelRadius_m * u;
        auto& flywheel = parts.begin({Motion::starter, centre});
        tube(flywheel, Vector3Subtract(centre, half), Vector3Add(centre, half), r, r, meshed ? brass : steel);
        tube(flywheel, Vector3Subtract(centre, Vector3Scale(half, 1.4f)), Vector3Add(centre, Vector3Scale(half, 1.4f)),
             0.25f * r, 0.25f * r, dark);
        for (int spoke = 0; spoke < 3; ++spoke) {
            shaftKey(flywheel, Vector3Add(centre, Vector3Scale(half, 1.05f)), 0.6f * r, 0.15f * half.x,
                     tau * float(spoke) / 3, dark);
        }
        const auto jaw = at(starter->jaw_m);
        const Vector3 corner{jaw.x - 0.6f * half.x, centre.y, centre.z};
        const float shaft = std::max(0.08f * r, 0.004f * u);
        tube(solid, centre, corner, shaft, shaft, dark);
        if (Vector3Distance(corner, jaw) > shaft) {
            tube(solid, corner, Vector3Subtract(jaw, Vector3{0.6f * half.x, 0, 0}), shaft, shaft, dark);
        }
        const float engagement = state.starter ? std::clamp(state.starter->engagement, 0.0f, 1.0f) : 0.0f;
        const Vector4 claw = meshed ? Vector4{1.0f, 0.62f, 0.18f, 0.4f + 0.6f * engagement} : steel;
        const float gap = meshed ? 0.0f : 0.5f * half.x;
        tube(solid, Vector3Subtract(jaw, Vector3{1.2f * half.x + gap, 0, 0}), Vector3Subtract(jaw, Vector3{gap, 0, 0}),
             2.5f * shaft, 2.5f * shaft, claw);
    }

    /*
        The supercharger's impellers: each a backing disc with its radial vanes and the eye's inducer hub,
        turning on the common shaft; the clutch's drive shaft to the wheelcase stands still. The vanes glow
        warm while the clutch slips.
    */
    void superchargerParts(Mesh& solid, Parts& parts, const EngineSceneState<float>& state) {
        const auto& blower = state.layout->supercharger;
        if (!blower) {
            return;
        }
        const float u = unitsPerMeter;
        const bool slipping = state.supercharger && state.supercharger->slipping;
        const Vector4 vane = slipping ? Vector4{0.95f, 0.62f, 0.30f, 0} : steel;
        const auto& c0 = blower->impellerCentre_m[0];
        const auto& c1 = blower->impellerCentre_m[blower->stageCount-1];
        const float half = 0.5f * blower->impellerWidth_m;
        auto& impellers = parts.begin({Motion::supercharger, at(c0)});
        // The shaft through both, from the first eye to the drive gear.
        tube(impellers, meters(c0[0] - half - 0.01f, c0[1], c0[2]), meters(c1[0] + half + 0.06f, c1[1], c1[2]),
             0.018f * u, 0.018f * u, dark);
        for (std::size_t stage = 0; stage < blower->stageCount; ++stage) {
            const auto& c = blower->impellerCentre_m[stage];
            const float r = blower->impellerRadius_m[stage];
            // The vanes rise from the backing disc on the delivery (front) side toward the eye at the back.
            tube(impellers, meters(c[0] + 0.7f * half, c[1], c[2]), meters(c[0] + half, c[1], c[2]), r * u, 0.96f * r * u,
                 steel);
            tube(impellers, meters(c[0] - half, c[1], c[2]), meters(c[0] + 0.7f * half, c[1], c[2]), 0.30f * r * u,
                 0.38f * r * u, brass);
            for (unsigned k = 0; k < blower->bladeCount; ++k) {
                const float a = tau * float(k) / float(blower->bladeCount);
                const auto d = radial(a);
                box(impellers, Vector3Add(meters(c[0] + 0.05f * half, c[1], c[2]), Vector3Scale(d, 0.62f * r * u)),
                    {0.65f * half * u, 0.012f * r * u, 0.36f * r * u}, vane, bankTilt(a));
            }
        }
        // The two-speed drive's gear on the shaft's front end.
        tube(impellers, meters(c1[0] + half + 0.03f, c1[1], c1[2]), meters(c1[0] + half + 0.05f, c1[1], c1[2]),
             0.045f * u, 0.045f * u, brass);
    }

    /*
        The cylinders' still parts: each liner see-through, the gas in it coloured by what it holds and lit while
        it burns, up from the piston crown where the physics has it, and the spark plug firing.
    */
    void cylinderParts(Mesh& solid, Mesh& glass, const EngineSceneState<float>& state, float time) {
        const auto& cylinders = state.layout->cylinders;
        const bool diesel = std::ranges::any_of(state.layout->vessels, [](const auto& vessel) {
            return vessel.role == VesselRole::injectionPump;
        });
        for (std::size_t i = 0; i < cylinders.size(); ++i) {
            const auto& c = cylinders[i];
            const float bore = c.bore_m;
            const float head = c.headDistance_m();
            const float pinDistance = c.pistonPinDistance_m(state.crankCycleAngle_rad);
            const float crown = pinDistance + c.crownHeight_m();
            const auto& gas = i < state.cylinderGas.size() ? state.cylinderGas[i] : EngineSceneState<float>::Gas{};
            const Vector4 plugTip = gas.burning ? flame(time, float(i)) : Vector4{0.92f, 0.92f, 0.88f, 0};
            bool wired = false;
            for (const auto& lead : state.layout->ignitionLeads) {
                if (lead.cylinderNumber != c.number || lead.path_m.empty()) continue;
                wired = true;
                const auto& terminal = lead.path_m.back();
                const auto out = c.outward();
                const float side = terminal[1]*out[1] + terminal[2]*out[2] < 0 ? -1.f : 1.f;
                tube(solid, at(c,head-.004f,side*.31f*bore), at(terminal), .005f*unitsPerMeter,
                     .008f*unitsPerMeter, plugTip);
            }
            if (diesel) {
                const auto nozzle = at(c, head - .001f);
                const auto unionEnd = at(c, head + .039f, -.038f);
                tube(solid, nozzle, unionEnd, .003f*unitsPerMeter, .009f*unitsPerMeter, steel);
            } else if (!wired)
                tube(solid, at(c, head - 0.004f, 0.18f * bore), at(c, head + 0.05f, 0.18f * bore),
                     0.05f * bore * unitsPerMeter, 0.05f * bore * unitsPerMeter, plugTip);
            const float gasRadius = 0.48f * bore * unitsPerMeter;
            tube(glass, at(c, crown), at(c, head), gasRadius, gasRadius, xrayGas(gas));
            if (gas.burning) {
                const auto f = flame(time, float(i) + 0.5f);
                tube(solid, at(c, crown + 0.15f * (head - crown)), at(c, head - 0.1f * (head - crown)),
                     0.62f * gasRadius * (0.8f + 0.2f * f.y), 0.3f * gasRadius, f);
            }
            const float linerRadius = (0.5f * bore + 0.003f) * unitsPerMeter;
            const float linerBottom = c.rodLength_m - c.crankRadius_m() + c.crownHeight_m() - c.skirtLength_m();
            tube(glass, at(c, linerBottom), at(c, head), linerRadius, linerRadius,
                 {0.70f, 0.78f, 0.80f, xrayWallOpacity}, false);
        }
    }

    // Gas pipes for the X-ray view, as glass with their contents in them: air, fuel charge, exhaust smoke, and
    // flame while it burns.
    void gasPipeParts(Mesh& solid, Mesh& glass, const EngineSceneState<float>& state, float time,
                      const std::vector<PipeRoute<float>>& pipes) {
        for (std::size_t i = 0; i < pipes.size(); ++i) {
            const auto& route = pipes[i];
            if (!isGasPipe(route.role)) {
                continue;
            }
            const auto& gas = i < state.pipeGas.size() ? state.pipeGas[i] : EngineSceneState<float>::Gas{};
            routeTube(glass, route, 0.8f, xrayGas(gas));
            if (gas.burning) {
                routeTube(solid, route, 0.4f + 0.1f * flame(time, float(i)).y, flame(time, float(i)));
            }
            routeTube(glass, route, 1.0f, xrayPipeWall(route, gas.wallTemperature_K));
        }
    }

    /*
        The oil and cooling systems, always drawn. In X-ray mode they are a diagnostic picture: pipes coloured by
        temperature with slugs moving along with the flow. Otherwise they look like the hardware: black rubber
        hoses with steel clamps at their ends, steel oil lines, a painted tank, a finned aluminium oil cooler and a
        radiator core between brass header tanks. What runs inside the shell shows only through the X-ray view;
        the tanks, coolers and radiators hang outside it in the air stream.
    */
    void pumpHardware(Mesh& mesh, engine_components::Pump pump, Vector3 centre, Vector3 half,
                      Vector4 fluid, float rotation, bool running) {
        const float r = std::min(half.y, half.z);
        const Vector3 axial{half.x, 0, 0};
        const auto atX = [&](float x) { return Vector3Add(centre, Vector3Scale(axial, x)); };
        tube(mesh, atX(-1), atX(1), r, r, fluid);
        tube(mesh, atX(0.42f), atX(0.82f), 1.13f * r, 1.13f * r, steel);
        for (const float side : {-1.0f, 1.0f}) {
            tube(mesh, Vector3Add(atX(0.62f), {0, side * r, 0}),
                 Vector3Add(atX(0.62f), {0, side * 1.48f * r, 0}), 0.31f * r, 0.31f * r, brass);
        }
        if (pump.drive == engine_components::Pump::Drive::shaft) {
            shaftKey(mesh, atX(-1.08f), 0.6f * r, 0.12f * half.x, rotation, steel);
        } else {
            box(mesh, Vector3Add(atX(-0.4f), {0, 0, r}), {0.22f * half.x, 0.22f * r, 0.17f * r},
                running ? Vector4{0.35f, 1.0f, 0.35f, 0.9f} : Vector4{0.2f, 0.25f, 0.2f, 0});
        }
    }

    void governorParts(Mesh& mesh, const EngineSceneState<float>& state, const std::array<double, 2>& travel,
                       bool xray, const Groups& groups) {
        if (!state.layout || !state.layout->governor || !state.governor) return;
        const auto& g = *state.layout->governor;
        const float r = g.radius_m * test_stand::unitsPerMeter;
        const auto c = at(g.centre_m);
        const auto level = [&](float h) { return Vector3Add(c, {0, 0, h*r}); };
        if (groups[Group::drive]) {
            tube(mesh, at(g.drive_m), c, .29f*r, .34f*r, steel);
            tube(mesh, level(-1.25f), level(.12f), .78f*r, .9f*r, casting);
            tube(mesh, level(-.94f), level(-.74f), r, r, brass);
            tube(mesh, level(.12f), level(.27f), r, r, steel);
            if (xray) {
                // Spinning flyweights open out against the speeder spring.
                tube(mesh, level(.27f), level(1.48f), .11f*r, .11f*r, steel);
                const float spread = .3f + .46f * std::clamp(std::abs(state.propellerSpeed_rad_s)/180, 0.f, 1.f);
                for (float sign : {-1.f, 1.f}) {
                    const float angle = state.propellerAngle_rad;
                    const auto weight = Vector3Add(level(.85f), {sign*r*spread*std::cos(angle),
                                                                  sign*r*spread*std::sin(angle), 0});
                    tube(mesh, level(.35f), weight, .07f*r, .07f*r, steel);
                    tube(mesh, weight, level(1.35f), .07f*r, .07f*r, steel);
                    tube(mesh, Vector3Subtract(weight, {0,0,.2f*r}), Vector3Add(weight, {0,0,.2f*r}),
                         .19f*r, .19f*r, brass);
                }
            } else {
                tube(mesh, level(.27f), level(1.23f), .83f*r, .7f*r, casting);
                tube(mesh, level(1.23f), level(1.43f), .72f*r, .48f*r, steel);
            }
            tube(mesh, level(1.43f), level(1.65f), .32f*r, .32f*r, brass, true, 6);
        }
        const auto line = [&](int index, LayoutPoint<float> start, LayoutPoint<float> elbow, LayoutPoint<float> end) {
            const PipeRoute<float> route{PipeRole::oil, {}, {start, elbow, end}, .24f*g.radius_m};
            routeTube(mesh, route, 1, xray ? oilColor(state.lubrication, .75f) : steel);
            if (!xray) return;
            const auto rings = roundedPipe(route);
            if (!rings.empty()) flowDashesAtDistance(mesh, rings, travel[index], oilColor(state.lubrication, 1.6f),
                                                     .032f, 0, rings.back().station_m);
        };
        const auto& p = g.centre_m;
        if (g.oilPort && groups[Group::oil])
            line(0, g.oilFeed_m, {p[0], p[1], g.oilFeed_m[2]}, p);
        if (groups[Group::drive])
            line(1, p, {p[0], 0, g.hub_m[2]}, g.hub_m);
    }

    void serviceParts(Mesh& solid, Mesh& glass, const EngineSceneState<float>& state,
                      const std::vector<std::vector<double>>& dashDistance_m,
                      const std::vector<double>& radiatorDistance_m, double chargeTravel_m,
                      bool xray, const Groups& groups, const std::vector<PipeRoute<float>>& pipes) {
        if (!state.layout) {
            return;
        }
        const auto& layout = *state.layout;
        constexpr Vector4 rubber{0.05f, 0.05f, 0.055f, 0};
        constexpr Vector4 oilLine{0.52f, 0.55f, 0.56f, 0};
        constexpr Vector4 aluminium{0.66f, 0.68f, 0.70f, 0};
        constexpr Vector4 tankPaint{0.16f, 0.20f, 0.17f, 0};
        constexpr Vector4 core{0.11f, 0.12f, 0.12f, 0};
        const auto liquidMaterial = [&](const PipeRoute<float>& route, bool oil) {
            if (route.exterior && !xray) {
                return exteriorPipeMaterial(route.role, 0);
            }
            if (xray) {
                return oil ? oilColor(state.lubrication, 0.75f) : coolantColor(state.coolant, 0.75f);
            }
            return oil ? oilLine : rubber;
        };
        // Hose clamps a little in from both ends of a route.
        const auto clamps = [&](const PipeRoute<float>& route) {
            const auto band = [&](const LayoutPoint<float>& end, const LayoutPoint<float>& toward, float diameter) {
                const float length = std::hypot(toward[0] - end[0], toward[1] - end[1], toward[2] - end[2]);
                if (length <= 0) {
                    return;
                }
                const float t0 = std::min(0.4f, 0.6f * diameter / length), t1 = std::min(0.5f, 1.0f * diameter / length);
                const float r = 0.5f * 1.18f * diameter * unitsPerMeter;
                tube(solid, lerpPoint(end, toward, t0), lerpPoint(end, toward, t1), r, r, steel);
            };
            const auto& path = route.path_m;
            band(path.front(), path[1], route.diameterAt_m(0));
            band(path.back(), path[path.size() - 2], route.diameterAt_m(path.size() - 1));
        };
        for (std::size_t i = 0; i < layout.pipes.size(); ++i) {
            const auto& route = pipes[i];
            if (isGasPipe(route.role) || route.role == PipeRole::fuelSupply) {
                continue;
            }
            const bool oil = isOilPipe(route.role);
            if (!groups[oil ? Group::oil : Group::coolant]) {
                continue;
            }
            if (xray) {
                routeTube(solid, route, 1, liquidMaterial(route, oil));
                const auto rings = roundedPipe(route);
                const auto color = oil ? oilColor(state.lubrication, 1.35f) : coolantColor(state.coolant, 1.35f);
                if (i < state.liquidSpans.size() && i < dashDistance_m.size() && !dashDistance_m[i].empty()) {
                    for (std::size_t j = 0; j < std::min(state.liquidSpans[i].size(), dashDistance_m[i].size()); ++j) {
                        const auto& span = state.liquidSpans[i][j];
                        flowDashesAtDistance(solid, rings, dashDistance_m[i][j], color, 0.045f, span.from_m, span.to_m);
                    }
                } else if (!rings.empty()) {
                    flowDashesAtDistance(solid, rings, 0, color, 0.045f, 0, rings.back().station_m);
                }
            } else if (!route.exterior) {
                routeTube(solid, route, 1, liquidMaterial(route, oil));
                if (!oil) {
                    clamps(route);
                }
            }
        }
        if (groups[Group::coolant] && layout.supercharger && layout.supercharger->coolingLoop &&
            state.chargeCoolant) {
            const auto& loop = *layout.supercharger->coolingLoop;
            routeTube(solid, loop, 1, xray ? coolantColor(state.chargeCoolant, .75f) : steel);
            const auto rings = roundedPipe(loop);
            if (xray && !rings.empty() && state.chargeCoolant->flow_m3_s > 0)
                flowDashesAtDistance(solid, rings, chargeTravel_m, coolantColor(state.chargeCoolant, 1.4f),
                                     .045f, 0, rings.back().station_m);
        }
        if (xray && groups[Group::oil] && state.oilGallery) {
            auto material = oilColor(state.lubrication, 1.65f);
            material.w = 0.23f;
            for (const auto& passage : *state.oilGallery) {
                routeTube(glass, passage, 1, material, false);
            }
        }
        if (state.pipeFittings) {
            // A slight surface offset keeps the uncapped fittings from sharing faces with their parent pipes.
            constexpr float fittingScale = 1.015f;
            for (const auto& entry : *state.pipeFittings) {
                const auto& fitting = entry.route;
                const auto& parent = entry.layoutPipe ? layout.pipes[*entry.layoutPipe] : fitting;
                const bool gas = isGasPipe(fitting.role), fuel = fitting.role == PipeRole::fuelSupply;
                const bool oil = !gas && !fuel && !isCoolantPipe(fitting.role);
                const auto group = gas ? Group::gas : fuel ? Group::fuel : oil ? Group::oil : Group::coolant;
                if (groups[group] && (xray || fitting.exterior
                    || !shellContains(layout.shell, fitting.path_m.front())
                    || !shellContains(layout.shell, fitting.path_m.back()))) {
                    if (gas) {
                        const auto sample = entry.layoutPipe && *entry.layoutPipe < state.pipeGas.size()
                            ? state.pipeGas[*entry.layoutPipe] : EngineSceneState<float>::Gas{};
                        if (xray) {
                            routeTube(glass, fitting, .8f, xrayGas(sample), false);
                            routeTube(glass, fitting, fittingScale, xrayPipeWall(parent, sample.wallTemperature_K), false);
                        } else {
                            routeTube(solid, fitting, fittingScale, exteriorPipeMaterial(parent.role, sample.wallTemperature_K), false);
                        }
                    } else {
                        routeTube(solid, fitting, fittingScale,
                                  fuel ? (xray ? fuelGreen : steel) : liquidMaterial(parent, oil), false);
                        if (xray && entry.liquidFlow) {
                            const auto& flow = *entry.liquidFlow;
                            const auto& spans = state.liquidSpans[flow.pipe];
                            const float middle = std::midpoint(flow.start_m, flow.junction_m);
                            const auto span = std::ranges::find_if(spans, [&](const auto& s) {
                                return s.from_m <= middle && middle <= s.to_m;
                            });
                            const auto rings = roundedPipe(fitting);
                            if (!rings.empty() && span != spans.end() && flow.pipe < dashDistance_m.size()) {
                                const auto j = std::size_t(span - spans.begin());
                                if (j < dashDistance_m[flow.pipe].size()) {
                                    const double distance = dashDistance_m[flow.pipe][j] - flow.start_m;
                                    const auto bendEnd = std::find_if(rings.rbegin(), rings.rend(), [](const PipeRing& ring) {
                                        return Vector3LengthSqr(ring.inward) > 0;
                                    });
                                    const float end = bendEnd != rings.rend() ? bendEnd->station_m : rings.back().station_m;
                                    flowDashesAtDistance(solid, rings, flow.start_m < flow.junction_m ? distance : -distance,
                                        oil ? oilColor(state.lubrication, 1.35f) : coolantColor(state.coolant, 1.35f),
                                        0.045f, 0, end);
                                }
                            }
                        }
                    }
                }
            }
        }
        if (xray && groups[Group::coolant] && state.coolant && state.radiatorValves) {
            for (const auto& valve : *state.radiatorValves) {
                const auto up = at(valve.upstream_m), inlet = at(valve.inlet_m);
                const auto centre = Vector3Lerp(up, inlet, 0.35f);
                const auto axis = Vector3Normalize(Vector3Subtract(inlet, up));
                const auto stem = Vector3Normalize(Vector3Perpendicular(axis));
                const auto blade = Vector3RotateByAxisAngle(axis, stem, 0.5f * std::numbers::pi_v<float>
                                                                          * state.coolant->radiatorOpening);
                const float r = valve.diameter_m * unitsPerMeter * 0.5f;
                tube(solid, Vector3Subtract(centre, Vector3Scale(stem, 0.8f * r)),
                     Vector3Add(centre, Vector3Scale(stem, 1.65f * r)), 0.17f * r, 0.17f * r, steel);
                const auto disc = Vector3Add(centre, Vector3Scale(stem, 1.48f * r));
                valveHead(solid, EngineSceneState<float>::RadiatorValve::hardware,
                          Vector3Subtract(disc, Vector3Scale(blade, 0.14f * r)),
                          Vector3Add(disc, Vector3Scale(blade, 0.14f * r)), 0.75f * r, brass);
            }
        }
        for (std::size_t i = 0; i < layout.vessels.size(); ++i) {
            const auto& vessel = layout.vessels[i];
            if (vessel.role == VesselRole::injectionPump) {
                if (groups[Group::fuel]) castBox(solid, at(vessel.centre_m), at(vessel.halfSize_m), steel);
                continue;
            }
            if (vessel.role == VesselRole::carburettor) {
                continue;
            }
            const bool oil = vessel.role == VesselRole::oilTank || vessel.role == VesselRole::oilPump
                             || vessel.role == VesselRole::oilCooler;
            if (!groups[vessel.role == VesselRole::fuelPump ? Group::fuel : oil ? Group::oil : Group::coolant]) {
                continue;
            }
            const auto c = at(vessel.centre_m);
            const auto half = at(vessel.halfSize_m);
            const auto hardware = hardwareOf(vessel.role);
            if (const auto* pump = std::get_if<engine_components::Pump>(&hardware); pump) {
                const auto material = pump->fluid == engine_components::Pump::Fluid::fuel ? fuelGreen
                    : oil ? oilColor(state.lubrication, 1.0f) : coolantColor(state.coolant, 1.0f);
                pumpHardware(solid, *pump, c, half, xray ? material : dark,
                             -state.crankshaftAngle_rad * (oil ? 1.0f : 1.5f), false);
                continue;
            }
            switch (vessel.role) {
            case VesselRole::oilTank:
                if (xray) {
                    const float fill = state.lubrication ? float(state.lubrication->inventory.level()) : 1.f;
                    if (fill > 0) box(solid, Vector3Add(c, {0,0,(fill-1)*half.z}),
                                      {half.x,half.y,half.z*fill}, oilColor(state.lubrication,0.85f));
                } else {
                    castBox(solid,c,half,tankPaint);
                    for (float end : {-.65f,.65f})
                        box(solid,Vector3Add(c,{end*half.x,0,0}),{.05f*half.x,half.y*1.03f,half.z*1.03f},steel);
                    const auto neck = Vector3Add(c,{0,0,half.z});
                    const float cap = .3f*std::min(half.x,half.y);
                    tube(solid,neck,Vector3Add(neck,{0,0,cap*.45f}),cap,cap,brass);
                }
                break;
            case VesselRole::oilCooler:
                box(solid, c, half, xray ? oilColor(state.lubrication, 1.0f) : aluminium);
                for (int fin = -3; fin <= 3; ++fin) {
                    box(solid, Vector3Add(c, {0, half.y * float(fin) / 3.5f, 0}), {1.1f * half.x, 0.03f * half.y, 1.05f * half.z},
                        dark);
                }
                break;
            case VesselRole::radiator:
                if (xray) {
                    box(solid, c, half, coolantColor(state.coolant, 1.0f));
                    for (int fin = -5; fin <= 5; ++fin) {
                        box(solid, Vector3Add(c, {0, half.y * float(fin) / 5.5f, 0}),
                            {1.1f * half.x, 0.02f * half.y, 1.03f * half.z}, dark);
                    }
                    if (i < radiatorDistance_m.size()) {
                        const auto color = coolantColor(state.coolant, 1.5f);
                        const float height_m = 1.8f * vessel.halfSize_m[2];
                        const float spacing_m = height_m / 5;
                        for (const float y : {-0.82f, -0.27f, 0.27f, 0.82f}) {
                            const double turns = radiatorDistance_m[i] / spacing_m;
                            const float phase_m = float(turns - std::floor(turns)) * spacing_m;
                            for (float start_m = phase_m - spacing_m; start_m < height_m; start_m += spacing_m) {
                                const float lo = std::max(0.0f, start_m);
                                const float hi = std::min(height_m, start_m + 0.45f * spacing_m);
                                if (hi <= lo) {
                                    continue;
                                }
                                const float top = c.z + 0.9f * half.z;
                                box(solid, {c.x + 1.12f * half.x, c.y + y * half.y,
                                            top - 0.5f * (lo + hi) * unitsPerMeter},
                                    {0.04f * half.x, 0.045f * half.y, 0.5f * (hi - lo) * unitsPerMeter}, color);
                            }
                        }
                    }
                } else {
                    // The core's tubes and fins as a fine grille, between brass tanks and side frames.
                    const float tank = 0.09f * half.z;
                    box(solid, c, {0.92f * half.x, half.y - tank, half.z - 2 * tank}, core);
                    const int tubes = std::clamp(int(half.y / (0.012f * unitsPerMeter)), 8, 48);
                    for (int k = 0; k <= tubes; ++k) {
                        const float y = -half.y + tank + (2 * half.y - 2 * tank) * float(k) / float(tubes);
                        box(solid, Vector3Add(c, {0, y, 0}), {half.x, 0.12f * (half.y - tank) / float(tubes), half.z - 2 * tank},
                            {0.20f, 0.21f, 0.20f, 0});
                    }
                    for (const float s : {-1.0f, 1.0f}) {
                        // The tanks end inside the side frames, which stand proud of them on every face, so no
                        // brass and frame faces share a plane.
                        box(solid, Vector3Add(c, {0, 0, s * (half.z - tank)}), {half.x, half.y - tank, tank}, brass);
                        box(solid, Vector3Add(c, {0, s * (half.y - 0.5f * tank), 0}),
                            {1.02f * half.x, 0.5f * tank, half.z + 0.15f * tank}, dark);
                    }
                    // Filler neck and cap on the top tank.
                    tube(solid, Vector3Add(c, {0, 0.6f * half.y, half.z}), Vector3Add(c, {0, 0.6f * half.y, half.z + 1.2f * tank}),
                         0.8f * tank, 0.8f * tank, brass);
                    tube(solid, Vector3Add(c, {0, 0.6f * half.y, half.z + 1.2f * tank}),
                         Vector3Add(c, {0, 0.6f * half.y, half.z + 1.6f * tank}), 1.2f * tank, 1.0f * tank, steel);
                }
                break;
            default: break;
            }
        }
    }

    /*
        The electrical system, always drawn: battery, ground power socket, generator, bus junction box, starter
        motor and instrument sender where the layout puts them, wired by cables along their routes. Normally the
        cables are black insulation; in X-ray mode all wires share a neutral finish and bands follow signed current.
    */
    void sphere(Mesh& mesh, Vector3 centre, float radius, Vector4 material, int slices = 18, int stacks = 10);

    constexpr float groundCableCrossSection_m2 = 16e-6f;
    constexpr float wireFlowThreshold_A = 0.05f;

    float wireDensity(float current, float crossSection_m2) {
        return std::abs(current) / std::max(crossSection_m2 * 1e6f, 1e-3f);
    }

    float wireFlowSpeed(float current, float crossSection_m2) {
        return std::abs(current) > wireFlowThreshold_A
            ? std::copysign(0.05f + std::min(0.5f, 0.05f * wireDensity(current, crossSection_m2)), current) : 0;
    }

    constexpr Vector4 wireMaterial{xray_colors::wire[0], xray_colors::wire[1], xray_colors::wire[2], 0};

    void wireBands(Mesh& mesh, const std::vector<Vector3>& points, float radius, Vector4 material, double distance_m) {
        constexpr float spacing = 0.06f * unitsPerMeter, dash = 0.015f * unitsPerMeter;
        const Vector4 bright{std::min(1.0f, material.x + 0.3f), std::min(1.0f, material.y + 0.3f),
                             std::min(1.0f, material.z + 0.3f), 1.0f};
        double band = std::fmod(distance_m * unitsPerMeter, spacing);
        if (band > 0) band -= spacing;
        double start = 0;
        for (std::size_t i = 1; i < points.size(); ++i) {
            const float run = Vector3Distance(points[i - 1], points[i]);
            if (run <= 0) continue;
            const double end = start + run;
            while (band < end) {
                const double lo = std::max(start, band), hi = std::min(end, band + dash);
                if (hi > lo) {
                    tube(mesh, Vector3Lerp(points[i - 1], points[i], float((lo - start) / run)),
                         Vector3Lerp(points[i - 1], points[i], float((hi - start) / run)), 1.3f * radius, 1.3f * radius,
                         bright, false);
                }
                if (band + dash > end) break;
                band += spacing;
            }
            start = end;
        }
    }

    void electricParts(Mesh& solid, const EngineSceneState<float>& state, const std::vector<double>& wireDistances_m,
                       bool xray) {
        if (!state.layout || state.layout->electricDevices.empty()) {
            return;
        }
        const auto& layout = *state.layout;
        const auto* electrics = state.electrics ? &*state.electrics : nullptr;
        const float u = unitsPerMeter;
        const auto energised = [&](std::size_t device) {
            return electrics && device < electrics->deviceEnergised.size() && electrics->deviceEnergised[device];
        };
        constexpr Vector4 insulation{0.04f, 0.04f, 0.045f, 0};
        constexpr Vector4 batteryCase{0.10f, 0.09f, 0.08f, 0};
        constexpr Vector4 enamel{0.12f, 0.17f, 0.13f, 0};
        constexpr Vector4 copper{0.80f, 0.42f, 0.22f, 0};
        constexpr Vector4 red{0.70f, 0.10f, 0.08f, 0};
        float generatorRatio = 1.5f;
        for (const auto& shaft : layout.shafts) {
            if (shaft.role == ShaftRole::accessory) {
                generatorRatio = shaft.speedRatio;
            }
        }

        for (std::size_t d = 0; d < layout.electricDevices.size(); ++d) {
            const auto& device = layout.electricDevices[d];
            const auto c = at(device.centre_m);
            const auto half = at(device.halfSize_m);
            const bool live = energised(d);
            const auto hardware = hardwareOf(device.role);
            if (xray && std::holds_alternative<engine_components::Switch>(hardware)) {
                const auto contact = electrics ? electrics->groundPower : engine_components::Switch{};
                const float r = 0.24f * std::min({half.x, half.y, half.z});
                const auto left = Vector3Add(c, {-0.65f * half.x, 0, 0.3f * half.z});
                const auto right = Vector3Add(c, {0.65f * half.x, 0, 0.3f * half.z});
                box(solid, c, {half.x, half.y, 0.22f * half.z}, dark);
                sphere(solid, left, r, brass);
                sphere(solid, right, r, brass);
                tube(solid, left, Vector3Add(right, {0, 0, 0.65f * half.z * contact.contactLift()}), r * 0.65f,
                     r * 0.65f, steel);
                continue;
            }
            if (const auto* pump = std::get_if<engine_components::Pump>(&hardware); pump) {
                using Fluid = engine_components::Pump::Fluid;
                const auto material = pump->fluid == Fluid::fuel ? fuelGreen
                    : pump->fluid == Fluid::oil ? oilColor(state.lubrication, 1.0f) : coolantColor(state.coolant, 1.0f);
                const float speed = electrics && d < electrics->deviceMotorSpeed.size() ? electrics->deviceMotorSpeed[d] : 0.0f;
                pumpHardware(solid, *pump, c, half, xray ? material : enamel, 0, speed > 0.2f);
                continue;
            }
            switch (device.role) {
            case ElectricDeviceRole::battery: {
                box(solid, c, half, batteryCase);
                box(solid, Vector3Add(c, {0, 0, 0.92f * half.z}), {1.03f * half.x, 1.03f * half.y, 0.1f * half.z}, dark);
                // Filler caps in a row and the two terminal posts on the lid
                constexpr int caps = 6;
                for (int k = 0; k < caps; ++k) {
                    const float x = -0.6f * half.x + 1.2f * half.x * float(k) / float(caps - 1);
                    tube(solid, Vector3Add(c, {x, 0, half.z}), Vector3Add(c, {x, 0, 1.12f * half.z}), 0.08f * half.y,
                         0.08f * half.y, dark);
                }
                for (const float s : {-1.0f, 1.0f}) {
                    const Vector3 post = Vector3Add(c, {s * 0.8f * half.x, 0.55f * half.y, half.z});
                    tube(solid, post, Vector3Add(post, {0, 0, 0.25f * half.z}), 0.1f * half.y, 0.09f * half.y,
                         s > 0 ? red : steel);
                }
                break;
            }
            case ElectricDeviceRole::groundPower: {
                box(solid, c, half, dark);
                const int axis = half.x <= half.y && half.x <= half.z ? 0 : half.y <= half.z ? 1 : 2;
                Vector3 out{};
                const float centre[3]{c.x, c.y, c.z};
                const float outSign = centre[axis] < 0 ? -1.0f : 1.0f;
                (axis == 0 ? out.x : axis == 1 ? out.y : out.z) = outSign;
                const float thin = axis == 0 ? half.x : axis == 1 ? half.y : half.z;
                const float face = axis == 0 ? std::min(half.y, half.z) : axis == 1 ? std::min(half.x, half.z)
                                                                                    : std::min(half.x, half.y);
                const float collar = 0.6f * face;
                const Vector3 rim = Vector3Add(c, Vector3Scale(out, thin));
                tube(solid, rim, Vector3Add(rim, Vector3Scale(out, 0.8f * collar)), collar, collar, steel);
                break;
            }
            case ElectricDeviceRole::generator:
            case ElectricDeviceRole::starterMotor: {
                // A drum along x with cooling bands, its end bell and a terminal box; the generator's fan turns.
                const float r = std::max(half.y, half.z);
                const Vector3 axis{half.x, 0, 0};
                tube(solid, Vector3Subtract(c, axis), Vector3Add(c, axis), r, r, enamel);
                for (const float t : {-0.55f, 0.0f, 0.55f}) {
                    const Vector3 band = Vector3Add(c, Vector3Scale(axis, t));
                    tube(solid, Vector3Subtract(band, {0.04f * half.x, 0, 0}), Vector3Add(band, {0.04f * half.x, 0, 0}),
                         1.04f * r, 1.04f * r, dark);
                }
                tube(solid, Vector3Subtract(c, axis), Vector3Subtract(c, Vector3Scale(axis, 1.15f)), 0.85f * r,
                     0.55f * r, steel);
                box(solid, Vector3Add(c, {0.2f * half.x, 0, r}), {0.25f * half.x, 0.3f * r, 0.18f * r}, dark);
                if (std::holds_alternative<engine_components::Generator>(hardware)) {
                    const float angle = -state.crankshaftAngle_rad * generatorRatio;
                    for (int blade = 0; blade < 4; ++blade) {
                        shaftKey(solid, Vector3Subtract(c, Vector3Scale(axis, 1.12f)), 0.45f * r, 0.08f * half.x,
                                 angle + tau * float(blade) / 4, steel);
                    }
                    const bool online = electrics && electrics->generatorOnline;
                    // The cut-out's tell-tale on the terminal box
                    box(solid, Vector3Add(c, {0.2f * half.x, 0, 1.2f * r}), {0.06f * half.x, 0.06f * r, 0.03f * r},
                        online ? Vector4{0.35f, 1.0f, 0.35f, 0.9f} : Vector4{0.2f, 0.25f, 0.2f, 0});
                }
                break;
            }
            case ElectricDeviceRole::bus: {
                // Junction box: a steel case and lid with copper studs
                box(solid, c, half, steel);
                box(solid, Vector3Add(c, {0, 0, half.z}), {1.05f * half.x, 1.05f * half.y, 0.12f * half.z}, dark);
                for (const float s : {-0.6f, 0.0f, 0.6f}) {
                    tube(solid, Vector3Add(c, {s * half.x, 0, 1.1f * half.z}), Vector3Add(c, {s * half.x, 0, 1.4f * half.z}),
                         0.12f * half.y, 0.12f * half.y, copper);
                }
                break;
            }
            case ElectricDeviceRole::instruments: {
                // The instrument sender box with its pilot lamp lit while it has power
                box(solid, c, half, dark);
                const float lamp = 0.3f * std::min(half.x, half.y);
                tube(solid, Vector3Add(c, {0, 0, half.z}), Vector3Add(c, {0, 0, half.z + lamp}), lamp, 0.8f * lamp,
                     live ? Vector4{1.0f, 0.72f, 0.25f, 0.9f} : Vector4{0.25f, 0.2f, 0.12f, 0});
                break;
            }
            case ElectricDeviceRole::fuelPump:
            case ElectricDeviceRole::primingPump:
            case ElectricDeviceRole::coolantPump: break; // drawn by pumpHardware above
            case ElectricDeviceRole::accessoryLoad:
                box(solid, c, half, live ? Vector4{0.65f, 0.31f, 0.12f, 0.15f} : enamel);
                for (float x : {-0.65f, 0.65f}) {
                    const auto end = Vector3Add(c, {x * half.x, 0, half.z});
                    tube(solid, end, Vector3Add(end, {0, 0, 0.45f * half.z}), 0.22f * half.y, 0.22f * half.y, brass);
                }
                break;
            }
        }

        for (std::size_t w = 0; w < layout.wires.size(); ++w) {
            const auto& wire = layout.wires[w];
            const auto& path = wire.path_m;
            if (path.size() < 2) {
                continue;
            }
            const float conductor = std::sqrt(wire.crossSection_m2 / std::numbers::pi_v<float>);
            const float r = std::max(1.6f * conductor, 0.0025f) * u;
            const auto material = xray ? wireMaterial : insulation;
            const float current = electrics && w < electrics->wireCurrent_A.size() ? electrics->wireCurrent_A[w] : 0;
            for (std::size_t i = 0; i + 1 < path.size(); ++i) {
                tube(solid, at(path[i]), at(path[i + 1]), r, r, material, false);
            }
            if (xray && std::abs(current) > wireFlowThreshold_A && w < wireDistances_m.size()) {
                std::vector<Vector3> points;
                points.reserve(path.size());
                for (const auto& point : path) points.push_back(at(point));
                wireBands(solid, points, r, material, wireDistances_m[w]);
            }
        }
    }

    // Everything inside the engine for the X-ray view, in the block frame.
    // The moving ones go to `parts` at rest, to be moved per moment for the motion blur.
    void xrayInterior(Mesh& solid, Mesh& glass, Parts& parts, const EngineSceneState<float>& state, float time,
                      const Groups& groups, const std::vector<PipeRoute<float>>& pipes) {
        if (!state.layout) {
            return;
        }
        const auto& layout = *state.layout;
        if (groups[Group::crank]) {
            crankshaftParts(parts, layout);
            pistonParts(parts, layout);
            cylinderParts(solid, glass, state, time);
        }
        if (groups[Group::valves]) {
            valvetrainParts(solid, parts, layout);
        }
        if (groups[Group::drive]) {
            driveParts(solid, parts, layout);
            starterParts(solid, parts, state);
        }
        if (groups[Group::gas]) {
            superchargerParts(solid, parts, state);
            gasPipeParts(solid, glass, state, time, pipes);
        }
    }

    constexpr Vector4 standPaint{0.30f, 0.34f, 0.30f, 0};

    void standFoot(Mesh& mesh, Vector3 foot, float t) {
        box(mesh, foot, {0.18f * t, 0.15f * t, 0.025f * t}, dark);
        for (float dx : {-.12f,.12f}) for (float dy : {-.095f,.095f}) {
            tube(mesh, Vector3Add(foot,{dx*t,dy*t,.025f*t}), Vector3Add(foot,{dx*t,dy*t,.052f*t}),
                 .022f*t,.022f*t,steel,true,6);
        }
    }

    void radialStand(Mesh& mesh, const EngineLayout<float>& layout, const test_stand::RadialMount& mount,
                     float deckTop, float drop, Matrix rotation, Vector3 offset) {
        const float r = mount.caseRadius_m * unitsPerMeter;
        const float shoulder = mount.rearX_m * unitsPerMeter;
        const float ringX = shoulder - .21f*r, radius = 1.19f*r;
        const Vector3 centre{ringX, 0, -drop};
        // A tubular mounting ring leaves the rear accessory drive open.
        const auto section = [&](float angle) {
            Vector3 normal{1, 0, 0};
            const auto p = Vector3Add(centre, Vector3Scale(radial(angle), radius));
            return pipeLoop({p, radial(angle + tau/4), .06f*r}, normal, 1);
        };
        auto previous = section(0);
        for (int i = 1; i <= 40; ++i) {
            const auto next = section(tau * i / 40);
            pipeSpan(mesh, previous, next, standPaint);
            previous = next;
        }
        // The crankcase ears shake with the block. The rubber bushes bridge
        // their actual positions to the stationary ring, not to the deck.
        for (int i = 0; i < 8; ++i) {
            const float angle = tau * (i + .5f) / 8;
            const auto dir = radial(angle);
            const auto ear = [&](float x, float distance) {
                const Vector3 p{shoulder + x*r, dir.y*distance, dir.z*distance};
                return Vector3Add(Vector3Transform(p, rotation), offset);
            };
            const auto anchor = Vector3Add(centre, Vector3Scale(dir, radius));
            box(mesh, ear(0, 1.07f*r), {.048f*r,.095f*r,.19f*r}, casting, MatrixMultiply(bankTilt(angle), rotation));
            tube(mesh, anchor, ear(0, radius), .085f*r, .075f*r, dark);
            tube(mesh, ear(.04f, radius), ear(.085f, radius), .054f*r, .054f*r, steel, true, 6);
            tube(mesh, Vector3Subtract(anchor, {.09f*r,0,0}), anchor, .052f*r, .052f*r, steel, true, 6);
        }

        // Stay behind the cylinders until below the heads, then splay the
        // legs fore and aft so the propeller load sits inside the footprint.
        const float beamZ = -drop - std::max(mount.clearance_m * unitsPerMeter, 2.8f*r);
        const float strutY = .90f*r;
        const float topZ = -drop - std::sqrt(radius*radius - strutY*strutY);
        box(mesh, {ringX,0,beamZ}, {.14f*r,1.17f*r,.15f*r}, standPaint);
        for (float side : {-1.f,1.f}) {
            const Vector3 knee{ringX,side*.96f*r,beamZ};
            tube(mesh, {ringX,side*strutY,topZ}, knee, .085f*r, .105f*r, standPaint);
            const float footY = side*2.35f*r;
            box(mesh, {ringX,footY,deckTop+.13f*r}, {2.55f*r,.10f*r,.10f*r}, standPaint);
            const float span = 2.45f*r;
            for (float end : {-1.f,1.f}) {
                const Vector3 foot{ringX + end*span, footY, deckTop};
                standFoot(mesh, foot, 2*r);
                tube(mesh, foot, knee, .155f*r, .125f*r, standPaint);
            }

            // Rear-mounted service equipment used to hang from its hoses.
            // Brace each tray to the crossbeam and the aft leg on its own side.
            const auto shelf = [&](const auto& device) {
                const auto c = at(device.centre_m), half = at(device.halfSize_m);
                if (c.x + half.x > shoulder || side*c.y < radius) return;
                const auto seat = [&](float dx) {
                    const Vector3 p{c.x + dx*half.x, c.y, c.z - half.z - .04f*r};
                    return Vector3Add(Vector3Transform(p, rotation), offset);
                };
                box(mesh, seat(0), {half.x + .06f*r, half.y + .05f*r, .045f*r}, standPaint, rotation);
                const auto brace = Vector3Lerp(knee, {ringX - span, footY, deckTop}, .31f);
                tube(mesh, knee, seat(.65f), .062f*r, .06f*r, standPaint);
                tube(mesh, brace, seat(-.65f), .062f*r, .06f*r, standPaint);
            };
            for (const auto& vessel : layout.vessels)
                if (vessel.role == VesselRole::oilTank || vessel.role == VesselRole::oilCooler) shelf(vessel);
            for (const auto& device : layout.electricDevices)
                if (device.role == ElectricDeviceRole::battery) shelf(device);
        }
    }

    // The deck stays fixed. The bearer height follows the installed crank
    // axis, not the propeller axis or the momentary mount displacement.
    void testStand(Mesh& mesh, const test_stand::Layout& stand, const EngineLayout<float>* layout,
                   float deckTop, float drop, Matrix rotation, Vector3 offset) {
        const float s = stand.size;
        const float t = std::max(s, 0.45f);
        const Vector3 lug = meters(stand.mount_m[0], stand.mount_m[1], stand.mount_m[2]);
        const float deckX0 = stand.deckX_m[0] * unitsPerMeter, deckX1 = stand.deckX_m[1] * unitsPerMeter;
        castBox(mesh, {0.5f * (deckX0 + deckX1), 0, deckTop - 0.08f},
            {0.5f * (deckX1 - deckX0), stand.deckHalfWidth_m * unitsPerMeter, 0.08f}, {0.19f, 0.23f, 0.26f, 0});
        const float width = stand.deckHalfWidth_m * unitsPerMeter;
        for (float side : {-1.f,1.f}) {
            const float edge = side*(width-.10f);
            box(mesh,{.5f*(deckX0+deckX1),edge,deckTop+.002f},
                {.5f*(deckX1-deckX0)-.08f,.026f,.003f},{.70f,.45f,.13f,0});
            for (int i=0; i<=8; ++i) {
                const float x = std::lerp(deckX0+.15f,deckX1-.15f,i/8.f);
                tube(mesh,{x,edge,deckTop+.005f},{x,edge,deckTop+.013f},.018f,.018f,dark,true,6);
            }
        }
        if (const auto mount = layout ? test_stand::radialMount(*layout) : std::nullopt) {
            radialStand(mesh, *layout, *mount, deckTop, drop, rotation, offset);
            return;
        }
        const float bearerZ = lug.z - drop - 0.26f * s;
        const float postX = lug.x + 0.17f * s;
        const float footY = lug.y + 0.61f * s;
        for (const float side : {-1.0f, 1.0f}) {
            box(mesh, {0, lug.y * side, bearerZ}, {lug.x + 0.27f * s, 0.06f * t, 0.06f * t}, standPaint);
            for (const float xPost : {-postX, postX}) {
                const Vector3 top{xPost, lug.y * side, bearerZ - 0.06f * t};
                const Vector3 foot{xPost * 1.25f, footY * side, deckTop};
                tube(mesh, foot, top, 0.075f * t, 0.06f * t, standPaint);
                standFoot(mesh, foot, t);
            }
            tube(mesh, {-1.25f * postX, footY * side, deckTop + 0.1f * t}, {postX, lug.y * side, bearerZ - 0.08f * t},
                 0.035f * t, 0.035f * t, standPaint);
        }
        for (const float xMount : {-lug.x, lug.x}) {
            for (const float yMount : {-lug.y, lug.y}) {
                const auto moving = [&](float y, float z) {
                    return Vector3Add(Vector3Transform({xMount, y, z}, rotation), offset);
                };
                const auto pad = moving(yMount, lug.z);
                box(mesh, pad, Vector3Scale({.10f,.07f,.05f}, s), dark, rotation);
                // The bearer spacing can be wider than the installed sump.
                tube(mesh, moving(.5f*yMount, .5f*lug.z), pad, .08f*s, .05f*s, casting);
                tube(mesh, {xMount, yMount, bearerZ + .06f*t}, moving(yMount, lug.z - .05f*s),
                     .06f*t, .05f*t, dark);
            }
        }
    }
}

const std::vector<EngineSceneVertex>& EngineScene::build(const EngineSceneState<float>& state,
                                                       CFD_simulation* airflow,float frameSeconds,bool drivingView,
                                                       BuildTimes* times, WorkshopDraw* workshopDraw) {
    if(workshopDraw) *workshopDraw={};
    using Clock=std::chrono::steady_clock;
    auto last=times ? Clock::now() : Clock::time_point{};
    const auto mark=[&](double BuildTimes::*field) {
        if(!times) return;
        const auto now=Clock::now();
        times->*field=std::chrono::duration<double,std::milli>(now-last).count();
        last=now;
    };
    if(times) *times={};
    const auto sample=[&] { return times ? Clock::now() : Clock::time_point{}; };
    const auto began=last;
    // In the chase camera, keep the building but avoid simulating and
    // tessellating the stand's visual effects behind the driver.
    const bool road=drivingView && truck.driving && !flightObserver && !planetOverview;
    const auto outsideView=[&](Vector3 center,float radius_m) {
        const auto delta=Vector3Subtract(center,observer);
        return Vector3DotProduct(delta,trafficForward) <
            trafficConeCos*Vector3Length(delta)-radius_m*unitsPerMeter;
    };
    // Outside the existing interior range no cloth, cables or stand
    // particles will be drawn. Keep the engine and weather clocks live.
    const float workshopDistance=Vector3Length(observer)/unitsPerMeter;
    const bool background=(road && outsideView({},4.f)) ||
        (frameSeconds>=0 && workshopDistance>=Lighting::workshopShadow_m);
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
    const bool newHangar = !hangarReady || state.model != hangarModel || propellerDiameter_m != hangarDiameter_m;
    if (newHangar) {
        resetHangar(state, propellerDiameter_m);
    }
    setTerrainBase(hall.floor_m - 0.03f);
    if (newHangar || !sampled || state.layout != previous.layout || state.time_s < previous.time_s) {
        resetCables(state, propellerDiameter_m);
        resetFuelSupply(state);
        seatedPipes.clear();
        if (state.layout) seatedPipes=state.layout->pipes;
        pipe_mesh::seatAll(seatedPipes,fuelRoutes,state);
        shellMesh.clear();
        outerPipes.clear();
        outerWallTemperatures.clear();
        spray.clear();
        sprayDebt = {};
        liquidDashDistance_m.clear();
        governorDash_m = {};
        chargeTravel_m = 0;
        radiatorDashDistance_m.clear();
        groundPowerDashDistance_m = 0;
        lampDashDistance_m = radioDashDistance_m = 0;
        wireDashDistance_m.clear();
    }
    liquidDashDistance_m.resize(state.liquidSpans.size());
    const double flowDt = sampled && state.layout == previous.layout && state.time_s > previous.time_s
        ? state.time_s - previous.time_s : 0;
    if (state.layout && state.layout->supercharger && state.layout->supercharger->coolingLoop && state.chargeCoolant) {
        const double diameter = state.layout->supercharger->coolingLoop->diameter_m;
        chargeTravel_m += flowDt * state.chargeCoolant->flow_m3_s * 4 / (std::numbers::pi * diameter * diameter);
    }
    if (state.governor) {
        const auto& g = *state.governor;
        for (int i = 0; i < 2; ++i) {
            const double flow = i ? g.ramFlow_m3_s : g.pumpFlow_m3_s;
            governorDash_m[i] += flowDt * .32 * flow / (.000005 + std::abs(flow));
        }
    }
    if (state.electrics) {
        const double current = state.electrics->groundPowerCurrent_A;
        // Rope nodes run from the engine to the cart; positive solver current goes the other way.
        groundPowerDashDistance_m -= flowDt * wireFlowSpeed(float(current), groundCableCrossSection_m2);
        lampDashDistance_m -= flowDt * wireFlowSpeed(state.hangarLampCurrent_A, 1.5e-6f);
        supplyDash_m += flowDt * wireFlowSpeed(state.secondary_A, 16e-6f);
        radioDashDistance_m -= flowDt * wireFlowSpeed(state.radioCurrent_A, 0.75e-6f);
        if (state.layout) {
            wireDashDistance_m.resize(std::min(state.layout->wires.size(), state.electrics->wireCurrent_A.size()));
            for (std::size_t i = 0; i < wireDashDistance_m.size(); ++i) {
                wireDashDistance_m[i] += flowDt * wireFlowSpeed(state.electrics->wireCurrent_A[i],
                    state.layout->wires[i].crossSection_m2);
            }
        }
    }
    radiatorDashDistance_m.resize(state.radiatorFlow_m3_s.size());
    for (std::size_t i = 0; i < radiatorDashDistance_m.size(); ++i) {
        const double flow = state.radiatorFlow_m3_s[i];
        radiatorDashDistance_m[i] += flowDt * 0.75 * flow / (0.001 + std::abs(flow));
    }
    for (std::size_t i = 0; i < state.liquidSpans.size(); ++i) {
        const auto& spans = state.liquidSpans[i];
        auto& distances = liquidDashDistance_m[i];
        distances.resize(spans.size());
        for (std::size_t j = 0; j < spans.size(); ++j) {
            const double speed = spans[j].speed_m_s;
            distances[j] += flowDt * 0.75 * speed / (0.75 + std::abs(speed));
        }
    }
    // The hall's coarse solver follows the stand's: the same propeller's loads drive both.
    if (!airflow) {
        hallAir.reset();
        hallAirFollows = 0;
    } else if (!hallAir || hallAirFollows != airflow->getInstanceId()) {
        hallAir.reset();
        hallAir = std::make_unique<CFD_simulation>(hangar::hallAirflowSettings(hall), airflow->getCoupling());
        hallAir->setAtmosphere(airflow->atmosphere());
        hallAir->start();
        syncedAirflow = 0;
        hallAirFollows = airflow->getInstanceId();
    }
    if (airflow) {
        hallAir->setAtmosphere(airflow->atmosphere());
        const bool changed = airflow->getInstanceId() != syncedAirflow || obstacleVersion != syncedObstacleVersion;
        // The same physical objects can straddle the fine grid or leave it entirely.
        for (auto* solver : {airflow, hallAir.get()}) {
            solver->setSwitchableObstaclesEnabled(wing);
            if (!changed) continue;
            solver->setObstacleGroup(test_stand::engineerObstacleGroup,
                                     engineerEnabled ? engineer->airflowObstacles()
                                                     : std::vector<CFD_simulation::Obstacle>{});
            solver->setObstacleGroup(test_stand::flowObstacleGroup,
                                     {test_stand::flowObstacle(state.model, propellerDiameter_m, flowObstaclePose)
                                          .airflowObstacle()});
        }
        syncedAirflow = airflow->getInstanceId();
        syncedObstacleVersion = obstacleVersion;
    }
    const auto airflowStart=sample();
    auto clothEnd=airflowStart;
    std::future<void> cablesJob;
    if (sampled && state.time_s > previous.time_s) {
        if (engineerEnabled && !background) {
            advanceAirflow(float(state.time_s - previous.time_s), airflow);
        } else if (airflow) {
            airflow->setBodyForces({});
            hallAir->setBodyForces({});
        }
        clothEnd=sample();
        if (!background) {
            advanceDust(float(state.time_s - previous.time_s), airflow);
            advanceSmoke(float(state.time_s - previous.time_s), state, airflow);
            if (flowDt > 0) advanceSpray(float(flowDt), state, airflow);
            // The rope and plate solver writes only workshop hardware.
            // The plume integration below only needs engine and air data.
            const float dt=float(state.time_s - previous.time_s);
            if(airflow && frameSeconds>=0 && !exhaustLines.empty())
                cablesJob=std::async(std::launch::async,[this,&state,dt,airflow] {
                    advanceHangar(dt,state,airflow);
                });
            else advanceHangar(dt,state,airflow);
        }
    }
    const auto cablesEnd=sample();
    if (!sampled || state.time_s < previous.time_s || previous.model != state.model) {
        plumes = {};
        outletPlumes.clear();
        exhaustLines.clear();
        boatExhaustLines.clear();
    } else if (state.time_s > previous.time_s) {
        const double dt = state.time_s - previous.time_s;
        const float response = float(-std::expm1(-dt / 0.075));
        const double scale = state.layout ? state.layout->exhaustFlowScale : 1;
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
        // Each outlet smokes as its bank does, and flames only while fuel burns in its own pipe.
        outletPlumes.resize(state.layout ? state.layout->pipes.size() : 0);
        for (const auto& outlet : exhaustOutlets(state)) {
            const auto& gas = outlet.route < state.pipeGas.size() ? state.pipeGas[outlet.route]
                                                                  : EngineSceneState<float>::Gas{};
            const auto& bank = plumes[outlet.bank];
            const float flame = gas.burning ? std::max(bank.flame, 0.3f) : 0.0f;
            auto& own = outletPlumes[outlet.route];
            own.smoke += response * (bank.smoke - own.smoke);
            own.flame += response * (flame - own.flame);
        }
        if(!background) advanceExhaust(float(dt), state, airflow);
        else exhaustLines.clear();
    }
    // The boat is advanced by the boat-control loop, which has its own clock
    // and may be running while the workshop state is paused.
    if (boat.time < boatExhaustTime || std::abs(boat.rpm) < 1.f) {
        boatExhaustLines.clear();
        boatExhaustTime = boat.time;
    } else if (boat.time > boatExhaustTime) {
        advanceBoatExhaust(std::min(boat.time - boatExhaustTime, 0.1f));
        boatExhaustTime = boat.time;
    }
    if(cablesJob.valid()) cablesJob.get();
    sampled = true;
    previous = state;
    vertices.clear();
    propellerVertices.clear();
    movingParts.assign(1, MovingPart{});
    boatStart = boatEnd = 0;
    truckEnd=0;
    truckDraws.clear();
    boatDraws.clear();
    truckGlass.clear();
    lighting.vehicles.clear();
    lighting.unshadowed.clear();
    trafficDraws.clear();
    lighting.flames.clear();
    auto site=planetOverview ? getGlobalLocation() : locationAt(observer);
    site.height_m=observer.z/unitsPerMeter;
    const auto now=planetWorld.now();
    celestial=world::skyAt(site,now);
    lighting.rooms=world::roomLighting(now,site.longitude_deg,weather.utcOffsetSeconds,celestial.sun.up,
                                       weather.valid ? weather.cloudCover : 0.f);
    for(auto& cloud:waterSpray) cloud.advance(frameSeconds);
    if (planetOverview) {
        buildPlanetGlobe();
        mark(&BuildTimes::terrain);
        shadowCasterStart = 0;
        propellerVertexStart = 0;
        hubVertexCount = 0;
        meshVertexCount = vertices.size();
        dustVertexStart = vertices.size();
        glassVertexStart = vertices.size();
        sortedGlassStart = vertices.size();
        const auto sun = getSolarPosition();
        lighting = {};
        lighting.lightDirection = {float(sun.east), float(sun.north), float(sun.up)};
        lighting.skyColor = {0.12f, 0.18f, 0.30f};
        lighting.ambient = {0.18f, 0.22f, 0.30f};
        return vertices;
    }
    // The expanding ground window must never extend object visibility.
    const auto inRange = [&](Vector3 point) {
        return !remoteFlight() && Vector3Distance(point,observer)<=cameraRadius();
    };
    const bool visible = !sailingFrame && inRange({});
    if (renderWorkshop!=visible) terrainMeshDirty=true;
    renderWorkshop=visible;
    const bool detailed=visible && workshopDistance<objectRanges.buildingTransition();
    if (detailed!=detailedWorkshop) selectedTerrain=~std::uint64_t{};
    detailedWorkshop=detailed;
    // Keep the hangar silhouette and picking, but don't tessellate the
    // machinery, cables, cloth and particles inside it from across town.
    workshopInterior=!background && detailed && workshopDistance<Lighting::workshopShadow_m;
    // The animation and cable solvers have already published their final
    // pose for this frame. Build their independent buffers while preparing
    // the stand and vehicles. Join both before exposing the new frame.
    std::future<void> skin,services;
    if(workshopInterior) {
        if(engineerEnabled && rig)
            skin=std::async(std::launch::async,[this] { buildCharacter(); });
        services=std::async(std::launch::async,[this,&state] {
            hangarServices.clear();
            buildHangar(hangarServices,state);
            // Both the rake and the exhaust use the same ring topology.
            // Build a single indexed stream in their original blend order.
            standExhaust.clear();
            standIndices.clear();
            buildSmoke();
            if(!xray || xrayGroups[Group::gas])
                buildExhaust(standExhaust,exhaustLines,MatrixIdentity(),{},&standIndices);
        });
    }
    if(capturedLaunch!=boat.layout) {
        capturedLaunch=boat.layout;
        captures[boatCard-hangarCard].reset();
        selectedTerrain=~std::uint64_t{};
    }
    // Resolve the berth on the published shoreline before sampling the
    // launch's visibility, current, local depth or wake for this frame.
    mark(&BuildTimes::setup);
    const auto setupEnd=last;
    buildTerrain(frameSeconds);
    if(routeWorker || inspectNetwork) updateRoutes();
    if(presentingRoutes) presentRoutes();
    mark(&BuildTimes::terrain);
    updateSlipway(state);
    advanceCrossings(frameSeconds);
    updateRoadTraffic(frameSeconds);
    mark(&BuildTimes::roads);
    prepareHangarLaunch();
    const bool renderBoat=!launches[activeLaunch].waitingForBerth && boatInMeshRange(observer);
    if(renderBoat!=detailedBoat) selectedTerrain=~std::uint64_t{};
    detailedBoat=renderBoat;
    auto lampEnd=sample(),rotorEnd=lampEnd;
    if (workshopInterior) {
        // The lamp first: it casts no shadow of its own light.
        buildLamp(vertices, state);
        lampEnd=sample();
        shadowCasterStart = vertices.size();
        hubVertexCount = buildPropeller(state, propellerVertices);
        rotorEnd=sample();
        buildMesh(state, vertices, translucentEngine, xrayGlassMesh, propellerVertices, movingParts);
    } else {
        shadowCasterStart=hubVertexCount=0;
        translucentEngine.clear();
        xrayGlassMesh.clear();
    }
    mark(&BuildTimes::machinery);
    const auto meshEnd=last;
    // Keep waves, precipitation and live weather on real time. Scrubbing
    // the sky must not step the boat simulation by several hours.
    std::optional<workshop::Breeze> measured;
    if(weather.valid) measured=workshop::Breeze{weather.windEast_m_s,weather.windNorth_m_s};
    if(renderBoat) boat.updateWeather(weatherSeconds(),measured);
    else boat.water.weather(weatherSeconds(),!boat.aboard && !boat.tow && !boat.adrift,measured);
    const Vector2 here{observer.x/unitsPerMeter,observer.y/unitsPerMeter};
    groundRain.advance(std::max(0.f,frameSeconds),Vector2Distance(here,lastRainPosition));
    lastRainPosition=here;
    if(renderBoat) {
        if(!boat.aboard && !boat.tow && !boat.adrift) updateLaunchCurrent();
        const auto d=boatDepth();
        if(d.meters>0) boat.water.setDepth(d.meters);
    }
    boatStart = vertices.size();
    // Only cull a solitary docked launch. Moving boats, tow lines and
    // the dock still participate in the world independently of the view.
    if(!road || launches.size()!=1 || !boat.layout || boat.aboard || boat.adrift || boat.tow ||
       boat.rig.winch.connected() || !outsideView(boatPosition(),12.f))
        buildLaunches(vertices);
    boatEnd = vertices.size();
    buildMoorings(vertices);
    mark(&BuildTimes::boats);
    buildTrucks(vertices);
    mark(&BuildTimes::trucks);
    buildTraffic();
    mark(&BuildTimes::traffic);
    const bool renderTruck=detailedTruck;
    hangarStart=vertices.size();
    if(detailedWorkshop) {
        if(workshopDraw) {
            workshopDraw->building=hangarStatic;
            workshopDraw->revision=hangarRevision;
            workshopDraw->buildingFirst=hangarStart;
        }
        else vertices.insert(vertices.end(),hangarStatic.begin(),hangarStatic.end());
        wallPlateMesh(vertices,plates);
        if(services.valid()) {
            services.get();
            vertices.insert(vertices.end(),hangarServices.begin(),hangarServices.end());
        }
    }
    mark(&BuildTimes::hangar);
    const auto effectsStart=last;
    propellerVertexStart = vertices.size();
    if (workshopInterior) getMovingPartTransforms(state, partTransforms);
    for (auto vertex : propellerVertices) {
        const Matrix& move = partTransforms[vertex.part];
        Matrix turn = move;
        turn.m12 = turn.m13 = turn.m14 = 0;
        vertex.position = Vector3Transform(vertex.position, move);
        vertex.normal = Vector3Transform(vertex.normal, turn);
        vertices.push_back(vertex);
    }
    meshVertexCount = vertices.size();
    const auto posed=sample();
    if (!workshopInterior || !engineerEnabled) {
        characterVertices.clear();
    } else if (rig) {
        if (clothSkirt) {
            buildSkirt();
        }
        skin.get();
    } else {
        buildEngineer();
    }
    dustVertexStart = vertices.size();
    const auto skinnedAt=sample();
    vertices.insert(vertices.end(), translucentEngine.begin(), translucentEngine.end());
    if (workshopInterior) {
        buildSpray();
        buildDust(state);
        if(workshopDraw) {
            workshopDraw->exhaustIndices=standIndices;
            workshopDraw->exhaustFirst=vertices.size();
            workshopDraw->exhaustCount=standExhaust.size();
            vertices.insert(vertices.end(),standExhaust.begin(),standExhaust.end());
        } else {
            // Mesh snapshots retain their public triangle-list layout.
            for(auto index:standIndices) vertices.push_back(standExhaust[index]);
        }
    }
    if (renderBoat && (!xray || xrayGroups[Group::gas]))
        buildExhaust(vertices,boatExhaustLines,boat.rotation(),boatPosition());
    if (!renderTruck || (truck.rpm==0 && truck.exhaust==0)) truckExhaustLines={};
    else if (renderTruck && (!xray || xrayGroups[Group::gas])) buildExhaust(vertices,truckExhaustLines);
    buildWeatherEffects();
    buildSplashes();
    glassVertexStart = vertices.size();
    wakeRect={};
    // The wake texture and wave uniforms must belong to the same body.
    // A docked or unattended launch must not displace a driver's ford.
    if(renderTruck && truck.driving && truck.water && !terrainVertices().empty())
        buildWake(vertices,*truck.water,0);
    else if(renderBoat && (boat.aboard || boat.adrift || boat.tow) && !terrainVertices().empty() &&
            !boat.onLand && mappedWater(boatDatumX()+boat.x,boat.y).value_or(false)) buildWake(vertices,boat.water,boatDatumX());
    sortedGlassStart = vertices.size();
    vertices.insert(vertices.end(),truckGlass.begin(),truckGlass.end());
    vertices.insert(vertices.end(), xrayGlassMesh.begin(), xrayGlassMesh.end());
    mark(&BuildTimes::effects);
    if(times && frameSeconds>=0 && std::getenv("ENGINE_TEST_WORKSHOP_COMPARE")) {
        auto ms=[](auto end,auto start) {return std::chrono::duration<double,std::milli>(end-start).count();};
        std::fprintf(stderr,"[workshop-ms] %.4f %.4f %.4f %.4f %.4f %.4f %.4f %.4f %.4f %zu %zu %zu %zu\n",
            ms(airflowStart,began),ms(clothEnd,airflowStart),ms(cablesEnd,clothEnd),ms(setupEnd,cablesEnd),
            ms(rotorEnd,lampEnd),ms(meshEnd,rotorEnd),ms(posed,effectsStart),ms(skinnedAt,posed),ms(last,skinnedAt),
            boatStart,propellerVertexStart-hangarStart,meshVertexCount-propellerVertexStart,vertices.size()-dustVertexStart);
    }
    updateLighting(state);
    mark(&BuildTimes::lighting);
    return vertices;
}

namespace {
    float outputHeight(const EngineSceneState<float>& state) {
        const auto* layout = state.layout.get();
        return layout && layout->reductionGear ? layout->reductionGear->outputHeight_m() * unitsPerMeter : 0;
    }

    // Rotor-local to block space. An external spur pair raises the output axis
    // and reverses the turn. Use the same pose for depth, shadows and every shutter sample.
    Matrix rotorPose(const EngineSceneState<float>& state) {
        const float height = outputHeight(state);
        Matrix pose = MatrixRotateX(height ? -state.propellerAngle_rad : state.propellerAngle_rad);
        pose.m14 = height;
        return pose;
    }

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
                {std::tanh(45 * x) * reach, std::tanh(45 * y) * reach, std::tanh(45 * z) * reach - outputHeight(state)}};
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

    void sphere(Mesh& mesh, Vector3 centre, float radius, Vector4 material, int slices, int stacks) {
        const auto first = mesh.size();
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
        for (auto k = first; k < mesh.size(); ++k)
            mesh[k].normal = Vector3Normalize(Vector3Subtract(mesh[k].position, centre));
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
    void smokeRakeMesh(Mesh& mesh, const test_stand::SmokeRake& rake, float nozzleLength_m, const test_stand::Layout& stand, float deckTop, float floorZ) {
        constexpr Vector4 pipe{0.55f, 0.57f, 0.58f, 0};
        const float radius = test_stand::rakeRadius_m * unitsPerMeter;
        const float overhang = test_stand::rakeOverhang_m;
        const auto post = [&](float y_m, float top_m) {
            const float bottom = rake.x_m >= stand.deckX_m[0] && rake.x_m <= stand.deckX_m[1] &&
                                 std::abs(y_m) <= stand.deckHalfWidth_m ? deckTop : floorZ;
            const Vector3 foot = meters(rake.x_m, y_m, 0);
            tube(mesh, {foot.x, foot.y, bottom}, {foot.x, foot.y, top_m * unitsPerMeter}, radius, radius, pipe);
            box(mesh, {foot.x, foot.y, bottom + 0.5f * radius}, {4 * radius, 4 * radius, 0.5f * radius}, dark);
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
    // vertex, so the shading and the fade run smoothly from end to end. The oldest end narrows to a rounded point
    // over a few of its radii, so a line dissolves into a wisp instead of ending in an open cut.
    struct SmokeNode {
        Vector3 position;
        float radius;
        Vector4 material;
    };

    struct SmokeSpan {
        const SmokeNode& a;
        const SmokeNode& b;
        int subdivisions = 1;
        Vector3 startTangent{}, endTangent{};

        SmokeSpan(const std::vector<SmokeNode>& run, std::size_t end, float spacing)
            : a(run[end - 1]), b(run[end]) {
            const auto chord = Vector3Subtract(b.position, a.position);
            const float length = Vector3Length(chord);
            if (length <= 1e-6f) {
                return;
            }
            const auto axis = Vector3Scale(chord, 1 / length);
            float turn = 0;
            const auto knot = [&](Vector3 adjacent) {
                const float neighbour = Vector3Length(adjacent);
                if (neighbour <= 1e-6f) {
                    return Vector3{};
                }
                const auto direction = Vector3Scale(adjacent, 1 / neighbour);
                turn = std::max(turn, 1 - Vector3DotProduct(axis, direction));
                // Both spans use the same tangent at a knot. Shrink it on uneven spacing or a reversal
                // rather than overshooting the sampled path or inventing a loop.
                return Vector3Scale(Vector3Add(axis, direction), 0.5f * std::min({length, neighbour, 2 * spacing}));
            };
            startTangent = end > 1 ? knot(Vector3Subtract(a.position, run[end - 2].position)) : chord;
            endTangent = end + 1 < run.size() ? knot(Vector3Subtract(run[end + 1].position, b.position)) : chord;
            const float lengthSteps = std::ceil(length / spacing);
            const float turnSteps = 1 + std::ceil(std::max(0.0f, turn - 0.05f) * 3);
            subdivisions = int(std::clamp(std::max(lengthSteps, turnSteps), 1.0f, 8.0f));
        }

        SmokeNode sample(float t, float opacity = 1) const {
            auto position = Vector3Lerp(a.position, b.position, t);
            if (subdivisions > 1 && t < 1) {
                // Cubic Hermite with one-sided tangents at the ends of each unbroken run.
                const auto chord = Vector3Subtract(b.position, a.position);
                const auto offset = Vector3Subtract(Vector3Scale(Vector3Subtract(startTangent, chord), 1 - t),
                                                    Vector3Scale(Vector3Subtract(endTangent, chord), t));
                position = Vector3Add(position, Vector3Scale(offset, t * (1 - t)));
            }
            return {position, std::lerp(a.radius, b.radius, t),
                    {std::lerp(a.material.x, b.material.x, t), std::lerp(a.material.y, b.material.y, t),
                     std::lerp(a.material.z, b.material.z, t), std::lerp(a.material.w, b.material.w, t) * opacity}};
        }
    };

    void smokeTube(Mesh& mesh, const std::vector<SmokeNode>& nodes, std::vector<std::uint32_t>* indices=nullptr) {
        if (nodes.size() < 2) {
            return;
        }
        constexpr int sides = 8;
        constexpr float taperRadii = 5;
        std::vector<float> taper(nodes.size());
        float fromEnd = 0;
        for (std::size_t i = nodes.size(); i-- > 0;) {
            if (i + 1 < nodes.size()) {
                fromEnd += Vector3Distance(nodes[i].position, nodes[i + 1].position);
            }
            const float reach = taperRadii * nodes[i].radius;
            taper[i] = fromEnd == 0 ? 0.0f : reach > 0 ? std::min(fromEnd / reach, 1.0f) : 1.0f;
        }
        std::array<Vector3, sides + 1> previousRing{}, previousNormal{};
        Vector3 radial{};
        Vector3 previousDirection{};
        Vector4 previousMaterial{};
        for (std::size_t i = 0; i < nodes.size(); ++i) {
            const auto ahead = nodes[std::min(i + 1, nodes.size() - 1)].position;
            const auto behind = nodes[i == 0 ? 0 : i - 1].position;
            const auto incoming = Vector3Subtract(nodes[i].position, behind);
            const auto outgoing = Vector3Subtract(ahead, nodes[i].position);
            const auto in = Vector3Normalize(incoming);
            const auto out = Vector3Normalize(outgoing);
            const auto bisector = Vector3Add(in, out);
            const auto direction = Vector3LengthSqr(bisector) > 1e-6f ? Vector3Normalize(bisector)
                                 : i > 0 ? previousDirection : Vector3{1, 0, 0};
            if (i == 0) {
                radial = Vector3CrossProduct(direction, {0, 0, 1});
                if (Vector3LengthSqr(radial) < 1e-4f) {
                    radial = Vector3CrossProduct(direction, {0, 1, 0});
                }
            } else {
                const float alignment = 1 + Vector3DotProduct(previousDirection, direction);
                if (alignment > 1e-4f) {
                    radial = Vector3Subtract(radial, Vector3Scale(Vector3Add(previousDirection, direction),
                        Vector3DotProduct(radial, direction) / alignment));
                }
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
            float radius = nodes[i].radius * std::sqrt(taper[i]);
            if (i > 0 && i + 1 < nodes.size()) {
                const float turn = Vector3Distance(in, out);
                const float localSpan = 0.5f * (Vector3Length(incoming) + Vector3Length(outgoing));
                if (turn > 1e-4f && localSpan > 1e-6f) {
                    // Keep the inside of a tight coil from folding through its centre of curvature.
                    radius = std::min(radius, 0.8f * localSpan / turn);
                }
            }
            const auto material = nodes[i].material;
            for (int k = 0; k <= sides; ++k) {
                const float angle = tau * float(k) / sides;
                normal[k] = Vector3Add(Vector3Scale(radial, std::cos(angle)), Vector3Scale(tangent, std::sin(angle)));
                ring[k] = Vector3Add(nodes[i].position, Vector3Scale(normal[k], radius));
            }
            if(indices) {
                // Retain the seam vertex and the original winding and blend
                // order. Never link the first ring across a break in a plume.
                const auto base=std::uint32_t(mesh.size());
                for(int k=0;k<=sides;++k) mesh.push_back({ring[k],normal[k],material});
                if(i>0) for(int k=0;k<sides;++k) {
                    const auto b=base+k, a=b-(sides+1);
                    indices->insert(indices->end(),{a,a+1,b+1,a,b+1,b});
                }
                previousDirection=direction;
                continue;
            }
            if (i > 0) {
                const auto& ma = previousMaterial;
                const auto& mb = material;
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
            previousMaterial = material;
            previousDirection = direction;
        }
    }

    void rakeSmokeTube(Mesh& mesh, std::vector<std::uint32_t>& indices, const std::vector<SmokeNode>& run,
                       float spacing, std::vector<SmokeNode>& samples) {
        if (run.size() < 2) {
            return;
        }
        samples.assign(1, run.front());
        for (std::size_t i = 1; i < run.size(); ++i) {
            const SmokeSpan curve(run, i, spacing);
            for (int j = 1; j < curve.subdivisions; ++j) {
                samples.push_back(curve.sample(float(j) / float(curve.subdivisions)));
            }
            samples.push_back(run[i]);
        }
        smokeTube(mesh, samples,&indices);
    }

    void exhaustSmokeTube(Mesh& mesh, const std::vector<SmokeNode>& run, bool atNozzle, float spacing,
                          std::vector<SmokeNode>& samples,std::vector<std::uint32_t>* indices) {
        if (run.size() < 2) {
            return;
        }
        float length = 0;
        float radius = 0;
        for (std::size_t i = 0; i < run.size(); ++i) {
            if (i > 0) {
                length += Vector3Distance(run[i - 1].position, run[i].position);
            }
            radius = std::max(radius, run[i].radius);
        }
        if (length <= 1e-5f) {
            return;
        }
        const float tail = std::min(length, std::max(0.8f * unitsPerMeter, 16 * radius));
        const float head = std::min(0.3f * length, tail);
        const auto smooth = [](float t) {
            t = std::clamp(t, 0.0f, 1.0f);
            return t * t * (3 - 2 * t);
        };
        const float transparentFrom = length - 0.15f * tail;
        const auto opacity = [&](float distance) {
            // Finish fading before the last ring, even if a run ends at a gap or hits the puff limit.
            const float tip = smooth((transparentFrom - distance) / (0.85f * tail));
            return tip * (atNozzle ? 1.0f : smooth(distance / head));
        };
        samples.clear();
        samples.push_back(run.front());
        samples.back().material.w *= opacity(0);
        float distance = 0;
        for (std::size_t i = 1; i < run.size(); ++i) {
            const auto& a = run[i - 1];
            const auto& b = run[i];
            const float span = Vector3Distance(a.position, b.position);
            if (span <= 0) {
                continue;
            }
            // Subdivide stretched segments in the fade zones so the smooth profile doesn't become a single ramp.
            const bool fading = distance + span >= length - tail || (!atNozzle && distance < head);
            const float step = (atNozzle ? tail : head) / 8;
            const SmokeSpan curve(run, i, spacing);
            const int segments = fading ? std::max(curve.subdivisions, int(std::clamp(std::ceil(span / step), 1.0f, 32.0f)))
                                        : curve.subdivisions;
            const float cutoff = (transparentFrom - distance) / span;
            for (int j = 1; j <= segments; ++j) {
                const float f = float(j) / float(segments);
                if (cutoff > float(j - 1) / float(segments) && cutoff < f) {
                    samples.push_back(curve.sample(cutoff, 0));
                }
                samples.push_back(curve.sample(f, opacity(distance + span * f)));
            }
            distance += span;
        }
        smokeTube(mesh, samples,indices);
    }

    constexpr float smokeNozzleLength_m = 0.06f;
}

Matrix EngineScene::getPropellerTransform(const EngineSceneState<float>& state) const {
    const auto [rotation, offset] = blockPose(state);
    return MatrixMultiply(rotorPose(state), MatrixMultiply(rotation, MatrixTranslate(offset.x, offset.y, offset.z)));
}

// material.z on terrain is the free surface in scene units, or this
// sentinel to follow the unmodified landform (notably on small rivers).
static constexpr float noWaterPlane=-1.e20f;
namespace {
    // Every solid triangle uses the same lattice. At the first bed corner
    // touching land, the two candidate positions already share X and Y.
    // Resolve the bank and the bed independently before averaging them.
    // Never treat a missing survey as a strip of land.
    struct BedLattice {
        struct Corner { float shore=0,bed=0,detail=0; bool land=false,spill=false; };
        int width;
        std::vector<Corner> corners;
        BedLattice(int w,int h):width(w),corners(size_t(w)*h) {}
        static uint32_t weld(float shore,float bed,bool spill,bool border,float detail) {
            const float z=border ? std::midpoint(shore,bed) : bed;
            return EngineSceneVertex::terrainPart((shore-z)*detail,spill,border,detail);
        }
        void set(int i,float shore,std::optional<float> drop,bool spill,float detail) {
            corners[i]={shore,shore-drop.value_or(0),detail,drop==0.f,spill};
        }
        uint32_t part(int i) const {
            const auto& c=corners[i];
            if(c.bed==c.shore) return EngineSceneVertex::terrainPart(0,c.spill,false,c.detail);
            const bool west=i%width!=0,east=(i+1)%width!=0;
            const bool south=i>=width,north=i+width<int(corners.size());
            // ABC/ACD triangles have only the southwest/northeast diagonal.
            const bool border=(west && corners[i-1].land) || (east && corners[i+1].land) ||
                (south && (corners[i-width].land || (west && corners[i-width-1].land))) ||
                (north && (corners[i+width].land || (east && corners[i+width+1].land)));
            return weld(c.shore,c.bed,c.spill,border,c.detail);
        }
    };
}

#include "render/native_terrain.inl"

std::pair<uint32_t,uint32_t> EngineScene::shadowTerrain(float centerY,float reach) const {
    if(terrainVertices().empty() || !terrainCells) return {};
    if(nativeTerrain) reach+=nativeTerrain->padding*terrainSpacing;
    const float y=centerY-gridCenter.y;
    const int first=std::clamp(int(std::floor(terrainIndex(y-reach))),0,terrainCells);
    const int end=std::clamp(int(std::ceil(terrainIndex(y+reach))),first,terrainCells);
    if(nativeTerrain) {
        const auto& rows=nativeTerrain->rows;
        return {rows[first],rows[end]-rows[first]};
    }
    return {uint32_t(first*terrainCells*6),uint32_t((end-first)*terrainCells*6)};
}

// Inverse of the three grid bands. Wake geometry follows the rendered
// triangles, while local ground contacts evaluate the spline directly.
float EngineScene::terrainIndex(float offset) const {
    const int inner=innerCells;
    const float edge=inner*terrainSpacing;
    const float d=std::abs(offset);
    const float horizon=edge+middleCells*outerSpacing;
    const float index=d<=edge ? d/terrainSpacing :
                      d<=horizon ? inner+(d-edge)/outerSpacing : inner+middleCells+(d-horizon)/horizonSpacing;
    return terrainCells/2+std::copysign(index,offset);
}

float EngineScene::foundationDepth(const Instance& building) const {
    if(terrainVertices().empty()) return 0;
    const auto p=building.positionAngle,s=building.sizeTint;
    const float c=std::abs(std::cos(p.w)),sn=std::abs(std::sin(p.w));
    const float rx=c*s.x+sn*s.y,ry=sn*s.x+c*s.y;
    const auto cell=[&](float d) { return std::clamp(int(terrainIndex(d)),0,terrainCells-1); };
    const int left=cell(p.x-gridCenter.x-rx),right=cell(p.x-gridCenter.x+rx);
    const int bottom=cell(p.y-gridCenter.y-ry),top=cell(p.y-gridCenter.y+ry);
    // The minimum of each rendered triangle bounds the entire surface,
    // including hollows halfway along a long wall, not just its corners.
    float low=p.z;
    for(int y=bottom;y<=top;++y) for(int x=left;x<=right;++x) {
        const int i=y*terrainCells+x;
        const auto* v=terrainVertices().data()+6*i;
        low=std::min({low,v[0].position.z,v[1].position.z,v[2].position.z,v[5].position.z});
        if(nativeTerrain) low=std::min(low,nativeTerrain->cellFloor[i]);
    }
    return low<p.z ? p.z-low+.25f*unitsPerMeter : 0.f;
}

namespace {
// Pull valid samples into successively smaller grids, then interpolate back
// only into holes. A few relaxation sweeps at each scale meet the measured
// boundary smoothly, even for an entire missing tile. Work is linear in
// vertex count; never feed inferred elevations back into the tile cache.
void fillTerrainGaps(std::vector<float>& grid,int side,float fallback) {
    const auto missing=[](float h){ return !std::isfinite(h); };
    const auto count=std::size_t(std::count_if(grid.begin(),grid.end(),missing));
    if(!count) return;
    if(count==grid.size()) {
        std::fill(grid.begin(),grid.end(),fallback);
        return;
    }
    const int half=(side+1)/2;
    std::vector<float> coarse(half*half,world::missingElevation);
    for(int y=0;y<side;y+=2) for(int x=0;x<side;x+=2) {
        float sum=0;
        int n=0;
        for(int j=y;j<std::min(y+2,side);++j) for(int i=x;i<std::min(x+2,side);++i) {
            const float h=grid[j*side+i];
            if(!missing(h)) { sum+=h; ++n; }
        }
        if(n) coarse[(y/2)*half+x/2]=sum/n;
    }
    fillTerrainGaps(coarse,half,fallback);
    std::vector<int> gaps;
    gaps.reserve(count);
    for(int y=0;y<side;++y) for(int x=0;x<side;++x) {
        const int index=y*side+x;
        if(!missing(grid[index])) continue;
        gaps.push_back(index);
        // Each coarse sample lies halfway between two fine samples.
        const int cx=x/2,cy=y/2;
        const int nx=std::clamp(cx+(x%2 ? 1 : -1),0,half-1);
        const int ny=std::clamp(cy+(y%2 ? 1 : -1),0,half-1);
        const auto row=[&](int j){return std::lerp(coarse[j*half+cx],coarse[j*half+nx],.25f);};
        grid[index]=std::lerp(row(cy),row(ny),.25f);
    }
    for(int pass=0;pass<4;++pass) {
        for(int k:gaps) {
            const int x=k%side;
            grid[k]=.25f*(grid[x ? k-1 : k]+grid[x+1<side ? k+1 : k]+
                           grid[k>=side ? k-side : k]+grid[k+side<side*side ? k+side : k]);
        }
        std::reverse(gaps.begin(),gaps.end());
    }
}
} // namespace

std::pair<size_t,size_t> EngineScene::terrainUpload(std::uint64_t uploaded) const {
    if(uploaded<terrainFullRevision || !terrainSpline.active()) return {0,terrainVertices().size()};
    const size_t stride=6*terrainCells;
    if(uploaded+1==terrainGeneration && dirtyEndRow>dirtyFirstRow)
        return {stride*dirtyFirstRow,stride*(dirtyEndRow-dirtyFirstRow)};
    return {(terrainCells/2-innerCells)*stride,2*innerCells*stride};
}

void EngineScene::refreshLocalSurface() {
    // Keep the triangle order and atlas/depth attributes intact. Each
    // shared corner receives one height, slope normal and terrain tint.
    const int mid=terrainCells/2, row=terrainCells+1;
    const int span=innerCells, n=2*span+1;
    const bool incremental=terrainFullRevision!=terrainGeneration &&
                           surfaceHeights.size()==size_t(n*n);
    dirtyFirstRow=terrainCells;
    dirtyEndRow=0;
    std::vector<float> z(n*n);
    const int copies[]={0,3,-6+1,-6*terrainCells+5,-6*(terrainCells+1)+2,-6*(terrainCells+1)+4};
    std::optional<world::BedCache> bedCache;
    for(int j=0;j<n;++j) for(int i=0;i<n;++i) {
        const int x=i-span,y=j-span;
        const int k=(mid+y)*row+mid+x;
        const float h=terrainSpline.atKnot(x,y,terrainGrid[k]);
        const float shore=roadGrade->sample(mid+x,mid+y,h,[&](float a,float b){return interpolatedHeight(a,b);});
        z[j*n+i]=shore;
        if(!i || !j || i==n-1 || j==n-1 || waterSurface.mouthCut(k)<=0) continue;
        auto* v=&(*terrainStorage)[6*((mid+y)*terrainCells+mid+x)];
        if(v->position.z==shore || v->bedOffset()==0) continue;
        // A newly streamed bank can ease into its final grade. Re-evaluate
        // the other endpoint against the leveled channel first, then weld
        // every copy of the corner before deriving either side's normals.
        if(!bedCache) bedCache.emplace();
        const Vector3 p{v->position.x,v->position.y,shore};
        const auto drop=bedDrop(p,{v->material.x,v->material.y},*bedCache);
        if(!drop) continue;
        const auto part=BedLattice::weld(shore,shore-*drop,waterSurface.spills(k),v->shoreCorner(),v->shoreDetail());
        for(int offset:copies) v[offset].part=part;
    }
    for(int j=1;j<n-1;++j) for(int i=1;i<n-1;++i) {
        const int k=j*n+i;
        // A changed normal can reach one knot beyond a changed height.
        // Reject unchanged stencils in the compact lattice before touching
        // the much larger triangle stream or computing any normals.
        if(incremental && z[k]==surfaceHeights[k] &&
           z[k-1]==surfaceHeights[k-1] && z[k+1]==surfaceHeights[k+1] &&
           z[k-n]==surfaceHeights[k-n] && z[k+n]==surfaceHeights[k+n]) continue;
        auto* v=&(*terrainStorage)[6*((mid+j-span)*terrainCells+mid+i-span)];
        const auto [left,right,down,up]=roadGrade->stencil((mid+j-span)*row+mid+i-span);
        // Use the displaced solid surface on both sides of the shoreline.
        const auto solid=[&](int a,int b) {
            const int corner=a>0 ? 1 : b>0 ? 5 : 6*(a+b*terrainCells);
            return z[k+a+b*n]-v[corner].bedOffset();
        };
        const float dx=(solid(right,0)-solid(-left,0))/((left+right)*terrainSpacing);
        const float dy=(solid(0,up)-solid(0,-down))/((down+up)*terrainSpacing);
        const auto normal=Vector3Normalize({-dx,-dy,1});
        if(terrainFullRevision!=terrainGeneration && v->position.z==z[k] &&
           v->normal.x==normal.x && v->normal.y==normal.y && v->normal.z==normal.z) continue;
        dirtyFirstRow=std::min(dirtyFirstRow,mid+j-span-1);
        dirtyEndRow=std::max(dirtyEndRow,mid+j-span+1);
        // Quads are ABC, ACD. Visit all six copies of this vertex.
        for(int offset:copies) {
            v[offset].position.z=z[k];
            v[offset].normal=normal;
        }
    }
    surfaceHeights.swap(z);
}

EngineScene::EngineScene(TerrainOnly) {}

void EngineScene::enableTerrainWorker() {
    if(!terrainBack) terrainBack.reset(new EngineScene(TerrainOnly{}));
}

std::unique_ptr<EngineScene> EngineScene::createArrival(world::Geodetic target,
                                                        std::optional<std::size_t> workshop) const {
    auto next=std::unique_ptr<EngineScene>(new EngineScene(TerrainOnly{}));
    next->terrainBase_m=terrainBase_m;
    next->hall=hall;
    next->lastRanges=next->objectRanges=objectRanges;
    next->trafficForward=trafficForward;
    next->trafficConeCos=trafficConeCos;
    if(workshop) {
        next->planetWorld.teleportTo(*workshop);
    } else {
        next->planetWorld.setLocation(getGlobalLocation());
        next->sailingFrame=sailingFrame;
        // A place search keeps the current sea datum. A workshop transfer
        // instead calibrates its own dock from the incoming elevation tiles.
        next->terrainReferenceSet=terrainReferenceSet;
        next->terrainReference_m=terrainReference_m;
        next->terrainSourceReference_m=terrainSourceReference_m;
        next->coarseDockHeight=coarseDockHeight;
        const auto p=next->terrainFrame().toLocal(target);
        const float reach=std::max(cameraRadius(),std::min(buildingRadiusLimit(),objectRanges.buildingBudget()*unitsPerMeter));
        if(std::hypot(p.east_m,p.north_m,p.up_m)*unitsPerMeter>=reach) {
            target.height_m=0;
            next->flightFrame.emplace(target);
        }
    }
    target.height_m=0;
    const auto p=next->terrainFrame().toLocal(target);
    next->observer=meters(p.east_m,p.north_m,50);
    next->renderWorkshop=!next->flightFrame && !next->sailingFrame && Vector3Length(next->observer)<=cameraRadius();
    // Reserve a new revision range so old Vulkan buffers cannot look current
    // when the destination's terrain and placement revisions move together.
    next->terrainGeneration=terrainGeneration+(std::uint64_t{1}<<32);
    next->routeEpoch=routeEpoch+1;
    next->enableTerrainWorker();
    next->setRouteParameters(routeParameters());
    next->enableRouteStreaming({}, {}, true);
    return next;
}

void EngineScene::prepareArrival(float seconds) {
    if(!terrainCenter) return;
    buildTerrain(seconds);
    updateRoutes();
}

void EngineScene::adoptArrival(EngineScene& b) {
    // Transfer only the destination's CPU state. Vehicles, controls, clocks,
    // rendering and the listener remain owned by the live scene. The async
    // terrain task refers to its heap-allocated back buffer, so move both.
    changeFlightFrame(b.flightFrame);
    using std::swap;
    swap(terrainBack,b.terrainBack);
    swap(terrainWork,b.terrainWork);
    swap(terrainStop,b.terrainStop);
    swap(terrainEpoch,b.terrainEpoch);
    swap(submittedCenter,b.submittedCenter);
    swap(terrainRetry,b.terrainRetry);
    swap(terrainElapsed,b.terrainElapsed);
    swap(blendElapsed,b.blendElapsed);
    swap(terrainTiles,b.terrainTiles);
    swap(sourceMaps,b.sourceMaps);
    swap(sourceHorizon,b.sourceHorizon);
    swap(mapWindow,b.mapWindow);
    swap(horizonWindow,b.horizonWindow);
    swap(buildingWindow,b.buildingWindow);
    swap(skylineWindow,b.skylineWindow);
    swap(depthWindow,b.depthWindow);
    swap(terrainStorage,b.terrainStorage);
    swap(nativeTerrain,b.nativeTerrain);
    swap(terrainGrid,b.terrainGrid);
    swap(surfaceHeights,b.surfaceHeights);
    swap(terrainSpline,b.terrainSpline);
    swap(waterSurface,b.waterSurface);
    swap(roadGrade,b.roadGrade);
    swap(trafficScenery,b.trafficScenery);
    swap(trees,b.trees);
    swap(treePatches,b.treePatches);
    swap(grassCaches,b.grassCaches);
    swap(houses,b.houses);
    swap(towers,b.towers);
    swap(buildingPatches,b.buildingPatches);
    swap(roadSigns,b.roadSigns);
    swap(crossingSites,b.crossingSites);
    swap(routeWorker,b.routeWorker);
    routeEpoch=b.routeEpoch;
    routeInputRevision=b.routeInputRevision;
    terrainFullRevision=terrainGeneration=b.terrainGeneration;
    terrainCenter=b.terrainCenter;
    terrainCells=b.terrainCells;
    innerCells=b.innerCells;
    middleCells=b.middleCells;
    terrainSpacing=b.terrainSpacing;
    outerSpacing=b.outerSpacing;
    horizonSpacing=b.horizonSpacing;
    gridCenter=b.gridCenter;
    meshOrigin=b.meshOrigin;
    tileWidth_m=b.tileWidth_m;
    localRadius=b.localRadius;
    terrainLod=b.terrainLod;
    terrainAltitudeBand=b.terrainAltitudeBand;
    terrainReferenceSet=b.terrainReferenceSet;
    terrainReference_m=b.terrainReference_m;
    terrainSourceReference_m=b.terrainSourceReference_m;
    coarseDockHeight=b.coarseDockHeight;
    generatedTrees_m=b.generatedTrees_m;
    generatedBuildings_m=b.generatedBuildings_m;
    renderWorkshop=b.renderWorkshop;
    terrainMeshDirty=b.terrainMeshDirty;
    buildingsDirty=b.buildingsDirty;
    selectedTerrain=~std::uint64_t{};
    flightShift=FlightShift::none;
    preloadTarget.reset();
    ++deliveryEpoch;
}

void EngineScene::carryTruck(float before) {
    const auto p=truckPosition();
    if(!truck.driving || !truckInFrame() || !truckInMeshRange(observer,p) || truck.displaced_m3>0 || std::abs(p.z-before)>=unitsPerMeter) return;
    // A changed terrain datum can carry a supported vehicle, never
    // one taking off, in flight or straddling a drop.
    for(int a=0;a<2;++a) for(int i=0;i<2;++i)
        if(truck.hubPosition(a,i).z>=truck.axles[a].wheels[i].groundZ+Tire::outerRadius_m) return;
    const float dz=(groundHeight(p,nullptr)-before)/unitsPerMeter;
    // A receding surface cannot pull on the tires. Gravity handles
    // loss of support, regardless of how far the new ground is below.
    if(dz>0 && std::isfinite(dz)) truck.translateGround(dz);
}

namespace {
    // A one-tile crossing need not starve a full build. The lightweight
    // cruising grid has a wider usable core; never reuse it across frames
    // of reference or when its local atlas no longer covers the camera.
    bool coversObserver(std::optional<world::TileKey> built,std::optional<world::TileKey> current,int lod) {
        if(built==current) return true;
        return built && current && built->zoom==world::StreamPolicy{}.localZoom &&
               world::tileSteps(*built,*current)<=(lod==0 ? 1 : 8);
    }
}

void EngineScene::submitTerrain(float elapsed,TerrainJob job) try {
    // Snapshot input handles, not tile pixels or the live simulation.
    // The back scene has no avatar, graphics resources or worker of its own.
    auto& b=*terrainBack;
    submittedCenter=terrainCenter;
    terrainStop=std::stop_source{};
    b.terrainCancel=terrainStop.get_token();
    if(b.terrainEpoch!=terrainEpoch || b.renderWorkshop!=renderWorkshop || b.flightShift!=FlightShift::none)
        for(auto& cache:b.grassCaches) cache.masks.clear();
    b.terrainEpoch=terrainEpoch;
    b.terrainCenter=terrainCenter;
    // Preserve frame identity too: a borrowed local frame must not look
    // like a remote search flight and repopulate the real hangar footprint.
    b.planetWorld.setLocation(getGlobalLocation());
    b.flightFrame=flightFrame;
    b.sailingFrame=sailingFrame;
    b.observer=observer;
    b.preloadTarget=preloadTarget;
    b.renderWorkshop=renderWorkshop;
    b.hall=hall;
    b.localRadius=localRadius;
    b.terrainLod=terrainLod;
    b.lastRanges=lastRanges;
    b.terrainTiles=terrainTiles;
    b.setMapWindow(sourceMaps,buildingWindow,sourceHorizon,skylineWindow);
    if(job!=TerrainJob::full) b.mapWindow=mapWindow;
    b.depthWindow=depthWindow;
    b.terrainBase_m=terrainBase_m;
    b.terrainReference_m=terrainReference_m;
    b.terrainReferenceSet=terrainReferenceSet;
    b.coarseDockHeight=coarseDockHeight;
    b.gridCenter=gridCenter;
    b.terrainSpline=terrainSpline;
    b.waterSurface=waterSurface;
    // Footprints arrive independently of the elevation mesh. A batch
    // of skyline tiles must not trigger terrain, forest or bridge work.
    b.terrainJob=job;
    b.flightShift=job==TerrainJob::full ? flightShift : FlightShift::none;
    if(b.flightShift!=FlightShift::none) {
        // Build in the destination frame without taking the resident ground
        // away from the viewer. Keep the submitting epoch for cancellation.
        b.changeFlightFrame(b.flightShift==FlightShift::home ? std::nullopt :
                            std::optional{world::LocalFrame(locationAt(observer))});
        b.terrainEpoch=terrainEpoch;
    }
    const bool sampleOnly=job!=TerrainJob::full;
    b.nativeTerrain=sampleOnly ? nativeTerrain : nullptr;
    if(sampleOnly) {
        b.roadGrade=roadGrade;
        b.terrainGrid=terrainGrid;
        b.terrainCells=terrainCells;
        b.innerCells=innerCells;
        b.middleCells=middleCells;
        b.terrainSpacing=terrainSpacing;
        b.outerSpacing=outerSpacing;
        b.horizonSpacing=horizonSpacing;
        b.tileWidth_m=tileWidth_m;
        b.generatedBuildings_m=lastRanges.buildings_m;
    }
    b.terrainMeshDirty=true;
    terrainMeshDirty=buildingsDirty=false;
    std::shared_ptr<const std::vector<Instance>> forest;
    if(job==TerrainJob::buildings && trafficNetwork()) forest=trees;
    terrainWork=std::async(std::launch::async,[&b,elapsed,forest=std::move(forest)] {
        if(b.terrainJob==TerrainJob::furniture) {
            b.buildRouteFurniture();
            return;
        }
        if(b.terrainJob==TerrainJob::buildings) {
            b.houses.clear();
            b.towers.clear();
            b.buildMapObjects(true);
            if(!b.terrainCancel.stop_requested())
                b.trafficScenery=forest ? b.buildTrafficScenery(*forest) : nullptr;
            return;
        }
        b.clearTerrainStorage();
        b.terrainSpline.advance(elapsed);
        b.waterSurface.advance(elapsed);
        b.buildTerrain(elapsed);
        if(b.terrainCancel.stop_requested()) return;
        if(b.terrainLod==0) b.trafficScenery=b.buildTrafficScenery(*b.trees);
        if(b.terrainLod==0 && b.lastRanges.trees_m>0 && !b.terrainVertices().empty()) {
            b.selectGrass({b.gridCenter.x,b.gridCenter.y,0},{},true);
            // Copy the multi-megabyte snapshot off the presentation thread.
            if(!b.terrainCancel.stop_requested()) b.readyGrass=b.grassCaches;
        } else b.readyGrass={};
    });
} catch(const std::exception& e) {
    terrainJobFailed(e.what());
}

void EngineScene::terrainJobFailed(const char* reason) {
    // Don't publish partially rebuilt indices or reuse scratch state from
    // a failed job. The current terrain remains live during the backoff.
    std::cerr<<"[terrain] Background build failed; retrying: "<<reason<<'\n';
    terrainBack.reset();
    terrainElapsed=0;
    terrainMeshDirty=true;
    terrainRetry=std::chrono::steady_clock::now()+std::chrono::seconds(2);
}

// A skyline delivery can change a distant neighbourhood without changing
// the cached view. Compare generated data,
// since neighbouring tiles can also affect the design of existing houses.
void EngineScene::invalidateChangedBuildings(const EngineScene& next) {
    if(selectedTerrain!=terrainGeneration) return;
    const auto invalidate=[&](const BuildingPatch& patch) {
        if(buildingPatchVisible(patch)) selectedTerrain=~std::uint64_t{};
    };
    const auto same=[](const auto& a,size_t i,const auto& b,size_t j,size_t n) {
        return !n || std::memcmp(a.data()+i,b.data()+j,n*sizeof(Instance))==0;
    };
    // Both patch lists follow the same fixed skyline slot order. Check
    // both sides on replacement, including an old patch leaving the view.
    auto old=buildingPatches.begin();
    for(const auto& p:next.buildingPatches) {
        if(selectedTerrain!=terrainGeneration) return;
        const auto slot=world::skylineSlot(p.key);
        while(old!=buildingPatches.end() && world::skylineSlot(old->key)<slot)
            invalidate(*old++);
        if(old!=buildingPatches.end() && old->key==p.key) {
            const auto& prior=*old++;
            if(prior.houseCount==p.houseCount && prior.towerCount==p.towerCount &&
               same(houses,prior.firstHouse,next.houses,p.firstHouse,p.houseCount) &&
               same(towers,prior.firstTower,next.towers,p.firstTower,p.towerCount)) continue;
            invalidate(prior);
        }
        invalidate(p);
    }
    while(old!=buildingPatches.end()) invalidate(*old++);
}

void EngineScene::publishTerrain() {
    auto& b=*terrainBack;
    if(b.terrainCancel.stop_requested() || b.terrainEpoch!=terrainEpoch || b.terrainLod!=terrainLod ||
       !coversObserver(b.terrainCenter,terrainCenter,terrainLod) ||
       (b.flightShift!=FlightShift::none && b.flightShift!=flightShift)) {
        terrainMeshDirty=true;
        return;
    }
    // A useful intermediate snapshot must not consume the latest request.
    if(b.terrainCenter!=terrainCenter) terrainMeshDirty=true;
    if(b.flightShift!=FlightShift::none) {
        // Reproject the current eye, not the one at job submission.
        const bool dirty=terrainMeshDirty;
        changeFlightFrame(b.flightFrame);
        terrainMeshDirty=dirty;
        b.terrainEpoch=terrainEpoch;
        b.flightShift=flightShift=FlightShift::none;
    }
    barrierCenter.reset();
    if(b.terrainJob==TerrainJob::buildings) invalidateChangedBuildings(b);
    else selectedTerrain=~std::uint64_t{};
    if(b.terrainJob==TerrainJob::furniture) {
        trafficScenery.reset();
        roadSigns.swap(b.roadSigns);
        std::swap(crossingSites,b.crossingSites);
        barriers.clear();
        return;
    }
    std::swap(houses,b.houses);
    std::swap(towers,b.towers);
    std::swap(buildingPatches,b.buildingPatches);
    trafficScenery.swap(b.trafficScenery);
    generatedBuildings_m=b.generatedBuildings_m;
    if(b.terrainJob==TerrainJob::buildings) return;
    blendElapsed=0;
    // Install geometry, wheel contact data and supported scenery together.
    // The old vectors go back to the worker for storage reuse.
    const float before=groundHeight(truckPosition(),nullptr);
    std::swap(terrainStorage,b.terrainStorage);
    nativeTerrain=std::move(b.nativeTerrain);
    std::swap(terrainGrid,b.terrainGrid);
    std::swap(surfaceHeights,b.surfaceHeights);
    std::swap(terrainSpline,b.terrainSpline);
    std::swap(waterSurface,b.waterSurface);
    // Publish only the source tiles for which this mesh was built.
    for(size_t i=0;i<mapWindow.size();++i)
        if(b.sourceMaps[i]==sourceMaps[i]) mapWindow[i]=b.mapWindow[i];
    for(size_t i=0;i<horizonWindow.size();++i)
        if(b.sourceHorizon[i]==sourceHorizon[i]) horizonWindow[i]=b.horizonWindow[i];
    invalidateBed();
    std::swap(roadGrade,b.roadGrade);
    std::swap(trees,b.trees);
    std::swap(treePatches,b.treePatches);
    roadSigns.swap(b.roadSigns);
    std::swap(crossingSites,b.crossingSites);
    grassCaches.swap(b.readyGrass);
    terrainCells=b.terrainCells;
    innerCells=b.innerCells;
    middleCells=b.middleCells;
    terrainSpacing=b.terrainSpacing;
    outerSpacing=b.outerSpacing;
    horizonSpacing=b.horizonSpacing;
    gridCenter=b.gridCenter;
    meshOrigin=b.meshOrigin;
    tileWidth_m=b.tileWidth_m;
    generatedTrees_m=b.generatedTrees_m;
    barriers.clear();
    terrainFullRevision=++terrainGeneration;
    carryTruck(before);
}

void EngineScene::buildTerrain(float frameSeconds) {
    using Patch=terrain::Spline;
    if(terrainRetry!=std::chrono::steady_clock::time_point{}) {
        if(std::chrono::steady_clock::now()<terrainRetry) return;
        try {
            enableTerrainWorker();
            terrainRetry={};
        } catch(const std::exception& e) {
            terrainJobFailed(e.what());
            return;
        }
    }
    if(terrainWork.valid()) {
        terrainElapsed+=std::max(0.f,frameSeconds);
        if(terrainWork.wait_for(std::chrono::seconds(0))!=std::future_status::ready) return;
        try {
            terrainWork.get();
        } catch(const std::exception& e) {
            terrainJobFailed(e.what());
            return;
        } catch(...) {
            terrainJobFailed("unknown exception");
            return;
        }
        publishTerrain();
        frameSeconds=terrainElapsed;
        terrainElapsed=0;
    }
    // A vertical ascent may not cross a single map tile. Refresh shoreline
    // cuts through their fade, not the terrain lattice on every camera frame.
    const auto preload=preloadPosition();
    const float h=std::abs(preload.z)/unitsPerMeter;
    const float radius=localRadius/unitsPerMeter;
    const float fineRadius=terrainDetail.fine_m();
    const auto regional=terrain::Lod::regional(radius);
    const bool localPatch=terrainCenter && terrainCenter->zoom==world::StreamPolicy{}.localZoom && terrainLod==0;
    const int altitudeBand=int(std::min(h,localPatch ? fineRadius : 1800.f)/150)+
        int(localPatch && h>=fineRadius);
    if(terrainCenter && terrainAltitudeBand!=altitudeBand) {
        terrainAltitudeBand=altitudeBand;
        terrainMeshDirty=true;
    }
    constexpr float snap=Patch::snap_m*unitsPerMeter;
    const Vector2 centre{std::round(preload.x/snap)*snap,std::round(preload.y/snap)*snap};
    if(localPatch && (centre.x!=gridCenter.x || centre.y!=gridCenter.y)) terrainMeshDirty=true;
    if(terrainBack && flightShift!=FlightShift::none) terrainMeshDirty=true;
    if(terrainBack && (terrainMeshDirty || buildingsDirty)) {
        const bool footprints=!terrainMeshDirty && !terrainGrid.empty() && terrainLod<2;
        submitTerrain(frameSeconds,footprints ? TerrainJob::buildings : TerrainJob::full);
        return;
    }
    if(buildingsDirty && !terrainMeshDirty && !terrainGrid.empty() && terrainLod<2) {
        houses.clear();
        towers.clear();
        buildMapObjects(true);
        selectedTerrain=~std::uint64_t{};
    }
    buildingsDirty=false;
    if((terrainSpline.moving() || waterSurface.moving()) && !terrainVertices().empty()) {
        // A route job reads the published vertex buffer only while
        // extracting its ground facets. Defer mutation during that lease.
        if(terrainStorage.use_count()>1) {blendElapsed+=std::max(0.f,frameSeconds);return;}
        // Blend the streamed datum at a fixed budget, not once per present.
        // Keep contact, mesh and supported objects on the same blend tick.
        if(terrainBack && frameSeconds>=0) {
            blendElapsed+=frameSeconds;
            if(blendElapsed<1.f/25) return;
            frameSeconds=std::exchange(blendElapsed,0.f);
        }
        const auto truckPoint=truckPosition();
        const float before=groundHeight(truckPoint,nullptr);
        const bool landMoved=terrainSpline.advance(frameSeconds);
        const bool waterMoved=waterSurface.advance(frameSeconds);
        // Water level changes update only the second instance's attribute.
        if(landMoved || waterMoved) {
            if(!terrainMeshDirty) {
                ++terrainGeneration;
                refreshLocalSurface();
                if(dirtyFirstRow>=dirtyEndRow && !waterMoved) --terrainGeneration;
            }
            // A vertical change of map datum isn't a bump. Carry the
            // supported chassis and hubs together, preserving travel.
            carryTruck(before);
            if(!terrainMeshDirty) {
                if(waterMoved) {
                    // A lake may extend right across both LOD boundaries.
                    // Update every copy of its corners, even at the horizon.
                    const int row=terrainCells+1;
                    for(int y=0;y<terrainCells;++y) for(int x=0;x<terrainCells;++x) {
                        const int i=y*row+x;
                        auto* v=&(*terrainStorage)[6*(y*terrainCells+x)];
                        for(int k:{i,i+1,i+row+1,i,i+row+1,i+row}) {
                            if(waterSurface.wet(k)) v->material.z=waterSurface.height(k)*unitsPerMeter;
                            ++v;
                        }
                    }
                    terrainFullRevision=terrainGeneration;
                }
                // Move cached scenery by the change in its support height,
                // retaining offsets for elevated parts without respawning it.
                if(landMoved) {
                    barrierCenter.reset();
                    const auto lift=[&](std::span<Instance> items) {
                        for(auto& instance:items) {
                            auto& p=instance.positionAngle;
                            const float x=(p.x-gridCenter.x)/terrainSpacing,y=(p.y-gridCenter.y)/terrainSpacing;
                            if(std::abs(x)>=innerCells || std::abs(y)>=innerCells) continue;
                            p.z+=terrainSpline.sample(x,y,0,true);
                        }
                    };
                    for(const auto& patch:buildingPatches) {
                        const float reach=innerCells*terrainSpacing+patch.radius;
                        if(std::abs(patch.center.x-gridCenter.x)>reach ||
                           std::abs(patch.center.y-gridCenter.y)>reach) continue;
                        lift(std::span(houses).subspan(patch.firstHouse,patch.houseCount));
                        lift(std::span(towers).subspan(patch.firstTower,patch.towerCount));
                    }
                    for(auto& patch:treePatches) {
                        const float reach=innerCells*terrainSpacing+patch.radius;
                        if(std::abs(patch.center.x-gridCenter.x)>reach ||
                           std::abs(patch.center.y-gridCenter.y)>reach) continue;
                        lift(std::span(*trees).subspan(patch.first,patch.count));
                        patch.updateBounds(*trees);
                    }
                }
                if(landMoved && !terrainSpline.moving()) {
                    // Re-seat crossing gates and signs after a terrain blend.
                    if(terrainBack) {
                        submitTerrain(0,TerrainJob::furniture);
                        return;
                    }
                    barrierCenter.reset();
                    buildRouteFurniture();
                }
            }
        }
    }
    if(!terrainMeshDirty) return;
    terrainFullRevision=++terrainGeneration;
    meshOrigin=terrainCenter;
    nativeTerrain.reset();
    trees->clear();
    treePatches.clear();
    buildingPatches.clear();
    houses.clear();
    towers.clear();
    roadSigns.clear();
    crossingSites.clear();
    trafficScenery.reset();
    barriers.clear();
    barrierCenter.reset();
    terrainMeshDirty = false;
    clearTerrainStorage();
    terrainGrid.clear();
    if(!localPatch) {
        terrainSpline.clear();
        waterSurface.clear();
    }
    if (!terrainCenter || terrainCenter->zoom < 2) return;
    // The vector service and elevation service are independent. If the DEM
    // lags, keep the real coastline on a level surface, not a stand-in canal.
    const bool surveyed=terrainReferenceSet || coarseDockHeight.has_value();
    if (!localPatch && (!surveyed || terrainTiles.empty()) &&
        std::ranges::none_of(mapWindow,[](const auto& m){return bool(m);}) &&
        std::ranges::none_of(horizonWindow,[](const auto& m){return bool(m);})) return;

    // One continuous ENU grid: each vertex samples the finest available source.
    // Shared vertices prevent cracks and overlapping surfaces at LOD boundaries.
    const auto middle = world::tileCenter(*terrainCenter);
    const auto local = terrainFrame().toLocal(middle);
    const auto east = terrainFrame().toLocal(world::tileCoordinate(*terrainCenter, 1, .5));
    const float width = 2 * std::hypot(east.east_m-local.east_m, east.north_m-local.north_m);
    // Keep the vertex budget bounded. Both transitions fall on the
    // projection lattice, regardless of latitude or the available DEMs.
    terrainCells = localPatch ? 2*(terrainDetail.inner()+terrainDetail.middle()+terrainDetail.outer()) :
                   terrainLod == 0 ? 192 : 96;
    tileWidth_m=width;
    const auto previousCenter=gridCenter;
    gridCenter=localPatch ? centre : Vector2{local.east_m*unitsPerMeter,local.north_m*unitsPerMeter};
    const int inner=innerCells=localPatch ? terrainDetail.inner() : terrainCells/6;
    middleCells=localPatch ? terrainDetail.middle() : inner;
    const float innerSpan=(localPatch ? inner*Patch::spacing_m : 1.8f*width)*unitsPerMeter;
    terrainSpacing=innerSpan/inner;
    const float outerSpan=world::StreamPolicy::halfSpanTiles*width*unitsPerMeter;
    const float middleSpan=std::max(.5f*(innerSpan+outerSpan),innerSpan+middleCells*terrainSpacing);
    outerSpacing=(middleSpan-innerSpan)/middleCells;
    const float end=world::StreamPolicy::horizonHalfSpan*width*unitsPerMeter;
    horizonSpacing=(end-middleSpan)/(terrainCells/2-inner-middleCells);
    const auto offset=[&](int i) {
        const int index=i-terrainCells/2;
        const int nearIndex=std::clamp(index,-inner,inner);
        const int middleIndex=std::clamp(index-nearIndex,-middleCells,middleCells);
        return nearIndex*terrainSpacing+middleIndex*outerSpacing+
               (index-nearIndex-middleIndex)*horizonSpacing;
    };
    const int row = terrainCells + 1;
    terrainGrid.resize(row * row);
    std::vector<Vector2> atlas(row*row);
    std::vector<float> depths(row*row);
    using Water=terrain::WaterSurface;
    const bool levelWater=terrainCenter->zoom==world::StreamPolicy{}.localZoom;
    const auto previousMaps=mapWindow;
    mapWindow=sourceMaps;
    std::vector<Water::Sample> hydro(levelWater ? row*row : 0);
    (*terrainStorage).reserve(6 * terrainCells * terrainCells);
    // Until the dock detail arrives, use the parent at the same coordinate
    // instead of letting unordered tile arrival move the entire landscape.
    const float datum = terrainDatum_m();
    const auto point = [&](int x, int y) {
        return Vector3{gridCenter.x + offset(x), gridCenter.y + offset(y),
                       terrainGrid[y * row + x]};
    };
    // Sample the smooth ENU -> Mercator transform on an 8-cell lattice.
    // Elevations remain sampled at every vertex; no geodetic solve per vertex.
    constexpr int step=8;
    // Retain enough tile bits for both wrapping GPU atlases (8x8 z13
    // and 8x8 z11). UVs remain in z13 tile units, including at the seam.
    constexpr int fineMask=world::StreamPolicy::horizonSpan*16-1;
    const int side = world::tileSide(terrainCenter->zoom);
    for (int y=0;y<=terrainCells;y+=step) {
        for (int x=0;x<=terrainCells;x+=step) {
            const auto geo = locationAt(point(x,y));
            auto key = world::tileFor(geo, terrainCenter->zoom);
            // Unwrap across tile boundaries before interpolation, including
            // the antimeridian. Wrap only when addressing the GPU atlas.
            const auto frac = world::tileUv(key,geo);
            int offset = key.x-terrainCenter->x;
            if (offset > side/2) offset -= side;
            if (offset < -side/2) offset += side;
            atlas[y*row+x] = {float((terrainCenter->x&fineMask)+offset+frac[0])*.25f,
                              float((terrainCenter->y&fineMask)+key.y-terrainCenter->y+frac[1])*.25f};
        }
    }
    bool fineVisible=false;
    const auto elevationAt=[&](Vector2 uv,int& quality,float* depth,float dx,float dy) {
        const int ix=int(std::floor(4*uv.x)), iy=int(std::floor(4*uv.y));
        world::TileKey key{terrainCenter->zoom, ((terrainCenter->x&~fineMask)+ix+side)%side,
                           std::clamp((terrainCenter->y&~fineMask)+iy,0,side-1)};
        const world::TileKey parent{key.zoom-2,key.x/4,key.y/4};
        const float u=uv.x-std::floor(uv.x),v=uv.y-std::floor(uv.y);
        const bool local=key.zoom==world::StreamPolicy{}.localZoom;
        if(depth && local)
            *depth=world::sounding(depthWindow,mapWindow,parent,u,v,4*width/world::MapTile::side).meters;
        if(!surveyed) return terrainBase_m;
        const auto sample=[&](world::TileKey k,float u,float v) {
            const auto it=terrainTiles.find(k);
            return it==terrainTiles.end() ? world::missingElevation : it->second->sample(u,v);
        };
        const float fx=4*uv.x-ix,fy=4*uv.y-iy;
        float height=sample(key,fx,fy);
        quality=std::isfinite(height) ? Water::fine : Water::parent;
        if(!std::isfinite(height)) height=sample(parent,u,v);
        else if(local) {
            // A fine DEM can disagree with the fallback by tens of metres.
            // At a missing neighbour, ease the difference out over the last
            // six knots. Do not blur a seam between two loaded fine tiles.
            const float edgeX=std::min(fx,1-fx),edgeY=std::min(fy,1-fy);
            const float band=std::min(.15f,6*Patch::spacing_m/width);
            if(std::min(edgeX,edgeY)<band) {
                float fade=1;
                if(edgeX<band) {
                    const int dx=fx<.5f ? -1 : 1;
                    const world::TileKey neighbour{key.zoom,(key.x+dx+side)%side,key.y};
                    if(!std::isfinite(sample(neighbour,dx<0 ? 1.f : 0.f,fy)))
                        fade*=terrain::ElevationBlend::ease(edgeX/band);
                }
                if(edgeY<band) {
                    const int dy=fy<.5f ? -1 : 1;
                    const world::TileKey neighbour{key.zoom,key.x,key.y+dy};
                    if(!std::isfinite(sample(neighbour,fx,dy<0 ? 1.f : 0.f)))
                        fade*=terrain::ElevationBlend::ease(edgeY/band);
                }
                if(fade<1) {
                    const float coarse=sample(parent,u,v);
                    if(std::isfinite(coarse)) height=std::lerp(coarse,height,fade);
                }
            }
        }
        // Negative marine samples are seabed, not the free surface. A
        // below-sea-level inland lake or canal must keep the local DEM.
        if(height<0 && local) {
            const auto& map=mapWindow[world::MapTile::slot(parent)];
            constexpr int dim=world::MapTile::side;
            // A negative sample alone can't distinguish shallow seafloor
            // from low-lying land. Bridge it until the classification
            // arrives, rather than exposing the seabed at the tile edge.
            if(!map || map->key!=parent) {
                const float coarse=sample(parent,u,v);
                height=coarse>=0 ? coarse : world::missingElevation;
            } else if(!map->ocean.empty()) {
                const int x=std::clamp(int(u*dim),0,dim-1),y=std::clamp(int(v*dim),0,dim-1);
                if(map->ocean[y*dim+x]) height=0;
            }
        }
        // The native patch follows the ground footprint. Altitude and FPS
        // must not replace a resident measurement with a parent sample.
        const float x=(gridCenter.x+dx-preload.x)/unitsPerMeter,y=(gridCenter.y+dy-preload.y)/unitsPerMeter;
        float radial=std::hypot(x,y);
        if(localPatch && radial>fineRadius && std::max(std::abs(dx),std::abs(dy))<=innerSpan)
            radial=std::min(radial,terrain::coreDistance_m(dx/unitsPerMeter,dy/unitsPerMeter,0)
                                      +fineRadius-terrain::Lod::core_m);
        if(quality==Water::fine && radial<=fineRadius) fineVisible=true;
        if(local && !std::isfinite(height)) {
            const world::TileKey horizon{key.zoom-4,key.x/16,key.y/16};
            const float coarse=sample(horizon,((parent.x&3)+u)*.25f,((parent.y&3)+v)*.25f);
            // This LOD has no bathymetric classification. Don't
            // reveal the ocean floor while the local tiles stream.
            quality=1;
            height=coarse<0 ? 0 : coarse;
        }
        if(!std::isfinite(height)) quality=0;
        return height-datum;
    };
    for (int y=0;y<=terrainCells;++y) {
        if(terrainCancel.stop_requested()) return;
        for (int x=0;x<=terrainCells;++x) {
            const int left=std::min(x-x%step,terrainCells-step);
            const int top=std::min(y-y%step,terrainCells-step);
            const auto horizontal=[&](int i) {
                return Vector2Lerp(atlas[i],atlas[i+step],float(x-left)/step);
            };
            const auto uv=Vector2Lerp(horizontal(top*row+left),horizontal((top+step)*row+left),float(y-top)/step);
            atlas[y*row+x]=uv;
            const float dx=offset(x),dy=offset(y),reach=localRadius+width*unitsPerMeter;
            const int i=y*row+x;
            int quality=0;
            terrainGrid[i]=elevationAt(uv,quality,dx*dx+dy*dy<=reach*reach ? &depths[i] : nullptr,dx,dy);
            if(levelWater) hydro[i].quality=quality;
        }
    }
    fillTerrainGaps(terrainGrid,row,terrainBase_m);
    const bool native=localPatch && fineVisible && std::ranges::any_of(terrainTiles,[width](const auto& entry) {
        return entry.first.zoom==world::StreamPolicy{}.localZoom && entry.second->samplesPerSide*Patch::spacing_m>=width;
    });
    std::vector<Water::Kind> core;
    if(levelWater) {
        std::vector<float> axis(row);
        for(int i=0;i<row;++i) axis[i]=offset(i)/unitsPerMeter;
        // Read the same unwrapped atlas as the fragment shader. Verify
        // toroidal slot keys: stale tiles must never level unrelated land.
        constexpr int dim=world::MapTile::side;
        const auto surveyAt=[&](Vector2 uv) {
            const int x=(terrainCenter->x&~fineMask)/4+int(std::floor(uv.x));
            const int y=(terrainCenter->y&~fineMask)/4+int(std::floor(uv.y));
            const world::TileKey key{10,((x+8192)%8192)/8,y/8};
            const auto& survey=depthWindow[world::DepthTile::slot(key)];
            return survey && survey->key==key ?
                survey->level(((x&7)+uv.x-std::floor(uv.x))/8,((y&7)+uv.y-std::floor(uv.y))/8) :
                world::missingElevation;
        };
        struct Hit {
            Water::Kind kind=Water::dry;
            bool missing=false,edgeOnly=true;
            bool narrow=false;
        };
        const auto waterIn=[&](Vector2 lo,Vector2 hi,bool horizon) {
            Hit hit;
            const int scale=horizon ? dim/4 : dim;
            // Each bilinear shore lookup can see half a pixel beyond a
            // triangle. Split the footprint at tile boundaries before wrap.
            const bool point=lo.x==hi.x && lo.y==hi.y;
            const float margin=point ? 0.f : .5f;
            const int x0=int(std::floor(lo.x*scale-margin)),x1=int(std::floor(hi.x*scale+margin));
            const int y0=int(std::floor(lo.y*scale-margin)),y1=int(std::floor(hi.y*scale+margin));
            const int span=horizon ? 16 : 4;
            const int tiles=side/span;
            for(int y=y0&~(dim-1);y<=y1;y+=dim) for(int x=x0&~(dim-1);x<=x1;x+=dim) {
                const int px=((terrainCenter->x&~fineMask)/span+x/dim+tiles)%tiles;
                const int py=(terrainCenter->y&~fineMask)/span+y/dim;
                const world::TileKey key{horizon ? 11 : 13,px,py};
                const auto& tile=horizon ? horizonWindow[world::horizonSlot(key)] : mapWindow[world::MapTile::slot(key)];
                if(!tile || tile->key!=key) { hit.missing=true; continue; }
                const int k=tile->waterIn(std::max(0,x0-x),std::max(0,y0-y),
                                          std::min(dim-1,x1-x),std::min(dim-1,y1-y));
                if(k<0) continue;
                if(point) {
                    const int col=k%dim,line=k/dim;
                    hit.edgeOnly=col==0 || line==0 || col==dim-1 || line==dim-1 ||
                        tile->waterSample(col-1,line)<.5f || tile->waterSample(col+1,line)<.5f ||
                        tile->waterSample(col,line-1)<.5f || tile->waterSample(col,line+1)<.5f;
                }
                hit.kind=!tile->ocean.empty() && tile->ocean[k] ? Water::sea :
                         !tile->flowing.empty() && tile->flowing[k] ? Water::river : Water::lake;
                if(hit.kind==Water::river) hit.narrow=!tile->wideChannel(k%dim,k/dim,width*span/dim);
                return hit;
            }
            return hit;
        };
        const float cutoff=localRadius/unitsPerMeter;
        core.resize(row*row);
        for(int y=0;y<row;++y) for(int x=0;x<row;++x) {
            const int i=y*row+x;
            const float dx=axis[x],dy=axis[y];
            auto& p=hydro[i];
            p.z=terrainGrid[i];
            const bool far=dx*dx+dy*dy>cutoff*cutoff;
            auto hit=waterIn(atlas[i],atlas[i],far);
            // The shader uses the horizon mask even at the eye until
            // the matching local tile is ready. Do not expose seabed.
            if(!far && hit.missing) hit=waterIn(atlas[i],atlas[i],true);
            p.edgeOnly=hit.edgeOnly;
            if(hit.missing) p.quality=0;
            core[i]=p.kind=hit.narrow ? Water::stream : hit.kind;
            if(surveyed && p.kind==Water::lake) p.level_m=surveyAt(atlas[i]);
            if(p.kind!=Water::dry && p.quality) p.quality+=Water::wetBonus;
            p.berth=renderWorkshop && std::abs(dx+gridCenter.x/unitsPerMeter-boatDatumX())<16 &&
                     std::abs(dy+gridCenter.y/unitsPerMeter)<16;
        }
        // Every triangle shaded as broad water needs constrained corners.
        // Include both masks throughout the shader's radial cross-fade.
        const float slack=localPatch ? Patch::snap_m : width;
        for(int y=0;y<terrainCells;++y) for(int x=0;x<terrainCells;++x) {
            const int i=y*row+x;
            auto kind=std::max({core[i],core[i+1],core[i+row],core[i+row+1]});
            if(kind==Water::dry) {
                Vector2 lo=atlas[i],hi=lo;
                for(int k:{i+1,i+row,i+row+1}) {
                    lo=Vector2Min(lo,atlas[k]);
                    hi=Vector2Max(hi,atlas[k]);
                }
                const float nearest=std::hypot(std::min(std::abs(axis[x]),std::abs(axis[x+1])),
                                               std::min(std::abs(axis[y]),std::abs(axis[y+1])));
                const float reach=slack+std::hypot(axis[x+1]-axis[x],axis[y+1]-axis[y]);
                Hit hit;
                if(nearest<=cutoff+slack) hit=waterIn(lo,hi,false);
                if(hit.kind==Water::dry && (hit.missing || nearest+reach>=regional.start))
                    hit=waterIn(lo,hi,true);
                kind=hit.narrow ? Water::stream : hit.kind;
                if(kind==Water::dry) {
                    hydro[i].dryQuad=true;
                    continue;
                }
            }
            for(int k:{i,i+1,i+row,i+row+1}) if(core[k]==Water::dry)
                hydro[k].kind=std::max(hydro[k].kind,kind);
        }
        waterSurface.solve(hydro,axis,-datum,hall.yardHeight_m(),
            int(std::round((gridCenter.x-previousCenter.x)/terrainSpacing)),
            int(std::round((gridCenter.y-previousCenter.y)/terrainSpacing)),localPatch && frameSeconds>=0 && !native,&depths);
    } else waterSurface.clear();
    if(mapWindow!=previousMaps) {
        invalidateGrass(previousMaps,mapWindow,false);
        invalidateBed();
    }
    for (int y=0;y<=terrainCells;++y) {
        for (int x=0;x<=terrainCells;++x) {
            const auto p=point(x,y);
            const float z=terrainGrid[y*row+x]-waterSurface.mouthCut(y*row+x);
            // The ground, including the apron, never takes its elevation
            // from a water level. The second layer shares only its XY grid.
            const float dx = p.x / unitsPerMeter, dy = p.y / unitsPerMeter;
            const float extent = std::max(std::abs(dx),std::abs(dy));
            const float flat = 32.f+(localPatch ? 4*Patch::spacing_m : terrainSpacing/unitsPerMeter);
            const float blend = renderWorkshop ? std::clamp((extent-flat)/60.f,0.f,1.f) : 1.f;
            const int i=y*row+x;
            terrainGrid[i]=std::lerp(hall.yardHeight_m(),z,blend)*unitsPerMeter;
        }
    }
    if(levelWater && waterSurface.active()) {
        waterSurface.spill(core,hydro,terrainGrid,row,unitsPerMeter,[&](int i,int j,float level) {
            // Check intervening DEM pixels too: a levee narrower than the
            // ten-metre mesh pitch must still isolate a lower depression.
            const float dx=offset(j%row)-offset(i%row),dy=offset(j/row)-offset(i/row);
            const float length=std::hypot(dx,dy)/unitsPerMeter;
            if(length>100.f) return false; // no dry-land extrapolation in the horizon LOD
            const int steps=int(std::ceil(length/std::max(1.f,width/512)));
            for(int k=1;k<steps;++k) {
                const float f=float(k)/steps;
                int quality=0;
                const float z=elevationAt(Vector2Lerp(atlas[i],atlas[j],f),quality,nullptr,
                    offset(i%row)+f*dx,offset(i/row)+f*dy);
                if(quality<Water::parent || z>=level) return false;
            }
            return true;
        });
    }
    // Index the routes without editing any spline inputs. Both contact
    // and mesh sample the bank after interpolation, even during a blend.
    auto grade=std::make_shared<terrain::RoadGrade>();
    std::vector<float> gradeAxis(row);
    for(int i=0;i<row;++i) gradeAxis[i]=offset(i);
    grade->build(mapWindow,*terrainCenter,atlas,gradeAxis,[&](int i) {
        const auto p=point(i%row,i/row);
        return renderWorkshop && std::max(std::abs(p.x),std::abs(p.y))<40*unitsPerMeter;
    },{},unitsPerMeter,&terrainFrame(),gridCenter);
    if(terrainCancel.stop_requested()) return;
    grade->findValleys(terrainGrid,false);
    roadGrade=std::move(grade);
    // The local zoom can still be in transit LOD or viewed from several
    // kilometres up. Coarse triangles carry the map, never a bed cut.
    std::vector<uint32_t> parts(row*row);
    if(waterSurface.active())
        for(int i=0;i<row*row;++i) parts[i]=uint32_t(waterSurface.spills(i));
    if(localPatch) {
        // The entire fine envelope, including its snap guard, fits inside
        // the uniform inner band. Pack once for all six copies of a knot.
        const int first=terrainCells/2-inner,span=2*inner+1;
        world::BedCache bedCache;
        BedLattice bed(span,span);
        for(int y=0;y<span;++y) {
            if(terrainCancel.stop_requested()) return;
            for(int x=0;x<span;++x) {
                const int k=(first+y)*row+first+x;
                const auto p=point(first+x,first+y);
                const float detail=shoreDetailAt(p);
                bed.set(y*span+x,p.z,detail>0 ? bedDrop(p,atlas[k],bedCache) : std::nullopt,
                        waterSurface.spills(k),detail);
            }
        }
        for(int y=0;y<span;++y) for(int x=0;x<span;++x)
            parts[(first+y)*row+first+x]=bed.part(y*span+x);
    }
    for (int y = 0; y < terrainCells; ++y) {
        for (int x = 0; x < terrainCells; ++x) {
            const auto a = point(x,y), b = point(x+1,y), c = point(x+1,y+1), d = point(x,y+1);
            const int i = y*row+x;
            auto vertex = (*terrainStorage).size();
            quad((*terrainStorage),a,b,c,d,{0,0,0,-8});
            for (int j : {i,i+1,i+row+1,i,i+row+1,i+row}) {
                (*terrainStorage)[vertex].part=parts[j];
                (*terrainStorage)[vertex++].material = {atlas[j].x,atlas[j].y,
                    waterSurface.wet(j) ? waterSurface.height(j)*unitsPerMeter : noWaterPlane,
                    -8-std::min(depths[j],100.f)};
            }
        }
    }
    if(localPatch) {
        const int mid=terrainCells/2;
        const float knot=terrainSpacing;
        terrainSpline.retarget(int(std::round(gridCenter.x/knot)),int(std::round(gridCenter.y/knot)),
            [&](int i,int j){
                const int k=(mid+j)*row+mid+i;
                return terrainGrid[k];
            },frameSeconds>=0 && !native,inner,[&](int i,int j) {
                // A cubic average with a higher dry neighbour can undo the
                // entire mouth cut on a one- or two-pixel tributary.
                return waterSurface.mouthCut((mid+j)*row+mid+i)>0;
            });
        refreshLocalSurface();
    }
    if(terrainCancel.stop_requested()) return;
    if(native) buildNativeTerrain(fineRadius*unitsPerMeter);
    if(terrainCancel.stop_requested()) return;
    if (terrainLod < 2) {
        generatedTrees_m=lastRanges.trees_m;
        generatedBuildings_m=lastRanges.buildings_m;
        buildMapObjects();
        if(!terrainCancel.stop_requested()) buildRouteFurniture();
    }
}

void EngineScene::TreePatch::updateBounds(std::span<const Instance> trees) {
    const auto root=[](const Instance& tree) {
        const auto p=tree.positionAngle;
        return Vector3{p.x,p.y,p.z};
    };
    Vector3 lo=root(trees[first]),hi=lo;
    float reach=0;
    for(const auto& item:trees.subspan(first,count)) {
        lo=Vector3Min(lo,root(item));
        hi=Vector3Max(hi,root(item));
        reach=std::max(reach,item.sizeTint.z+item.sizeTint.x);
    }
    center=Vector3Lerp(lo,hi,.5f);
    radius=.5f*Vector3Distance(lo,hi)+reach;
}

void EngineScene::buildMapObjects(bool buildingsOnly) {
    barrierCenter.reset();
    buildingPatches.clear();
    constexpr int side = world::MapTile::side;
    const float parentWidth=4*tileWidth_m;
    // Don't scan woodland or generate houses across the entire horizon
    // when the independent scenery settings only enable nearby instances.
    const auto extent=[&](float range) {
        return range>0 ? std::min(localRadius/unitsPerMeter,range)+.75f*tileWidth_m : 0.f;
    };
    const view_settings::Scenery budget{generatedTrees_m,0,generatedBuildings_m};
    const float treeRadius=buildingsOnly ? 0.f : extent(budget.treeBudget());
    const float buildingRadius=generatedBuildings_m>0 ?
        std::min(buildingRadiusLimit()/unitsPerMeter,budget.buildingBudget())+.75f*tileWidth_m : 0.f;
    architecture::Neighbourhoods neighbourhoods(mapWindow,buildingWindow,buildingRadius>0 ? parentWidth : 0,skylineWindow);
    const Vector2 center=gridCenter;
    // Exactly one owner per z13 tile. Fine footprints may beat their
    // shoreline to the camera; don't wait for the other HTTP response.
    std::array<world::MapData,std::tuple_size_v<world::SkylineWindow>> sources{};
    for(size_t i=0;i<sources.size();++i) sources[i]=skylineWindow[i].parent;
    for(const auto& map:mapWindow) if(map) sources[world::skylineSlot(map->key)]=map;
    const auto includeChild=[&](const world::MapData& child) {
        if(!child || child->buildings.empty()) return;
        const auto key=child->key;
        const world::TileKey parent{key.zoom-1,key.x/2,key.y/2};
        auto& source=sources[world::skylineSlot(parent)];
        if(!source) source=std::make_shared<world::MapTile>(world::MapTile{.key=parent,.cover={}});
    };
    for(const auto& child:buildingWindow) includeChild(child);
    for(const auto& slot:skylineWindow) for(const auto& child:slot.children) includeChild(child);
    for (const auto& map : sources) {
        if(terrainCancel.stop_requested()) return;
        if (!map) continue;
        const bool local=mapWindow[world::MapTile::slot(map->key)]==map && !map->cover.empty();
        const size_t firstHouse=houses.size(),firstTower=towers.size();
        Vector3 lo{},hi{};
        const auto corner = [&](float u,float v) {
            const auto p = terrainFrame().toLocal(world::tileCoordinate(map->key,u,v));
            return meters(p.east_m,p.north_m,0);
        };
        const auto nw=corner(0,0), ne=corner(1,0), sw=corner(0,1), se=corner(1,1);
        const auto middle=Vector3Lerp(nw,se,.5f);
        const float nearest=std::hypot(middle.x-center.x,middle.y-center.y)/unitsPerMeter-.75f*parentWidth;
        if (nearest>std::max(treeRadius,buildingRadius)) continue;
        const auto site=world::tileCenter(map->key);
        const auto climate=foliage::climateAt(site);
        const auto region=architecture::regionAt(site);
        const float datum=terrainDatum_m();
        auto place = [&](float u,float v, const world::MapTile::Building* house, unsigned seed,float bank=0) {
            auto p = Vector3Lerp(Vector3Lerp(nw,ne,u),Vector3Lerp(sw,se,u),v);
            const float dx=(p.x-center.x)/unitsPerMeter, dy=(p.y-center.y)/unitsPerMeter;
            const float d2=dx*dx+dy*dy;
            const float radius=house ? buildingRadius : treeRadius;
            if (radius<=0 || d2>radius*radius) return;
            if (!remoteFlight() && !sailingFrame) {
                const float margin=house ? .5f*parentWidth*std::hypot(house->length,house->width) : 4.f;
                if(hall.rampFootprint(p.x/unitsPerMeter,p.y/unitsPerMeter,margin)) return;
                if (p.x>(hall.aft_m-margin)*unitsPerMeter && p.x<(hall.fore_m+margin)*unitsPerMeter &&
                    std::abs(p.y)<(hall.halfWidth_m+margin)*unitsPerMeter) return;
            }
            // A building stands on the rendered triangles. The smoother
            // wheel surface varies with camera distance, changing otherwise
            // identical footprints every time a skyline tile arrives.
            const auto bed=house && nativeTerrain ? nativeTerrain->surface(p.x,p.y) : std::nullopt;
            p.z=bed ? *bed : groundHeight(p,nullptr);
            // Choose from the measured target, not a transient height
            // while a late DEM is easing into the wheel-contact mesh.
            const float z=terrainSpline.sample((p.x-gridCenter.x)/terrainSpacing,
                (p.y-gridCenter.y)/terrainSpacing,p.z,false,true);
            const float elevation=datum+z/unitsPerMeter;
            if (house) {
                const auto district=local ? neighbourhoods.sample(map->key,u,v) : architecture::District{};
                const auto style=architecture::design(region,climate,elevation,district,*house,parentWidth,seed);
                auto& buildings=style.tower ? towers : houses;
                // Run the ridge along the longer axis without changing the footprint.
                float x=house->length,y=house->width,angle=house->angle;
                if(y>x) { std::swap(x,y); angle+=.25f*tau; }
                // Parts can share a centre and footprint but have different
                // heights. Keep that distinction in the common inset seed
                // even though the basement uses Z for its own depth.
                const float height=style.height-house->bottom;
                const unsigned facadeSeed=seed^world::mixBits(std::bit_cast<unsigned>(height));
                buildings.push_back({{p.x,p.y,p.z+house->bottom*unitsPerMeter,angle},
                    {x*parentWidth*.5f*unitsPerMeter,y*parentWidth*.5f*unitsPerMeter,
                     height*unitsPerMeter,style.identity(facadeSeed,house->bottom>0)}});
                const float pad=.6f*(x+y)*parentWidth*unitsPerMeter;
                const auto lower=Vector3Subtract(p,{pad,pad,pad});
                const auto upper=Vector3Add(p,{pad,pad,style.height*unitsPerMeter});
                const bool first=houses.size()+towers.size()==firstHouse+firstTower+1;
                lo=first ? lower : Vector3Min(lo,lower);
                hi=first ? upper : Vector3Max(hi,upper);
            } else {
                // Thin scrub at the snow line and favour oasis vegetation
                // over dense woodland in desert interiors. Use the same
                // stable draw at all mesh and card distances.
                const float barren=std::max(foliage::ramp(1.38f*climate.highEnd,1.76f*climate.highEnd,elevation),
                                            .87f*climate.aridity*(1-bank));
                if(float(world::mixBits(seed+19)>>8)<barren*16777216.f) return;
                const auto species=foliage::choose(climate,elevation,seed,bank);
                // Only water-tolerant roots can occupy the gravel fringe.
                if(bank>=1 && species!=foliage::willow && species!=foliage::alder &&
                   species!=foliage::mangrove) return;
                const auto form=foliage::forms[species];
                const auto variety=world::mixBits(seed^0xb124da91u);
                const int asset=species+foliage::count*(variety%foliage::variants);
                const float h=(foliage::baseHeight_m+foliage::heightSpread_m*float(variety>>16)/65535.f)
                              *unitsPerMeter*form.height;
                // Integer atlas index and fractional tint share the old
                // variation float, including on the distant card fast path.
                const float identity=float(asset)+.05f+.9f*float((seed>>8)%101)/100;
                trees->push_back({{p.x,p.y,p.z,float(seed%360)*DEG2RAD},
                                 {h*form.width,h*form.width,h,identity}});
            }
        };
        const auto seed = world::mixBits(unsigned(map->key.y*8192+map->key.x));
        if (buildingRadius>0 && nearest<=buildingRadius) {
            architecture::forBuildings(map->key,buildingWindow,[&](const auto& b) {
                const int cell=int(b.u*4096)+4096*int(b.v*4096);
                if (!local || world::waterCoverage(mapWindow,*map,b.u*side,b.v*side)<.5f)
                    place(b.u,b.v,&b,world::mixBits(seed+cell));
            },skylineWindow[world::skylineSlot(map->key)],map.get());
            if(houses.size()!=firstHouse || towers.size()!=firstTower)
                buildingPatches.push_back({map->key,firstHouse,firstTower,houses.size()-firstHouse,
                    towers.size()-firstTower,Vector3Lerp(lo,hi,.5f),.5f*Vector3Distance(lo,hi)+5*unitsPerMeter});
        }
        if (!local || treeRadius<=0 || nearest>treeRadius) continue;
        // Same jittered 2x2-cell placement at all distances. Group by
        // 64x64 cells so the camera can reject up to 1024 trees at once.
        constexpr int patch=64;
        static_assert(side%patch==0);
        for (int by=0;by<side;by+=patch) for (int bx=0;bx<side;bx+=patch) {
            const float u=float(bx+patch/2)/side,v=float(by+patch/2)/side;
            const auto mid=Vector3Lerp(Vector3Lerp(nw,ne,u),Vector3Lerp(sw,se,u),v);
            const float reach=(treeRadius+.75f*parentWidth*patch/side)*unitsPerMeter;
            if(Vector2DistanceSqr(center,{mid.x,mid.y})>reach*reach) continue;
            const auto first=trees->size();
            for (int y=by;y<by+patch;y+=2) for (int x=bx;x<bx+patch;x+=2) {
                const auto bits=world::mixBits(seed+y*side+x);
                const int px=x+int(bits&1), py=y+int((bits>>1)&1);
                const auto cover=map->cover[py*side+px];
                if (cover!=world::MapTile::trees && !(cover==world::MapTile::grass && (bits&240)==0)) continue;
                if (map->nearRoute(px,py)) continue;
                const auto jitter=[](unsigned value){return .25f+.5f*float(value&255)/255.f;};
                float tx=px+jitter(bits>>16), ty=py+jitter(bits>>24);
                float bank=(world::waterCoverage(mapWindow,*map,tx,ty)-.5f)*63;
                // The quarter-cell inset plus gravel exclusion otherwise
                // keeps every trunk several metres beyond a boat's reach.
                // On wooded banks sample the whole source cell, staying
                // on the dry side of the same contour the hull tests.
                if(cover==world::MapTile::trees && bank>-31) {
                    tx=px+((bits>>16&255)+.5f)/256.f;
                    ty=py+((bits>>24)+.5f)/256.f;
                    bank=(world::waterCoverage(mapWindow,*map,tx,ty)-.5f)*63;
                }
                if(bank<0 && (cover==world::MapTile::trees || Mud::gravelFraction(bank)<.5f))
                    place(tx/side,ty/side,nullptr,bits,foliage::ramp(-30,-11,bank));
            }
            if (trees->size()==first) continue;
            treePatches.push_back({first,trees->size()-first,{},0});
            treePatches.back().updateBounds(*trees);
        }
    }
}

#include "render/trees.inl"
#include "render/leaf_fall.inl"
#include "traffic_signs.inl"
#include "level_crossings.inl"

void EngineScene::buildRouteFurniture() {
    buildLevelCrossings();
    buildSigns();
}

EngineScene::BuildingFades EngineScene::buildingFades() const {
    BuildingFades fades{};
    const auto now=std::chrono::steady_clock::now();
    for(const auto& patch:buildingPatches) {
        const auto i=world::skylineSlot(patch.key);
        const float age=std::chrono::duration<float>(now-arrivals[i].time).count();
        fades[i]=terrain::ElevationBlend::ease(std::clamp(age/.65f,0.f,1.f));
    }
    return fades;
}

bool EngineScene::crownInView(const Instance& tree) const {
    const auto p=tree.positionAngle;
    const auto h=tree.sizeTint.z;
    const Vector3 centre{p.x,p.y,p.z+.5f*h};
    const float guard=1.35f*h+4*unitsPerMeter+.06f*Vector3Distance(lastEye,centre);
    for(const auto& plane:grassPlanes)
        if(plane.x*centre.x+plane.y*centre.y+plane.z*centre.z+plane.w < -guard) return false;
    return true;
}

bool EngineScene::buildingPatchVisible(const BuildingPatch& patch) const {
    const float distance=Vector3Distance(lastEye,patch.center);
    if(distance>std::min(buildingRadiusLimit(),lastRanges.buildingReach()*unitsPerMeter)+patch.radius)
        return false;
    const auto& outer=sun_shadow::levels.back();
    const float margin=50*unitsPerMeter;
    const float nearby=std::max(lastRanges.treeTransition()*unitsPerMeter,
        std::hypot(outer.radius+margin,outer.halfDepth()+margin));
    if(distance<=nearby+patch.radius) return true;
    const float guard=patch.radius+3*unitsPerMeter+.06f*distance;
    const auto p=patch.center;
    for(const auto& plane:grassPlanes)
        if(plane.x*p.x+plane.y*p.y+plane.z*p.z+plane.w < -guard) return false;
    return true;
}

void EngineScene::selectScenery(Vector3 eye,view_settings::Scenery ranges,const Matrix* viewProjection) {
    // Detached flight may have prepared contacts at the spawn preview.
    // Don't alternate that cache with a suspended driver every frame.
    if(truck.driving && truckInFrame() && !flightObserver) refreshBarriers({truck.x,truck.y},false);
    if(terrainBack && (ranges.trees_m>lastRanges.trees_m || ranges.buildings_m>lastRanges.buildings_m))
        terrainMeshDirty=true;
    if(!terrainBack && (ranges.trees_m>generatedTrees_m || ranges.buildings_m>generatedBuildings_m) &&
       !terrainGrid.empty() && terrainLod<2) {
        generatedTrees_m=ranges.trees_m;
        generatedBuildings_m=ranges.buildings_m;
        trees->clear();
        treePatches.clear();
        houses.clear();
        towers.clear();
        buildMapObjects();
    }

    // Extract the four side planes before Vulkan's Y flip. Reuse the
    // entire selection within the angular and translation guard bands.
    std::array<Vector4,4> sides{};
    if(viewProjection) {
        const auto& m=*viewProjection;
        const Vector4 w{m.m3,m.m7,m.m11,m.m15},x{m.m0,m.m4,m.m8,m.m12},y{m.m1,m.m5,m.m9,m.m13};
        sides={Vector4Add(w,x),Vector4Subtract(w,x),Vector4Add(w,y),Vector4Subtract(w,y)};
        for(auto& plane:sides) {
            const float length=Vector3Length({plane.x,plane.y,plane.z});
            if(length>0) plane=Vector4Scale(plane,1/length);
        }
    }
    bool changed=false;
    for(size_t i=0;i<sides.size();++i) {
        const auto d=Vector4Subtract(sides[i],grassPlanes[i]);
        changed|=d.x*d.x+d.y*d.y+d.z*d.z>.0025f;
    }
    const float buildingRange=std::min(buildingRadiusLimit(),ranges.buildingReach()*unitsPerMeter);
    // A stationary free camera can still see a moving or sinking vehicle.
    // Refresh vehicle and workshop cards inside the scenery reuse guard.
    const auto selectObjects=[&] {
        bool moved=false;
        const auto object=[&](SceneryLod card,Vector3 pos,float yaw,float reach) {
            const auto& src=captures[card-hangarCard];
            auto& batch=batches[card];
            if(!src || Vector3DistanceSqr(eye,pos)>=reach*reach) {
                moved|=!batch.empty();
                batch.clear();
                return;
            }
            const auto p=Vector3Add(pos,Vector3Transform(src->centre,MatrixRotateZ(yaw)));
            if(!batch.empty()) {
                const auto old=batch.front().positionAngle;
                if(std::abs(yaw-old.w)<.03f &&
                   Vector3DistanceSqr(p,{old.x,old.y,old.z})<.25f*unitsPerMeter*unitsPerMeter) return;
            }
            batch.assign(1,Instance{{p.x,p.y,p.z,yaw},{src->radius,src->halfHeight,0,0}});
            moved=true;
        };
        if(!planetOverview && !remoteFlight()) {
            if(!sailingFrame && !detailedWorkshop) object(hangarCard,{},0,buildingRange);
        }
        const float reach=std::min(cameraRadius(),buildingRange);
        moved|=selectVehicleCards(eye,reach,boatCard);
        moved|=selectVehicleCards(eye,reach,truckCard);
        selectTrafficCards(eye,reach);
        return moved;
    };
    if (!changed && selectedTerrain==terrainGeneration && lastRanges==ranges &&
        Vector3DistanceSqr(lastEye,eye)<4*unitsPerMeter*unitsPerMeter) {
        if(selectObjects() || gatesChanged) ++instanceGeneration;
        if(gatesChanged) selectCrossings(eye);
        return;
    }
    const auto outside=[&](Vector3 p,float radius,float distance) {
        const float guard=radius+3*unitsPerMeter+.06f*distance;
        for(const auto& plane:sides)
            if(plane.x*p.x+plane.y*p.y+plane.z*p.z+plane.w < -guard) return true;
        return false;
    };
    const float treeRange=std::min(localRadius,ranges.treeReach()*unitsPerMeter);
    // Keep off-screen casters for the entire cascaded shadow volume,
    // including the largest crown, culling margin and camera motion.
    const auto& outer=sun_shadow::levels.back();
    const float margin=50*unitsPerMeter;
    const float nearby=std::max(ranges.treeTransition()*unitsPerMeter,
        std::hypot(outer.radius+margin,outer.halfDepth()+margin));
    const auto classify=[&](const TreePatch& patch) {
        if(treeRange<=0) return TreeSelection::culled;
        const auto p=patch.center;
        const float distance=Vector3Distance(eye,p);
        if(distance-patch.radius>=treeRange) return TreeSelection::culled;
        if(distance-patch.radius<=nearby) return TreeSelection::nearby;
        if(viewProjection && outside(p,patch.radius,distance)) return TreeSelection::culled;
        return distance+patch.radius<treeRange ? TreeSelection::distant : TreeSelection::boundary;
    };
    for(auto& patch:treePatches) patch.selection=classify(patch);
    lastEye=eye;
    grassPlanes=sides;
    lastRanges=ranges;
    selectedTerrain=terrainGeneration;
    ++instanceGeneration;
    for (auto& batch:batches) batch.clear();
    const auto select=[&](std::span<const Instance> source,SceneryLod nearModel,
                          SceneryLod card,int fadeSlot=0) {
        const bool vegetation=nearModel==solidTree;
        const float range=vegetation ? treeRange : buildingRange;
        if (range<=0) return;
        const auto square=[](float x){ return x*x; };
        for (const auto& item:source) {
            const auto p=item.positionAngle;
            // Flying alongside the crown is still a close-up.
            const float dz=eye.z-p.z;
            const float vertical=nearModel==detailedTower ? dz-std::clamp(dz,0.f,item.sizeTint.z) : dz;
            const float distance2=square(eye.x-p.x)+square(eye.y-p.y)+square(vertical);
            if (distance2>=range*range) continue;
            const float transition=vegetation ? ranges.treeTransition() : ranges.buildingTransition();
            int model=distance2<square(transition*unitsPerMeter) ? nearModel : card;
            if(!vegetation && model==card) {
                // A very large footprint can still surround the eye at the
                // adaptive cutoff. Keep the solid until its bounding radius
                // spans at most half the range to the centre of the card.
                const auto s=item.sizeTint;
                const float center2=square(eye.x-p.x)+square(eye.y-p.y)+square(dz-.5f*s.z);
                if(center2<4*(square(s.x)+square(s.y))+square(s.z)) model=nearModel;
            }
            const float depth=model<=detailedTower && item.sizeTint.w>=0 ? foundationDepth(item) : 0.f;
            // Cull before copying city blocks into the upload and shadow
            // partitions. Include the rotated eaves and downhill supports;
            // nearby casters must survive a camera turn.
            if(!vegetation && viewProjection && distance2>square(nearby)) {
                const auto size=item.sizeTint;
                const float extent=1.2f*(size.x+size.y)+std::max(size.z,depth);
                if(distance2>square(nearby+extent) &&
                   outside({p.x,p.y,p.z},extent,std::sqrt(distance2))) continue;
            }
            if(model==solidTree) model+=int(item.sizeTint.w);
            if(model==detailedHouse) model+=architecture::roofIndex(item.sizeTint.w);
            batches[model].push_back(item);
            // Only the GPU copy carries the arrival slot. Building yaw
            // lies in [-pi, 1.5*pi], leaving disjoint 16-radian bands.
            if(fadeSlot) batches[model].back().positionAngle.w+=16.f*fadeSlot;
            if(depth>0) {
                // Share the wall footprint, identity and arrival fade, but
                // never add the below-grade band to a skyline instance.
                auto base=batches[model].back();
                base.sizeTint.z=depth;
                batches[buildingBase].push_back(base);
            }
        }
    };
    const auto now=std::chrono::steady_clock::now();
    for(const auto& patch:buildingPatches) {
        const int slot=world::skylineSlot(patch.key);
        auto& arrival=arrivals[slot];
        if(arrival.key!=patch.key) arrival={patch.key,now};
        if(!buildingPatchVisible(patch)) continue;
        const int fade=viewProjection && now-arrival.time<std::chrono::milliseconds(650) ? slot+1 : 0;
        select(std::span(houses).subspan(patch.firstHouse,patch.houseCount),detailedHouse,houseCard,fade);
        select(std::span(towers).subspan(patch.firstTower,patch.towerCount),detailedTower,towerCard,fade);
    }
    // Keep potential casters in a prefix of the one instanced card draw.
    const std::span<const Instance> forest(*trees);
    for(const auto& patch:treePatches) if(patch.selection==TreeSelection::nearby)
        select(forest.subspan(patch.first,patch.count),solidTree,treeCard);
    auto& cards=batches[treeCard];
    shadowCards=cards.size();
    for(const auto& patch:treePatches) {
        const auto items=forest.subspan(patch.first,patch.count);
        if(patch.selection==TreeSelection::distant)
            cards.insert(cards.end(),items.begin(),items.end());
        else if(patch.selection==TreeSelection::boundary)
            select(items,solidTree,treeCard);
    }
    if(ranges.trees_m>0) selectGrass(eye,sides);
    selectCrossings(eye);
    selectSigns(eye,ranges);
    selectObjects();
}

namespace {
// All forms share wall coordinates with the billboard. In the roof,
// z=1 is the eave and z=2 the mapped top.
Mesh buildingModel(architecture::Roof form) {
    Mesh mesh;
    const Vector4 facade{test_stand::unitsPerMeter,0,0,-6};
    const Vector4 roof{test_stand::unitsPerMeter,0,0,-5};
    const Vector4 end{test_stand::unitsPerMeter,1,0,-5};
    const Vector4 trim{test_stand::unitsPerMeter,2,0,-5};
    const Vector4 metal{test_stand::unitsPerMeter,3,0,-5};
    const auto ring=[](float x,float y,float z) {
        return std::array<Vector3,4>{{{-x,-y,z},{x,-y,z},{x,y,z},{-x,y,z}}};
    };
    const auto band=[&](const auto& a,const auto& b,Vector4 paint) {
        for(int i=0;i<4;++i) {
            const int j=(i+1)%4;
            quad(mesh,a[i],a[j],b[j],b[i],paint);
        }
    };
    auto edge=ring(1,1,1);
    band(ring(1,1,0),edge,facade);
    if(form==architecture::terrace) {
        const auto rim=ring(1,1,2);
        band(edge,rim,trim);
        const auto inner=ring(.96f,.96f,2),deck=ring(.96f,.96f,1.18f);
        band(rim,inner,trim);
        band(inner,deck,trim);
        quad(mesh,deck[0],deck[1],deck[2],deck[3],roof);
        box(mesh,{.38f,.28f,1.56f},{.16f,.19f,.38f},metal);
        return mesh;
    }
    {
        // A projecting cornice with a darker underside.
        const float reach=form==architecture::swept ? 1.10f : 1.035f;
        const auto underside=ring(reach,reach,1);
        band(edge,underside,trim);
        edge=ring(reach,reach,1.07f);
        band(underside,edge,trim);
    }
    if(form==architecture::swept || form==architecture::mansard) {
        // Shallow flared eaves vs a steep lower attic and shallow crown.
        const auto shoulder=form==architecture::swept ? ring(.83f,.64f,1.23f) : ring(.84f,.77f,1.72f);
        band(edge,shoulder,roof);
        edge=shoulder;
    }
    const bool gable=form==architecture::gable;
    const float ridge=gable ? edge[1].x : form==architecture::swept ? .70f : .52f;
    const Vector3 left{-ridge,0,2},right{ridge,0,2};
    quad(mesh,edge[0],edge[1],right,left,roof);
    quad(mesh,left,right,edge[2],edge[3],roof);
    tri(mesh,edge[3],edge[0],left,gable ? end : roof);
    tri(mesh,edge[1],edge[2],right,gable ? end : roof);
    if(gable) box(mesh,{.57f,.36f,1.58f},{.052f,.075f,.4f},metal);
    return mesh;
}
}

// Unit meshes are shared by every map tile. Local XY is half-extent,
// Z is height above the sampled terrain. Only instances change on travel.
void EngineScene::IndexedScenery::append(std::span<const EngineSceneVertex> triangles) {
    // The generators emit adjacent triangles for each ribbon, card and
    // wall. A tiny lookback finds shared corners without hashing the mesh.
    // Match all attributes, never welding across a normal or material seam.
    const auto start=vertices.size();
    for(const auto& v:triangles) {
        auto index=vertices.size();
        const auto count=std::min<size_t>(8,index-start);
        for(size_t offset=1;offset<=count;++offset) {
            if(std::memcmp(&vertices[index-offset],&v,sizeof(v))==0) {
                index-=offset;
                break;
            }
        }
        if(index==vertices.size()) vertices.push_back(v);
        indices.push_back(uint32_t(index));
    }
}

std::array<std::vector<EngineSceneVertex>,EngineScene::lodCount> EngineScene::sceneryModels() {
    std::array<Mesh,lodCount> models;
    for(int i=0;i<architecture::roofCount;++i)
        models[detailedHouse+i]=buildingModel(architecture::Roof(i));

    // Build a single continuous shell. A setback has only an exposed
    // terrace ring, never a second wall or a roof hidden inside a box.
    {
        auto& mesh=models[detailedTower];
        const Vector4 metal{unitsPerMeter,0,0,-11};
        const auto ring=[](float r,float z) {
            return std::array<Vector3,4>{{{-r,-r,z},{r,-r,z},{r,r,z},{-r,r,z}}};
        };
        float radius=1.f;
        auto base=ring(radius,0);
        // Open-ended: the top rim meets the walls at z=0. No overlapping
        // wall faces or horizontal slab fighting the terrain at grade.
        const auto foot=ring(1,-1);
        for(int i=0;i<4;++i) {
            const int j=(i+1)%4;
            quad(models[buildingBase],foot[i],foot[j],base[j],base[i],{.34f,.30f,.26f,-6.5f});
        }
        const auto tier=[&](float top,float inset) {
            const auto upper=ring(radius,top),next=ring(inset,top);
            const Vector4 glass{unitsPerMeter,radius,0,-10};
            for(int i=0;i<4;++i) {
                const int j=(i+1)%4;
                quad(mesh,base[i],base[j],upper[j],upper[i],glass);
                quad(mesh,upper[i],upper[j],next[j],next[i],metal);
            }
            base=next;
            radius=inset;
        };
        tier(.12f,.88f);
        tier(.81f,.74f);
        tier(.94f,.52f);
        const auto roof=ring(radius,1.f);
        for(int i=0;i<4;++i) {
            const int j=(i+1)%4;
            quad(mesh,base[i],base[j],roof[j],roof[i],metal);
        }
        quad(mesh,roof[0],roof[1],roof[2],roof[3],metal);
    }

    // Two instanced skyline draws. Project the mapped volume onto a
    // two-triangle card in scenery.vert, not a texture per building.
    quad(models[houseCard],{-1,0,-1},{1,0,-1},{1,0,1},{-1,0,1},{0,0,0,-14});
    quad(models[towerCard],{-1,0,-1},{1,0,-1},{1,0,1},{-1,0,1},{0,0,0,-15});

    for(int i=0;i<foliage::assets;++i)
        models[solidTree+i]=treeAsset(i).mesh;
    quad(models[leafQuad],{-1,0,0},{1,0,0},{1,0,1},{-1,0,1},{0,0,0,-4.375f});
    quad(models[treeCard],{-1,0,0},{1,0,0},{1,0,1},{-1,0,1},{0,0,0,-7});
    // A card has no silhouette in a depth-only pass. Give distant trees
    // a small, view-independent crown instead of casting rectangular quads.
    auto& crown=models[shadowTree];
    tube(crown,{0,0,0},{0,0,.52f},.074f,.04f,endWood,false,4);
    tube(crown,{0,0,.57f},{0,0,.32f},.85f,0.f,endWood,false,6);
    tube(crown,{0,0,.57f},{0,0,1},.85f,0.f,endWood,false,6);
    crossingModels(models[crossingGate],models[crossingCard]);
    for(int i=hangarCard;i<=saloonCard;++i)
        quad(models[i],{-1,0,-1},{1,0,-1},{1,0,1},{-1,0,1},{float(i-hangarCard),0,0,-22});
    trafficModels(models[signPost],models[signCard]);
    grassModels(models);
    return models;
}

#include "render/plant_atlas.inl"

void EngineScene::buildPlanetGlobe() {
    constexpr float radius = 50.0f;
    constexpr int slices = 64;
    constexpr int stacks = 32;
    const auto elevationAt = [&](double latitude, double longitude) {
        const auto key = world::tileFor({latitude, longitude, 0}, 3);
        const auto found = terrainTiles.find(key);
        if (found != terrainTiles.end() && found->second->valid()) {
            const auto uv = world::tileUv(key, {latitude, longitude, 0});
            // Globe ocean colouring depends on the sign of the DEM, so
            // keep submerged elevations rather than flattening them to zero.
            const float h=found->second->seabed(uv[0],uv[1]);
            if(std::isfinite(h)) return h;
        }
        const float noise = world::stylizedNoise(key, 0);
        return (noise - 0.48f) * 2600.0f;
    };
    const auto point = [&](int stack, int slice) {
        const double latitude = -std::numbers::pi / 2 + std::numbers::pi * double(stack) / stacks;
        const double longitude = 2 * std::numbers::pi * double(slice) / slices;
        const float elevation = elevationAt(latitude * 180 / std::numbers::pi, longitude * 180 / std::numbers::pi);
        const float radial = radius + std::clamp(elevation / 1800.0f, -0.5f, 2.5f);
        const Vector3 normal{float(std::cos(latitude) * std::cos(longitude)),
                             float(std::cos(latitude) * std::sin(longitude)), float(std::sin(latitude))};
        return std::pair{Vector3Scale(normal, radial), elevation};
    };
    for (int stack = 0; stack < stacks; ++stack) {
        const float snowLine=world::mountainSnowLine_m(-90.+180.*(stack+.5)/stacks);
        for (int slice = 0; slice < slices; ++slice) {
            const auto [a, ea] = point(stack, slice);
            const auto [b, eb] = point(stack, slice + 1);
            const auto [c, ec] = point(stack + 1, slice + 1);
            const auto [d, ed] = point(stack + 1, slice);
            const float average = 0.25f * (ea + eb + ec + ed);
            const auto key = world::tileFor({0, double(slice) * 360 / slices - 180, 0}, 3);
            const auto style = world::stylizedLand(key, average < 0.0f);
            Vector4 material = average < 0.0f
                ? Vector4{0.04f, 0.18f + 0.12f * style.grass, 0.34f + 0.16f * style.vegetation, 0}
                : Vector4{0.18f + 0.16f * style.warmth, 0.32f + 0.28f * style.grass,
                          0.13f + 0.22f * style.vegetation, 0};
            const float snow=std::clamp((average-snowLine+110.f)/235.f,0.f,1.f);
            material=Vector4Lerp(material,{.85f,.91f,.98f,0},snow);
            const auto normal = Vector3Normalize(Vector3CrossProduct(Vector3Subtract(b, a), Vector3Subtract(d, a)));
            vertices.insert(vertices.end(), {{a, normal, material}, {b, normal, material}, {c, normal, material},
                                             {a, normal, material}, {c, normal, material}, {d, normal, material}});
        }
    }
}

/*
    A turn of `angle` about the x axis carries radial(a) to radial(a - angle): the crankshaft turns by its angle,
    every other turning part by its speed ratio times that, about its own centre. Pistons, rods and valves follow
    the physics' slider-crank and lift curves.
*/
void EngineScene::getMovingPartTransforms(const EngineSceneState<float>& state, std::vector<Matrix>& transforms) const {
    const auto [rotation, offset] = blockPose(state);
    const Matrix place = MatrixMultiply(rotation, MatrixTranslate(offset.x, offset.y, offset.z));
    const float crank = state.crankCycleAngle_rad;
    const float propeller = state.propellerAngle_rad;
    const auto about = [](Vector3 c, Matrix turn) {
        return MatrixMultiply(MatrixMultiply(MatrixTranslate(-c.x, -c.y, -c.z), turn), MatrixTranslate(c.x, c.y, c.z));
    };
    const auto move = [](Vector3 by) { return MatrixTranslate(by.x, by.y, by.z); };
    const auto* layout = state.layout.get();
    const auto cylinder = [&](std::size_t index) -> const CylinderLayout<float>* {
        return layout && index < layout->cylinders.size() ? &layout->cylinders[index] : nullptr;
    };
    const Matrix rotor = rotorPose(state);
    transforms.resize(movingParts.size());
    for (std::size_t i = 0; i < movingParts.size(); ++i) {
        const auto& part = movingParts[i];
        Matrix local = MatrixIdentity();
        switch (part.motion) {
        case Motion::propeller:
            local = rotor;
            break;
        case Motion::propellerShaft:
            // Driven gears are authored in block space, not relative to the hub.
            local = MatrixMultiply(MatrixTranslate(0, 0, -rotor.m14), rotor);
            break;
        case Motion::crank:
            local = about(part.centre, MatrixRotateX(part.ratio * crank));
            break;
        case Motion::starter:
            local = about(part.centre, MatrixRotateX(state.starter ? state.starter->flywheelAngle_rad : 0.0f));
            break;
        case Motion::supercharger:
            local = about(part.centre,
                          MatrixRotateX(state.supercharger ? state.supercharger->impellerAngle_rad : 0.0f));
            break;
        case Motion::piston:
            if (const auto* c = cylinder(part.index)) {
                const auto axis = c->axis();
                const float rise = c->pistonPinDistance_m(crank) - c->pistonPinDistance_m(0);
                local = move(meters(0, axis[1] * rise, axis[2] * rise));
            }
            break;
        case Motion::rod:
            if (const auto* c = cylinder(part.index)) {
                const auto rest = at(c->crankPin(0)), big = at(c->crankPin(crank));
                const auto restPin = at(*c, c->pistonPinDistance_m(0)), pin = at(*c, c->pistonPinDistance_m(crank));
                const float restAngle = std::atan2(restPin.y - rest.y, restPin.z - rest.z);
                const float angle = std::atan2(pin.y - big.y, pin.z - big.z);
                local = MatrixMultiply(MatrixMultiply(move(Vector3Negate(rest)), MatrixRotateX(restAngle - angle)),
                                       move(big));
            }
            break;
        case Motion::valve:
            if (layout && part.index < layout->valves.size()) {
                const auto& valve = layout->valves[part.index];
                if (const auto* c = cylinder(valve.cylinder)) {
                    const auto axis = c->axis();
                    const float lift = valve.lift_m(crank);
                    local = move(meters(0, -axis[1] * lift, -axis[2] * lift));
                }
            }
            break;
        case Motion::planet:
            // Each planet turns on its pin at sun over planet times the sun's speed relative to the carrier,
            // which turns with the propeller.
            local = MatrixMultiply(about(part.centre, MatrixRotateX(part.ratio * (propeller - crank))),
                                   MatrixRotateX(propeller));
            break;
        }
        transforms[i] = MatrixMultiply(local, place);
    }
}

void EngineScene::buildMesh(const EngineSceneState<float>& state, std::vector<EngineSceneVertex>& mesh,
                            std::vector<EngineSceneVertex>& translucent, std::vector<EngineSceneVertex>& glass,
                            std::vector<EngineSceneVertex>& moving,
                            std::vector<MovingPart>& parts) {
    const auto stand = test_stand::layout(state.model);
    const float time = float(std::fmod(state.time_s, 1000.0));
    const bool inside = xray;
    const auto groups = inside ? xrayGroups : Groups{};
    const auto outlets = exhaustOutlets(state);
    const std::size_t interiorStart = mesh.size();
    if (state.layout && !inside) {
        if(shellMesh.empty()) shellParts(shellMesh,*state.layout);
        mesh.insert(mesh.end(),shellMesh.begin(),shellMesh.end());
    }
    translucent.clear();
    glass.clear();
    if (state.pullStroke && (!inside || groups[Group::drive])) recoilStarter(mesh,*state.pullStroke);
    if(inside) {
        exteriorParts(mesh,glass,state,outlets,groups,true,seatedPipes);
    } else {
        // The layout determines the pipe routes. Only wall heat can
        // change their exterior finish between builds of that layout.
        bool rebuild=outerPipes.empty() || outerWallTemperatures.size()!=state.pipeGas.size();
        outerWallTemperatures.resize(state.pipeGas.size());
        for(std::size_t i=0;i<state.pipeGas.size();++i) {
            const auto temp=state.pipeGas[i].wallTemperature_K;
            rebuild |= outerWallTemperatures[i]!=temp;
            outerWallTemperatures[i]=temp;
        }
        if(rebuild) {
            outerPipes.clear();
            exteriorParts(outerPipes,glass,state,outlets,groups,false,seatedPipes);
        }
        mesh.insert(mesh.end(),outerPipes.begin(),outerPipes.end());
    }
    serviceParts(mesh, glass, state, liquidDashDistance_m, radiatorDashDistance_m, chargeTravel_m, inside, groups, seatedPipes);
    governorParts(mesh, state, governorDash_m, inside, groups);
    if (groups[Group::fuel] && fuelRoutes && state.fuelSupply) {
        if (inside) {
            const auto& fuel = *state.fuelSupply;
            constexpr float spacing_m = 0.055f;
            fuelLine(mesh, fuelRoutes->mechanical, fuel.pumpedVolume_m3 - fuel.boostVolume_m3, spacing_m);
            if (fuelRoutes->boost) {
                fuelLine(mesh, *fuelRoutes->boost, fuel.boostVolume_m3, spacing_m);
            }
            fuelLine(mesh, fuelRoutes->delivery, fuel.pumpedVolume_m3, spacing_m);
            for (const auto& pipe : state.layout->pipes)
                if (pipe.role == PipeRole::fuelSupply) routeTube(mesh, pipe, 1, fuelGreen);
        } else {
            routeTube(mesh, fuelRoutes->mechanical, 1, steel);
            if (fuelRoutes->boost) routeTube(mesh, *fuelRoutes->boost, 1, steel);
            routeTube(mesh, fuelRoutes->delivery, 1, steel);
        }
    }
    if (groups[Group::electrics]) {
        electricParts(mesh, state, wireDashDistance_m, inside);
        if (state.layout) for (std::size_t i = 0; i < state.layout->ignitionLeads.size(); ++i) {
            const auto& path = state.layout->ignitionLeads[i].path_m;
            if (path.size() < 2) continue;
            const bool hot = inside && i < state.leadSparking.size() && state.leadSparking[i];
            const Vector4 cable = hot ? Vector4{1,.84f,.34f,.95f} : Vector4{.075f,.058f,.044f,-.35f};
            for (std::size_t j = 1; j < path.size(); ++j)
                tube(mesh, at(path[j-1]), at(path[j]), .004f*unitsPerMeter, .004f*unitsPerMeter, cable, true, 6);
            const auto boot = at(path[path.size()-2]), seat = at(path.back());
            const auto collar = Vector3Lerp(boot,seat,.65f);
            tube(mesh, boot, collar, .009f*unitsPerMeter, .009f*unitsPerMeter, { .68f,.63f,.50f,-.4f });
            tube(mesh, collar, seat, .012f*unitsPerMeter, .012f*unitsPerMeter, steel, true, 6);
        }
    }
    if (inside) {
        Parts movers(moving, parts);
        xrayInterior(mesh, glass, movers, state, time, groups, seatedPipes);
    }
    if (groups[Group::gas]) {
        const int puffs = outlets.size() > 2 ? 5 : 8;
        for (const auto& outlet : outlets) {
            const Plume own = outlet.route < outletPlumes.size() ? outletPlumes[outlet.route] : Plume{};
            // With an airflow the smoke is drawn as streaklines it carries (advanceExhaust).
            plume(mesh, translucent, outlet, exhaustLines.empty() ? own.smoke : 0.0f, own.flame, time, puffs);
        }
    }
    if (xray && selection && state.layout && engine_editor::exists(*state.layout, *selection)
        && groups[engine_editor::groupOf(*state.layout, *selection)]) {
        // The selected part wrapped in a pulsing yellow glow a little larger than it.
        const Vector4 glow{1.0f, 0.86f, 0.18f, 0.30f + 0.15f * std::sin(6.0f * time)};
        for (const auto& shape : engine_editor::shapes(*state.layout, *selection)) {
            if (shape.box) {
                box(translucent, at(shape.a), Vector3Scale(meters(shape.b[0], shape.b[1], shape.b[2]), 1.08f),
                    glow);
            } else {
                const float r = (1.15f * shape.radius + 0.004f) * unitsPerMeter;
                if (Vector3Distance(at(shape.a), at(shape.b)) < 1e-4f) {
                    sphere(translucent, at(shape.a), r, glow);
                } else {
                    tube(translucent, at(shape.a), at(shape.b), r, r, glow);
                }
            }
        }
    }

    const auto [rotation, offset] = blockPose(state);
    const auto place = [&](EngineSceneVertex& vertex) {
        vertex.position = Vector3Add(Vector3Transform(vertex.position, rotation), offset);
        vertex.normal = Vector3Transform(vertex.normal, rotation);
    };
    std::for_each(mesh.begin() + std::ptrdiff_t(interiorStart), mesh.end(), place);
    std::for_each(translucent.begin(), translucent.end(), place);
    std::for_each(glass.begin(), glass.end(), place);
    // Fixed test stand: its deck sits a quarter metre below the propeller disc, worst-case block offset included.
    const float propellerDiameter_m = state.propellerDiameter_m > 0 ? state.propellerDiameter_m : 2.1f;
    const float deckTop = test_stand::deckHeight_m(state.model, propellerDiameter_m) * unitsPerMeter;
    testStand(mesh, stand, state.layout.get(), deckTop, outputHeight(state), rotation, offset);
    // The movable supports sit on the deck or on the surrounding floor.
    if (wing) {
        const auto obstacle = test_stand::flowObstacle(state.model, propellerDiameter_m, flowObstaclePose);
        flowObstacleMesh(mesh, obstacle, test_stand::groundHeight_m(state.model, propellerDiameter_m,
                         obstacle.centre_m[0], obstacle.centre_m[1]) * unitsPerMeter);
    }
    if (smokeLines) {
        smokeRakeMesh(mesh, test_stand::smokeRake(state.model, propellerDiameter_m, rakeHeight_m, smokeRakeHorizontal,
                                          smokeNozzleSpacing, smokeRakeOffset_m),
                      smokeNozzleLength_m, stand, deckTop, test_stand::floorHeight_m(state.model, propellerDiameter_m) * unitsPerMeter);
    }
}

// The propeller at angle zero, in the block's own frame: getPropellerTransform turns and places it.
std::size_t EngineScene::buildPropeller(const EngineSceneState<float>& state, std::vector<EngineSceneVertex>& mesh) const {
    const float propellerDiameter_m = state.propellerDiameter_m > 0 ? state.propellerDiameter_m : 2.1f;
    const float bladeRadius = 0.5f * propellerDiameter_m * unitsPerMeter;
    const float hubX = state.propellerHubX_m * unitsPerMeter;
    const Vector3 hub{hubX, 0, 0};
    const bool wooden = state.bladeMaterial == BladeMaterial::wood;
    const bool dural = state.bladeMaterial == BladeMaterial::dural;
    const Vector4 paint = state.bladeMaterial == BladeMaterial::bronze ? brass : dural ? Vector4{.57f,.59f,.61f,-.79f} : wooden ? Vector4{0.62f, 0.38f, 0.17f, 0} : Vector4{0.065f, 0.072f, 0.074f, -.44f};
    const Vector4 tipPaint = state.bladeType == BladeType::marine ? paint : dural ? paint : wooden ? Vector4{0.50f, 0.29f, 0.12f, 0} : Vector4{0.95f, 0.78f, 0.10f, 0};
    const unsigned bladeCount = std::max(1u, state.propellerBladeCount);
    const auto mount = propellerHub(bladeCount, state.bladeType, state.propellerChordScale,
                                    state.bladeMaterial, state.variablePitch, state.socketedWood);
    const float drum = mount.drumRadius * bladeRadius;
    const float outer = mount.outerRadius(state.spinner) * bladeRadius;
    const float half = mount.halfWidth * bladeRadius;
    const float sector = tau / (2 * bladeCount);
    const Vector4 enamel{.61f, .064f, .039f, -.66f};
    const Vector4 cap = wooden ? Vector4{.85f, .85f, .82f, 0} : enamel;
    const bool bare = state.spinner == SpinnerShape::none;
    const int sides = mount.integralWood ? 32 : int(bladeCount) * socketSteps;

    // Part zero is one shutter-sampled assembly. Keep the hub at the front of
    // the buffer so its posed triangles can also write depth before smoke.
    const float back = hubX - mount.rear * bladeRadius;
    if (state.layout && (!xray || xrayGroups[Group::drive])) {
        // The output shaft is exposed between the nose bearing and back plate.
        // Keep it in the rotor depth mask, not a second, X-ray-only blur layer.
        const Vector3 axis{0, 0, outputHeight(state)};
        for (const auto& shaft : state.layout->shafts) {
            if (shaft.role != ShaftRole::propeller) continue;
            const Vector3 a = Vector3Subtract(at(shaft.from_m), axis);
            const Vector3 b = Vector3Subtract(at(shaft.to_m), axis);
            const float r = shaft.radius_m * unitsPerMeter;
            tube(mesh, a, b, r, r, steel, true, 20);
            if (xray) shaftKey(mesh, Vector3Lerp(a, b, .5f), r, .3f * Vector3Distance(a, b), 0, dark);

            // A tapered drive boss seats against the back plate. Let it reach
            // the shaft end even when a thinner propeller replaces the original.
            const float end = std::max(a.x, b.x);
            const float flange = std::min(.85f * outer, 2.1f * r);
            const float neck = std::min(end, back - .85f * r);
            tube(mesh, {neck, 0, 0}, {back - .18f*r, 0, 0}, 1.08f*r, 1.4f*r, dark, true, 20);
            tube(mesh, {back - .20f*r, 0, 0}, {back + .05f*r, 0, 0}, flange, flange, steel, true, 20);
            if (flange > 1.8f * r) {
                for (int i = 0; i < 6; ++i) {
                    const auto p = polar(tau * i / 6, .84f * flange);
                    tube(mesh, {back - .35f*r, p.x, p.y}, {back - .19f*r, p.x, p.y},
                         .13f*r, .13f*r, dark, true, 6);
                }
            }
        }
    }
    tube(mesh, {back, 0, 0}, {hubX-half, 0, 0}, outer, outer, steel, true, sides);
    if (mount.integralWood) {
        woodenBoss(mesh, hub, bladeRadius, mount, paint);
    } else {
        tube(mesh, {hubX-half, 0, 0}, {hubX+half, 0, 0}, drum, drum,
             {.26f, .275f, .27f, -.80f}, !bare, sides);
        for (unsigned index = 0; index < bladeCount; ++index) {
            const float angle = 2 * sector * index;
            bladeMount(mesh, hub, bladeRadius, mount, angle, wooden);
            if (!bare) slottedSkirt(mesh, hub, bladeRadius, mount, angle, sector, cap);
        }
    }
    // A fitted skirt hides the front hardware. Don't resample those bolts at
    // every shutter instant. The wooden crush plate surrounds its small cap.
    if (bare || mount.integralWood)
        mountingFace(mesh, {hubX + half, 0, 0}, drum, mount, sides, bare);
    if (!bare) {
        const float plate = mount.integralWood ? mount.bareProfile().front().end*drum : 0.f;
        spinner(mesh, hubX + half + plate, mount.integralWood ? .32f*drum : outer,
                mount.integralWood ? dark : cap, state.spinner, sides, tau/4 - sector);
    }
    const auto hubCount = mesh.size();
    for (unsigned index = 0; index < bladeCount; ++index) {
        blade(mesh, hub, MatrixRotateX(2*sector*index), bladeRadius, state.propellerPitchToDiameter,
              state.propellerPitchOffset_rad, paint, tipPaint, state.propellerChordScale, state.bladeType, mount);
    }
    return hubCount;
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
    // Outside the stand grid, use the hall solver instead of clamping to
    // the nearest stand cell. A solid cell inside the stand must stay solid.
    const AirflowField& fieldAt(const AirflowField& stand, const AirflowField* hall, const hangar::Vec3& p) {
        if (hall && !hall->empty() && hall->solid.size() == hall->velocity_m_s.size()) {
            const int count[] = {stand.nx, stand.ny, stand.nz};
            for (int i = 0; i < 3; ++i) {
                const float d = p[i] - stand.origin_m[i];
                if (d <= 0 || d >= count[i] * stand.cell_m) return *hall;
            }
        }
        return stand;
    }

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

// Render parcels of measured lost mass, not particles per frame. A short
// release between samples still leaves a drifting cloud and falling drops.
void EngineScene::advanceSpray(float dt, const EngineSceneState<float>& state, CFD_simulation* airflow) {
    if (!state.layout) return;
    const auto random = [&] {
        spraySeed = 1664525u * spraySeed + 1013904223u;
        return float(spraySeed >> 8) / 16777216.f;
    };
    const auto emit = [&](bool oil, const FluidInventory& now, const FluidInventory& before) {
        if (now.liquidLost_kg == before.liquidLost_kg && now.airborneLost_kg == before.airborneLost_kg) return;
        const auto [rotation, offset] = blockPose(state);
        const auto source = Vector3Scale(Vector3Add(Vector3Transform(at(fluidEscapePoint(*state.layout, oil)),
                                                                    rotation), offset), 1 / unitsPerMeter);
        const float side = source.y < 0 ? -1.f : 1.f;
        for (bool mist : {false, true}) {
            const double mass = mist ? now.airborneLost_kg - before.airborneLost_kg
                                     : now.liquidLost_kg - before.liquidLost_kg;
            if (mass <= 0) continue;
            auto& debt = sprayDebt[(oil ? 0 : 2) + int(mist)];
            // Bundle more mass per parcel at high flow, keeping the draw cost bounded.
            const double unit = mist ? .00012 : .0008;
            const double weight = std::max(1.0, mass / (unit * dt * (mist ? 54 : 120)));
            debt += mass / unit;
            const int count = int(std::min(24.0, debt / weight));
            debt = std::fmod(debt, weight);
            const float jet = std::clamp(float(std::sqrt(2 * std::max(0., now.pressure_Pa - now.limit_Pa)
                                                       / (oil ? 880 : 1040))) * .34f, 1.f, 7.f);
            for (int i = 0; i < count && spray.size() < 450; ++i) {
                const float speed = jet * (.5f + .5f * random());
                spray.push_back({{source.x, source.y, source.z},
                    {speed * (random() - .5f), side * speed * (.35f + .45f * random()),
                     speed * ((oil ? .2f : .65f) + .4f * random())},
                    -dt * (float(i) + random()) / count, float(weight), oil, mist});
            }
        }
    };
    if (state.lubrication && previous.lubrication)
        emit(true, state.lubrication->inventory, previous.lubrication->inventory);
    if (state.coolant && previous.coolant)
        emit(false, state.coolant->inventory, previous.coolant->inventory);
    if (spray.empty()) return;
    const auto field = airflow ? airflow->getField() : nullptr;
    const auto coarse = hallAir ? hallAir->getField() : nullptr;
    const hangar::AirSampler air{field.get(), coarse.get()};
    const float deck = test_stand::deckHeight_m(state.model, state.propellerDiameter_m);
    std::erase_if(spray, [&](SprayParticle& p) {
        const float step = dt + std::min(p.age_s, 0.f);
        p.age_s += dt;
        if (p.age_s >= (p.airborne ? 1.65f : 1.2f)) return true;
        auto wind = air.velocity(p.position_m);
        const float drag = p.airborne ? 6.f : .55f;
        wind[2] += p.airborne ? (p.oil ? .55f : 1.15f) : -9.81f / drag;
        const float response = -std::expm1(-drag * step);
        for (int k = 0; k < 3; ++k) {
            const float delta = wind[k] - p.velocity_m_s[k];
            p.position_m[k] += wind[k] * step - delta * response / drag;
            p.velocity_m_s[k] += delta * response;
        }
        return p.position_m[2] < deck;
    });
}

void EngineScene::buildSplashes() {
    // Tapered streaks in the translucent pass, not attached to either
    // vehicle's mesh. The fine mist loses contrast on its way down.
    for(const auto& cloud:waterSpray) for(const auto& d:cloud.drops) {
        const auto p=Vector3Scale(d.position,unitsPerMeter);
        constexpr float range=90.f*unitsPerMeter;
        if(Vector3DistanceSqr(p,observer)>range*range) continue;
        const float radius=unitsPerMeter*d.radius;
        const auto tail=Vector3Subtract(p,Vector3Scale(d.velocity,.013f*unitsPerMeter));
        const float alpha=(.53f+.29f*d.energy)*std::max(.08f,1-d.age*.82f);
        tube(vertices,tail,p,radius*.32f,radius,{.78f,.91f,.98f,alpha},true,4);
    }
}

void EngineScene::buildSpray() {
    for (const auto& p : spray) {
        if (xray && !xrayGroups[p.oil ? Group::oil : Group::coolant]) continue;
        const auto centre = at(p.position_m);
        const float size = std::cbrt(std::min(8.f, p.weight)) * unitsPerMeter;
        if (p.airborne) {
            const float age = p.age_s / 1.65f;
            const float r = size * (.017f + .14f * age);
            const float a = std::min(.55f, .22f * std::sqrt(p.weight)) * (1-age) * (1-age);
            sphere(vertices, centre, r, p.oil ? Vector4{.32f,.34f,.39f,a} : Vector4{.88f,.93f,.98f,a}, 7, 4);
        } else {
            const float r = size * (p.oil ? .0045f : .0038f);
            const auto tail = Vector3Subtract(centre, Vector3Scale(at(p.velocity_m_s), .006f));
            tube(vertices, tail, centre, r*.45f, r,
                 p.oil ? Vector4{.32f,.135f,.035f,.94f} : Vector4{.30f,.82f,.81f,.82f}, true, 5);
        }
    }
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
    through the propeller, past the engine and over and under the wing. Only the renderer adds spline
    samples. A puff that runs into an obstacle or out of the domain is lost and breaks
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
    const auto rake = test_stand::smokeRake(state.model, propellerDiameter_m, rakeHeight_m, smokeRakeHorizontal,
                                          smokeNozzleSpacing, smokeRakeOffset_m);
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
    const auto coarse = hallAir ? hallAir->getField() : nullptr;
    // Cloth samples the nearest free air around the body. A tracer instead
    // needs continuous local velocities, not a jump to a distant free cell.
    const hangar::AirSampler air{field.get(), coarse.get()};
    const auto open = [&](const hangar::Vec3& p) {
        return isOpenAir(fieldAt(*field, coarse.get(), p), p);
    };
    for (auto& line : smoke) {
        std::vector<SmokePuff> next;
        next.reserve(std::min(maxPuffs, line.puffs.size() + maxReleases));
        const float feed = std::max(hangar::length(air.velocity(line.nozzle_m)), .05f);
        line.travel_m += feed * dt;
        const int releases = std::min(int(line.travel_m / spacing_m), maxReleases);
        line.travel_m -= std::floor(line.travel_m / spacing_m) * spacing_m;
        // Use the fractional travel left since the last release. Starting
        // every frame at age zero otherwise bunches particles at low FPS.
        for (int j = 0; j < releases; ++j) {
            SmokePuff puff{line.nozzle_m, (line.travel_m + j * spacing_m) / feed, true};
            if (!air.advect(puff.position_m, puff.age_s, puff.speed_m_s, open)) {
                if (!next.empty()) next.back().joinedToOlder = false;
                continue;
            }
            puff.fade_s = puff.age_s * smokeFadeRate(puff.speed_m_s);
            next.push_back(puff);
        }
        for (auto puff : line.puffs) {
            puff.age_s += dt;
            puff.fade_s += dt * smokeFadeRate(puff.speed_m_s);
            if (puff.fade_s >= life_s || next.size() >= maxPuffs) {
                break;
            }
            if (!air.advect(puff.position_m, dt, puff.speed_m_s, open)) {
                if (!next.empty()) {
                    next.back().joinedToOlder = false;
                }
                continue;
            }
            next.push_back(puff);
        }
        line.puffs = std::move(next);
    }
}

// Each streakline as smooth translucent tubes from its nozzle through its puffs, one per unbroken run. They widen
// and fade with age. Like a stream tube, a line is thinner where the air is faster and stretches it. Diffused
// smoke leaves the nozzles wide and faint and is gone sooner.
void EngineScene::buildSmoke() {
    // Do not connect separate runs when the rake moves or the flow tears a line apart.
    const float breakLength = 24 * smokeCell_m;
    const float minStep = 0.05f * smokeCell_m;
    const float life_s = smokeLife();
    const float spread = 1 + 1.6f * smokeDiffusion;
    const float density = 1 - 0.55f * smokeDiffusion;
    // Smoke about to vanish has diffused into the air: the line narrows as well as fading.
    const auto radius = [&](float age_s, float speed_m_s, float fade_s) {
        constexpr float calm_m_s = 4;
        const float stretch = std::sqrt(calm_m_s / (calm_m_s + std::max(speed_m_s, 0.0f)));
        const float left = std::clamp(1 - fade_s / life_s, 0.0f, 1.0f);
        return 0.09f * smokeCell_m * spread * (1 + 0.45f * age_s) * stretch * std::sqrt(std::min(left / 0.3f, 1.0f))
               * unitsPerMeter;
    };
    const auto material = [&](float fade_s) {
        const float left = std::max(1 - fade_s / life_s, 0.0f);
        return Vector4{0.93f, 0.93f, 0.90f, 0.72f * density * left * left};
    };
    std::vector<SmokeNode> run;
    std::vector<SmokeNode> samples;
    const float spacing = smokeCell_m * unitsPerMeter;
    for (const auto& line : smoke) {
        const float nozzleSpeed = line.puffs.empty() ? 0 : line.puffs.front().speed_m_s;
        run.assign(1, {meters(line.nozzle_m[0], line.nozzle_m[1], line.nozzle_m[2]), radius(0, nozzleSpeed, 0),
                       material(0)});
        std::array<float, 3> from = line.nozzle_m;
        bool joined = true;
        for (std::size_t i = 0; i < line.puffs.size(); ++i) {
            const auto& puff = line.puffs[i];
            const float gap = std::hypot(puff.position_m[0] - from[0], puff.position_m[1] - from[1],
                                         puff.position_m[2] - from[2]);
            if (!joined || gap >= breakLength) {
                rakeSmokeTube(standExhaust, standIndices, run, spacing, samples);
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
                           radius(puff.age_s, speed, puff.fade_s), material(puff.fade_s)});
            from = puff.position_m;
            joined = puff.joinedToOlder;
        }
        rakeSmokeTube(standExhaust, standIndices, run, spacing, samples);
    }
}

std::optional<bool> EngineScene::mappedWater(float east,float north) const {
    const auto coverage=mappedCoverage(east,north);
    if(!coverage) return std::nullopt;
    return *coverage>=.5f;
}

std::optional<float> EngineScene::mappedCoverage(float east,float north) const {
    // Don't alias a stale atlas slot after crossing a tile or teleporting.
    const auto geo=locationAt(meters(east,north,0));
    const auto key=world::tileFor(geo,world::StreamPolicy{}.localZoom-2);
    const auto& map=mapWindow[world::MapTile::slot(key)];
    if(!map || map->key!=key) return std::nullopt;
    const auto uv=world::tileUv(key,geo);
    constexpr int side=world::MapTile::side;
    const float original=world::waterCoverage(mapWindow,*map,float(uv[0]*side),float(uv[1]*side));
    const auto p=meters(east,north,0);
    bool spill=false;
    const auto plane=waterPlane(terrainIndex(p.x-gridCenter.x),terrainIndex(p.y-gridCenter.y),nullptr,&spill);
    if(hangarReady && !sailingFrame && !remoteFlight() && hall.rampFootprint(east,north)) {
        float bank;
        const float depth=bottomDepth(geo,bank);
        return waterColumn(p,depth,groundHeight(p,nullptr),bank).coverage;
    }
    if(!plane || (original<.5f && !spill)) return original;
    const float ground=groundHeight(p,nullptr);
    if(original<.5f)
        return *plane>ground ? std::min(1.f,.5f+(*plane-ground)/unitsPerMeter) : original;
    if(*plane>=ground) return original;
    float bank;
    const float depth=bottomDepth(geo,bank);
    return waterColumn(p,depth,ground,bank).coverage;
}

Vector2 EngineScene::currentAt(float east,float north) {
    const auto geo=locationAt(meters(east,north,0));
    const auto wind=boat.water.breeze;
    return world::waterCurrent(mapWindow,depthWindow,geo,[&](float dx,float dy) {
        return terrainHeightAt(meters(east+dx,north+dy,0))/unitsPerMeter;
    },{wind.x,wind.y},currents.get());
}

void EngineScene::updateLaunchCurrent() {
    boat.water.updateCurrent(boat.x,boat.y,[this](float a,float b){return currentAt(boatDatumX()+a,b);});
}

world::Sounding EngineScene::boatDepth() const {
    const auto p=meters(boatDatumX()+boat.x,boat.y,0);
    const auto geo=locationAt(p);
    const auto key=world::tileFor(geo,13);
    const auto uv=world::tileUv(key,geo);
    const float cell=float(world::DepthTile::circumference*std::cos(geo.latitude_deg*std::numbers::pi/180)
                           /(world::tileSide(key.zoom)*world::MapTile::side));
    auto depth=world::sounding(depthWindow,mapWindow,key,float(uv[0]),float(uv[1]),cell);
    float bank;
    const float reference=bottomDepth(geo,bank);
    depth.meters=waterColumn(p,reference,groundHeight(p,nullptr),bank).depth;
    return depth;
}

world::WorkshopBearing EngineScene::berthBearing() const {
    const auto dock=boat.dockPoint;
    if(!sailingFrame)
        return {0,boat.dockDistance(),std::atan2(dock.x-boat.x,dock.y-boat.y)};
    const auto berth=world::FloatingOrigin::fromEcef(planetWorld.localFrame().toEcef(
        world::LocalPosition{boatDatumX()+dock.x,dock.y,0}));
    return world::bearingTo(locationAt(boatPosition()),berth);
}

void EngineScene::recenterLaunch() {
    // Leave the workshop frame only beyond the maximum render radius.
    // Rejoin it before the dock comes into view. Keep the streamed tiles
    // and vertical datum; only the horizontal projection has changed.
    const float east=boatDatumX()+boat.x,north=boat.y;
    const bool far=std::hypot(east,north)>18000;
    if(!far && !sailingFrame) return;
    const auto geo=locationAt(meters(east,north,0));
    if(sailingFrame && world::bearingTo(geo,getGlobalLocation()).distance_m<16000)
        setSailingFrame(std::nullopt);
    else if(far) setSailingFrame(world::LocalFrame(geo));
    else return;
    const auto local=terrainFrame().toLocal(geo);
    boat.x=local.east_m-boatDatumX();
    boat.y=local.north_m;
    boat.water.translate(local.east_m-east,local.north_m-north);
    observer=meters(local.east_m,local.north_m,0);
}

void EngineScene::setSailingFrame(std::optional<world::LocalFrame> frame) {
    const auto prior=terrainFrame();
    sailingFrame=std::move(frame);
    // Every launch and its ropes share one tangent frame. Keep far-away
    // hulls out of local physics until the camera returns to their region.
    for(size_t id=0;id<launches.size();++id) {
        if(id==activeLaunch) continue;
        auto& b=launchAt(id);
        auto& site=launches[id].distant;
        const float x=boatDatumX()+b.x;
        if(!site) site=world::FloatingOrigin::fromEcef(prior.toEcef(world::LocalPosition{x,b.y,0}));
        const auto p=terrainFrame().toLocal(*site);
        if(std::hypot(p.east_m,p.north_m,p.up_m)>45000) continue;
        const float dx=p.east_m-x,dy=p.north_m-b.y;
        b.x=p.east_m-boatDatumX();
        b.y=p.north_m;
        b.water.translate(dx,dy);
        b.rig.translate({dx,dy,0});
        site.reset();
    }
    resetTerrainFrame();
    terrainMeshDirty=true;
}

void EngineScene::observeLaunch(float seconds, Vector3& freeEye) {
    // Let the launch coast under its existing throttle while scouting.
    // Don't run it on a remote search destination's shoreline or weather.
    if(!boat.aboard || !boatInMeshRange(freeEye) || !mappedWater(boatDatumX()+boat.x,boat.y).has_value()) return;
    const auto frame=terrainFrame();
    advanceLaunch(seconds,{});
    fishing.advance(seconds,boat.groundSpeed(),false,false,false);
    // A long voyage can move the simulation origin while the camera is
    // detached. Keep the observer geographically stationary across that cut.
    const auto& origin=terrainFrame().origin();
    if(frame.origin().latitude_deg!=origin.latitude_deg || frame.origin().longitude_deg!=origin.longitude_deg) {
        world::LocalPosition old{freeEye.x/unitsPerMeter,freeEye.y/unitsPerMeter,0};
        old.up_m=-(old.east_m*old.east_m+old.north_m*old.north_m)/12742000.f;
        const auto local=terrainFrame().toLocal(frame.toEcef(old));
        freeEye.x=local.east_m*unitsPerMeter;
        freeEye.y=local.north_m*unitsPerMeter;
    }
}

// The vehicle, not the camera or the selected render LOD, owns this
// small collision list. Refresh on a map change or after 8 m of travel.
void EngineScene::refreshBarriers(Vector2 center,bool launch,bool spawning) {
    // Boats and placement probes need truck footprints. Truck physics
    // resolves both moving bodies together, never as fixed scenery.
    if(barrierCenter && launch==launchBarriers && Vector2DistanceSqr(center,*barrierCenter)<64) {
        barriers.resize(staticBarrierCount);
        truckBarriers(center,launch || spawning);
        return;
    }
    barrierCenter=center;
    launchBarriers=launch;
    barriers.clear();
    constexpr float u=unitsPerMeter;
    const auto near=[&](auto p,float radius) {
        const float reach=radius+(truck.winch.connected() ? Winch::limit+21 : 18)*u;
        return std::abs(p.x-center.x*u)<reach && std::abs(p.y-center.y*u)<reach;
    };
    if(!sailingFrame && !remoteFlight()) {
        using Base=hangar::Footings;
        for(int i=0;i<Base::bays;++i) {
            const float run=Base::run(i),x=hall.fore_m+run;
            const float top=hall.slipHeight_m(run)-Base::capDrop;
            if(!near(meters(x,0,top),hall.rampHalfWidth_m*u)) continue;
            for(size_t j=0;j<Base::rows.size();++j) {
                const float half=footings.lengths[i][j]*.5f;
                if(half>0) barriers.push_back({x,Base::rows[j],top-half,1,0,Base::radius,Base::radius,half,0});
            }
        }
        const float z=hall.floor_m;
        const float hw=hall.halfWidth_m, mid=.5f*(hall.aft_m+hall.fore_m);
        const float halfLength=.5f*(hall.fore_m-hall.aft_m);
        if(launch) {
            const float bottom=z-footings.foundationDepth,top=z+hall.ridge_m;
            barriers.push_back({mid,0,.5f*(top+bottom),1,0,halfLength,hw,.5f*(top-bottom),0});
        } else {
            // The doors are slid aside. Leave the ramp throats open, but
            // keep the exposed ends of the foundation solid on either side.
            for(float side:{-1.f,1.f}) {
                barriers.push_back({mid,side*(hw-.16f),z,1,0,halfLength,.18f,hall.eaves_m,0});
                for(float x:{hall.aft_m,hall.fore_m}) {
                    const float outside=x==hall.aft_m ? -1.f : 1.f;
                    for(int leaf=0;leaf<2;++leaf) {
                        const auto [p,r]=hall.doorLeaf(outside,side,leaf);
                        barriers.push_back({p[0],p[1],p[2],1,0,r[0],r[1],r[2],0});
                    }
                    const float drop=.5f*footings.foundationDepth;
                    barriers.push_back({x-outside*.1f,side*.5f*(hw+hall.rampHalfWidth_m),z-drop,
                                        1,0,.1f,.5f*(hw-hall.rampHalfWidth_m),drop,0});
                }
            }
            const auto stand=test_stand::layout(hangarModel);
            const float aft=stand.deckX_m[0]-2.3f;
            const float fore=std::max(stand.propellerHubX_m+.3f,stand.deckX_m[0]+5.1f);
            barriers.push_back({.5f*(aft+fore),0,z+1.5f,1,0,.5f*(fore-aft),stand.deckHalfWidth_m+2,1.5f,0});
        }
    }
    if(!launch) crossingBarriers(center);
    appendRouteBarriers(center,launch);
    const auto solids=[&](std::span<const Instance> items,bool trunk=false) {
        for(const auto& item:items) {
            const auto p=item.positionAngle,s=item.sizeTint;
            if(!near(p,trunk ? 1.4f*u : s.x+s.y)) continue;
            const float depth=trunk || s.w<0 ? 0.f : foundationDepth(item);
            const auto species=trunk ? foliage::speciesOf(int(s.w)) : foliage::oak;
            const float radius=trunk ? std::clamp(s.x/u*(foliage::shrub(species)?.27f:
                species==foliage::baobab?.21f:species==foliage::coastRedwood?.10f:.07f),.07f,1.4f) : 0;
            barriers.push_back({p.x/u,p.y/u,(p.z+.5f*(s.z-depth))/u,std::cos(p.w),std::sin(p.w),
                                trunk ? radius : s.x/u,trunk ? radius : s.y/u,.5f*(s.z+depth)/u,0,
                                trunk ? unsigned(&item-trees->data())+1u : 0u});
        }
    };
    for(const auto& patch:buildingPatches) if(near(patch.center,patch.radius)) {
        solids(std::span(houses).subspan(patch.firstHouse,patch.houseCount));
        solids(std::span(towers).subspan(patch.firstTower,patch.towerCount));
    }
    for(const auto& patch:treePatches) if(near(patch.center,patch.radius))
        solids(std::span(*trees).subspan(patch.first,patch.count),true);
    staticBarrierCount=barriers.size();
    truckBarriers(center,launch || spawning);
}

void EngineScene::advanceLaunch(float seconds,Launch::Controls controls) {
    if(!boat.aboard && !boat.tow && !boat.adrift) return;
    if(boat.aboard && !boat.tow && !boat.rig.winch.connected() &&
       !boat.rig.anchor.deployed() && !boat.rig.mooring.deployed()) recenterLaunch();
    advancePair({Kind::boat,activeLaunch},seconds,{},controls);
}

const workshop::LaunchBed* EngineScene::launchBed(size_t id) {
    const auto& b=launchAt(id);
    // A missing chart is unknown, but an all-dry chart is solid ground.
    // In particular a tow can carry a hull well outside the wake grid's
    // last wet sample. Never interpret that as unlimited deep water.
    if(!mappedCoverage(boatDatumX()+b.x,b.y).has_value()) return nullptr;
    // Share soundings across all tow/winch substeps. Rebuild only on
    // crossing a metre boundary or receiving new map, depth or DEM data.
    auto& slot=launches[id];
    auto& bed=slot.bed;
    if(!bed || slot.bedRevision!=terrainGeneration || !bed->centered(b.x,b.y)) {
        bed.emplace().fill(b.x,b.y,[&](float a,float north) {
            const auto p=meters(boatDatumX()+a,north,0);
            float bank;
            const float reference=bottomDepth(locationAt(p),bank);
            return waterColumn(p,reference,groundHeight(p,nullptr),bank);
        });
        slot.bedRevision=terrainGeneration;
    }
    return &*bed;
}

void EngineScene::launchObstacles(Vector2 center,std::optional<size_t> skip) {
    if(remoteFlight()) return;
    for(size_t id=0;id<launches.size();++id) {
        auto& b=launchAt(id);
        const float x=boatDatumX()+b.x;
        if(skip==id || launches[id].distant || launches[id].waitingForBerth || !b.layout ||
           std::hypot(x-center.x,b.y-center.y)>10+b.shaft) continue;
        const float c=std::cos(b.heading),s=std::sin(b.heading),z=boatPosition(b).z/unitsPerMeter;
        b.rod=id==activeLaunch ? std::optional{fishing.rod()} : std::nullopt;
        for(auto part:b.colliders()) {
            barriers.push_back({x+c*part.x-s*part.y,b.y+s*part.x+c*part.y,z+part.z,c,s,
                                part.halfLength,part.halfWidth,part.halfHeight,0});
        }
    }
}

void EngineScene::stepLaunch(size_t id,float seconds,Launch::Controls controls) {
    auto& b=launchAt(id);
    b.rod=id==activeLaunch ? std::optional{fishing.rod()} : std::nullopt;
    const bool savedWaiting=waitingForMap;
    waitingForMap=false;
    const float x=b.x,y=b.y,heading=b.heading;
    b.water.follow(x-2*std::cos(heading),y-2*std::sin(heading));
    b.water.setBanks([&](float a,float north){return mappedCoverage(boatDatumX()+a,north).value_or(1.f);});
    const auto* bottom=launchBed(id);
    if(!bottom) {
        // Wait for coverage without integrating a frame of phantom
        // open-water dynamics on a previously dry or grounded boat.
        waitingForMap=b.aboard || savedWaiting;
        return;
    }
    b.water.updateCurrent(b.x,b.y,[this](float a,float y){return currentAt(boatDatumX()+a,y);});
    refreshBarriers({boatDatumX()+x,y},true);
    launchObstacles({boatDatumX()+x,y},id);
    const auto& rig=b.rig;
    if(rig.winch.connected() || rig.anchor.deployed() || rig.mooring.deployed()) {
        alignLaunchRopes(id);
        for(float left=std::min(seconds,.1f);left>0;) {
            const float dt=std::min(left,.008f);
            stepRig(b,dt,controls);
            b.advance(dt,controls,bottom);
            controls.lamp=controls.pull=false;
            left-=dt;
        }
    } else {
        b.lines={};
        b.advance(seconds,controls,bottom);
    }
    using namespace planar_contact;
    const auto pieces=b.colliders();
    const auto cg=Vector3Transform(b.hull.cg,b.attitude());
    const float datum=boatDatumX(),z=boatPosition(b).z/unitsPerMeter;
    waterSpray[0].collect(b.splashes,{datum,0,z-b.originHeight()});
    // Sweep both translation and rotation. Resolve in world coordinates
    // so a change of heading cannot turn a slide into a rebound.
    const float turn=std::remainder(b.heading-heading,tau);
    const int steps=std::max(1,int(std::ceil((std::hypot(b.x-x,b.y-y)+(2.4f+b.shaft)*std::abs(turn))/.12f)));
    Vector2 travel{(b.x-x)/steps,(b.y-y)/steps};
    float rotation=turn/steps;
    const float c=std::cos(b.heading),s=std::sin(b.heading);
    Vector2 velocity{c*b.speed-s*b.sway,s*b.speed+c*b.sway};
    Vector2 safe{x,y};
    float angle=heading;
    bool touched=false;
    VegetationImpact impact;
    for(int i=0;i<steps;++i) {
        const float next=angle+rotation;
        const Vector2 forward{std::cos(next),std::sin(next)};
        auto pos=Vector2Add(safe,travel);
        const auto separate=[&](Contact hit,float arm,float height) {
            touched=true;
            const auto n=hit.normal;
            impact.record(hit,-Vector2DotProduct(n,velocity)-arm*b.yaw,b.hull.mass);
            pos=Vector2Add(pos,Vector2Scale(n,hit.depth+.004f));
            const auto local=localNormal(n,{c,s});
            const auto motion=localNormal(velocity,{c,s});
            tip(local,motion.x,motion.y,cg.z-height,
                b.hull.mass,b.hull.rollInertia,b.hull.pitchInertia,b.rollRate,b.pitchRate);
            slide(n,velocity.x,velocity.y);
            slide(n,travel.x,travel.y);
            limitTurn(arm,std::max(0.f,Vector2DotProduct(n,velocity)),b.yaw);
            limitTurn(arm,std::max(0.f,Vector2DotProduct(n,travel)),rotation);
        };
        bool clear=false;
        for(int pass=0;pass<5;++pass) {
            const Vector2 center{datum+pos.x,pos.y};
            Contact wall;
            float arm=0,height=0;
            for(const auto& part:pieces) {
                const Vector2 origin{center.x-part.y*forward.y,center.y+part.y*forward.x};
                const Footprint shape{part.x,part.halfLength,part.halfWidth};
                const auto hit=deepest(barriers,shape,origin,forward,
                                       z+part.z-part.halfHeight,z+part.z+part.halfHeight);
                if(hit.depth<=wall.depth) continue;
                wall=hit;
                const auto n=localNormal(hit.normal,forward);
                arm=lever(shape,n)-cg.x*n.y-(part.y-cg.y)*n.x;
                height=part.z;
            }
            if(wall.depth>0) {
                separate(wall,arm,height);
                continue;
            }
            // Find the driest waterline sample. The gradient of the same
            // interpolated coverage used for rendering points into water.
            float wet=.5f;
            Vector2 point{},offset{};
            const auto probe=[&](float a,float lateral) {
                const Vector2 r{forward.x*a-forward.y*lateral,forward.y*a+forward.x*lateral};
                const auto p=Vector2Add(center,r);
                auto value=mappedCoverage(p.x,p.y);
                if(!value) waitingForMap=true;
                else if(*value<wet) { wet=*value; point=p; offset=r; }
            };
            probe(0,0);
            for(int j:{0,2,4,6,8}) {
                const auto station=workshop::LaunchHull::lines[j];
                probe(station.x,station.width);
                probe(station.x,-station.width);
            }
            if(waitingForMap) break;
            if(wet>=.5f) { clear=true; break; }
            const auto sample=[&](float dx,float dy) {
                return mappedCoverage(point.x+dx,point.y+dy).value_or(wet);
            };
            constexpr float h=.35f;
            const Vector2 gradient{sample(h,0)-sample(-h,0),sample(0,h)-sample(0,-h)};
            const float length=Vector2Length(gradient);
            // A gentle bank is a contact surface, not a vertical wall.
            // Test the land grade separately from the submerged bed.
            // On an entirely dry footprint the bed solve still applies.
            if(length<.0001f) { clear=true; break; }
            const Vector2 inward=Vector2Scale(gradient,1/length);
            const auto top=[&](float d) {
                return launchWaterline(meters(point.x+d*inward.x,point.y+d*inward.y,0))/unitsPerMeter;
            };
            const float rise=top(-1.f)-top(.5f);
            // A glancing scrape with too little transverse energy to
            // lift the keel slides along the bank, not into it.
            const float into=-Vector2DotProduct(velocity,inward);
            constexpr float draft=-workshop::LaunchHull::lines[4].keel;
            const bool graze=std::abs(Vector2DotProduct(inward,forward))<.4f &&
                into>0 && into*into<2*9.81f*draft && !b.tow && !rig.winch.connected() &&
                (.5f-wet)*2*h/length<.18f;
            if(rise<=1.5f*.35f && !graze) { clear=true; break; }
            separate({inward,std::min(.75f,(.5f-wet)*2*h/length)},offset.x*inward.y-offset.y*inward.x,-b.originHeight());
        }
        if(!clear) {
            // Unknown coverage or a trapped hull: retain the last safe pose
            // rather than inventing a normal.
            if(waitingForMap || !touched) velocity={};
            b.yaw=0;
            touched=true;
            break;
        }
        safe=pos;
        angle=next;
    }
    shakeTree(impact);
    if(touched) {
        b.x=safe.x;
        b.y=safe.y;
        b.heading=std::remainder(angle,tau);
        const Vector2 forward{std::cos(angle),std::sin(angle)};
        const auto local=localNormal(velocity,forward);
        b.speed=local.x;
        b.sway=local.y;
        b.water.follow(b.x-2*forward.x,b.y-2*forward.y);
    }
    if(!b.aboard) waitingForMap=savedWaiting;
}

EngineScene::RainSurface EngineScene::rainSurfaceAt(float x, float y) const {
    const float ground=terrainHeightAt(meters(x,y,0))/unitsPerMeter;
    if(renderWorkshop && !remoteFlight()) {
        if(x>=hall.aft_m-.4f && x<=hall.fore_m+.4f && std::abs(y)<=hall.halfWidth_m+.3f)
            return {hall.floor_m+hall.roofHeight_m(y)+.09f,false};
        if(const auto ramp=hall.rampHeight_m(x,y); ramp && *ramp>=ground) return {*ramp,false};
    }
    return {ground,mappedWater(x,y).value_or(false)};
}

float EngineScene::rainIntensity() const {
    if (!weather.valid || weather.precipitation_mm_h < .03f ||
        weather.snowfall_mm_h > weather.precipitation_mm_h*.35f) return 0;
    return std::clamp(weather.precipitation_mm_h/8.f,.08f,1.f);
}

void EngineScene::buildWeatherEffects() {
    if (!weather.valid || std::max(weather.precipitation_mm_h, weather.snowfall_mm_h) < .03f) return;
    const float rain = rainIntensity();
    const bool snow = rain == 0;
    const float speed = snow ? 2.2f : 12.f, period = snow ? 4.5f : 1.65f;
    const float intensity = snow ? std::clamp(weather.snowfall_mm_h/8.f,.08f,1.f) : rain;
    const auto eye = Vector3Scale(observer,1/unitsPerMeter);
    const double cycle = weatherSeconds()/period;
    const auto random = [](unsigned seed) { return float(world::mixBits(seed) >> 8) / 16777216.f; };
    // Test the whole streak or splash cube, not just its centre. The arch is
    // highest at the point in the particle's bounds nearest the centreline.
    const auto covered = [&](Vector3 a,Vector3 b,float radius) {
        if (!renderWorkshop || std::max(a.x,b.x)+radius < hall.aft_m-.4f ||
            std::min(a.x,b.x)-radius > hall.fore_m+.4f) return false;
        const float y = std::clamp(0.f,std::min(a.y,b.y)-radius,std::max(a.y,b.y)+radius);
        return std::abs(y)<=hall.halfWidth_m+.3f &&
               std::min(a.z,b.z)-radius < hall.floor_m+hall.roofHeight_m(y)+.09f;
    };
    // Index by ground cell, not camera position: impacts stay put while walking.
    // Time zero is contact; reconstruct the incoming trajectory backwards in ENU.
    constexpr float spacing = 2.f;
    const int cx = int(std::floor(eye.x/spacing)), cy = int(std::floor(eye.y/spacing));
    for (int j=cy-11;j<=cy+11;++j) for (int i=cx-11;i<=cx+11;++i) {
        const unsigned cell = world::mixBits(unsigned(i)) ^ (unsigned(j)*2654435761u);
        const double phase = cycle + random(cell);
        const float t = float(phase-std::floor(phase))*period - (period-.28f);
        const unsigned seed = cell + unsigned(std::int64_t(std::floor(phase)))*92821u;
        if (random(seed+1) > .3f+.7f*intensity) continue;
        const float x = (i+random(seed+2))*spacing, y = (j+random(seed+3))*spacing;
        const auto hit = rainSurfaceAt(x,y);
        const float bottom = std::max(hit.height_m,eye.z-(snow ? 4.f : 7.f));
        if (t >= 0) {
            if (snow || bottom > hit.height_m) continue;
            for (int k=0;k<3;++k) {
                const float angle = 6.283185f*random(seed+4)+2.0944f*k;
                const float px=x+.75f*t*std::cos(angle), py=y+.75f*t*std::sin(angle);
                const float z=bottom+.035f+t*(1.38f-4.905f*t);
                const float d=.034f-.075f*t;
                const Vector3 drop{px,py,z};
                if (covered(drop,drop,d)) continue;
                box(vertices,meters(px,py,z),meters(d,d,d),
                    { .62f,.83f,1.f,(hit.water ? .92f : .76f)*(1-t/.28f) });
            }
            continue;
        }
        const auto position = [&](float age) {
            return Vector3{x+weather.windEast_m_s*age,y+weather.windNorth_m_s*age,bottom-speed*age};
        };
        const auto p=position(t), tail=position(t-.032f);
        if (snow) {
            const float size=.035f+.045f*random(seed+5);
            if (p.z > bottom+size && !covered(p,p,size))
                box(vertices,meters(p.x,p.y,p.z),meters(size,size,size),{.92f,.96f,1,.28f+.42f*intensity});
        } else {
            if (covered(p,tail,.012f)) continue;
            tube(vertices,meters(tail.x,tail.y,tail.z),meters(p.x,p.y,p.z),
                 .012f*unitsPerMeter,.007f*unitsPerMeter,{.45f,.68f,.92f,.18f+.3f*intensity},false,6);
        }
    }
}

/*
    Exhaust smoke as short streaklines, like the rake's: each outlet releases puffs as its gas leaves, carried by
    the CFD air plus the exhaust jet, which mixes into the air and slows within a few centimetres, while the hot
    gas rises. They carry the outlet's smoke density at release and are gone within a second.
*/
void EngineScene::advanceExhaust(float dt, const EngineSceneState<float>& state, CFD_simulation* airflow) {
    const auto field = airflow ? airflow->getField() : nullptr;
    if (!field || field->empty() || field->solid.size() != field->velocity_m_s.size()) {
        exhaustLines.clear();
        return;
    }
    dt = std::min(dt, 0.1f);
    const auto outlets = exhaustOutlets(state);
    exhaustLines.resize(outlets.size());
    const auto [rotation, offset] = blockPose(state);
    const float spacing_m = 0.6f * field->cell_m;
    constexpr std::size_t maxPuffs = 240;
    constexpr int maxReleases = 24;
    constexpr float rise_m_s = 0.8f;
    constexpr float mixed_s = 0.12f;     // older puffs have left the outlet and its stub behind
    const auto move = [&](const SmokeLine& line, SmokePuff& puff, float from_s, float seconds) {
        carry(*field, puff.position_m, seconds);
        const float jet = exhaustJetDecay_s * (std::exp(-from_s / exhaustJetDecay_s)
                                               - std::exp(-(from_s + seconds) / exhaustJetDecay_s));
        for (int axis = 0; axis < 3; ++axis) {
            puff.position_m[axis] += line.jet_m_s[axis] * jet;
        }
        puff.position_m[2] += rise_m_s * seconds;
    };
    for (std::size_t i = 0; i < outlets.size(); ++i) {
        const auto& outlet = outlets[i];
        auto& line = exhaustLines[i];
        const auto rim = Vector3Scale(Vector3Add(Vector3Transform(outlet.rim, rotation), offset), 1 / unitsPerMeter);
        const auto axis = Vector3Transform(outlet.axis, rotation);
        line.nozzle_m = {rim.x, rim.y, rim.z};
        line.jet_m_s = {axis.x * exhaustJet_m_s, axis.y * exhaustJet_m_s, axis.z * exhaustJet_m_s};
        line.radius_m = outlet.radius / unitsPerMeter;
        const float density = outlet.route < outletPlumes.size() ? outletPlumes[outlet.route].smoke : 0.0f;
        std::vector<SmokePuff> next;
        next.reserve(std::min(maxPuffs, line.puffs.size() + maxReleases));
        int releases = 0;
        if (density > 0.02f) {
            const auto air = field->sampleAirVelocity(line.nozzle_m);
            line.travel_m += (std::hypot(air[0], air[1], air[2]) + exhaustJet_m_s) * dt;
            releases = std::min(int(line.travel_m / spacing_m), maxReleases);
            line.travel_m = releases == maxReleases ? 0 : line.travel_m - float(releases) * spacing_m;
        } else {
            line.travel_m = 0;
        }
        for (int j = 0; j < releases; ++j) {
            SmokePuff puff{line.nozzle_m, dt * float(j) / float(releases), true};
            puff.density = density;
            move(line, puff, 0, puff.age_s);
            puff.fade_s = puff.age_s;
            next.push_back(puff);
        }
        for (auto puff : line.puffs) {
            const float from_s = puff.age_s;
            puff.age_s += dt;
            puff.fade_s += dt * smokeFadeRate(puff.speed_m_s);
            if (puff.fade_s >= exhaustLife_s || next.size() >= maxPuffs) {
                break;
            }
            move(line, puff, from_s, dt);
            if (puff.age_s > mixed_s && !isOpenAir(*field, puff.position_m)) {
                if (!next.empty()) {
                    next.back().joinedToOlder = false;
                }
                continue;
            }
            const auto v = field->sampleAirVelocity(puff.position_m);
            puff.speed_m_s = std::hypot(v[0], v[1], v[2]);
            next.push_back(puff);
        }
        line.puffs = std::move(next);
    }
}

/*
    The launch is outside the workshop CFD domain. Keep these puffs in the
    boat's frame and carry them with the apparent wind: the canal breeze is
    reduced by the boat's forward and lateral travel, so a moving launch
    leaves a visible wake-like exhaust tube behind it.
*/
void EngineScene::advanceBoatExhaust(float dt) {
    const auto outlets = exhaustOutlets(boat.rotor);
    dt = std::min(dt, 0.1f);
    boatExhaustLines.resize(outlets.size());
    const auto wind = boat.water.breeze;
    const Vector2 boatVelocity{boat.speed * std::cos(boat.heading) - boat.sway * std::sin(boat.heading),
                               boat.speed * std::sin(boat.heading) + boat.sway * std::cos(boat.heading)};
    const Vector2 relativeWorld{wind.x - boatVelocity.x, wind.y - boatVelocity.y};
    const float forward = relativeWorld.x * std::cos(boat.heading) + relativeWorld.y * std::sin(boat.heading);
    const float lateral = -relativeWorld.x * std::sin(boat.heading) + relativeWorld.y * std::cos(boat.heading);
    const std::array<float, 3> air{forward, lateral, 0};
    constexpr float spacing_m = 0.05f;
    constexpr std::size_t maxPuffs = 240;
    constexpr int maxReleases = 24;
    constexpr float jetSpeed_m_s = 11;
    constexpr float jetDecay_s = 0.045f;
    constexpr float rise_m_s = 0.8f;
    const auto move = [&](const SmokeLine& line, SmokePuff& puff, float from_s, float seconds) {
        const float jet = jetDecay_s * (std::exp(-from_s / jetDecay_s) -
                                       std::exp(-(from_s + seconds) / jetDecay_s));
        for (int axis = 0; axis < 3; ++axis)
            puff.position_m[axis] += (air[axis] * seconds) + line.jet_m_s[axis] * jet;
        puff.position_m[2] += rise_m_s * seconds;
    };
    for (std::size_t i = 0; i < outlets.size(); ++i) {
        const auto& outlet = outlets[i];
        auto& line = boatExhaustLines[i];
        const auto pipe = launchTailpipe(outlet, i);
        line.nozzle_m = {pipe.rim.x, pipe.rim.y, pipe.rim.z};
        line.jet_m_s = {-jetSpeed_m_s, 0, 0};
        line.radius_m = pipe.radius;
        const auto gas = outlet.route < boat.rotor.pipeGas.size()
                             ? boat.rotor.pipeGas[outlet.route] : EngineSceneState<float>::Gas{};
        const float gasSmoke = std::clamp(gas.exhaustFraction, 0.0f, 1.0f);
        // Some fitted boat layouts do not expose per-route gas parcels in the
        // view state. Keep the visual smoke tied to running exhaust in that
        // case, while still using the gas fraction whenever it is available.
        const float density = std::clamp(std::max(gasSmoke, 0.35f) *
                                         std::min(std::abs(boat.rpm) / 1800.f, 1.f), 0.f, 1.f);
        std::vector<SmokePuff> next;
        next.reserve(std::min(maxPuffs, line.puffs.size() + maxReleases));
        const float feed = std::max(std::hypot(air[0] + line.jet_m_s[0], air[1] + line.jet_m_s[1],
                                               air[2] + line.jet_m_s[2]), 0.05f);
        if (density > 0.02f) {
            line.travel_m += feed * dt;
            const int releases = std::min(int(line.travel_m / spacing_m), maxReleases);
            line.travel_m -= float(releases) * spacing_m;
            for (int j = 0; j < releases; ++j) {
                SmokePuff puff{line.nozzle_m, dt * float(j) / std::max(1, releases), true};
                puff.density = density;
                move(line, puff, 0, puff.age_s);
                puff.fade_s = puff.age_s;
                next.push_back(puff);
            }
        } else {
            line.travel_m = 0;
        }
        for (auto puff : line.puffs) {
            const float from_s = puff.age_s;
            puff.age_s += dt;
            puff.fade_s += dt * smokeFadeRate(std::hypot(air[0], air[1], air[2]));
            if (puff.fade_s >= exhaustLife_s || next.size() >= maxPuffs) break;
            move(line, puff, from_s, dt);
            next.push_back(puff);
        }
        line.puffs = std::move(next);
    }
}

// Each outlet's streakline as a smooth grey tube from the rim, swelling fast as the gas mixes into the air and
// paling and fading as it thins.
void EngineScene::buildExhaust(std::vector<EngineSceneVertex>& mesh,std::span<const SmokeLine> lines,
                               Matrix rotation, Vector3 origin,std::vector<std::uint32_t>* indices) const {
    const float spacing = smokeCell_m * unitsPerMeter;
    const float breakLength = 24 * smokeCell_m;
    const auto world = [&](const std::array<float, 3>& p) {
        return Vector3Add(Vector3Transform(meters(p[0], p[1], p[2]), rotation), origin);
    };
    std::vector<SmokeNode> run;
    std::vector<SmokeNode> samples;
    for (const auto& line : lines) {
        const auto radius = [&](float age_s, float fade_s) {
            const float left = std::clamp(1 - fade_s / exhaustLife_s, 0.0f, 1.0f);
            return std::min(line.radius_m * (0.8f + 9 * age_s), 0.12f) *
                   std::sqrt(std::min(left / 0.4f, 1.0f)) * unitsPerMeter;
        };
        const auto material = [&](const SmokePuff& puff) {
            const float left = std::max(1 - puff.fade_s / exhaustLife_s, 0.0f);
            const float shade = 0.22f + 0.30f * std::min(puff.age_s / exhaustLife_s, 1.0f);
            return Vector4{shade, shade + 0.02f, shade + 0.04f,
                           0.6f * std::sqrt(std::clamp(puff.density, 0.0f, 1.0f)) * left * left};
        };
        run.clear();
        auto from = line.nozzle_m;
        bool joined = !line.puffs.empty() && line.puffs.front().age_s < 0.1f;
        bool atNozzle = joined;
        if (joined) run.push_back({world(from), radius(0, 0), material(line.puffs.front())});
        for (const auto& puff : line.puffs) {
            const float gap = std::hypot(puff.position_m[0] - from[0], puff.position_m[1] - from[1],
                                         puff.position_m[2] - from[2]);
            if (!joined || gap >= breakLength) {
                exhaustSmokeTube(mesh, run, atNozzle, spacing, samples,indices);
                run.clear();
                atNozzle = false;
            }
            run.push_back({world(puff.position_m), radius(puff.age_s, puff.fade_s), material(puff)});
            from = puff.position_m;
            joined = puff.joinedToOlder;
        }
        exhaustSmokeTube(mesh, run, atNozzle, spacing, samples,indices);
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
            const auto first = mesh.size();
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
            const auto xAxis = Vector3Normalize(Vector3Subtract(at(Vector3Add(centre,{1,0,0})),inside));
            const auto yAxis = Vector3Normalize(Vector3Subtract(at(Vector3Add(centre,{0,1,0})),inside));
            for (auto k = first; k < mesh.size(); ++k) {
                const auto delta = Vector3Subtract(mesh[k].position,inside);
                const auto nx = Vector3Scale(xAxis,Vector3DotProduct(xAxis,delta)/(radii.x*radii.x));
                const auto ny = Vector3Scale(yAxis,Vector3DotProduct(yAxis,delta)/(radii.y*radii.y));
                mesh[k].normal = Vector3Normalize(Vector3Add(Vector3Add(nx,ny),{0,0,delta.z/(radii.z*radii.z)}));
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

void EngineScene::setTerrainTile(world::TerrainTile tile) {
    setElevationData(std::make_shared<const world::TerrainTile>(std::move(tile)));
}

void EngineScene::setElevationData(world::ElevationData data) {
    if(!data) return;
    const auto& tile=*data;
    if (!tile.valid()) return;
    if(auto it=terrainTiles.find(tile.key);it!=terrainTiles.end() && it->second==data) return;
    if (!terrainCenter) terrainCenter = tile.key;
    const auto& origin = terrainFrame().origin();
    // A broad DEM often wins the race after a long flight. It can
    // establish a provisional datum even before the local parent arrives.
    constexpr int localZoom=world::StreamPolicy{}.localZoom;
    if ((tile.key.zoom==localZoom-2 || (tile.key.zoom==localZoom-4 && !coarseDockHeight)) &&
        world::tileContains(tile.key, origin)) {
        const auto uv = world::tileUv(tile.key, origin);
        const float h=tile.sample(uv[0],uv[1]);
        if(std::isfinite(h)) coarseDockHeight=h;
    }
    if (!terrainReferenceSet && tile.key.zoom == world::StreamPolicy{}.localZoom
        && world::tileContains(tile.key, origin)) {
        const auto uv = world::tileUv(tile.key, origin);
        const float h=tile.sample(uv[0],uv[1]);
        if(std::isfinite(h)) {
            terrainSourceReference_m=h;
            terrainReference_m=h-terrainBase_m;
            terrainReferenceSet=true;
        }
    }
    terrainTiles[tile.key] = std::move(data);
    ++routeInputRevision;
    terrainMeshDirty = true;
}

void EngineScene::evictTerrainTiles(const std::vector<world::TileKey>& visible) {
    // The dock datum is a scalar, not a dependency on a resident tile.
    const auto center = visible.empty() ? std::optional<world::TileKey>{} : std::optional{visible.front()};
    if (terrainCenter != center) {
        ++routeInputRevision;
        if(terrainWork.valid() && !coversObserver(submittedCenter,center,terrainLod))
            terrainStop.request_stop();
        // Keep overlapping ground while the next grid builds. Beyond
        // the horizon, retire projected geometry and masks immediately.
        if(meshOrigin && (!center || world::tileSteps(*meshOrigin,*center)>world::StreamPolicy::horizonOuter))
            resetTerrainFrame(false);
        terrainMeshDirty = true;
        localRadius = float(world::StreamPolicy{}.localRadius_m)*world::StreamPolicy::fadeScale*unitsPerMeter;
        if (center && center->zoom==world::StreamPolicy{}.localZoom) {
            // Tile width varies with latitude. Leave half a tile for the
            // observer's movement between grid recentres.
            const auto east=world::LocalFrame(world::tileCenter(*center)).toLocal(world::tileCoordinate(*center,1,.5));
            const float width=2*std::hypot(east.east_m,east.north_m);
            localRadius=std::min(localRadius,world::StreamPolicy::outerRadiusTiles*width*unitsPerMeter);
        }
    }
    terrainCenter = center;
    const auto removed = std::erase_if(terrainTiles, [&visible](const auto& entry) {
        return std::ranges::find(visible, entry.first) == visible.end();
    });
    if (removed) {++routeInputRevision; terrainMeshDirty = true;}
}

void EngineScene::setTerrainLod(int lod) {
    const int next = std::clamp(lod, 0, 4);
    if (next != terrainLod) {
        ++routeInputRevision;
        if(terrainWork.valid()) terrainStop.request_stop();
        terrainLod = next;
        terrainMeshDirty = true;
    }
}

void EngineScene::setTerrainBase(float base_m) {
    if (std::abs(base_m - terrainBase_m) < 1e-5f) return;
    terrainBase_m = base_m;
    terrainMeshDirty = true;
    if (terrainReferenceSet) {
        terrainReference_m = terrainSourceReference_m - terrainBase_m;
    }
}

world::Geodetic EngineScene::locationAt(Vector3 position) const {
    // Invert the horizontal projection used by the renderer. Account for
    // curvature as the free camera moves away from the dock tangent point.
    const auto& frame = terrainFrame();
    world::LocalPosition local{position.x / unitsPerMeter, position.y / unitsPerMeter, 0};
    local.up_m = -(local.east_m * local.east_m + local.north_m * local.north_m) / 12742000.f;
    auto geo = world::FloatingOrigin::fromEcef(frame.toEcef(local));
    geo.height_m = 0;
    return geo;
}

float EngineScene::waterDepthAt(Vector3 p) const {
    float bank;
    const float reference=bottomDepth(locationAt(p),bank);
    return waterColumn(p,reference,groundHeight(p,nullptr),bank).depth;
}

workshop::LaunchBed::Column EngineScene::waterColumn(Vector3 p,float reference,float ground,float bank) const {
    auto column=naturalColumn(p,reference,ground,bank);
    // A solid deck displaces water only above the natural bed. Do not
    // change the chart, terrain mesh or water elevation to accommodate it.
    if(hangarReady && !sailingFrame && !remoteFlight()) {
        const auto deck=hall.rampHeight_m(p.x/unitsPerMeter,p.y/unitsPerMeter);
        if(deck && *deck>=column.surface) return {*deck,0,0};
        if(deck && *deck>column.floor()) column.depth=column.surface-*deck;
    }
    return column;
}

workshop::LaunchBed::Column EngineScene::naturalColumn(Vector3 p,float reference,float ground,float bank) const {
    // Follow the same midpoint weights as the solid mesh, interpolated
    // over its exact diagonal. Keep full chart detail away from the join.
    const float weight=reference>0 ? 1-.5f*shoreWeight(p) : 1.f;
    float surface=ground/unitsPerMeter,depth=reference*weight;
    if(waterSurface.active()) {
        const float x=terrainIndex(p.x-gridCenter.x),y=terrainIndex(p.y-gridCenter.y);
        float basis=ground;
        bool spill=false;
        if(const auto plane=waterPlane(x,y,&basis,&spill,bank)) {
            const float level=*plane/unitsPerMeter;
            if(reference==0 && spill && level>surface)
                return {level,level-surface,std::min(1.f,.5f+level-surface)};
            if(reference==0) return {surface,0,.5f+bank/63.f};
            const float bed=std::lerp(surface,basis/unitsPerMeter-reference,weight);
            depth=std::max(0.f,level-bed);
            surface=std::max(bed,level);
        }
    }
    return {surface,depth,reference>0 && depth==0 ? 0.f : .5f+bank/63.f};
}

float EngineScene::bottomDepth(world::Geodetic geo,float& bank) const {
    bank=-31.5f;
    const auto key=world::tileFor(geo,13);
    const auto& map=mapWindow[world::MapTile::slot(key)];
    if(!map || map->key!=key) return 0;
    constexpr int n=world::MapTile::side;
    const auto uv=world::tileUv(key,geo);
    const float u=float(uv[0]),v=float(uv[1]);
    bank=(world::waterCoverage(mapWindow,*map,u*n,v*n)-.5f)*63;
    if(bank<0) return 0;
    const float cell=float(world::DepthTile::circumference*std::cos(geo.latitude_deg*std::numbers::pi/180)
                           /(world::tileSide(key.zoom)*n));
    return world::fordDepth(depthWindow,mapWindow,key,u,v,cell,bank);
}

float EngineScene::shoreDetailAt(Vector3 p) const {
    // Fade shoreline cuts within the native footprint. Slant range here
    // affects the visible bed, never which elevation measurements we keep.
    const float radius=terrainDetail.fine_m();
    const float range=Vector3Distance(p,observer)/unitsPerMeter;
    const float fade=std::min(160.f,radius-500.f);
    if(range<=radius-fade) return 1;
    const float core=terrain::coreDistance_m((p.x-gridCenter.x)/unitsPerMeter,
        (p.y-gridCenter.y)/unitsPerMeter,(p.z-observer.z)/unitsPerMeter);
    const float inside=std::max(radius-range,terrain::Lod::core_m-core);
    if(inside<=0) return 0;
    // Keep the initial weld and any subsequent river-mouth blend on
    // exactly the same weight as the published vertex.
    return std::round(63*terrain::ElevationBlend::ease(std::min(1.f,inside/fade)))/63;
}

std::optional<float> EngineScene::bedDrop(Vector3 p,Vector2 uv,world::BedCache& cache) const {
    // UVs already carry the continuous Mercator transform, including the
    // wrap at longitude 180. Reject aliases in the toroidal map atlas.
    constexpr int mask=world::StreamPolicy::horizonSpan*16-1;
    constexpr int n=world::MapTile::side;
    const int side=world::tileSide(13);
    const int i=int(std::floor(uv.x)),j=int(std::floor(uv.y));
    const world::TileKey key{13,((terrainCenter->x&~mask)/4+i+side)%side,(terrainCenter->y&~mask)/4+j};
    const auto& map=mapWindow[world::MapTile::slot(key)];
    if(!map || map->key!=key) return {};
    const float u=uv.x-i,v=uv.y-j;
    const float bank=(world::waterCoverage(mapWindow,*map,u*n,v*n)-.5f)*63;
    if(bank<0) return 0.f;
    const float depth=world::fordDepth(depthWindow,mapWindow,key,u,v,4*tileWidth_m/n,bank,&cache);
    float basis=p.z;
    waterPlane(terrainIndex(p.x-gridCenter.x),terrainIndex(p.y-gridCenter.y),&basis,nullptr,bank);
    return depth*unitsPerMeter+(p.z-basis);
}

float EngineScene::shoreWeight(Vector3 p) const {
    if(terrainVertices().empty() || terrainMeshDirty) return 0;
    if(nativeTerrain)
        if(auto w=nativeTerrain->surface(p.x,p.y,{},nullptr,NativeTerrain::Field::shore)) return *w;
    const float x=terrainIndex(p.x-gridCenter.x),y=terrainIndex(p.y-gridCenter.y);
    if(x<0 || y<0 || x>=terrainCells || y>=terrainCells) return 0;
    const auto* v=&terrainVertices()[6*(int(y)*terrainCells+int(x))];
    const float a=x-int(x),b=y-int(y);
    return (1-std::max(a,b))*v[0].shoreCorner()+std::min(a,b)*v[2].shoreCorner()+
           std::abs(a-b)*v[a>b ? 1 : 5].shoreCorner();
}

float EngineScene::solidHeightAt(Vector3 p) const {
    if(nativeTerrain)
        if(auto h=nativeTerrain->surface(p.x,p.y,{},nullptr,NativeTerrain::Field::solid)) return *h;
    const float x=terrainIndex(p.x-gridCenter.x),y=terrainIndex(p.y-gridCenter.y);
    if(terrainVertices().empty() || x<0 || y<0 || x>=terrainCells || y>=terrainCells) return groundHeight(p,nullptr);
    const auto* v=&terrainVertices()[6*(int(y)*terrainCells+int(x))];
    const float a=x-int(x),b=y-int(y);
    return (1-std::max(a,b))*v[0].solidHeight()+std::min(a,b)*v[2].solidHeight()+
           std::abs(a-b)*v[a>b ? 1 : 5].solidHeight();
}

float EngineScene::cameraFloor(Vector3 p,float dryClearance_m) const {
    const float z=terrainHeightAt(p);
    const float depth=waterDepthAt(p);
    if(depth<=0) return z+dryClearance_m*unitsPerMeter;
    const float limit=z+unitsPerMeter*(std::min(.35f,.4f*depth)-depth);
    // A replacement chart is usable before its mesh has been published.
    // The old triangles may describe unrelated land in another map window.
    if(p.z>=z || terrainMeshDirty || terrainVertices().empty()) return limit;
    // Never let the eye clip a facet between soundings.
    return std::max(limit,solidHeightAt(p)+.1f*unitsPerMeter);
}

Vector4 EngineScene::immersion(Vector3 eye) const {
    const float surface=terrainHeightAt(eye);
    if(planetOverview || eye.z>=surface) return {};
    const float depth=waterDepthAt(eye);
    if(depth<=0) return {};
    const auto grade=[&](Vector3 step) {
        return std::clamp((terrainHeightAt(Vector3Add(eye,step))-terrainHeightAt(Vector3Subtract(eye,step)))
                          /(2*unitsPerMeter),-.005f,.005f);
    };
    return {surface/unitsPerMeter,depth,grade({unitsPerMeter,0,0}),grade({0,unitsPerMeter,0})};
}

std::optional<float> EngineScene::waterPlane(float x,float y,float* basis,bool* spill,float bank) const {
    if(!waterSurface.active() || x<0 || y<0 || x>=terrainCells || y>=terrainCells) return {};
    const int row=terrainCells+1,i=int(y)*row+int(x);
    const float u=x-int(x),v=y-int(y);
    const int middle=i+(u>v ? 1 : row);
    if(!waterSurface.wet(i) || (u!=v && !waterSurface.wet(middle)) ||
       (std::min(u,v)>0 && !waterSurface.wet(i+row+1))) return {};
    const auto sample=[&](auto height) {
        const float a=height(i);
        return (a+std::abs(u-v)*(height(middle)-a)+std::min(u,v)*(height(i+row+1)-a))*unitsPerMeter;
    };
    if(spill) *spill=sample([&](int k){return float(waterSurface.spills(k));})>0;
    if(basis) {
        // Use the full native terrain detail inland. Inside the artificial
        // workshop apron use the pre-apron DEM, not the height of the quay.
        const float local=*basis/unitsPerMeter;
        const float apron=renderWorkshop ? 1-terrain::ElevationBlend::ease(std::clamp(
            (std::max(std::abs(gridCenter.x+(x-terrainCells/2)*terrainSpacing),
                      std::abs(gridCenter.y+(y-terrainCells/2)*terrainSpacing))/unitsPerMeter-72)/60,
            0.f,1.f)) : 0.f;
        const float taper=terrain::ElevationBlend::ease(std::clamp(bank/16.f,0.f,1.f));
        *basis=sample([&](int k) {
            const float datum=waterSurface.kind(k)==terrain::WaterSurface::sea ?
                waterSurface.soundingDatum(k) :
                std::lerp(local,waterSurface.soundingDatum(k)-waterSurface.mouthCut(k),apron);
            return std::lerp(local,datum,taper);
        });
        if(waterSurface.hasMouths()) {
            // Interpolate the leveled channel first. Clamping at the
            // individual knots would scallop the native bank between them.
            const float original=*basis/unitsPerMeter;
            const float grade=sample([&](int k){return waterSurface.bedGrade(k,original);});
            *basis=std::min(*basis,grade);
        }
    }
    return sample([&](int k){return waterSurface.height(k);});
}

float EngineScene::terrainHeightAt(Vector3 p) const {
    if(hangarReady && !sailingFrame && !remoteFlight() && hall.rampFootprint(p.x/unitsPerMeter,p.y/unitsPerMeter)) {
        float bank;
        const float depth=bottomDepth(locationAt(p),bank);
        return waterColumn(p,depth,groundHeight(p,nullptr),bank).surface*unitsPerMeter;
    }
    if(waterSurface.active()) {
        const auto z=waterPlane(terrainIndex(p.x-gridCenter.x),terrainIndex(p.y-gridCenter.y));
        if(z) {
            const auto geo=locationAt(p);
            const auto key=world::tileFor(geo,13);
            const auto& map=mapWindow[world::MapTile::slot(key)];
            if(map && map->key==key) {
                const auto uv=world::tileUv(key,geo);
                constexpr int n=world::MapTile::side;
                const float cover=world::waterCoverage(mapWindow,*map,float(uv[0]*n),float(uv[1]*n));
                const float ground=groundHeight(p,nullptr);
                if(cover>=.5f && *z>=ground) return *z;
                if(cover<.5f && *z<=ground) return ground;
                float bank;
                const float reference=bottomDepth(geo,bank);
                return waterColumn(p,reference,ground,bank).surface*unitsPerMeter;
            } else {
                const auto key=world::tileFor(geo,11);
                const auto& map=horizonWindow[world::horizonSlot(key)];
                const auto uv=world::tileUv(key,geo);
                if(map && map->key==key && map->wetness(float(uv[0]*world::MapTile::side),
                                                       float(uv[1]*world::MapTile::side))>=.5f) return *z;
            }
        }
    }
    return groundHeight(p,nullptr);
}

float EngineScene::groundHeight(Vector3 p,float* slope) const {
    const float floor = terrainBase_m * unitsPerMeter;
    if (terrainGrid.empty()) {
        if(hangarReady && !sailingFrame && !remoteFlight() && !hall.inside(p.x/unitsPerMeter,p.y/unitsPerMeter))
            return hall.yardHeight_m()*unitsPerMeter;
        return floor;
    }
    const auto support=[&](float height) {
        return renderWorkshop && p.x>=hall.aft_m*unitsPerMeter && p.x<=hall.fore_m*unitsPerMeter &&
               std::abs(p.y)<=hall.halfWidth_m*unitsPerMeter ? std::max(floor,height) : height;
    };
    if(nativeTerrain) {
        if(const auto height=nativeTerrain->surface(p.x,p.y,observer,slope)) return support(*height);
    }
    const float x = terrainIndex(p.x-gridCenter.x);
    const float y = terrainIndex(p.y-gridCenter.y);
    if (x < 0 || y < 0 || x >= terrainCells || y >= terrainCells) return floor;
    const auto sample=[&](float a,float b){return interpolatedHeight(a,b);};
    return support(roadGrade->sample(x,y,sample(x,y),sample,slope));
}

float EngineScene::interpolatedHeight(float x,float y) const {
    const int ix=std::min(int(x),terrainCells-1),iy=std::min(int(y),terrainCells-1);
    const int row=terrainCells+1,i=iy*row+ix;
    const float tx=x-ix,ty=y-iy;
    if(terrainSpline.fullyCovers(x-terrainCells/2,y-terrainCells/2))
        return terrainSpline.sample(x-terrainCells/2,y-terrainCells/2,0);
    const auto corner=[&](int k) {
        return terrainSpline.atKnot(k%row-terrainCells/2,k/row-terrainCells/2,terrainGrid[k]);
    };
    const float a=corner(i),b=corner(i+1),c=corner(i+row+1),d=corner(i+row);
    // At distance retain the mesh diagonal. Near the player sample the
    // actual spline between vertices so the wheels never feel a facet.
    const float plane = tx > ty ? a + tx*(b-a) + ty*(c-b) : a + ty*(d-a) + tx*(c-d);
    return terrainSpline.sample(x-terrainCells/2,y-terrainCells/2,plane);
}

void EngineScene::teleportWorkshop(std::size_t index, const std::filesystem::path& stockLaunch) {
    index %= berths.size();
    const auto current = getWorkshopLocationIndex();
    if (index != current) {
        auto& next = berths[index];
        if (!next) {
            auto fresh = std::make_unique<Berth>();
            if (!stockLaunch.empty()) fresh->launch.install(stockLaunch);
            if (truck.engine && !stockLaunch.empty())
                fresh->truck.install(stockLaunch.parent_path()/Car::stockDrawing);
            next = std::move(fresh);
        }
    }
    // A bad destination drawing must leave the current vehicle and stand intact.
    if(truck.driving || boat.aboard) takeControl(FlightTarget::hangar);
    if(activeTruck) switchTruck(0);
    if(index!=current) {
        auto& next=berths[index];
        std::swap(boat,next->launch);
        std::swap(truck,next->truck);
        std::swap(launches,next->launches);
        std::swap(activeLaunch,next->activeLaunch);
        std::swap(fleet,next->fleet);
        truckDraws.clear();
        boatDraws.clear();
        fleet[0].mesh.clear();
        std::swap(sailingFrame,next->sailingFrame);
        std::swap(fishing,next->game);
        std::swap(engineerFeet_m,next->feet);
        std::swap(engineerHeading_rad,next->heading);
        std::swap(wing,next->wing);
        std::swap(flowObstaclePose,next->obstacle);
        std::swap(smokeLines,next->smokeLines);
        std::swap(smokeRakeOffset_m,next->rakeOffset);
        std::swap(rakeHeight_m,next->rakeHeight);
        std::swap(smokeRakeHorizontal,next->horizontal);
        std::swap(smokeDiffusion,next->diffusion);
        std::swap(smokeNozzleSpacing,next->spacing);
        berths[current] = std::move(next);
    }
    boatExhaustTime = boat.time;
    truckExhaustLines={};
    barriers.clear();
    barrierCenter.reset();
    sampled = hangarReady = false;
    engineer.reset();
    observer = {};
    planetOverview = false;
    planetWorld.teleportTo(index);
    setFlightOrigin(std::nullopt);
}

void EngineScene::setGlobalLocation(world::Geodetic location) {
    if (!location.valid()) throw std::invalid_argument("Invalid workshop location");
    planetWorld.setLocation(location);
    setFlightOrigin(std::nullopt);
}

Vector3 EngineScene::flightPosition(world::Geodetic eye) {
    // At cruise a single frame can cross several tangent planes. Reproject
    // directly from the geographic route, including the antipode's up offset.
    constexpr float u=unitsPerMeter;
    const float z=(eye.height_m-terrainDatum_m())*u;
    eye.height_m=0;
    const auto distance=[&](const world::LocalFrame& frame) {
        const auto p=frame.toLocal(eye);
        return std::hypot(p.east_m,p.north_m,p.up_m);
    };
    const auto& home=sailingFrame ? *sailingFrame : planetWorld.localFrame();
    const float radius=std::max(cameraRadius(),std::min(buildingRadiusLimit(),objectRanges.buildingBudget()*u))/u;
    if(flightFrame && distance(home)<radius)
        changeFlightFrame(std::nullopt);
    else if(distance(terrainFrame())>(flightFrame ? 12000.f : radius+2000.f))
        changeFlightFrame(world::LocalFrame(eye));
    const auto p=terrainFrame().toLocal(eye);
    return {p.east_m*u,p.north_m*u,z};
}

std::optional<Vector3> EngineScene::projectPreload(Vector3 eye,world::Geodetic target) const {
    if(!target.valid()) return {};
    const float z=float(target.height_m-terrainDatum_m())*unitsPerMeter;
    target.height_m=0;
    const auto p=terrainFrame().toLocal(target);
    const Vector3 local{p.east_m*unitsPerMeter,p.north_m*unitsPerMeter,z};
    // Leave half the detail window around the moving view. Include the
    // vertical chord so the antipode cannot masquerade as a nearby point.
    if(std::hypot(local.x-eye.x,local.y-eye.y,p.up_m*unitsPerMeter)>loadRadius()*.5f) return {};
    return local;
}

void EngineScene::setObserver(Vector3 position,bool freeFlight,std::optional<world::Geodetic> preload) {
    observer=position;
    preloadTarget=preload;
    flightObserver=freeFlight;
    flightShift=FlightShift::none;
    if(!freeFlight) return;

    // A 32 mm blade is smaller than one float step only a few hundred km
    // from the origin. Bound the horizontal coordinates even when flying
    // continuously rather than jumping to a search result. Never rebase
    // for altitude alone. Leave room for the last workshop billboard.
    constexpr float u=unitsPerMeter;
    const float radius=std::max(cameraRadius(),std::min(buildingRadiusLimit(),objectRanges.buildingBudget()*u));
    const auto& home=sailingFrame ? *sailingFrame : planetWorld.localFrame();
    const float distance=std::hypot(position.x,position.y);
    // Detached from a vehicle, keep its own frame while it can be seen
    // or picked, even if the driver is already far from the workshop.
    const auto nearVehicle=[&](Vector3 eye,float margin) {
        if((!truck.driving || truckFlightOrigin) && !boat.aboard) return false;
        const auto vehicle=truck.driving ? truckPosition() : boatPosition();
        return std::hypot(eye.x-vehicle.x,eye.y-vehicle.y,eye.z)<cameraRadius()+margin;
    };
    if(flightFrame) {
        // Include Earth curvature, not camera altitude: at the antipode
        // east and north are both near zero but up is a planet diameter.
        const auto p=home.toLocal(locationAt(position));
        const Vector3 ground=meters(p.east_m,p.north_m,p.up_m);
        if(Vector3Length(ground)<radius || nearVehicle(ground,0)) flightShift=FlightShift::home;
        else if(distance>12000*u) flightShift=FlightShift::away;
    } else if(distance>radius+2000*u && !nearVehicle({position.x,position.y,0},2000*u))
        flightShift=FlightShift::away;
    if(flightShift==FlightShift::none) return;

    // At orbital/cruise speeds a job may never finish in the same tile.
    // Don't wait for it when the old mesh is already out of range.
    if(!terrainBack || terrainVertices().empty() || distance>2*terrainRadius()) {
        changeFlightFrame(flightShift==FlightShift::home ? std::nullopt :
                          std::optional{world::LocalFrame(locationAt(position))});
        flightShift=FlightShift::none;
    }
}

void EngineScene::changeFlightFrame(std::optional<world::LocalFrame> next) {
    rememberTruckSite();
    const auto site=locationAt(observer);
    flightFrame=next;
    const auto p=terrainFrame().toLocal(site);
    observer={p.east_m*unitsPerMeter,p.north_m*unitsPerMeter,observer.z};
    lastRainPosition={p.east_m,p.north_m};
    renderWorkshop=!flightFrame && !sailingFrame && Vector3Length(observer)<=cameraRadius();
    // Only the projection changed: retain geographic tiles, weather and
    // the vertical datum. All cached XY positions and patch masks are local.
    resetTerrainFrame();
}

void EngineScene::resetTerrainFrame(bool projectionChanged) {
    invalidateBed();
    waterSpray={};
    // A job expressed in the previous tangent frame must never be shown.
    if(terrainWork.valid()) terrainStop.request_stop();
    ++terrainEpoch;
    // Dropping DEM tiles or switching zoom leaves route coordinates valid.
    if(projectionChanged) {
        ++routeEpoch;
        if(presentingRoutes) clearPublishedRoutes();
    }
    impulses={};
    litter.clear();
    meshOrigin.reset();
    nativeTerrain.reset();
    clearTerrainStorage();
    terrainGrid.clear();
    terrainSpline.clear();
    waterSurface.clear();
    roadGrade={};
    for(auto& cache:grassCaches) cache.masks.clear();
    buildingPatches.clear();
    arrivals={};
    houses.clear();
    towers.clear();
    trees=std::make_shared<std::vector<Instance>>();
    treePatches.clear();
    roadSigns.clear();
    crossingSites.clear();
    gateStates.clear();
    trafficScenery.reset();
    trafficPoses.clear();
    trafficWorker.reset();
    barriers.clear();
    posts.clear();
    postCentre.reset();
    barrierCenter.reset();
    terrainFullRevision=++terrainGeneration;
    terrainMeshDirty=true;
}

void EngineScene::setFlightOrigin(std::optional<world::Geodetic> origin) {
    ++deliveryEpoch;
    rememberTruckSite();
    flightShift=FlightShift::none;
    if (origin) flightFrame.emplace(*origin);
    else flightFrame.reset();
    celestial=world::skyAt(terrainFrame().origin(),planetWorld.now());
    setWeather({});
    waitingForMap=false;
    wakeRect={};
    mapWindow = {};
    sourceMaps = {};
    resetTerrainFrame();
    buildingWindow = {};
    skylineWindow.fill({});
    terrainTiles.clear();
    depthWindow={};
    horizonWindow={};
    sourceHorizon={};
    terrainCenter.reset();
    terrainReference_m = 0;
    terrainSourceReference_m = 0;
    terrainReferenceSet = false;
    coarseDockHeight.reset();
    terrainMeshDirty = true;
}

world::LocalTime EngineScene::localTime() const {
    const auto site=planetOverview ? getGlobalLocation() : locationAt(observer);
    return worldClock().localTime(site.longitude_deg,weather.utcOffsetSeconds);
}

void EngineScene::setLocalTime(std::optional<world::LocalDateTime> value) {
    planetWorld.clock.setLocalTime(value,localTime().offsetSeconds);
}

world::SolarPosition EngineScene::getSolarPosition() const {
    return sampled ? celestial.sun : planetWorld.solarPosition();
}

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

test_stand::SmokeRake EngineScene::getSmokeRake() const {
    return test_stand::smokeRake(engineerModel, propellerDiameter(), rakeHeight_m, smokeRakeHorizontal,
                                smokeNozzleSpacing, smokeRakeOffset_m);
}

void EngineScene::placeSmokeRake(std::array<float, 2> center_m) {
    const auto [x, y] = test_stand::clampToWorkshop(center_m);
    smokeRakeOffset_m = {x - test_stand::rakeHomeX_m, y};
}

void EngineScene::setEngineerEnabled(bool enabled) {
    if (enabled != engineerEnabled) {
        engineerEnabled = enabled;
        ++obstacleVersion;
    }
}

test_stand::Area EngineScene::getEngineerArea() const {
    return test_stand::movementArea;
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
    feet_m = test_stand::clampToWorkshop(feet_m);
    engineerFeet_m = feet_m;
    engineerHeading_rad = heading_rad;
    if (engineer) {
        engineer->moveTo({feet_m[0], feet_m[1], test_stand::groundHeight_m(engineerModel, propellerDiameter(), feet_m[0], feet_m[1])}, heading_rad);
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

std::optional<Vector3> EngineScene::getFlowObstacleFocus() const {
    if (!wing || !engineer) {
        return std::nullopt;
    }
    return toScene(test_stand::flowObstacle(engineerModel, propellerDiameter(), flowObstaclePose).centre_m);
}

void EngineScene::resetEngineer(EngineSceneModel model, float propellerDiameter_m) {
    engineerModel = model;
    engineerPropellerDiameter_m = propellerDiameter_m;
    std::optional<std::array<float, 2>> feet;
    if (engineerFeet_m) {
        feet = test_stand::clampToWorkshop(*engineerFeet_m);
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
    const auto coarse = hallAir ? hallAir->getField() : nullptr;
    const hangar::AirSampler sampler{field.get(), coarse.get()};
    const auto wind = [&](const std::array<float, 3>& position) { return sampler.velocity(position); };
    engineerWind_m_s = engineer->windSpeed_m_s(wind);
    if (animator) {
        // Her pose, hair and clothes answer the wind she stands in, read just outside her voxelised body (her
        // clothes lie on its surface); the skirt then follows her hips.
        const EngineerGirl& girl = *engineer;
        animator->update(std::min(dt, 0.1f), [&](const character::Vec3& point) {
            const auto at = girl.outsideAirflowObstacles(modelToWorld(girl, point), field ? 1.5f * field->cell_m : 0.0f);
            return worldToModelDirection(girl, field ? fieldAt(*field, coarse.get(), at).sampleAirVelocity(at) : wind(at));
        }, field ? field->density_kg_m3 : 1.225f);
    }
    std::vector<CFD_simulation::BodyForce> forces;
    if (!rig || clothSkirt) {
        if (rig) {
            dressSkirt();
        }
        if (field) engineer->setAirDensity(field->density_kg_m3);
        engineer->advance(dt, wind);
        forces = engineer->getAirForces();
    }
    if (airflow) {
        if (rig) {
            for (const auto& force : rig->airForces()) {
                forces.push_back({modelToWorld(*engineer, force.point), modelToWorldDirection(*engineer, force.force_N)});
            }
        }
        if (hallAir) hallAir->setBodyForces(forces);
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
std::optional<engine_editor::Pick> EngineScene::pick(const EngineSceneState<float>& state, Vector3 eye,
                                                    Vector3 dir) const {
    if (!state.layout) {
        return std::nullopt;
    }
    // Into the block's own frame: undo its pose, then scene units to metres.
    const auto [rotation, offset] = blockPose(state);
    const Matrix back = MatrixTranspose(rotation);
    const Vector3 origin = Vector3Scale(Vector3Transform(Vector3Subtract(eye, offset), back), 1 / unitsPerMeter);
    const Vector3 direction = Vector3Transform(dir, back);
    return engine_editor::pick(*state.layout, LayoutPoint<float>{origin.x, origin.y, origin.z},
                               LayoutPoint<float>{direction.x, direction.y, direction.z}, xrayGroups);
}
/*
    The hangar around the stand (see hangar.hpp): an interwar seaplane works' dock, open fore and aft. Its frame,
    roof, floor, the tools lying about and the world outside are built once per stand; the wall plates, the lamp
    and the cables are simulated and rebuilt every frame.
*/
namespace {
    float hash01(std::uint32_t n) {
        n = (n ^ 61u) ^ (n >> 16);
        n *= 9u;
        n ^= n >> 4;
        n *= 0x27d4eb2du;
        n ^= n >> 15;
        return float(n & 0xFFFFFFu) / float(0x1000000);
    }

    Vector4 paint(Vector3 c, float emissive = 0) { return {c.x, c.y, c.z, emissive}; }

    // A quad facing towards a direction, whatever its corners' order.
    void face(Mesh& mesh, Vector3 a, Vector3 b, Vector3 c, Vector3 d, Vector3 towards, Vector4 material) {
        const Vector3 centre = Vector3Scale(Vector3Add(Vector3Add(a, b), Vector3Add(c, d)), 0.25f);
        outwardQuad(mesh, a, b, c, d, Vector3Subtract(centre, towards), material);
    }

    // A level quad facing up, in metres.
    void ground(Mesh& mesh, float x0, float y0, float x1, float y1, float z, Vector4 material) {
        face(mesh, meters(x0, y0, z), meters(x1, y0, z), meters(x1, y1, z), meters(x0, y1, z), {0, 0, 1}, material);
    }

    // A member of rectangular section from a to b (metres), its depth kept upright where it can be.
    void beam(Mesh& mesh, std::array<float, 3> a_m, std::array<float, 3> b_m, float halfWidth_m, float halfDepth_m,
              Vector4 material) {
        const Vector3 a = toScene(a_m), b = toScene(b_m);
        const Vector3 run = Vector3Subtract(b, a);
        const float length = Vector3Length(run);
        if (length < 1e-5f) {
            return;
        }
        const Vector3 x = Vector3Scale(run, 1 / length);
        Vector3 y = Vector3CrossProduct({0, 0, 1}, x);
        y = Vector3LengthSqr(y) < 1e-6f ? Vector3{0, 1, 0} : Vector3Normalize(y);
        const Vector3 z = Vector3CrossProduct(x, y);
        Matrix m = MatrixIdentity();
        m.m0 = x.x; m.m1 = x.y; m.m2 = x.z;
        m.m4 = y.x; m.m5 = y.y; m.m6 = y.z;
        m.m8 = z.x; m.m9 = z.y; m.m10 = z.z;
        box(mesh, Vector3Lerp(a, b, 0.5f), {0.5f * length, halfWidth_m * unitsPerMeter, halfDepth_m * unitsPerMeter},
            material, m);
    }

    // A box in metres, turned about the vertical.
    void block(Mesh& mesh, std::array<float, 3> centre_m, std::array<float, 3> half_m, Vector4 material,
               float yaw = 0) {
        box(mesh, toScene(centre_m), toScene(half_m), material, MatrixRotateZ(yaw));
    }

    // A round bar or drum in metres.
    void rod(Mesh& mesh, std::array<float, 3> a_m, std::array<float, 3> b_m, float radius_m, Vector4 material) {
        tube(mesh, toScene(a_m), toScene(b_m), radius_m * unitsPerMeter, radius_m * unitsPerMeter, material);
    }

    // A lamp shade: a cone frustum from a (radius r0) to b (radius r1), enamelled outside and inside.
    void shade(Mesh& mesh, Vector3 a, Vector3 b, float r0, float r1, Vector4 outside, Vector4 inside) {
        const auto axis = Vector3Normalize(Vector3Subtract(b, a));
        const auto radial = Vector3Normalize(Vector3Perpendicular(axis));
        const auto tangent = Vector3CrossProduct(axis, radial);
        constexpr int sides = 18;
        const auto ring = [&](int i, Vector3 c, float r) {
            const float angle = tau * float(i) / sides;
            return Vector3Add(c, Vector3Scale(Vector3Add(Vector3Scale(radial, std::cos(angle)),
                                                        Vector3Scale(tangent, std::sin(angle))), r));
        };
        const Vector3 middle = Vector3Lerp(a, b, 0.5f);
        for (int i = 0; i < sides; ++i) {
            const auto p = ring(i, a, r0), q = ring(i + 1, a, r0), s = ring(i, b, r1), t = ring(i + 1, b, r1);
            outwardQuad(mesh, p, q, t, s, middle, outside);
            const Vector3 centre = Vector3Scale(Vector3Add(Vector3Add(p, q), Vector3Add(s, t)), 0.25f);
            outwardQuad(mesh, p, s, t, q, Vector3Add(centre, Vector3Subtract(centre, middle)), inside);
        }
    }

    // A round strand swept through points (scene units), its rings oriented by the given normals.
    void strand(Mesh& mesh, const std::vector<Vector3>& points, const std::vector<Vector3>& normals, float radius,
                Vector4 material) {
        constexpr int sides = 6;
        std::array<Vector3, sides + 1> previous{};
        for (std::size_t i = 0; i < points.size(); ++i) {
            const Vector3 forward = Vector3Normalize(Vector3Subtract(points[std::min(i + 1, points.size() - 1)],
                                                                     points[i > 0 ? i - 1 : 0]));
            const Vector3 n = normals[i];
            const Vector3 b = Vector3CrossProduct(forward, n);
            std::array<Vector3, sides + 1> ring;
            for (int k = 0; k <= sides; ++k) {
                const float angle = tau * float(k) / sides;
                ring[std::size_t(k)] = Vector3Add(points[i], Vector3Scale(Vector3Add(Vector3Scale(n, std::cos(angle)),
                                                                                     Vector3Scale(b, std::sin(angle))),
                                                                          radius));
            }
            if (i > 0) {
                for (int k = 0; k < sides; ++k) {
                    outwardQuad(mesh, previous[std::size_t(k)], previous[std::size_t(k) + 1], ring[std::size_t(k) + 1],
                                ring[std::size_t(k)], Vector3Lerp(points[i - 1], points[i], 0.5f), material);
                }
            }
            previous = ring;
        }
    }

    /*
        A cable of two strands twisted round each other along the rope's nodes (metres). A frame is carried along
        the cable from its engine end, where it starts from the block's own up; where it arrives turned against the
        fixed far end's frame, the difference is spread along the cable, so the block's rolling and yawing visibly
        wind and unwind the lay.
    */
    void twistedCable(Mesh& mesh, const std::vector<hangar::Vec3>& nodes, float radius_m, Vector3 engineUp,
                      Vector4 strandA, Vector4 strandB, std::optional<double> dashDistance_m,
                      float pitch_m = 0.09f) {
        if (nodes.size() < 2) {
            return;
        }
        const std::size_t count = nodes.size();
        std::vector<Vector3> centre(count), normal(count), tangent(count);
        std::vector<float> along(count, 0);
        for (std::size_t i = 0; i < count; ++i) {
            centre[i] = toScene(nodes[i]);
        }
        for (std::size_t i = 0; i < count; ++i) {
            tangent[i] = Vector3Normalize(Vector3Subtract(centre[std::min(i + 1, count - 1)], centre[i > 0 ? i - 1 : 0]));
            if (i > 0) {
                along[i] = along[i - 1] + Vector3Distance(centre[i], centre[i - 1]);
            }
        }
        const auto carried = [](Vector3 n, Vector3 t) {
            const Vector3 projected = Vector3Subtract(n, Vector3Scale(t, Vector3DotProduct(n, t)));
            return Vector3LengthSqr(projected) > 1e-10f ? Vector3Normalize(projected)
                                                         : Vector3Normalize(Vector3Perpendicular(t));
        };
        normal[0] = carried(engineUp, tangent[0]);
        for (std::size_t i = 1; i < count; ++i) {
            normal[i] = carried(normal[i - 1], tangent[i]);
        }
        const Vector3 farUp = carried({0, 0, 1}, tangent.back());
        const float mismatch = std::atan2(Vector3DotProduct(Vector3CrossProduct(normal.back(), farUp), tangent.back()),
                                          Vector3DotProduct(normal.back(), farUp));
        const float total = std::max(along.back(), 1e-4f);
        const float lay = tau / (pitch_m * unitsPerMeter);
        const float r = radius_m * unitsPerMeter;
        std::vector<Vector3> path(count), frame(count);
        for (int side = 0; side < 2; ++side) {
            for (std::size_t i = 0; i < count; ++i) {
                const float phase = lay * along[i] + mismatch * along[i] / total + float(side) * 0.5f * tau;
                const Vector3 b = Vector3CrossProduct(tangent[i], normal[i]);
                const Vector3 offset = Vector3Add(Vector3Scale(normal[i], std::cos(phase)), Vector3Scale(b, std::sin(phase)));
                path[i] = Vector3Add(centre[i], Vector3Scale(offset, 0.5f * r));
                frame[i] = offset;
            }
            strand(mesh, path, frame, 0.55f * r, side == 0 ? strandA : strandB);
            if (dashDistance_m) {
                wireBands(mesh, path, 0.55f * r, side == 0 ? strandA : strandB,
                          side == 0 ? *dashDistance_m : -*dashDistance_m);
            }
        }
    }

    // Fixed runs have only bend points. Sample the lay between them so both
    // conductors remain distinct even on the long runs along the floor and roof.
    void workshopCable(Mesh& mesh, const std::vector<hangar::Vec3>& route, float radius_m,
                       bool xray, float current_A, double distance_m) {
        if (route.size() < 2) return;
        constexpr float pitch_m = 0.36f;
        std::vector<hangar::Vec3> nodes{route.front()};
        for (std::size_t i = 1; i < route.size(); ++i) {
            const auto delta = hangar::sub(route[i], route[i - 1]);
            const int steps = int(std::ceil(hangar::length(delta) * 8 / pitch_m));
            for (int j = 1; j <= steps; ++j) {
                nodes.push_back(hangar::add(route[i - 1], hangar::scale(delta, float(j) / steps)));
            }
        }
        constexpr Vector4 red{0.55f, 0.08f, 0.06f, 0}, rubber{0.05f, 0.05f, 0.055f, 0};
        const bool flowing = xray && std::abs(current_A) > wireFlowThreshold_A;
        twistedCable(mesh, nodes, radius_m, {1, 0, 0}, xray ? wireMaterial : rubber,
                     xray ? wireMaterial : red, flowing ? std::optional{distance_m} : std::nullopt, pitch_m);
    }

    // Plates of corrugated iron, hanging from their nailed top edges and swung by the simulation.
    void wallPlateMesh(Mesh& mesh, const std::vector<hangar::WallPlate>& plates) {
        const std::array<Vector3, 5> irons{Vector3{0.52f, 0.54f, 0.52f}, Vector3{0.45f, 0.44f, 0.40f},
                                           Vector3{0.50f, 0.36f, 0.25f}, Vector3{0.40f, 0.42f, 0.40f},
                                           Vector3{0.33f, 0.42f, 0.35f}};
        for (std::size_t index = 0; index < plates.size(); ++index) {
            const auto& p = plates[index];
            const float c = std::cos(p.angle_rad), s = std::sin(p.angle_rad);
            const Vector3 along{p.along[0], p.along[1], p.along[2]};
            const Vector3 inward{p.inward[0], p.inward[1], p.inward[2]};
            const Vector3 down = Vector3Add(Vector3Scale(inward, s), {0, 0, -c});
            const Vector3 out = Vector3Add(Vector3Scale(inward, c), {0, 0, s});
            const Vector3 hinge = toScene(p.hinge_m);
            const float tone = hash01(std::uint32_t(index) * 7919u + 17u);
            const Vector3 color = Vector3Scale(irons[std::size_t(hash01(std::uint32_t(index) * 104729u + 3u) * 4.99f)],
                                               0.85f + 0.3f * tone);
            const Vector4 material = paint(color);
            constexpr int strips = 16;
            const float w = p.width_m * unitsPerMeter, h = p.height_m * unitsPerMeter;
            const float depth = 0.018f * unitsPerMeter;
            for (int i = 0; i < strips; ++i) {
                const float u0 = -0.5f * w + w * float(i) / strips, u1 = -0.5f * w + w * float(i + 1) / strips;
                const float o0 = (i % 2 ? depth : -depth), o1 = -o0;
                const Vector3 t0 = Vector3Add(hinge, Vector3Add(Vector3Scale(along, u0), Vector3Scale(out, o0)));
                const Vector3 t1 = Vector3Add(hinge, Vector3Add(Vector3Scale(along, u1), Vector3Scale(out, o1)));
                twoSidedQuad(mesh, t0, t1, Vector3Add(t1, Vector3Scale(down, h)), Vector3Add(t0, Vector3Scale(down, h)),
                             material);
            }
        }
    }
}

std::array<float, 3> EngineScene::cableEngineEnd(const EngineSceneState<float>& state,
                                                 const std::array<float, 3>& local_m) const {
    const auto [rotation, offset] = blockPose(state);
    const Vector3 p = Vector3Add(Vector3Transform(toScene(local_m), rotation), offset);
    return {p.x / unitsPerMeter, p.y / unitsPerMeter, p.z / unitsPerMeter};
}

void EngineScene::capture(SceneryLod card,std::span<const EngineSceneVertex> mesh,Vector3 position,float yaw) {
    if(mesh.empty()) return;
    auto source=std::make_shared<CardSource>();
    source->mesh.assign(mesh.begin(),mesh.end());
    const auto turn=MatrixRotateZ(-yaw);
    Vector3 lo{1e9f,1e9f,1e9f},hi=Vector3Negate(lo);
    for(auto& v:source->mesh) {
        v.position=Vector3Transform(Vector3Subtract(v.position,position),turn);
        v.normal=Vector3Transform(v.normal,turn);
        lo=Vector3Min(lo,v.position);
        hi=Vector3Max(hi,v.position);
    }
    source->centre=Vector3Lerp(lo,hi,.5f);
    source->halfHeight=.51f*(hi.z-lo.z);
    for(auto& v:source->mesh) {
        v.position=Vector3Subtract(v.position,source->centre);
        source->radius=std::max(source->radius,1.02f*std::hypot(v.position.x,v.position.y));
    }
    captures[card-hangarCard]=std::move(source);
    selectedTerrain=~std::uint64_t{};
}

void EngineScene::resetHangar(const EngineSceneState<float>& state, float propellerDiameter_m) {
    hangarReady = true;
    hangarModel = state.model;
    hangarDiameter_m = propellerDiameter_m;
    hall = hangar::hall(state.model, propellerDiameter_m);
    footings={};
    plates = hangar::wallPlates(hall);
    hallAir.reset();
    hallAirFollows = 0;
    const auto stand = test_stand::layout(state.model);
    const float r = 0.5f * propellerDiameter_m;
    // The lamp hangs from the crane runway, ahead of the propeller and off to its side, above the engine.
    const float bulbZ = std::max(1.7f * r, hall.floor_m + 1.9f);
    const float anchorZ = hall.floor_m + hall.eaves_m - 0.45f;
    lamp.reset({stand.propellerHubX_m + 0.6f * r, 0.9f * r, anchorZ}, anchorZ - bulbZ);

    slipRevision=~std::uint64_t{};
    launches.front().berthRevision=~std::uint64_t{};
    barrierCenter.reset();
    rebuildHangarMesh(state);
}

void EngineScene::updateSlipway(const EngineSceneState<float>& state) {
    if(!detailedWorkshop || slipRevision==terrainGeneration) return;
    slipRevision=terrainGeneration;
    hangar::Hall::Slipway profile;
    // At some sites the dry bank extends past the point where a straight
    // slip would disappear underground. Span it, then descend far enough
    // to put the toe at least 1.5 m below the local water plane.
    for(float run=.5f;run<=hall.slipRun_m-8;run+=.5f) {
        const auto p=meters(hall.fore_m+run,0,0);
        float bank;
        const float depth=bottomDepth(locationAt(p),bank);
        const auto water=naturalColumn(p,depth,groundHeight(p,nullptr),bank);
        if(water.depth<.05f) continue;
        if(run*profile.grade>hall.yardDrop_m-.06f) profile.approach_m=run;
        const float start=profile.approach_m>0 ? hall.yardHeight_m()+.06f : hall.floor_m;
        const float grade=(start-water.surface+1.5f)/(hall.slipRun_m-profile.approach_m);
        profile.grade=std::max(profile.grade,std::ceil(grade*200)*.005f);
        break;
    }
    const bool changed=profile!=hall.slipway;
    hall.slipway=profile;
    if(changed) invalidateBed();

    // Found the hall like other buildings, but include the solid underwater
    // surface as well. A water level is never a bearing surface for a pile.
    using Base=hangar::Footings;
    Base next;
    constexpr float u=unitsPerMeter;
    const float mid=.5f*(hall.aft_m+hall.fore_m),half=.5f*(hall.fore_m-hall.aft_m);
    const Instance footprint{{mid*u,0,hall.floor_m*u,0},{half*u,hall.halfWidth_m*u,0,0}};
    float depth=std::max(next.foundationDepth,foundationDepth(footprint)/u);
    const auto sample=[&](float x,float y) {
        depth=std::max(depth,hall.floor_m-solidHeightAt(meters(x,y,0))/u+.35f);
    };
    for(float side:{-1.f,1.f}) {
        for(float x=hall.aft_m;x<=hall.fore_m;x+=2) sample(x,side*hall.halfWidth_m);
        for(float y=-hall.halfWidth_m;y<=hall.halfWidth_m;y+=2) sample(mid+side*half,y);
    }
    // Round down into the ground. Small DEM blends do not require a new
    // hangar mesh and silhouette every frame.
    next.foundationDepth=std::ceil(depth*4)*.25f;
    for(int i=0;i<Base::bays;++i) {
        const float run=Base::run(i),top=hall.slipHeight_m(run)-Base::capDrop;
        for(size_t j=0;j<Base::rows.size();++j) {
            const auto p=meters(hall.fore_m+run,Base::rows[j],0);
            float bank;
            const float ref=bottomDepth(locationAt(p),bank);
            const auto column=naturalColumn(p,ref,groundHeight(p,nullptr),bank);
            const float bed=std::min(column.floor(),solidHeightAt(p)/u);
            next.lengths[i][j]=std::ceil(4*std::max(.75f,top-bed+.65f))*.25f;
        }
    }
    if(!changed && next==footings) return;
    footings=next;
    barrierCenter.reset();
    rebuildHangarMesh(state);
}

void EngineScene::rebuildHangarMesh(const EngineSceneState<float>& state) {
    buildHangarStatic(state);
    const auto size=hangarStatic.size();
    wallPlateMesh(hangarStatic,plates);
    capture(hangarCard,hangarStatic);
    hangarStatic.resize(size);
    ++hangarRevision;
}

void EngineScene::resetCables(const EngineSceneState<float>& state, float propellerDiameter_m) {
    // These are workshop leads, not layout wires. Rebind on every layout
    // change, including moves and undo; never attach to a substitute device.
    cables.clear();
    if (!state.layout) return;
    const auto stand = test_stand::layout(state.model);
    const auto ground = [model = state.model, propellerDiameter_m](float x, float y) {
        return hangar::groundHeight_m(model, propellerDiameter_m, x, y);
    };
    const auto cart = workshop::cartSpot(stand);
    const auto desk = workshop::consoleSpot(stand);
    const float floor = hall.floor_m;
    const auto add = [&](ElectricDeviceRole role, std::array<float, 3> far, float radius, Vector4 a, Vector4 b,
                         bool groundPower = false) {
        const auto& devices = state.layout->electricDevices;
        const auto device = std::ranges::find(devices, role, &ElectricDeviceLayout<float>::role);
        if (device == devices.end()) return;
        auto anchor = device->centre_m;
        anchor[2] -= device->halfSize_m[2];
        Cable cable{{}, anchor, far, a, b, groundPower};
        const auto end = cableEngineEnd(state, anchor);
        const float drop = std::max(end[2] - floor, 0.0f);
        const float reach = std::hypot(far[0] - end[0], far[1] - end[1]);
        cable.rope.reset(end, far, 1.25f * (drop + reach) + 0.4f, ground, radius);
        cables.push_back(std::move(cable));
    };
    constexpr Vector4 rubber{0.05f, 0.05f, 0.055f, 0};
    add(ElectricDeviceRole::groundPower,
        {cart[0], cart[1] + 0.36f, floor + 0.55f}, 0.012f, rubber, {0.55f, 0.08f, 0.06f, 0}, true);
    add(ElectricDeviceRole::instruments,
        {desk[0] - 0.3f, desk[1] - 0.36f, floor + 0.62f}, 0.009f, {0.55f, 0.45f, 0.30f, 0}, {0.24f, 0.19f, 0.14f, 0});
    add(ElectricDeviceRole::generator,
        {desk[0] + 0.3f, desk[1] - 0.36f, floor + 0.62f}, 0.008f, rubber, {0.70f, 0.58f, 0.12f, 0});
}

void EngineScene::resetFuelSupply(const EngineSceneState<float>& state) {
    fuelRoutes = state.layout && state.fuelSupply ? fuelSupplyRoutes(*state.layout) : std::nullopt;
    if (!fuelRoutes) {
        return;
    }
    const auto stand = test_stand::layout(state.model);
    const float size = std::cbrt(state.fuelSupply->tankCapacity_m3);
    fuelTankHalf_m = {0.8f * size, 0.5f * size, 0.3125f * size};
    fuelTankCentre_m = {0, -stand.deckHalfWidth_m - fuelTankHalf_m[1] - 0.38f,
                        hall.floor_m + fuelTankHalf_m[2] + 0.10f};
    fuelTankOutlet_m = fuelTankCentre_m;
    fuelTankOutlet_m[1] += fuelTankHalf_m[1];
    fuelTankOutlet_m[2] -= 0.55f * fuelTankHalf_m[2];
    const auto ground = [&](float x, float y) {
        return hangar::groundHeight_m(state.model, hangarDiameter_m, x, y);
    };
    const auto engineEnd = cableEngineEnd(state, fuelRoutes->mechanical.path_m.front());
    const float drop = std::abs(engineEnd[2] - hall.floor_m) + fuelTankOutlet_m[2] - hall.floor_m;
    const float reach = std::hypot(engineEnd[0] - fuelTankOutlet_m[0], engineEnd[1] - fuelTankOutlet_m[1]);
    const float radius = 0.5f * fuelRoutes->mechanical.diameter_m;
    fuelHose.reset(engineEnd, fuelTankOutlet_m, 1.08f * (drop + reach), ground, radius);
}

void EngineScene::advanceHangar(float dt, const EngineSceneState<float>& state, CFD_simulation* airflow) {
    dt = std::min(dt, 0.1f);
    if (!(dt > 0)) {
        return;
    }
    const auto field = airflow ? airflow->getField() : nullptr;
    const auto hallField = hallAir ? hallAir->getField() : nullptr;
    const hangar::AirSampler sampler{field && !field->empty() ? field.get() : nullptr,
                                     hallField && !hallField->empty() ? hallField.get() : nullptr};
    const float density = field ? field->density_kg_m3 : hangar::airDensity_kg_m3;
    for (auto& plate : plates) {
        plate.step(dt, sampler.hall ? hangar::plateAir(plate, *sampler.hall) : hangar::WallPlate::Air{}, density);
    }
    std::function<hangar::Vec3(hangar::Vec3)> wind;
    if (sampler.stand || sampler.hall) {
        wind = [&sampler](hangar::Vec3 p) { return sampler.velocity(p); };
    }
    lamp.step(dt, wind, density);
    // The rope constraint loop visits every node 24 times per substep.
    // The deck and floor stay fixed throughout all of those visits.
    const auto stand=test_stand::layout(state.model);
    const float deck=test_stand::deckHeight_m(state.model,hangarDiameter_m);
    const auto ground = [&](float x, float y) {
        return x>=stand.deckX_m[0] && x<=stand.deckX_m[1] && std::abs(y)<=stand.deckHalfWidth_m
            ? deck : hall.floor_m;
    };
    for (auto& cable : cables) {
        cable.rope.step(dt, cableEngineEnd(state, cable.anchor_m), cable.far_m, ground, wind, density);
    }
    if (fuelRoutes) {
        fuelHose.step(dt, cableEngineEnd(state, fuelRoutes->mechanical.path_m.front()), fuelTankOutlet_m, ground, wind, density);
    }
}

void EngineScene::buildLamp(std::vector<EngineSceneVertex>& mesh, const EngineSceneState<float>& state) const {
    const float light = std::clamp(float(state.hangarLampLight), 0.0f, 1.5f);
    const Vector3 bulb = toScene(lamp.getBulb_m());
    const auto axisArray = lamp.getAxis();
    const Vector3 axis{axisArray[0], axisArray[1], axisArray[2]};
    const float u = unitsPerMeter;
    const Vector3 top = Vector3Subtract(bulb, Vector3Scale(axis, 0.13f * u));
    const Vector3 rim = Vector3Add(bulb, Vector3Scale(axis, 0.05f * u));
    // The flex from its hook on the runway, the shade's crown, the shade and the brass lamp holder.
    if (!xray || xrayGroups[Group::electrics]) {
        // A single continuous pair from the swinging holder through the hook to the cart.
        auto route = lampFeed;
        route.insert(route.begin(), hangar::sub(lamp.getBulb_m(), hangar::scale(axisArray, 0.13f)));
        workshopCable(mesh, route, 0.009f, xray, state.hangarLampCurrent_A, lampDashDistance_m);
    }
    tube(mesh, Vector3Subtract(top, Vector3Scale(axis, 0.03f * u)), Vector3Add(top, Vector3Scale(axis, 0.02f * u)),
         0.022f * u, 0.028f * u, {0.30f, 0.27f, 0.22f, 0});
    const float lit = 0.45f + 0.55f * std::min(light, 1.0f);
    shade(mesh, top, rim, 0.03f * u, 0.22f * u, {0.13f, 0.27f, 0.20f, 0},
          {0.92f * lit, 0.90f * lit, 0.82f * lit, 0.25f + 0.6f * std::min(light, 1.0f)});
    tube(mesh, Vector3Add(top, Vector3Scale(axis, 0.02f * u)), Vector3Add(top, Vector3Scale(axis, 0.07f * u)),
         0.018f * u, 0.018f * u, {0.70f, 0.55f, 0.28f, 0});
    const float glow = std::clamp(0.15f + 0.85f * light, 0.0f, 1.0f);
    sphere(mesh, Vector3Add(bulb, Vector3Scale(axis, 0.01f * u)), 0.045f * u,
           {glow, 0.86f * glow + 0.04f, 0.58f * glow + 0.04f, 1}, 12, 8);
}

#include "render/fishing_gear.inl"
#include "car/car.inl"
// Each truck fits two 512 px headlights above six 256 px rear emitters.
// Each launch needs only half a layer: six 256 px cube faces in two rows.
// All positions are in layer-local pixels; lights never share a depth tile.
void EngineScene::Lighting::addVehicle(VehicleLights rig) {
    if(!rig.count) return;
    if(rig.shadowStrength<=0) {
        unshadowed.push_back(rig);
        return;
    }
    const bool paired=rig.lantern && !vehicles.empty() && vehicles.back().lantern &&
                      vehicles.back().faces.front().shadowTile.y==0;
    const float layer=float(paired ? vehicles.back().layer() : vehicleLayerCount());
    constexpr float large=VehicleLights::side/2,small=large/2;
    const float row=rig.lantern && !paired ? 0.f : large;
    unsigned head=0,other=0;
    for(unsigned i=0;i<rig.count;++i) {
        auto& beam=rig.faces[i];
        if(beam.headlight) beam.shadowTile={large*head++,0,large,layer};
        else {
            beam.shadowTile={small*(other%4),row+small*(other/4),small,layer};
            ++other;
        }
    }
    vehicles.push_back(rig);
}

#include "render/truck.inl"
#include "render/grass.inl"
#include "render/fishing_boat.inl"
#include "render/truck_fleet.inl"
#include "render/traffic.inl"
#include "render/winch.inl"
#include "render/boat_lines.inl"

void EngineScene::buildHangar(std::vector<EngineSceneVertex>& mesh, const EngineSceneState<float>& state) const {
    const auto [rotation, offset] = blockPose(state);
    const Vector3 engineUp = Vector3Transform({0, 0, 1}, rotation);
    if (!xray || xrayGroups[Group::electrics]) {
        const bool cutawayFeed = xray;
        const auto drawFeed = [&](const std::vector<Vector3>& points, float radius_m, Vector4 insulation,
                                  float current, double phase) {
            const float radius = radius_m * unitsPerMeter;
            const auto material = cutawayFeed ? wireMaterial : insulation;
            for (std::size_t i = 1; i < points.size(); ++i) {
                tube(mesh, points[i - 1], points[i], radius, radius, material);
            }
            if (cutawayFeed && current > wireFlowThreshold_A) wireBands(mesh, points, radius, material, phase);
        };
        // Slow the AC reversal for visibility; DC bands keep moving towards the cart.
        constexpr double slowMotion = 230.0;
        const double cycles = state.time_s * WorkshopPower::gridFrequency_Hz / slowMotion;
        const float reversal = std::sin(float(std::fmod(cycles, 1.0)) * 2 * PI);
        drawFeed(mainsFeed, .012f, dark, state.primary_A,
                 reversal * wireFlowSpeed(state.primary_A, 6e-6f) * .15f);
        drawFeed(windingFeed, .014f, dark, state.secondary_A,
                 reversal * wireFlowSpeed(state.secondary_A, 16e-6f) * .15f);
        drawFeed(bridgeFeed, .014f, {.5f,.08f,.04f,0}, state.secondary_A, supplyDash_m);
        drawFeed(regulatorFeed, .014f, {.5f,.08f,.04f,0}, state.secondary_A, supplyDash_m);
        workshopCable(mesh, radioFeed, 0.011f, xray, state.radioCurrent_A, radioDashDistance_m);
        for (const auto& cable : cables) {
            const bool cutaway = cable.groundPower && xray;
            const float current = state.electrics ? state.electrics->groundPowerCurrent_A : 0;
            const bool connected = state.electrics && state.electrics->groundPower.closed();
            const bool flowing = cutaway && connected && std::abs(current) > wireFlowThreshold_A;
            twistedCable(mesh, cable.rope.getNodes(), cable.rope.getRadius_m(), engineUp,
                         cutaway ? wireMaterial : cable.strandA, cutaway ? wireMaterial : cable.strandB,
                         flowing ? std::optional{groundPowerDashDistance_m} : std::nullopt);
        }
    }
    if ((!xray || xrayGroups[Group::fuel]) && fuelRoutes && state.fuelSupply) {
        const auto half = toScene(fuelTankHalf_m);
        const auto centre = toScene(fuelTankCentre_m);
        const bool inside = xray;
        const Vector4 paint = inside ? fuelGreen : Vector4{0.30f, 0.37f, 0.24f, 0};
        if (inside) box(mesh, centre, half, paint);
        else castBox(mesh, centre, half, paint);
        for (const float side : {-0.65f, 0.65f}) {
            if (!inside) box(mesh,{centre.x+side*half.x,centre.y,centre.z},
                             {.038f*half.x,half.y*1.018f,half.z*1.025f},steel);
            const float floor = hall.floor_m * unitsPerMeter;
            const float legHeight = 0.05f * unitsPerMeter;
            box(mesh, {centre.x + side * half.x, centre.y, floor + legHeight},
                {0.16f * half.x, 0.92f * half.y, legHeight}, fuelHoseRubber);
        }
        const auto cap = Vector3Add(centre, {-0.55f * half.x, 0, half.z});
        tube(mesh, cap, Vector3Add(cap, {0, 0, 0.17f * half.z}), 0.24f * half.y, 0.22f * half.y, steel);
        const auto outlet = toScene(fuelTankOutlet_m);
        const float radius = fuelHose.getRadius_m() * unitsPerMeter;
        tube(mesh, Vector3Add(outlet, {0, -radius, 0}), Vector3Add(outlet, {0, radius, 0}),
             1.6f * radius, 1.4f * radius, steel);
        const auto& nodes = fuelHose.getNodes();
        const PipeRoute<float> hose{PipeRole::fuelSupply, std::nullopt, {nodes.rbegin(), nodes.rend()},
                                    2 * fuelHose.getRadius_m()};
        if (inside) {
            const auto fuel = *state.fuelSupply;
            fuelLine(mesh, hose, fuel.pumpedVolume_m3, 0.16f);
            const Vector3 gauge{centre.x + 0.62f * half.x, centre.y - 1.02f * half.y, centre.z};
            box(mesh, gauge, {0.045f * half.x, 0.025f * half.y, 0.81f * half.z}, fuelHoseRubber);
            const float level = 0.78f * half.z * fuel.tankFill;
            if (level > 0) {
                box(mesh, {gauge.x, gauge.y - 0.02f * half.y, gauge.z - 0.78f * half.z + level},
                    {0.032f * half.x, 0.015f * half.y, level}, {0.52f, 1.0f, 0.38f, 0.5f});
            }
        } else {
            routeTube(mesh, hose, 1, fuelHoseRubber);
        }
    }
}

void EngineScene::updateLighting(const EngineSceneState<float>& state) {
    const float light = std::clamp(float(state.hangarLampLight), 0.0f, 1.5f);
    const auto sky=sky_light::evaluate(celestial,weather.valid ? weather.cloudCover : 0.f);
    lighting.lightDirection=sky.direction;
    lighting.skyColor=sky.direct;
    lighting.ambient=sky.ambient;
    const auto axis = lamp.getAxis();
    lighting.lamp = {toScene(lamp.getBulb_m()), Vector3Scale({1.0f, 0.78f, 0.52f}, 1.05f * light), 6.5f * unitsPerMeter};
    lighting.lampAxis = {axis[0], axis[1], axis[2]};
    // The flames light their surroundings blue and pink, flickering with them.
    lighting.hallMin = meters(hall.aft_m, -hall.halfWidth_m, hall.floor_m);
    lighting.hallMax = meters(hall.fore_m, hall.halfWidth_m, hall.floor_m + hall.eaves_m);
    // Keep the spotlight and flame lights without rebuilding the interior.
    const float distance=Vector3Length(observer)/unitsPerMeter;
    lighting.lampShadow=workshopInterior && light>0 ? Lighting::rangeFade(distance,Lighting::workshopShadow_m) : 0;
    if (!renderWorkshop || distance>=Lighting::workshopDistance_m) {
        lighting.lamp.color={};
        return;
    }
    if ((xray) && !xrayGroups[Group::gas]) {
        return;
    }
    const auto [rotation, offset] = blockPose(state);
    const float time = float(std::fmod(state.time_s, 1000.0));
    for (const auto& outlet : exhaustOutlets(state)) {
        const float flame = outlet.route < outletPlumes.size() ? outletPlumes[outlet.route].flame : 0.0f;
        if (flame < 0.02f) {
            continue;
        }
        const float flicker = 0.75f + 0.25f * std::sin(time * 83 + 3.1f * outlet.seed) * std::sin(time * 37 + outlet.seed);
        const Vector3 local = Vector3Add(outlet.rim, Vector3Scale(outlet.axis, 0.25f * outlet.size));
        const Vector3 at = Vector3Add(Vector3Transform(local, rotation), offset);
        lighting.flames.push_back({at,Vector3Scale({0.78f,0.50f,1.0f},1.4f*std::sqrt(flame)*flicker),
                                   (0.5f+1.5f*std::sqrt(flame))*unitsPerMeter});
    }
}

/*
    The hall and its surroundings: a plank floor, timber posts and bowstring trusses under an arched roof of
    corrugated iron with skylights, the crane runway the lamp hangs from, the slid-back doors, a slipway into the
    mapped water in front; and the clutter of a works - a bench with its vice and tools,
    a toolbox and spanners, oil drums, crates, a ladder, a spare propeller, the ground power cart and the
    instrument desk the cables run to.
*/
void EngineScene::buildHangarStatic(const EngineSceneState<float>& state) {
    hangarStatic.clear();
    Mesh& mesh = hangarStatic;
    const auto& h = hall;
    const float F = h.floor_m;
    const float hw = h.halfWidth_m;
    const auto stand = test_stand::layout(state.model);
    const Vector4 timber{0.36f, 0.25f, 0.16f, 0};
    const Vector4 darkTimber{0.26f, 0.18f, 0.12f, 0};
    const Vector4 ironwork{0.22f, 0.23f, 0.24f, 0};
    const Vector4 bright{0.60f, 0.63f, 0.66f, 0};

    // The floor: planks along the hall in three weathered tones, worn darker down the middle.
    const std::array<Vector3, 3> woods{Vector3{0.50f, 0.38f, 0.26f}, Vector3{0.45f, 0.33f, 0.22f},
                                       Vector3{0.54f, 0.42f, 0.29f}};
    const auto boardColor=[&](unsigned seed,float y) {
        const auto tone=woods[std::size_t(hash01(seed)*2.99f)];
        return paint(Vector3Scale(tone,1-.18f*std::exp(-y*y/16)));
    };
    const int planks = int(2 * hw / 0.3f);
    for (int i = 0; i < planks; ++i) {
        const float y0 = -hw + 2 * hw * float(i) / float(planks), y1 = -hw + 2 * hw * float(i + 1) / float(planks);
        float x = h.aft_m;
        int run = 0;
        while (x < h.fore_m - 1e-3f) {
            const float length = std::min(3.0f + 2.5f * hash01(std::uint32_t(i * 131 + run)), h.fore_m - x);
            // Encode the cross-board coordinate in the opaque material tag.
            // Drawing caulking as separate slivers flickers at grazing angles.
            const auto start = mesh.size();
            ground(mesh,x,y0,x+length,y1,F,boardColor(i*977+run*13,.5f*(y0+y1)));
            for (auto k=start; k<mesh.size(); ++k)
                mesh[k].material.w = mesh[k].position.y < .5f*(y0+y1)*unitsPerMeter ? -2.f : -3.f;
            x += length;
            ++run;
        }
    }

    // A continuous masonry plinth down to the lowest part of the site,
    // with a dressed cap course and a timber sill below the floorboards.
    const float middle=.5f*(h.aft_m+h.fore_m),half=.5f*(h.fore_m-h.aft_m);
    const float depth=footings.foundationDepth;
    block(mesh,{middle,0,F-.5f*(depth+.34f)},{half,hw,.5f*(depth-.34f)},{.34f,.30f,.26f,0});
    block(mesh,{middle,0,F-.24f},{half+.045f,hw+.045f,.10f},{.48f,.44f,.385f,0});
    block(mesh,{middle,0,F-.08f},{half,hw,.06f},darkTimber);
    using Base=hangar::Footings;
    for(int i=0;i<Base::bays;++i) {
        const float run=Base::run(i),x=h.fore_m+run,top=h.slipHeight_m(run)-Base::capDrop;
        block(mesh,{x,0,top},{.15f,h.rampHalfWidth_m-.15f,.155f},darkTimber);
        for(size_t j=0;j<Base::rows.size();++j) {
            const float y=Base::rows[j],length=footings.lengths[i][j];
            if(length<=0) continue;
            const auto at=[&](float z){return meters(x,y,top-z);};
            tube(mesh,at(length),at(.12f),Base::radius*unitsPerMeter,.145f*unitsPerMeter,timber,true,12);
            tube(mesh,at(.32f),at(.25f),.164f*unitsPerMeter,.164f*unitsPerMeter,ironwork,true,12);
            if(y!=0 && length>1.3f)
                beam(mesh,{x,y,top-1.08f},{x,.7f*y,top-.10f},.08f,.095f,darkTimber);
        }
    }
    const float width=h.rampHalfWidth_m;
    for(bool front:{false,true}) {
        const float begin=front ? h.fore_m : h.aft_m-h.entryRun_m;
        const float end=front ? h.fore_m+h.slipRun_m : h.aft_m;
        for(float x=begin;x<end;x+=.5f) {
            const float a=*h.rampHeight_m(x,0),b=*h.rampHeight_m(x+.5f,0);
            // The same timber palette, traffic wear and caulk as the floor.
            // These planks run across the ramp, so the joint coordinate is X.
            const auto seed=std::uint32_t(2*(x-begin))*977+(front ? 13 : 26);
            const auto first=mesh.size();
            for(float y:{-width,0.f})
                face(mesh,meters(x,y,a),meters(x+.5f,y,b),meters(x+.5f,y+width,b),meters(x,y+width,a),
                     {0,0,1},boardColor(seed,0));
            for(auto k=first;k<mesh.size();++k) {
                auto& v=mesh[k];
                v.material=boardColor(seed,v.position.y/unitsPerMeter);
                v.material.w=v.position.x<(x+.25f)*unitsPerMeter ? -2.f : -3.f;
            }
            for(float y:{-width,width})
                face(mesh,meters(x,y,a),meters(x+.5f,y,b),meters(x+.5f,y,b-.18f),meters(x,y,a-.18f),
                     {0,y,0},darkTimber);
            face(mesh,meters(x,width,a-.18f),meters(x+.5f,width,b-.18f),
                 meters(x+.5f,-width,b-.18f),meters(x,-width,a-.18f),{0,0,-1},darkTimber);
        }
    }
    for(float y:{-1.6f,1.6f}) {
        beam(mesh,{h.fore_m-3,y,F+.05f},{h.fore_m,y,F+.05f},.08f,.05f,ironwork);
        float start=0;
        for(float run:{h.slipway.approach_m,h.slipRun_m}) {
            if(run>start) beam(mesh,{h.fore_m+start,y,h.slipHeight_m(start)+.05f},
                              {h.fore_m+run,y,h.slipHeight_m(run)+.05f},.08f,.05f,ironwork);
            start=run;
        }
    }
    // The frame: posts and knee braces along the walls, a bowstring truss on every bay line, purlins between.
    const int bays = std::max(1, int(std::round((h.fore_m - h.aft_m) / h.bay_m)));
    constexpr int segments = 16;
    for (int k = 0; k <= bays; ++k) {
        const float x = h.aft_m + (h.fore_m - h.aft_m) * float(k) / float(bays);
        for (const float side : {-1.0f, 1.0f}) {
            const float y = side * (hw - 0.16f);
            beam(mesh, {x, y, F}, {x, y, F + h.eaves_m}, 0.14f, 0.14f, timber);
            beam(mesh, {x, y, F + h.eaves_m - 1.7f}, {x, side * (hw - 1.7f), F + h.eaves_m - 0.12f}, 0.07f, 0.06f,
                 darkTimber);
        }
        beam(mesh, {x, -hw, F + h.eaves_m}, {x, hw, F + h.eaves_m}, 0.11f, 0.14f, timber);
        std::array<std::array<float, 2>, segments + 1> chord{};
        for (int j = 0; j <= segments; ++j) {
            const float y = -hw + 2 * hw * float(j) / segments;
            chord[std::size_t(j)] = {y, F + h.roofHeight_m(y) - 0.18f};
        }
        for (int j = 0; j < segments; ++j) {
            const auto& c0 = chord[std::size_t(j)];
            const auto& c1 = chord[std::size_t(j) + 1];
            beam(mesh, {x, c0[0], c0[1]}, {x, c1[0], c1[1]}, 0.11f, 0.13f, timber);
            // Verticals at every second joint, diagonals between them sloping down towards the middle.
            if (j > 0 && j % 2 == 0 && c0[1] - (F + h.eaves_m) > 0.3f) {
                beam(mesh, {x, c0[0], F + h.eaves_m}, {x, c0[0], c0[1]}, 0.06f, 0.07f, darkTimber);
            }
            if (j % 2 == 1) {
                const auto& low = chord[std::size_t(j < segments / 2 ? j + 1 : j - 1)];
                if (c0[1] - (F + h.eaves_m) > 0.3f) {
                    beam(mesh, {x, c0[0], c0[1]}, {x, low[0], F + h.eaves_m}, 0.05f, 0.06f, darkTimber);
                }
            }
        }
    }
    for (int j = 1; j < 2 * segments; j += 3) {
        const float y = -hw + 2 * hw * float(j) / float(2 * segments);
        const float z = F + h.roofHeight_m(y) - 0.03f;
        beam(mesh, {h.aft_m - 0.3f, y, z}, {h.fore_m + 0.3f, y, z}, 0.07f, 0.09f, darkTimber);
    }
    // Girts along the walls behind each row of plates.
    for (const float side : {-1.0f, 1.0f}) {
        for (int row = 1; row <= 3; ++row) {
            const float z = F + h.eaves_m * float(row) / 3 - 0.1f;
            beam(mesh, {h.aft_m, side * (hw + 0.1f), z}, {h.fore_m, side * (hw + 0.1f), z}, 0.05f, 0.08f, darkTimber);
        }
    }
    // The roof: sheets of corrugated iron over every bay, with skylights of wired glass in alternate bays.
    constexpr int sheets = 28;
    for (int b = 0; b < bays; ++b) {
        const float x0 = h.aft_m + (h.fore_m - h.aft_m) * float(b) / float(bays) - (b == 0 ? 0.4f : 0.0f);
        const float x1 = h.aft_m + (h.fore_m - h.aft_m) * float(b + 1) / float(bays) + (b + 1 == bays ? 0.4f : 0.0f);
        for (int m = 0; m < sheets; ++m) {
            const float y0 = -hw - 0.3f + (2 * hw + 0.6f) * float(m) / sheets;
            const float y1 = -hw - 0.3f + (2 * hw + 0.6f) * float(m + 1) / sheets;
            const float z0 = F + h.roofHeight_m(y0) + 0.09f, z1 = F + h.roofHeight_m(y1) + 0.09f;
            const bool skylight = b % 2 == 1 && (m == 7 || m == 8 || m == 19 || m == 20);
            const float tone = hash01(std::uint32_t(b * 97 + m));
            const Vector4 material = skylight ? Vector4{0.86f, 0.91f, 0.95f, 0.85f}
                                              : paint(Vector3Lerp({0.36f, 0.35f, 0.33f}, {0.44f, 0.31f, 0.22f}, tone * tone));
            twoSidedQuad(mesh, meters(x0, y0, z0), meters(x1, y0, z0), meters(x1, y1, z1), meters(x0, y1, z1), material);
        }
    }
    // The gables' boarding above the plates, up under the arch.
    const int gableColumns = int(std::round(2 * hw / 2.5f));
    const float gableWidth = 2 * hw / float(gableColumns);
    for (const float end : {h.aft_m, h.fore_m}) {
        for (int column = 0; column < gableColumns; ++column) {
            const float y0 = -hw + float(column) * gableWidth, y1 = y0 + gableWidth;
            float top = std::min(h.roofHeight_m(y0), h.roofHeight_m(y1));
            if (top - h.eaves_m < 0.3f) {
                top = h.eaves_m;
            }
            if (h.roofHeight_m(y0) - top > 0.01f || h.roofHeight_m(y1) - top > 0.01f) {
                twoSidedQuad(mesh, meters(end, y0, F + top - 0.02f), meters(end, y1, F + top - 0.02f),
                             meters(end, y1, F + h.roofHeight_m(y1) + 0.1f), meters(end, y0, F + h.roofHeight_m(y0) + 0.1f),
                             darkTimber);
            }
        }
    }
    // The doors, slid back outside the walls on their overhead tracks.
    for (const float end : {-1.0f, 1.0f}) {
        const float x = (end > 0 ? h.fore_m : h.aft_m) + end * 0.5f;
        beam(mesh, {x, -hw - 8, F + h.eaves_m + 0.25f}, {x, hw + 8, F + h.eaves_m + 0.25f}, 0.08f, 0.1f, ironwork);
        for (const float side : {-1.0f, 1.0f}) {
            beam(mesh, {x, side * (hw + 8), F}, {x, side * (hw + 8), F + h.eaves_m + 0.35f}, 0.12f, 0.12f, timber);
            for (int leaf = 0; leaf < 2; ++leaf) {
                const auto [p,r]=h.doorLeaf(end,side,leaf);
                block(mesh, p, r,
                      leaf ? Vector4{0.40f, 0.42f, 0.40f, 0} : Vector4{0.38f, 0.29f, 0.20f, 0});
            }
        }
    }
    // The crane runway the lamp hangs from: an I-beam under the tie beams, with a hanger down to the hook.
    const auto anchor = lamp.getAnchor_m();
    const float runwayZ = F + h.eaves_m - 0.27f;
    beam(mesh, {h.aft_m, anchor[1], runwayZ}, {h.fore_m, anchor[1], runwayZ}, 0.012f, 0.13f, ironwork);
    beam(mesh, {h.aft_m, anchor[1], runwayZ + 0.12f}, {h.fore_m, anchor[1], runwayZ + 0.12f}, 0.09f, 0.012f, ironwork);
    beam(mesh, {h.aft_m, anchor[1], runwayZ - 0.12f}, {h.fore_m, anchor[1], runwayZ - 0.12f}, 0.09f, 0.012f, ironwork);
    rod(mesh, {anchor[0], anchor[1], runwayZ - 0.13f}, {anchor[0], anchor[1], anchor[2] + 0.05f}, 0.012f, ironwork);
    // The lamp's feed: along the runway to the nearest truss, across it to the wall, down a post, and over the
    // floor to the ground power cart whose loop it shares.
    const auto cart = workshop::cartSpot(stand);
    const float trussX = h.aft_m + h.bay_m * std::round((cart[0] - h.aft_m) / h.bay_m);
    const std::array<std::array<float, 3>, 8> feed{{{anchor[0], anchor[1], anchor[2] + 0.05f},
                                                    {anchor[0], anchor[1] - 0.06f, runwayZ - 0.1f},
                                                    {trussX + 0.15f, anchor[1] - 0.06f, runwayZ - 0.1f},
                                                    {trussX + 0.15f, anchor[1] - 0.06f, F + h.eaves_m - 0.16f},
                                                    {trussX + 0.15f, -(hw - 0.33f), F + h.eaves_m - 0.16f},
                                                    {trussX + 0.15f, -(hw - 0.33f), F + 0.02f},
                                                    {cart[0] - 1.4f, cart[1], F + 0.02f},
                                                    {cart[0] - 0.6f, cart[1] - 0.2f, F + 0.5f}}};
    lampFeed.assign(feed.begin(), feed.end());

    // The ground power cart: an olive converter cabinet on four wheels, with its tow bar, dial and socket.
    const Vector4 olive{0.30f, 0.34f, 0.22f, 0};
    castBox(mesh, meters(cart[0],cart[1],F+.55f), meters(.6f,.35f,.3f), olive);
    block(mesh, {cart[0],cart[1],F+.26f}, {.61f,.355f,.035f}, ironwork);
    block(mesh, {cart[0], cart[1], F + 0.87f}, {0.62f, 0.37f, 0.02f}, darkTimber);
    // Cart-top isolation transformer, four stud diodes and finned regulator.
    const float cx = cart[0], cy = cart[1], deck = F + .89f;
    const Vector4 steel{.24f,.27f,.29f,0}, copper{.68f,.29f,.08f,0};
    // Louvered access covers, quarter-turn catches and recessed wheel hubs.
    for (float side : {-1.f,1.f}) {
        const float y = cy + side*.356f;
        block(mesh, {cx-.24f,y,F+.56f}, {.30f,.009f,.216f}, dark);
        block(mesh, {cx-.24f,y+side*.006f,F+.56f}, {.29f,.009f,.206f}, olive);
        for (int i = 0; i < 7; ++i) {
            const float z = F+.42f+i*.045f;
            block(mesh,{cx-.27f,y+side*.017f,z},{.19f,.005f,.011f},dark);
            block(mesh,{cx-.27f,y+side*.023f,z+.009f},{.192f,.009f,.006f},ironwork);
        }
        for (float z : {.39f,.73f})
            rod(mesh,{cx+.01f,y,F+z},{cx+.01f,y+side*.023f,F+z},.016f,brass);
        for (float x : {cx-.42f,cx+.42f}) {
            rod(mesh,{x,cy+side*.43f,F+.2f},{x,cy+side*.45f,F+.2f},.12f,steel);
            rod(mesh,{x,cy+side*.45f,F+.2f},{x,cy+side*.465f,F+.2f},.048f,brass);
        }
    }
    block(mesh, {cx-.37f,cy,deck+.16f}, {.18f,.09f,.16f}, steel);
    for (float x : {cx-.46f,cx-.28f}) {
        for (int i=0; i<10; ++i) {
            block(mesh, {x,cy,deck+.062f+i*.022f}, {.078f,.115f,.009f}, copper);
        }
    }
    block(mesh, {cx,cy,deck+.04f}, {.13f,.13f,.04f}, steel);
    for (float x : {cx-.065f,cx+.065f}) {
        for (float y : {cy-.065f,cy+.065f})
            rod(mesh, {x,y,deck+.08f}, {x,y,deck+.15f}, .036f, copper);
    }
    block(mesh, {cx+.37f,cy,deck+.09f}, {.16f,.12f,.09f}, olive);
    for (int i=0; i<10; ++i)
        block(mesh, {cx+.235f+.03f*i,cy,deck+.21f}, {.007f,.12f,.04f}, steel);
    block(mesh, {cx,-hw+.06f,F+.95f}, {.12f,.06f,.16f}, steel);
    mainsFeed = {meters(cx,-hw+.12f,F+.95f), meters(cx,-hw+.22f,F+.025f),
                 meters(cx-.69f,cy-.46f,F+.025f), meters(cx-.69f,cy,deck+.13f),
                 meters(cx-.52f,cy,deck+.16f)};
    windingFeed = {meters(cx-.28f,cy+.115f,deck+.16f), meters(cx-.21f,cy+.24f,deck+.16f),
                   meters(cx-.065f,cy+.065f,deck+.15f)};
    bridgeFeed = {meters(cx+.065f,cy+.065f,deck+.15f), meters(cx+.17f,cy+.22f,deck+.16f),
                  meters(cx+.29f,cy+.12f,deck+.13f)};
    regulatorFeed = {meters(cx+.44f,cy+.12f,deck+.13f), meters(cx+.44f,cy+.42f,deck+.09f),
                     meters(cx+.44f,cy+.42f,F+.55f), meters(cx,cy+.39f,F+.55f)};
    for (const float wx : {-0.42f, 0.42f}) {
        for (const float wy : {-0.4f, 0.4f}) {
            rod(mesh, {cart[0] + wx, cart[1] + wy - 0.04f, F + 0.2f}, {cart[0] + wx, cart[1] + wy + 0.04f, F + 0.2f},
                0.2f, {0.08f, 0.08f, 0.08f, 0});
        }
    }
    rod(mesh, {cart[0] - 0.6f, cart[1], F + 0.5f}, {cart[0] - 1.3f, cart[1], F + 0.3f}, 0.02f, ironwork);
    rod(mesh, {cart[0] + 0.2f, cart[1] + 0.35f, F + 0.65f}, {cart[0] + 0.2f, cart[1] + 0.37f, F + 0.65f}, 0.07f,
        {0.92f, 0.90f, 0.82f, 0.3f});
    rod(mesh, {cart[0], cart[1] + 0.34f, F + 0.55f}, {cart[0], cart[1] + 0.39f, F + 0.55f}, 0.035f, {0.1f, 0.1f, 0.1f, 0});

    // The flush panel surface is also the hit plane. Keep all trim outside it.
    const auto bezel = [&](const workshop::Surface& panel, Vector4 trim) {
        const auto place = [&](float x,float z,float depth) {
            return Vector3Add(panel.center,Vector3Transform({x,depth,z},panel.rotation));
        };
        const float w = panel.width/2, h = panel.height/2, u = unitsPerMeter;
        for (float side : {-1.f,1.f}) {
            box(mesh,place(0,side*(h+.012f*u),0),{w+.022f*u,.005f*u,.009f*u},trim,panel.rotation);
            box(mesh,place(side*(w+.012f*u),0,0),{.009f*u,.005f*u,h},trim,panel.rotation);
            for (float z : {-h,h}) {
                const float x = side*(w+.04f*u);
                tube(mesh,place(x,z,0),place(x,z,-.006f*u),.010f*u,.008f*u,brass,true,8);
            }
        }
    };
    // The console and the tilting drawing board carry the Vulkan panel surfaces.
    for (const auto station : {workshop::Station::console, workshop::Station::desk}) {
        const auto panel = workshop::surface(station, stand, F);
        const bool drawing = station == workshop::Station::desk;
        const float x = panel.center.x / unitsPerMeter, y = panel.center.y / unitsPerMeter;
        const float halfWidth = panel.width / (2 * unitsPerMeter);
        bezel(panel, drawing ? darkTimber : brass);
        castBox(mesh, panel.boardCenter(), {panel.width * 0.5f + workshop::boardSide, panel.boardHalfDepth,
                                       panel.height * 0.5f + workshop::boardEnd},
            drawing ? timber : ironwork, panel.rotation);
        castBox(mesh, panel.tableCenter(), {panel.width * 0.5f + workshop::tableOverhang,
                                       workshop::tableHalfDepth, workshop::tableHalfThickness},
            drawing ? timber : ironwork);
        for (const float lx : {-halfWidth + 0.06f, halfWidth - 0.06f}) {
            for (const float ly : {-0.2f, 0.48f}) {
                block(mesh, {x + lx, y + ly, F + 0.36f}, {0.047f, 0.047f, 0.36f}, drawing ? darkTimber : ironwork);
            }
            block(mesh, {x + lx, y + 0.37f, F + 0.94f}, {0.055f, 0.08f, 0.2f}, drawing ? darkTimber : ironwork);
        }
        block(mesh,{x,y+.47f,F+.20f},{halfWidth-.06f,.024f,.04f},darkTimber);
        // Splayed legs and stretchers on a round workshop stool.
        const float seatY = y-.86f;
        tube(mesh,meters(x,seatY,F+.47f),meters(x,seatY,F+.52f),.2f*unitsPerMeter,.19f*unitsPerMeter,timber,true,24);
        for (float dx : {-1.f,1.f}) {
            for (float dy : {-1.f,1.f})
                rod(mesh,{x+dx*.155f,seatY+dy*.155f,F},{x+dx*.1f,seatY+dy*.1f,F+.47f},.022f,darkTimber);
            rod(mesh,{x-.135f,seatY+dx*.135f,F+.17f},{x+.135f,seatY+dx*.135f,F+.17f},.012f,ironwork);
            rod(mesh,{x+dx*.135f,seatY-.135f,F+.16f},{x+dx*.135f,seatY+.135f,F+.16f},.012f,ironwork);
        }
    }

    {
        const auto radio = workshop::surface(workshop::Station::radio, stand, F);
        const Vector4 cabinet{0.28f, 0.15f, 0.09f, 0};
        bezel(radio, brass);
        castBox(mesh, radio.boardCenter(), {radio.width / 2 + workshop::boardSide, radio.boardHalfDepth,
                                       radio.height / 2 + workshop::boardEnd}, cabinet);
        castBox(mesh, radio.tableCenter(), {radio.width / 2 + workshop::tableOverhang, workshop::tableHalfDepth,
                                       workshop::tableHalfThickness}, timber);
        const float x = radio.tableCenter().x / unitsPerMeter, y = radio.tableCenter().y / unitsPerMeter;
        for (const float lx : {-0.50f, 0.50f}) {
            for (const float ly : {-0.34f, 0.34f}) {
                block(mesh, {x + lx, y + ly, F + 0.35f}, {0.048f, 0.048f, 0.35f}, darkTimber);
            }
        }
        const auto back = radio.boardCenter();
        for (float side : {-1.f,1.f}) {
            const float edge = x+side*(radio.width/2+workshop::boardSide)/unitsPerMeter;
            for (int i=0; i<8; ++i)
                block(mesh,{edge,back.y/unitsPerMeter,F+.96f+.047f*i},{.003f,.085f,.009f},dark);
            block(mesh,{x+side*.14f,back.y/unitsPerMeter,F+1.50f},{.018f,.026f,.035f},brass);
        }
        rod(mesh,{x-.15f,back.y/unitsPerMeter,F+1.535f},{x+.15f,back.y/unitsPerMeter,F+1.535f},.022f,darkTimber);
        tube(mesh, Vector3Add(back, {0.40f * unitsPerMeter, 0, radio.height / 2}),
             Vector3Add(back, {0.55f * unitsPerMeter, 0, radio.height / 2 + 0.52f * unitsPerMeter}),
             0.008f * unitsPerMeter, 0.004f * unitsPerMeter, bright);
        const auto route = workshop::radioCableRoute(stand, F);
        radioFeed.assign(route.begin(), route.end());
    }

    // Forged jaws and a narrower shank, usable both on the pegboard and on the floor.
    const auto spanner = [&](Vector3 centre, Vector3 along, Vector3 across, float length) {
        const auto at = [&](float u, float v) {
            return Vector3Scale(Vector3Add(centre,Vector3Add(Vector3Scale(along,length*u),
                                                           Vector3Scale(across,length*v))),unitsPerMeter);
        };
        const float r = length*.032f*unitsPerMeter;
        tube(mesh,at(-.38f,0),at(.38f,0),r,r,bright,true,6);
        for (float end : {-1.f,1.f}) for (float side : {-1.f,1.f}) {
            tube(mesh,at(end*.34f,0),at(end*.41f,side*.075f),r*1.35f,r,bright,true,6);
            tube(mesh,at(end*.41f,side*.075f),at(end*.5f,side*.075f),r,r*.75f,bright,true,6);
        }
    };
    // The workbench against the left wall, its vice, and spanners hung on a board behind it.
    const float benchX = -8, benchY = -(hw - 0.7f);
    block(mesh, {benchX, benchY, F + 0.9f}, {1.3f, 0.42f, 0.04f}, timber);
    block(mesh, {benchX, benchY, F + 0.25f}, {1.2f, 0.38f, 0.02f}, darkTimber);
    for (const float lx : {-1.2f, 1.2f}) {
        for (const float ly : {-0.35f, 0.35f}) {
            block(mesh, {benchX + lx, benchY + ly, F + 0.43f}, {0.05f, 0.05f, 0.43f}, darkTimber);
        }
    }
    castBox(mesh,meters(benchX+.9f,benchY+.25f,F+1.f),meters(.12f,.08f,.07f),{.18f,.255f,.24f,0});
    for (float dy : {.19f,.32f}) {
        block(mesh,{benchX+.9f,benchY+dy,F+1.10f},{.09f,.024f,.055f},ironwork);
        block(mesh,{benchX+.9f,benchY+dy,F+1.16f},{.10f,.027f,.009f},bright);
    }
    rod(mesh,{benchX+.9f,benchY+.50f,F+.97f},{benchX+.9f,benchY+.50f,F+1.14f},.009f,bright);
    rod(mesh, {benchX + 0.9f, benchY + 0.33f, F + 1.05f}, {benchX + 0.9f, benchY + 0.52f, F + 1.05f}, 0.012f, ironwork);
    block(mesh, {benchX, -(hw - 0.22f), F + 1.55f}, {1.25f, 0.02f, 0.5f}, {0.55f, 0.48f, 0.36f, 0});
    for (int i = 0; i < 8; ++i) {
        const float length = 0.16f + 0.035f * float(i);
        const float x = benchX-1.f+.27f*i;
        rod(mesh,{x,-hw+.22f,F+1.75f},{x,-hw+.31f,F+1.75f},.008f,ironwork);
        spanner({x,-hw+.275f,F+1.75f-.44f*length},{0,0,1},{1,0,0},length);
    }
    block(mesh, {benchX - 0.5f, benchY - 0.1f, F + 0.97f}, {0.18f, 0.03f, 0.03f}, {0.55f, 0.32f, 0.16f, 0}, 0.4f);
    block(mesh, {benchX - 0.3f, benchY + 0.05f, F + 0.95f}, {0.12f, 0.015f, 0.008f}, bright, -0.3f);

    // A red toolbox beside the deck, its lid open, and spanners dropped by it.
    const float boxX = stand.deckX_m[0] + 0.6f, boxY = -(stand.deckHalfWidth_m + 0.55f);
    const float boxFloor = hangar::groundHeight_m(state.model, hangarDiameter_m, boxX, boxY);
    const Vector4 red{0.62f, 0.10f, 0.07f, 0};
    block(mesh,{boxX,boxY,boxFloor+.045f},{.28f,.13f,.045f},red);
    for (float side : {-1.f,1.f}) {
        block(mesh,{boxX+side*.27f,boxY,boxFloor+.17f},{.01f,.13f,.09f},red);
        block(mesh,{boxX,boxY+side*.12f,boxFloor+.17f},{.26f,.01f,.09f},red);
        block(mesh,{boxX+side*.17f,boxY-.134f,boxFloor+.22f},{.024f,.007f,.033f},brass);
        block(mesh,{boxX,boxY+side*.045f,boxFloor+.15f},{.255f,.005f,.06f},ironwork);
        rod(mesh,{boxX-.21f,boxY+side*.075f,boxFloor+.15f},{boxX+.15f,boxY+side*.075f,boxFloor+.15f},.019f,bright);
        rod(mesh,{boxX+side*.12f,boxY,boxFloor+.09f},{boxX+side*.12f,boxY,boxFloor+.29f},.009f,ironwork);
    }
    box(mesh,meters(boxX,boxY+.163f,boxFloor+.374f),meters(.28f,.008f,.12f),red,MatrixRotateX(-.35f));
    rod(mesh,{boxX-.12f,boxY,boxFloor+.29f},{boxX+.12f,boxY,boxFloor+.29f},.014f,darkTimber);
    for (int i = 0; i < 3; ++i) {
        const float a = .7f*i-.5f;
        spanner({boxX+.5f+.15f*i,boxY-.25f+.1f*i,boxFloor+.014f},
                {std::cos(a),std::sin(a),0},{-std::sin(a),std::cos(a),0},.22f+.06f*i);
    }
    // Oil drums: three standing, one on its side.
    const std::array<Vector4, 4> drums{Vector4{0.55f, 0.12f, 0.08f, 0}, Vector4{0.18f, 0.30f, 0.20f, 0},
                                       Vector4{0.25f, 0.33f, 0.48f, 0}, Vector4{0.55f, 0.45f, 0.15f, 0}};
    const float drumX = -14, drumY = hw - 1.2f;
    for (int i = 0; i < 3; ++i) {
        const float x = drumX + 0.62f * float(i), y = drumY + (i == 1 ? -0.45f : 0.0f);
        tube(mesh,meters(x,y,F),meters(x,y,F+.88f),.29f*unitsPerMeter,.29f*unitsPerMeter,drums[i],true,24);
        for (float z : {.01f,.86f})
            rod(mesh,{x,y,F+z},{x,y,F+z+.02f},.295f,ironwork);
        rod(mesh,{x+.18f,y,F+.88f},{x+.18f,y,F+.91f},.038f,brass);
        block(mesh,{x,y-.287f,F+.45f},{.085f,.007f,.063f},{.84f,.72f,.48f,0});
        block(mesh,{x,y-.296f,F+.475f},{.06f,.003f,.009f},red);
        rod(mesh, {x, y, F + 0.3f}, {x, y, F + 0.33f}, 0.3f, drums[std::size_t(i)]);
        rod(mesh, {x, y, F + 0.58f}, {x, y, F + 0.61f}, 0.3f, drums[std::size_t(i)]);
    }
    rod(mesh, {drumX - 1.5f, drumY - 1.3f, F + 0.29f}, {drumX - 0.62f, drumY - 1.6f, F + 0.29f}, 0.29f, drums[3]);
    // Crates stacked at the back of the hall.
    const Vector4 crate{0.55f, 0.43f, 0.28f, 0};
    const auto packingCase = [&](Vector3 c, Vector3 h, float yaw) {
        const auto rotation = MatrixRotateZ(yaw);
        const auto at = [&](float x,float y,float z) {
            const auto v = Vector3Add(c,Vector3Transform({x,y,z},rotation));
            return std::array<float,3>{v.x,v.y,v.z};
        };
        block(mesh,at(0,0,0),{h.x,h.y,h.z},crate,yaw);
        for (float side : {-1.f,1.f}) {
            const float y = side*(h.y+.018f), x = side*(h.x+.018f);
            for (float z : {h.z-.04f,.04f-h.z}) {
                block(mesh,at(0,y,z),{h.x,.018f,.04f},darkTimber,yaw);
                block(mesh,at(x,0,z),{.018f,h.y,.04f},darkTimber,yaw);
            }
            beam(mesh,at(-h.x,y,.08f-h.z),at(h.x,y,h.z-.08f),.019f,.04f,timber);
            beam(mesh,at(x,-h.y,.08f-h.z),at(x,h.y,h.z-.08f),.019f,.04f,timber);
            for (int j = 1; j < 6; ++j) {
                block(mesh,at(h.x*(j/3.f-1),side*h.y,0),{.004f,.003f,h.z-.08f},timber,yaw);
                block(mesh,at(side*h.x,h.y*(j/3.f-1),0),{.003f,.004f,h.z-.08f},timber,yaw);
            }
        }
    };
    packingCase({-19,-hw+1.4f,F+.5f},{.6f,.6f,.5f},0);
    packingCase({-17.7f,-hw+1.2f,F+.4f},{.5f,.45f,.4f},.2f);
    packingCase({-18.9f,-hw+1.4f,F+1.3f},{.45f,.4f,.3f},-.15f);
    // A ladder leaning on the right wall.
    for (const float dx : {-0.24f, 0.24f}) {
        rod(mesh, {4 + dx, hw - 1.5f, F}, {4 + dx, hw - 0.3f, F + 4.6f}, 0.03f, timber);
    }
    for (int i = 1; i < 15; ++i) {
        const float t = float(i) / 15;
        rod(mesh, {3.76f, hw - 1.5f + 1.2f * t, F + 4.6f * t}, {4.24f, hw - 1.5f + 1.2f * t, F + 4.6f * t}, 0.018f, timber);
    }
    // A spare wooden propeller standing against the wall, one blade up.
    const float propX = -4, propY = hw - 0.35f;
    const auto hub = meters(propX,propY,F+1.5f);
    for (float angle : {0.f,tau/2}) {
        blade(mesh,hub,MatrixMultiply(MatrixRotateX(angle),MatrixRotateZ(tau/4)),1.49f*unitsPerMeter,
              .72f,0,{.58f,.36f,.17f,0},brass,1.f,BladeType::wooden,propellerHub(2, BladeType::wooden, 1, BladeMaterial::wood, false));
    }
    rod(mesh,{propX,propY-.09f,F+1.5f},{propX,propY+.09f,F+1.5f},.17f,darkTimber);
    rod(mesh,{propX,propY-.10f,F+1.5f},{propX,propY-.09f,F+1.5f},.11f,brass);
    for (int i=0; i<6; ++i) {
        const float x = propX+.078f*std::cos(i*tau/6), z = F+1.5f+.078f*std::sin(i*tau/6);
        rod(mesh,{x,propY-.11f,z},{x,propY-.10f,z},.014f,ironwork);
    }
}
