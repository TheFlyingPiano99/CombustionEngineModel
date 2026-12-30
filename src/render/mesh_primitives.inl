// Shared by the scene and the offline FBX exporter.
namespace {
    constexpr float tau = 2 * std::numbers::pi_v<float>;
    constexpr Vector4 casting{0.16f, 0.18f, 0.155f, -.55f};
    constexpr Vector4 dark{0.095f, 0.098f, 0.104f, 0};
    constexpr Vector4 steel{0.43f, 0.42f, 0.385f, -.95f};
    constexpr Vector4 brass{0.70f, 0.395f, 0.11f, -.75f};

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

    Vector3 meters(float x, float y, float z) { return {x * unitsPerMeter, y * unitsPerMeter, z * unitsPerMeter}; }
    Vector3 toScene(const std::array<float, 3>& world_m) {
        return {world_m[0] * unitsPerMeter, world_m[1] * unitsPerMeter, world_m[2] * unitsPerMeter};
    }

    void sphere(Mesh& mesh, Vector3 centre, float radius, Vector4 material, int slices = 18, int stacks = 10) {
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

    constexpr int pipeSides = 10;
    struct PipeRing {
        Vector3 centre;
        Vector3 tangent;
        float radius;
        Vector3 inward{};
        float innerScale = 1;
        float station_m = 0;
    };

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

    // Map a unit-length +Z mesh between two live attachment points.
    void stretch(Mesh& mesh,const Mesh& rest,Vector3 start,Vector3 end,float width=1) {
        const auto d=Vector3Subtract(end,start);
        const auto length=Vector3Length(d);
        if(length<1.e-7f) return;
        const auto z=Vector3Scale(d,1/length);
        const auto x=Vector3Normalize(Vector3Perpendicular(z));
        const auto y=Vector3CrossProduct(z,x);
        // The reference tube starts at +Y (perpendicular to +Z).
        const Matrix basis{-y.x,x.x,z.x,0, -y.y,x.y,z.y,0, -y.z,x.z,z.z,0, 0,0,0,1};
        for(auto v:rest) {
            v.position.x*=width;
            v.position.y*=width;
            v.position.z*=length;
            v.position=Vector3Add(start,Vector3Transform(v.position,basis));
            v.normal.z*=width/length;
            v.normal=Vector3Normalize(Vector3Transform(v.normal,basis));
            mesh.push_back(v);
        }
    }
}
