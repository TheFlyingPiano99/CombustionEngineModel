#pragma once

#include "common/geometry.hpp"
#include <limits>
#include <optional>
#include "workshop/test_stand.hpp"

namespace SimulatorSandbox::workshop {
    enum class Station { console, desk, radio, deliveries };

    inline constexpr float unit = test_stand::unitsPerMeter;
    inline constexpr float boardSide = 0.06f * unit, boardEnd = 0.045f * unit;
    inline constexpr Vector3 tableOffset{0, 0.14f * unit, 0.74f * unit};
    inline constexpr float tableOverhang = 0.08f * unit;
    inline constexpr float tableHalfDepth = 0.43f * unit, tableHalfThickness = 0.04f * unit;

    struct Surface {
        Vector3 center;
        Matrix rotation;
        float width, height;
        float boardHalfDepth, floor;
        bool wall=false;

        Vector3 right() const { return {1, 0, 0}; }
        Vector3 down() const { return Vector3Transform({0, 0, -1}, rotation); }
        Vector3 normal() const { return Vector3Transform({0, -1, 0}, rotation); }
        Vector3 boardCenter() const {
            return Vector3Subtract(center, Vector3Scale(normal(), boardHalfDepth + 0.004f));
        }
        Vector3 tableCenter() const {
            return Vector3Add({center.x, center.y, floor}, tableOffset);
        }

        Matrix canvasToWorld(float canvasWidth, float canvasHeight) const {
            const auto x = Vector3Scale(right(), width);
            const auto y = Vector3Scale(down(), height);
            const auto origin = Vector3Subtract(center, Vector3Scale(Vector3Add(x, y), 0.5f));
            return {x.x / canvasWidth, y.x / canvasHeight, 0, origin.x,
                    x.y / canvasWidth, y.y / canvasHeight, 0, origin.y,
                    x.z / canvasWidth, y.z / canvasHeight, 0, origin.z,
                    0, 0, 0, 1};
        }

        // Unbounded canvas coordinates let lever and diagram drags continue across the board's edge.
        std::optional<Vector2> intersect(Vector3 eye, Vector3 ray, float canvasWidth, float canvasHeight) const {
            const auto n = normal();
            const float facing = Vector3DotProduct(ray, n);
            if (facing >= -0.00001f) return std::nullopt;
            const float depth = Vector3DotProduct(Vector3Subtract(center, eye), n) / facing;
            if (depth <= 0) return std::nullopt;
            const auto offset = Vector3Subtract(Vector3Add(eye, Vector3Scale(ray, depth)), center);
            return Vector2{(Vector3DotProduct(offset, right()) / width + 0.5f) * canvasWidth,
                           (Vector3DotProduct(offset, down()) / height + 0.5f) * canvasHeight};
        }
    };

    inline std::array<float, 2> consoleSpot(const test_stand::Layout& stand) {
        return {stand.deckX_m[0] - 0.4f, stand.deckHalfWidth_m + 1.5f};
    }

    inline Surface surface(Station station, const test_stand::Layout& stand, float floor_m) {
        const auto [x, y] = consoleSpot(stand);
        if (station == Station::deliveries)
            return {{-6.f*unit,14.75f*unit,(floor_m+2.25f)*unit},MatrixIdentity(),
                    3.2f*unit,2.f*unit,.075f*unit,floor_m*unit,true};
        if (station == Station::radio) {
            return {{(x + 4.75f) * unit, y * unit, (floor_m + 1.13f) * unit},
                    MatrixIdentity(), 0.95f * unit, 0.95f * unit * 5 / 8, 0.13f * unit, floor_m * unit};
        }
        const bool desk = station == Station::desk;
        const float width = (desk ? 1.90f : 1.62f) * unit;
        return {{(x + (desk ? 2.65f : 0.0f)) * unit, y * unit, (floor_m + (desk ? 1.13f : 1.29f)) * unit},
                MatrixRotateX(desk ? -1.20f : -0.43f), width, width * 5 / 8, (desk ? 0.035f : 0.07f) * unit,
                floor_m * unit};
    }

    inline std::array<float, 2> cartSpot(const test_stand::Layout& stand) {
        return {stand.deckX_m[0] - 1.0f, -(stand.deckHalfWidth_m + 1.3f)};
    }

    // From the back of the receiver, clear the tabletop before dropping to
    // the floor. Pass behind both benches and around the aft edge of the deck.
    inline std::array<std::array<float, 3>, 9> radioCableRoute(const test_stand::Layout& stand, float floor_m) {
        const auto radio = surface(Station::radio, stand, floor_m);
        const auto [cx, cy] = cartSpot(stand);
        const float x = radio.center.x / unit, y = radio.center.y / unit;
        const float behind = y + (tableOffset.y + tableHalfDepth) / unit + 0.22f;
        const float aft = cx - 0.95f, z = floor_m + 0.016f;
        return {{{x, y + 2 * radio.boardHalfDepth / unit, floor_m + 0.94f},
                 {x, behind - 0.12f, floor_m + 0.84f},
                 {x, behind, floor_m + 0.69f},
                 {x, behind, z + 0.10f},
                 {x - 0.10f, behind, z},
                 {aft + 0.15f, behind, z},
                 {aft, behind - 0.15f, z},
                 {aft, cy + 0.28f, z},
                 {cx - 0.60f, cy + 0.18f, floor_m + 0.50f}}};
    }

    inline std::optional<float> boxHit(Vector3 origin, Vector3 ray, Vector3 half) {
        float first = 0, last = std::numeric_limits<float>::infinity();
        const std::array o{origin.x, origin.y, origin.z}, d{ray.x, ray.y, ray.z}, h{half.x, half.y, half.z};
        for (std::size_t axis = 0; axis < o.size(); ++axis) {
            if (std::abs(d[axis]) < 0.000001f) {
                if (std::abs(o[axis]) > h[axis]) return std::nullopt;
                continue;
            }
            const float t0 = (-h[axis] - o[axis]) / d[axis], t1 = (h[axis] - o[axis]) / d[axis];
            const auto [lo, hi] = std::minmax(t0, t1);
            first = std::max(first, lo);
            last = std::min(last, hi);
            if (last < first) return std::nullopt;
        }
        return first;
    }

    inline std::optional<Vector2> floorPoint(Vector3 origin, Vector3 ray, float floor) {
        if (std::abs(ray.z) < 0.00001f) return std::nullopt;
        const float distance = (floor - origin.z) / ray.z;
        if (distance <= 0) return std::nullopt;
        return Vector2{origin.x + distance * ray.x, origin.y + distance * ray.y};
    }

    // Select either face of the furniture, not just the live, front-facing control surface.
    inline std::optional<float> stationHit(const Surface& panel, Vector3 eye, Vector3 direction) {
        const auto toBoard = MatrixTranspose(panel.rotation);
        const Vector3 boardHalf{panel.width / 2 + boardSide, panel.boardHalfDepth, panel.height / 2 + boardEnd};
        const auto board = boxHit(Vector3Transform(Vector3Subtract(eye, panel.boardCenter()), toBoard),
                               Vector3Transform(direction, toBoard), boardHalf);
        if(panel.wall) return board;
        const Vector3 tableHalf{panel.width / 2 + tableOverhang, tableHalfDepth, tableHalfThickness};
        const auto base = boxHit(Vector3Subtract(eye, panel.tableCenter()), direction, tableHalf);
        return board && (!base || *board <= *base) ? board : base;
    }
}
