#pragma once
#include <bit>
#include <cstdint>
#include "common/geometry.hpp"

namespace SimulatorSandbox {

struct SceneVertex {
    Vector3 position;
    Vector3 normal;
    Vector4 material;       // w: emissivity or negative gloss (-2 to -3: across plank); opacity (blended)
    uint32_t part = 0;      // MovingPart on machinery; packed bed offset and spill bit on terrain

    // The undisturbed height also drives road grading and stream levels.
    // The low byte holds the spill and weld flags and the shore LOD blend.
    // Retain 15 mantissa bits for the drop (sub-mm resolution at 30 m).
    // Keep in sync with scene.vert.
    static uint32_t terrainPart(float drop,bool spill,bool border,float detail) {
        const auto band=uint32_t(detail*63.f+.5f);
        return (std::bit_cast<uint32_t>(drop)&~255u)|(band<<2)|uint32_t(spill)|(border ? 2u : 0u);
    }
    bool shoreCorner() const { return (part&2u)!=0; }
    float shoreDetail() const { return float((part>>2)&63u)/63.f; }
    float bedOffset() const { return std::bit_cast<float>(part&~255u); }
    float solidHeight() const { return position.z-bedOffset(); }
};

} // namespace SimulatorSandbox
