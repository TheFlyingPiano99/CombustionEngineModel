#pragma once
#include "frame.hpp"
#include <map>

namespace SimulatorSandbox::render {

// A generation identifies the backing image. Slot coordinates alone are
// insufficient after a resize, or when a paired lantern changes owners.
struct ShadowSlot {
    uint64_t generation;
    int32_t layer;
    uint32_t x,y,side;
    bool operator==(const ShadowSlot&) const=default;
};
struct ShadowFace {
    LightId light{};
    uint32_t face=0;
    ShadowSlot slot{};
    std::array<float,16> projection{};
    std::array<float,4> positionRange{};
    std::vector<uint64_t> revisions;
    bool known=true;
    bool operator==(const ShadowFace&) const=default;
};
struct SpatialCaster {
    std::array<float,3> center;
    float radius;
    uint64_t model;
    std::array<float,8> pose;
    bool operator==(const SpatialCaster&) const=default;
};

class ShadowHistory {
    using Cell=std::pair<int32_t,int32_t>;
    struct Snapshot {
        uint64_t device=0,origin=0;
        float cellSize=0;
        std::map<Cell,std::vector<SpatialCaster>> cells;
        std::vector<ShadowFace> faces;
    };
    Snapshot completed,pending;
    std::vector<Cell> dirty;
    bool compatible=false,staged=false;
public:
    // Only the last successfully completed submission can supply depth.
    // Starting another frame discards any unconfirmed assignments.
    void begin(uint64_t device,uint64_t origin,float cellSize,std::span<const SpatialCaster> casters);
    bool stage(ShadowFace face);
    void discard(ShadowSlot slot);
    void complete();
    void cancel();
};
}
