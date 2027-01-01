#pragma once
#include "world/map_tile.hpp"
#include <algorithm>
#include <span>

namespace SimulatorSandbox {

namespace bridge_layout {
// Sparse GPU-only edits to a transport slot. Never change the source
// centerlines: bridge tracing, grading and wheel contact need them intact.
struct RoadPaint {
    using Word=std::uint32_t;
    static constexpr Word clipped=1u<<15;
    static constexpr Word capacity=world::MapTile::slotWords-world::MapTile::coverWords;
    world::MapData source;
    std::vector<std::pair<Word,Word>> flags;
    std::vector<Word> tail;

    void apply(std::span<Word,capacity> slot) const {
        for(auto [at,bits]:flags) slot[at]=bits;
        std::ranges::copy(tail,slot.end()-tail.size());
    }
    void restore(std::span<Word,capacity> slot) const {
        for(auto [at,bits]:flags) slot[at]=source->transport[at];
    }
};
using RoadPaintWindow=std::array<std::shared_ptr<const RoadPaint>,std::tuple_size_v<world::MapWindow>>;
} // namespace bridge_layout

} // namespace SimulatorSandbox
