#pragma once
#include <cstdint>

namespace SimulatorSandbox {

namespace world::routes {
// Preserve both signed grid coordinates, including cells west and south
// of the projection origin. Hash collisions still compare the full key.
constexpr std::uint64_t routeCellKey(int x,int y) {
    return (std::uint64_t(std::uint32_t(x))<<32) | std::uint32_t(y);
}
}

} // namespace SimulatorSandbox
