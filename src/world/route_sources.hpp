#pragma once
#include "world/planet_world.hpp"
#include <span>

namespace SimulatorSandbox {

namespace world::routes {
enum class Mode { road, rail };
constexpr int elevationZoom=StreamPolicy{}.localZoom;
constexpr int generalZoom=elevationZoom-2;

// OpenFreeMap's cached OpenMapTiles snapshot has one shared z14 layer.
// Online sources supply their actual provider and layer limits.
struct Limits {
    int road=14,rail=14;
    int maximum(Mode mode) const { return mode==Mode::road ? road : rail; }
};
std::optional<Limits> networkLimits(std::string_view tileJson);

struct Area {
    TileKey key; // footprint of one fine elevation tile, even while pending
    ElevationData elevation;
    bool ready() const {
        return key.zoom==elevationZoom && elevation && elevation->key==key && elevation->valid();
    }
};
struct Input {
    TileKey key; // original native tile address, before any display scaling
    std::shared_ptr<const std::string> bytes;
    std::uint64_t revision=0;
};
struct Coverage {
    TileKey area,source;
    Mode mode;
    std::uint64_t revision;
    ElevationData elevation;
};
struct XY {
    double x,y;
    auto operator<=>(const XY&) const = default;
};
struct Attributes {
    std::optional<std::uint64_t> id;
    Mode mode;
    std::string kind,subclass,surface,access,service;
    double width;
    int layer,direction,speed;
    bool bridge,tunnel,ramp,roundabout;
    auto operator<=>(const Attributes&) const = default;
};
struct Way {
    Attributes attributes;
    std::vector<XY> points; // unscaled global Mercator tile coordinates at elevationZoom
    auto operator<=>(const Way&) const = default;
};
struct Water {
    TileKey source;
    std::optional<std::uint64_t> id;
    std::vector<std::vector<XY>> rings; // preserve outer/hole winding and provider margins
    auto operator<=>(const Water&) const = default;
};
struct Network {
    std::vector<Coverage> coverage;
    std::vector<Way> ways;
    std::vector<Water> water;
};

// Building and airport fetches are independent. Only these requests may
// add tiles for network detail. The same gate applies to resident bytes.
std::vector<TileKey> requests(std::span<const Area> areas,Limits limits);
Network collect(std::span<const Area> areas,Limits limits,std::span<const Input> inputs);
}

} // namespace SimulatorSandbox
