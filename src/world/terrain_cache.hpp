#pragma once

#include "world/map_tile.hpp"
#include <filesystem>

namespace SimulatorSandbox {

namespace world {

// Source bytes are retained only alongside the resident full-detail inputs.
// A null source means a coarse tile or a fallback, never a new cache write.
using TileBytes=std::shared_ptr<const std::string>;
template<class T> struct SourcedTile {
    T decoded;
    TileBytes online;
};
using ElevationStream=TileStream<SourcedTile<ElevationData>>;
using GroundStream=TileStream<SourcedTile<MapData>>;

class TerrainCache {
public:
    static constexpr std::uint64_t capacity=2'000'000'000;
    static constexpr int zoom=StreamPolicy{}.localZoom;
    static std::filesystem::path directory();
    explicit TerrainCache(std::filesystem::path root=directory(),std::uint64_t limit=capacity);
    ~TerrainCache();
    TerrainCache(const TerrainCache&)=delete;
    TerrainCache& operator=(const TerrainCache&)=delete;

    // One z15 tile owns exactly one full surface and one fine detail input.
    static std::array<TileKey,3> keys(TileKey dem) {
        return {dem,TileKey{zoom-2,dem.x/4,dem.y/4},TileKey{zoom-1,dem.x/2,dem.y/2}};
    }
    using Sources=std::array<TileBytes,3>;
    // Producer: main thread, after collection. Nonblocking, including when
    // storage is full or the worker cannot keep up with rapid flight.
    void publish(const std::vector<TileKey>& active,Geodetic eye,double height,terrain::Lod lod,
                 const ElevationStream& elevations,const GroundStream& maps);
    bool enqueue(TileKey dem,const Sources& sources);
    // Consumers: download workers only, after the primary source failed.
    std::string read(TileKey key);

    // Static HydroLAKES v1 responses are reusable across visits and DEM LODs.
    bool enqueueLakes(TileKey key,std::string body);
    std::string readLakes(TileKey key);

    // Flow forecasts have their own sampling positions and refresh rates,
    // independent of DEM coverage. They share the worker, size cap and LRU.
    struct FlowSnapshot {
        Geodetic site;
        std::string body;
    };
    static constexpr std::size_t maxFlowBytes=16384;
    static constexpr double flowRadius_m(bool marine) { return marine ? 3000. : 1200.; }
    bool enqueueFlow(Geodetic site,bool marine,std::string body);
    FlowSnapshot readFlow(Geodetic site,bool marine);
private:
    struct Worker;
    std::unique_ptr<Worker> worker;
    std::unordered_map<TileKey,Sources,TileKeyHash> submitted;
};
} // namespace world

} // namespace SimulatorSandbox
