#pragma once
#include "world/aerial.hpp"
#include "world/bathymetry.hpp"
#include "world/terrain_cache.hpp"

namespace SimulatorSandbox {

namespace world::residency {
using Bytes=TileMemory::Bytes;
// Charge allocated capacity, not just live elements. Include allowance for
// the key, shared ownership and cache node even for an empty skyline tile.
constexpr Bytes record=256;

template<class T> Bytes storage(const std::vector<T>& v) {
    return v.capacity()*sizeof(T);
}
inline Bytes storage(const std::vector<bool>& v) { return (v.capacity()+7)/8; }
template<class K,class V> Bytes storage(const std::unordered_map<K,V>& map) {
    return map.bucket_count()*2*sizeof(void*)+map.size()*(sizeof(typename std::unordered_map<K,V>::value_type)+3*sizeof(void*));
}
inline Bytes source(const TileBytes& bytes) {
    return bytes ? sizeof(std::string)+bytes->capacity()+1 : 0;
}
inline Bytes cost(const SourcedTile<ElevationData>& tile) {
    return record+source(tile.online)+(tile.decoded ? sizeof(TerrainTile)+storage(tile.decoded->elevation_m) : 0);
}
inline Bytes cost(const MapData& tile) {
    if(!tile) return record;
    const auto& m=*tile;
    Bytes bytes=record+sizeof(m)+source(m.routeBytes)+storage(m.cover)+storage(m.surface)+storage(m.ocean)+storage(m.flowing)
        +storage(m.reaches)+storage(m.waterRows)+storage(m.buildings)+storage(m.transport)
        +storage(m.strokeSources)+storage(m.routeLayers)+storage(m.roadRules)+storage(m.airports)+storage(m.crossings)
        +storage(m.places)+storage(m.signs)+storage(m.roadJunctions)+storage(m.levelCrossings);
    for(const auto& a:m.airports) bytes+=a.name.capacity()+a.icao.capacity()+a.iata.capacity()+3;
    for(const auto& p:m.places) bytes+=p.name.capacity()+1;
    for(const auto& c:m.crossings) bytes+=storage(c.line);
    return bytes;
}
inline Bytes cost(const SourcedTile<MapData>& tile) {
    return cost(tile.decoded)+(tile.decoded && tile.decoded->routeBytes==tile.online ? 0 : source(tile.online));
}
inline Bytes cost(const AerialData&) { return record+sizeof(AerialTile); }
inline Bytes cost(const DepthData& tile) {
    return record+(tile ? sizeof(DepthTile)+storage(tile->bed.elevation_m)+storage(tile->lakes)+storage(tile->levels) : 0);
}
// The request ring only decides what to fetch. Keep sampling fine DEMs
// already present anywhere on the local ground, including on the way back.
inline void includeFine(std::vector<TileKey>& keys,const ElevationStream& stream) {
    if(keys.empty() || keys.front().zoom!=StreamPolicy{}.localZoom) return;
    const auto centre=keys.front();
    const int n=tileSide(centre.zoom),radius=StreamPolicy::outer;
    const std::unordered_set<TileKey,TileKeyHash> requested(keys.begin(),keys.end());
    for(int y=std::max(0,centre.y-radius);y<=std::min(n-1,centre.y+radius);++y)
        for(int x=-radius;x<=radius;++x) {
            const TileKey key{centre.zoom,(centre.x+x+n)%n,y};
            if(!requested.contains(key) && stream.resident(key)) keys.push_back(key);
        }
}

struct ArrivalWindow {
    std::vector<ElevationData> elevations;
    MapWindow maps{},detail{};
    HorizonWindow horizon{};
    SkylineWindow skyline{};
    DepthWindow depths{};
};

struct Destination {
    std::vector<TileKey> heights,ground,depths,skyline;
    std::unordered_set<TileKey,TileKeyHash> skylineSet;
    explicit Destination(std::optional<Geodetic> site) {
        if(!site) return;
        const auto keys=TerrainCache::keys(tileFor(*site,TerrainCache::zoom));
        heights={keys[0],keys[1]};
        ground={keys[1],keys[2]};
    }
    // Use the ordinary on-ground plan, independently of transit altitude.
    void planArrival(const TileStreamPlanner& planner,Geodetic site,float range) {
        heights=planner.streamTiles(site,0);
        auto plan=planMaps(heights,site,{},range,range>0);
        ground=std::move(plan.local);
        const auto append=[](auto& list,TileKey key) {
            if(std::ranges::find(list,key)==list.end()) list.push_back(key);
        };
        for(auto key:heights) if(key.zoom==TerrainCache::zoom)
            append(ground,TerrainCache::keys(key)[2]);
        for(auto key:ground) if(key.zoom==TerrainCache::zoom-2)
            append(depths,DepthTile::parent(key));
        for(auto key:plan.skyline) if(std::ranges::find(ground,key)==ground.end()) {
            skyline.push_back(key);
            skylineSet.insert(key);
        }
    }
    // Read shared immutable inputs without marking the visible atlas delivered.
    void collect(ArrivalWindow& window,const ElevationStream& elevations,const GroundStream& maps,
                 const TileStream<DepthData>& beds,const TileStream<MapData>& outlines) const {
        window.elevations.clear();
        for(auto key:heights) if(auto data=elevations.get(key))
            window.elevations.push_back(data->decoded);
        for(auto key:ground) if(auto tile=maps.get(key)) {
            if(key.zoom==TerrainCache::zoom-4) window.horizon[horizonSlot(key)]=tile->decoded;
            else (key.zoom==TerrainCache::zoom-1?window.detail:window.maps)[MapTile::slot(key)]=tile->decoded;
        }
        for(auto key:depths) if(auto tile=beds.get(key)) window.depths[DepthTile::slot(key)]=*tile;
        outlines.forCached([&](TileKey key,const MapData& tile) {
            if(skylineSet.contains(key)) footprintSlot(window.skyline,key)=tile;
        });
    }
    std::optional<float> elevation(Geodetic site,const ElevationStream& stream) const {
        for(auto key:heights) {
            if(!tileContains(key,site)) continue;
            const auto tile=stream.get(key);
            if(!tile || !tile->decoded) continue;
            const auto uv=tileUv(key,site);
            const float h=tile->decoded->sample(uv[0],uv[1]);
            if(usableElevation(h)) return h;
        }
        return {};
    }
};

// The skyline and ground atlases address the same vector tiles. Borrow
// full maps for distant footprints, and keep the skyline child in place
// while its local roads/cover are loading. Never copy or thin footprints.
inline std::vector<TileKey> handoff(GroundStream& maps,TileStream<MapData>& outlines,
                                    const std::vector<TileKey>& local,const std::vector<TileKey>& distant,
                                    SkylineWindow& skyline,const std::vector<TileKey>& preload={},
                                    const std::vector<TileKey>& preloadSkyline={}) {
    maps.retarget(local,distant,preload);
    skyline.fill({});
    constexpr int parent=StreamPolicy{}.localZoom-2;
    maps.forCached([&](TileKey key,const auto& tile) {
        if(key.zoom<parent) return;
        if(std::ranges::find(preload,key)!=preload.end() &&
           std::ranges::find(local,key)==local.end() && std::ranges::find(distant,key)==distant.end()) return;
        footprintSlot(skyline,key)=tile.decoded;
    });
    std::vector<TileKey> missing;
    for(auto key:distant) {
        const auto& full=footprintSlot(skyline,key);
        if(!full || full->key!=key) missing.push_back(key);
    }
    outlines.retarget(missing,local,preloadSkyline);
    const std::unordered_set<TileKey,TileKeyHash> wanted(distant.begin(),distant.end());
    outlines.forCached([&](TileKey key,const MapData& tile) {
        if(!preloadSkyline.empty() && !wanted.contains(key)) return;
        auto& slot=footprintSlot(skyline,key);
        if(!slot) slot=tile;
    });
    for(auto key:local) if(key.zoom>=parent) {
        auto& slot=footprintSlot(skyline,key);
        if(slot && maps.get(key)) slot.reset(); // local atlas now owns this address
    }
    return missing;
}

// Fast travel changes download order, not coverage or mesh resolution.
inline void prioritize(std::vector<TileKey>& plan,const std::vector<TileKey>& corridor) {
    auto first=plan.begin();
    for(auto key:corridor) {
        const auto it=std::find(first,plan.end(),key);
        if(it==plan.end()) continue;
        std::rotate(first,it,it+1);
        ++first;
    }
}
} // namespace world::residency

} // namespace SimulatorSandbox
