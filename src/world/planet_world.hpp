#pragma once

#include "world/global_coordinates.hpp"
#include "world/terrain_lod.hpp"
#include "world/world_clock.hpp"
#include <algorithm>
#include <any>
#include <array>
#include <cmath>
#include <chrono>
#include <condition_variable>
#include <compare>
#include <concepts>
#include <cstdint>
#include <deque>
#include <functional>
#include <limits>
#include <memory>
#include <mutex>
#include <numbers>
#include <optional>
#include <stdexcept>
#include <stop_token>
#include <string>
#include <string_view>
#include <thread>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace SimulatorSandbox {

namespace world {

// WGS-84 stand centres, not city centroids. Surveyed against the OpenFreeMap
// z14 water polygons and checked at the simulation's z13 cover resolution.
// The apron ends 18 m east of each stand and the launch is another 10 m out.
struct WorkshopLocation {
    std::string_view id;
    std::string_view name;
    Geodetic coordinate;
};

inline constexpr std::array<WorkshopLocation, 7> workshopLocations{{
    {"budapest-danube", "Budapest / Danube", {47.4318, 19.045206, 0}},
    {"amsterdam-port", "Amsterdam / Westpoort", {52.400132, 4.818776, 0}},
    {"hamburg-hafen", "Hamburg / Hafen", {53.534337, 9.988135, 0}},
    {"london-royal-docks", "London / Royal Docks", {51.505358, .032262, 0}},
    {"venice-lagoon", "Venice / Lagoon", {45.439293, 12.362950, 0}},
    {"new-orleans-industrial-canal", "New Orleans / Industrial Canal", {30.015691, -90.030301, 0}},
    {"singapore-keppel", "Singapore / Keppel Harbour", {1.258234, 103.823329, 0}},
}};

inline constexpr const WorkshopLocation& workshopLocation(std::size_t index) {
    return workshopLocations[index % workshopLocations.size()];
}

inline std::size_t workshopDestination(std::size_t current,int offset) {
    constexpr int n=int(workshopLocations.size());
    return (int(current)+offset%n+n)%n;
}

struct WorkshopBearing {
    std::size_t index = 0;
    double distance_m = std::numeric_limits<double>::infinity();
    double radians = 0; // clockwise from true north
};

inline WorkshopBearing bearingTo(Geodetic position,Geodetic dest) {
    constexpr double rad = std::numbers::pi/180.;
    const double lat = position.latitude_deg*rad;
    const double lon = (dest.longitude_deg-position.longitude_deg)*rad;
    const double other = dest.latitude_deg*rad;
    const double east = std::sin(lon)*std::cos(other);
    const double north = std::cos(lat)*std::sin(other)-std::sin(lat)*std::cos(other)*std::cos(lon);
    const double dot = std::sin(lat)*std::sin(other)+std::cos(lat)*std::cos(other)*std::cos(lon);
    return {0,6371008.8*std::atan2(std::hypot(east,north),dot),std::atan2(east,north)};
}

inline WorkshopBearing nearestWorkshop(Geodetic position) {
    WorkshopBearing result;
    for (std::size_t i=0;i<workshopLocations.size();++i) {
        auto candidate=bearingTo(position,workshopLocations[i].coordinate);
        if(candidate.distance_m<result.distance_m) result={i,candidate.distance_m,candidate.radians};
    }
    return result;
}

// Slippy-map addressing is used only for streamed data. Geometry is still
// placed in the WGS-84 tangent frame, so Web Mercator distortion never leaks
// into physics or local rendering.
struct TileKey {
    int zoom = 0;
    int x = 0;
    int y = 0;

    auto operator<=>(const TileKey&) const = default;
};

struct TileKeyHash {
    std::size_t operator()(TileKey key) const noexcept {
        std::size_t result = std::size_t(key.zoom) * 0x9e3779b9U;
        result ^= std::size_t(key.x) + 0x9e3779b9U + (result << 6) + (result >> 2);
        result ^= std::size_t(key.y) + 0x9e3779b9U + (result << 6) + (result >> 2);
        return result;
    }
};

inline std::string openStreetMapTileUrl(TileKey tile) {
    return "https://tile.openstreetmap.org/" + std::to_string(tile.zoom) + "/"
        + std::to_string(tile.x) + "/" + std::to_string(tile.y) + ".png";
}

inline std::string terrariumElevationTileUrl(TileKey tile) {
    return "https://s3.amazonaws.com/elevation-tiles-prod/terrarium/" + std::to_string(tile.zoom) + "/"
        + std::to_string(tile.x) + "/" + std::to_string(tile.y) + ".png";
}

inline int tileSide(int zoom) {
    return 1 << std::clamp(zoom, 0, 22);
}

// Chebyshev distance, wrapping only longitude at the date line.
inline int tileSteps(TileKey a,TileKey b) {
    if(a.zoom!=b.zoom) return std::numeric_limits<int>::max();
    const int dx=std::abs(a.x-b.x);
    return std::max(std::min(dx,tileSide(a.zoom)-dx),std::abs(a.y-b.y));
}

inline TileKey tileFor(Geodetic point, int zoom) {
    zoom = std::clamp(zoom, 0, 22);
    constexpr double maxMercatorLatitude = 85.0511287798066;
    const double latitude = std::clamp(point.latitude_deg, -maxMercatorLatitude, maxMercatorLatitude);
    const double longitude = std::clamp(point.longitude_deg, -180.0, 180.0);
    const double n = double(tileSide(zoom));
    const double x = n * (longitude + 180.0) / 360.0;
    const double latitudeRadians = latitude * std::numbers::pi / 180.0;
    const double y = n * (1.0 - std::asinh(std::tan(latitudeRadians)) / std::numbers::pi) / 2.0;
    const int side = tileSide(zoom);
    const int ix = ((int(std::floor(x)) % side) + side) % side;
    return {zoom, ix, std::clamp(int(std::floor(y)), 0, side - 1)};
}

inline Geodetic tileCenter(TileKey tile) {
    const int side = tileSide(tile.zoom);
    const double x = (double(tile.x) + 0.5) / side;
    const double y = (double(tile.y) + 0.5) / side;
    const double longitude = x * 360.0 - 180.0;
    const double latitude = std::atan(std::sinh(std::numbers::pi * (1.0 - 2.0 * y))) * 180.0 /
                            std::numbers::pi;
    return {latitude, longitude, 0};
}

inline Geodetic tileCoordinate(TileKey tile, double u, double v) {
    const int side = tileSide(tile.zoom);
    const double x = (double(tile.x) + std::clamp(u, 0.0, 1.0)) / side;
    const double y = (double(tile.y) + std::clamp(v, 0.0, 1.0)) / side;
    const double longitude = x * 360.0 - 180.0;
    const double latitude = std::atan(std::sinh(std::numbers::pi * (1.0 - 2.0 * y))) * 180.0 /
                            std::numbers::pi;
    return {latitude, longitude, 0};
}

inline bool tileContains(TileKey tile, Geodetic point) {
    const int side = tileSide(tile.zoom);
    const double x = side * (point.longitude_deg + 180.0) / 360.0;
    const double latitude = std::clamp(point.latitude_deg, -85.0511287798066, 85.0511287798066)
                          * std::numbers::pi / 180.0;
    const double y = side * (1.0 - std::asinh(std::tan(latitude)) / std::numbers::pi) / 2.0;
    const int wrappedX = ((int(std::floor(x)) % side) + side) % side;
    return wrappedX == tile.x && std::clamp(int(std::floor(y)), 0, side - 1) == tile.y;
}

inline std::array<double, 2> tileUv(TileKey tile, Geodetic point) {
    const int side = tileSide(tile.zoom);
    const double x = side * (point.longitude_deg + 180.0) / 360.0;
    const double latitude = std::clamp(point.latitude_deg, -85.0511287798066, 85.0511287798066)
                          * std::numbers::pi / 180.0;
    const double y = side * (1.0 - std::asinh(std::tan(latitude)) / std::numbers::pi) / 2.0;
    return {x - std::floor(x), y - std::floor(y)};
}

enum class MapLayer { elevation, coastline, hydrography, buildings };

// Reject empty pixels and no-data sentinels before interpolation: mixing
// even one RGB(0,0,0) corner into a valid sample can create a km-deep pit.
inline constexpr float missingElevation = std::numeric_limits<float>::quiet_NaN();
inline bool usableElevation(float h) {
    return h>=-11000.f && h<=9000.f && h!=-9999.f;
}

struct TerrainTile {
    TileKey key{};
    int samplesPerSide = 0;
    std::vector<float> elevation_m;

    bool valid() const {
        return samplesPerSide > 1
            && elevation_m.size() == std::size_t(samplesPerSide) * std::size_t(samplesPerSide);
    }
    float at(int x, int y) const {
        if (!valid()) return missingElevation;
        x = std::clamp(x, 0, samplesPerSide - 1);
        y = std::clamp(y, 0, samplesPerSide - 1);
        return elevation_m[std::size_t(y * samplesPerSide + x)];
    }
    float sample(double u, double v) const {
        return interpolate(u,v,false);
    }
    float seabed(double u,double v) const {
        return interpolate(u,v,true);
    }
private:
    float interpolate(double u,double v,bool bathymetry) const {
        if(!valid()) return missingElevation;
        const float x = float(std::clamp(u,0.,1.) * (samplesPerSide - 1));
        const float y = float(std::clamp(v,0.,1.) * (samplesPerSide - 1));
        const int i = int(std::floor(x)), j = int(std::floor(y));
        const float tx=x-i,ty=y-j;
        float total=0,weight=0;
        const auto add=[&](float h,float w) {
            if(!usableElevation(h)) return;
            // Terrarium includes ocean-floor depths. No exposed land is
            // this low. Do not mix the abyss into a coastal terrain sample
            // while the vector water tile is still in flight.
            total+=w*(!bathymetry && h < -500.f ? 0.f : h);
            weight+=w;
        };
        add(at(i,j),(1-tx)*(1-ty));
        add(at(i+1,j),tx*(1-ty));
        add(at(i,j+1),(1-tx)*ty);
        add(at(i+1,j+1),tx*ty);
        return weight>0 ? total/weight : missingElevation;
    }
};

using ElevationData=std::shared_ptr<const TerrainTile>;

inline float terrariumElevation(unsigned red, unsigned green, unsigned blue, unsigned alpha=255) {
    const float h=float(red * 256U + green + blue / 256.0 - 32768.0);
    return alpha && usableElevation(h) ? h : missingElevation;
}

// Approximate permanent mountain snow, not a live snow-cover observation.
// Ease from high tropical summits to lower polar ridges in both hemispheres.
inline float mountainSnowLine_m(double latitude_deg) {
    const float t=std::clamp((float(std::abs(latitude_deg))-18.f)/55.f,0.f,1.f);
    return std::lerp(4800.f,800.f,t*t*(3-2*t));
}

struct StreamPolicy {
    // Keep the full-strength view, then fade over another 20%. The grid
    // follows the centre tile, so allow half a tile for motion on each axis.
    static constexpr float visibleRadiusTiles = 9.96f;
    static constexpr float fadeScale = 1.2f;
    static constexpr float outerRadiusTiles = visibleRadiusTiles*fadeScale;
    static constexpr float halfSpanTiles = outerRadiusTiles+.5f;
    static constexpr int outer = int(halfSpanTiles+.5f);
    // Worst alignment of 2*outer+1 fine tiles in four-tile parents.
    static constexpr int parentSpan = (2*outer+7)/4;
    // The horizon uses z11 elevation and water silhouettes only. Leave
    // the z13 scenery radius and its GPU atlas unchanged.
    static constexpr float cameraScale = 2.f;
    static constexpr float horizonScale = 2.f*cameraScale;
    static constexpr float horizonHalfSpan = horizonScale*outerRadiusTiles+.5f;
    static constexpr int horizonOuter = int(horizonHalfSpan+.5f);
    static constexpr int horizonSpan = 8; // power-of-two torus, shared with the shader
    static_assert((2*horizonOuter+31)/16<=horizonSpan);
    double localRadius_m = 14000;
    double regionalRadius_m = 25000;
    int localZoom = 15;
    int regionalZoom = 10;
    // At the Mercator limit a z15 tile is only ~106 m across. Allow
    // extra tiles there only for the protected core and its seam taps.
    static constexpr int detailBudget=64, maxDetailTiles=128;
    std::size_t maxVisibleTiles = maxDetailTiles + parentSpan*parentSpan + horizonSpan*horizonSpan;
};

inline int terrainZoomForDistance(double cameraDistance_m, const StreamPolicy& policy = {}) {
    return cameraDistance_m <= policy.localRadius_m ? policy.localZoom :
           cameraDistance_m <= policy.regionalRadius_m ? policy.regionalZoom : 3;
}

// Selects a bounded set of tiles around the camera. The renderer can hand the
// keys to an async cache; no global terrain mesh is ever allocated here.
class TileStreamPlanner {
public:
    explicit TileStreamPlanner(StreamPolicy policy = {}) : policy(policy) {}

    std::vector<TileKey> visibleTiles(Geodetic center, double cameraDistance_m) const {
        const int zoom = cameraDistance_m <= policy.localRadius_m ? policy.localZoom :
                         cameraDistance_m <= policy.regionalRadius_m ? policy.regionalZoom : 3;
        const auto middle = tileFor(center, zoom);
        const int side = tileSide(zoom);
        const int radius = cameraDistance_m <= policy.localRadius_m ? 1 : 0;
        std::vector<TileKey> result;
        result.reserve(std::min(policy.maxVisibleTiles, std::size_t((2 * radius + 1) * (2 * radius + 1))));
        std::vector<std::pair<int, int>> offsets;
        for (int dy = -radius; dy <= radius; ++dy)
            for (int dx = -radius; dx <= radius; ++dx)
                offsets.emplace_back(dx, dy);
        std::ranges::sort(offsets, [](auto a, auto b) {
            const int da = std::abs(a.first) + std::abs(a.second);
            const int db = std::abs(b.first) + std::abs(b.second);
            return da == db ? std::pair{a.second, a.first} < std::pair{b.second, b.first} : da < db;
        });
        for (const auto [dx, dy] : offsets) {
            const int wrapped = ((middle.x + dx) % side + side) % side;
            result.push_back({zoom, wrapped, std::clamp(middle.y + dy, 0, side - 1)});
            if (result.size() == policy.maxVisibleTiles) return result;
        }
        return result;
    }

    // Cover a moving 3x3 detail window with coarser parents. Fetch the
    // centre parent early so it can fill gaps while detail is in flight.
    std::vector<TileKey> streamTiles(Geodetic center, double distance,
                                     std::optional<Geodetic> ahead = {}) const {
        auto tiles = visibleTiles(center, distance);
        if (distance > policy.localRadius_m || policy.localZoom < 2 || tiles.empty()) return tiles;
        const auto middle = tiles.front();
        const int side = tileSide(middle.zoom);
        if (tiles.size() >= policy.maxVisibleTiles) return tiles;
        const auto parent = TileKey{middle.zoom-2,middle.x/4,middle.y/4};
        tiles.insert(tiles.begin()+1,parent);
        // Warm the next strip of DEMs without moving the observer, map
        // atlas or horizon. Clamp even at high latitudes where tiles shrink.
        if(ahead) {
            const auto future=tileFor(*ahead,middle.zoom);
            if(future!=middle) {
                const int dx=(future.x-middle.x+side+side/2)%side-side/2;
                const int dy=future.y-middle.y;
                const TileKey next{middle.zoom,(middle.x+std::clamp(dx,-1,1)+side)%side,
                                   middle.y+std::clamp(dy,-1,1)};
                for(auto key:visibleTiles(tileCenter(next),distance)) {
                    if(tiles.size()>=policy.maxVisibleTiles) break;
                    if(std::ranges::find(tiles,key)==tiles.end()) tiles.push_back(key);
                }
            }
        }
        // Terrarium ends at z15. A fixed three-tile window is narrower
        // than a kilometre on its short side in much of Europe. Rank extra
        // tiles by distance to their nearest edge, not their centres.
        const auto uv=tileUv(middle,center);
        const double metres=40075016.686*std::cos(std::clamp(center.latitude_deg,-85.,85.)*
                                                  std::numbers::pi/180.)/side;
        constexpr double preload_m=1120.; // native mesh plus the recentering margin
        const int radius=std::min(6,int(std::ceil(preload_m/metres)));
        if(radius>1) {
            std::vector<std::pair<double,TileKey>> extra;
            for(int y=-radius;y<=radius;++y) for(int x=-radius;x<=radius;++x) {
                if((std::abs(x)<=1 && std::abs(y)<=1) || middle.y+y<0 || middle.y+y>=side) continue;
                const double dx=std::max(0.,std::abs(x+.5-uv[0])-.5);
                const double dy=std::max(0.,std::abs(y+.5-uv[1])-.5);
                const double d=std::hypot(dx,dy)*metres;
                if(d<=preload_m) extra.push_back({d,{middle.zoom,(middle.x+x+side)%side,middle.y+y}});
            }
            std::sort(extra.begin(),extra.end());
            for(const auto& [d,key]:extra) {
                if(tiles.size()>=StreamPolicy::detailBudget+1 && d>terrain::Lod::core_m) break;
                if(tiles.size()>=std::min(policy.maxVisibleTiles,std::size_t(StreamPolicy::maxDetailTiles+1))) break;
                if(std::ranges::find(tiles,key)==tiles.end()) tiles.push_back(key);
            }
        }
        // Rank parents by their nearest edge to the entire observer tile.
        // Work in unwrapped coordinates until the last step at the date line.
        using Policy=StreamPolicy;
        std::array<std::pair<int,TileKey>,Policy::parentSpan*Policy::parentSpan+
                                            Policy::horizonSpan*Policy::horizonSpan> nearby;
        int count=0;
        const auto addLevel=[&](int levels,int outer) {
            const int scale=1<<levels, n=side/scale;
            const int west=middle.x/scale-(outer+scale-1-middle.x%scale)/scale;
            for(int y=std::max(0,middle.y-outer)/scale; y<=std::min(side-1,middle.y+outer)/scale; ++y) {
                for(int x=west; x<=(middle.x+outer)/scale; ++x) {
                    int dx=std::max({0,scale*x-middle.x-1,middle.x-scale*(x+1)});
                    int dy=std::max({0,scale*y-middle.y-1,middle.y-scale*(y+1)});
                    int d2=dx*dx+dy*dy;
                    if(d2>outer*outer) continue;
                    TileKey key{middle.zoom-levels,(x%n+n)%n,y};
                    // Finish the nearest shoreline before distant relief.
                    if(key!=parent) nearby[count++]={d2+(levels==4 ? 25 : 0),key};
                }
            }
        };
        addLevel(2,Policy::outer);
        if(middle.zoom>=4) addLevel(4,Policy::horizonOuter);
        std::sort(nearby.begin(),nearby.begin()+count);
        for(int i=0;i<count && tiles.size()<policy.maxVisibleTiles;++i) {
            const auto key=nearby[i].second;
            if(side>=16*Policy::horizonSpan || std::ranges::find(tiles,key)==tiles.end()) tiles.push_back(key);
        }
        return tiles;
    }

    // When the camera crosses a fine tile in less time than a normal
    // fetch + mesh build, cover the moving corridor first.
    bool fastFlight(Geodetic eye,double horizontal_m_s,bool active) const {
        const double metres=40075016.686*std::cos(std::clamp(eye.latitude_deg,-85.,85.)*
                                                  std::numbers::pi/180.)/tileSide(policy.localZoom);
        return horizontal_m_s>std::max(350.,metres*(active ? .85 : 1.5));
    }
    struct Transit {
        std::vector<TileKey> elevation,ground;
    };
    Transit transitTiles(Geodetic eye,Geodetic ahead) const {
        const int zoom=policy.localZoom;
        const auto centre=tileFor(eye,zoom);
        const auto parent=tileFor(eye,zoom-2);
        const auto horizon=tileFor(eye,zoom-4);
        const auto detail=tileFor(eye,zoom-1);
        // Keep the z15 address first for the mesh UV origin. Both
        // downloads and decoding are otherwise ordered broad to narrow.
        Transit plan{{centre,horizon},{horizon,parent}};
        const auto add=[](auto& list,TileKey key) {
            if(std::ranges::find(list,key)==list.end()) list.push_back(key);
        };
        const auto shared=[&](TileKey key) { add(plan.elevation,key); add(plan.ground,key); };

        // One step along the heading at each scale, even when the
        // predicted position is already several tiles away.
        const auto step=[&](TileKey key,int radius) {
            const auto future=tileFor(ahead,key.zoom);
            const int n=tileSide(key.zoom);
            const int dx=(future.x-key.x+n+n/2)%n-n/2,dy=future.y-key.y;
            const double scale=double(radius)/std::max({radius,std::abs(dx),std::abs(dy)});
            return TileKey{key.zoom,(key.x+int(std::round(scale*dx))+n)%n,key.y+int(std::round(scale*dy))};
        };
        // Cover the intervening tile too when the predicted point
        // is several horizon cells ahead. Never fold on the 8x8 atlas.
        shared(step(horizon,1));
        shared(step(horizon,2));
        shared(step(horizon,3));
        shared(parent);
        add(plan.ground,detail);
        shared(step(parent,2));
        add(plan.ground,step(detail,1));
        const auto neighbours=[&](TileKey key,int radius,auto visit) {
            const int n=tileSide(key.zoom);
            for(int y=-radius;y<=radius;++y) for(int x=-radius;x<=radius;++x)
                if(key.y+y>=0 && key.y+y<n) visit(TileKey{key.zoom,(key.x+x+n)%n,key.y+y});
        };
        neighbours(horizon,1,shared);
        shared(step(parent,1));
        neighbours(parent,1,shared);
        neighbours(detail,1,[&](TileKey k){add(plan.ground,k);});
        neighbours(horizon,3,shared);
        return plan;
    }

    const StreamPolicy& settings() const { return policy; }

private:
    StreamPolicy policy;
};

// The render windows are views, not cache expiration policies. Only inactive
// payloads live here. Active payloads remain charged to the same budget while
// pinned by a stream. No callbacks into streams while holding this lock.
class TileMemory {
public:
    using Bytes=std::uint64_t;
    static constexpr Bytes capacity=4'800'000'000ull;
    struct Camera {
        Geodetic eye;
        float east=0,north=0; // horizontal unit look direction, not travel direction
        float halfFov=0;
    };
    explicit TileMemory(Bytes limit=capacity) : limit(limit),available(limit) {}
    void observe(Camera view,std::optional<Bytes> workingSet={}) {
        const std::scoped_lock lock(mutex);
        if(camera.eye.latitude_deg!=view.eye.latitude_deg || camera.eye.longitude_deg!=view.eye.longitude_deg ||
           camera.east!=view.east || camera.north!=view.north || camera.halfFov!=view.halfFov) {
            camera=view;
            stale=true;
        }
        // Account for meshes, the simulation and other process allocations.
        // A sample alone never evicts anything. If the process is already
        // over target, trade old bytes for new, not an entire neighbourhood.
        if(workingSet) available=*workingSet>=limit ? used : used+std::min(limit-used,limit-*workingSet);
    }
    struct Stats { Bytes used,parked,reused,evicted; };
    Stats stats() const { const std::scoped_lock lock(mutex); return {used,parked,reused,evicted}; }
    // Under explicit process pressure release only unpinned data, without
    // allocating a victim list. Hold off on growth until the next sample.
    void trimInactive() {
        const std::scoped_lock lock(mutex);
        evicted+=inactive.size();
        inactive.clear();
        order.clear();
        stale=true;
        used-=parked;
        parked=0;
        available=used;
    }

private:
    template<class> friend class TileStream;
    using Time=std::chrono::steady_clock::time_point;
    struct Id {
        const void* owner;
        TileKey tile;
        bool operator==(const Id&) const=default;
    };
    struct Hash {
        std::size_t operator()(Id id) const {
            return TileKeyHash{}(id.tile)^std::hash<const void*>{}(id.owner);
        }
    };
    struct Entry {
        std::any payload;
        Time retry;
        Bytes bytes;
        Ecef centre;
        double radius;
    };
    struct Victim {
        Id id;
        bool outside;
        double distance;
        bool operator<(const Victim& b) const {
            if(outside!=b.outside) return !outside;
            if(distance!=b.distance) return distance<b.distance;
            return id.tile<b.id.tile;
        }
    };
    mutable std::mutex mutex;
    Camera camera{};
    Bytes limit,available,used=0,parked=0,reused=0,evicted=0;
    std::unordered_map<Id,Entry,Hash> inactive;
    bool stale=true;
    std::vector<Victim> order;

    // ECEF chord distances wrap naturally at the date line. Use the near
    // edge and guard the view cone by the tile radius, not just its centre.
    void rank() {
        order.clear();
        order.reserve(inactive.size());
        const LocalFrame frame({camera.eye.latitude_deg,camera.eye.longitude_deg,0});
        const float sine=std::sin(camera.halfFov),cosine=std::cos(camera.halfFov);
        for(const auto& [id,entry]:inactive) {
            const auto p=frame.toLocal(entry.centre);
            const double x=p.east_m,y=p.north_m,z=p.up_m;
            const double along=x*camera.east+y*camera.north;
            const double across=std::abs(x*camera.north-y*camera.east);
            const bool outside=across*cosine-along*sine>entry.radius || along < -entry.radius;
            order.push_back({id,outside,std::sqrt(x*x+y*y+z*z)-entry.radius});
        }
        std::make_heap(order.begin(),order.end());
        stale=false;
    }

    // Only a successful decode can displace an old record. Count the
    // replaced payload as free first, including disk-to-live refreshes.
    bool replace(Bytes old,Bytes incoming) {
        const std::scoped_lock lock(mutex);
        if(incoming>limit-(used-parked-old)) return false;
        if(incoming>old && used-parked+incoming-old>available) return false;
        const auto next=used-old+incoming;
        const auto target=std::max(available,used-parked);
        if(parked && next>target && incoming>old) {
            if(stale) rank();
            const auto release=std::min({next-target,incoming-old,parked});
            const auto before=parked;
            while(before-parked<release) {
                std::pop_heap(order.begin(),order.end());
                auto victim=inactive.extract(order.back().id);
                order.pop_back();
                parked-=victim.mapped().bytes;
                used-=victim.mapped().bytes;
                ++evicted;
            }
        }
        used=used-old+incoming;
        return true;
    }

    template<class Payload>
    void park(Id id,Payload data,Time retry,Bytes cost) {
        const auto at=tileCenter(id.tile);
        const double radius=.72*40075016.686*std::cos(at.latitude_deg*std::numbers::pi/180.)/tileSide(id.tile.zoom);
        const std::scoped_lock lock(mutex);
        inactive.emplace(id,Entry{std::move(data),retry,cost,LocalFrame::toEcef(at),radius});
        parked+=cost;
        stale=true;
    }
    template<class Payload>
    std::optional<Payload> lookup(Id id,Time* activate=nullptr) {
        const std::scoped_lock lock(mutex);
        const auto i=inactive.find(id);
        if(i==inactive.end()) return {};
        auto data=std::any_cast<Payload>(i->second.payload);
        if(activate) {
            ++reused;
            *activate=i->second.retry;
            parked-=i->second.bytes;
            inactive.erase(i);
            stale=true;
        }
        return data;
    }
    void detach(const void* owner,Bytes active) {
        const std::scoped_lock lock(mutex);
        used-=active;
        std::erase_if(inactive,[&](const auto& pair) {
            if(pair.first.owner!=owner) return false;
            used-=pair.second.bytes;
            parked-=pair.second.bytes;
            return true;
        });
        stale=true;
    }
};

// Network-backed tile cache. Requests are queued by the render/application
// thread, while all HTTP work happens on worker threads. The cache is bounded so
// zooming to the planet view cannot retain a planet-sized image set.
template<class Payload>
class TileStream {
public:
    using Fetcher = std::function<bool(TileKey, Payload&)>;
    using CancellableFetcher = std::function<bool(TileKey, Payload&, std::stop_token)>;

    explicit TileStream(Fetcher fetcher = {}, std::size_t maxCached = 32, std::size_t workerCount = 4,
                        Fetcher fallback = {},std::chrono::milliseconds retry=std::chrono::seconds(10))
        : TileStream([fetch=std::move(fetcher)](TileKey key,Payload& out,std::stop_token) {
              return fetch && fetch(key,out);
          },maxCached,workerCount,std::move(fallback),retry) {}

    template<class Fetch> requires std::invocable<Fetch&,TileKey,Payload&,std::stop_token>
    explicit TileStream(Fetch fetch,std::size_t maxCached=32,std::size_t workerCount=4,
                        Fetcher fallback={},std::chrono::milliseconds retry=std::chrono::seconds(10))
        : fetcher(std::move(fetch)), fallback(std::move(fallback)), retryDelay(retry),
          maxCached(std::max<std::size_t>(1, maxCached)) {
        workerCount = std::clamp<std::size_t>(workerCount, 1, 8);
        workers.reserve(workerCount);
        for (std::size_t i = 0; i < workerCount; ++i) {
            try {
                workers.emplace_back([this] { run(); });
            } catch(const std::system_error&) {
                // A partially constructed pool must not unwind through
                // joinable std::threads (which would call terminate).
                if(workers.empty()) throw;
                break; // continue at reduced parallelism
            } catch(...) {
                stop();
                throw;
            }
        }
    }
    ~TileStream() {
        stop();
        if(memory) {
            TileMemory::Bytes active=0;
            for(const auto& [key,value]:cache) active+=measure(value);
            memory->detach(this,active);
        }
    }
    TileStream(const TileStream&) = delete;
    TileStream& operator=(const TileStream&) = delete;

    // Opt in before the first request. The chart and other non-terrain
    // streams retain their independent, count-limited behaviour.
    void useMemory(std::shared_ptr<TileMemory> pool,TileMemory::Bytes (*cost)(const Payload&)) {
        const std::scoped_lock lock(mutex);
        if(!pool || !cost || memory || !wanted.empty() || !cache.empty())
            throw std::logic_error("Attach tile memory once, before streaming");
        memory=std::move(pool);
        measure=cost;
    }

    // A cached full map also supplies skyline footprints outside the GPU
    // ground atlas, without scheduling a second download or redecoding it.
    std::optional<Payload> resident(TileKey key) const {
        const std::scoped_lock lock(mutex);
        const auto it=cache.find(key);
        if(it!=cache.end()) return it->second;
        if(memory) return memory->lookup<Payload>({this,key});
        return {};
    }

    // Include warm handles without marking them as delivered. One lock for
    // a whole atlas handoff; callers only copy the immutable handles.
    void forCached(auto visit) const {
        const std::scoped_lock lock(mutex);
        for(const auto& [key,value]:cache) visit(key,value);
    }

    void request(const std::vector<TileKey>& tiles) {
        bool added = false;
        {
            const std::scoped_lock lock(mutex);
            const auto now = std::chrono::steady_clock::now();
            const bool hadBacklog=!requests.empty();
            for (const auto tile : tiles) {
                if(wanted.insert(tile).second) restore(tile);
                if (!due(tile,now) || !queued.insert(tile).second) continue;
                requests.push_back(tile);
                added = true;
            }
            // retain() only knows about old jobs. Insert newly requested
            // near tiles ahead of outstanding horizon work, preserving any
            // unrelated requests and never duplicating in-flight transfers.
            if(added && hadBacklog) {
                auto remaining=queued;
                std::deque<TileKey> ordered;
                for(auto tile:tiles) if(remaining.erase(tile)) ordered.push_back(tile);
                for(auto tile:requests) if(remaining.erase(tile)) ordered.push_back(tile);
                requests.swap(ordered);
            }
        }
        if (added) changed.notify_all();
    }

    std::optional<Payload> get(TileKey tile,bool deliveredOnly=false) const {
        const std::scoped_lock lock(mutex);
        if(deliveredOnly && !delivered.contains(tile)) return std::nullopt;
        const auto found = cache.find(tile);
        return found == cache.end() ? std::nullopt : std::optional<Payload>(found->second);
    }

    std::optional<Payload> takeReady(TileKey tile) {
        const std::scoped_lock lock(mutex);
        const auto found = cache.find(tile);
        if (found == cache.end() || delivered.contains(tile)) return std::nullopt;
        delivered.insert(tile);
        return found->second;
    }

    // One lock per stream, not one per key per frame. Copy cheap immutable
    // handles in priority order, then let the caller publish without the lock.
    std::vector<std::pair<TileKey,Payload>> collect(const std::vector<TileKey>& keys) {
        std::vector<std::pair<TileKey,Payload>> ready;
        const std::scoped_lock lock(mutex);
        if(cache.size()==delivered.size()) return ready;
        for(const auto key:keys) {
            const auto it=cache.find(key);
            if(it!=cache.end() && delivered.insert(key).second) ready.emplace_back(key,it->second);
        }
        return ready;
    }

    void resetDelivery() {
        const std::scoped_lock lock(mutex);
        delivered.clear();
    }

    std::size_t deliveredCount() const {
        const std::scoped_lock lock(mutex);
        return delivered.size();
    }

    // A successful HTTP transfer may still contain an invalid image. Let
    // the usual worker retry it, rather than pinning a bad cache entry.
    void rejectDelivery(TileKey tile) {
        const std::scoped_lock lock(mutex);
        if(!delivered.erase(tile)) return;
        if(memory) memory->replace(measure(cache.at(tile)),0);
        cache.erase(tile);
        if(wanted.contains(tile))
            retryAfter[tile]=std::chrono::steady_clock::now()+retryDelay;
    }

    // Change priority and queue newly visible tiles under the same lock.
    // No worker should pick a distant old job in between these operations.
    void retarget(const std::vector<TileKey>& tiles,const std::vector<TileKey>& warm={},
                  const std::vector<TileKey>& preload={}) {
        setWindow(tiles,warm,true,preload);
    }
    void retain(const std::vector<TileKey>& tiles,const std::vector<TileKey>& warm={}) {
        setWindow(tiles,warm,false);
    }

    std::size_t size() const {
        const std::scoped_lock lock(mutex);
        return cache.size();
    }

private:
    void restore(TileKey tile) {
        if(!memory || cache.contains(tile)) return;
        TileMemory::Time retry{};
        if(auto data=memory->lookup<Payload>({this,tile},&retry)) {
            cache.emplace(tile,std::move(*data));
            if(retry!=TileMemory::Time{}) retryAfter[tile]=retry;
        }
    }

    bool due(TileKey tile,std::chrono::steady_clock::time_point now) const {
        if(inFlight.contains(tile)) return false;
        // An offline fallback is usable while awaiting an online retry.
        const auto it=retryAfter.find(tile);
        return it==retryAfter.end() ? !cache.contains(tile) : now>=it->second;
    }

    // Obsolete transfers stop cooperatively. Remove their flight records
    // before signalling: a rapid A -> B -> A can immediately request A
    // again, and the original worker no longer owns that tile.
    // Warm handles are needed by another atlas but do not need downloads.
    // Inactive handles outside both windows move to shared RAM, if enabled.
    void setWindow(const std::vector<TileKey>& tiles,const std::vector<TileKey>& warm,bool schedule,
                   const std::vector<TileKey>& preload={}) {
        std::unordered_set<TileKey, TileKeyHash> next(tiles.begin(), tiles.end());
        next.insert(preload.begin(),preload.end());
        const std::unordered_set<TileKey, TileKeyHash> envelope(warm.begin(),warm.end());
        std::vector<std::stop_source> retired;
        {
            const std::scoped_lock lock(mutex);
            wanted = next;
            std::erase_if(inFlight,[&](const auto& job) {
                if(next.contains(job.first)) return false;
                retired.push_back(job.second);
                return true;
            });
            std::erase_if(cache, [&](const auto& entry) {
                const auto key=entry.first;
                if(next.contains(key) || envelope.contains(key)) return false;
                if(memory) {
                    const auto it=retryAfter.find(key);
                    memory->park({this,key},entry.second,it==retryAfter.end() ? TileMemory::Time{} : it->second,
                                 measure(entry.second));
                }
                return true;
            });
            std::erase_if(retryAfter, [&](const auto& entry) {
                return !next.contains(entry.first) && !cache.contains(entry.first);
            });
            std::erase_if(delivered, [&next](const TileKey& tile) { return !next.contains(tile); });
            // The download can remain active after its atlas slot has retired.
            for(auto key:preload)
                if(std::ranges::find(tiles,key)==tiles.end()) delivered.erase(key);
            if(memory) for(auto tile:warm) restore(tile);
            const auto now=std::chrono::steady_clock::now();
            requests.clear();
            const auto prior=std::move(queued);
            queued.clear();
            const auto queue=[&](TileKey tile) {
                restore(tile);
                const bool enqueue=schedule ? due(tile,now) : prior.contains(tile);
                if(enqueue && queued.insert(tile).second) requests.push_back(tile);
            };
            // Centre and fallback stay first even when travelling between continents.
            const auto split=tiles.begin()+std::min<std::size_t>(2,tiles.size());
            std::for_each(tiles.begin(),split,queue);
            std::ranges::for_each(preload,queue);
            std::for_each(split,tiles.end(),queue);
        }
        for(auto& job:retired) job.request_stop();
        changed.notify_all();
    }

    void stop() {
        decltype(inFlight) retired;
        {
            const std::scoped_lock lock(mutex);
            stopRequested = true;
            retired.swap(inFlight);
        }
        for(auto& [key,job]:retired) job.request_stop();
        changed.notify_all();
        for (auto& worker : workers) if (worker.joinable()) worker.join();
    }

    void run() {
        for (;;) {
            TileKey tile;
            std::stop_token token;
            {
                std::unique_lock lock(mutex);
                changed.wait(lock, [this] { return stopRequested || !requests.empty(); });
                if (stopRequested) return;
                tile = requests.front();
                requests.pop_front();
                queued.erase(tile);
                token=inFlight.try_emplace(tile).first->second.get_token();
            }
            Payload payload{};
            bool received = false;
            try {
                received = fetcher && fetcher(tile, payload, token);
            } catch (...) {
                received = false;
            }
            bool restored=false;
            if(!received && fallback) {
                bool needed;
                {
                    const std::scoped_lock lock(mutex);
                    needed=!stopRequested && owns(tile,token) && !cache.contains(tile);
                }
                if(needed) try {
                    payload={};
                    restored=fallback(tile,payload);
                } catch (...) { restored=false; }
            }
            const std::scoped_lock lock(mutex);
            if(!owns(tile,token)) continue;
            inFlight.erase(tile);
            if (!received) retryAfter[tile] = std::chrono::steady_clock::now() + retryDelay;
            if (received || restored) {
                if(memory && !memory->replace(cache.contains(tile) ? measure(cache.at(tile)) : 0,measure(payload))) {
                    retryAfter[tile]=std::chrono::steady_clock::now()+retryDelay;
                    continue;
                }
                if(received) retryAfter.erase(tile);
                delivered.erase(tile);
                cache[tile] = std::move(payload);
                while (!memory && cache.size() > maxCached) {
                    const auto evicted = cache.begin()->first;
                    delivered.erase(evicted);
                    cache.erase(cache.begin());
                }
            }
        }
    }

    // Called with mutex held. Checking just the key would allow a stale
    // completion (or failure deadline) to replace a newer download.
    bool owns(TileKey tile,const std::stop_token& token) const {
        const auto it=inFlight.find(tile);
        return it!=inFlight.end() && it->second.get_token()==token;
    }

    mutable std::mutex mutex;
    std::condition_variable changed;
    std::vector<std::thread> workers;
    CancellableFetcher fetcher;
    Fetcher fallback;
    std::chrono::milliseconds retryDelay;
    std::size_t maxCached;
    std::shared_ptr<TileMemory> memory;
    TileMemory::Bytes (*measure)(const Payload&)=nullptr;
    bool stopRequested = false;
    std::deque<TileKey> requests;
    std::unordered_set<TileKey, TileKeyHash> queued;
    std::unordered_map<TileKey,std::stop_source,TileKeyHash> inFlight;
    std::unordered_set<TileKey, TileKeyHash> wanted;
    std::unordered_set<TileKey, TileKeyHash> delivered;
    std::unordered_map<TileKey, std::chrono::steady_clock::time_point, TileKeyHash> retryAfter;
    std::unordered_map<TileKey, Payload, TileKeyHash> cache;
};
using TileStreamService = TileStream<std::string>;

// Stable low-frequency noise for procedural dryland decoration. Real terrain
// and water masks come from streamed map data; this is only the art direction
// layer applied where the map says the tile is dry land.
struct StylizedLandSample {
    float grass = 0.7f;
    float warmth = 0.45f;
    float vegetation = 0.35f;
    float buildingDensity = 0.1f;
};

inline std::uint32_t mixBits(std::uint32_t value) {
    value ^= value >> 16;
    value *= 0x7feb352dU;
    value ^= value >> 15;
    value *= 0x846ca68bU;
    return value ^ (value >> 16);
}

inline float stylizedNoise(TileKey tile, int channel) {
    std::uint32_t bits = std::uint32_t(tile.zoom * 73856093) ^ std::uint32_t(tile.x * 19349663) ^
                         std::uint32_t(tile.y * 83492791) ^ std::uint32_t(channel * 2654435761U);
    return float(mixBits(bits)) / float(std::numeric_limits<std::uint32_t>::max());
}

inline StylizedLandSample stylizedLand(TileKey tile, bool water) {
    if (water) return {};
    const float elevation = stylizedNoise(tile, 0);
    const float moisture = stylizedNoise(tile, 1);
    return {
        .grass = 0.45f + 0.45f * moisture,
        .warmth = 0.25f + 0.55f * elevation,
        .vegetation = 0.12f + 0.72f * moisture * (1.0f - 0.45f * elevation),
        .buildingDensity = 0.04f + 0.35f * stylizedNoise(tile, 2),
    };
}

struct AtmosphereSample {
    std::array<float, 3> rayleigh{};
    std::array<float, 3> mie{};
    std::array<float, 3> transmittance{1, 1, 1};
};

// Compact single-scattering approximation for the globe and local sky. It is
// intentionally independent of the detailed hangar renderer so the same
// atmosphere can be used at every LOD.
inline AtmosphereSample atmosphere(Geodetic, SolarPosition sun, double altitude_m,
                                   std::array<double, 3> viewDirection) {
    const double viewLength = std::max(1e-9, std::sqrt(viewDirection[0] * viewDirection[0] +
                                                        viewDirection[1] * viewDirection[1] +
                                                        viewDirection[2] * viewDirection[2]));
    for (double& component : viewDirection) component /= viewLength;
    const double cosine = std::clamp(viewDirection[0] * sun.east + viewDirection[1] * sun.north +
                                     viewDirection[2] * sun.up, -1.0, 1.0);
    const double rayleighPhase = 0.75 * (1.0 + cosine * cosine);
    const double g = 0.76;
    const double miePhase = 1.5 * (1.0 - g * g) * (1.0 + cosine * cosine) /
                            ((2.0 + g * g) * std::pow(1.0 + g * g - 2.0 * g * cosine, 1.5));
    const double density = std::exp(-std::max(0.0, altitude_m) / 8000.0);
    const double rayleighScale = 0.22 * density * rayleighPhase;
    const double mieScale = 0.035 * density * miePhase;
    return {{float(0.50 * rayleighScale), float(0.72 * rayleighScale), float(1.00 * rayleighScale)},
            {float(mieScale), float(0.82 * mieScale), float(0.62 * mieScale)},
            {float(std::exp(-0.15 * density)), float(std::exp(-0.10 * density)),
             float(std::exp(-0.06 * density))}};
}

class PlanetWorld {
public:
    explicit PlanetWorld(Geodetic initial = workshopLocations.front().coordinate) : frame(initial), origin(initial) {
        setLocation(initial);
    }

    const Geodetic& location() const { return origin.frame().origin(); }
    const LocalFrame& localFrame() const { return origin.frame(); }
    const FloatingOrigin& floatingOrigin() const { return origin; }
    std::size_t workshopIndex() const { return locationIndex; }
    const WorkshopLocation& workshop() const { return workshopLocation(locationIndex); }
    RealTimeClock clock; // Shared across changes of workshop and floating origin.
    RealTimeClock::TimePoint now() const { return clock.now(); }
    double unixSeconds() const { return clock.unixSeconds(); }
    SolarPosition solarPosition() const { return sunAt(location(), now()); }
    std::vector<TileKey> streamedTiles(double cameraDistance_m) const {
        return tilePlanner.visibleTiles(location(), cameraDistance_m);
    }

    void setLocation(Geodetic next) {
        if (!next.valid()) throw std::invalid_argument("Invalid planet location");
        frame.setOrigin(next);
        origin.rebaseIfNeeded(frame.originEcef(), 0);
        for (std::size_t i = 0; i < workshopLocations.size(); ++i) {
            if (std::abs(workshopLocations[i].coordinate.latitude_deg - next.latitude_deg) < 1e-9 &&
                std::abs(workshopLocations[i].coordinate.longitude_deg - next.longitude_deg) < 1e-9) {
                locationIndex = i;
                break;
            }
        }
    }

    void teleportTo(std::size_t index) {
        locationIndex = index % workshopLocations.size();
        frame.setOrigin(workshop().coordinate);
        origin.rebaseIfNeeded(frame.originEcef(), 0);
    }

    bool rebaseIfNeeded(Ecef camera, double threshold_m = 2048) {
        return origin.rebaseIfNeeded(camera, threshold_m);
    }

private:
    LocalFrame frame;
    FloatingOrigin origin;
    TileStreamPlanner tilePlanner;
    std::size_t locationIndex = 0;
};

} // namespace world

} // namespace SimulatorSandbox
