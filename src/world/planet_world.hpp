#pragma once

#include "world/global_coordinates.hpp"
#include "world/world_clock.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <condition_variable>
#include <compare>
#include <cstdint>
#include <deque>
#include <functional>
#include <limits>
#include <mutex>
#include <numbers>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace world {

// Real dockyard/canal locations used as deterministic teleport destinations.
// The hangar geometry itself remains local to the selected frame.
struct WorkshopLocation {
    std::string_view id;
    std::string_view name;
    Geodetic coordinate;
};

inline constexpr std::array<WorkshopLocation, 7> workshopLocations{{
    {"budapest-danube", "Budapest / Danube shipyard", {47.4979, 19.0402, 0}},
    {"amsterdam-westerdok", "Amsterdam / Westerdok", {52.3841, 4.8897, 0}},
    {"hamburg-hafen", "Hamburg / Hafen", {53.5465, 9.9665, 0}},
    {"london-royal-docks", "London / Royal Docks", {51.5087, 0.0220, 0}},
    {"venice-arsenale", "Venice / Arsenale", {45.4357, 12.3497, 0}},
    {"new-orleans-industrial-canal", "New Orleans / Industrial Canal", {30.0142, -90.0250, 0}},
    {"singapore-keppel", "Singapore / Keppel Harbour", {1.2656, 103.8320, 0}},
}};

inline constexpr const WorkshopLocation& workshopLocation(std::size_t index) {
    return workshopLocations[index % workshopLocations.size()];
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

struct TerrainTile {
    TileKey key{};
    int samplesPerSide = 0;
    std::vector<float> elevation_m;

    bool valid() const {
        return samplesPerSide > 1
            && elevation_m.size() == std::size_t(samplesPerSide) * std::size_t(samplesPerSide);
    }
    float at(int x, int y) const {
        if (!valid()) return 0;
        x = std::clamp(x, 0, samplesPerSide - 1);
        y = std::clamp(y, 0, samplesPerSide - 1);
        return elevation_m[std::size_t(y * samplesPerSide + x)];
    }
};

inline float terrariumElevation(unsigned red, unsigned green, unsigned blue) {
    return float(red * 256U + green + blue / 256.0 - 32768.0);
}

struct StreamPolicy {
    double localRadius_m = 5000;
    double regionalRadius_m = 120000;
    int localZoom = 15;
    int regionalZoom = 8;
    std::size_t maxVisibleTiles = 96;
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
        if (cameraDistance_m > policy.regionalRadius_m) {
            std::vector<TileKey> globe;
            globe.reserve(std::min(policy.maxVisibleTiles, std::size_t(side * side)));
            for (int y = 0; y < side && globe.size() < policy.maxVisibleTiles; ++y) {
                for (int x = 0; x < side && globe.size() < policy.maxVisibleTiles; ++x) {
                    globe.push_back({zoom, x, y});
                }
            }
            return globe;
        }
        const int radius = cameraDistance_m <= policy.localRadius_m ? 2 :
                           cameraDistance_m <= policy.regionalRadius_m ? 1 : 0;
        std::vector<TileKey> result;
        result.reserve(std::min(policy.maxVisibleTiles, std::size_t((2 * radius + 1) * (2 * radius + 1))));
        for (int dy = -radius; dy <= radius; ++dy) {
            for (int dx = -radius; dx <= radius; ++dx) {
                const int wrapped = ((middle.x + dx) % side + side) % side;
                result.push_back({zoom, wrapped, std::clamp(middle.y + dy, 0, side - 1)});
                if (result.size() == policy.maxVisibleTiles) return result;
            }
        }
        return result;
    }

    const StreamPolicy& settings() const { return policy; }

private:
    StreamPolicy policy;
};

// Network-backed tile cache. Requests are queued by the render/application
// thread, while all HTTP work happens on this worker. The cache is bounded so
// zooming to the planet view cannot retain a planet-sized image set.
class TileStreamService {
public:
    using Fetcher = std::function<bool(TileKey, std::string&)>;

    explicit TileStreamService(Fetcher fetcher = {}, std::size_t maxCached = 128)
        : fetcher(std::move(fetcher)), maxCached(std::max<std::size_t>(1, maxCached)), worker([this] { run(); }) {}
    ~TileStreamService() { stop(); }
    TileStreamService(const TileStreamService&) = delete;
    TileStreamService& operator=(const TileStreamService&) = delete;

    void request(const std::vector<TileKey>& tiles) {
        {
            const std::scoped_lock lock(mutex);
            for (const auto tile : tiles) {
                if (cache.contains(tile) || queued.contains(tile)) continue;
                queued.insert(tile);
                requests.push_back(tile);
            }
        }
        changed.notify_one();
    }

    std::optional<std::string> get(TileKey tile) const {
        const std::scoped_lock lock(mutex);
        const auto found = cache.find(tile);
        return found == cache.end() ? std::nullopt : std::optional<std::string>(found->second);
    }

    std::optional<std::string> takeReady(TileKey tile) {
        const std::scoped_lock lock(mutex);
        const auto found = cache.find(tile);
        if (found == cache.end() || delivered.contains(tile)) return std::nullopt;
        delivered.insert(tile);
        return found->second;
    }

    void resetDelivery() {
        const std::scoped_lock lock(mutex);
        delivered.clear();
    }

    std::size_t size() const {
        const std::scoped_lock lock(mutex);
        return cache.size();
    }

private:
    void stop() {
        {
            const std::scoped_lock lock(mutex);
            stopRequested = true;
        }
        changed.notify_all();
        if (worker.joinable()) worker.join();
    }

    void run() {
        for (;;) {
            TileKey tile;
            {
                std::unique_lock lock(mutex);
                changed.wait(lock, [this] { return stopRequested || !requests.empty(); });
                if (stopRequested) return;
                tile = requests.front();
                requests.pop_front();
                queued.erase(tile);
            }
            std::string payload;
            bool received = false;
            try {
                received = fetcher && fetcher(tile, payload);
            } catch (...) {
                received = false;
            }
            if (!received) continue;
            const std::scoped_lock lock(mutex);
            cache[tile] = std::move(payload);
            while (cache.size() > maxCached) {
                const auto evicted = cache.begin()->first;
                delivered.erase(evicted);
                cache.erase(cache.begin());
            }
        }
    }

    mutable std::mutex mutex;
    std::condition_variable changed;
    std::thread worker;
    Fetcher fetcher;
    std::size_t maxCached;
    bool stopRequested = false;
    std::deque<TileKey> requests;
    std::unordered_set<TileKey, TileKeyHash> queued;
    std::unordered_set<TileKey, TileKeyHash> delivered;
    std::unordered_map<TileKey, std::string, TileKeyHash> cache;
};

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
    RealTimeClock clock;
    LocalFrame frame;
    FloatingOrigin origin;
    TileStreamPlanner tilePlanner;
    std::size_t locationIndex = 0;
};

} // namespace world
