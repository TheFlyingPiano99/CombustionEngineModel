#pragma once
#include "world/bathymetry.hpp"
#include "common/geometry.hpp"
#include <future>
#include <optional>

namespace SimulatorSandbox {

namespace world {
class TerrainCache;
// Marine forecasts give a vector. Inland forecasts give volume per second,
// NOT velocity; convert at the actual cross section, not in the downloader.
struct FlowReading {
    Vector2 marine_m_s{};
    float discharge_m3_s{};
};

class CurrentService {
public:
    using Fetcher=std::function<bool(const std::string&,std::string&)>;
    // The application owns the disk cache and drains it after the scene's
    // last outstanding forecast request has joined.
    explicit CurrentService(Fetcher download,TerrainCache* storage=nullptr)
        : fetch(std::move(download)),disk(storage) {}
    // Nonblocking. Called only when a wet vehicle patch needs a refresh.
    std::optional<FlowReading> sample(Geodetic site,bool marine);
    static std::optional<FlowReading> decode(std::string_view json,Geodetic site,bool marine);
private:
    using Clock=std::chrono::steady_clock;
    struct Entry {
        Geodetic site;
        bool marine;
        std::optional<FlowReading> reading;
        Clock::time_point retry;
    };
    Fetcher fetch;
    TerrainCache* disk;
    std::future<Entry> pending;
    std::deque<Entry> cache;
    Clock::time_point nextRequest{};
};

// Position in WGS84. Elevation callback and return velocity use the local
// east/north frame, in metres relative to the query and m/s respectively.
using FlowElevation=std::function<float(float,float)>;
Vector2 waterCurrent(const MapWindow& maps,const DepthWindow& depths,Geodetic site,
                     const FlowElevation& height,Vector2 wind,CurrentService* service=nullptr);
} // namespace world

} // namespace SimulatorSandbox
