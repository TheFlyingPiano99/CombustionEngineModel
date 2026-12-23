#pragma once

#include <algorithm>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <charconv>
#include <locale>
#include <optional>
#include <functional>
#include <iomanip>
#include <mutex>
#include <numbers>
#include <sstream>
#include <string>
#include <string_view>
#include <thread>
#include <utility>

#include "common/atmosphere.hpp"
#include "world/global_coordinates.hpp"

namespace world {

struct WeatherSample {
    double observedUnixSeconds = 0;
    float temperature_C = 15;
    float relativeHumidity = 0.5f;
    float pressure_kPa = 101.325f;
    float windEast_m_s = 0;
    float windNorth_m_s = 0;
    float windSpeed_m_s = 0;
    float windDirection_deg = 0;
    float cloudCover = 0;
    float lowCover = 0, midCover = 0, highCover = 0;
    float dewPoint_C = 5;
    float precipitation_mm_h = 0;
    float snowfall_mm_h = 0;
    int weatherCode = 0;
    bool valid = false;
    std::optional<int> utcOffsetSeconds;

    Atmosphere atmosphere() const {
        return {std::clamp(pressure_kPa, 26.0f, 108.0f), std::clamp(temperature_C, -80.0f, 65.0f)};
    }
};

inline double weatherUnixNow() {
    return std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
}

inline std::string weatherUrl(Geodetic location) {
    std::ostringstream url;
    url.imbue(std::locale::classic());
    url << std::fixed << std::setprecision(6)
        << "https://api.open-meteo.com/v1/forecast?latitude=" << location.latitude_deg
        << "&longitude=" << location.longitude_deg
        << "&current=temperature_2m,relative_humidity_2m,surface_pressure,wind_speed_10m,"
           "wind_direction_10m,cloud_cover,cloud_cover_low,cloud_cover_mid,cloud_cover_high,"
           "dew_point_2m,precipitation,snowfall,weather_code"
        << "&wind_speed_unit=ms&timezone=auto";
    return url.str();
}

inline WeatherSample parseOpenMeteo(std::string_view response, double observedUnixSeconds = weatherUnixNow()) {
    // The endpoint's current object is deliberately flat. Keeping this tiny
    // numeric reader local avoids making the renderer depend on a JSON library
    // just for one weather response.
    // current_units precedes current and contains the same keys with string values.
    const auto current = response.find("\"current\"");
    if (current == response.npos) return {};
    const auto colon = response.find(':', current + 9);
    if (colon == response.npos) return {};
    const auto start = response.find_first_not_of(" \r\n\t", colon + 1);
    if (start == response.npos || response[start] != '{') return {};
    const auto finish = response.find('}', start);
    if (finish == response.npos) return {};
    const auto text = response.substr(start, finish - start);
    const auto value = [&text](const char* name, float fallback) {
        const std::string needle = std::string("\"") + name + "\"";
        const auto key = text.find(needle);
        if (key == std::string::npos) return fallback;
        const auto colon = text.find(':', key + needle.size());
        if (colon == std::string::npos) return fallback;
        const auto first = text.find_first_not_of(" \t\r\n", colon + 1);
        if (first == text.npos) return fallback;
        float parsed = 0;
        const auto [end, error] = std::from_chars(text.data() + first, text.data() + text.size(), parsed);
        const auto next = text.find_first_not_of(" \t\r\n", end - text.data());
        return error != std::errc{} || !std::isfinite(parsed) || (next != text.npos && text[next] != ',')
            ? fallback : parsed;
    };
    WeatherSample result;
    // The local civil offset follows the weather location (including DST).
    if (auto key=response.find("\"utc_offset_seconds\""); key!=response.npos) {
        const auto sep=response.find(':',key);
        const auto i=sep==response.npos ? response.npos : response.find_first_not_of(" \t\r\n",sep+1);
        if(i!=response.npos) {
            int offset=0;
            auto parsed=std::from_chars(response.data()+i,response.data()+response.size(),offset);
            if(parsed.ec==std::errc{} && offset>=-12*3600 && offset<=14*3600)
                result.utcOffsetSeconds=offset;
        }
    }
    result.observedUnixSeconds = observedUnixSeconds;
    result.temperature_C = value("temperature_2m", NAN);
    if (!std::isfinite(result.temperature_C) || !(value("surface_pressure", 0) > 0)
        || !(value("wind_speed_10m", -1) >= 0) || !(value("wind_direction_10m", -1) >= 0)
        || !(value("relative_humidity_2m", -1) >= 0)) return {};
    result.relativeHumidity = std::clamp(value("relative_humidity_2m", result.relativeHumidity * 100.0f) / 100.0f,
                                         0.0f, 1.0f);
    // Open-Meteo reports surface pressure in hPa; the engine atmosphere uses kPa.
    result.pressure_kPa = value("surface_pressure", result.pressure_kPa * 10.0f) / 10.0f;
    result.windSpeed_m_s = std::max(0.0f, value("wind_speed_10m", result.windSpeed_m_s));
    result.windDirection_deg = std::fmod(value("wind_direction_10m", result.windDirection_deg) + 360.0f, 360.0f);
    const float fromRadians = result.windDirection_deg * float(std::numbers::pi / 180.0);
    // Meteorological direction is where the wind comes from. The simulation
    // stores the direction in which air moves in the local ENU frame.
    result.windEast_m_s = -result.windSpeed_m_s * std::sin(fromRadians);
    result.windNorth_m_s = -result.windSpeed_m_s * std::cos(fromRadians);
    result.cloudCover = std::clamp(value("cloud_cover", result.cloudCover * 100.0f) / 100.0f, 0.0f, 1.0f);
    result.dewPoint_C = value("dew_point_2m", result.temperature_C - 8);
    if (result.cloudCover > 0) {
        result.lowCover = std::clamp(value("cloud_cover_low", result.cloudCover*100)/100, 0.f, 1.f);
        result.midCover = std::clamp(value("cloud_cover_mid", 0)/100, 0.f, 1.f);
        result.highCover = std::clamp(value("cloud_cover_high", 0)/100, 0.f, 1.f);
    }
    // Current accumulations cover the preceding interval (usually 900 s).
    // Normalize before spatial or temporal interpolation. Older responses
    // with no interval retain the previous hourly interpretation.
    const float interval=value("interval",3600.f);
    const float perHour=interval>0 ? 3600.f/interval : 1.f;
    result.precipitation_mm_h = std::max(0.f,value("precipitation",0))*perHour;
    result.snowfall_mm_h = std::max(0.f,value("snowfall",0))*perHour;
    result.weatherCode = int(value("weather_code", float(result.weatherCode)));
    result.valid = std::isfinite(result.temperature_C) && std::isfinite(result.pressure_kPa)
        && std::isfinite(result.windEast_m_s) && std::isfinite(result.windNorth_m_s);
    return result;
}

class WeatherService {
public:
    using Fetcher = std::function<bool(const std::string&, std::string&)>;

    WeatherService() = default;
    ~WeatherService() { stop(); }
    WeatherService(const WeatherService&) = delete;
    WeatherService& operator=(const WeatherService&) = delete;

    void start(Geodetic location, Fetcher fetcher, std::chrono::seconds interval = std::chrono::minutes(10)) {
        stop();
        if (!location.valid() || !fetcher) return;
        {
            const std::scoped_lock lock(mutex);
            this->location = location;
            this->fetcher = std::move(fetcher);
            this->interval = std::max(interval, std::chrono::seconds(30));
            stopRequested = false;
            locationChanged = true;
        }
        worker = std::thread([this] { run(); });
    }

    void stop() {
        {
            const std::scoped_lock lock(mutex);
            stopRequested = true;
            locationChanged = true;
        }
        changed.notify_all();
        if (worker.joinable()) worker.join();
    }

    void setLocation(Geodetic next) {
        if (!next.valid()) return;
        {
            const std::scoped_lock lock(mutex);
            location = next;
            locationChanged = true;
            nextMove = {};
            previous = {};
            target = {};
            failedRequests = 0;
        }
        changed.notify_all();
    }

    // Track horizontal travel, not altitude. Keep just two readings to
    // crossfade ordinary movement; teleports explicitly reset both.
    void follow(Geodetic next) {
        if (!next.valid()) return;
        const std::scoped_lock lock(mutex);
        auto now = std::chrono::steady_clock::now();
        if (fetching || locationChanged || now < nextMove) return;
        next.height_m = 0;
        auto origin=location;
        origin.height_m=0;
        auto delta = LocalFrame::toEcef(next) - LocalFrame::toEcef(origin);
        if (std::hypot(delta.x,delta.y,delta.z)<2000) return;
        location = next;
        locationChanged = true;
        travelUpdate = true;
        nextMove = now + std::chrono::seconds(10);
        changed.notify_one();
    }

    WeatherSample sample() const {
        const std::scoped_lock lock(mutex);
        return interpolateLocked(std::chrono::steady_clock::now());
    }

    std::string status() const {
        const std::scoped_lock lock(mutex);
        if (target.valid && failedRequests) return "LAST WEATHER / RETRYING";
        if (target.valid) return fetching ? "LIVE WEATHER / SYNCING" : "LIVE WEATHER";
        if (fetching) return "FETCHING WEATHER";
        if (failedRequests > 0) return "WEATHER UNAVAILABLE / RETRYING";
        return "WAITING FOR WEATHER";
    }

private:
    static WeatherSample blend(const WeatherSample& a, const WeatherSample& b, float t) {
        const auto mix = [t](float x, float y) { return x + (y - x) * t; };
        WeatherSample result = b;
        result.observedUnixSeconds = a.observedUnixSeconds + (b.observedUnixSeconds - a.observedUnixSeconds) * t;
        result.temperature_C = mix(a.temperature_C, b.temperature_C);
        result.relativeHumidity = mix(a.relativeHumidity, b.relativeHumidity);
        result.pressure_kPa = mix(a.pressure_kPa, b.pressure_kPa);
        result.windEast_m_s = mix(a.windEast_m_s, b.windEast_m_s);
        result.windNorth_m_s = mix(a.windNorth_m_s, b.windNorth_m_s);
        result.windSpeed_m_s = mix(a.windSpeed_m_s, b.windSpeed_m_s);
        result.windDirection_deg = mix(a.windDirection_deg, b.windDirection_deg);
        result.cloudCover = mix(a.cloudCover, b.cloudCover);
        result.lowCover = mix(a.lowCover, b.lowCover);
        result.midCover = mix(a.midCover, b.midCover);
        result.highCover = mix(a.highCover, b.highCover);
        result.dewPoint_C = mix(a.dewPoint_C, b.dewPoint_C);
        result.precipitation_mm_h = mix(a.precipitation_mm_h, b.precipitation_mm_h);
        result.snowfall_mm_h = mix(a.snowfall_mm_h, b.snowfall_mm_h);
        result.weatherCode = t < 0.5f ? a.weatherCode : b.weatherCode;
        result.valid = a.valid || b.valid;
        return result;
    }

    WeatherSample interpolateLocked(std::chrono::steady_clock::time_point now) const {
        if (!target.valid) return {};
        const float amount = transitionDuration.count() > 0
            ? std::clamp(float(std::chrono::duration<double>(now - transitionStart).count())
                        / float(transitionDuration.count()), 0.0f, 1.0f)
            : 1.0f;
        return blend(previous, target, amount);
    }

    void run() {
        for (;;) {
            Geodetic nextLocation;
            Fetcher nextFetcher;
            std::chrono::seconds nextInterval;
            {
                const std::unique_lock lock(mutex);
                if (stopRequested) return;
                nextLocation = location;
                nextFetcher = fetcher;
                nextInterval = interval;
                locationChanged = false;
                fetching = true;
            }

            std::string response;
            WeatherSample next;
            try {
                if (nextFetcher(weatherUrl(nextLocation), response)) {
                    next = parseOpenMeteo(response);
                }
            } catch (...) {
                next.valid = false;
            }
            bool stored = false;
            if (next.valid) {
                const auto now = std::chrono::steady_clock::now();
                const std::scoped_lock lock(mutex);
                const bool locationStillCurrent = std::abs(location.latitude_deg - nextLocation.latitude_deg) < 1e-10
                    && std::abs(location.longitude_deg - nextLocation.longitude_deg) < 1e-10
                    && std::abs(location.height_m - nextLocation.height_m) < 1e-6;
                if (!locationStillCurrent) {
                    // A location change happened while the HTTP request was
                    // in flight. Drop the stale response and fetch the new
                    // coordinate on the next worker iteration.
                    locationChanged = true;
                } else if (!target.valid) {
                    previous = next;
                    target = next;
                    transitionStart = now;
                } else {
                    previous = interpolateLocked(now);
                    target = next;
                    transitionDuration = std::chrono::seconds(travelUpdate ? 8 : 60);
                    transitionStart = now;
                }
                stored = locationStillCurrent;
            }

            std::unique_lock lock(mutex);
            fetching = false;
            if (stored) {
                failedRequests = 0;
                travelUpdate = false;
            } else if (!next.valid) {
                ++failedRequests;
            }
            // A transient network failure should not leave the UI waiting for
            // the normal ten-minute synchronization interval. Keep the last
            // valid sample and retry promptly instead.
            const auto retryInterval = next.valid ? nextInterval : std::min(nextInterval, std::chrono::seconds(30));
            changed.wait_for(lock, retryInterval, [this] { return stopRequested || locationChanged; });
            if (stopRequested) return;
        }
    }

    mutable std::mutex mutex;
    std::condition_variable changed;
    std::thread worker;
    bool stopRequested = true;
    bool locationChanged = false;
    Geodetic location{};
    Fetcher fetcher;
    std::chrono::seconds interval{600};
    WeatherSample previous{};
    WeatherSample target{};
    std::chrono::steady_clock::time_point nextMove{};
    bool fetching = false;
    bool travelUpdate = false;
    std::size_t failedRequests = 0;
    std::chrono::steady_clock::time_point transitionStart = std::chrono::steady_clock::now();
    std::chrono::seconds transitionDuration{60};
};

} // namespace world
