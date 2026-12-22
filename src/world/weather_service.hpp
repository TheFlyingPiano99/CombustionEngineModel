#pragma once

#include <algorithm>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdlib>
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
    float precipitation_mm_h = 0;
    float snowfall_mm_h = 0;
    int weatherCode = 0;
    bool valid = false;

    Atmosphere atmosphere() const {
        return {std::clamp(pressure_kPa, 26.0f, 108.0f), std::clamp(temperature_C, -80.0f, 65.0f)};
    }
};

inline double weatherUnixNow() {
    return std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
}

inline std::string weatherUrl(Geodetic location) {
    std::ostringstream url;
    url << std::fixed << std::setprecision(6)
        << "https://api.open-meteo.com/v1/forecast?latitude=" << location.latitude_deg
        << "&longitude=" << location.longitude_deg
        << "&current=temperature_2m,relative_humidity_2m,surface_pressure,wind_speed_10m,"
           "wind_direction_10m,cloud_cover,precipitation,snowfall,weather_code"
        << "&wind_speed_unit=ms&timezone=UTC";
    return url.str();
}

inline WeatherSample parseOpenMeteo(std::string_view response, double observedUnixSeconds = weatherUnixNow()) {
    // The endpoint's current object is deliberately flat. Keeping this tiny
    // numeric reader local avoids making the renderer depend on a JSON library
    // just for one weather response.
    const std::string text(response);
    const auto value = [&text](const char* name, float fallback) {
        const std::string needle = std::string("\"") + name + "\"";
        const auto key = text.find(needle);
        if (key == std::string::npos) return fallback;
        const auto colon = text.find(':', key + needle.size());
        if (colon == std::string::npos) return fallback;
        const char* begin = text.c_str() + colon + 1;
        char* end = nullptr;
        const float parsed = std::strtof(begin, &end);
        return end == begin || !std::isfinite(parsed) ? fallback : parsed;
    };
    WeatherSample result;
    result.observedUnixSeconds = observedUnixSeconds;
    result.temperature_C = value("temperature_2m", result.temperature_C);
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
    result.precipitation_mm_h = std::max(0.0f, value("precipitation", result.precipitation_mm_h));
    result.snowfall_mm_h = std::max(0.0f, value("snowfall", result.snowfall_mm_h));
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
            previous = {};
            target = {};
        }
        changed.notify_all();
    }

    WeatherSample sample() const {
        const std::scoped_lock lock(mutex);
        return interpolateLocked(std::chrono::steady_clock::now());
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
                    transitionStart = now;
                }
            }

            std::unique_lock lock(mutex);
            changed.wait_for(lock, nextInterval, [this] { return stopRequested || locationChanged; });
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
    std::chrono::steady_clock::time_point transitionStart = std::chrono::steady_clock::now();
    std::chrono::seconds transitionDuration{60};
};

} // namespace world
