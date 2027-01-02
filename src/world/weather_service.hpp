#pragma once

#include <algorithm>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <charconv>
#include <locale>
#include <filesystem>
#include <fstream>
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

namespace SimulatorSandbox {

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
        // Keep measured values for the map; the engine rejects air below -70 C.
        return {std::clamp(pressure_kPa, 26.0f, 108.0f), std::clamp(temperature_C, -70.0f, 65.0f)};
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
    const float humidity=value("relative_humidity_2m",-1);
    const float pressure=value("surface_pressure",0);
    const float speed=value("wind_speed_10m",-1);
    const float direction=value("wind_direction_10m",-1);
    if(!std::isfinite(result.temperature_C) || result.temperature_C < -95 || result.temperature_C > 65 ||
       humidity<0 || humidity>100 || pressure<200 || pressure>1100 ||
       speed<0 || speed>150 || direction<0 || direction>360) return {};
    result.relativeHumidity=humidity/100;
    result.pressure_kPa=pressure/10; // hPa to kPa
    result.windSpeed_m_s=speed;
    result.windDirection_deg=direction==360 ? 0 : direction;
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
    if(interval<1 || interval>86400) return {};
    const float perHour=3600.f/interval;
    result.precipitation_mm_h = std::max(0.f,value("precipitation",0))*perHour;
    result.snowfall_mm_h = std::max(0.f,value("snowfall",0))*perHour;
    const auto code=value("weather_code",0);
    if(code<0 || code>99 || std::abs(result.dewPoint_C)>120 ||
       result.precipitation_mm_h>2000 || result.snowfall_mm_h>2000) return {};
    result.weatherCode=int(code);
    result.valid=true;
    return result;
}

inline WeatherSample fairWeather() {
    WeatherSample sample; // 15 C, 50% RH, standard pressure, dry ground
    sample.windEast_m_s=sample.windSpeed_m_s=2;
    sample.windDirection_deg=270;
    sample.cloudCover=sample.lowCover=.20f;
    sample.valid=true;
    return sample;
}

class WeatherService {
public:
    using Fetcher = std::function<bool(const std::string&, std::string&)>;

    WeatherService() = default;
    ~WeatherService() { stop(); }
    WeatherService(const WeatherService&) = delete;
    WeatherService& operator=(const WeatherService&) = delete;

    void start(Geodetic location, Fetcher fetcher, std::chrono::seconds interval = std::chrono::minutes(10),
               std::filesystem::path cacheDirectory = {}) {
        stop();
        if (!location.valid()) return;
        {
            const std::scoped_lock lock(mutex);
            this->location = location;
            this->fetcher = std::move(fetcher);
            this->interval = std::max(interval, std::chrono::seconds(30));
            root=std::move(cacheDirectory);
            resetLocked();
            stopRequested = false;
        }
        try {
            worker = std::thread([this] { run(); });
        } catch(const std::system_error&) {
            const std::scoped_lock lock(mutex);
            stopRequested=true;
            source=Source::defaults;
        }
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
            resetLocked();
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
        if(source==Source::defaults) return stopRequested ? "DEFAULT WEATHER" : "DEFAULT WEATHER / RETRYING";
        if(source==Source::cached) return "CACHED WEATHER / RETRYING";
        if(source==Source::last) return "LAST WEATHER / RETRYING";
        if(source==Source::live) return fetching ? "LIVE WEATHER / SYNCING" : "LIVE WEATHER";
        return "FETCHING WEATHER";
    }

private:
    enum class Source { pending, live, last, cached, defaults };
    Source source=Source::pending;
    std::filesystem::path root;

    void resetLocked() {
        locationChanged=true;
        nextMove={};
        travelUpdate=false;
        previous=target=fairWeather();
        source=Source::pending;
    }

    // Direct-mapped slots bound disk usage. The position in the header is
    // authoritative even if another city hashes to the same slot.
    static constexpr size_t maxBytes=64*1024;
    std::filesystem::path snapshot(Geodetic site) const {
        const auto x=unsigned(std::floor((site.longitude_deg+180)*25));
        const auto y=unsigned(std::floor((site.latitude_deg+90)*25));
        return root/("weather-"+std::to_string((x*31+y*73)%128)+".snapshot");
    }
    WeatherSample restore(Geodetic site) const try {
        if(root.empty()) return {};
        std::ifstream in(snapshot(site),std::ios::binary);
        in.imbue(std::locale::classic());
        Geodetic origin{};
        double time=0;
        size_t length=0;
        if(!(in>>origin.latitude_deg>>origin.longitude_deg>>time>>length) || in.get()!='\n' ||
           !origin.valid() || !(time>0 && time<=weatherUnixNow()+300) || !length || length>maxBytes) return {};
        site.height_m=0;
        const auto d=LocalFrame::toEcef(site)-LocalFrame::toEcef(origin);
        if(std::hypot(d.x,d.y,d.z)>5000) return {};
        std::string body(length,'\0');
        if(!in.read(body.data(),length) || in.peek()!=std::char_traits<char>::eof()) return {};
        return parseOpenMeteo(body,time);
    } catch(...) { return {}; }

    void persist(Geodetic site,double time,const std::string& body) const try {
        if(root.empty() || body.size()>maxBytes) return;
        std::filesystem::create_directories(root);
        const auto path=snapshot(site);
        auto tmp=path;
        tmp+=".tmp";
        std::ofstream out(tmp,std::ios::binary|std::ios::trunc);
        out.imbue(std::locale::classic());
        out<<std::setprecision(17)<<site.latitude_deg<<' '<<site.longitude_deg<<' '<<time<<' '<<body.size()<<'\n'<<body;
        out.close();
        if(out) std::filesystem::rename(tmp,path);
    } catch(...) { /* Optional cache: never discard a live reading on write failure. */ }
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
        std::unique_lock lock(mutex);
        while(!stopRequested) {
            const auto site=location;
            locationChanged=false;
            fetching=true;
            lock.unlock();
            // The fetcher and root are immutable until stop() joins this worker.
            std::string body;
            WeatherSample next;
            try {
                if(fetcher && fetcher(weatherUrl(site),body)) next=parseOpenMeteo(body);
            } catch(...) { next={}; }
            const bool live=next.valid;
            if(live) persist(site,next.observedUnixSeconds,body);
            else next=restore(site);

            lock.lock();
            fetching=false;
            if(stopRequested || locationChanged) continue;
            const auto now=std::chrono::steady_clock::now();
            if(!live && !travelUpdate && (source==Source::live || source==Source::last)) {
                source=Source::last; // the in-memory reading may be newer than disk
            } else {
                const auto kind=live ? Source::live : next.valid ? Source::cached : Source::defaults;
                if(!next.valid) next=fairWeather();
                previous=source==Source::pending ? next : interpolateLocked(now);
                target=next;
                transitionDuration=std::chrono::seconds(travelUpdate ? 8 : 60);
                transitionStart=now;
                source=kind;
            }
            travelUpdate=false;
            changed.wait_for(lock,live ? interval : std::chrono::seconds(30),
                             [this] { return stopRequested || locationChanged; });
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
    std::chrono::steady_clock::time_point transitionStart = std::chrono::steady_clock::now();
    std::chrono::seconds transitionDuration{60};
};

} // namespace world

} // namespace SimulatorSandbox
