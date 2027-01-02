#pragma once

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <numbers>
#include <optional>
#include <stdexcept>
#include "world/global_coordinates.hpp"

namespace SimulatorSandbox {

namespace world {

// Until the weather service supplies a civil offset, use local solar
// time. The clock editor and the window lights must agree on midnight.
inline int localOffsetSeconds(double longitude, std::optional<int> utcOffset) {
    return utcOffset.value_or(int(std::lround(longitude*240.)));
}

struct LocalDateTime {
    std::chrono::year_month_day date{std::chrono::year{1970}/1/1};
    int minuteOfDay = 0;
};

struct LocalTime : LocalDateTime {
    int offsetSeconds = 0;
    bool manual = false;
    bool approximate = false;
};

class RealTimeClock {
public:
    using TimePoint = std::chrono::system_clock::time_point;
    TimePoint now(TimePoint wall = std::chrono::system_clock::now()) const {
        return frozen.value_or(wall + shift.value_or(TimePoint::duration::zero()));
    }
    // A replay's sky, time-dependent materials and lighting share one instant.
    void freeze(TimePoint instant) {
        frozen=instant;
        ++revision;
    }
    bool isFrozen() const {
        return frozen.has_value();
    }
    double unixSeconds() const {
        return std::chrono::duration<double>(now().time_since_epoch()).count();
    }
    LocalTime localTime(double longitude, std::optional<int> utcOffset,
                        TimePoint wall = std::chrono::system_clock::now()) const {
        using namespace std::chrono;
        const int offset = localOffsetSeconds(longitude,utcOffset);
        const auto local = now(wall) + seconds{offset};
        const auto day = floor<days>(local);
        return {{year_month_day{day},int(duration_cast<minutes>(local-day).count())},
                offset,shift.has_value(),!utcOffset};
    }

    // A time-only edit retains the current simulated local calendar day.
    void setLocalTime(int minuteOfDay, int offsetSeconds,
                      TimePoint wall = std::chrono::system_clock::now()) {
        const auto date = localTime(0,offsetSeconds,wall).date;
        setLocalTime(LocalDateTime{date,minuteOfDay},offsetSeconds,wall);
    }

    // Apply date and time together. The resulting UTC timeline keeps
    // running even when the observer travels to another time zone.
    void setLocalTime(std::optional<LocalDateTime> value, int offsetSeconds,
                      TimePoint wall = std::chrono::system_clock::now()) {
        using namespace std::chrono;
        frozen.reset();
        if (value) {
            if (!value->date.ok())
                throw std::invalid_argument("Invalid local calendar date");
            if (value->minuteOfDay < 0 || value->minuteOfDay >= 24*60)
                throw std::invalid_argument("Local time outside 00:00-23:59");
            shift = sys_days{value->date} + minutes{value->minuteOfDay} - seconds{offsetSeconds} - wall;
        } else {
            if (!shift) return;
            shift.reset();
        }
        ++revision;
    }
    std::uint64_t generation() const { return revision; }
private:
    std::optional<TimePoint> frozen;
    std::optional<TimePoint::duration> shift;
    std::uint64_t revision = 0;
};

struct SolarPosition {
    // Unit vector in the local ENU frame. up > 0 means the sun is above the
    // horizon at the supplied coordinate.
    double east = 0, north = 0, up = 0;
    double elevation_deg = -90;
    double azimuth_deg = 0;
};

struct RoomLighting {
    float hour, darkness, evening, day;
};

inline RoomLighting roomLighting(RealTimeClock::TimePoint time, double longitude,
                                 std::optional<int> utcOffset, double sunUp, float clouds) {
    // Approximate solar time only until the local civil offset arrives.
    const double seconds=std::chrono::duration<double>(time.time_since_epoch()).count()
                        +localOffsetSeconds(longitude,utcOffset);
    const double day=std::floor(seconds/86400.);
    const float hour=float((seconds-day*86400.)/3600.);
    const bool morning=hour>=5 && hour<10;
    const bool evening=hour>=16 && hour<23;
    // A solid grey sky can trigger lamps earlier, but not in full sunlight.
    float grey=std::clamp((clouds-.68f)/.30f,0.f,1.f);
    float dim=std::clamp((.10f+.36f*grey-float(sunUp))/.15f,0.f,1.f);
    return {hour,(morning || evening) ? dim*dim*(3-2*dim) : 0.f,evening ? 1.f : 0.f,float(day)};
}

inline SolarPosition sunAt(Geodetic location, RealTimeClock::TimePoint time) {
    const double seconds = std::chrono::duration<double>(time.time_since_epoch()).count();
    const double julian = seconds / 86400.0 + 2440587.5;
    const double days = julian - 2451545.0;
    const double rad = std::numbers::pi_v<double> / 180;
    const double meanLongitude = std::fmod(280.460 + 0.9856474 * days, 360.0);
    const double meanAnomaly = (357.528 + 0.9856003 * days) * rad;
    const double ecliptic = (meanLongitude + 1.915 * std::sin(meanAnomaly)
                             + 0.020 * std::sin(2 * meanAnomaly)) * rad;
    const double obliquity = (23.439 - 0.0000004 * days) * rad;
    const double declination = std::asin(std::sin(obliquity) * std::sin(ecliptic));
    const double rightAscension = std::atan2(std::cos(obliquity) * std::sin(ecliptic), std::cos(ecliptic));
    const double gmst = std::fmod(280.46061837 + 360.98564736629 * days, 360.0) * rad;
    const double hourAngle = gmst + location.longitude_deg * rad - rightAscension;
    const double latitude = location.latitude_deg * rad;
    const double east = -std::cos(declination) * std::sin(hourAngle);
    const double north = std::sin(declination) * std::cos(latitude)
                       - std::cos(declination) * std::sin(latitude) * std::cos(hourAngle);
    const double up = std::sin(declination) * std::sin(latitude)
                    + std::cos(declination) * std::cos(latitude) * std::cos(hourAngle);
    const double elevation = std::asin(std::clamp(up, -1.0, 1.0));
    return {east, north, up, elevation / rad, std::atan2(east, north) / rad};
}

} // namespace world

} // namespace SimulatorSandbox
