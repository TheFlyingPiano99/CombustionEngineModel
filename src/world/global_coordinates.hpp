#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <numbers>
#include <stdexcept>

namespace SimulatorSandbox {

namespace world {

// WGS-84 geographic position. Angles are degrees at the public boundary;
// metres are used for height and all Earth-centred calculations.
struct Geodetic {
    double latitude_deg = 47.4979;   // Budapest, default workshop location
    double longitude_deg = 19.0402;
    double height_m = 0;

    bool valid() const {
        return std::isfinite(latitude_deg) && std::isfinite(longitude_deg) && std::isfinite(height_m)
            && latitude_deg >= -90 && latitude_deg <= 90 && longitude_deg >= -180 && longitude_deg <= 180;
    }
};

struct Ecef {
    double x = 0, y = 0, z = 0;
    Ecef& operator+=(const Ecef& other) {
        x += other.x; y += other.y; z += other.z;
        return *this;
    }
};
inline Ecef operator-(Ecef a, Ecef b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }

struct LocalPosition {
    float east_m = 0, north_m = 0, up_m = 0;
};

// A tangent frame is deliberately double precision at its origin, then
// converts to float only for the existing local renderer. Moving the origin
// keeps kilometre-scale and planet-scale travel free of float drift.
class LocalFrame {
public:
    explicit LocalFrame(Geodetic origin = {}) { setOrigin(origin); }

    void setOrigin(Geodetic origin) {
        if (!origin.valid()) throw std::invalid_argument("Invalid WGS-84 origin");
        origin_ = origin;
        originEcef_ = toEcef(origin);
        const double lat = origin.latitude_deg * radians;
        const double lon = origin.longitude_deg * radians;
        east_ = {-std::sin(lon), std::cos(lon), 0};
        north_ = {-std::sin(lat) * std::cos(lon), -std::sin(lat) * std::sin(lon), std::cos(lat)};
        up_ = {std::cos(lat) * std::cos(lon), std::cos(lat) * std::sin(lon), std::sin(lat)};
    }

    const Geodetic& origin() const { return origin_; }
    Ecef originEcef() const { return originEcef_; }

    LocalPosition toLocal(Ecef point) const {
        const Ecef delta = point - originEcef_;
        return {float(dot(delta, east_)), float(dot(delta, north_)), float(dot(delta, up_))};
    }
    LocalPosition toLocal(Geodetic point) const { return toLocal(toEcef(point)); }
    Ecef toEcef(LocalPosition point) const {
        return {originEcef_.x + point.east_m * east_.x + point.north_m * north_.x + point.up_m * up_.x,
                originEcef_.y + point.east_m * east_.y + point.north_m * north_.y + point.up_m * up_.y,
                originEcef_.z + point.east_m * east_.z + point.north_m * north_.z + point.up_m * up_.z};
    }

    static Ecef toEcef(Geodetic point) {
        if (!point.valid()) throw std::invalid_argument("Invalid WGS-84 coordinate");
        const double lat = point.latitude_deg * radians;
        const double lon = point.longitude_deg * radians;
        const double sinLat = std::sin(lat), cosLat = std::cos(lat);
        const double radius = semiMajor / std::sqrt(1 - eccentricitySquared * sinLat * sinLat);
        return {(radius + point.height_m) * cosLat * std::cos(lon),
                (radius + point.height_m) * cosLat * std::sin(lon),
                (radius * (1 - eccentricitySquared) + point.height_m) * sinLat};
    }

private:
    struct Axis { double x, y, z; };
    static double dot(Ecef a, Axis b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
    static constexpr double radians = std::numbers::pi_v<double> / 180;
    static constexpr double semiMajor = 6378137.0;
    static constexpr double inverseFlattening = 298.257223563;
    static constexpr double eccentricitySquared = (2 - 1 / inverseFlattening) / inverseFlattening;

    Geodetic origin_{};
    Ecef originEcef_{};
    Axis east_{}, north_{}, up_{};
};

// Rebase before local coordinates get large enough to lose centimetres in a
// float. The returned flag tells a streaming world to recenter its tile set.
class FloatingOrigin {
public:
    explicit FloatingOrigin(Geodetic origin = {}) : frame_(origin) {}
    const LocalFrame& frame() const { return frame_; }
    bool rebaseIfNeeded(Ecef camera, double threshold_m = 2048) {
        const auto local = frame_.toLocal(camera);
        if (std::hypot(local.east_m, local.north_m, local.up_m) < threshold_m) return false;
        frame_.setOrigin(fromEcef(camera));
        return true;
    }
    static Geodetic fromEcef(Ecef point) {
        // Bowring's closed-form initial estimate with two Newton updates is
        // stable from the equator through the poles for a planet-scale view.
        const double p = std::hypot(point.x, point.y);
        double latitude = std::atan2(point.z, p * (1 - eccentricitySquared));
        for (int i = 0; i < 2; ++i) {
            const double s = std::sin(latitude);
            const double n = semiMajor / std::sqrt(1 - eccentricitySquared * s * s);
            latitude = std::atan2(point.z + eccentricitySquared * n * s, p);
        }
        const double s = std::sin(latitude);
        const double n = semiMajor / std::sqrt(1 - eccentricitySquared * s * s);
        const double height = std::abs(std::cos(latitude)) > 1e-8
            ? p / std::cos(latitude) - n : point.z / s - n * (1 - eccentricitySquared);
        return {latitude * 180 / std::numbers::pi_v<double>,
                std::atan2(point.y, point.x) * 180 / std::numbers::pi_v<double>, height};
    }

private:
    static constexpr double inverseFlattening = 298.257223563;
    static constexpr double eccentricitySquared = (2 - 1 / inverseFlattening) / inverseFlattening;
    static constexpr double semiMajor = 6378137.0;
    LocalFrame frame_;
};

} // namespace world

} // namespace SimulatorSandbox
