#pragma once

#include "world/global_coordinates.hpp"
#include <geodesic.h>
#include <optional>

namespace SimulatorSandbox {

namespace world::travel {
inline constexpr double pi=std::numbers::pi;
inline constexpr double radians=pi/180.;
inline constexpr double clearance_m=50;
inline constexpr double arrivalPitch=-10*radians;

struct Pose {
    Geodetic eye; // Ground coordinates and height above the scene's sea datum.
    double yaw, pitch; // Radians from east towards north, then up.
    double speed_m_s=0;
};

class Route {
public:
    Route(Geodetic start,Geodetic end) : destination(end) {
        static const auto earth=[] {
            geod_geodesic g;
            geod_init(&g,6378137.,1/298.257223563);
            return g;
        }();
        geod_inverseline(&line,&earth,start.latitude_deg,start.longitude_deg,
                         end.latitude_deg,end.longitude_deg,0);
    }
    double distance() const { return line.s13; }
    Pose at(double fraction) const {
        double heading;
        Geodetic position;
        geod_position(&line,line.s13*fraction,&position.latitude_deg,&position.longitude_deg,&heading);
        if(fraction>=1) position=destination;
        return {position,pi/2-heading*radians,0};
    }
    Geodetic destination;
private:
    geod_geodesicline line{};
};

inline double ease(double t) {
    t=std::clamp(t,0.,1.);
    return t*t*t*(10+t*(6*t-15));
}

class Flight {
public:
    Flight(Pose from,Geodetic to,double ground_m)
        : start(from),route(from.eye,to),departureGround(ground_m) {
        const double d=route.distance();
        if(d<.001) {
            duration=std::abs(from.eye.height_m-ground_m-clearance_m)<.01 ? 0 : 1;
            return;
        }
        yawDelta=std::remainder(route.at(0).yaw-start.yaw,2*pi);
        turn=.6+.6*std::abs(yawDelta)/pi;
        duration=5+10*std::min(1.,std::log1p(d/10000.)/std::log1p(1000.));
        lift=45000*d/(d+500000);
    }
    Pose sample(double elapsed,double arrivalGround) const {
        const double end=arrivalGround+clearance_m;
        if(!turn) {
            auto pose=start;
            const double w=duration ? ease(elapsed/duration) : 1.;
            pose.eye.height_m=std::lerp(start.eye.height_m,end,w);
            if(duration) pose.pitch=std::lerp(start.pitch,arrivalPitch,w);
            return pose;
        }
        // Keep the globe in view even when starting above the atmosphere.
        const auto horizon=[](double altitude) {
            return -std::max(.28,std::acos(6371008.8/(6371008.8+std::max(0.,altitude)))+.12);
        };
        if(elapsed<turn) {
            const double w=ease(elapsed/turn);
            return {start.eye,start.yaw+w*yawDelta,std::lerp(start.pitch,horizon(start.eye.height_m),w)};
        }
        const double t=std::clamp((elapsed-turn)/(duration-turn),0.,1.);
        auto pose=route.at(ease(t));
        pose.speed_m_s=route.distance()*30*t*t*(1-t)*(1-t)/(duration-turn);

        const double begin=start.eye.height_m;
        const double excess=std::max(0.,begin-departureGround-clearance_m);
        const double peak=std::max(begin,end)+std::max(0.,lift-excess);
        pose.eye.height_m=peak<=begin ? std::lerp(begin,end,ease(t)) :
            t<.5 ? std::lerp(begin,peak,ease(2*t)) : std::lerp(peak,end,ease(2*t-1));
        pose.pitch=std::lerp(horizon(pose.eye.height_m),arrivalPitch,ease(2*t-1));
        return pose;
    }
    Pose start;
    Route route;
    double turn=0,duration=0;
private:
    double departureGround,yawDelta=0,lift=0;
};

inline Pose localPose(Geodetic site,double localHeight,double datum,double yaw,double pitch) {
    site.height_m=localHeight+datum;
    return {site,yaw,pitch};
}

// The overview sphere is centred at the origin with north along +Z.
// Looking radially down, screen up points north (positive local Y).
inline Pose globePose(double x,double y,double z) {
    const double r=std::hypot(x,y,z);
    return {{std::atan2(z,std::hypot(x,y))/radians,std::atan2(y,x)/radians,
             (r/50.-1)*6371008.8},pi/2,-1.5706};
}

// Owned by the view. Only a successfully presented endpoint can authorize
// a transfer, and a new trip replaces the entire previous state.
struct Journey {
    Flight flight;
    std::optional<std::size_t> hangar;
    double elapsed=0;
    double ground=0;
    bool presented=false;

    bool arrived() const { return elapsed>=flight.duration; }
    // The destination owns a separate terrain frame from the first turn.
    std::optional<Geodetic> preloadTarget() const {
        if(presented) return {};
        auto site=flight.route.destination;
        site.height_m=ground+clearance_m;
        return site;
    }
    void advance(double dt,bool active) {
        if(active) elapsed=std::min(flight.duration,elapsed+std::max(0.,dt));
    }
    void onPresent() { presented=arrived(); }
    std::optional<std::size_t> takeArrival() {
        if(!presented) return {};
        auto result=hangar;
        hangar.reset();
        return result;
    }
    Pose pose() const { return flight.sample(elapsed,ground); }
    void refine(double surface,double dt) {
        // Use the rendered waterline or ground, never the submerged bed.
        // Smooth changes in source (parent, fine DEM, local rendered surface).
        if(!std::isfinite(surface)) return;
        ground=std::lerp(ground,surface,1-std::exp(-std::max(0.,dt)*10));
        if(std::abs(surface-ground)<.01) ground=surface;
    }
};

// Project an east/north tangent via its Earth-centred direction into the
// current local frame. True north reverses across a pole even on a straight track.
inline double localYaw(double yaw,Geodetic site,Geodetic origin) {
    const double lon=(site.longitude_deg-origin.longitude_deg)*radians;
    const double lat=site.latitude_deg*radians,base=origin.latitude_deg*radians;
    const double e=std::cos(yaw),n=std::sin(yaw);
    const double x=e*std::cos(lon)-n*std::sin(lat)*std::sin(lon);
    const double y=std::sin(base)*(e*std::sin(lon)+n*std::sin(lat)*std::cos(lon))
                  +std::cos(base)*n*std::cos(lat);
    return std::atan2(y,x);
}
} // namespace world::travel

} // namespace SimulatorSandbox
