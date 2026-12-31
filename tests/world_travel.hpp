#pragma once
#include "world/world_travel.hpp"

inline void checkWorldTravel() {
    using namespace world::travel;
    const Route local({0,0},{0,.01}),dateLine({0,179},{0,-179});
    require(std::abs(local.distance()-1113.194908)<.001 &&
            std::abs(local.at(.5).eye.longitude_deg-.005)<1e-10,"Equatorial WGS-84 segment");
    require(std::abs(dateLine.distance()-222638.982)<.01 &&
            std::abs(std::abs(dateLine.at(.5).eye.longitude_deg)-180)<1e-8 &&
            std::abs(dateLine.at(1).yaw)<1e-8,"Fly east across the date line");
    const Route polar({85,0},{85,180}),antipode({0,0},{0,180}),same({25,25},{25,25});
    require(std::abs(polar.at(.5).eye.latitude_deg-90)<1e-8 &&
            std::abs(polar.at(0).yaw-pi/2)<1e-8,"Cross the pole");
    require(std::abs(antipode.distance()-20003931.459)<.01 &&
            antipode.at(.5).eye.valid() && std::isfinite(antipode.at(1).yaw),"Stable antipodal route");
    require(same.distance()==0 && same.at(.5).eye.valid(),"Coincident route remains finite");

    const Pose begin{{0,0,50},2*pi-.1,.4};
    for(auto [d,seconds,lift]:{std::array{1000.,5.14,90.},{100000.,8.47,7500.},
                              {1e6,11.68,30000.},{1e7,15.,42857.}}) {
        const Flight f(begin,{0,d/(6378137*radians)},0);
        const auto halfTurn=f.sample(f.turn/2,0),mid=f.sample((f.duration+f.turn)/2,0);
        require(std::abs(f.duration-seconds)<.01 && std::abs(mid.eye.height_m-50-lift)<1,
                "Surface distance sets time and lift");
        require(halfTurn.eye.longitude_deg==0 && halfTurn.eye.height_m==50 &&
                std::abs(halfTurn.yaw-begin.yaw-.05)<1e-8,"Shortest turn before movement");
        require(f.sample(f.turn,0).speed_m_s==0 && f.sample(f.duration,0).speed_m_s==0 &&
                f.sample(f.duration+1,0).eye.height_m==50,"Rest at both endpoints");
        const auto landing=f.sample(f.duration,0);
        require(std::abs(landing.pitch+10*radians)<1e-10 && landing.pitch>-.325 &&
                std::abs(f.sample(f.duration-.01,0).pitch-landing.pitch)<1e-5,
                "Ease to a horizon-visible landing without a final pitch jump");
        for(int hz:{30,60,144}) {
            double elapsed=0;
            for(int i=0;i<hz*3;++i) elapsed+=1./hz;
            const auto pose=f.sample(elapsed+.25,0),ref=f.sample(3.25,0);
            require(std::abs(pose.eye.longitude_deg-ref.eye.longitude_deg)<1e-9 &&
                    std::abs(pose.eye.height_m-ref.eye.height_m)<1e-6,"Cadence-independent delayed frame");
        }
    }
    const Flight orbit({{10,0,18000000},0,-1.5},{20,50},0);
    require(orbit.sample(0,0).eye.height_m==18000000 &&
            orbit.sample(orbit.duration/2,0).eye.height_m<18000000,"Descend directly from orbit");
    const Flight here(begin,{0,0},0);
    require(here.duration==0 && here.sample(0,0).yaw==begin.yaw,"No turn at current point");
    const Flight vertical({{0,0,500},.2,-1.5},{0,0},0);
    require(vertical.sample(vertical.duration,0).pitch==arrivalPitch &&
            orbit.sample(orbit.duration,0).pitch==arrivalPitch &&
            vertical.sample(0,0).pitch==-1.5,"Vertical and orbital arrivals finish looking ahead");

    for(auto at:{world::Geodetic{47,19},world::Geodetic{-25,179}}) {
        const auto start=localPose(at,80,1500,.4,-.1);
        require(start.eye.height_m==1580 && start.eye.longitude_deg==at.longitude_deg &&
                start.pitch==-.1,"Retain local or remote pose and sea datum");
    }
    const auto globe=globePose(0,-100,100);
    require(std::abs(globe.eye.latitude_deg-45)<1e-8 && globe.eye.longitude_deg==-90 &&
            std::abs((globe.eye.height_m/6371008.8+1)*50-std::hypot(100.,100.))<1e-8 &&
            globe.pitch < -1.57,"Globe camera preserves direction and angular size");

    Journey travel{orbit,2};
    require(travel.preloadTarget() && travel.preloadTarget()->longitude_deg==50,
            "Destination scheduling starts before the first turn");
    travel.advance(3,false);
    require(!travel.elapsed && !travel.takeArrival(),"Paused time cannot complete a transfer");
    travel.advance(30,true);
    require(travel.preloadTarget() && travel.preloadTarget()->longitude_deg==50,
            "Keep the landing target through the final approach");
    require(!travel.takeArrival(),"Wait for the outdoor frame to present");
    travel.onPresent();
    require(!travel.preloadTarget(),"Resume camera scheduling on presentation");
    require(travel.takeArrival()==2 && !travel.takeArrival(),"Deliver the workshop once");
    Journey replacement{orbit,3};
    replacement.advance(5,true);
    const auto interrupted=replacement.pose();
    replacement={Flight(interrupted,{40,30},0),{}};
    require(replacement.preloadTarget() && replacement.preloadTarget()->longitude_deg==30,
            "Replacement immediately redirects preload");
    require(replacement.pose().eye.height_m==interrupted.eye.height_m &&
            !replacement.pose().speed_m_s,"Retarget from the current pose without inertia");
    replacement.advance(30,true);
    replacement.onPresent();
    require(!replacement.takeArrival(),"Place selection invalidates old workshop");
    replacement.refine(3000,.02);
    require(replacement.pose().eye.height_m>50 && replacement.pose().eye.height_m<3050,
            "Do not snap to late terrain");
    replacement.refine(3000,1);
    require(std::abs(replacement.pose().eye.height_m-3050)<1,"Mountain arrival clearance");
    replacement.refine(0,1);
    require(std::abs(replacement.pose().eye.height_m-50)<1,"Water surface arrival clearance");

    const auto before=polar.at(.4999),after=polar.at(.5001);
    require(std::abs(localYaw(after.yaw,after.eye,before.eye)-before.yaw)<1e-6,
            "Tangent in the observer frame cannot reverse on a pole crossing");
}
