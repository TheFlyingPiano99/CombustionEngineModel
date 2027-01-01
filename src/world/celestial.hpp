#pragma once
#include "world/world_clock.hpp"
#include <array>

namespace SimulatorSandbox::world {
    using Axis3 = std::array<double,3>;
    struct CelestialSky {
        SolarPosition sun;
        Axis3 equatorX, equatorY, pole; // J2000 basis in local east, north, up
        Axis3 moon, lunarNorth;
        double angularRadius, illuminated;
    };

    inline CelestialSky skyAt(Geodetic site, RealTimeClock::TimePoint time) {
        constexpr double rad=std::numbers::pi/180.;
        const double days=std::chrono::duration<double>(time.time_since_epoch()).count()/86400.-10957.5;
        const double t=days/36525.;
        const double sidereal=(280.46061837+360.98564736629*days+.000387933*t*t+site.longitude_deg)*rad;
        const double lat=site.latitude_deg*rad;
        const auto local=[&](double x,double y,double z) -> Axis3 {
            const double meridian=x*std::cos(sidereal)+y*std::sin(sidereal);
            return {-x*std::sin(sidereal)+y*std::cos(sidereal),
                    z*std::cos(lat)-meridian*std::sin(lat), z*std::sin(lat)+meridian*std::cos(lat)};
        };
        // Precess the catalog axes from J2000 into the mean equator of date.
        const double a=(2306.2181+.30188*t+.017998*t*t)*t*rad/3600;
        const double b=(2004.3109-.42665*t-.041833*t*t)*t*rad/3600;
        const double c=(2306.2181+1.09468*t+.018203*t*t)*t*rad/3600;
        const auto axis=[&](double x,double y,double z) {
            const double u=x*std::cos(a)-y*std::sin(a), v=x*std::sin(a)+y*std::cos(a);
            const double w=u*std::cos(b)-z*std::sin(b);
            return local(w*std::cos(c)-v*std::sin(c),w*std::sin(c)+v*std::cos(c),u*std::sin(b)+z*std::cos(b));
        };
        CelestialSky sky{};
        sky.sun=sunAt(site,time);
        sky.equatorX=axis(1,0,0);
        sky.equatorY=axis(0,1,0);
        sky.pole=axis(0,0,1);

        // Truncated lunar series (Meeus, Astronomical Algorithms, ch. 47).
        // Mean longitude, elongation, solar/lunar anomalies and argument of latitude.
        const double tt=t+69.184/(86400.*36525.);
        const double l=(218.3164477+481267.88123421*tt-.0015786*tt*tt)*rad;
        const double d=(297.8501921+445267.1114034*tt-.0018819*tt*tt)*rad;
        const double m=(357.5291092+35999.0502909*tt-.0001536*tt*tt)*rad;
        const double p=(134.9633964+477198.8675055*tt+.0087414*tt*tt)*rad;
        const double f=(93.272095+483202.0175233*tt-.0036539*tt*tt)*rad;
        using std::sin;
        using std::cos;
        const double lon=l+rad*(6.288774*sin(p)+1.274027*sin(2*d-p)+.658314*sin(2*d)
            +.213618*sin(2*p)-.185116*sin(m)-.114332*sin(2*f)+.058793*sin(2*d-2*p)
            +.057066*sin(2*d-m-p)+.053322*sin(2*d+p)+.045758*sin(2*d-m)
            -.040923*sin(m-p)-.034720*sin(d)-.030383*sin(m+p)+.015327*sin(2*d-2*f)
            -.012528*sin(p+2*f)+.010980*sin(p-2*f)+.010675*sin(4*d-p)+.010034*sin(3*p));
        const double latitude=rad*(5.128122*sin(f)+.280602*sin(p+f)+.277693*sin(p-f)
            +.173237*sin(2*d-f)+.055413*sin(2*d-p+f)+.046271*sin(2*d-p-f)
            +.032573*sin(2*d+f)+.017198*sin(2*p+f)+.009266*sin(2*d+p-f)
            +.008822*sin(2*p-f)+.008216*sin(2*d-m-f)+.004324*sin(2*d-2*p-f));
        const double km=385000.56-20905.355*cos(p)-3699.111*cos(2*d-p)-2955.968*cos(2*d)
            -569.925*cos(2*p)+246.158*cos(2*p-2*d)-204.586*cos(m-2*d)
            -170.733*cos(p+2*d)-152.138*cos(p+m-2*d);
        const double tilt=(23.439291-.0130042*t)*rad;
        const auto ecliptic=[&](double longitude,double latitude) {
            const double y=sin(longitude)*cos(latitude), z=sin(latitude);
            return local(cos(longitude)*cos(latitude),y*cos(tilt)-z*sin(tilt),y*sin(tilt)+z*cos(tilt));
        };
        const auto direction=ecliptic(lon,latitude);
        sky.lunarNorth=ecliptic(l-f+std::numbers::pi/2,(90.-1.5424)*rad);
        // Subtract the observer on the WGS84 ellipsoid before normalizing:
        // horizon parallax can exceed the apparent width of the entire disk.
        const auto observer=LocalFrame::toEcef(site);
        const double r=std::hypot(observer.x,observer.y)/1000., z=observer.z/1000.;
        sky.moon={km*direction[0],km*direction[1]+r*sin(lat)-z*cos(lat),
                  km*direction[2]-r*cos(lat)-z*sin(lat)};
        const double range=std::hypot(sky.moon[0],sky.moon[1],sky.moon[2]);
        for (auto& value:sky.moon) value/=range;
        sky.angularRadius=std::asin(1737.4/range);
        const double elongation=sky.moon[0]*sky.sun.east+sky.moon[1]*sky.sun.north+sky.moon[2]*sky.sun.up;
        sky.illuminated=std::clamp((1-elongation)*.5,0.,1.);
        return sky;
    }
}
