#pragma once
#include <algorithm>
#include <cmath>
#include <numbers>
#include "common/geometry.hpp"
#include "world/celestial.hpp"

namespace SimulatorSandbox {

namespace sky_light {
// Approximate clear-sky illuminance normal to the beam at the zenith.
// The empirical lunar magnitude law uses phase angle in degrees (zero
// at full Moon). The apparent disc area accounts for varying distance.
inline float moonLux(const world::CelestialSky& sky) {
    if (sky.moon[2]<=0 || sky.illuminated<=0) return 0;
    const double angle=std::acos(std::clamp(2*sky.illuminated-1.,-1.,1.))*180/std::numbers::pi;
    const double magnitude=.026*angle+4e-9*std::pow(angle,4);
    const double size=std::sin(sky.angularRadius)/(1737.4/384400.);
    return float(.25*size*size*std::pow(10.,-.4*magnitude));
}

struct Light {
    Vector3 direction; // ENU, toward the body casting the cascaded shadows
    Vector3 direct;    // zenith reference, filtered along each receiver's ray in GLSL
    Vector3 ambient;
};

inline Light evaluate(const world::CelestialSky& sky,float cloudCover) {
    const auto smooth=[](float v) {
        v=std::clamp(v,0.f,1.f);
        return v*v*(3-2*v);
    };
    const float up=float(sky.sun.up);
    const float cover=std::clamp(cloudCover,0.f,1.f);
    const float daylight=smooth((up+.15f)/.48f);
    const float twilight=daylight*(1-smooth(std::abs(up)/.22f));
    // Diffuse sky remains in shadow. Broken cloud softens the blue cast,
    // while a thick deck reduces the available skylight.
    Vector3 ambient=Vector3Lerp({.0025f,.0035f,.006f},{.43f,.48f,.56f},daylight);
    // Low sunlight also warms the diffuse component through ground bounce.
    ambient=Vector3Add(ambient,Vector3Scale({.18f,.026f,-.08f},twilight*(1-cover)));
    ambient=Vector3Multiply(ambient,Vector3Lerp({1,1,1},{.76f,.70f,.63f},cover));
    if (up>0) {
        const float strength=smooth(up/.035f);
        return {{float(sky.sun.east),float(sky.sun.north),up},
                Vector3Scale({.65f,.60f,.53f},strength),ambient};
    }
    // Night adaptation maps 0.25 lux to 0.04 in linear scene colour.
    // Fade in after sunset and suppress indirect moonlight at moonset.
    const float exposure=.16f*smooth(-up/.16f);
    const float moon=moonLux(sky)*exposure;
    const Vector3 direct=Vector3Scale({.82f,.90f,1.f},moon);
    const float bounce=.22f*float(std::max(0.,sky.moon[2]))*(1-.88f*cover);
    return {{float(sky.moon[0]),float(sky.moon[1]),float(sky.moon[2])},
            direct,Vector3Add(ambient,Vector3Scale(direct,bounce))};
}
}

} // namespace SimulatorSandbox
