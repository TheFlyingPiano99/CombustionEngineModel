#pragma once
#include "world/route_ground.hpp"

namespace world::routes {
// Vertical separation in metres at the same XY. The railway curve
// always describes the running plane, including through crossings.
inline constexpr double headAboveBed=.210;
inline constexpr double trackGauge=1.435,railHeadWidth=.070;
constexpr double bedDepth(Mode mode) {return mode==Mode::rail?headAboveBed:0.;}
struct Profile {
    double width,bank; // full width (m) and maximum absolute cross-slope (rise/run)
};
struct StageCounts {
    size_t sampledSpans=0,emittedStations=0,clearancePasses=0;
    size_t contactFits=0,outlineBuilds=0,boundaryCorrections=0,triangulations=0;
};
struct Settings {
    Profile road{9,.098},rail{4,.1};
    double maxSpacing=1,departure=.35,chordError=.02,liftReach=5;
    StageCounts* counts=nullptr;
    Profile profile(const Attributes& source) const;
};
enum class Role { ground, approach, arch, deck };
struct Station {
    Vec position,tangent,up;
    double distance=0,halfWidth=0,sourceParameter=0;
    Role role=Role::ground;
    Vec edge(double side) const { return position+cross(up,tangent)*(side*halfWidth); }
};
struct Curve {
    Attributes source;
    std::vector<Station> stations;
    bool closed=false;
    double bankLimit=0;
    double length() const { return stations.back().distance; }
    Station at(double distance) const;
};

XY localPoint(XY mercator,const LocalFrame& frame);
std::optional<Curve> fit(const Attributes&,std::span<const XY> metres,const Ground&,Settings settings={});
std::optional<Curve> fit(const Way&,const LocalFrame&,const Ground&,Settings settings={});
void updateFrames(Curve&,std::span<const Vec> normals);

struct Penetration {
    double station,depth;
    Vec witness;
    double liftAt(double distance,double reach) const;
};
struct Clearance {
    std::vector<Penetration> clips;
    bool covered=true;
};
Clearance inspect(const Curve&,const Ground&);
// Rotate about the original lateral so both tested edge footprints stay fixed.
void raiseStations(Curve&,std::span<const double> rise,std::span<const unsigned char> fixedFrames={});
bool lift(Curve&,const Ground&,std::vector<Penetration>&,double reach=5,StageCounts* counts=nullptr);
}
