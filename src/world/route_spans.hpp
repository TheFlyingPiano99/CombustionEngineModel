#pragma once
#include "world/route_curve.hpp"

namespace SimulatorSandbox {

namespace world::routes {
struct BridgeSettings {
    double shortSpan=40;
    double shortClearance=1,clearance=5,girder=.75,crown=.8;
    double approach=125,shortApproach=32; // minimum horizontal runs in metres
    double valleyDepth=6,valleyWidth=80;
    double maxApproachSlope=.12; // peak absolute rise / horizontal run
    std::optional<double> railApproachSlope; // inherits maxApproachSlope when unset
};
enum Evidence : unsigned { tagged=1,ordered=2,wet=4,valley=8 };
struct Span {
    double from,to;
    unsigned reasons;
    double obstacle=-std::numeric_limits<double>::infinity();
    bool arched=false;
};
struct WaterBody {
    std::vector<std::vector<XY>> rings; // local metric coordinates, holes use the even-odd rule
    double level;
};
// Extra intervals describe the tagged and ordered parts of an alignment
// traced across multiple source ways and any known lower-route obstacles.
std::vector<Span> spans(const Curve& curve,std::span<const WaterBody> water,
                        std::span<const Span> evidence={},BridgeSettings settings={});

struct Deck {
    Span span;
    double start,end,height,crown; // stations measured before elevation
};
enum class Structure { ground,foundation,ramp,arch,level };
struct Interval {
    double from,to; // arc length on the elevated curve
    Structure structure;
};
struct Crossing {
    Curve curve;
    std::vector<Deck> decks;
    std::vector<Interval> intervals;
};
// Return a station on the original curve. Minimum run is horizontal, slope is rise/run.
double approachFoot(const Curve&,double station,int direction,double height,double minimum,double slope);
Crossing plan(Curve curve,std::span<const Span> intervals,BridgeSettings settings={});
bool elevate(std::span<Crossing> crossings,const Ground& ground,BridgeSettings settings={});
}

} // namespace SimulatorSandbox
