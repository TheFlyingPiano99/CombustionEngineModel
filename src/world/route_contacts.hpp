#pragma once
#include "world/route_curve.hpp"

namespace world::routes {
struct Section {
    size_t curve,index;
    Station first,last;
    std::array<Vec,8> corners;
    Vec low,high;
};
struct Contact {
    size_t a,b; // indices in the original sweep
    Station onA,onB;
    bool fold=false; // overlapping edges of one forward traversal
};
struct Sweep {
    double halfHeight;
    std::vector<Section> sections;
    std::vector<Contact> hits;
};
Sweep detect(std::span<const Curve> curves,double halfHeight=1);
struct Group {
    size_t a,b,closest; // curve pair and nearest original hit
    std::vector<size_t> hits;
    bool shared;
    double fromA,toA,fromB,toB; // B decreases for counter-running lanes
};
std::vector<Group> group(const Sweep&,bool includeFolds=false);
bool reconcile(std::span<Curve>,std::span<const Group>,double reach=5);
struct Turnout { size_t branch,through; bool atStart; double throughDistance; };
std::vector<Turnout> fitTurnouts(std::span<Curve>,const Sweep&,std::span<const Group>,double reach=5);
struct Failure {
    std::optional<std::uint64_t> source;
    Vec position;
    std::string reason;
};
struct Resolution {
    Sweep tested,resolved;
    std::vector<Curve> curves;
    std::vector<Group> contacts;
    std::vector<Turnout> turnouts;
    std::optional<Failure> failure;
};
Resolution resolve(std::span<const Curve>,const Ground&,double halfHeight=1,double reach=5,StageCounts* counts=nullptr);
}
