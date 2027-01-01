#pragma once
#include "world/route_curve.hpp"
#include "world/route_parameters.hpp"

namespace SimulatorSandbox {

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
// Sections are in traversal order. Hits index exactly that section array.
std::vector<Section> extrude(std::span<const Curve>,double halfHeight);
std::vector<Contact> intersections(std::span<const Curve>,std::span<const Section>);
Sweep detect(std::span<const Curve> curves,double halfHeight=Parameters{}.height*.5);
struct Group {
    size_t a,b,closest; // curve pair and nearest original hit
    std::vector<size_t> hits;
    bool shared;
    double fromA,toA,fromB,toB; // B decreases for counter-running lanes
};
std::vector<Group> group(const Sweep&,bool includeFolds=false);
bool reconcile(std::span<Curve>,std::span<const Group>,double reach=Parameters{}.transition);
struct Turnout { size_t branch,through; bool atStart; double throughDistance; };
std::vector<Turnout> fitTurnouts(std::span<Curve>,const Sweep&,std::span<const Group>,double reach=Parameters{}.transition);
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
struct FrameConstraint {
    size_t route,component;
    double distance;
    Vec position,normal;
    bool priority,rail,fixed;
    bool shared=false,runEnd=false,bridgeApproach=false;
};
using Run=std::pair<double,double>;
struct JunctionFrames {
    std::vector<FrameConstraint> frames;
    std::vector<std::vector<Run>> runs;
};
struct Target { double s; Vec normal; double offset; size_t component; bool locked,bridgeApproach=false; };
using Targets=std::vector<std::vector<Target>>;
JunctionFrames junctionFrames(std::span<const Curve>,std::span<const Group>);
Targets junctionHeights(const JunctionFrames&);
// The through-track and approach constraints are fixed before blending.
// Original groups always refer to tested, even after branch refitting.
struct ContactPlan {
    Sweep tested{},branchTest{};
    std::vector<Group> original,refitted; // index tested and branchTest respectively
    std::vector<Curve> branches;
    std::vector<Turnout> turnouts;
    JunctionFrames frames;
    Targets heights;
    std::optional<Failure> failure;
};
ContactPlan prepareContacts(std::span<const Curve>,const Ground&,double halfHeight,
                            const ContactPlan* prior=nullptr,Stage first=Stage::extrusion);
Resolution transitions(const ContactPlan&,const Ground&,double reach,StageCounts* counts=nullptr,
                       double roadGrade=Parameters{}.roadSlope/100);
Resolution resolve(std::span<const Curve>,const Ground&,double halfHeight=Parameters{}.height*.5,double reach=Parameters{}.transition,StageCounts* counts=nullptr);
}

} // namespace SimulatorSandbox
