#include "world/route_curve.hpp"
#include "world/route_spans.hpp"
#include "world/route_contacts.hpp"
#include "world/route_graph.hpp"
#include <iostream>
#include <tuple>

using namespace SimulatorSandbox;

namespace {
using namespace world::routes;
void require(bool ok,const char* why) {
    if(!ok) throw std::runtime_error(why);
}
bool close(double a,double b) { return std::abs(a-b)<1e-7; }
Ground plane(double grade=0,double slope=0,double extent=50) {
    Ground ground;
    const auto vertex=[&](double x,double y) {
        return Sample{{x,y,x*grade+y*slope},unit({-grade,-slope,1})};
    };
    const auto a=vertex(-extent,-50),b=vertex(extent,-50),c=vertex(extent,50),d=vertex(-extent,50);
    ground.add({a,b,c});
    ground.add({d,c,a});
    return ground;
}
void alignments() {
    const auto flat=plane();
    std::vector<XY> dense;
    for(int i=0;i<=800;++i) dense.push_back({.1*i-40,2*std::sin(.03*i)});
    StageCounts counts;
    Settings settings;
    settings.counts=&counts;
    const auto sampled=fit({},dense,flat,settings);
    require(sampled && counts.sampledSpans==dense.size()-1 &&
            counts.emittedStations==sampled->stations.size(),"dense curve resampled");
    Attributes src{};
    src.id=765;
    std::array bend{XY{-20,0},XY{-2,0},XY{0,3},XY{8,5},XY{14,4}};
    auto road=fit(src,bend,flat);
    std::ranges::reverse(bend);
    auto reverse=fit(src,bend,flat);
    require(road && reverse && road->source.id==765 && close(road->length(),reverse->length()),"curve reversal length");
    for(int i=0;i<=100;++i) {
        const double s=road->length()*i/100;
        auto p=road->at(s),q=reverse->at(reverse->length()-s);
        require(length(p.position-q.position)<1e-6 && dot(p.tangent,q.tangent)<-.99999 &&
                close(dot(p.up,p.tangent),0),"curve reversal frame");
    }
    for(const auto& p:road->stations) {
        auto left=road->at(p.distance-1e-7),right=road->at(p.distance+1e-7);
        require(dot(left.tangent,right.tangent)>.99999,"tangent discontinuity");
    }
    std::array loop{XY{-8,0},XY{0,8},XY{8,0},XY{0,-8},XY{-8,0}};
    auto ring=fit(src,loop,flat);
    require(ring && ring->closed && dot(ring->at(0).tangent,ring->at(ring->length()).tangent)>.999999,"open loop seam");
    const std::array other{XY{14.001,4},XY{20,9}};
    auto end=fit(src,other,flat);
    require(end && end->at(0).position.xy()==other[0] && road->stations.back().position.xy()==bend.front(),
            "nearby road ends were snapped");
}
void railwayTransitions() {
    Attributes rail{};
    rail.mode=Mode::rail;
    std::array bend{XY{-40,0},XY{-23,0},XY{-9,2},XY{9,-2},XY{23,0},XY{40,0}};
    // Identical control points must leave roads on their historical cubic.
    auto road=fit(Attributes{},bend,plane(.025,.045)).value();
    for(size_t i=1;i<road.stations.size();++i) {
        const auto& a=road.stations[i-1];
        const auto& b=road.stations[i];
        const auto midpoint=(a.position+b.position)*.5+(a.tangent-b.tangent)*((b.distance-a.distance)/8);
        require(length(road.at(.5*(a.distance+b.distance)).position-midpoint)<1e-8,"road lost cubic fit");
    }
    auto track=fit(rail,bend,plane(.025,.045)).value();
    for(auto& knot:track.stations) {
        const double s=knot.distance,h=1e-6;
        if(s<h || s>track.length()-h) continue;
        auto left=track.at(s-h),right=track.at(s+h);
        require(length(left.tangent+right.tangent-knot.tangent*2)<h*1e-3,"rail curvature discontinuity");
        require(length(left.up-right.up)<1e-5 && length(left.position-right.position)<3*h,
                "rail bank or position step");
    }
}
void banks() {
    const auto slope=plane(.65,.45);
    Settings settings;
    settings.road={7,.08}; settings.rail={4.5,.04};
    const std::array uphill{XY{-12,0},XY{12,0}};
    for(auto mode:{Mode::road,Mode::rail}) {
        Attributes source{};
        source.mode=mode;
        const auto trace=traceCurve(source,uphill,slope,settings).value();
        const auto raw=trace.stations.front().up;
        const auto level=limitBank(trace,0);
        auto c=fit(source,uphill,slope,settings);
        const auto measured=inspect(*c,slope);
        const auto count=measured.clips.size();
        require(smoothLift(*c,slope,measured,3) && smoothLift(*c,slope,measured,8) &&
                count && measured.clips.size()==count && length(raw-trace.stations.front().up)==0 &&
                length(raw-level.stations.front().up)>.01,"trace or measurement changed during refit");
        const auto profile=settings.profile(source);
        require(c.has_value(),"missing climbing alignment");
        for(const auto& s:c->stations) {
            Vec side=s.edge(1)-s.edge(-1);
            Vec left=unit(cross({0,0,1},s.tangent));
            Vec level=cross(s.tangent,left);
            require(close(length(side),profile.width) && close(dot(s.up,s.tangent),0) &&
                    close(length(s.up),1) && close(length(s.tangent),1),"incorrect frame width or normal");
            require(close(dot(side,level)/dot(side,left),profile.bank),"bank limit");
            require(close(s.position.z-bedDepth(mode),.65*s.position.x) && close(s.tangent.z/s.tangent.x,.65),"grade changed");
        }
        std::vector<Penetration> clips;
        require(lift(*c,slope,clips) && !clips.empty() && inspect(*c,slope).clips.empty(),
                "limited bank must clear the uphill edge");
        for(const auto& p:c->stations) {
            require(close(p.tangent.z/p.tangent.x,.65),"constant edge clearance distorted the climb");
        }
    }
}
Ground obstacles(bool second) {
    Ground ground;
    const double xs[]={-20,-.5,.23,.5,1.3,1.65,2.1,20};
    const double ys[]={-10,-1.7,-1.5,-1.3,0,1.9,2.1,10};
    const auto vertex=[&](int i,int j) {
        const double h=i==2 && j==5 ? .32 : second && i==5 && j==2 ? .27 : 0.;
        return Sample{{xs[i],ys[j],h},{0,0,1}};
    };
    for(int i=0;i<7;++i) for(int j=0;j<7;++j) {
        auto a=vertex(i,j),b=vertex(i+1,j),c=vertex(i+1,j+1),d=vertex(i,j+1);
        ground.add({a,b,c}); ground.add({a,c,d});
    }
    return ground;
}
void clearance() {
    {
        const auto ground=obstacles(false);
        const std::array path{XY{-14,-.2},XY{14,-.2}};
        Attributes src{};
        src.width=4;
        auto curve=fit(src,path,ground);
        require(bool(curve),"ridge approach missing");
        auto before=inspect(*curve,ground);
        require(!before.clips.empty(),"edge ridge missed");
        const auto high=std::ranges::max(before.clips,{},&Penetration::depth);
        require(close(high.witness.y,1.8) && high.depth>0 && high.depth<.32,"edge-only overlap incorrect");
        std::vector<Penetration> clips;
        require(lift(*curve,ground,clips,3) && inspect(*curve,ground).clips.empty(),"edge ridge clearance");
        for(const auto& s:curve->stations)
            if(s.position.x< -3.5 || s.position.x>3.5) require(close(s.position.z,0),"custom reach");
    }
    for(bool second:{false,true}) {
        const auto ground=obstacles(second);
        const std::array path{XY{-14,0},XY{14,0}};
        Attributes source{};
        source.mode=second?Mode::rail:Mode::road;
        source.width=4;
        auto c=fit(source,path,ground);
        require(bool(c),"missing centreline");
        auto before=inspect(*c,ground);
        require(before.covered && !before.clips.empty(),"missed edge penetration");
        const auto high=std::ranges::max(before.clips,{},&Penetration::depth);
        require(close(high.depth,.32) && close(high.witness.x,.23) && close(high.witness.y,1.9),
            "missed narrow interior peak between stations");
        std::vector<Penetration> clips;
        StageCounts counts;
        require(lift(*c,ground,clips,5,&counts) && counts.clearancePasses==1,"did not clear both edges once");
        auto after=inspect(*c,ground);
        require(after.covered && after.clips.empty() && !clips.empty(),"remaining penetration");
        for(const auto& hit:clips)
            require(close(hit.liftAt(hit.station-5,5),0) && close(hit.liftAt(hit.station+5,5),0) &&
                    close(hit.liftAt(hit.station+2.5,5),hit.depth*.5),"lift cutoff");
        for(const auto& s:c->stations) {
            require(s.position.z-bedDepth(source.mode)<=.320001,"overlapping lifts stacked");
            if(!close(s.position.z,bedDepth(source.mode))) {
                const auto near=[&](const Penetration& p) {return std::abs(p.witness.x-s.position.x)<5;};
                if(!std::ranges::any_of(before.clips,near)) {
                    std::cerr<<"nonlocal lift at x="<<s.position.x<<" z="<<s.position.z
                             <<" original hits "<<before.clips.size()<<" final hits "<<clips.size()<<'\n';
                    require(false,"nonlocal correction");
                }
            }
        }
        for(double d=0;d<c->length();d+=.025) {
            const auto p=c->at(d).position;
            if(p.x<before.clips.front().witness.x-5 || p.x>before.clips.back().witness.x+5)
                require(close(p.z,bedDepth(source.mode)),"interpolation overshoots lift support");
        }
        require(close(ground.sample({.23,1.9})->point.z,.32),"changed terrain");
    }
}
}
namespace {
WaterBody river(double start,double end) {
    return {{{{start,-20},{end,-20},{end,20},{start,20}}},0};
}
void spanTests() {
    const auto flat=plane();
    const auto path=std::array{XY{-45,0},XY{45,0}};
    auto c=fit({},path,flat).value();
    for(double width:{.04,39.99,40.,40.01}) {
        std::array water{river(-.5*width,.5*width)};
        const auto s=spans(c,water);
        require(s.size()==1 && close(s[0].to-s[0].from,width) && s[0].arched==(width<40),
                "short-span threshold or sub-sample water");
    }
    std::array water{river(20,65)};
    auto partial=spans(c,water);
    require(partial.size()==1 && close(partial[0].to,c.length()) && close(partial[0].from,65),
            "partial water end lost");
    c.source.bridge=true;
    c.source.layer=1;
    const auto together=spans(c,water);
    require(together.size()==1 && together[0].reasons==(tagged|ordered|wet) &&
            together[0].from==0 && together[0].to==c.length(),"duplicate bridge");
    for(double depth:{5.99,6.,6.01}) for(double width:{79.99,80.,80.01}) {
        Curve dip{};
        dip.stations={{{-.5*width,0,0}},{{0,0,-depth}},{{.5*width,0,0}}};
        updateFrames(dip,std::array<Vec,3>{{{0,0,1},{0,0,1},{0,0,1}}});
        auto s=spans(dip,{});
        require(s.empty()==(depth<6 || width>80),"valley threshold");
        if(!s.empty()) require(!s[0].arched && s[0].reasons==valley,"valley profile");
    }
}
}
namespace {
void approachGrades() {
    const auto flat=plane(0,0,320);
    for(auto mode:{Mode::road,Mode::rail}) for(double width:{12.,44.}) {
        Attributes src{};
        src.mode=mode;
        const auto curve=fit(src,std::array{XY{-310,0},XY{310,0}},flat).value();
        const auto intervals=spans(curve,std::array{river(-width/2,width/2)});
        double previous=0;
        for(double limit:{.12,.06}) {
            BridgeSettings cfg;
            cfg.maxApproachSlope=mode==Mode::road?limit:.2;
            cfg.railApproachSlope=mode==Mode::rail?limit:.2;
            std::array pair{plan(curve,intervals,cfg)};
            require(elevate(pair,flat,cfg),"adjustable bridge");
            const auto& d=pair[0].decks.front();
            const auto& c=pair[0].curve;
            const double rise=d.height-bedDepth(mode);
            const double run=d.span.from-d.start;
            require(run>previous && close(run,d.end-d.span.to) &&
                    close(run,std::max(d.span.arched?cfg.shortApproach:cfg.approach,1.5*rise/limit)),
                    "bridge approach run");
            previous=run;
            require(close(rise,(d.span.arched?cfg.shortClearance:cfg.clearance)+cfg.girder),"deck clearance changed");
            auto taller=cfg;
            (d.span.arched?taller.shortClearance:taller.clearance)+=1.5;
            auto other=cfg;
            (d.span.arched?other.clearance:other.shortClearance)+=1.5;
            require(close(plan(curve,intervals,taller).decks.front().height,d.height+1.5) &&
                    close(plan(curve,intervals,other).decks.front().height,d.height),
                    "bridge height controls must affect only the selected span class");
            double uphill=0,downhill=0;
            for(double s=0;s<c.length();s+=.1) {
                const auto p=c.at(s);
                if(std::abs(p.position.x)<=width/2) continue;
                const double grade=p.tangent.z/std::hypot(p.tangent.x,p.tangent.y);
                uphill=std::max(uphill,grade);
                downhill=std::max(downhill,-grade);
            }
            require(std::abs(uphill-1.5*rise/run)<1e-5 && std::abs(downhill-uphill)<1e-5,
                    "peak approach grade");
        }
    }
    const auto tagged=fit({},std::array{XY{-55,0},XY{0,0}},flat).value();
    const auto approach=fit({},std::array{XY{0,0},XY{290,0}},flat).value();
    BridgeSettings cfg;
    cfg.maxApproachSlope=.08;
    cfg.approach=210;
    std::array linked{plan(tagged,std::array{Span{0,tagged.length(),ordered}},cfg),plan(approach,{})};
    require(elevate(linked,flat,cfg) && linked[1].decks.size()==1 &&
            close(linked[1].decks.front().end,210) &&
            close(linked[0].curve.stations.back().position.z,linked[1].curve.stations.front().position.z) &&
            close(linked[1].curve.stations.front().tangent.z,0),"adjoining ramp length or seam");
}
void profiles() {
    approachGrades();
    BridgeSettings settings;
    for(auto mode:{Mode::road,Mode::rail}) for(double width:{12.,44.}) {
        const auto ground=plane(.02);
        Attributes src{};
        src.mode=mode;
        const auto path=std::array{XY{-46,0},XY{46,0}};
        const auto curve=fit(src,path,ground).value();
        const std::array water{river(-width*.5,width*.5)};
        const auto wetDeck=spans(curve,water);
        auto dryDeck=wetDeck;
        dryDeck.front().reasons=tagged;
        dryDeck.front().obstacle=-std::numeric_limits<double>::infinity();
        std::array pair{plan(curve,wetDeck),plan(curve,dryDeck)};
        require(elevate(pair,ground),"bridge profile failed to clear ground");
        const auto& c=pair[0].curve;
        const auto& dry=pair[1].curve;
        const auto& d=pair[0].decks.front();
        const auto& runs=pair[0].intervals;
        require(std::ranges::count(runs,Structure::ramp,&Interval::structure)==2 &&
            std::ranges::count(runs,width<40 ? Structure::arch : Structure::level,&Interval::structure)==1 &&
            runs.front().from==0 && runs.back().to==c.length(),"missing support intervals");
        for(double s=0;s<c.length();s+=.05) {
            const auto p=c.at(s);
            for(double offset:{-p.halfWidth,-.7175,.7175,p.halfWidth}) {
                const auto edge=p.edge(offset/p.halfWidth);
                require(edge.z-bedDepth(mode)>=ground.sample(edge.xy())->point.z-1e-7,"interpolated descent clipped");
            }
        }
        for(const auto& p:c.stations) {
            const auto q=dry.at(p.distance);
            require(length(p.position-q.position)<1e-6,"dry and wet crossings differ");
            if(p.role==Role::deck || p.role==Role::arch) {
                const double required=width<40 ? settings.shortClearance : settings.clearance;
                require(p.position.z-bedDepth(mode)-settings.girder>=required-1e-7,"underside clearance");
                if(width>=40) require(close(p.position.z,d.height) && close(p.tangent.z,0),"level deck");
            }
            auto left=c.at(p.distance-1e-7),right=c.at(p.distance+1e-7);
            require(length(left.position-right.position)<1e-5 && dot(left.tangent,right.tangent)>.99999,
                    "profile height or tangent discontinuity");
            for(double offset:{-p.halfWidth,-.7175,.7175,p.halfWidth}) {
                const auto edge=p.edge(offset/p.halfWidth);
                require(edge.z-bedDepth(mode)>=ground.sample(edge.xy())->point.z-1e-7,"ramp or running rail under ground");
            }
        }
        require(std::abs(c.at(c.length()*.5).position.z-d.height-d.crown)<.005,"arch crown");
        for(bool end:{true,false}) {
            auto p=c.at(end ? c.length():0),q=curve.at(end ? curve.length():0);
            require(length(p.position-q.position)<1e-7 && dot(p.tangent,q.tangent)>.999999,"ramp foot");
        }
    }
}
}
namespace {
Curve straight(XY a,XY b,double z=0,double spacing=1,double width=4) {
    Attributes src{};
    src.width=width;
    Settings cfg;
    cfg.maxSpacing=spacing;
    auto c=fit(src,std::array{a,b},plane(),cfg).value();
    for(auto& p:c.stations) p.position.z=z;
    return c;
}
void contacts() {
    // Axis-aligned boxes have a simple exhaustive reference. These cross
    // several signed cell boundaries, including exact face contacts.
    auto wide=straight({-36,-12},{36,-12},0,2,28);
    auto rail=straight({-12,-36},{-12,36},3,2,28);
    rail.source.mode=Mode::rail;
    const auto crossing=detect(std::array{wide,rail});
    std::vector<std::pair<size_t,size_t>> expected,actual;
    for(size_t i=0;i<crossing.sections.size();++i) for(size_t j=i+1;j<crossing.sections.size();++j) {
        const auto& a=crossing.sections[i];
        const auto& b=crossing.sections[j];
        if(a.curve!=b.curve && a.low.x<=b.high.x && b.low.x<=a.high.x &&
           a.low.y<=b.high.y && b.low.y<=a.high.y) expected.emplace_back(i,j);
    }
    for(const auto& hit:crossing.hits) actual.emplace_back(hit.a,hit.b);
    // Reference order is the incoming section, first shared row and
    // column, then the earlier section's insertion order within that cell.
    std::ranges::sort(expected,{},[&](const auto& pair) {
        const auto [i,j]=pair;
        const auto& a=crossing.sections[i].low;
        const auto& b=crossing.sections[j].low;
        return std::tuple{j,std::floor(std::max(a.y,b.y)/12),std::floor(std::max(a.x,b.x)/12),i};
    });
    require(!expected.empty() && actual==expected,"spatial hash changed boundary contacts or their order");
    const auto main=straight({-20,0},{20,0});
    const auto compact=detect(std::array{main});
    require(compact.hits.empty(),"normal continuation counted as contact");
    require(compact.sections.size()==10 && main.stations.size()==41 &&
            compact.sections.front().first.distance==0 &&
            compact.sections.back().last.distance==main.length(),"straight sweep density or extent");
    // A single change in ribbon role, width or bank must survive even
    // when the centreline itself is perfectly straight.
    auto marked=main;
    marked.stations[5].role=Role::deck;
    marked.stations[13].halfWidth+=.05;
    marked.stations[22].up=unit({0,.04,1});
    auto sampled=extrude(std::array{marked},1.5);
    for(size_t station:{5,13,22}) require(std::ranges::any_of(sampled,[&](const Section& s){
        return s.first.distance==marked.stations[station].distance;
    }),"sweep skipped a change of role, width or bank");
    for(size_t i=1;i<sampled.size();++i)
        require(sampled[i-1].last.distance==sampled[i].first.distance &&
                sampled[i].index==i,"gap in compact sweep");
    auto over=straight({0,-20},{0,20},3.01);
    for(double height:{.125,1.,1.5,2.}) {
        auto touching=straight({0,-20},{0,20},2*height);
        require(!detect(std::array{main,touching},height).hits.empty(),"rectangle face contact discarded");
        for(auto& p:touching.stations) p.position.z+=.000001;
        require(detect(std::array{main,touching},height).hits.empty(),"extra contact margin outside rectangles");
    }
    over.source.bridge=true;
    over.source.mode=Mode::rail;
    require(detect(std::array{main,over}).hits.empty(),"overpass joined");
    require(!detect(std::array{main,over},1.51).hits.empty(),"height setting ignored");
    for(auto& s:over.stations) s.position.z=2.99;
    auto tested=detect(std::array{main,over});
    require(!tested.hits.empty(),"bridge tag excluded");
    for(const auto& part:tested.sections) {
        require(close(length(part.corners[0]-part.corners[2]),3) &&
                close(length(part.corners[0]-part.corners[1]),4),"wrong rectangle");
        require(length((part.corners[0]+part.corners[3])*.5-part.first.position)<1e-8,"off-centre extrusion");
    }
    const auto closest=std::ranges::min(tested.hits,{},[](const auto& hit) {
        return length(hit.onA.position-hit.onB.position);
    });
    require(close(closest.onA.distance,20) && close(closest.onB.distance,20) &&
        close(closest.onB.position.z,2.99),"closest positions incorrect");
    auto bank=main;
    bank.bankLimit=.5;
    const Vec up=unit({0,-.4,1});
    for(auto& s:bank.stations) s.up=up;
    auto offset=bank;
    for(auto& s:offset.stations) s.position=s.position+up*3.01;
    require(detect(std::array{bank,offset}).hits.empty(),"tilted pass joined by bounding box");
    for(auto& s:offset.stations) s.position=s.position-up*.02;
    require(!detect(std::array{bank,offset}).hits.empty(),"missed banked overlap");
    Curve loop{};
    loop.bankLimit=.1;
    for(Vec p:std::array{Vec{-10,-10,0},Vec{10,10,0},Vec{-10,10,0},Vec{10,-10,0}}) {
        Station s{p};
        s.halfWidth=.5;
        loop.stations.push_back(s);
    }
    updateFrames(loop,std::vector<Vec>(4,{0,0,1}));
    const auto self=detect(std::array{loop});
    require(std::ranges::any_of(self.hits,[](auto& hit){return hit.onB.distance-hit.onA.distance>30;}),
            "missing self intersection");
    require(std::ranges::any_of(group(self),[](auto& g){return g.a==g.b && g.fromB-g.fromA>30;}),
            "returning loop classified as a fold");
    // Two outer sections overlap at the inside of a short forward bend.
    // The tiny middle interval matches the workshop case. Test a much
    // larger overlap as well so this cannot pass by ignoring short gaps.
    for(double gap:{.00001931,.08}) for(double direction:{1.,-1.}) {
        Curve bend{};
        bend.bankLimit=.1;
        const auto corner=[&](double x,double angle) {
            bend.stations.push_back({{direction*x,0,1},unit({direction,angle,0}),{0,0,1},x+1,3,x+1});
        };
        corner(-1,0); corner(0,0); corner(gap,.04); corner(1,.04);
        const auto fitted=resolve(std::array{bend},plane());
        require(!fitted.failure && fitted.contacts.empty() && fitted.tested.hits.empty() &&
                fitted.tested.sections.size()<3 && fitted.curves.front().stations.size()==4,
                "short forward turn folded or changed the source traversal");
    }
    for(size_t i=2;i<4;++i) loop.stations[i].position.z=8;
    updateFrames(loop,std::vector<Vec>(4,{0,0,1}));
    const auto stacked=detect(std::array{loop});
    require(std::ranges::none_of(stacked.hits,[](auto& hit){return hit.onB.distance-hit.onA.distance>30;}),
            "false self overpass");
}
}
namespace {
void grouping() {
    // No minimum run length, angle cutoff or lateral dead band.
    for(double run:{.0004,.25,3.99}) for(bool reverse:{false,true}) {
        auto a=straight({-5,0},{5,0});
        auto b=straight({reverse?run:0,3},{reverse?0:run,3});
        auto groups=group(detect(std::array{a,b}));
        require(groups.size()==1 && groups[0].shared &&
                close(groups[0].toA-groups[0].fromA,run) &&
                close(groups[0].toB-groups[0].fromB,reverse?-run:run),"short shared run discarded");
    }
    for(bool reverse:{false,true}) {
        auto a=straight({-6,0},{6,0});
        auto b=straight({-3,1},{3,3});
        if(reverse) std::swap(a,b);
        const auto lane=group(detect(std::array{a,b}));
        require(lane.size()==1 && lane[0].shared,"diverging side-by-side hits discarded");
        auto c=straight({-6,-.001},{6,.001});
        const auto skew=group(detect(std::array{reverse?b:a,c}));
        require(skew.size()==1 && !skew[0].shared,"shallow crossing classified as a lane");
    }
    for(double spacing:{.33,.75,1.9}) for(bool reverse:{false,true}) {
        auto a=straight({-20,0},{20,0},0,spacing);
        auto b=straight({-13,3},{17,3},.3,1.7*spacing);
        if(reverse) b=straight({17,3},{-13,3},.3,1.7*spacing);
        a.source.id=101;
        b.source.id=102;
        const auto sweep=detect(std::array{a,b});
        const auto groups=group(sweep);
        require(groups.size()==1 && groups[0].shared,"parallel run fragmented");
        const auto& g=groups[0];
        require(g.a==0 && g.b==1 && close(g.fromA,7) && close(g.toA,37) &&
                close(g.fromB,reverse?30:0) && close(g.toB,reverse?0:30),"wrong shared interval or direction");
        auto skew=reverse ? straight({20,6},{-20,-6},0,spacing) : straight({-20,-6},{20,6},0,spacing);
        const auto crossing=group(detect(std::array{a,skew}));
        require(crossing.size()==1 && !crossing[0].shared && close(crossing[0].fromA,20),
                "skew crossing became a lane");
    }
}
}
namespace {
void staggeredLanes() {
    // One lane crests between two level samples, opposite a flat lane.
    std::array pair{straight({0,0},{1,0},1),straight({1,3},{0,3},1)};
    for(auto& p:pair[0].stations) {
        p.tangent=unit({1,0,p.distance==0?.1:-.1});
        p.up={-p.tangent.z,0,p.tangent.x};
    }
    const auto crest=pair[0].at(.5).position.z;
    const auto overlap=group(detect(pair));
    require(overlap.size()==1 && overlap.front().shared && reconcile(pair,overlap),"parallel grades");
    for(const auto& lane:pair)
        require(close(lane.at(lane.length()/2).position.z,crest),"missed intermediate lane height");

    // The outer lanes never touch. The centre lane overlaps both but
    // receives samples at different stations from each pair.
    for(int rails:{0,1,2}) for(bool reverse:{false,true}) for(double reach:{4.,8.}) {
        auto road=straight({-22,0},{22,0},1,.71);
        auto middle=straight({-22,3},{22,3},1.2,.93);
        auto upper=straight({9,6},{-9,6},1.7,.57);
        if(rails>0) upper.source.mode=Mode::rail;
        if(rails>1) middle.source.mode=Mode::rail;
        auto over=straight({-22,3},{22,3},9);
        std::array lanes{road,middle,upper,over};
        if(reverse) std::ranges::reverse(lanes);
        const auto groups=group(detect(lanes));
        require(groups.size()==2 && groups[0].shared && groups[1].shared &&
                reconcile(lanes,groups,reach),"staggered shared runs");
        if(reverse) std::ranges::reverse(lanes);
        for(size_t i=0;i<lanes.size();++i) for(const auto& p:lanes[i].stations) {
            const double u=std::clamp((std::abs(p.position.x)-9)/reach,0.,1.);
            const double expected=1.2+.5*(1-u)*(1-u)*(1+2*u);
            require(close(p.position.z,i==3?9.:expected),
                    "parallel samples switched elevation or lost the end transition");
        }
    }
}
void bridgeJunctions() {
    const auto flat=plane();
    const auto check=[&](Role role,double rise,double reach,double grade,double run,bool through) {
        auto deck=straight({-20,0},{20,0},rise);
        for(auto& p:deck.stations) p.role=role;
        const auto road=straight({0,-40},{0,through?40.:0.});
        const auto plan=prepareContacts(std::array{deck,road},flat,1.5);
        const auto net=transitions(plan,flat,reach,nullptr,grade);
        require(!net.failure && net.contacts.size()==1,"bridge junction disconnected");
        const auto& stations=net.curves[1].stations;
        double peak=0;
        for(const auto& p:stations) {
            const double u=std::min(1.,std::abs(p.position.y)/run);
            require(close(p.position.z,rise*(1-u)*(1-u)*(1+2*u)),"junction ramp length");
            peak=std::max(peak,std::abs(p.tangent.z/p.tangent.y));
        }
        require(close(peak,1.5*rise/run),"junction ramp peak grade");
        for(const auto& p:net.curves[0].stations)
            require(close(p.position.z,rise),"junction displaced the upper road");
    };
    check(Role::deck,2,8,.12,25,false);
    check(Role::deck,2,8,.06,40,false); // 50 m needed, only 40 m available
    check(Role::deck,2,40,.12,40,true);
    check(Role::deck,.32,8,.12,8,false);
    check(Role::approach,.32,4,.06,8,true);
    check(Role::arch,.04,.25,.12,.5,false);
    check(Role::ground,2,8,.12,8,false);
}
void approaches() {
    auto a=straight({-23,0},{23,0});
    auto b=straight({15,3},{-15,3},.65);
    for(auto& p:a.stations) p.up=unit({0,-.06,1});
    for(auto& p:b.stations) p.up=unit({0,-.02,1});
    const auto normal=unit(a.at(0).up+b.at(0).up);
    std::array pair{a,b};
    const auto shared=group(detect(pair));
    require(shared.size()==1 && shared[0].shared && reconcile(pair,shared),"shared plane solve");
    for(const auto& p:pair[0].stations) if(std::abs(p.position.x)<=15) {
        require(close(dot(normal,p.position-b.stations.front().position),0) &&
                close(dot(normal,p.up),1),"lane departed shared plane");
    }
    require(close(pair[0].stations.front().position.z,0) && close(pair[0].stations.back().position.z,0),
        "lane eased inside or past shared interval");
    auto road=straight({-20,0},{20,0});
    auto track=straight({0,-15},{0,15},.4);
    track.source.mode=Mode::rail;
    for(auto& p:track.stations) p.up=unit({-.05,0,1});
    std::array level{road,track};
    require(reconcile(level,group(detect(level))),"rail priority solve");
    for(size_t i=0;i<track.stations.size();++i) {
        const auto& p=level[1].stations[i];
        require(length(p.position-track.stations[i].position)==0 && close(dot(p.up,track.stations[i].up),1),
                "rail moved at crossing");
    }
    const auto& knots=level[0].stations;
    const auto atX=[&](double x) {
        return *std::ranges::min_element(knots,{},[&](auto& p){return std::abs(p.position.x-x);});
    };
    require(close(atX(0).position.z,.4) && close(dot(atX(0).up,track.at(0).up),1) &&
            close(atX(0).tangent.z/atX(0).tangent.x,.05),"road did not match track");
    require(atX(5).position.z>0,"transition still ends at 5 m");
    for(double x:{-8.,8.}) require(close(atX(x).position.z,0) && close(atX(x).tangent.z,0),"transition cutoff");
    std::vector<Curve> junctions{road};
    for(int i=-1;i<=1;++i) junctions.push_back(straight({3.*i,-8},{3.*i,8},.4+.12*i,.75,1.5));
    auto reverse=junctions;
    std::ranges::reverse(reverse);
    require(reconcile(junctions,group(detect(junctions))) && reconcile(reverse,group(detect(reverse))),
        "nearby contact solve");
    std::ranges::reverse(reverse);
    for(size_t i=0;i<junctions.size();++i) {
        auto& c=junctions[i];
        for(const auto& p:c.stations) {
            const auto q=reverse[i].at(p.distance);
            require(length(p.position-q.position)<1e-6 && close(dot(p.up,q.up),1) &&
                    close(dot(p.tangent,p.up),0),"order or orthogonality regression");
        }
    }
}
}
namespace {
void turnouts() {
    for(bool reverse:{false,true}) for(bool start:{false,true}) {
        auto track=reverse ? straight({20,0},{-20,0}) : straight({-20,0},{20,0});
        auto branch=start ? straight({0,.5},{-15,10}) : straight({-15,10},{0,.5});
        branch.source.mode=track.source.mode=Mode::rail;
        std::array set{branch,track};
        const auto tested=detect(set);
        auto lifted=set;
        for(auto& c:lifted) for(auto& station:c.stations) station.position.z=1;
        const auto plan=prepareContacts(lifted,plane(),1);
        require(!plan.failure && plan.turnouts.size()==1 && !plan.refitted.empty() &&
                plan.refitted.front().closest<plan.branchTest.hits.size() &&
                plan.original.front().closest<plan.tested.hits.size(),"turnout lost hit references");
        auto solved=transitions(plan,plane(),5);
        require(!solved.failure && solved.turnouts.size()==1 && solved.curves.size()==2,"lost tight turnout");
        auto through=solved.curves[1].at(solved.turnouts[0].throughDistance);
        auto& tip=start?solved.curves[0].stations.front():solved.curves[0].stations.back();
        require(length(through.position-tip.position)<1e-8 && std::abs(dot(through.tangent,tip.tangent))>.999999 &&
                dot(through.up,tip.up)>.999999,"final turnout frame");
        const auto joins=fitTurnouts(set,tested,group(tested));
        require(joins.size()==1 && joins.front().atStart==start && joins.front().through==1,"missing turnout");
        const auto& p=start ? set[0].stations.front() : set[0].stations.back();
        require(length(p.position)<1e-7 && close(p.tangent.x,start?-1:1),"turnout orientation");
        require(close(set[1].length(),track.length()) && close(set[1].at(0).tangent.x,reverse?-1:1),
                "through geometry moved");
        auto other=straight({0,-15},{0,15});
        other.source.mode=Mode::rail;
        branch.source.mode=Mode::road;
        std::array crossing{other,track,branch};
        const auto raw=detect(crossing);
        require(fitTurnouts(crossing,raw,group(raw)).empty(),"through crossing or road end snapped");
    }
}
}
namespace {
void frameRepairs() {
    const auto flat=plane();
    auto road=straight({-10,0},{10,0},1);
    // A ground triangle edge passes just beside a fixed running plane.
    // The free end cannot clear the road margin at the pin by itself.
    for(double edge:{-1e-8,1e-8}) {
        Ground terrain;
        for(auto [lo,hi]:{std::pair{-12.,edge},std::pair{edge,12.}}) {
            const auto sample=[&](double x,double y) {
                return Sample{{x,y,x==edge?.002:-.1},{0,0,1}};
            };
            auto a=sample(lo,-5),b=sample(hi,-5),c=sample(hi,5),d=sample(lo,5);
            terrain.add({a,b,c});
            terrain.add({a,c,d});
        }
        auto guide=straight({-10,0},{10,0});
        auto pinned=prepareContacts(std::array{guide},terrain,1.5);
        pinned.frames.frames.resize(1);
        pinned.heights[0]={{10,{0,0,1},0,0,true}};
        const auto raised=transitions(pinned,terrain,8);
        require(!raised.failure && raised.curves.size()==1,"rail pin rejected approach");
        double highest=0;
        for(const auto& p:raised.curves.front().stations) {
            highest=std::max(highest,p.position.z);
            if(std::abs(p.position.x)<1e-12) require(p.position.z==0,"running plane moved");
        }
        require(highest>0 && highest<=.002001,"near-pin deficit amplified into a height spike");
    }
    // Opposite ends of a very short transition can impose a steep
    // derivative at the middle station. Projecting the tilted normal
    // onto that tangent used to turn the up vector downwards.
    auto plan=prepareContacts(std::array{road},flat,1.5);
    const auto n=unit({.09,0,1});
    plan.frames.frames.resize(2);
    plan.heights[0]={{9.98,n,.5,0,false},{10.02,n,1.5,1,false}};
    const auto fitted=transitions(plan,flat,8);
    require(!fitted.failure && fitted.curves.size()==1,"short transition rejected the area");
    for(const auto& p:fitted.curves[0].stations)
        require(p.up.z>0 && std::abs(dot(p.tangent,p.up))<1e-8,"inverted transition frame");
    auto rail=straight({0,-10},{0,10},1,1,2);
    rail.source.mode=Mode::rail;
    road.stations[3].distance=road.stations[2].distance;
    road.stations[4].up={0,0,-1};
    road.stations[5].tangent={0,0,1};
    road.stations[6].up=road.stations[6].tangent;
    rail.stations[7].halfWidth=0;
    rail.stations[8].up={};
    const auto repaired=resolve(std::array{road,rail},flat);
    require(!repaired.failure && repaired.curves.size()==2 && repaired.contacts.size()==1 &&
            !repaired.tested.hits.empty() && !repaired.resolved.hits.empty(),"frame repair lost crossing");
    for(const auto& section:repaired.tested.sections) {
        require(section.last.distance>section.first.distance,"stalled station distance");
        for(const auto& p:{section.first,section.last})
            require(p.up.z>0 && close(length(p.tangent),1) && close(length(p.up),1) &&
                    close(dot(p.tangent,p.up),0) && p.halfWidth>0,"invalid tested frame");
    }
}
void revalidation() {
    auto road=straight({-20,0},{20,0},.2);
    auto rail=straight({0,-20},{0,20},.4,1,2);
    road.source.id=101;
    rail.source.id=202;
    rail.source.mode=Mode::rail;
    for(auto& p:rail.stations) p.up=unit({-.09,0,1});
    const auto flat=plane();
    const auto plan=prepareContacts(std::array{road,rail},flat,1);
    auto valid=transitions(plan,flat,5);
    const auto longer=transitions(plan,flat,8);
    require(!longer.failure && !plan.tested.hits.empty() &&
            longer.tested.hits.size()==plan.tested.hits.size() &&
            close(plan.branches.front().at(20).position.z,.2),"transition edited stored contact inputs");
    require(!valid.failure && valid.contacts.size()==1 && valid.curves.size()==2 &&
            !valid.tested.hits.empty() && !valid.resolved.hits.empty(),"valid crossing refused");
    const auto& original=valid.tested.hits[valid.tested.hits.size()/2];
    require(close(original.onA.position.z,.2) && close(original.onB.position.z,.4),
            "adjustment corrupted diagnostic snapshot");
    // Both ribbons clear ground before fitting. The rail plane would put
    // the road below ground just outside the narrow rail formation.
    for(auto& p:road.stations) p.position.z=.05;
    for(auto& p:rail.stations) p.position.z=.091;
    require(!inspect(rail,flat).clips.empty(),"rail bed did not reserve 210 mm");
    for(auto& p:rail.stations) p.position.z=.301;
    require(inspect(rail,flat).clips.empty(),"fixture rail already underground");
    auto unconstrained=std::array{road,rail};
    require(reconcile(unconstrained,group(detect(unconstrained)),12) &&
            !inspect(unconstrained[0],flat).clips.empty(),"fixture has no conflict");
    StageCounts counts;
    const auto clear=resolve(std::array{road,rail},flat,1,12,&counts);
    require(counts.contactFits==1,"banked junction refitted");
    if(clear.failure) throw std::runtime_error("free road beside banked rail: "+clear.failure->reason);
    require(inspect(clear.curves[0],flat).clips.empty() && clear.contacts.size()==1,
            "road still buried beside rail");
    const auto& crossing=clear.contacts.front();
    const auto onRoad=clear.curves[0].at(crossing.fromA);
    const auto onRail=clear.curves[1].at(crossing.fromB);
    require(close(onRail.position.z,.301) && close(onRoad.position.z,.301) &&
            close(dot(onRoad.up,onRail.up),1),"road repair moved fixed crossing");
    // At a shared rail plane the outer road margin is a pavement
    // constraint. The rectangular guide must not veto the whole site.
    auto wide=straight({0,-15},{0,15},.05,1,10);
    wide.source.id=101;
    const auto shared=resolve(std::array{wide,rail},flat,1,12);
    require(!shared.failure && shared.curves.size()==2 && shared.contacts.size()==1 &&
            shared.contacts.front().shared && !shared.tested.hits.empty() &&
            close(shared.curves[1].at(20).position.z,.301) && close(wide.at(15).position.z,.05),
            "rail-priority constraint discarded the road or moved the track");
    // A residual on an approach without any junction targets also needs
    // a local correction, including when it rounds to 0.000000 m in F8.
    for(double depth:{.0000004,.00005,.12}) {
        auto low=straight({-10,0},{10,0});
        low.stations[10].position.z=-depth;
        std::array approaches{world::routes::plan(low,{})};
        require(elevate(approaches,flat) && inspect(approaches.front().curve,flat).clips.empty() &&
                !approaches.front().intervals.empty(),"profile dropped an approach with a residual");
        const auto fixed=resolve(std::array{low},flat);
        require(!fixed.failure && fixed.curves.size()==1 && !fixed.tested.sections.empty() &&
                inspect(fixed.curves.front(),flat).clips.empty() &&
                fixed.curves.front().stations.front().position.z==0 &&
                fixed.curves.front().stations.back().position.z==0,
                "isolated approach was rejected, left buried or raised outside the correction");
    }
    // At a road-only crossing the entire common plane may rise. The
    // narrow banked way clears the flat ground before reconciliation.
    auto narrow=rail;
    narrow.source.mode=Mode::road;
    for(auto& p:narrow.stations) p.position.z=.095;
    auto unconstrainedRoads=std::array{road,narrow};
    require(inspect(narrow,flat).clips.empty() &&
            reconcile(unconstrainedRoads,group(detect(unconstrainedRoads)),12) &&
            !inspect(unconstrainedRoads[0],flat).clips.empty(),"missing road-only clearance conflict");
    const auto repaired=resolve(std::array{road,narrow},flat,1,12);
    require(!repaired.failure && repaired.curves.size()==2 &&
            inspect(repaired.curves[0],flat).clips.empty() && inspect(repaired.curves[1],flat).clips.empty(),
            "common road plane failed to clear terrain");
    for(auto& c:repaired.curves) {
        const auto& p=*std::ranges::min_element(c.stations,{},[](const auto& s){
            return std::hypot(s.position.x,s.position.y);
        });
        require(p.position.z>.095 && close(dot(p.up,unit(road.at(0).up+narrow.at(0).up)),1),
                "raising a common road plane changed bank");
    }
}
}
namespace {
void networkTests() {
    auto main=straight({-20,0},{20,0},.21);
    auto exit=straight({0,-15},{0,15},.21);
    auto high=straight({-10,-15},{-10,15},7);
    auto track=straight({10,-15},{10,15},.21);
    track.source.mode=Mode::rail;
    main.source.direction=exit.source.direction=1;
    main.source.id=1; exit.source.id=2; high.source.id=3; track.source.id=4;
    auto world=resolve(std::array{main,exit,high,track},plane());
    require(!world.failure,"graph fixture rejected");
    const auto allowed=graph(world);
    const auto limited=graph(world,std::array{Restriction{1,2,{}}});
    bool turn=false;
    double run=0;
    for(size_t i=0;i<allowed.edges.size();++i) {
        const auto& edge=allowed.edges[i];
        if(edge.route==0) run+=edge.length();
        if(edge.route<=1) require(edge.to>edge.from,"one-way reversed");
        for(auto j:edge.exits) {
            const auto& next=allowed.edges[j];
            if(edge.route==0 && next.route==1) turn=true;
            require(edge.route==next.route || (edge.route<=1 && next.route<=1),"mode or level transfer");
        }
        for(auto j:limited.edges[i].exits)
            require(edge.route!=0 || limited.edges[j].route!=1,"forbidden turn permitted");
    }
    require(turn && close(run,40),"missing permitted turn or wrong length");
}
}
void routeCurveTests() {
    frameRepairs();
    alignments(); railwayTransitions(); banks(); clearance(); spanTests(); profiles(); contacts(); grouping(); staggeredLanes(); bridgeJunctions(); approaches(); turnouts();
    revalidation();
    networkTests();
}
