#pragma once
#include "world/route_graph.hpp"
#include "world/level_crossing.hpp"

namespace SimulatorSandbox::railway_fixture {
using namespace world::routes;
struct District {
    static constexpr std::array<double,3> markers{90,320,535};
    world::CrossingGate gate;
    Resolution track;
    explicit District(bool eastFirst) {
        Ground terrain;
        const auto vertex=[](double x,double y) {
            return Sample{{x,y,.01*x+.03*y},unit({-.01,-.03,1})};
        };
        for(int i=0;i<2;++i) {
            double x=(i==int(eastFirst))?-350.:0.;
            auto a=vertex(x,-100),b=vertex(x+350,-100),c=vertex(x+350,100),d=vertex(x,100);
            terrain.add({a,b,c});
            terrain.add({a,c,d});
        }
        auto add=[&](unsigned id,Mode mode,std::initializer_list<XY> points,bool elevated=false) {
            Attributes source{};
            source.mode=mode;
            source.id=id;
            source.bridge=elevated;
            source.layer=elevated;
            auto curve=fit(source,points,terrain).value();
            for(auto& p:curve.stations) p.position.z+=1+(elevated?9:0);
            track.curves.push_back(std::move(curve));
        };
        auto west=[&] {
            add(101,Mode::rail,{{-300,0},{-180,0},{-120,0},{-60,8},{0,0},{60,-8},{120,0},{300,0}});
            add(102,Mode::rail,{{-180,.5},{-130,34}});
        };
        auto east=[&] {
            add(103,Mode::rail,{{155,-50},{155,50}});
            add(104,Mode::road,{{200,-50},{200,50}});
            add(105,Mode::road,{{255,-50},{255,50}},true);
        };
        if(eastFirst) {east();west();} else {west();east();}
        auto survey=detect(track.curves);
        track.turnouts=fitTurnouts(track.curves,survey,group(survey));
        track.resolved=detect(track.curves);
        track.contacts=group(track.resolved);
    }
};
}
