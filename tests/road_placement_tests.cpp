#include <array>
#include "world/route_spans.hpp"
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace {
struct Point {
    double x,y;
    bool operator==(const Point&) const = default;
};
struct Vertex { double x,y,z; };
struct Way {
    unsigned id;
    bool rail,bridge;
    int layer;
    double width;
    std::vector<Point> line;
};
struct Fixture {
    std::vector<std::array<Vertex,3>> ground;
    std::vector<Way> ways;
    std::vector<Point> water;
};

void check(bool pass,unsigned id,Point p,const char* message) {
    if(pass) return;
    std::ostringstream error;
    error<<"source="<<id<<" at ("<<p.x<<", "<<p.y<<") "<<message;
    throw std::runtime_error(error.str());
}

void validate(const Fixture& f) {
    check(!f.ground.empty() && !f.ways.empty(),0,{},"empty ground or network");
    if(!f.water.empty())
        check(f.water.size()>=4 && f.water.front()==f.water.back(),0,f.water.front(),"open water boundary");
    for(const auto& way:f.ways) {
        check(way.line.size()>=2,way.id,{},"missing source segment");
        for(size_t i=0;i<way.line.size();++i) {
            const auto p=way.line[i];
            check(way.width>0 && std::isfinite(p.x) && std::isfinite(p.y),way.id,p,"invalid width or position");
            check(!i || p!=way.line[i-1],way.id,p,"zero length source segment");
            bool supported=false;
            for(const auto& t:f.ground) {
                bool inside=true;
                for(int j=0;j<3;++j) {
                    const auto a=t[j], b=t[(j+1)%3];
                    if((b.x-a.x)*(p.y-a.y)<(b.y-a.y)*(p.x-a.x)) inside=false;
                }
                supported|=inside;
            }
            check(supported,way.id,p,"outside supplied ground");
        }
    }
}

Fixture readFixture(std::istream& input) {
    Fixture f;
    std::string line;
    while(std::getline(input,line)) {
        std::istringstream row(line);
        std::string kind;
        if(!(row>>kind) || kind.front()=='#') continue;
        if(kind=="triangle") {
            for(auto& p:f.ground.emplace_back())
                if(!(row>>p.x>>p.y>>p.z)) throw std::runtime_error("invalid triangle");
            if(!(row>>std::ws).eof()) throw std::runtime_error("extra triangle data");
            continue;
        }
        unsigned id=0;
        auto* points=&f.water;
        if(kind!="water") {
            Way way{};
            way.rail=kind=="rail";
            if((!way.rail && kind!="road") || !(row>>id>>way.width>>way.bridge>>way.layer))
                throw std::runtime_error("invalid source header");
            way.id=id;
            points=&f.ways.emplace_back(std::move(way)).line;
        }
        while(!(row>>std::ws).eof()) {
            Point p{};
            check(bool(row>>p.x>>p.y),id,points->empty()?Point{}:points->back(),"invalid coordinate");
            points->push_back(p);
        }
    }
    validate(f);
    return f;
}

void checkFork(const Fixture& f) {
    using namespace world::routes;
    Ground terrain;
    for(auto& face:f.ground) {
        Face triangle;
        for(int i=0;i<3;++i)
            triangle[i]={{face[i].x,face[i].y,face[i].z},{0,0,1}};
        terrain.add(triangle);
    }
    WaterBody river{{{}},0};
    for(auto p:f.water) river.rings.front().push_back({p.x,p.y});
    std::vector<Crossing> branches;
    for(const auto& way:f.ways) {
        Attributes src{};
        src.id=way.id; src.layer=way.layer; src.bridge=way.bridge; src.width=way.width;
        std::vector<XY> points;
        for(auto p:way.line) points.push_back({p.x,p.y});
        auto curve=fit(src,points,terrain).value();
        branches.push_back(plan(curve,spans(curve,std::array{river})));
    }
    // Explicit continuation beyond the tagged dry end.
    Attributes continuation{};
    continuation.id=205;
    branches.push_back(plan(fit(continuation,std::array{XY{165,0},XY{210,0}},terrain).value(),{}));
    auto other=branches;
    std::ranges::reverse(other);
    check(elevate(branches,terrain) && elevate(other,terrain),201,{-25,0},"unresolved fork");
    std::ranges::reverse(other);
    for(size_t i=0;i<branches.size();++i) {
        const auto& c=branches[i].curve;
        auto id=unsigned(*c.source.id);
        bool joined=false;
        for(const auto& p:c.stations) {
            const auto q=other[i].curve.at(p.distance);
            check(std::abs(p.position.z-q.position.z)<1e-7 && p.position.z<=10.750001,id,
                  {p.position.x,p.position.y},"order-dependent or doubled rise");
            if(p.position.xy()==XY{-25,0}) joined=std::abs(p.position.z-10.75)<1e-7;
            if(id==204) check(p.position.z==0,id,{-53,0},"underpass lifted");
        }
        if(id<=203) check(joined,id,{-25,0},"exposed branch end");
        if(id==203) {
            const auto& deck=branches[i].decks.front();
            const BridgeSettings cfg;
            const double required=std::max(cfg.approach,1.5*deck.height/cfg.maxApproachSlope);
            check(std::abs(deck.span.from-deck.start-required)<1e-6,id,{-25,0},"steep partial approach");
        }
        if(id==205) check(c.at(0).position.z==10.75 && c.at(c.length()).position.z==0,id,{165,0},"dry gap");
    }
}

void smoke(bool inject) {
    std::istringstream data(
        "triangle -50 -50 0  50 -50 1  50 50 1\n"
        "triangle -50 -50 0  50 50 1  -50 50 0\n"
        "water -5 -50  5 -50  5 50  -5 50  -5 -50\n"
        "road 101 7 1 1 -40 0  40 0\n"
        "rail 202 4 0 0 10 -40  10 40\n");
    auto f=readFixture(data);
    check(f.water.size()==5 && f.ways.size()==2 && f.ways[1].rail && f.ways[0].bridge &&
          f.ground[1][1].z==1,101,{},"fixture changed");
    f.ways[1].line.back()={10,51};
    if(inject) return validate(f);
    try { validate(f); }
    catch(const std::runtime_error& e) {
        if(std::string(e.what()).starts_with("source=202 at (10, 51)")) return;
        throw;
    }
    throw std::runtime_error("missing placement diagnostic");
}
}

void routeSourceTests();
void routeCurveTests();
void routePlanTests();
void replayMapExtracts(const std::filesystem::path&);

int main(int argc,char** argv) try {
    smoke(argc==2 && std::string(argv[1])=="--inject-failure");
    if(argc!=2 && argc!=3) throw std::runtime_error("expected fixture directory and optional map cache");
    routeSourceTests();
    routeCurveTests();
    routePlanTests();
    if(argc==3) replayMapExtracts(argv[2]);
    for(auto name:{"dense-junction","riverside-fork","parallel-rail-bridges","grade-separated-loop"}) {
        std::ifstream input(std::filesystem::path(argv[1])/(std::string(name)+".route"));
        if(!input) throw std::runtime_error(std::string("missing fixture ")+name);
        auto f=readFixture(input);
        if(std::string_view(name)=="riverside-fork") checkFork(f);
        std::cout<<name<<": "<<f.ways.size()<<" ways, "<<f.water.size()<<" water points\n";
    }
    return 0;
} catch(const std::exception& e) {
    std::cerr<<"road_placement: "<<e.what()<<'\n';
    return 1;
}
