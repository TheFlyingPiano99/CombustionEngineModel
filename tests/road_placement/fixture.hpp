#pragma once
#include <array>
#include <cmath>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace SimulatorSandbox {

namespace route_cases {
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

inline void check(bool pass,unsigned id,Point p,const char* message) {
    if(pass) return;
    std::ostringstream error;
    error<<"source="<<id<<" at ("<<p.x<<", "<<p.y<<") "<<message;
    throw std::runtime_error(error.str());
}

inline void validate(const Fixture& f) {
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

inline Fixture readFixture(std::istream& input) {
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
}

} // namespace SimulatorSandbox
