#pragma once
#include "railway/dispatch.hpp"
#include "railway/stock.hpp"
#include <filesystem>

namespace SimulatorSandbox::trains {
struct Vehicle {
    Type type;
    bool reversed;
    Id id;
    double offset;
};
struct Stop {
    std::string name;
    double fraction;
    int departure,dwell;
    std::string station;
};
struct Service {
    Id id=0;
    int repeat=0,utcOffset=0;
    double speed=0,length=0,mass=0,driven=0;
    bool reverse=false,live=false;
    std::vector<Vehicle> cars;
    std::vector<Stop> stops;

    void add(Type type,bool reversed=false) {
        const auto& d=spec(type);
        cars.push_back({type,reversed,cars.size()+1,length+d.length*.5});
        length+=d.length;
        mass+=d.mass;
        if(type==Type::tank) driven+=d.mass;
    }
    bool fits(double distance) const {
        return driven>0 && stops.size()>=2 &&
            distance*std::min(stops.front().fraction,1-stops.back().fraction)>length*.5+6;
    }
    static Service load(const std::filesystem::path&);
};
}
