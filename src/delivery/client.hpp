#pragma once
#include "common/linearalgebra.hpp"
#include "world/global_coordinates.hpp"
#include <cstdint>
#include <map>
#include <set>
#include <string>
#include <vector>

namespace SimulatorSandbox {

namespace delivery {
using Id=std::uint64_t;
using Money=std::int64_t;
using linearalgebra::Vec3;
using linearalgebra::Quat;
constexpr int slots=12;
constexpr Id trailerTag=Id(0x7ffd)<<48;
constexpr bool trailer(Id id) {return (id>>48)==(trailerTag>>48);}
constexpr Id railTag=Id(0x7ffe)<<48;
constexpr bool wagon(Id id) {return (id>>48)==(railTag>>48);}

struct Stop {
    world::Geodetic site;
    float heading{};
    std::string street,district,city,country;
};
struct Resident {
    Id id{},family{},partner{};
    std::string first,last,trade;
    bool woman{};
    unsigned face{};
    int rate=1000;
    Stop home;
    std::string name() const { return first+" "+last; }
};
struct Cargo {
    world::Geodetic site;
    Id carrier{};
    Vec3 local{};
    Quat orientation{};
};
struct Offer {
    Id id{},sender{},recipient{},attempt{};
    unsigned hangar{},slot{};
    std::string goods,purpose,description,note,greeting,thanks;
    double metres{};
    Money pay{};
    Id crate{};
    Cargo cargo;
    std::string key() const {
        return std::to_string(sender)+"/"+std::to_string(recipient)+"/"+purpose+"/"+goods;
    }
};
inline Money quote(double metres,int factor) {
    if(!(metres>0 && metres<=1e9) || factor<900 || factor>1100) return 0;
    return std::max<Money>(1,std::llround(metres*factor/1000));
}
inline std::string price(Money m) {
    return std::to_string(m/100)+"."+(m%100<10?"0":"")+std::to_string(m%100)+" Au";
}
struct State {
    Id next=1,tracked{};
    unsigned seed{};
    Money balance{};
    std::map<Id,Resident> residents;
    std::map<Id,Offer> jobs;
    std::set<std::string> completed;

    std::vector<Id> papers() const {
        std::vector<Id> ids;
        for(auto& [id,o]:jobs) if(o.attempt) ids.push_back(id);
        std::ranges::sort(ids,{},[&](Id id){return jobs.at(id).attempt;});
        return ids;
    }
    bool accept(Id id) {
        if(!jobs.contains(id) || jobs.at(id).attempt) return false;
        jobs.at(id).attempt=next++;
        return true;
    }
    bool active(Id id,Id attempt) const {
        return attempt && jobs.contains(id) && jobs.at(id).attempt==attempt;
    }
    bool track(Id id,Id attempt) {
        if(!active(id,attempt)) return false;
        tracked=tracked==id?0:id;
        return true;
    }
    bool load(Id id,Id attempt,Cargo cargo) {
        if(!active(id,attempt) || jobs.at(id).crate) return false;
        auto& o=jobs.at(id);
        o.crate=next++;
        o.cargo=cargo;
        return true;
    }
    bool resign(Id id,Id attempt) {
        if(!active(id,attempt)) return false;
        auto& o=jobs.at(id);
        o.attempt=o.crate=0;
        o.cargo={};
        if(tracked==id) tracked=0;
        return true;
    }
    bool transact(Money change) {
        if(change < -balance || change>INT64_MAX-balance) return false;
        balance+=change;
        return true;
    }
    bool deliver(Id id,Id attempt,Id crate) {
        if(!active(id,attempt) || !crate) return false;
        const auto& o=jobs.at(id);
        if(crate!=o.crate || completed.contains(o.key()) || o.pay<=0 || !transact(o.pay)) return false;
        completed.insert(o.key());
        if(tracked==id) tracked=0;
        jobs.erase(id);
        return true;
    }
    const Resident& client(const Offer& o) const { return residents.at(o.crate?o.recipient:o.sender); }
};
}

} // namespace SimulatorSandbox
