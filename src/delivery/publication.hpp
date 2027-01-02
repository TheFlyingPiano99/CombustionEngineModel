#pragma once
#include "delivery/routes.hpp"

namespace SimulatorSandbox {

namespace delivery {
// Caller has already matched the district, road snapshot and ledger revision.
// A missing height is the workshop access point, never a road on another level.
inline bool currentRoute(const Planning& plan,const State& s,Vec3 here) {
    if(plan.tracking!=s.tracked || !s.tracked || plan.phase!=s.jobs.at(s.tracked).crate) return false;
    if(std::hypot(plan.origin.x-here.x,plan.origin.y-here.y)>=25) return false;
    return (!std::isfinite(here.z) && !std::isfinite(plan.origin.z)) || std::abs(plan.origin.z-here.z)<3;
}

// The worker cannot see the final pavement upload or water mask. Each distinct
// candidate gets nine ground probes, including all four corners of the box.
// An absent result means water, obstructed ground or incomplete coverage.
inline bool filterNotices(Planning& plan,const State& live,auto probe) {
    auto& next=plan.next;
    if(next.jobs.size()<=live.jobs.size()) return false;
    std::map<Id,bool> valid;
    auto usable=[&](Id id) {
        if(valid.contains(id)) return valid.at(id);
        const auto& stop=next.residents.at(id).home;
        auto p=plan.district.local(stop.site);
        float low=INFINITY,high=-INFINITY;
        for(float x:{-4.5f,0.f,4.5f}) for(float y:{-2.f,0.f,2.f}) {
            auto v=Vector2Rotate({x,y},stop.heading);
            auto z=probe(Vec3{p.x+v.x,p.y+v.y,p.z});
            if(!z || !std::isfinite(*z) || std::abs(*z-p.z)>1.5f) return valid[id]=false;
            low=std::min(low,*z);
            high=std::max(high,*z);
            if(high-low>.8f) return valid[id]=false;
        }
        return valid[id]=true;
    };
    std::erase_if(next.jobs,[&](auto& entry) {
        const auto& o=entry.second;
        return !live.jobs.contains(o.id) && (!usable(o.sender) || !usable(o.recipient));
    });
    if(next.jobs.size()<=live.jobs.size()) return false;
    std::erase_if(next.residents,[&](auto& entry) {
        auto id=entry.first;
        return !live.residents.contains(id) && (!valid.contains(id) || !valid.at(id));
    });
    for(auto& [id,r]:next.residents)
        if(r.partner && !next.residents.contains(r.partner)) r.partner=0;
    for(auto& [id,o]:live.jobs) if(o.crate) next.jobs.at(id).cargo=o.cargo;
    return true;
}
}

} // namespace SimulatorSandbox
