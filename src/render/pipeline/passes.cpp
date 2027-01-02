#include "passes.hpp"
#include <algorithm>
#include <stdexcept>

namespace SimulatorSandbox::render {
void PassPlan::add(const std::string& pass,std::initializer_list<Use> uses) {
    auto next=state;
    auto pending=barriers;
    for(const auto& use:uses) {
        const auto fail=[&](const char* reason) {
            throw std::invalid_argument(pass+" / "+use.name+" - "+reason);
        };
        const auto begin=use.range.start;
        if(!use.range.count || use.range.count>UINT64_MAX-begin) fail("invalid range");
        if(use.layout==Layout::undefined) fail("undefined layout");
        const auto end=begin+use.range.count;
        auto cursor=begin;
        const auto unproduced=[&](uint64_t until) {
            if(until<=cursor) return;
            if(use.access!=Use::Access::write) fail("missing producer");
            pending.push_back({pass,use.name,{cursor,until-cursor},Layout::undefined,use.layout});
        };
        std::vector<Region> updated;
        for(const auto& old:next) {
            if(old.name!=use.name) {updated.push_back(old);continue;}
            if(old.extent!=use.extent) fail("extent mismatch");
            const auto first=old.range.start,last=first+old.range.count;
            if(last<=begin || first>=end) {updated.push_back(old);continue;}
            if(first<begin) updated.push_back({old.name,old.extent,{first,begin-first},old.layout});
            if(last>end) updated.push_back({old.name,old.extent,{end,last-end},old.layout});
            const auto lo=std::max(begin,first),hi=std::min(end,last);
            unproduced(lo);
            cursor=hi;
            pending.push_back({pass,use.name,{lo,hi-lo},old.layout,use.layout});
        }
        unproduced(end);
        updated.push_back({use.name,use.extent,use.range,use.layout});
        std::sort(updated.begin(),updated.end(),[](const Region& a,const Region& b){
            return a.range.start<b.range.start;
        });
        next.swap(updated);
    }
    state.swap(next);
    barriers.swap(pending);
}

PassPlan receiverPlan(Extent target,Extent viewport,uint64_t maskBytes,bool readback) {
    using enum Use::Access;
    PassPlan plan;
    plan.add("prepare",{{"view",Layout::uploaded,write,viewport}});
    if(maskBytes) {
        const Range masks{0,maskBytes};
        plan.add("cull",{{"view",Layout::compute,read,viewport},{"masks",Layout::compute,write,{},masks}});
        plan.add("shade",{{"masks",Layout::fragment,read,{},masks}});
    }
    plan.add("shade",{{"view",Layout::fragment,read,target},{"color",Layout::color,write,target}});
    if(readback) plan.add("readback",{{"color",Layout::transfer,read,target}});
    return plan;
}
}
