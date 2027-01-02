#pragma once
#include "frame.hpp"
#include <list>
#include <map>
#include <optional>

namespace SimulatorSandbox::render {
// One table per resource kind. Only the submission thread publishes or
// retires. A factory returns an owned, fully populated allocation or null.
template<class Handle,class Allocation>
class Resources {
    struct Entry {
        Resource<Handle> resource;
        uint64_t bytes,lastUse;
        Allocation allocation;
    };
    using Entries=std::list<Entry>;
    Entries live,retired;
    std::map<uint32_t,typename Entries::iterator> slots;
    uint64_t device,origin,budget,used=0;
public:
    Resources(uint64_t device,uint64_t origin,uint64_t budget):device(device),origin(origin),budget(budget) {}
    void rebase(uint64_t nextOrigin) {
        if(nextOrigin==origin) return;
        origin=nextOrigin;
        retired.splice(retired.end(),live);
        slots.clear();
    }
    Resources(const Resources&)=delete;
    Resources& operator=(const Resources&)=delete;
    uint64_t bytes() const { return used; }

    template<class Factory>
    bool publish(Resource<Handle> next,uint64_t bytes,Factory create) {
        if(next.version.device!=device || next.version.origin!=origin || !next.id.generation || !bytes || bytes>budget-used) return false;
        auto old=slots.find(next.id.slot);
        if(old!=slots.end()) {
            const auto& prev=old->second->resource;
            if(next.id.generation<prev.id.generation ||
               (next.id==prev.id && next.version.revision<=prev.version.revision)) return false;
        }
        auto allocation=create();
        if(!allocation) return false;
        // Stage the list node first. Splicing keeps iterators valid and
        // does not allocate after the publication point.
        Entries staged;
        staged.push_back({next,bytes,0,std::move(*allocation)});
        if(old==slots.end()) slots.emplace(next.id.slot,staged.begin());
        else {
            retired.splice(retired.end(),live,old->second);
            old->second=staged.begin();
        }
        live.splice(live.end(),staged);
        used+=bytes;
        return true;
    }
    const Allocation* use(Resource<Handle> key,uint64_t fence) {
        auto slot=slots.find(key.id.slot);
        if(slot==slots.end() || slot->second->resource!=key) return nullptr;
        auto& entry=*slot->second;
        entry.lastUse=std::max(fence,entry.lastUse);
        return &entry.allocation;
    }
    void complete(uint64_t fence) {
        retired.remove_if([&](const Entry& entry){
            if(entry.lastUse>fence) return false;
            used-=entry.bytes;
            return true;
        });
    }
};
}
