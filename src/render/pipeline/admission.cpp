#include "admission.hpp"
#include <tuple>

namespace SimulatorSandbox::render {
namespace {
bool finite(Vector3 a) { return std::isfinite(a.x) && std::isfinite(a.y) && std::isfinite(a.z); }
bool valid(const Point& p) {
    return finite(p.position) && finite(p.color) && p.range>0 && std::isfinite(7*p.range);
}
bool valid(const Rig& r,float unit) {
    if(!r.count || r.count>r.faces.size() || !finite(r.center) || !(r.radius>0) ||
       !std::isfinite(r.radius) || !std::isfinite(r.shadowStrength)) return false;
    for(uint32_t i=0;i<r.count;++i) {
        const auto& b=r.faces[i];
        if(!finite(b.position) || !finite(b.axis) || !finite(b.up) || !finite(b.color) ||
           !(b.near_m>0 && b.reach>b.near_m*unit && std::isfinite(b.reach)) ||
           !(b.halfAngle>0 && b.halfAngle<PI/2) ||
           !(Vector3LengthSqr(Vector3CrossProduct(b.axis,b.up))>1.e-8f)) return false;
    }
    return true;
}
}
Admission admit(std::vector<Rig>& eligible,std::vector<Rig>& direct,Point& lamp,std::vector<Point>& flames,
                Vector3 eye,float unit,uint32_t width,uint32_t height,Limits limits) {
    using namespace forward_plus;
    Admission result;
    const Grid grid(width,height,1);
    constexpr uint64_t cloudBytes=cloudSamples*sizeof(uint32_t);
    const uint64_t maskBytes=std::min<uint64_t>(UINT32_MAX,limits.maskBytes);
    const uint64_t blockBytes=uint64_t(grid.slabs())*Grid::words*sizeof(uint32_t);
    const bool dispatch=width && height && grid.slabs()+cloudSamples/32<=limits.groupsX;
    const uint64_t blocks=dispatch && maskBytes>=cloudBytes ?
        std::min<uint64_t>(limits.groupsY,(maskBytes-cloudBytes)/blockBytes) : 0;
    const uint64_t maxSources=std::min({blocks*Grid::blockSize,limits.sourceBytes/sizeof(Light),
                                       uint64_t(UINT32_MAX-Grid::blockSize)});
    const uint64_t maxRigs=std::min<uint64_t>(limits.rigBytes/sizeof(VehicleUniform),UINT32_MAX/8);
    if(!valid(lamp) || Vector3LengthSqr(lamp.color)>0) {
        ++result.submitted;
        if(!valid(lamp)) {lamp={};++result.invalid;}
        else if(!maxSources) {lamp={};++result.capacity;}
        else ++result.admitted;
    }
    const auto count=[](const Rig& r){return r.lantern ? 1u : r.count;};
    for(auto* group:{&eligible,&direct}) {
        std::erase_if(*group,[&](const Rig& r) {
            result.submitted+=count(r);
            if(valid(r,unit)) return false;
            result.invalid+=count(r);
            return true;
        });
    }
    result.submitted+=flames.size();
    result.invalid+=std::erase_if(flames,[](const Point& p){return !valid(p);});
    // Usual case preserves extraction order and needs no ranking allocations.
    if(result.submitted-result.invalid<=maxSources && eligible.size()+direct.size()<=maxRigs) {
        result.admitted=uint32_t(result.submitted-result.invalid);
        result.rigs=uint32_t(eligible.size()+direct.size());
        return result;
    }
    struct Candidate {
        uint32_t priority;
        double influence;
        uint64_t id;
        size_t index;
        unsigned group;
    };
    std::vector<Candidate> items;
    std::array<std::vector<bool>,3> keep;
    auto influence=[&](Vector3 p,float radius) {
        return double(radius)*radius/std::max(1.e-9,double(Vector3DistanceSqr(eye,p)));
    };
    const std::array groups{&eligible,&direct};
    for(unsigned g=0;g<2;++g) {
        const auto& rigs=*groups[g];
        keep[g].resize(rigs.size());
        for(size_t i=0;i<rigs.size();++i) {
            const auto& r=rigs[i];
            items.push_back({r.priority,influence(r.center,r.radius),r.id,i,g});
        }
    }
    keep[2].resize(flames.size());
    for(size_t i=0;i<flames.size();++i) {
        const auto& p=flames[i];
        items.push_back({0,influence(p.position,p.range),p.id,i,2});
    }
    std::sort(items.begin(),items.end(),[&](const Candidate& a,const Candidate& b){
        if(a.priority!=b.priority) return a.priority>b.priority;
        if(a.influence!=b.influence) return a.influence>b.influence;
        if(a.id!=b.id || a.group!=b.group) return std::tie(a.id,a.group)<std::tie(b.id,b.group);
        if(a.group!=2) {
            const auto& group=*groups[a.group];
            return std::tie(group[a.index].domain,a.index)<std::tie(group[b.index].domain,b.index);
        }
        const auto key=[](const Point& p) {
            return std::tuple(p.position.x,p.position.y,p.position.z,p.color.x,p.color.y,p.color.z,p.range);
        };
        return key(flames[a.index])<key(flames[b.index]);
    });
    for(const auto& item:items) {
        const bool rig=item.group!=2;
        const auto n=rig ? count((*groups[item.group])[item.index]) : 1u;
        if(n>maxSources-result.admitted || (rig && result.rigs==maxRigs)) result.capacity+=n;
        else {
            keep[item.group][item.index]=true;
            result.admitted+=n;
            result.rigs+=rig;
        }
    }
    auto compact=[&](auto& list,unsigned g) {
        size_t out=0;
        for(size_t i=0;i<list.size();++i) if(keep[g][i]) list[out++]=list[i];
        list.resize(out);
    };
    compact(eligible,0);
    compact(direct,1);
    compact(flames,2);
    return result;
}
}
