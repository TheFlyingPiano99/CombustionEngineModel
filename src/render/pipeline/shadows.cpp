#include "shadows.hpp"

namespace SimulatorSandbox::render {
bool Frustum::visible(const Rig& rig) const {
    const auto delta=Vector3Subtract(rig.center,eye);
    const auto z=Vector3DotProduct(delta,forward);
    const auto r=rig.radius+padding;
    // No opaque-depth test. Glass and particles alone may need this light.
    return z>=-r && std::abs(Vector3DotProduct(delta,right))<=z*tanX+r*std::hypot(1.f,tanX)
                 && std::abs(Vector3DotProduct(delta,up))<=z*tanY+r*std::hypot(1.f,tanY);
}

ShadowStats schedule(std::vector<Rig>& eligible,std::vector<Rig>& direct,ShadowBudget budget,
                     const Frustum* camera,std::span<const uint64_t> residents,ShadowStats stats) {
    auto score=[&](const Rig& r) {
        const float d2=camera ? Vector3DistanceSqr(r.center,camera->eye) : 0;
        const float area=r.radius*r.radius;
        const bool resident=std::find(residents.begin(),residents.end(),r.id)!=residents.end();
        return r.shadowStrength*(resident ? 1.1f : 1.f)*area/std::max({1.e-9f,area,d2});
    };
    if(camera) std::stable_sort(eligible.begin(),eligible.end(),[&](const Rig& a,const Rig& b){
        if(a.priority!=b.priority) return a.priority>b.priority;
        const auto x=score(a),y=score(b);
        if(x!=y) return x>y;
        return a.domain==b.domain ? a.id<b.id : a.domain<b.domain;
    });
    constexpr uint32_t large=Rig::side/2,small=large/2;
    size_t kept=0;
    bool halfFree=false;
    for(auto& rig:eligible) {
        if(!rig.count) continue;
        const bool paired=rig.lantern && halfFree;
        const bool missed=camera && !camera->visible(rig);
        uint32_t heads=0;
        for(uint32_t i=0;i<rig.count && i<rig.faces.size();++i) heads+=rig.faces[i].headlight;
        const uint64_t texels=uint64_t(heads)*large*large+uint64_t(rig.count-heads)*small*small;
        const auto layers=stats.layers+!paired;
        bool funded=false;
        if(missed) ++stats.missed;
        else if(rig.count>rig.faces.size() || heads>2 || (rig.lantern && (heads || rig.count!=6))) {
            ++stats.invalid; ++stats.denied;
        } else if(layers>budget.layers) { ++stats.layerLimit; ++stats.denied; }
        else if(layers*ShadowBudget::layerBytes>budget.bytes) { ++stats.byteLimit; ++stats.denied; }
        else funded=stats.charge(budget,rig.count,texels);
        if(!funded) {
            rig.shadowStrength=0;
            for(auto& beam:rig.faces) beam.shadowTile={};
            direct.push_back(rig);
            continue;
        }
        // Keep groups contiguous so one layer clear covers both lanterns.
        halfFree=rig.lantern && !paired;
        const float row=halfFree ? 0.f : float(large);
        uint32_t head=0,other=0;
        for(uint32_t i=0;i<rig.count;++i) {
            auto& beam=rig.faces[i];
            if(beam.headlight) beam.shadowTile={float(large*head++),0,large,float(layers-1)};
            else {
                beam.shadowTile={float(small*(other%4)),row+small*(other/4),small,float(layers-1)};
                ++other;
            }
        }
        stats.layers=layers;
        stats.texels+=texels;
        stats.faces+=rig.count;
        eligible[kept++]=rig;
    }
    eligible.resize(kept);
    return stats;
}
}
