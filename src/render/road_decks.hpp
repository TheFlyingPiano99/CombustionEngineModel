#pragma once
#include "render/road_plan.hpp"
#include <span>

namespace SimulatorSandbox {

namespace roads {
// Subtract actual deck intervals from the source ways, not from a set
// of road samples at an unrelated pitch. Ring planes are shared by both
// adjacent bays, even through a bend or a reversed approach.
struct DeckIndex {
    using Strip=bridge_layout::Strip;
    using Ring=bridge_layout::Ring;
    struct Entry { Strip strip; int seen=-1; };
    std::vector<Entry> spans;
    std::unordered_multimap<uint64_t,int> cells;
    int serial=0;

    // Clip against every deck, even when its approach was discarded.
    // Only the bridge planner knows which ends reached a road.
    DeckIndex(std::span<const Strip> decks,Vector2 centre,float reach) {
        for(const auto& s:decks) {
            if(Vector2Distance(centre,s.a.p)>reach+20+Vector2Distance(s.a.p,s.b.p)) continue;
            const auto lo=Vector2Min(s.a.p,s.b.p),hi=Vector2Max(s.a.p,s.b.p);
            for(int y=Network::cell(lo.y-4);y<=Network::cell(hi.y+4);++y)
                for(int x=Network::cell(lo.x-4);x<=Network::cell(hi.x+4);++x)
                    cells.emplace(Network::key(x,y),int(spans.size()));
            spans.push_back({s});
        }
    }

    void add(Plan& plan,Vector2 a,Vector2 b,float half,int layer,bool soft,bool seamA,bool seamB) {
        const auto axis=direction(a,b);
        const float length=Vector2Distance(a,b);
        if(length<.05f) return;
        ++serial;
        std::vector<std::pair<float,float>> covered;
        const auto lo=Vector2Min(a,b),hi=Vector2Max(a,b);
        if(!cells.empty())
        for(int y=Network::cell(lo.y);y<=Network::cell(hi.y);++y)
            for(int x=Network::cell(lo.x);x<=Network::cell(hi.x);++x) {
                auto [it,stop]=cells.equal_range(Network::key(x,y));
                for(;it!=stop;++it) {
                    auto& entry=spans[it->second];
                    if(entry.seen==serial) continue;
                    entry.seen=serial;
                    const auto& s=entry.strip;
                    const auto mid=Vector2Lerp(s.a.p,s.b.p,.5f);
                    if(std::abs(cross(axis,Vector2Subtract(mid,a)))>std::min(3.5f,.8f*half) ||
                       std::abs(dot(axis,direction(s.a.p,s.b.p)))<.78f) continue;
                    const auto plane=[&](const Ring& r) {
                        const float cosine=dot(axis,r.forward);
                        return std::abs(cosine)>.5f ? dot(Vector2Subtract(r.p,a),r.forward)/cosine :
                                                       dot(Vector2Subtract(r.p,a),axis);
                    };
                    const float t=plane(s.a),u=plane(s.b);
                    const float begin=std::max(0.f,std::min(t,u)),end=std::min(length,std::max(t,u));
                    if(begin<end) covered.emplace_back(begin,end);
                }
            }
        std::ranges::sort(covered);
        float start=0;
        const auto dry=[&](float end) {
            if(end-start<.1f) return;
            plan.add(start==0 ? a : Vector2Add(a,Vector2Scale(axis,start)),
                     end==length ? b : Vector2Add(a,Vector2Scale(axis,end)),
                     half,layer==std::numeric_limits<int>::max() && !covered.empty() ? 0 : layer,
                     soft,start==0 && seamA,end==length && seamB);
        };
        for(auto [begin,end]:covered) {
            dry(begin);
            start=std::max(start,end);
        }
        dry(length);
    }
};
} // namespace roads

} // namespace SimulatorSandbox
