#pragma once
#include "world/chart.hpp"
#include "delivery/client.hpp"
#include "ui/workshop_ui.hpp"

namespace SimulatorSandbox {

namespace inventory {
inline void deliveryMap(const world::chart::View& view,const delivery::State& state,
                        const std::vector<world::Geodetic>& route,delivery::Id carrier) {
    using namespace workshop_ui;
    auto project=[&](auto g) {
        auto p=view.screen(world::chart::project(g));
        return Vector2{float(p.x),float(p.y)};
    };
    constexpr Color ink{55,44,31,255},cream{255,249,210,255},red{178,57,38,255},green{11,99,86,255};
    scissor(0,48,view.width,view.height-102);
    float phase=0;
    for(size_t i=1;i<route.size();++i) {
        auto a=project(route[i-1]),b=project(route[i]);
        float len=Vector2Distance(a,b);
        if(len<=0 || len>view.scale()*.5) continue;
        if(std::max(a.x,b.x)>=0 && std::min(a.x,b.x)<view.width &&
           std::max(a.y,b.y)>=0 && std::min(a.y,b.y)<view.height) {
            for(float j=-phase;j<len;j+=22) if(j+14>0) {
                auto p=Vector2Lerp(a,b,std::max(0.f,j)/len),q=Vector2Lerp(a,b,std::min(j+14,len)/len);
                line(p,q,8,cream);
                line(p,q,5,red);
            }
        }
        phase=std::fmod(phase+len,22.f);
    }
    auto pin=[&](world::Geodetic site,Color c,const char* symbol,bool tracked) {
        auto p=project(site);
        if(p.x<0 || p.y<0 || p.x>view.width || p.y>view.height) return;
        auto at=Vector2{p.x,p.y-25};
        triangle(p,{p.x-11,p.y-20},{p.x+11,p.y-20},ink);
        circle(at,tracked?21:17,tracked?cream:ink);
        circle(at,15,c);
        text(symbol,{at.x-6,at.y-9},18,cream);
    };
    for(auto& [id,o]:state.jobs) if(o.attempt) {
        pin(state.client(o).home.site,o.crate?red:green,o.crate?"D":"P",state.tracked==id);
        if(o.crate && (!carrier || carrier!=o.cargo.carrier)) pin(o.cargo.site,ink,"C",false);
    }
    endScissor();
}
}

} // namespace SimulatorSandbox
