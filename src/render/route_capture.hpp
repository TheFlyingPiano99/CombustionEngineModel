#pragma once
#include "render/route_inspection.hpp"
#include "render/route_draw.hpp"
#include "render/engine_scene.hpp"

namespace route_draw {struct Product;}
namespace route_inspection {
struct Snapshot {
    Parameters parameters;
    Sweep tested{};
    std::vector<Group> groups;
    std::vector<Mode> modes;
    std::vector<std::uint8_t> buried;
    Lines sharp,rounded;
    route_draw::Drawing<EngineSceneVertex> drawing;
    std::shared_ptr<const route_draw::Product> product;
    bool emptyWindow=false;
    std::vector<EngineSceneVertex> details;
    std::string productFailure;
    std::string reason;
    bool available(View view) const {
        switch(view) {
        case View::volumes: return !tested.sections.empty();
        case View::sharp: return !sharp.empty();
        case View::rounded: return !rounded.empty();
        case View::fill: return !drawing.indices.empty();
        default: return false;
        }
    }
};
constexpr View next(View view) {
    return view==View::fill?View::normal:View(int(view)+1);
}
inline void display(View view,const Snapshot* data,const Camera& camera) {
    if(view==View::normal) return;
    if(!data || !data->available(view)) {
        const float x=std::max(8.f,float(camera.width)-390);
        const char* labels[]{"","TESTED VOLUMES","SHARP OUTLINES","ROUNDED OUTLINES","TRIANGULATED FILL"};
        workshop_ui::rectangle({x,58,378,84},{10,19,30,215});
        workshop_ui::text(labels[int(view)],{x+12,67},16,{243,248,255,255});
        workshop_ui::text(data?"F8  UNAVAILABLE":"F8  PENDING",{x+12,92},14,hit);
        if(data) workshop_ui::text(data->reason.c_str(),{x+12,115},12,road);
        return;
    }
    if(view==View::volumes) testedVolumes(data->tested,data->groups,data->modes,camera,data->buried);
    else if(view==View::fill) drawFill(data->drawing,camera);
    else drawOutline(view==View::sharp?data->sharp:data->rounded,view,camera);
}
}
