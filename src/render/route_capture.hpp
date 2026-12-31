#pragma once
#include "render/route_inspection.hpp"
#include "render/route_draw.hpp"
#include "render/engine_scene.hpp"

namespace route_draw {struct Product;}
namespace route_inspection {
// Eight fitted corners preserve the four independently seated sections
// of each sleeper, including non-planar and banked rail seats.
struct Prism {
    std::array<Vector3,8> corners;
    Vector4 material;
};
static_assert(sizeof(Prism)==112);
struct Snapshot {
    Parameters parameters;
    double radius=0;
    bool cell=false;
    XY centre{};
    std::shared_ptr<const std::vector<Curve>> curves;
    Sweep tested{};
    std::vector<Group> groups;
    std::vector<Mode> modes;
    std::vector<std::uint8_t> buried;
    Lines sharp,rounded;
    route_draw::Drawing<EngineSceneVertex> drawing;
    std::shared_ptr<const route_draw::Product> product;
    bool emptyWindow=false;
    std::shared_ptr<const traffic::Roads> districtOnly;
    bridge_layout::RoadPaintWindow districtPaint{};
    // Large streaming windows keep the product's compact prisms and
    // facets. Expand only the selected disk on the Vulkan upload thread.
    bool compactDetails=false;
    std::vector<Prism> prisms;
    std::unordered_map<uint64_t,std::vector<uint32_t>> railCells,barrierCells;
    std::vector<EngineSceneVertex> details;
    // Occupied 100 m geometry tiles, sealed with the full CPU triangulation.
    std::map<XY,std::vector<uint32_t>> geometryTiles;
    // Scene-unit elevation bounds for the far-plane test. Compute here on
    // the geometry worker, never by scanning a mesh on the render thread.
    float bottom=std::numeric_limits<float>::max(),top=std::numeric_limits<float>::lowest();
    void measureHeight() {
        const auto add=[&](Vector3 p){bottom=std::min(bottom,p.z);top=std::max(top,p.z);};
        for(const auto& v:drawing.vertices) add(v.position);
        for(const auto& v:details) add(v.position);
        for(const auto& prism:prisms) for(auto p:prism.corners) add(p);
    }
    std::string productFailure;
    std::string reason;
    bool available(View view) const {
        switch(view) {
        case View::geometry: case View::uploads: return bool(product);
        case View::curves: if(curves) return !curves->empty();
            [[fallthrough]];
        case View::volumes: return !tested.sections.empty();
        case View::sharp: return !sharp.empty();
        case View::rounded: return !rounded.empty();
        case View::fill: return !drawing.indices.empty();
        default: return false;
        }
    }
};
// Frame-local. The worker seals fields in view order. Only read the
// requested view and parameters until the full snapshot is published.
struct Preloads;
// Each cell has one owner for this frame. Packed snapshots keep their
// original indices, including for independently published worker cells.
struct FillTile {
    const Snapshot* snapshot=nullptr;
    std::span<const uint32_t> offsets;
    void visit(const auto& emit) const {
        if(snapshot) for(auto i:offsets) emit(snapshot->drawing.triangle(i));
    }
};
struct Inspection {
    const Snapshot* data=nullptr;
    const bridge_layout::RoadPaintWindow* coverage=nullptr;
    std::span<const Curve> elevated{};
    bool ready=false;
    const Preloads* wide=nullptr;
    XY centre{};
    // Pin the exact worker output for both atlas upload and inspection.
    std::shared_ptr<const bridge_layout::RoadPaintWindow> curvePaint;
    std::shared_ptr<const Lines> outlines;
    double outlineRadius=0;
    std::map<XY,FillTile> fill;
    std::map<XY,TileState> uploads;
    std::vector<std::shared_ptr<const Snapshot>> pins;
    // Streamed outlines own their lines separately from the mesh snapshot.
    std::optional<Parameters> outlineParameters;
    const Parameters* shownParameters() const {
        if(outlineParameters) return &*outlineParameters;
        return data ? &data->parameters : nullptr;
    }
    void include(const std::shared_ptr<const Snapshot>& source) {
        if(source) {
            pins.push_back(source);
            include(source.get());
        }
    }
    void include(const Snapshot* source) {
        if(!source) return;
        for(const auto& [cell,offsets]:source->geometryTiles)
            if(!offsets.empty()) fill.try_emplace(cell,FillTile{source,offsets});
    }
};
void displayPreloads(const Inspection&,View,const Camera&);
void packDetails(Snapshot&);
void selectDetails(const Snapshot&,std::vector<EngineSceneVertex>&,Vector2 eye,float reach);
constexpr View next(View view) {
    do {
        view=view==View::uploads?View::normal:View(int(view)+1);
    } while(!enabled(view));
    return view;
}
enum class CaptureState { off,pending,unavailable,ready };
inline CaptureState captureState(View view,const Snapshot* data) {
    if(view==View::normal) return CaptureState::off;
    if(!data) return CaptureState::pending;
    return data->available(view)?CaptureState::ready:CaptureState::unavailable;
}
inline void display(View view,const Snapshot* data,const Camera& camera) {
    if(!enabled(view) || statusOnly(view)) return;
    const auto state=captureState(view,data);
    if(state==CaptureState::off) return;
    if(state!=CaptureState::ready) {
        const float x=std::max(8.f,float(camera.width)-390);
        const char* labels[]{"","CURVES BEFORE CONTACTS","TESTED VOLUMES","SHARP OUTLINES","ROUNDED OUTLINES","TRIANGULATED FILL"};
        workshop_ui::rectangle({x,58,378,84},{10,19,30,215});
        workshop_ui::text(labels[int(view)],{x+12,67},16,{243,248,255,255});
        workshop_ui::text(state==CaptureState::pending?"F8  PENDING":"F8  UNAVAILABLE",{x+12,92},14,hit);
        if(data) workshop_ui::text((data->reason.empty()?data->productFailure:data->reason).c_str(),{x+12,115},12,road);
        return;
    }
    if(view==View::curves && data->curves) {
        for(const auto& curve:*data->curves)
            for(size_t i=1;i<curve.stations.size();++i)
                camera.edge(curve.stations[i-1].position,curve.stations[i].position,
                            curve.source.mode==Mode::road?road:rail,2.f);
        curveLegend(camera);
    } else if(view==View::curves) drawCurves(data->tested,data->modes,camera);
    else if(view==View::volumes) testedVolumes(data->tested,data->groups,data->modes,camera,data->buried);
    else if(view==View::fill) drawFill(data->drawing,camera);
    else drawOutline(view==View::sharp?data->sharp:data->rounded,view,camera);
}
inline void display(View view,const Inspection& frame,const Camera& camera) {
    if(!enabled(view) || statusOnly(view)) return;
    if(view==View::fill && !frame.fill.empty()) {
        drawFaces([&](auto emit){
            for(const auto& [cell,tile]:frame.fill) tile.visit(emit);
        },camera);
        return;
    }
    if(view==View::curves && frame.curvePaint) {
        // The terrain shader draws both modes from the uncut curve atlas.
        curveLegend(camera);
        return;
    }
    if(frame.wide) {
        displayPreloads(frame,view,camera);
        if(frame.outlines || (!frame.data && frame.ready)) return;
    }
    if(view==View::curves && frame.ready && (!frame.data || !frame.elevated.empty())) {
        for(const auto& curve:frame.elevated)
            for(size_t i=1;i<curve.stations.size();++i)
                camera.edge(curve.stations[i-1].position,curve.stations[i].position,
                            curve.source.mode==Mode::road?road:rail,2.f);
        curveLegend(camera,!frame.data);
    } else display(view,frame.data,camera);
}
}
