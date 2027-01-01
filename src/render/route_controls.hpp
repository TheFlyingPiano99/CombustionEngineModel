#pragma once
#include "render/route_capture.hpp"
#include "ui/rml_document.hpp"
#include <charconv>
#include <cstdio>

namespace SimulatorSandbox {

namespace route_inspection {
// One editor for all inspection views. A draft belongs to this panel,
// never to the worker or the displayed geometry.
struct PlacementPanel {
    ui::Document document{"routes.rml"};
    int editing=-1,invalidRow=-1;
    std::string draft;
    bool invalid=false,collapsed=false;
    void cancel() {editing=invalidRow=-1;draft.clear();invalid=false;}

    PlacementPanel() {
        document.repeat("parameter",controls.size());
        for(size_t i=0;i<controls.size();++i) {
            const auto id="name"+std::to_string(i);
            const auto label=std::string(controls[i].label)+" "+controls[i].unit;
            document.text(id,label);
            document.style(id,"long",label.size()>23);
        }
    }
    void layout(bool visible,float width,float height,Vector2 mouse) {
        document.show("placement",visible);
        document.show("editor",!collapsed);
        document.show("status",!collapsed);
        document.text("sign",collapsed?"+":"-");
        document.update(width,height,mouse);
    }
    static std::string number(double v) {
        char buf[32];
        std::snprintf(buf,sizeof buf,"%.7g",v);
        return buf;
    }
    bool commit(Scene& scene,int i,double value) {
        auto p=scene.routeParameters();
        p.*controls[i].field=value;
        if(!scene.setRouteParameters(p)) {invalid=true;invalidRow=i;return false;}
        cancel();
        return true;
    }
    bool input(Scene& scene,workshop_ui::Input& in,Vector2 mouse,float width,float height) {
        layout(true,width,height,mouse);
        const auto action=document.action();
        if(!action.empty()) in.cursor=MOUSE_CURSOR_POINTING_HAND;
        if(in.clicked[0]) {
            cancel();
            if(action.empty()) return false;
            if(action=="collapse") {collapsed=!collapsed;return true;}
            for(size_t i=0;i<controls.size();++i) {
                const auto suffix=std::to_string(i);
                if(action=="edit"+suffix) {editing=int(i);break;}
                const bool minus=action=="minus"+suffix;
                if(!minus && action!="plus"+suffix) continue;
                const auto& c=controls[i];
                const double value=scene.routeParameters().*c.field;
                const double next=value+(minus?-c.step:c.step);
                commit(scene,int(i),std::round(next*1e9)/1e9);
                break;
            }
            return true;
        }
        if(editing<0) return !action.empty() && in.buttons[0];
        if(in.pressed[GLFW_KEY_ESCAPE]) {cancel();return true;}
        if((in.pressed[GLFW_KEY_BACKSPACE] || in.repeated[GLFW_KEY_BACKSPACE]) && !draft.empty()) draft.pop_back();
        for(int ch:in.characters) if(ch>=32 && ch<127 && draft.size()<=12) draft+=char(ch);
        double value{};
        const auto end=draft.data()+draft.size();
        const auto result=std::from_chars(draft.data(),end,value);
        invalid=draft.empty() || draft.size()>12 || result.ec!=std::errc{} || result.ptr!=end ||
                draft.back()=='.' || !controls[editing].valid(value);
        invalidRow=invalid?editing:-1;
        if(!invalid && (in.pressed[GLFW_KEY_ENTER] || in.pressed[GLFW_KEY_KP_ENTER])) commit(scene,editing,value);
        return true;
    }
    // The streamed terrain atlas precedes all placement controls. In the
    // diagnostic views, name the later output that can reflect each edit.
    static const char* laterView(const Control& control,View view,bool atlas) {
        const auto field=control.field;
        if(field==&Parameters::boundary && view<View::fill) return leanCache?"3D":"Fill";
        if(field==&Parameters::corner && view<View::rounded) return "Rounded";
        if(field==&Parameters::transition && view<View::sharp) return leanCache?"Rounded":"Sharp";
        if(field==&Parameters::height && view<View::volumes) return leanCache?"Rounded":"Volumes";
        if(atlas) return leanCache?"Rounded":"Volumes";
        return nullptr;
    }
    void updateEditor(const Scene& scene,const Inspection& frame,View view) {
        const auto requested=scene.routeParameters();
        const auto stats=scene.routeStatistics();
        const auto* shown=frame.shownParameters();
        const bool atlas=bool(frame.curvePaint);
        const bool pending=!shown || std::ranges::any_of(controls,[&](const Control& c){
            return !laterView(c,view,atlas) && shown->*c.field!=requested.*c.field;
        });
        const char* status=atlas?"TERRAIN":!pending?"CURRENT":stats.deferred?"DEFERRED":stats.pending?"BUILDING":"WAITING";
        document.text("status",status);
        document.style("status","pending",pending && !atlas);
        for(size_t i=0;i<controls.size();++i) {
            const auto& c=controls[i];
            const auto suffix=std::to_string(i);
            const bool focus=int(i)==editing;
            const auto* later=laterView(c,view,atlas);
            const bool changed=!later && (!shown || shown->*c.field!=requested.*c.field);
            const auto value=focus?draft+"_":number(requested.*c.field);
            const auto active=later?std::string(later):shown?number(shown->*c.field):"--";
            document.style("parameter"+suffix,"editing",focus);
            document.text("requested"+suffix,value);
            document.style("requested"+suffix,"compact",value.size()>8);
            document.style("requested"+suffix,"invalid",int(i)==invalidRow);
            document.text("shown"+suffix,active);
            document.style("shown"+suffix,"compact",active.size()>8);
            document.style("shown"+suffix,"pending",changed);
        }
        const char* tip=editing>=0?"Enter applies the value. Esc cancels.":
            view<View::fill?"View names show where to check each change.":
            "Click a value to type, or use - and + to adjust.";
        if(invalid) {
            const auto field=controls[invalidRow].field;
            if(draft.size()>12) tip="Enter up to 12 characters.";
            else if(field==&Parameters::corner) tip="Enter a corner radius from 0 to 20 m.";
            else if(field==&Parameters::height) tip="Enter a positive height up to 1000 m.";
            else if(field==&Parameters::roadBank || field==&Parameters::railBank) tip="Enter zero or a positive bank limit.";
            else tip="Enter a positive number.";
        }
        document.text("tip",tip);
        document.style("tip","invalid",invalid);
    }
    void updateLegend(const Inspection& frame,View view) {
        const bool ready=frame.ready || captureState(view,frame.data)==CaptureState::ready;
        const char* labels[]{"","CURVES BEFORE CONTACTS","TESTED VOLUMES","SHARP OUTLINES",
                             "ROUNDED OUTLINES","TRIANGULATED FILL"};
        std::string title=labels[int(view)];
        if(ready && view==View::curves && !frame.data && !frame.curvePaint) title="TERRAIN CURVES";
        if(ready && view==View::volumes) {
            char height[32];
            std::snprintf(height,sizeof height," %.2f m",frame.volumeHeight());
            title+=height;
        }
        document.text("stage","F8  "+title);
        document.style("legend","unavailable",!ready);
        document.show("failure",!ready);
        if(!ready) {
            const auto* data=frame.data;
            document.text("availability",data?"UNAVAILABLE":"PENDING");
            document.text("reason",!data?"":data->reason.empty()?data->productFailure:data->reason);
        }
        document.show("modes",ready && (view==View::curves || view==View::volumes));
        document.show("contacts",ready && view==View::volumes);
        document.show("edges",ready && (view==View::sharp || view==View::rounded));
        document.show("faces",ready && view==View::fill);
    }
    void updateTiles(const TileMap& map,View view) {
        const bool uploads=view==View::uploads;
        const bool geometry=view==View::geometry || view==View::fill;
        document.text("tile-title",uploads?"GPU UPLOAD TILES":geometry?"GEOMETRY TILES":
                                   view==View::curves?"CURVE TILES":"OUTLINE TILES");
        constexpr const char* ids[]{"finished","waiting","processing","upstream"};
        constexpr const char* names[]{"FINISHED","WAITING","PROCESSING","UPSTREAM"};
        constexpr const char* gpuNames[]{"UPLOADED","AVAILABLE","UPLOADING"};
        document.show("upstream",!uploads);
        for(int i=0;i<(uploads?3:4);++i)
            document.text(ids[i],std::string(uploads?gpuNames[i]:names[i])+"  "+std::to_string(map.states[i].size()));
    }
    static void drawMap(const TileMap& map,Rectangle box) {
        constexpr Color colours[]={{85,222,151,255},{175,190,210,255},{255,175,54,255},{187,131,255,255}};
        const Vector2 centre{box.x+box.width/2,box.y+box.height/2};
        const float side=std::min(box.width,box.height);
        auto point=[&](Vector2 offset,float size,Color colour) {
            if(std::max(std::abs(offset.x),std::abs(offset.y))>.5f) return;
            workshop_ui::rectangle({centre.x+offset.x*side-size/2,centre.y+offset.y*side-size/2,size,size},colour);
        };
        for(auto p:map.hollow) {
            point(p,map.pointSize,{61,84,108,255});
            point(p,map.pointSize-2,{4,11,19,255});
        }
        for(size_t i=0;i<map.states.size();++i)
            for(auto p:map.states[i]) point(p,map.pointSize,colours[i]);
        for(auto p:map.refresh) point(p,3,colours[2]);
        workshop_ui::polygon(centre,4,3,0,WHITE);
        if(map.heading.x || map.heading.y)
            workshop_ui::line(centre,{centre.x+10*map.heading.x,centre.y+10*map.heading.y},1.5f,WHITE);
    }
    void draw(const Scene& scene,const Inspection& frame,View view,Vector2 mouse) {
        if(view==View::normal || !enabled(view)) return;
        const bool showEditor=!statusOnly(view);
        document.show("legend",showEditor);
        if(showEditor) {
            updateLegend(frame,view);
            if(!collapsed) updateEditor(scene,frame,view);
        }
        const auto map=scene.routeTiles(view,frame);
        document.show("tiles",map.pointSize>0);
        if(map.pointSize>0) updateTiles(map,view);
        layout(showEditor,float(workshop_ui::screenWidth()),float(workshop_ui::screenHeight()),mouse);
        document.render([&](const ui::Instrument& face) {
            if(face.id=="tile-map") drawMap(map,face.box);
        });
    }
};
}

} // namespace SimulatorSandbox
