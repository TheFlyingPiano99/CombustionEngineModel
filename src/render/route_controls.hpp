#pragma once
#include "render/route_capture.hpp"
#include <charconv>

namespace route_inspection {
// One editor for all inspection views. A draft belongs to this panel,
// never to the worker or the displayed geometry.
struct PlacementPanel {
    static constexpr float left=14,top=64,row=29,first=top+62,width=417;
    int editing=-1,invalidRow=-1;
    std::string draft;
    bool invalid=false,collapsed=false;
    void cancel() {editing=invalidRow=-1;draft.clear();invalid=false;}

    static std::string number(double v) {
        char buf[32];
        std::snprintf(buf,sizeof buf,"%.7g",v);
        return buf;
    }
    bool commit(EngineScene& scene,int i,double value) {
        auto p=scene.routeParameters();
        p.*controls[i].field=value;
        if(!scene.setRouteParameters(p)) {invalid=true;invalidRow=i;return false;}
        cancel();
        return true;
    }
    bool input(EngineScene& scene,workshop_ui::Input& in,Vector2 mouse) {
        const float x=mouse.x-left,y=mouse.y-first;
        const bool over=x>=0 && x<width && mouse.y>=top &&
            mouse.y<(collapsed?top+30:first+row*controls.size()+33);
        if(over) in.cursor=MOUSE_CURSOR_POINTING_HAND;
        if(in.clicked[0]) {
            cancel();
            if(!over) return false;
            if(mouse.y<top+30) {collapsed=!collapsed;return true;}
            if(y>=0 && y<row*controls.size()) {
                const int i=int(y/row);
                const auto& c=controls[i];
                const double value=scene.routeParameters().*c.field;
                if((x>=182 && x<209) || (x>=291 && x<318)) {
                    const double next=value+(x<209?-c.step:c.step);
                    commit(scene,i,std::round(next*1e9)/1e9);
                } else editing=i;
            }
            return true;
        }
        if(editing<0) return over && in.buttons[0];
        if(in.pressed[KEY_ESCAPE]) {cancel();return true;}
        if((in.pressed[KEY_BACKSPACE] || in.repeated[KEY_BACKSPACE]) && !draft.empty()) draft.pop_back();
        for(int ch:in.characters) if(ch>=32 && ch<127 && draft.size()<=12) draft+=char(ch);
        double value{};
        const auto end=draft.data()+draft.size();
        const auto result=std::from_chars(draft.data(),end,value);
        invalid=draft.empty() || draft.size()>12 || result.ec!=std::errc{} || result.ptr!=end ||
                draft.back()=='.' || !controls[editing].valid(value);
        invalidRow=invalid?editing:-1;
        if(!invalid && (in.pressed[KEY_ENTER] || in.pressed[KEY_KP_ENTER])) commit(scene,editing,value);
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
    void draw(const EngineScene& scene,const Inspection& frame,View view) const {
        using workshop_ui::rectangle;
        using workshop_ui::text;
        constexpr Color white{238,244,249,255},muted{169,192,209,255},bg{10,19,30,235};
        rectangle({left,top,width,collapsed?30.f:62+row*controls.size()+33},bg);
        text(collapsed?"+  PLACEMENT":"-  PLACEMENT",{left+10,top+8},15,white);
        if(collapsed) return;
        const auto requested=scene.routeParameters();
        const auto stats=scene.routeStatistics();
        const auto* shown=frame.shownParameters();
        const bool atlas=bool(frame.curvePaint);
        const bool pending=!shown || std::ranges::any_of(controls,[&](const Control& c){
            return !laterView(c,view,atlas) && shown->*c.field!=requested.*c.field;
        });
        const char* status=atlas?"TERRAIN":!pending?"CURRENT":stats.deferred?"DEFERRED":stats.pending?"BUILDING":"WAITING";
        text(status,{left+314,top+8},13,pending && !atlas?hit:road);
        text("STEP / PARAMETER",{left+10,top+39},12,muted);
        text("REQUESTED",{left+212,top+39},12,muted);
        text("SHOWN",{left+334,top+39},12,muted);
        for(size_t i=0;i<controls.size();++i) {
            const auto& c=controls[i];
            const float y=first+row*i;
            const bool focus=int(i)==editing;
            const auto* later=laterView(c,view,atlas);
            const bool changed=!later && (!shown || shown->*c.field!=requested.*c.field);
            const auto value=focus?draft+"_":number(requested.*c.field);
            const auto label=std::string(c.label)+" "+c.unit;
            if(focus || i%2==0) rectangle({left+4,y,width-8,row-1},focus?Color{38,69,89,255}:Color{22,36,51,255});
            text(label.c_str(),{left+10,y+8},label.size()>23?11:12,white);
            text("-",{left+190,y+5},18,road);
            text(value.c_str(),{left+213,y+7},value.size()>8?10:14,int(i)==invalidRow?hit:white);
            text("+",{left+298,y+5},18,road);
            const auto active=later?std::string(later):shown?number(shown->*c.field):"--";
            text(active.c_str(),{left+334,y+7},active.size()>8?10:14,changed?hit:muted);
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
        text(tip,{left+10,first+row*controls.size()+9},12,invalid?hit:muted);
    }
};
}
