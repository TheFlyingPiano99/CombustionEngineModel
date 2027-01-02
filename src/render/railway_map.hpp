#pragma once
#include "railway/atlas.hpp"
#include <utility>
#include "ui/map_weather.hpp"

namespace SimulatorSandbox::inventory {
// Pick the symbols on the last printed sheet. A train can move between
// the press and release, and the paper itself moves in the wind.
class RailwayMap {
    struct Pin {
        Vector2 site,center;
        std::optional<std::uint64_t> service;
        std::string label;
    };
    std::vector<Pin> pins;
    std::optional<std::uint64_t> pressed;
    Vector2 start{},pointer{-1,-1};

    const Pin* hit(Vector2 point) const {
        for(auto it=pins.rbegin();it!=pins.rend();++it)
            if(Vector2Distance(point,it->center)<=19) return &*it;
        return nullptr;
    }
    static void symbol(Vector2 p,bool train,bool hover) {
        using namespace workshop_ui;
        constexpr Color cream{255,248,213,255},ink{49,42,33,255},teal{14,89,85,255},brick{148,57,38,255};
        const auto fill=train?teal:brick;
        circle(p,hover?22:20,ink);
        circle(p,hover?21:19,hover?Color{255,204,82,255}:cream);
        circle(p,17,fill);
        const auto box=[&](float x,float y,float w,float h,Color c){rectangle({p.x+x,p.y+y,w,h},c);};
        if(train) {
            // Side profile with cab window, chimney, boiler and driving wheels.
            box(-11,-9,10,14,cream);
            box(-12,-10,12,2,cream);
            box(-9,-7,6,5,fill);
            box(-2,-4,12,9,cream);
            box(5,-9,4,6,cream);
            box(4,-10,6,2,cream);
            box(-12,4,24,2,cream);
            for(float x:{-7.f,0.f,7.f}) {
                circle({p.x+x,p.y+7},3,cream);
                circle({p.x+x,p.y+7},1.4f,fill);
            }
        } else {
            // Gabled station hall and clock.
            triangle({p.x-13,p.y-3},{p.x,p.y-13},{p.x+13,p.y-3},cream);
            box(-10,-3,20,12,cream);
            box(-12,9,24,2,cream);
            for(float x:{-8.f,-2.f,4.f}) box(x,2,4,7,fill);
            circle({p.x,p.y-4},4,fill);
            line({p.x,p.y-7},{p.x,p.y-4},1.5f,cream);
            line({p.x,p.y-4},{p.x+2,p.y-3},1.5f,cream);
        }
    }
public:
    void cancel() {pressed.reset();pointer={-1,-1};}
    std::optional<std::uint64_t> controls(workshop_ui::Input& input,std::optional<Vector2> paper,
                                          Vector2 mouse) {
        if(!paper) {cancel();return {};}
        pointer=*paper;
        auto pin=hit(pointer);
        if(pin && pin->service) input.cursor=MOUSE_CURSOR_POINTING_HAND;
        if(input.clicked[0]) {
            start=mouse;
            pressed=pin?pin->service:std::nullopt;
        }
        if(input.wheel || Vector2Distance(mouse,start)>5) pressed.reset();
        if(input.buttons[0]) return {};
        const auto selected=std::exchange(pressed,std::nullopt);
        // At street zoom a moving engine may leave the cursor during a click.
        if(selected && std::ranges::any_of(pins,[&](auto& p){return p.service==selected;})) return selected;
        return {};
    }

    template<class Location> void draw(const world::chart::View& view,const trains::Atlas& atlas,
                                       bool weather,Location location) {
        using namespace workshop_ui;
        pins.clear();
        const auto panel=navigation::MapWeather::panelBounds(float(view.width));
        auto add=[&](Vector3 position,std::optional<std::uint64_t> id,const std::string& name){
            auto point=view.screen(world::chart::project(location(position)));
            Vector2 site{float(point.x),float(point.y)};
            if(site.x<0 || site.x>=view.width || site.y<48 || site.y>=view.height-54 ||
               (weather && CheckCollisionPointRec(site,panel))) return;
            Vector2 center{std::clamp(site.x,22.f,view.width-22.f),
                           std::clamp(site.y+(id?-30.f:30.f),70.f,view.height-76.f)};
            if(weather && center.x>panel.x-22 && center.y<panel.y+panel.height+22)
                center.y=panel.y+panel.height+22;
            // Keep nearby stations readable at district zoom. The leader
            // always ends at the actual geographic position.
            const float x=center.x;
            for(int i=1;i<=6 && std::ranges::any_of(pins,[&](auto& p){
                    return Vector2Distance(center,p.center)<42;});++i) {
                center.x=std::clamp(x+(i%2?42.f:-42.f)*((i+1)/2),22.f,view.width-22.f);
            }
            pins.push_back({site,center,id,name});
        };
        if(atlas.train) add(atlas.train->position,atlas.train->service,"CLICK TO FOLLOW TRAIN");
        if(atlas.stations) for(auto& stop:*atlas.stations) add(stop.position,{},stop.name);
        if(pins.empty()) return;
        // Station leaders and badges go underneath the train at a shared stop.
        if(atlas.train && pins.front().service) std::rotate(pins.begin(),pins.begin()+1,pins.end());
        auto hot=hit(pointer);
        constexpr Color ink{49,42,33,255},cream{255,248,213,255};
        scissor(0,48,view.width,view.height-102);
        for(auto& p:pins) {
            line(p.site,p.center,5,cream);
            line(p.site,p.center,2,ink);
            circle(p.site,4,ink);
            circle(p.site,2,cream);
        }
        for(auto& p:pins) symbol(p.center,p.service.has_value(),&p==hot);
        if(hot) {
            const auto label=hot->label.c_str();
            float width=std::min(view.width-8.f,textWidth(label,17)+20);
            float x=std::clamp(hot->center.x-width*.5f,4.f,view.width-width-4);
            float y=hot->center.y>108?hot->center.y-57:hot->center.y+26;
            rectangle({x,y,width,28},ink);
            text(label,{x+10,y+5},17,cream);
        }
        endScissor();
    }
};
}
