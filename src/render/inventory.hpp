#pragma once

#include "ui/workshop_ui.hpp"
#include "workshop/paper_chart.hpp"
#include <algorithm>
#include <cstdint>
#include <optional>
#include <vector>

namespace inventory {

enum class Item { compass, map, bible };

struct Pose {
    Vector2 center;  // canvas coordinates, down positive
    float scale;     // pixels per model unit
    float depth=0;   // reversed-Z bias for objects on the ring
};

class Carousel {
    std::vector<Item> items{Item::compass,Item::map,Item::bible};
    int target=0;
    float remaining=0;
    bool use=false;

    int slot(Item item) const {
        return int(std::ranges::find(items,item)-items.begin());
    }
    void settle(int index) {
        target=index;
        remaining=0;
        use=false;
    }
public:
    bool open=false;

    bool contains(Item item) const { return slot(item)<int(items.size()); }
    bool canRotate() const { return items.size()>1; }

    void setAvailable(Item item,bool available) {
        if(contains(item)==available) return;
        const auto front=nearest();
        if(available) items.push_back(item);
        else std::erase(items,item);
        // Never redirect a queued Enter to a different item after removal.
        settle(front && contains(*front) ? slot(*front) : 0);
    }

    std::optional<Item> nearest() const {
        const int count=int(items.size());
        if(!count) return {};
        return items[(target-int(std::round(remaining))%count+count)%count];
    }

    const char* navigationHint() const {
        if(contains(Item::map))
            return contains(Item::compass) ? "TAB INVENTORY   M MAP   N COMPASS" : "TAB INVENTORY   M MAP";
        return contains(Item::compass) ? "TAB INVENTORY   N COMPASS" : "TAB INVENTORY";
    }

    std::optional<Item> controls(const workshop_ui::Input& input,bool shortcuts=false) {
        if(input.pressed[KEY_ESCAPE] || input.pressed[KEY_TAB]) {
            if(const auto front=nearest()) settle(slot(*front));
            open=false;
            return {};
        }
        // A shortcut selects a carried item, not an independent navigation
        // tool. Keep the same front item on the next visit to the ring.
        if(shortcuts && !input.escapeReserved) {
            for(const auto item:items) {
                if(!((item==Item::map && input.pressed[KEY_M]) ||
                     (item==Item::compass && input.pressed[KEY_N]))) continue;
                settle(slot(item));
                open=false;
                return item;
            }
        }
        const int count=int(items.size());
        if(!open || !count) return {};
        if(!use) {
            const int direction=int(input.pressed[KEY_D] || input.pressed[KEY_RIGHT])
                               -int(input.pressed[KEY_A] || input.pressed[KEY_LEFT]);
            if(direction && count>1) {
                target=(target+direction+count)%count;
                remaining+=direction;
            }
            use=input.pressed[KEY_ENTER] || input.pressed[KEY_KP_ENTER];
        }
        // Ease into each detent, preserving the direction even with two
        // items. A quick turn + Enter uses the item once it arrives in front.
        const float amount=std::clamp(input.seconds,0.f,.1f)*(1.75f+6.f*std::abs(remaining));
        remaining-=std::clamp(remaining,-amount,amount);
        if(use && remaining==0) {
            open=use=false;
            return nearest();
        }
        return {};
    }

    static Vector2 onRing(float angle,float w,float h) {
        return {w*.5f+std::min(.34f*w,.54f*h)*std::sin(angle),h*(.45f+.198f*std::cos(angle))};
    }
    Pose pose(Item item,float w,float h) const {
        const int index=slot(item), count=int(items.size());
        if(index==count) return {};
        const float angle=(index-target+remaining)*(2*PI/count);
        const float front=std::cos(angle);
        const float radius=std::min(w,h)*(.097f+.027f*front);
        return {onRing(angle,w,h),item==Item::compass ? radius : radius*2.35f/workshop::PaperChart::height,
                .14f*front};
    }
};

// Keep the sheet aspect fixed even on tall or ultrawide displays. Picking
// inverts the very same orthographic projection and triangulation as the GPU.
struct ChartView {
    using Paper=workshop::PaperChart;
    static constexpr float width=1440, height=900;
    Pose pose;
    ChartView(const Paper& paper,float w,float h) {
        pose.scale=std::min(.92f*w/Paper::width,.81f*h/Paper::height);
        pose.center={.5f*w,h*std::lerp(1.47f,.46f,paper.lift())};
    }

    std::optional<Vector2> pick(const Paper& paper,Vector2 mouse) const {
        const Vector2 p{(mouse.x-pose.center.x)/pose.scale,(pose.center.y-mouse.y)/pose.scale};
        const auto cross=[](Vector3 a,Vector3 b) { return a.x*b.y-a.y*b.x; };
        float depth=-1;
        std::optional<Vector2> hit;
        Paper::triangles([&](int a,int b,int c) {
            const auto o=paper.point(a);
            const auto u=Vector3Subtract(paper.point(b),o), v=Vector3Subtract(paper.point(c),o);
            const Vector3 d{p.x-o.x,p.y-o.y,0};
            const float det=cross(u,v);
            if(std::abs(det)<1e-10f) return;
            const float s=cross(d,v)/det, t=cross(u,d)/det;
            if(s<0 || t<0 || s+t>1) return;
            const float z=o.z+s*u.z+t*v.z;
            if(z<=depth) return;
            depth=z;
            const auto x=Paper::uv(a), y=Paper::uv(b), f=Paper::uv(c);
            hit=Vector2{width*((1-s-t)*x.x+s*y.x+t*f.x),height*((1-s-t)*x.y+s*y.y+t*f.y)};
        });
        return hit;
    }

    static void mesh(const Paper& paper,std::vector<workshop_ui::Vertex>& out) {
        out.clear();
        out.reserve(6*Paper::rows*Paper::cols);
        Paper::triangles([&](int a,int b,int c) {
            for(int i:{a,b,c}) {
                const auto p=Paper::uv(i);
                const unsigned u=unsigned(p.x*65535+.5f),v=unsigned(p.y*65535+.5f);
                out.push_back({paper.point(i),{uint8_t(u>>8),uint8_t(u),uint8_t(v>>8),uint8_t(v)}});
            }
        });
    }
};

inline void drawBackdrop(bool map,float w,float h) {
    using namespace workshop_ui;
    rectangle({0,0,w,h},{9,23,29,static_cast<unsigned char>(map ? 135 : 190)});
    if(map) return;
    auto prev=Carousel::onRing(0,w,h);
    for(int i=1;i<=128;++i) {
        const auto p=Carousel::onRing(i*(2*PI/128),w,h);
        line(prev,p,1.8f,{246,203,129,160});
        if(i%8==0) polygon(p,4,4,0,{252,198,112,255});
        prev=p;
    }
}

inline void drawInventoryHints(const Carousel& ring,bool map,float w,float h) {
    using namespace workshop_ui;
    constexpr Color gold{252,198,112,255}, ivory{255,249,221,255};
    const auto label=[&](const char* s,float y,float size,Color color) {
        const float x=(w-textWidth(s,size))*.5f;
        text(s,{x+1.5f,y+2},size,{16,26,29,235});
        text(s,{x,y},size,color);
    };
    if(map) {
        label("DRAG / ARROWS   PAN      WHEEL / +/-   ZOOM      HOME   FOLLOW      M / TAB / ESC   STOW",h*.902f,16,ivory);
        label("W   WEATHER      1   CLOUDS      2   WIND      3   TEMPERATURE      4   PRECIPITATION",h*.947f,16,gold);
        return;
    }
    label("I N V E N T O R Y",h*.085f,23,ivory);
    const auto selected=ring.nearest();
    if(!selected) {
        label("EMPTY",h*.45f,26,gold);
        label("TAB / ESC   CLOSE",h*.914f,17,ivory);
        return;
    }
    const float x=w*.5f,y=h*.807f;
    triangle({x-8,y},{x,y-9},{x+8,y},gold);
    label(selected==Item::compass ? "POCKET COMPASS" : selected==Item::map ? "FOLDING MAP" : "BIBLE",h*.837f,26,gold);
    label(ring.canRotate()
          ? "A / LEFT   PREVIOUS       D / RIGHT   NEXT       ENTER   USE       TAB / ESC   CLOSE"
          : "ENTER   USE       TAB / ESC   CLOSE",h*.914f,17,ivory);
}
} // namespace inventory
