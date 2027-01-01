#pragma once

#include "ui/workshop_ui.hpp"
#include "render/inventory_paint.hpp"
#include "workshop/paper_chart.hpp"
#include <algorithm>
#include <cstdint>
#include <optional>
#include <span>
#include <vector>

namespace SimulatorSandbox {

namespace inventory {

struct Item {
    enum Kind { compass,map,bible,contract } kind;
    std::uint64_t id;
    constexpr Item(Kind k,std::uint64_t paper=0):kind(k),id(paper) {}
    bool operator==(const Item&) const=default;
};

// The inspection camera looks down -Z. World-space directions follow the
// final camera basis, including the roll of the launch, not the item pose.
inline Vector3 inView(Vector3 v,Vector3 right,Vector3 up,Vector3 forward) {
    return {Vector3DotProduct(v,right),Vector3DotProduct(v,up),-Vector3DotProduct(v,forward)};
}

inline Vector4 viewLight(Vector3 direction,Vector3 direct,Vector3 right,Vector3 up,Vector3 forward) {
    const auto l=inView(direction,right,up,forward);
    // Compress the daylight / moonlight range for inspection. No beam
    // means no specular highlight or needle shadow, just the diffuse fill.
    const float strength=std::max({direct.x,direct.y,direct.z});
    return {l.x,l.y,l.z,strength/(strength+.035f)};
}

struct Pose {
    Vector2 center;  // canvas coordinates, down positive
    float scale;     // pixels per model unit
    float depth=0;   // reversed-Z bias for objects on the ring
};

// Pick the visible triangles, including the compass bow and folded edges.
// Invert the inspection camera's orthographic placement and use its reversed Z.
struct Picker {
    Vector2 mouse;
    std::optional<Item> hit{};
    float depth=-1;

    template<class V> void test(Item item,Pose pose,Matrix model,std::span<const V> mesh) {
        if(pose.scale<=0) return;
        const Vector2 p{(mouse.x-pose.center.x)/pose.scale,(pose.center.y-mouse.y)/pose.scale};
        const auto vertex=[&](size_t i){return Vector3Transform(mesh[i].position,model);};
        for(size_t i=0;i+2<mesh.size();i+=3) {
            const auto a=vertex(i),b=vertex(i+1),c=vertex(i+2);
            if(p.x<std::min({a.x,b.x,c.x}) || p.x>std::max({a.x,b.x,c.x}) ||
               p.y<std::min({a.y,b.y,c.y}) || p.y>std::max({a.y,b.y,c.y})) continue;
            const auto u=Vector3Subtract(b,a),v=Vector3Subtract(c,a);
            const float det=u.x*v.y-u.y*v.x;
            if(std::abs(det)<1e-10f) continue;
            const float s=((p.x-a.x)*v.y-(p.y-a.y)*v.x)/det;
            const float t=((p.y-a.y)*u.x-(p.x-a.x)*u.y)/det;
            if(s<0 || t<0 || s+t>1) continue;
            const float z=pose.depth+.21f*(a.z+s*u.z+t*v.z);
            if(z>depth) { depth=z; hit=item; }
        }
    }
};

class Carousel {
    std::vector<Item> items{Item::compass,Item::map,Item::bible};
    int target=0;
    float remaining=0;
    bool use=false;
    // Save the angle before settling a shortcut: the chosen item can be
    // anywhere on the carousel. Reproject it if the canvas is resized.
    std::optional<float> departure;
    float angleOf(int index) const { return (index-target+remaining)*(2*PI/items.size()); }
    static Pose atAngle(Item item,float angle,float w,float h) {
        const float front=std::cos(angle);
        const float radius=std::min(w,h)*(.097f+.027f*front);
        const float scale=item==Item::compass ? radius :
            radius*2.35f/workshop::PaperChart::height*(item==Item::bible ? 1.24f : 1.f);
        return {onRing(angle,w,h),scale,.14f*front};
    }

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

    void papers(const std::vector<std::uint64_t>& active) {
        auto old=nearest();
        const auto count=items.size();
        std::erase_if(items,[&](Item i){return i.kind==Item::contract && std::ranges::find(active,i.id)==active.end();});
        if(items.size()!=count) settle(old && contains(*old)?slot(*old):0);
        for(auto id:active) setAvailable(Item{Item::contract,id},true);
    }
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

    std::optional<Item> controls(const workshop_ui::Input& input,bool shortcuts=false,
                                 std::optional<Item> hovered={}) {
        if(input.pressed[GLFW_KEY_ESCAPE] || input.pressed[GLFW_KEY_TAB]) {
            if(const auto front=nearest()) settle(slot(*front));
            open=false;
            return {};
        }
        // A shortcut selects a carried item, not an independent navigation
        // tool. Keep the same front item on the next visit to the ring.
        if(shortcuts && !input.escapeReserved) {
            for(const auto item:items) {
                if(!((item==Item::map && input.pressed[GLFW_KEY_M]) ||
                     (item==Item::compass && input.pressed[GLFW_KEY_N]))) continue;
                if(open) departure=angleOf(slot(item));
                else departure.reset();
                settle(slot(item));
                open=false;
                return item;
            }
        }
        const int count=int(items.size());
        if(!open || !count) return {};
        if(input.clicked[GLFW_MOUSE_BUTTON_LEFT] && hovered && contains(*hovered)) {
            // Retarget from the displayed angle, even mid-turn. A second
            // click can redirect the pending selection without snapping.
            const int index=slot(*hovered);
            remaining=std::remainder(index-target+remaining,float(count));
            target=index;
            use=true;
        } else if(!use) {
            const int direction=int(input.pressed[GLFW_KEY_D] || input.pressed[GLFW_KEY_RIGHT])
                               -int(input.pressed[GLFW_KEY_A] || input.pressed[GLFW_KEY_LEFT]);
            if(direction && count>1) {
                target=(target+direction+count)%count;
                remaining+=direction;
            }
            use=input.pressed[GLFW_KEY_ENTER] || input.pressed[GLFW_KEY_KP_ENTER];
        }
        // Ease into each detent, preserving the direction even with two
        // items. A quick turn + Enter uses the item once it arrives in front.
        const float amount=std::clamp(input.seconds,0.f,.1f)*(1.75f+6.f*std::abs(remaining));
        remaining-=std::clamp(remaining,-amount,amount);
        if(use && remaining==0) {
            departure=0.f;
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
        return atAngle(item,angleOf(index),w,h);
    }
    Pose present(Item item,float w,float h,float lift,Pose held) const {
        if(open) return pose(item,w,h);
        const auto start=departure ? atAngle(item,*departure,w,h) : Pose{held.center,0};
        return {Vector2Lerp(start.center,held.center,lift),std::lerp(start.scale,held.scale,lift),
                std::lerp(start.depth,held.depth,lift)};
    }
};

// Keep the sheet aspect fixed even on tall or ultrawide displays. Picking
// inverts the very same orthographic projection and triangulation as the GPU.
struct ChartView {
    using Paper=workshop::PaperChart;
    static constexpr float width=1440, height=900;
    Pose pose;
    float angle;
    ChartView(const Paper& paper,float w,float h,const Carousel& ring={}) {
        angle=-.13f*(1-paper.lift());
        pose=ring.present(Item::map,w,h,paper.lift(),
                          {{.5f*w,.46f*h},std::min(.92f*w/Paper::width,.81f*h/Paper::height)});
    }

    // Drawing and picking share the same FBX topology and solver attachments.
    template<class Visit> static void triangles(const Paper& paper,Visit visit) {
        static const Paper rest;
        static const auto& sheet=fbx::asset("map").require("Paper");
        const auto point=[&](const auto& v) {
            if(v.part>Paper::index(Paper::cols,Paper::rows)) throw std::runtime_error("map.fbx: invalid Paper binding");
            return Vector3Add(paper.point(v.part),Vector3Subtract(v.position,rest.point(v.part)));
        };
        for(size_t i=0;i<sheet.size();i+=3) {
            const auto& a=sheet[i]; const auto& b=sheet[i+1]; const auto& c=sheet[i+2];
            visit(point(a),point(b),point(c),Vector2{a.material.x,a.material.y},
                  Vector2{b.material.x,b.material.y},Vector2{c.material.x,c.material.y});
        }
    }

    std::optional<Vector2> pick(const Paper& paper,Vector2 mouse) const {
        if(pose.scale<=0) return {};
        const auto p=Vector2Rotate({(mouse.x-pose.center.x)/pose.scale,(pose.center.y-mouse.y)/pose.scale},-angle);
        const auto cross=[](Vector3 a,Vector3 b) { return a.x*b.y-a.y*b.x; };
        float depth=-1;
        std::optional<Vector2> hit;
        triangles(paper,[&](Vector3 o,Vector3 b,Vector3 c,Vector2 x,Vector2 y,Vector2 f) {
            const auto u=Vector3Subtract(b,o),v=Vector3Subtract(c,o);
            const Vector3 d{p.x-o.x,p.y-o.y,0};
            const float det=cross(u,v);
            if(std::abs(det)<1e-10f) return;
            const float s=cross(d,v)/det, t=cross(u,d)/det;
            if(s<0 || t<0 || s+t>1) return;
            const float z=o.z+s*u.z+t*v.z;
            if(z<=depth) return;
            depth=z;
            hit=Vector2{width*((1-s-t)*x.x+s*y.x+t*f.x),height*((1-s-t)*x.y+s*y.y+t*f.y)};
        });
        return hit;
    }

    static void mesh(const Paper& paper,std::vector<workshop_ui::Vertex>& out) {
        out.clear();
        out.reserve(6*Paper::rows*Paper::cols);
        const auto add=[&](Vector3 point,Vector2 tex) {
            const unsigned u=unsigned(std::clamp(tex.x,0.f,1.f)*65535+.5f);
            const unsigned v=unsigned(std::clamp(tex.y,0.f,1.f)*65535+.5f);
            out.push_back({point,{uint8_t(u>>8),uint8_t(u),uint8_t(v>>8),uint8_t(v)}});
        };
        triangles(paper,[&](Vector3 a,Vector3 b,Vector3 c,Vector2 x,Vector2 y,Vector2 z) {
            add(a,x); add(b,y); add(c,z);
        });
    }
};

inline void drawBackdrop(bool map,float w,float h) {
    using namespace workshop_ui;
    rectangle({0,0,w,h},{9,23,29,static_cast<unsigned char>(map ? 135 : 190)});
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
    label(selected==Item::compass ? "POCKET COMPASS" : selected==Item::map ? "FOLDING MAP" : selected->kind==Item::contract ? "DELIVERY CONTRACT" : "BIBLE",h*.837f,26,gold);
    label(ring.canRotate()
          ? "A / LEFT   PREVIOUS       D / RIGHT   NEXT       CLICK / ENTER   USE       TAB / ESC   CLOSE"
          : "CLICK / ENTER   USE       TAB / ESC   CLOSE",h*.914f,17,ivory);
}
} // namespace inventory

} // namespace SimulatorSandbox
