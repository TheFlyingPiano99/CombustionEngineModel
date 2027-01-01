#pragma once
#include "delivery/store.hpp"
#include "delivery/routes.hpp"
#include "workshop/dialogue.hpp"
#include "render/inventory.hpp"

namespace SimulatorSandbox {

namespace inventory {
struct ClientVisit {
    std::optional<delivery::Resident> speaker;
    std::set<delivery::Id> visiting;

    void leave(workshop::Dialogue& line) {
        if(speaker && line.event()==workshop::Dialogue::Event::delivery) line.dismiss();
        speaker.reset();
        visiting.clear();
    }
    void advance(const delivery::State& s,const delivery::District& district,delivery::Vec3 position,
                 workshop::Dialogue& line,float seconds,bool reading) {
        if(speaker) {
            line.advance(std::clamp(seconds,0.f,.25f));
            if(!line.active()) speaker.reset();
        }
        std::set<delivery::Id> near;
        for(auto& [id,o]:s.jobs) if(o.attempt) {
            const auto& client=s.client(o);
            auto key=o.crate?o.crate:o.attempt;
            auto delta=district.local(client.home.site)-position;
            if(std::abs(delta.z)>3) continue;
            float range=length(delta);
            if(range<18 && visiting.contains(key)) near.insert(key);
            else if(range<12 && !speaker && !reading) {
                speaker=client;
                line.trigger(workshop::Dialogue::Event::delivery,
                    {client.name()+"   /   "+client.trade,o.crate?o.thanks:o.greeting});
                near.insert(key);
            }
        }
        visiting=std::move(near);
    }
};
struct Contracts {
    using Id=delivery::Id;
    using Offer=delivery::Offer;
    static constexpr Color ink{59,46,36,255},paper{255,242,201,255},teal{27,83,80,255},seal{157,57,38,255};
    Id open{},attempt{};
    bool confirm=false;
    Vector2 start{};
    workshop::PaperChart sheet;
    float toast=0;
    std::optional<delivery::Money> last;
    static std::string distance(const Offer& o) {return std::to_string(std::lround(o.metres))+" m";}
    static void label(const std::string& str,float x,float y,float size,float width,Color c) {
        size*=std::min(1.f,width/std::max(1.f,workshop_ui::textWidth(str.c_str(),size)));
        workshop_ui::text(str.c_str(),{x,y},size,c);
    }
    static Vector2 center(unsigned i) {
        return {180.f+307*(i%4)+float((i*37)%21)-10,148.f+250*(i/4)+float((i*17)%19)-9};
    }
    static float angle(unsigned i) {return .012f*(int(i*47%13)-6);}
    static Id hit(const delivery::State& s,unsigned hangar,Vector2 mouse) {
        Id result=0;
        for(auto& [id,o]:s.jobs) if(!o.attempt && o.hangar==hangar) {
            auto p=Vector2Rotate(Vector2Subtract(mouse,center(o.slot)),-angle(o.slot));
            if(std::abs(p.x)<131 && std::abs(p.y)<98) result=id;
        }
        return result;
    }
    void board(workshop_ui::Canvas& canvas,const delivery::Store* store,unsigned hangar) const {
        using namespace workshop_ui;
        rectangle({0,0,width,height},{79,44,26,255});
        for(int j=0;j<10;++j) {
            rectangle({10.f,10.f+78*j,1260,75},{uint8_t(124+j%3*9),72,40,255});
            for(int k=0;k<8;++k)
                line({10.f,15.f+78*j+9*k},{1270.f,18.f+78*j+9*k},2,{70,33,16,42});
        }
        if(!store) return;
        int count=0;
        for(auto& [id,o]:store->state.jobs) if(!o.attempt && o.hangar==hangar && id!=open) {
            ++count;
            auto p=center(o.slot);
            auto first=canvas.vertices.size();
            rectangle({p.x-125,p.y-91,262,196},{30,16,10,140});
            rectangle({p.x-131,p.y-98,262,196},paper);
            border({p.x-120,p.y-87,240,174},2,{194,154,96,255});
            circle({p.x,p.y-80},10,seal);
            circle({p.x-3,p.y-83},3,paper);
            label(distance(o),p.x-99,p.y-46,34,205,ink);
            line({p.x-99,p.y+5},{p.x+99,p.y+5},2,ink);
            label(delivery::price(o.pay),p.x-99,p.y+23,34,205,teal);
            for(size_t k=first;k<canvas.vertices.size();++k) {
                auto& v=canvas.vertices[k].position;
                auto q=Vector2Rotate({v.x-p.x,v.y-p.y},angle(o.slot));
                v.x=p.x+q.x;v.y=p.y+q.y;
            }
        }
        if(!count && !open) label(store->error.empty()?"NO LOCAL NOTICES YET":store->error,130,378,42,1020,paper);
    }
    void inspect(const Offer& o,Vector2 from) {
        open=o.id; attempt=o.attempt; start=from; confirm=false;
        sheet={};
        sheet.raised=true;
    }
    void sync(const delivery::State& s,Carousel& ring,float dt) {
        ring.papers(s.papers());
        if(open && (!s.jobs.contains(open) || s.jobs.at(open).attempt!=attempt)) open=0;
        toast=std::max(0.f,toast-dt);
        if(last && *last!=s.balance) toast=3;
        last=s.balance;
    }
    ChartView view(float w,float h) const {
        ChartView v(sheet,w,h);
        v.pose.center=Vector2Lerp(start,v.pose.center,sheet.lift());
        v.pose.scale=std::max(v.pose.scale,h*.65f);
        return v;
    }
    static constexpr Rectangle left{80,720,590,98},right{770,720,590,98};
    void action(delivery::Store& store,bool primary) {
        if(store.busy() || !open) return;
        auto s=store.state;
        if(!s.jobs.contains(open) || s.jobs.at(open).attempt!=attempt) return;
        if(!primary && !attempt) {open=0;return;}
        if(!primary) {confirm=!confirm;return;}
        bool ok=!attempt?s.accept(open):confirm?s.resign(open,attempt):s.track(open,attempt);
        if(ok) store.commit(std::move(s));
    }
    void input(delivery::Store& store,workshop_ui::Input& input,Vector2 mouse,float w,float h) {
        if(input.pressed[GLFW_KEY_ESCAPE] || input.pressed[GLFW_KEY_TAB]) {
            if(confirm) confirm=false; else open=0;
            return;
        }
        if(auto p=view(w,h).pick(sheet,mouse)) {
            bool yes=CheckCollisionPointRec(*p,left);
            if(yes || CheckCollisionPointRec(*p,right)) {
                input.cursor=MOUSE_CURSOR_POINTING_HAND;
                if(input.clicked[GLFW_MOUSE_BUTTON_LEFT]) action(store,yes);
            }
        }
    }
    void print(const delivery::State& s) const {
        using namespace workshop_ui;
        auto& o=s.jobs.at(open);
        rectangle({0,0,1440,900},paper);
        border({32,32,1376,836},5,teal);
        border({44,44,1352,812},2,teal);
        label("WAYBILL   /   "+std::to_string(o.id),82,82,52,735,seal);
        label(distance(o)+"     "+delivery::price(o.pay),870,86,42,480,teal);
        label(o.description,82,170,35,1270,ink);
        const auto address=[&](auto& r,float x,const char* title) {
            label(title,x,269,29,575,seal);
            label(r.name(),x,330,43,575,ink);
            label(r.trade,x,386,28,575,teal);
            label(r.home.street,x,438,34,575,ink);
            label(r.home.district,x,485,34,575,ink);
            label(r.home.city+", "+r.home.country,x,532,34,575,ink);
        };
        address(s.residents.at(o.sender),82,"COLLECT FROM");
        address(s.residents.at(o.recipient),770,"DELIVER TO");
        line({716,260},{716,580},2,teal);
        label(confirm?"Really resign from this delivery?":o.note,82,622,38,1270,seal);
        rectangle(left,teal); rectangle(right,confirm?teal:seal);
        label(confirm?"YES":!attempt?"ACCEPT":s.tracked==open?"STOP TRACKING":"TRACK",120,750,37,500,paper);
        label(confirm?"NO":attempt?"CANCEL JOB":"RETURN TO BOARD",812,750,37,500,paper);
    }
    void wallet(const delivery::Store& store,bool ring,float w,float h) const {
        using namespace workshop_ui;
        if(!store.error.empty()) label(store.error,30,h*.23f,18,w-60,RED);
        if(!ring && toast<=0) return;
        float slide=ring?1:std::min({1.f,toast*4,(3-toast)*4});
        float x=w-slide*265;
        rectangle({x,70,265,50},teal);
        label(delivery::price(store.state.balance),x+20,83,23,230,paper);
    }
    static Rectangle thumbnail(Pose pose) {
        float r=.135f*pose.scale;
        return {pose.center.x-r,pose.center.y-r*.72f,2*r,1.44f*r};
    }
    static void cards(const delivery::State& s,const Carousel& ring,float w,float h) {
        using namespace workshop_ui;
        auto ids=s.papers();
        auto pose=[&](Id id){return ring.pose({Item::contract,id},w,h);};
        std::ranges::sort(ids,{},[&](Id id){return pose(id).depth;});
        for(auto id:ids) {
            auto r=thumbnail(pose(id));
            auto& o=s.jobs.at(id);
            rectangle(r,paper);
            border(r,3,teal);
            label("NO. "+std::to_string(id),r.x+8,r.y+8,r.height*.2f,r.width-16,seal);
            label(s.client(o).name(),r.x+8,r.y+r.height*.4f,r.height*.18f,r.width-16,ink);
            label(delivery::price(o.pay),r.x+8,r.y+r.height*.68f,r.height*.18f,r.width-16,teal);
        }
    }
};
}

} // namespace SimulatorSandbox
