#include "vulkan.hpp"
#include "resources.hpp"
#include "passes.hpp"
#include "admission.hpp"
#include <sstream>
#include <fstream>
#include <stdexcept>
#include <iostream>

using namespace SimulatorSandbox;
using namespace render;
void check(bool ok,const char* message) {
    if(!ok) throw std::runtime_error(message);
}

void lifetime() {
    Snapshot first,second,owned;
    {
        std::ifstream capture(RENDER_FIXTURE);
        first=readFrame(capture);
        second=readFrame(capture);
        check(first && second && !readFrame(capture),"Capture sequence");
        RenderFrame producer=*first;
        owned=submitFrame(producer);
        producer.draws.clear();
        producer.lights[0].sphere.w=0;
    }
    const auto a=first->draws.at(0).mesh,b=second->draws.at(0).mesh;
    check(owned->lights.at(0).sphere.w==5 && owned->draws.at(0).mesh==a &&
          owned->draws[0].transform.m14==20 && owned->draws[0].material==second->draws[0].material &&
          second->lights.empty() && second->draws[0].first==36 && b.version.revision==12,
          "Replay must own immutable light, transform and revision data");
    using Memory=std::shared_ptr<int>;
    Resources<MeshId,Memory> table(1,4,96);
    auto alloc=[] {return std::optional{std::make_shared<int>(42)};};
    check(table.publish(a,32,alloc),"Initial mesh");
    std::weak_ptr<int> old=*table.use(a,7);
    check(!table.publish(b,65,alloc) && !table.publish(b,64,[]{return std::optional<Memory>{};}) &&
          table.bytes()==32 && table.use(a,6),"Allocation failure damaged live storage");
    check(table.publish(b,64,alloc) && !table.use(a,8) && table.use(b,8) &&
          table.bytes()==96 && !old.expired(),"Simultaneous storage or generation check");
    table.complete(6);
    check(!old.expired(),"Freed while in flight");
    table.complete(7);
    auto foreign=b;
    ++foreign.version.device;
    check(old.expired() && table.bytes()==64 && !table.publish(a,32,alloc) &&
          !table.publish(foreign,32,alloc),"Stale ticket accepted or retirement failed");
    table.rebase(5);
    check(!table.use(b,9) && !table.publish(a,32,alloc) && table.bytes()==64,
          "Old origin resurrected after rebase");
    table.complete(8);
    check(!table.bytes(),"Leaked allocation from previous origin");
    std::istringstream broken("frame-v1 1 1 1 8 8 0 1 0 draw");
    bool rejected=false;
    try {readFrame(broken);} catch(const std::runtime_error&) {rejected=true;}
    check(rejected,"Accepted partial draw");
}

void admissionTests() {
    constexpr uint64_t full=1<<27;
    const Limits normal{full,full,full,65535,65535};
    Rig a{{0,0,10}};
    a.addBeam(MatrixIdentity(),{},{1,0,0},{1,1,1},10,.5f,true);
    a.id=8;
    auto b=a;
    b.id=7;
    Point lamp{};
    std::vector<Point> flames;
    std::vector<Rig> eligible,direct;
    const auto run=[&](Limits limits) {
        return admit(eligible,direct,lamp,flames,{},1,1919,1079,limits);
    };
    for(bool reverse:{false,true}) {
        eligible={a,b};
        if(reverse) std::reverse(eligible.begin(),eligible.end());
        auto pressure=normal;
        pressure.rigBytes=sizeof(forward_plus::VehicleUniform);
        const auto result=run(pressure);
        check(result.admitted==1 && result.capacity==1 && eligible.front().id==7,"Order-dependent admission");
    }
    for(auto limited:{Limits{full,full,full,128,65535},Limits{full,full,full,65535,0},
                      Limits{full,full,65536,65535,65535},Limits{full,31,full,65535,65535}}) {
        eligible={a,b};
        check(run(limited).capacity==2 && eligible.empty(),"Capacity or dispatch overflow");
    }
    eligible={a,b};
    eligible[1].faces[0].axis.x=NAN;
    flames={{{},{1,1,1},-1}};
    auto clean=run(normal);
    check(clean.submitted==3 && clean.invalid==2 && clean.admitted==1,"Invalid source escaped checks");
    eligible={a,b};
    check(run(normal).admitted==2,"Admission did not recover");
}

void planTests() {
    using enum Use::Access;
    constexpr Extent target{1919,1079};
    const auto full=receiverPlan(target,target,41712,true);
    const auto empty=receiverPlan(target,target,0,false);
    check(full.transitions().back().after==Layout::transfer && empty.transitions().size()==3,
          "Optional masks and readback");
    auto fails=[](auto operation,const char* text) {
        try {operation();} catch(const std::invalid_argument& e) {
            return std::string(e.what()).find(text)!=std::string::npos;
        }
        return false;
    };
    check(fails([&]{receiverPlan(target,{1920,1080},0,false);},"shade / view - extent mismatch"),
          "Expected viewport diagnostic");
    PassPlan plan;
    plan.add("depth",{{"atlas",Layout::depth,write,target,{0,2}}});
    plan.add("refresh",{{"atlas",Layout::depth,load,target,{1,1}}});
    check(fails([&]{plan.add("scene",{{"atlas",Layout::fragment,read,target,{0,3}}});},
                "scene / atlas - missing producer"),"Missing layer went undetected");
    plan.add("scene",{{"atlas",Layout::fragment,read,target,{0,2}}});
    check(fails([&]{plan.add("resolve",{{"glass",Layout::fragment,read,target}});},
                "resolve / glass - missing producer"),"Skipped pass went undetected");
}

void shadows() {
    Rig lamp{{0,0,10},2,true,6};
    lamp.id=2;
    Rig other=lamp;
    other.id=1;
    const Frustum view{{},{0,0,1},{1,0,0},{0,1,0},1,1,.05f};
    const ShadowBudget full{8,32,8*1024*1024,8*ShadowBudget::layerBytes};
    std::vector<Rig> direct,rigs;
    for(auto limited:{ShadowBudget{},ShadowBudget{1,5,full.texels,full.bytes},
        ShadowBudget{1,6,393215,full.bytes},ShadowBudget{1,6,full.texels,ShadowBudget::layerBytes-1}}) {
        direct.clear();
        rigs={lamp};
        auto s=schedule(rigs,direct,limited,&view);
        check(!s.faces && !s.layers && s.denied==1 && direct.size()==1 &&
              !direct.front().shadowStrength && direct.front().id==2,"Denied lantern must stay lit");
    }
    Rig third=lamp;
    third.id=3;
    auto one=full;
    one.layers=1;
    for(bool reverse:{false,true}) {
        rigs={third,lamp,other};
        if(reverse) std::reverse(rigs.begin(),rigs.end());
        direct.clear();
        auto s=schedule(rigs,direct,one,&view);
        check(s.layers==1 && s.denied==1 && s.faces==12 && s.texels==786432 &&
              rigs[0].id==1 && rigs[1].id==2 && direct.front().id==3,"Stable paired layer");
        check(rigs[1].faces[0].shadowTile.y==512,"Paired tiles must not overlap");
    }
    rigs={third,lamp,other};
    const uint64_t previous[]={3};
    schedule(rigs,direct,one,&view,previous);
    check(rigs.front().id==3,"Residency bonus");
    other.center.z=-10;
    third.center.z=0;
    rigs={other,third,lamp};
    direct.assign(750,Rig{});
    for(auto& car:direct) { car.count=6; car.shadowStrength=0; }
    auto s=schedule(rigs,direct,full,&view);
    check(s.missed==1 && s.faces==12 && direct.size()==751,"Traffic or missed view consumed faces");
    check(view.visible(third) && view.visible(lamp),"Inside or transparent-only receiver dropped");
    // A wall at x=9.5 is visible. An occluder midway to the bulb at
    // x=11 is beyond the side plane x=z, yet intersects the light volume.
    lamp.center.x=11;
    const Vector3 wall{9.5f,0,10};
    const auto blocker=Vector3Lerp(lamp.center,wall,.5f);
    check(view.visible(lamp) && !view.visible(Rig{blocker,.1f}) &&
          lamp.intersects(blocker,.1f) && lamp.intersects(wall,0),"Offscreen occluder dropped");
}
int main() try {
    admissionTests();
    planTests();
    lifetime();
    shadows();
    return 0;
} catch(const std::exception& e) {
    std::cerr<<e.what()<<'\n';
    return 1;
}
