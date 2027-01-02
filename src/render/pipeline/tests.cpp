#include "vulkan.hpp"
#include "capture.hpp"
#include "shadow_history.hpp"
#include "resources.hpp"
#include "recovery.hpp"
#include "upload.hpp"
#include "passes.hpp"
#include "admission.hpp"
#include "uniforms.hpp"
#include <sstream>
#include <cstring>
#include <fstream>
#include <stdexcept>
#include <iostream>

using namespace SimulatorSandbox;
using namespace render;
void check(bool ok,const char* message) {
    if(!ok) throw std::runtime_error(message);
}

void uniformPacking() {
    Environment env{};
    env.plants.back().w=.375f;
    env.impacts.front().z=1;
    env.arrivals.back()=2;
    env.regionalClouds.cover.back()=.5f;
    auto u=packEnvironment(env);
    check(u.plants.back().w==.375f && u.impacts.front().z==1 && u.arrivals.back()==2 &&
          u.regionalClouds.cover.back()==.5f,"Environment packing lost a field");
    packLamp(u,{{1,2,3},{4,5,6},7},{0,0,-2},.8f,2048);
    check(u.lampAxis.z==-1 && u.lampAxis.w==.8f && u.lampColor.w==1.f/2048 && u.lampPosition.w==7,
          "Lamp packing changed range, axis or strength");
    std::array<Rig,1> rigs{};
    rigs[0].addBeam(MatrixIdentity(),{},{1,0,0},{1,1,1},10,.3f,true);
    rigs[0].faces[0].shadowTile={0,0,512,3};
    std::vector<forward_plus::VehicleUniform> vehicles;
    packRigs(vehicles,rigs,{},1);
    check(vehicles[0].faces[0].tile.w==3 && vehicles[0].shadowStrength>0,"Missing assigned depth");
    packRigs(vehicles,{},rigs,1);
    check(vehicles[0].faces[0].tile.w==-1 && vehicles[0].shadowStrength==0 &&
          vehicles[0].faces[0].color.x==1,"Direct beam inherited a depth address or lost its colour");
    forward_plus::View view{};
    view.eye.z=100;
    view.forward.z=1;
    view.unit=2;
    std::array<LocalLight,1> lights{};
    lights[0].sphere={0,0,110,3};
    packClusters(u,view,17,31,lights);
    check(u.clusters.grid.columns==2 && u.clusters.grid.rows==2 && u.clusters.grid.count==1 &&
          u.fleet.z==13.05f,"Wrong light distance or partial tile extent");
    packClusters(u,view,17,31,{});
    check(u.clusters.grid.count==0 && u.fleet.z==.05f,"Empty grid retained a light");
}

void sceneCameras() {
    DisplayCamera display{};
    display.nearRelative.m0=3;
    display.farRelative.m0=4;
    CameraPush camera{MatrixToFloatV(MatrixIdentity()),{100,200,300,.25f}};
    camera.grassWind.x=7;
    const auto close=worldCamera(display,camera,false);
    const auto distant=worldCamera(display,camera,true);
    check(close.viewProjection.v[0]==3 && distant.viewProjection.v[0]==4 &&
          close.eye.w==0 && distant.eye.w==0 && close.eye.x==100 && distant.grassWind.x==7,
          "Both opaque frusta must use eye-relative coordinates with the same wind");
    display.globe=true;
    const auto globe=worldCamera(display,camera,false);
    check(globe.viewProjection.v[0]==1 && globe.eye.w==.25f && camera.eye.w==.25f,
          "Keep the original projection and near plane for globe and transparent draws");
}

void globeResources(PanelCapture panel) {
    GlobeCapture g;
    g.inputs=panel.background.version=panel.load.version={panel.device,panel.origin,panel.frame};
    panel.base.clear();
    g.panel=std::move(panel);
    g.vendorId=5;
    g.deviceId=42;
    g.blur.aspect=2;
    g.blur.tanHalfFov=.5f;
    const forward_plus::Grid grid(g.panel.width,g.panel.height,0);
    std::memcpy(g.lighting.data(),&grid,sizeof(grid));
    g.atlas.resize(g.atlasWords);
    g.atlas.back()=65;
    const uint32_t white=0xffffffff;
    g.moon.assign(1,1,1,&white);
    g.stars=g.moon;
    std::stringstream stream;
    writeGlobe(stream,g);
    g.atlas.clear();
    auto restored=readGlobe(stream);
    check(restored.panel.base.empty() && restored.panel.geometry.size()==4 && restored.stars.pixels[3]==255 &&
          restored.atlas.back()==65 && restored.blur.aspect==2 && restored.deviceId==42,"Globe capture ownership");

    const auto reject=[&] {
        try { restored.validate(); }
        catch(const std::invalid_argument&) {return;}
        throw std::runtime_error("Invalid globe capture accepted");
    };
    ++restored.inputs.origin;
    reject();
    --restored.inputs.origin;
    restored.stars.width=UINT32_MAX;
    reject();
    restored.stars.width=1;
    restored.moon.levels=2;
    reject();
    restored.moon.levels=1;
    restored.lighting[g.flightOffset+2]=128;
    reject();
    restored.lighting[g.flightOffset+2]=0;
    restored.blur.hasGlass=1;
    reject();
    restored.blur.hasGlass=0;
    restored.atlas.pop_back();
    reject();
    auto bytes=std::move(stream).str();
    bytes.pop_back();
    std::istringstream broken(std::move(bytes));
    try { readGlobe(broken); }
    catch(const std::invalid_argument&) {return;}
    throw std::runtime_error("Truncated globe texture accepted");
}

void panelResources() {
    PanelCapture c;
    c.frame=92;
    c.device=2;
    c.origin=7;
    c.width=c.plateWidth=2;
    c.height=c.plateHeight=1;
    c.projection=MatrixIdentity();
    const Version key{2,7,9};
    c.mesh=c.drawMesh={{1,2},key};
    c.material=c.drawMaterial={{2,3},key};
    c.plate=c.surface.plate={{3,1},key};
    c.background=c.load={{4,1},key};
    c.vertices={1,3};
    c.geometry.resize(4);
    c.geometry[2].paint={2,4,8,255};
    c.pixels.assign(8,33);
    c.base.assign(8,64);
    std::ostringstream bytes;
    writePanel(bytes,c);
    const auto encoded=bytes.str();
    c.geometry.clear();
    c.base.clear();
    std::istringstream input(encoded);
    const auto loaded=readPanel(input);
    check(loaded.mesh==c.mesh && loaded.geometry[2].paint[2]==8 && loaded.pixels[3]==33 &&
          loaded.base[4]==64 && loaded.vertices.first==1,"Capture must own its resource bytes");
    globeResources(loaded);
    const auto reject=[&](auto modify) {
        auto stale=loaded;
        modify(stale);
        try { stale.validate(); }
        catch(const std::invalid_argument&) {return;}
        throw std::runtime_error("Invalid capture accepted");
    };
    reject([](auto& r){++r.drawMesh.id.generation;});
    reject([](auto& r){++r.drawMaterial.version.device;});
    reject([](auto& r){++r.load.version.origin;});
    reject([](auto& r){++r.surface.plate.version.revision;});
    reject([](auto& r){r.vertices.first=UINT32_MAX;});
    reject([](auto& r){r.width=UINT32_MAX;});
    reject([](auto& r){r.pixels.pop_back();});
    reject([](auto& r){r.surface.blend=PanelMaterial::Blend(99);});
    for(auto invalid:{encoded.substr(0,8),encoded.substr(0,encoded.size()-1),encoded+"X"}) {
        std::istringstream broken(invalid);
        try { readPanel(broken); }
        catch(const std::invalid_argument&) {continue;}
        throw std::runtime_error("Malformed interface capture accepted");
    }
}

void frameDependencies() {
    SceneBindings scene{};
    DepthTargets depth{};
    UiBindings ui{};
    ResolveBindings effects{};
    FrameBindings targets{{640,480},scene,depth,effects,ui};
    RenderFrame frame{};
    frame.geometry.depth.reset(2048,2048,0);
    // Invalid inputs must fail before the null command buffer is touched.
    const auto rejects=[&](const char* reason) {
        try { recordFrame({},frame,targets,{}); }
        catch(const std::invalid_argument& e) {
            check(std::string(e.what()).find(reason)!=std::string::npos,"Wrong pass diagnostic");
            return;
        }
        throw std::runtime_error("Partial frame recorded");
    };
    rejects("scene / target");
    frame.width=640;
    frame.height=480;
    rejects("cull / grid");
    frame.camera.clusters.grid=forward_plus::Grid(640,480,0);
    frame.resolve.blur.hasGlass=1;
    rejects("resolve / glass");
    frame.resolve.blur.hasGlass=0;
    frame.resolve.blur.count=3;
    rejects("resolve / shutter");
    frame.resolve={};
    rejects("scene / opaque");
    auto& lamp=frame.geometry.depth.begin({},{0,0,2048,0},-1,-1);
    lamp.reuse=true;
    rejects("depth / reuse");
}

void shadowRevisions() {
    ShadowHistory history;
    ShadowFace left;
    left.light={92,0,0};
    left.slot={1,0,0,0,256};
    left.positionRange={8,8,2,5};
    left.revisions={12,3,7,10}; // mesh, skin pose, leaf deformation, alpha
    auto right=left;
    right.light.owner=93;
    right.slot.y=512;
    right.positionRange[0]=88;
    std::vector<SpatialCaster> casters;
    uint64_t device=1,origin=1;
    auto compare=[&](bool a,bool b) {
        history.begin(device,origin,16,casters);
        check(history.stage(left)==a,"Stale or unnecessarily invalidated first shadow face");
        check(history.stage(right)==b,"Stale or unnecessarily invalidated adjacent lantern");
        history.complete();
    };
    compare(false,false);
    compare(true,true);
    casters.push_back({{8,8,1},2,1,{}});
    compare(false,true);
    compare(true,true);
    casters[0].pose[3]=.25f;
    compare(false,true);
    casters[0].center[0]=88;
    compare(false,false); // both old and new cells
    casters.clear();
    compare(true,false);
    for(auto& revision:left.revisions) {
        ++revision;
        compare(false,true);
        compare(true,true);
    }
    left.revisions.pop_back();
    compare(false,true);
    ++left.face;
    compare(false,true);
    ++left.light.owner;
    compare(false,true);
    ++left.light.domain;
    compare(false,true);
    ++left.light.mount;
    compare(false,true);
    left.projection[1]=.5f;
    compare(false,true);
    left.positionRange[2]+=1;
    compare(false,true);
    ++left.slot.x;
    compare(false,true);
    left.slot.side=128;
    compare(false,true);
    ++left.slot.generation;
    compare(false,true);
    ++origin;
    compare(false,false);
    ++device;
    compare(false,false);
    compare(true,true);
    left.known=false;
    compare(false,true);
    left.known=true;
    compare(false,true);
    history.begin(device,origin,16,casters);
    check(history.stage(right),"Stable shadow lost before cancellation");
    history.cancel();
    compare(false,false);
    casters.push_back({{0,0,0},INFINITY,1,{}});
    compare(false,false);
    casters.clear();
    compare(false,false);
    compare(true,true);
    // A denied slot cannot be resurrected on the next frame.
    history.begin(device,origin,16,casters);
    check(history.stage(left),"Stable first lantern");
    history.complete();
    compare(true,false);
}

void shadowBudgets() {
    FrameGeometry g{};
    auto& p=g.depth;
    p.reset(2048,3072,1);
    p.begin({},{0,2048,1024,0},-1,1);
    p.add(0,9);
    for(int i=0;i<6;++i) {
        auto& face=p.begin({},{float(i%4*256),float(i/4*256),256,0},0,0);
        face.reuse=i!=3;
        p.add(0,3);
    }
    auto group=std::span(p.views).subspan(1);
    ShadowBudget budget{1,1,65536,ShadowBudget::layerBytes};
    ShadowStats stats;
    check(fundDepth(group,budget,stats) && !budget.faces && !budget.texels,"Charge only dirty cube faces");
    g.scene.crowns[2].push_back({0,0,ScenePlan::crownGroup+1,2});
    const auto work=localShadowWork(g);
    check(work.updated==1 && work.reused==5 && work.texels==65536 && work.draws==3,
          "Count local shadow draws independently of cascades");
    group[3].reuse=true;
    check(fundDepth(group,budget,stats) && !localShadowWork(g).draws,"Fully retained cube consumed budget");
    group[3].reuse=false;
    budget.faces=1;
    check(!fundDepth(group,budget,stats) && stats.texelLimit==1 && budget.faces==1 &&
          !localShadowWork(g).draws && !localShadowWork(g).reused,"Partial denial exposed a stale face");
    ShadowBudget empty{};
    check(!stats.charge(empty,1,2048*2048) && !empty.faces && !empty.texels && stats.faceLimit==1,
          "Workshop reservation underflow");
}

void depthPasses() {
    RenderFrame frame{};
    auto& env=frame.environment;
    env.source.z=.12f;
    env.clouds.z=1;
    check(!cloudDispatch(env),"Cloud threshold");
    env.source.z=.13f;
    check(cloudDispatch(env),"Cloud coverage skipped");
    // Empty light grids must return before accessing any Vulkan binding.
    recordLighting({},{},{},{},frame);
    env.clouds={};
    check(!cloudDispatch(env),"Clear sky dispatched cloud work");
    auto& depth=frame.geometry.depth;
    depth.reset(2048,3072,2);
    depth.begin({},{0,0,2048,0},-1,-1);
    depth.add(2,8);
    depth.add(0,25,true);
    depth.begin({},{0,2048,1024,0},-1,1);
    depth.add(11,7);
    for(int row:{0,512}) for(int face=0;face<6;++face)
        depth.begin({},{float(face%4*256),float(row+face/4*256),256,0},0,0);
    depth.begin({},{0,0,512,1},1,0);
    check(depth.valid(2) && !depth.valid(1) && depth.views[0].casters.count==2 &&
          depth.views[1].casters.first==2 && depth.draws[1].hall,"Shared and paired shadow views");
    depth.views[0].reuse=depth.views[2].reuse=true;
    check(depth.valid(2),"Shared and paired partial refreshes");
    depth.views[1].reuse=true;
    check(!depth.valid(2),"Attempted directional cache hit");
    depth.views[1].reuse=false;
    depth.views.back().layer=0;
    check(!depth.valid(2),"Missing fleet layer");
    depth.views.back().layer=1;
    depth.views[2].tile.x=1024;
    check(!depth.valid(2),"Out-of-bounds face");
    depth.reset(2048,2048,0);
    check(depth.valid(0) && depth.views.empty() && depth.draws.empty(),"Empty atlas with no fleet");
}

void recovery() {
    using State=DeviceEvent::State;
    RenderFrame frame{};
    UploadIssuer issuer(5);
    const auto ticket=issuer.request(7);
    Drawable live(5);
    const auto initial=live.install(1,800,600,800,600);
    frame.device=initial.device;
    frame.extentGeneration=initial.extentGeneration;
    frame.width=initial.width;
    frame.height=initial.height;
    check(initial.state==State::ready && live.accepts(frame),"Initial drawable");
    check(live.suspend(2).state==State::deferred && !live.matches(800,600) &&
          !live.accepts(frame),"Zero extent suspends even a same-size restore");
    const auto next=live.install(2,1920,1080,1600,900);
    check(next.state==State::resized && live.matches(1920,1080) &&
          !live.accepts(frame) && ticket.current(next.device,7),"Resize invalidation scope");
    frame.extentGeneration=next.extentGeneration;
    check(!live.accepts(frame),"Reject old projection extent");
    frame.width=next.width;
    frame.height=next.height;
    check(live.accepts(frame),"Accept actual surface size");
    live.install(3,1920,1080,1600,900);
    check(!live.accepts(frame),"Recreated swapchain at same extent");
    for(uint64_t device=5;device<7;++device) {
        UploadIssuer uploads(device);
        const auto pending=uploads.request(7);
        const auto lost=live.lose(3);
        check(!live.ready() && lost.state==State::lost && lost.device==device,"Device loss");
        live=Drawable(device+1);
        const auto restored=live.install(lost.frame,1920,1080,1600,900);
        check(restored.frame==3 && !live.accepts(frame) &&
              !pending.canPublish(restored.device,7,{},true,true),"Old device published during replay");
        frame.device=restored.device;
        frame.extentGeneration=restored.extentGeneration;
        check(live.accepts(frame),"Device retry did not accept the retained input");
    }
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
    third.priority=2;
    rigs={third,lamp,other};
    schedule(rigs,direct,one,&view);
    check(rigs.front().id==3,"Explicit priority must precede influence");
    third.priority=1;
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
    uniformPacking();
    sceneCameras();
    panelResources();
    frameDependencies();
    depthPasses();
    shadowRevisions();
    shadowBudgets();
    recovery();
    lifetime();
    shadows();
    return 0;
} catch(const std::exception& e) {
    std::cerr<<e.what()<<'\n';
    return 1;
}
