#include "render/scene.hpp"
#include "render/contracts.hpp"
#include "delivery/publication.hpp"
#include "route_fixture.hpp"
#include "render/delivery_map.hpp"
#include "ui/dialogue_ui.hpp"
#include "common/paths.hpp"
#include <source_location>
#include <stdexcept>
#include <iostream>
#include <fstream>

using namespace SimulatorSandbox;

using namespace delivery;
static void check(bool result,std::source_location where=std::source_location::current()) {
    if(!result) throw std::runtime_error("Trip check at line "+std::to_string(where.line()));
}
// Cache a small vector street label at the real latitude and longitude of
// each workshop, including tile splits. The traffic geometry below matches it.
static void cacheDistrict(Planning& plan) {
    using namespace route_fixture;
    auto& d=plan.district;
    std::set<world::TileKey> keys;
    for(float x:{0.f,500.f}) for(float y:{0.f,400.f})
        keys.insert(world::tileFor(d.geographic({x,y,0}),14));
    for(auto key:keys) {
        auto coord=[&](float x,float y) {
            auto uv=world::chart::project(d.geographic({x,y,0}));
            return std::pair{int((uv.x*16384-key.x)*4096),int((uv.y*16384-key.y)*4096)};
        };
        auto loop={coord(0,0),coord(500,0),coord(500,400),coord(0,400),coord(0,0)};
        auto source=std::make_shared<const std::string>(
            layer(42,"primary",loop)+layer(43,"primary",loop,"Harbour Lane"));
        auto tile=world::decodeMap(key,*source,true,nullptr,false,source,{14,14});
        check(bool(tile));
        plan.charts.push_back(tile);
    }
}
int main(int argc,char** argv) try {
    const fs::path directory=argv[1];
    const auto path=fs::temp_directory_path()/("pt-trip-"+std::to_string(std::random_device{}()))/"state.json";
    auto scene=std::make_unique<Scene>();
    auto& e=*scene;
    e.deliveries=std::make_shared<Store>(path);
    e.catalogue=std::make_shared<Catalogue>(paths::resources()/"assets/delivery/catalogue.xml");
    auto roads=std::make_shared<traffic::Roads>();
    roads->exits.resize(4);
    roads->add({0,1,{{{0,0}},{{500,0}}}});
    roads->add({1,2,{{{500,0}},{{500,400}}}});
    roads->add({2,3,{{{500,400}},{{0,400}}}});
    roads->add({3,0,{{{0,400}},{{0,0}}}});
    roads->connect();
    inventory::Carousel ring;
    inventory::Contracts ui;
    workshop_ui::Canvas canvas;
    workshop_ui::Input input;
    workshop_ui::Frame context(canvas,input);
    auto dump=[&](const char* name) {
        if(argc>2) {
            std::ofstream out(fs::path(argv[2])/name,std::ios::binary);
            out.write(reinterpret_cast<const char*>(canvas.vertices.data()),
                      canvas.vertices.size()*sizeof(workshop_ui::Vertex));
        }
    };
    State state;
    state.seed=87;
    state.balance=135;
    for(unsigned i=0;i<world::workshopLocations.size();++i) {
        e.teleportWorkshop(i,directory/"canal-launch.xml");
        auto d=e.deliveryDistrict();
        Planning plan{d,state};
        plan.run(*e.catalogue,true);
        check(plan.next.jobs.size()==i*slots);
        auto partial=std::make_shared<traffic::Roads>();
        partial->exits.resize(2);
        partial->add({0,1,{{{0,0}},{{22,0}}}});
        partial->connect();
        plan.district.roads=partial;
        plan.run(*e.catalogue,true);
        check(plan.next.jobs.size()==i*slots);
        plan.district.roads=roads;
        cacheDistrict(plan);
        auto pending=std::async(std::launch::async,[&]{plan.run(*e.catalogue,true);});
        // Only immutable inputs belong to the worker. Render while it is active.
        canvas.start(1280,800);
        ui.board(canvas,e.deliveries.get(),i);
        pending.get();
        auto submerged=plan;
        check(!filterNotices(submerged,state,[](Vec3){return std::optional<float>{};}));
        check(filterNotices(plan,state,[](Vec3 p){return std::optional{p.z};}));
        state=plan.next;
        check(std::ranges::any_of(state.residents,[&](auto& r) {
            return r.second.home.city==d.city && r.second.home.street.ends_with("Harbour Lane");
        }));
        check(state.jobs.size()==(i+1)*slots);
        e.deliveries->state=state;
        canvas.start(1280,800);
        ui.board(canvas,e.deliveries.get(),i);
        check(!canvas.vertices.empty());
        for(int slot=0;slot<slots;++slot) check(ui.hit(state,i,ui.center(slot))!=0);
    }
    dump("board.bin");
    workshop::Dialogue message;
    message.trigger(workshop::Dialogue::Event::delivery,{"Clara","Please take care of the glass."});
    message.advance(.2f);
    check(message.speech().serial && !message.complete());
    message.finish();
    check(message.shown().first=="Clara" && message.complete());
    canvas.start(840,420);
    std::set<unsigned> faces;
    for(unsigned i=0;i<18;++i) {
        auto& r=std::next(state.residents.begin(),i)->second;
        faces.insert(r.face);
        dialogue_ui::portrait({70.f+140*(i%6),70.f+140*(i/6)},message,false,r.face,r.woman);
    }
    check(faces.size()>12 && !canvas.vertices.empty());
    dump("gallery.bin");
    message.advance(4.1f);
    check(!message.active());
    message.trigger(workshop::Dialogue::Event::welcome);
    check(message.active());
    auto& store=*e.deliveries;
    auto& s=store.state;
    auto accept=[&](unsigned slot) {
        auto id=ui.hit(s,6,ui.center(slot));
        ui.inspect(s.jobs.at(id),ui.center(slot));
        ui.action(store,true);
        ui.action(store,true);
        check(store.poll(true));
        ui.sync(s,ring,.01f);
        check(!ui.open && ring.contains({inventory::Item::contract,id}));
        return id;
    };
    auto id=accept(0),second=accept(1);
    e.teleportWorkshop(0,directory/"canal-launch.xml");
    e.teleportWorkshop(6,directory/"canal-launch.xml");
    check(s.papers()==std::vector<Id>{id,second} && s.balance==135);
    auto original=s.jobs.at(id);
    ui.inspect(original,{600,400});
    auto sample=s;
    sample.residents.at(original.sender).home.street="142 Széchenyi István körút - Rue de l'Église";
    canvas.start(1440,900);
    ui.print(sample);
    check(canvas.vertices.size()>500);
    dump("paper.bin");
    for(int i=0;i<100;++i) ui.sheet.advance(.016f,{1.f,.4f,1});
    for(auto window:{Vector2{1440,900},Vector2{960,540},Vector2{700,900}}) {
        auto v=ui.view(window.x,window.y);
        auto hit=v.pick(ui.sheet,v.pose.center);
        check(hit && std::abs(hit->x-720)<110 && std::abs(hit->y-450)<110);
    }
    ui.action(store,false);
    input.pressed[GLFW_KEY_ESCAPE]=true;
    ui.input(store,input,{},1440,900);
    input.pressed[GLFW_KEY_ESCAPE]=false;
    check(ui.open==id && !ui.confirm);
    ui.action(store,true);
    check(store.poll(true) && s.tracked==id);
    ui.inspect(s.jobs.at(second),{});
    ui.action(store,false);
    check(ui.confirm);
    ui.action(store,false);
    check(!ui.confirm && s.papers().size()==2);
    ui.action(store,false);ui.action(store,true);
    check(store.poll(true) && s.papers().size()==1 && ui.hit(s,6,ui.center(1))==second);
    ui.sync(s,ring,.1f);
    check(!ui.open && !ui.toast);
    auto d=e.deliveryDistrict();
    d.roads=roads;
    Planning guidance{d,s,1,id};
    guidance.run(*e.catalogue,false);
    check(!guidance.line.empty() && currentRoute(guidance,s,{}));
    check(!currentRoute(guidance,s,{42,0,0}) && !currentRoute(guidance,s,{0,0,6}));
    auto untracked=s;
    untracked.track(id,original.attempt);
    check(!currentRoute(guidance,untracked,{}));
    Planning gap{d,s,1,id,0,{180,70,0}};
    gap.run(*e.catalogue,false);
    check(gap.line.empty());
    canvas.start(1440,900);
    world::chart::View view{world::chart::project(d.frame.origin()),15,1440,900};
    inventory::deliveryMap(view,s,guidance.line,0);
    check(!canvas.vertices.empty());
    auto lines=canvas.vertices.size();
    canvas.start(1440,900);
    inventory::deliveryMap(view,s,{},0);
    check(lines>canvas.vertices.size());
    view.move(5000,3000);
    canvas.start(1440,900);
    inventory::deliveryMap(view,s,{},0);
    check(canvas.vertices.empty());
    auto p=d.local(s.client(original).home.site);
    inventory::ClientVisit visits;
    auto speak=[&](Vec3 pos) {visits.advance(s,d,pos,message,.1f,false);};
    speak(p+Vec3{0,0,7});
    check(!visits.speaker);
    speak(p);
    check(visits.speaker && visits.speaker->id==original.sender);
    message.dismiss();
    speak(p);
    check(!visits.speaker && !message.active());
    speak(p+Vec3{0,30,0});
    speak(p);
    check(visits.speaker && visits.speaker->id==original.sender);
    visits.leave(message);
    auto& t=e.truck;
    t.install(directory/Car::stockDrawing);
    t.board();
    t.x=p.x;t.y=p.y;t.heading=s.client(original).home.heading;
    t.settle(p.z);
    auto tile=std::make_shared<world::MapTile>();
    tile->key=world::tileFor(s.client(original).home.site,13);
    world::MapWindow window;
    window[world::MapTile::slot(tile->key)]=tile;
    auto destination=std::make_shared<world::MapTile>();
    destination->key=world::tileFor(s.residents.at(original.recipient).home.site,13);
    window[world::MapTile::slot(destination->key)]=destination;
    e.setMapWindow(window);
    auto wait=[&] {for(int k=0;k<8;++k) e.handovers(.1f,d);};
    t.parking=false;
    wait();check(!store.busy());
    t.parking=true;t.speed=2;
    wait();check(!store.busy());
    t.speed=0;
    t.x+=6;
    wait();check(!store.busy());
    t.x=p.x;
    wait();check(store.poll(true));
    auto crate=s.jobs.at(id).crate;
    check(crate!=0 && s.jobs.at(id).cargo.carrier==e.occupiedCarrier());
    e.handovers(.02f,d);
    check(e.crates.contains(crate));
    Planning leg{d,s,2,id,crate,p};
    leg.run(*e.catalogue,false);
    check(!leg.line.empty() && leg.phase==crate && !currentRoute(guidance,s,{}));
    view={world::chart::project(s.jobs.at(id).cargo.site),16,1440,900};
    canvas.start(1440,900);
    inventory::deliveryMap(view,s,{},e.occupiedCarrier());
    auto attached=canvas.vertices.size();
    t.driving=false;
    canvas.start(1440,900);
    inventory::deliveryMap(view,s,{},e.occupiedCarrier());
    check(canvas.vertices.size()>attached);
    check(e.occupiedCarrier()!=s.jobs.at(id).cargo.carrier);
    t.driving=true;
    e.stepCargo(.01f);
    check(e.crates.at(crate).support==e.occupiedCarrier());
    auto localLoad=e.crates.at(crate).relative.p;
    t.body.z+=.25f;
    e.stepCargo(.005f);
    check(e.crates.at(crate).support==e.occupiedCarrier());
    check(length(e.crates.at(crate).relative.p-localLoad)<.01f);
    t.body.z-=.25f;
    e.stepCargo(.005f);
    std::vector<SceneVertex> vertices;
    e.drawCargo(vertices);
    check(vertices.size()>100);
    auto old=read(path);
    check(old.papers().size()==1 && old.jobs.at(id).crate==crate && old.tracked==id);
#if !ENGINE_RAILWAY
    // A disabled build still restores a legacy vehicle. If the last carrier
    // was rail-only, place its one crate at the saved ground checkpoint.
    check(store.commit(old) && store.poll(true));
    e.crates.clear();
    e.handovers(.02f,d);
    check(e.crates.size()==1 && e.crates.at(crate).support==e.occupiedCarrier());
    s.jobs.at(id).cargo.carrier=railTag | (Id(1)<<32) | 5;
    e.crates.clear();
    e.handovers(.02f,d);
    e.handovers(.02f,d);
    check(!s.jobs.at(id).cargo.carrier && e.crates.size()==1 && !e.crates.at(crate).support);
    s.jobs.at(id).cargo=old.jobs.at(id).cargo;
    e.crates.clear();
    e.handovers(.02f,d);
#endif
    auto beforeShift=e.crates.at(crate).motion;
    e.setFlightOrigin(d.geographic({250,60,0}));
    auto shifted=e.deliveryDistrict();
    check(length(shifted.local(s.jobs.at(id).cargo.site)-e.crates.at(crate).motion.p)<.01f);
    check(length(beforeShift.v-e.crates.at(crate).motion.v)<.001f);
    e.setFlightOrigin(std::nullopt);
    check(length(e.crates.at(crate).motion.p-beforeShift.p)<.02f);
    e.setMapWindow({});
    e.stepCargo(.01f);
    e.handovers(.02f,d);
    check(e.crates.empty());
    e.setMapWindow(window);
    t.x+=10;
    e.handovers(.02f,d);
    check(e.crates.contains(crate) && !e.crates.at(crate).support);
    auto& body=e.crates.at(crate);
    auto targets=e.winchTargets();
    auto target=std::ranges::find_if(targets,[](auto& v){return v.anchor.kind==Winch::Kind::crate;});
    check(target!=targets.end() && e.connectWinch(target->anchor));
    check(t.winch.connected());
    auto fitting=target->anchor;
    auto cable=t.winch;
    cable.translate({-400,100,0});
    check(length(cable.target.point-fitting.point)<.001f);
    auto before=e.winchEnd();
    body.motion.p.x+=.5f;
    check(Vector3Distance(before,e.winchEnd())>0);
    e.disconnectWinch();
    t.driving=false;
    e.boat.aboard=true;
    body.motion.p=e.winchSource().position+Vec3{-8,0,0};
    check(e.connectWinch(fitting) && e.boat.rig.winch.connected());
    e.releaseCrate(crate);
    check(!e.boat.rig.winch.connected());
    e.boat.aboard=false;
    t.driving=true;
    body.motion.p=d.local(s.jobs.at(id).cargo.site);
    auto dest=d.local(s.client(s.jobs.at(id)).home.site);
    speak(dest);
    check(visits.speaker && visits.speaker->id==original.recipient);
    t.x=dest.x;t.y=dest.y;
    wait();check(!store.busy());
    body.motion.p=dest+Vec3{0,0,.3f};
    s.jobs.at(id).cargo.site=d.geographic(body.motion.p);
    body.grounded=true;
    body.motion.v={2,0,0};
    wait();check(!store.busy());
    check(e.connectWinch(fitting));
    body.motion.v=body.motion.w={};
    // A five-second pose checkpoint can race the first settled frame.
    // Publish it, then let the next frame evaluate the handover.
    for(int k=0;k<12 && s.jobs.contains(id);++k) {
        e.handovers(.1f,d);
        if(store.busy()) check(store.poll(true));
    }
    check(!s.jobs.contains(id));
    message.finish();
    check(message.shown().second.starts_with(original.thanks));
    message.finish();
    speak(dest);
    check(!visits.speaker && !message.active());
    e.handovers(.01f,d);
    ui.sync(s,ring,.01f);
    check(!e.activeWinch().connected() && !e.connectWinch(fitting));
    check(ui.toast>0 && s.balance==135+original.pay && s.papers().empty() && !s.tracked && e.crates.empty());
    ui.sync(s,ring,4);
    check(!ui.toast);
    auto debit=s;
    check(debit.transact(-1));
    ui.sync(debit,ring,.01f);
    check(ui.toast>0);
    canvas.start(1440,900);
    ui.wallet(store,true,1440,900);
    check(!canvas.vertices.empty());
    ui.sync(debit,ring,4);
    canvas.start(1440,900);
    ui.wallet(store,false,1440,900);
    check(canvas.vertices.empty());
    Planning refill{d,s};
    refill.run(*e.catalogue,true);
    check(refill.next.jobs.size()==slots*7 && !refill.next.jobs.contains(id));
    check(store.commit(refill.next) && store.poll(true));
    store.flush();
    auto restored=read(path);
    check(restored.balance==135+original.pay && restored.completed.contains(original.key()) && !restored.tracked);
    // Ten papers issued at the same address compete for nine clear poses.
    // Releasing one loaded job must free exactly its spot and cable.
    s=state;
    s.jobs.clear();
    t.x=p.x;t.y=p.y;t.speed=t.sway=0;e.checkpoint=0;
    for(int i=0;i<10;++i) {
        auto copy=original;
        copy.id=s.next++;
        copy.attempt=0;
        copy.slot=i;
        copy.goods+=std::to_string(i);
        s.jobs[copy.id]=copy;
        check(s.accept(copy.id));
    }
    for(int i=0;i<9;++i) {
        for(int k=0;k<12 && !s.jobs.at(s.papers().at(i)).crate;++k) {
            e.handovers(.1f,d);
            if(store.busy()) check(store.poll(true));
        }
        e.handovers(.01f,d);
        check(e.crates.size()==i+1);
    }
    wait();
    if(store.busy()) check(store.poll(true));
    check(e.bedFull && !s.jobs.at(s.papers().back()).crate);
    auto cancel=s.jobs.at(s.papers().front());
    auto hooks=e.winchTargets();
    auto hook=std::ranges::find_if(hooks,[&](auto& h) {
        return h.anchor.kind==Winch::Kind::crate && h.anchor.id==cancel.crate;
    });
    check(hook!=hooks.end() && e.connectWinch(hook->anchor));
    auto cancelled=s;
    check(cancelled.resign(cancel.id,cancel.attempt) && store.commit(cancelled) && store.poll(true));
    e.handovers(.01f,d);
    check(!e.activeWinch().connected() && !e.crates.contains(cancel.crate));
    wait();
    check(store.poll(true));
    e.handovers(.01f,d);
    check(e.crates.size()==9 && !e.bedFull && s.jobs.at(s.papers().back()).crate);
    scene.reset();
    fs::remove_all(path.parent_path());
    return 0;
} catch(const std::exception& e) {std::cerr<<e.what()<<'\n';return 1;}
