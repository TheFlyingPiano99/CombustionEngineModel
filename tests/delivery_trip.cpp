#include "render/scene.hpp"
#include "editor/engine_document.hpp"
#include "render/contracts.hpp"
#include "car/predictive_drive.hpp"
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
static void checkReverseHitch(const fs::path& directory) {
    auto scene=std::make_unique<Scene>();
    auto& t=scene->truck;
    t.install(directory/Car::stockDrawing);
    t.board();
    t.x=-50;t.y=0;t.heading=0;
    const auto floor=scene->truckSurface(t.x,t.y).height;
    t.settle(floor);
    const auto id=trailerTag|12;
    auto& bed=scene->trailers[id];
    bed.id=id;
    bed.place(t.anchor(rig::pintle).position-rig::eye-Vec3{.31f,0,0},0);
    bed.probe([&](float,float){return Car::Ground{.height=floor,.paved=true};});
    t.parking=false;
    t.speed=-.5f;
    check(!scene->hitchCandidate(true)); // outside 30 cm
    bed.translate({.02f,0,0});
    check(scene->hitchCandidate(true)==id);
    t.speed=-1.01f;
    check(!scene->hitchCandidate(true));
    t.speed=0;
    check(!scene->hitchCandidate(true));
    t.speed=.5f;
    check(!scene->hitchCandidate(true));
    t.speed=-1;
    check(scene->hitchCandidate(true)==id);
    bed.translate({.5f,0,0});
    check(!scene->hitchCandidate(true)); // already past the ring
    bed.translate({-.5f,0,0});
    bed.tractor=1;
    check(!scene->hitchCandidate(true));
    bed.tractor.reset();
    bed.supported=false;
    check(!scene->hitchCandidate(true));
    bed.supported=true;
    const auto ring=bed.anchor(rig::eye).position;
    bed.heading=.4f;
    bed.translate(ring-bed.anchor(rig::eye).position);
    check(!scene->hitchCandidate(true));
    bed.heading=0;
    bed.translate(ring-bed.anchor(rig::eye).position-Vec3{.02f,0,0});
    t.speed=-.5f;
    t.gearbox.currentGear=-1;
    scene->advanceTruck(.008f,{});
    check(!t.trailer);
    for(int i=0;i<20 && !t.trailer;++i) scene->advanceTruck(.008f,{});
    check(t.trailer==id && bed.tractor==0 && !t.parking);
    check(length(bed.couplingGap)>.25f && !scene->toggleHitch());
    t.parking=true;
    for(int i=0;i<250;++i) scene->advanceTruck(.008f,{});
    check(t.trailer==id && length(bed.couplingGap)==0);
    check(scene->toggleHitch());
    scene->advanceTruck(.016f,{});
    check(!t.trailer && !bed.tractor);
}

// Exercise the actual yard layout and a loaded, slightly off-centre
// approach. The previous 15 cm hitch would miss the ring throughout.
static void checkYardHitch(const fs::path& directory) {
    const auto doc=engine_document::load<float>(directory/"v8.xml");
    auto engine=doc.assemble(doc.design);
    const auto state=engine.getSceneState(doc.exhaustPipes,doc.tailpipes,true);
    for(auto mount:{garage::Mount::timber,garage::Mount::bare,garage::Mount::crane}) {
        auto scene=std::make_unique<Scene>();
        auto& t=scene->truck;
        t.install(directory/Car::stockDrawing);
        t.fit(mount);
        scene->build(state);
        check(scene->trailers.size()==1 && scene->crates.size()==Scene::practiceCount);
        auto& bed=scene->trailers.begin()->second;
        auto& box=scene->crates.at(Scene::practiceFirst);
        box.motion=bed.frame().world({{0,0,rig::floor+Body::half+.005f}});
        const auto ring=bed.anchor(rig::eye).position;
        const auto start=ring+linearalgebra::rotateZ(bed.heading)*(Vec3{.27f,.18f,0}-rig::pintle);
        t.board();
        t.x=start.x;t.y=start.y;t.heading=bed.heading;
        t.settle(scene->truckSurface(t.x,t.y).height);
        scene->setObserver(scene->truckPosition());
        const auto gap=[&]{return length(t.anchor(rig::pintle).position-bed.anchor(rig::eye).position);};
        for(int i=0;i<30;++i) scene->advanceTruck(1.f/60,{});
        check(box.support==bed.id && !t.trailer && gap()>.30f);
        t.speed=-.65f;
        t.gearbox.currentGear=-1;
        t.parking=false;
        for(int i=0;i<30 && !t.trailer;++i) scene->advanceTruck(1.f/60,{.clutch=true});
        check(t.trailer==bed.id && bed.tractor==0 && gap()>.15f);
        scene->advanceTruck(1.f/60,{.park=true});
        for(int i=0;i<120;++i) scene->advanceTruck(1.f/60,{});
        check(t.parking && gap()<.03f && box.support==bed.id);
        check(scene->toggleHitch());
        for(int i=0;i<30;++i) scene->advanceTruck(1.f/60,{});
        check(!t.trailer && !bed.tractor && box.support==bed.id);
    }
}

int main(int argc,char** argv) try {
    const fs::path directory=argv[1];
    checkReverseHitch(directory);
    if(argc>2 && std::string_view(argv[2])=="--flatbed") checkYardHitch(directory);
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
        if(argc>2 && std::string_view(argv[2])!="--flatbed") {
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
    const auto ref=vehicle_mass::balance(truck_structure::structure(3.36f,-3.14f));
    check(std::abs(ref.mass_kg-1842.241f)<.02f && std::abs(ref.cg.z-1.017825f)<.0001f);
    check(std::abs(ref.mass_kg*(.5f+ref.cg.x/3.36f)-649.653f)<.02f);
    check(std::abs(ref.mass_kg*(.5f-ref.cg.x/3.36f)-1192.589f)<.02f);
    check(Winch::eyes.size()==11 && Winch::fairlead.x==-3.237f);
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
    check(t.hasBed() && t.hasPintle());
    const auto loaded=t.body.mass_kg;
    for(auto mount:{garage::Mount::bare,garage::Mount::crane}) {
        t.fit(mount);
        check(!t.hasBed() && t.hasWinch() && t.hasPintle());
        if(mount==garage::Mount::bare) check(t.body.mass_kg<loaded-100);
        auto decks=e.cargoDecks();
        check(std::ranges::find(decks,e.occupiedCarrier(),&Deck::id)==decks.end());
        wait();
        check(!store.busy() && e.bedMissing && !s.jobs.at(id).crate);
    }
    {
        const Id trailerId=trailerTag|87;
        auto& bed=e.trailers[trailerId];
        bed.id=trailerId;
        auto at=t.anchor({}).position;
        bed.place(at+linearalgebra::rotateZ(t.heading)*(rig::pintle-rig::eye),t.heading);
        auto level=[&](float,float){return Car::Ground{.height=p.z,.paved=true};};
        bed.probe(level);
        t.fit(garage::Mount::bare);
        check(e.toggleHitch() && !e.toggleCrane());
        wait();
        check(!store.busy() && e.bedMissing && !s.jobs.at(id).crate);
        check(e.toggleHitch());
        for(auto device:t.crane.devices) check(t.engine->circuit().motorDraw(device)==0);
        t.fit(garage::Mount::crane);
        t.speed=.6f;
        check(!e.toggleHitch());
        t.speed=0;
        bed.heading+=.4f;
        check(!e.toggleHitch());
        bed.heading=t.heading;
        bed.translate({.31f,0,0});
        check(!e.toggleHitch());
        bed.translate({-.06f,0,0});
        check(e.toggleHitch() && t.trailer==trailerId);
        check(e.toggleHitch() && !t.trailer);
        bed.translate({-.25f,0,0});
        bed.tractor=1;
        check(!e.toggleHitch());
        bed.tractor.reset();
        bed.supported=false;
        check(!e.toggleHitch());
        bed.probe(level);
        check(e.toggleHitch() && t.trailer==trailerId && e.winchTargets().empty());
        auto hitched=e.cargoDecks();
        check(std::ranges::find(hitched,trailerId,&Deck::id)!=hitched.end());
        wait();
        check(e.bedMissing && !store.busy() && !s.jobs.at(id).crate);
        bed.legFloor-=.35f;
        check(!e.toggleHitch() && t.trailer==trailerId);
        bed.probe(level);
        e.crates[9998].support=bed.id;
        check(e.toggleHitch() && !t.trailer && !bed.tractor);
        check(e.crates.at(9998).support==bed.id && e.toggleHitch());
        e.crates.erase(9998);
        // Run all motors from the actual stock engine bus.
        const auto initial=t.battery;
        check(e.toggleCrane());
        Car::Controls keys;
        keys.lamp=true;
        t.advance(.02f,keys,level,{},nullptr,{},false,nullptr,&bed);
        keys.lamp=false;
        for(int i=0;i<20;++i) t.advance(.02f,keys,level,{},nullptr,{},false,nullptr,&bed);
        const auto lit=t.bulbs.front().light,resting=t.volts;
        keys.crane={1,1,1,1};
        for(int i=0;i<30;++i) t.advance(.02f,keys,level,{},nullptr,{},false,nullptr,&bed);
        check(length(t.anchor(rig::pintle).position-bed.anchor(rig::eye).position)<.03f);
        check(bed.fold==1 && t.trailer==trailerId && !e.toggleHitch());
        check(t.crane.slew>0 && t.crane.elevation>Crane::rest && t.crane.extension>0 &&
              t.crane.payout>Crane::clearance && !t.crane.broken);
        check(t.battery<initial && t.volts>0 && t.parking);
        check(t.volts<resting && t.bulbs.front().light<lit);
        const auto payout=t.crane.payout;
        t.advance(.02f,{},level,{},nullptr,{},false,nullptr,&bed);
        check(t.crane.payout==payout);
        for(float amp:t.crane.amps) check(amp==0);
        auto& sample=e.crates[9999];
        sample.motion.p=t.crane.hook.position-Vec3{.32f,0,.17f};
        sample.motion.p.z-=.201f;
        check(!e.craneTarget());
        sample.motion.p.z+=.002f;
        check(e.craneTarget().has_value());
        sample.motion.p.z+=.199f;
        auto choice=e.craneTarget();
        check(choice && choice->kind==Winch::Kind::crate && choice->id==9999);
        e.crates[9998]=sample;
        auto tie=e.craneTarget();
        check(tie && tie->id==9998 && !e.toggleHook(choice));
        e.crates.erase(9998);
        check(e.toggleHook(choice) && t.crane.payout==payout && t.crane.attached());
        auto hook=t.crane.hook.position;
        auto pos=sample.motion.p;
        e.setMapWindow({});
        e.advanceTruck(.02f,keys);
        e.stepCargo(.02f);
        check(e.crates.contains(9999) && t.crane.attached() && t.trailer==bed.id &&
              length(t.crane.hook.position-hook)<.0001f && length(sample.motion.p-pos)<.0001f);
        e.setMapWindow(window);
        check(e.toggleHook({}) && t.crane.payout==payout && length(sample.motion.v)<.001f);
        check(e.toggleHook(choice));
        e.releaseCrate(9999);
        check(!t.crane.attached() && t.crane.payout==payout);
        sample.motion.p=bed.frame().world({{-.60f,.4f,rig::floor+.3f}}).p;
        sample.support=bed.id;
        t.crane.hook.position=sample.motion.p+Vec3{0,0,.37f};
        auto onDeck=e.craneTarget();
        check(onDeck && onDeck->point.z==.37f && e.toggleHook(onDeck) && t.trailer==trailerId);
        // The brake is locked only while operating the crane. Leaving the
        // controls preserves the deployed boom and the attached crate.
        check(e.toggleHook({}));
        e.crates.erase(9999);
        auto& practice=e.crates[Scene::practiceFirst];
        t.crane.hook.position=hook;
        practice.motion.p=hook-Vec3{0,0,.37f};
        check(e.toggleHook(e.craneTarget()));
        const auto extension=t.crane.extension;
        Car::Controls travel{};
        travel.park=true;
        e.advanceTruck(.008f,travel);
        check(t.parking && t.crane.operating);
        check(e.toggleCrane() && !t.crane.operating && !t.crane.secured);
        e.advanceTruck(.008f,travel);
        check(!t.parking && t.crane.attached() && t.crane.extension==extension);
        t.speed=.5f;
        const float initialX=t.x,initialY=t.y;
        e.advanceTruck(.016f,{});
        check(std::hypot(t.x-initialX,t.y-initialY)>.001f && !t.parking &&
              t.crane.target.id==Scene::practiceFirst && !e.toggleCrane());
        t.speed=t.sway=t.yaw=0;
        t.parking=true;
        check(e.toggleCrane() && t.crane.operating);
        practice.motion=bed.frame().world({{-.60f,.4f,rig::floor+.305f}});
        t.crane.hook.position=practice.motion.p+Vec3{0,0,.37f};
        check(e.toggleHook({}) && t.trailer==trailerId);
        for(int i=0;i<20;++i) e.stepCargo(.01f);
        e.handovers(.1f,d);
        check(e.crates.contains(Scene::practiceFirst) && practice.support==bed.id &&
              !store.busy() && !s.jobs.at(id).crate && e.checkpoint==0);
        e.crates.erase(Scene::practiceFirst);
        t.crane.reset();
        for(int i=0;i<60;++i) t.advance(.02f,{},level,{},nullptr,{},false,nullptr,&bed);
        check(e.toggleHitch());
        e.trailers.clear();
        t.settle(p.z);
    }
    t.fit(garage::Mount::timber);
    // The driving exercise now runs on the mapped surface, where the
    // tyres can collect mud. Compare the same clean truck both times.
    float mud=0;
    for(auto& axle:t.axles) for(auto& wheel:axle.wheels) mud+=wheel.tire.mudMass();
    check(std::abs(t.body.mass_kg-mud-loaded)<.02f);
    for(int k=0;k<4;++k) e.handovers(.1f,d);
    check(!store.busy());
    t.driving=false;
    e.handovers(.1f,d);
    t.driving=true;
    e.handovers(.1f,d);
    check(!store.busy() && !s.jobs.at(id).crate);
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
    {
        // Mix two recipients with a practice crate. Both the current job
        // and the untracked job must use their own destination.
        const auto other=Id(812345);
        auto& second=s.jobs[other];
        second=s.jobs.at(id);
        second.recipient=original.sender;
        second.crate=other;
        auto& a=s.residents.at(original.recipient).home.street;
        auto& b=s.residents.at(second.recipient).home.street;
        auto firstAddress=a,secondAddress=b;
        a="1111 EAST ROAD";
        b="2222 WEST ROAD";
        e.setObserver(e.truckPosition());
        const auto carried=e.crates.at(crate);
        e.crates[other].motion.p=carried.motion.p+Vec3{0,1,0};
        e.crates[other].motion.q=linearalgebra::rotateZ(1.2f);
        e.crates[Scene::practiceFirst].motion.p=carried.motion.p+Vec3{0,2,0};
        std::vector<SceneVertex> stamped;
        e.drawCargo(stamped);
        auto matches=[&](unsigned digit) {
            return std::ranges::count_if(stamped,[&](auto& v){
                return v.material.w==-6.75f && v.part==digit*0x41041u;
            });
        };
        check(matches(2)==24 && matches(3)==24);
        e.crates.erase(other);
        e.crates.erase(crate);
        stamped.clear();
        e.drawCargo(stamped);
        check(!stamped.empty() && std::ranges::none_of(stamped,[](auto& v){return v.material.w==-6.75f;}));
        e.crates.erase(Scene::practiceFirst);
        s.jobs.erase(other);
        a=firstAddress;b=secondAddress;
        e.crates.emplace(crate,carried);
    }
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
    e.setObserver({});
    if(argc>2 && std::string_view(argv[2])=="--flatbed") {
        for(int fps:{30,60,144}) {
            Car powered;
            powered.install(directory/Car::stockDrawing);
            powered.fit(garage::Mount::crane);
            powered.board();
            powered.x=powered.y=powered.heading=0;
            powered.settle(0);
            auto& arm=powered.crane;
            arm.operating=true;
            arm.deploy(powered.anchor(arm.tip()));
            auto ground=[](float,float){return Car::Ground{.height=0,.paved=true};};
            auto run=[&](Crane::Axes cmd) {
                Car::Controls keys;
                keys.crane=cmd;
                for(int i=0;i<fps;++i) powered.advance(1.f/fps,keys,ground);
            };
            auto front=[&]{return powered.axles[0].wheels[0].tire.normal+powered.axles[0].wheels[1].tire.normal;};
            run({});
            float before=front();
            run({1,1,1,1});
            run({});
            check(std::abs(front()-before)>5 && !arm.broken && powered.parking);
            const auto peak=arm.elevation;
            run({0,-1,0,0});
            check(peak>arm.elevation && !arm.broken && std::abs(powered.body.roll)<.2f);
            const auto held=arm.payout;
            run({});
            check(arm.payout==held && std::isfinite(front()));
        }
        // Replay the local manoeuvres at metre precision, with the parked
        // loader as the datum. The district fixture supplies both stops.
        auto& body=e.crates.at(crate);
        Car loader;
        loader.install(directory/Car::stockDrawing);
        loader.fit(garage::Mount::crane);
        loader.board();
        auto& bus=loader.engine->circuit();
        bus.setBatteryMaster(true);
        const auto initial=bus.getStatus().batteryCharge;
        auto& c=loader.crane;
        c.operating=true;
        c.elevation=.5f;
        c.slew=.85f;
        const auto offset=rig::pintle-rig::eye;
        c.extension=(rig::spindle.x-offset.x-rig::sheave+rig::guideHeight*std::sin(c.elevation))/
                    std::cos(c.elevation)-rig::nested;
        float zero=c.tip().z-rig::block+c.extension;
        c.payout=zero-localLoad.z-.37f;
        c.deploy({c.tip(),{}});
        const Vec3 eye{0,0,.37f};
        auto source=c.hook.position-localLoad-eye;
        t.heading=0;
        t.x=source.x;t.y=source.y;
        t.settle(0);
        auto decks=e.cargoDecks();
        auto timber=std::ranges::find(decks,body.support,&Deck::id);
        check(timber!=decks.end());
        body.motion=timber->frame.world({localLoad});
        auto& b=e.trailers[trailerTag|42];
        b.id=trailerTag|42;
        b.place(offset,0);
        auto level=[](float,float){return Car::Ground{.height=0,.paved=true};};
        b.probe(level);
        constexpr float dt=.002f;
        auto contact=[&] {
            std::array<Deck,2> frames{*timber,Deck{b.id,b.frame(),Flatbed::boards}};
            body.advance(dt,{0},frames);
            auto& bed=frames.back();
            b.impulse(bed.impulse,bed.moment-cross(bed.frame.q*Flatbed::cg,bed.impulse));
        };
        auto lift=[&](Crane::Axes cmd) {
            c.contacts(bus,cmd);
            bus.step(dt,0,false,0);
            auto arm=body.motion.q*eye;
            c.fitting={body.motion.p+arm,body.motion.velocity(arm)};
            c.impulse={};
            c.swing(dt,{c.tip(),c.tipRate});
            c.move(dt,bus,bus.busVoltage());
            if(c.attached()) c.applyEye(body,eye,c.impulse,dt);
            contact();
            b.advance(dt,{},0,true);
            check(!c.broken && !c.overload);
        };
        auto hold=[&](int count){for(int i=0;i<count;++i) lift({});};
        auto move=[&](int axis,float& value,float target) {
            for(int i=0;i<8000 && std::abs(value-target)>.002f;++i) {
                Crane::Axes cmd{};
                cmd[axis]=value>target?-1:1;
                lift(cmd);
            }
            check(std::abs(value-target)<.003f);
        };
        hold(500);
        check(body.support==timber->id && length(body.motion.p+body.motion.q*eye-c.hook.position)<.2f);
        c.target={Winch::Kind::crate,crate,eye};
        move(3,c.payout,zero-2.67f);
        hold(500);
        check(!body.grounded && !body.support);
        move(0,c.slew,0);
        hold(11000);
        const auto empty=b.centre.z;
        move(3,c.payout,zero-1.535f);
        hold(750);
        check(body.grounded && body.support==b.id);
        c.release();
        hold(1000);
        check(b.centre.z<empty && bus.getStatus().batteryCharge<initial);
        // Back the timber T4 up to the loaded trailer. Drive its pintle
        // through a reverse, a stop and a forward pass over a left bump.
        t.x=t.y=0;
        t.settle(0);
        check(e.toggleHitch() && t.trailer==b.id);
        timber->frame=e.cargoDecks().front().frame;
        float roll=0;
        for(int i=0;i<4500;++i) {
            float v=std::clamp((i-1000)*dt,-1.f,1.f)*std::min(1.f,std::min(i,4500-i)*dt);
            t.speed=v;
            b.wheels[0].floor=i>=2300 && i<=2800?.0225f*(1-std::cos((i-2300)*.01256637f)):0;
            timber->frame.p=t.anchor({}).position;
            timber->frame.v=t.anchor({}).velocity;
            contact();
            b.advance(dt,t.anchor(rig::pintle),0,i>=4499);
            t.x+=v*dt;
            roll=std::max(roll,std::abs(b.roll));
            const float gap=length(b.anchor(rig::eye).position-t.anchor(rig::pintle).position);
            const auto local=b.frame().local(body.motion).p;
            if(gap>.04f || std::abs(local.x)>.7f || std::abs(local.y)>.6f)
                std::cerr<<"Step "<<i<<" hitch "<<gap<<" parcel "<<local.x<<", "<<local.y<<", "<<local.z<<std::endl;
            check(b.tractor && gap<.04f && std::abs(local.x)<.7f && std::abs(local.y)<.6f);
        }
        check(roll>.005f && body.support==b.id && body.grounded);
        t.speed=0;
        for(int i=0;i<500;++i) {
            contact();
            b.advance(dt,t.anchor(rig::pintle),0,true);
        }
        check(body.grounded && length(body.motion.v)<.1f);
        auto dest=d.local(s.client(s.jobs.at(id)).home.site);
        auto shift=dest+Vec3{0,0,1.18f}-body.motion.p;
        t.x+=shift.x;t.y+=shift.y;t.settle(shift.z);
        b.translate(shift);
        body.motion.p+=shift;
        auto& saved=s.jobs.at(id).cargo;
        saved.site=d.geographic(body.motion.p);
        saved.carrier=b.id;
        saved.local=body.relative.p;
        auto frozen=body.motion.p;
        e.setMapWindow({});
        e.stepCargo(.02f);
        e.handovers(.02f,d);
        check(e.crates.contains(crate) && length(body.motion.p-frozen)<.001f && body.support==b.id);
        e.setMapWindow(window);
        check(body.grounded && s.jobs.at(id).crate==crate && !store.busy());
        for(int i=0;i<16;++i) {
            e.handovers(.1f,d);
            if(store.busy()) check(store.poll(true));
        }
        check(e.crates.empty() && s.balance==135+original.pay && read(path).balance==s.balance);
        fs::remove_all(path.parent_path());
        return 0;
    }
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
    // A replacement in the same yard must never inherit a missing trailer's parcel.
    s.jobs.at(id).cargo.carrier=trailerTag|155;
    e.trailers[trailerTag|156].id=trailerTag|156;
    e.crates.clear();
    e.handovers(.02f,d);
    e.handovers(.02f,d);
    check(e.crates.size()==1 && !e.crates.at(crate).support && !s.jobs.at(id).cargo.carrier);
    e.trailers.clear();
    s.jobs.at(id).cargo=old.jobs.at(id).cargo;
    e.crates.clear();
    e.handovers(.02f,d);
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
    for(bool launch:{false,true}) {
        t.driving=!launch;
        e.boat.aboard=launch;
        const auto key=trailerTag|89;
        auto& bed=e.trailers[key];
        bed.id=key;
        bed.place(e.winchSource().position+Vec3{-8,0,-.8f},0);
        auto eyes=[&] {
            auto list=e.winchTargets();
            std::erase_if(list,[](const auto& m){return m.anchor.kind!=Winch::Kind::trailer;});
            return list;
        };
        bed.tractor=0;
        check(eyes().empty());
        bed.tractor.reset();
        auto list=eyes();
        check(list.size()==4 && e.connectWinch(list.front().anchor));
        auto& drum=launch?e.boat.rig.winch:t.winch;
        auto point=drum.target.point;
        auto copy=drum;
        copy.translate({20,30,0});
        check(length(copy.target.point-point)<.001f);
        auto end=e.winchEnd();
        bed.translate({-.2f,0,0});
        check(Vector3Distance(end,e.winchEnd())>0);
        t.driving=launch;
        e.boat.aboard=!launch;
        check(eyes().empty() && !e.connectWinch(list.back().anchor));
        t.driving=!launch;
        e.boat.aboard=launch;
        if(launch) e.advanceLaunch(.008f,{});
        else e.advanceTruck(.008f,{});
        // The first ground probe pays out enough slack for the terrain.
        // Reel against the sampled path, then check both force and moment.
        drum.paid-=.35f;
        const auto vx=bed.velocity.x,yaw=bed.yaw;
        if(launch) e.advanceLaunch(.008f,{});
        else e.advanceTruck(.008f,{});
        check(drum.connected() && drum.tension>0);
        check(bed.velocity.x>vx && std::abs(bed.yaw-yaw)>.0001f);
        e.disconnectWinch();
        check(!drum.connected() && eyes().size()==4);
        e.trailers.erase(key);
    }
    t.driving=true;
    e.boat.aboard=false;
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
