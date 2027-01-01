#include "railway_fixture.hpp"
#include "car/route_traffic.hpp"
#include "delivery/routes.hpp"
#include "railway/runtime.hpp"
#include "render/route_steel.hpp"
#include <iostream>
#include <fstream>

using namespace SimulatorSandbox;

namespace {
void require(bool ok,const char* why) {
    if(!ok) throw std::runtime_error(why);
}
// Optional raw worker snapshots for offline inspection, independent of GPU availability.
void capture(const char* label,const trains::Simulation::Visual& frame) {
    auto root=std::getenv("ENGINE_RAILWAY_CAPTURE");
    if(!root) return;
    std::ofstream out(std::filesystem::path(root)/(std::string(label)+".bin"),std::ios::binary);
    out.write(reinterpret_cast<const char*>(frame.vertices.data()),frame.vertices.size()*sizeof(SceneVertex));
    require(bool(out),"railway snapshot write");
}
void plumes() {
    clouds::Cloud cloud;
    clouds::Source chimney;
    chimney.flow=.7f;
    chimney.wind={1,0,0};
    chimney.colour={.24f,.2f,.21f};
    chimney.velocity={0,0,5};
    clouds::Surface mesh;
    for(int i=0;i<1200;++i) cloud.advance(chimney,.02,false);
    cloud.mesh(chimney,false,mesh);
    const auto full=mesh.indices.size();
    require(cloud.count()<=96 && full>5500,"chimney residency");
    require(mesh.vertices.back().position.x>3,"crosswind");
    std::vector<bool> connected(mesh.vertices.size());
    connected[0]=true;
    for(size_t j=0;j<full;j+=3) {
        auto a=mesh.indices[j],b=mesh.indices[j+1],c=mesh.indices[j+2];
        require(connected.at(a)||connected.at(b)||connected.at(c),"detached plume");
        connected[a]=connected[b]=connected[c]=true;
    }
    for(auto& v:mesh.vertices)
        require(std::isfinite(Vector3Length(v.position)) && Vector3Length(v.normal)>.99,"invalid ring");
    for(int i=0;i<100;++i) {
        chimney.origin.x+=.3f;
        cloud.advance(chimney,.02,true);
    }
    cloud.mesh(chimney,true,mesh);
    require(cloud.count()<=24 && mesh.indices.size()<full/4 && mesh.vertices.front().position.x>28,"far plume");
    const auto first=mesh.vertices.front().position;
    const auto last=mesh.vertices.back().position;
    Vector3 shift{2500,-670,12};
    chimney.origin=Vector3Add(chimney.origin,shift);
    cloud.rebase([&](Vector3 p){return Vector3Add(p,shift);});
    cloud.mesh(chimney,true,mesh);
    require(Vector3Distance(mesh.vertices.front().position,Vector3Add(first,shift))<.003f &&
            Vector3Distance(mesh.vertices.back().position,Vector3Add(last,shift))<.003f,"plume rebase");
    for(int i=0;i<120;++i) {
        bool far=(i/20)%2;
        cloud.advance(chimney,.02,far);
        cloud.mesh(chimney,far,mesh);
        require(mesh.indices.size()==6*(far?6:12)*(cloud.count()-1),"ring discontinuity");
    }
    chimney.flow=0;
    for(int i=0;i<500;++i) cloud.advance(chimney,.02,true);
    require(!cloud.count(),"expired plume");
}
void stationData() {
    using namespace trains;
    int count=0;
    auto get=[&](const std::string& url,std::string& out,std::stop_token) {
        ++count;
        require(url.starts_with("https://example.invalid/?data="),"station query");
        out=R"({"elements":[
            {"type":"node","id":13,"tags":{"railway":"station","name":"Mühlau"},"lat":47,"lon":19},
            {"type":"node","id":13,"tags":{"railway":"station","name":"Mühlau"},"lat":47,"lon":19},
            {"type":"way","id":14,"tags":{"railway":"platform","name":"Gleis 1"},"center":{"lat":47,"lon":19}},
            {"type":"node","id":15,"tags":{"railway":"halt","name":"Bad"},"lat":98,"lon":19}
        ]})";
        return true;
    };
    auto file=std::filesystem::temp_directory_path()/("railway-"+std::to_string(
        std::chrono::steady_clock::now().time_since_epoch().count())+".sqlite");
    auto tile=world::tileFor({47,19},12);
    std::stop_source cancel;
    auto fetch=[&] {return StationStream::fetch(tile,file,"https://example.invalid/",get,cancel.get_token());};
    auto data=fetch();
    require(data.size()==2 && data.front().name=="Mühlau" && data.back().platform,"station record");
    require(fetch().size()==2 && count==1,"station cache");
    auto now=std::time(nullptr)+86401;
    int attempts=0;
    for(std::string reply:{"",R"({"remark":"timeout","elements":[]})","HTTP 429"}) {
        std::time_t expires=1;
        auto stale=StationStream::fetch(tile,file,"https://example.invalid/",
            [&](const auto&,auto& body,auto){++attempts; body=reply;return reply!="HTTP 429";},{},now,&expires);
        require(stale.size()==2 && stale.front().id=="node/13" && !expires,"stale cache fallback");
    }
    std::time_t expiry=0;
    auto refreshed=StationStream::fetch(tile,file,"https://example.invalid/",get,{},now,&expiry);
    require(attempts==3 && count==2 && refreshed.size()==2 && expiry==now+86400,"expired tile refresh");
    ++tile.x;
    cancel.request_stop();
    require(fetch().empty() && count==2,"cancelled fetch");
    auto failed=StationStream::fetch(tile,file,"https://example.invalid/",
        [](const auto&,auto& body,auto){body=R"({"remark":"timeout","elements":[]})";return true;},{});
    require(failed.empty(),"partial overpass data");
    std::filesystem::remove(file);
}
void liveService() {
    using namespace trains;
    railway_fixture::District district(false);
    auto& track=district.track;
    Simulation sim;
    Simulation::Input input;
    input.network=std::make_shared<trains::Network>(graph(track),track.curves,track.turnouts,track.contacts);
    input.liveOnly=true;
    input.origin={47,19,0};
    auto tile=world::tileFor(input.origin,12);
    auto publish=[&](auto key,Places stops) {
        sim.provider.latest.store(std::make_shared<StationStream::Result>(key,std::move(stops)));
        input.utc+=.1;
        auto result=sim.advance(input,12,1./120);
        require(sim.error.empty(),sim.error.c_str());
        if(sim.train) {
            const auto& stops=result->atlas.stations;
            require(stops && stops->size()==3 && stops->at(1).name==sim.train->service.stops[1].name,
                    "live platforms duplicated on atlas");
            const auto marker=sim.train->path.at(sim.train->markers.front()).position;
            require(std::abs(stops->front().position.x-marker.x)<.001,"atlas moved an occupied berth");
        } else require(!result->atlas.train && !result->atlas.stations,"unresolved service pinned");
        return result->message;
    };
    auto west=parsePlaces(R"({"elements":[
        {"type":"node","id":13,"tags":{"railway":"station","name":"Mühlau"},"lat":47,"lon":18.99685},
        {"type":"way","id":14,"tags":{"railway":"platform"},"center":{"lat":47,"lon":18.99685}},
        {"type":"relation","id":22,"tags":{"public_transport":"stop_area","name":"Mühlau"},
         "members":[{"type":"node","ref":13},{"type":"way","ref":14}],"center":{"lat":47,"lon":18.99685}},
        {"type":"node","id":16,"tags":{"railway":"halt","name":"Hársfa"},"lat":47.00003,"lon":18.9998},
        {"type":"node","id":17,"tags":{"railway":"station","name":"Bridge","layer":"1"},"lat":47,"lon":19.001},
        {"type":"node","id":18,"tags":{"railway":"station","name":"Diamond"},"lat":47,"lon":19.00204},
        {"type":"node","id":19,"tags":{"railway":"station","name":"Road"},"lat":47,"lon":19.00263}
    ]})");
    require(!publish(tile,west).empty() && !sim.train,"unsafe station occupied");
    auto east=tile;
    ++east.x;
    Places more{west[3],{"node/42","Épernay",{46.99998,19.00138,0}}};
    publish(east,more);
    require(sim.train && sim.sites.size()==3 && sim.train->service.live,"late binding");
    auto& t=*sim.train;
    require(t.service.stops[0].station=="relation/22" && t.service.stops[1].name=="Hársfa" &&
            t.service.stops[2].name=="Épernay" && sim.sites.front().platforms==std::vector<std::string>{"way/14"},
            "station group identity");
    require(!platformFits(t.path,246,32.6) && !platformFits(t.path,500,32.6) &&
            !platformFits(t.path,120,32.6) && !platformFits(t.path,t.centre,140),
            "unsafe berth accepted");
    auto ambiguous=std::make_shared<trains::Network>(*input.network);
    ambiguous->curves.push_back(ambiguous->curves.front());
    auto duplicate=t.path;
    duplicate.network=ambiguous;
    require(match(west,world::LocalFrame(input.origin),duplicate,32.6).empty(),"ambiguous station");
    auto stationView=sim.draw(input);
    require(!stationView->vertices.empty() && sim.scenery.buildings.size()==3,"live platforms");
    for(auto& site:sim.scenery.buildings) {
        require(site.up.z==1 && site.tangent.z==0,"station leaning with the track");
    }
    auto original=sim.scenery.mesh;
    auto later=input;
    later.utc+=900;
    auto atQuarter=sim.draw(later);
    require(sim.scenery.mesh==original && atQuarter->vertices.size()==stationView->vertices.size(),
            "clock change rebuilt station walls");
    size_t moved=0;
    for(size_t i=original->size();i<stationView->vertices.size();++i)
        if(Vector3Distance(atQuarter->vertices[i].position,stationView->vertices[i].position)>.01f) ++moved;
    require(moved>200 && moved<1000,"clock hands did not follow simulation time");
    capture("live",*stationView);
    auto old=t.markers;
    west[2].location.longitude_deg+=.0002;
    publish(tile,west);
    require(t.markers==old && t.centre==old.front() && std::abs(sim.sites.front().s-old.front())>10,"moved berth");
    for(int i=1;i<=20;++i) {
        input.utc=i;
        sim.advance(input,120,1./120);
    }
    require(!t.waiting && t.centre>old.front(),"live departure");
}
void throws() {
    using namespace trains;
    using namespace route_draw;
    railway_fixture::District district(false);
    auto& track=district.track;
    auto net=std::make_shared<trains::Network>(graph(track),track.curves,track.turnouts,track.contacts);
    auto& layout=net->layouts.at(0);
    require(layout.fitted,"turnout faces did not meet");
    for(double fraction:{0.,.5,1.}) {
        Details mesh;
        blades(mesh,net->curves,layout,fraction);
        for(int i=0;i<2;++i) {
            auto& leg=layout.legs[i];
            auto& curve=net->curves[leg.route];
            require(leg.slot(leg.distance((leg.nose+leg.wing)*.5)) && leg.nose>leg.wing+.045,"flangeway");
            for(double f:{0.,.5,1.}) {
                auto s=leg.distance(leg.nose+leg.taper*f);
                auto section=ringAt(curve.at(s));
                frog(section,leg,s);
                auto k=leg.face();
                require(std::abs(length(section.inner[k]-section.inner[1-k])-1.435)<1e-6 &&
                        std::abs(length(section.outer[k]-section.inner[k])-headWidth*f)<1e-6,
                        "frog width or running face");
            }
            auto p=curve.at(leg.tip);
            auto ring=ringAt(p);
            auto fixed=ring.inner[1-leg.face()];
            double distance=1e6;
            for(auto& part:mesh.parts) if(part.route==leg.route && part.kind==Kind::steel) {
                for(auto v:part.top) if(std::abs(dot(v-p.position,p.tangent))<.0001)
                    distance=std::min(distance,length(v-fixed));
            }
            double opening=(i?1-fraction:fraction)*SwitchLayout::throwMetres;
            require(std::abs(distance+opening-1.435)<.001,"blade seat or throw");
            Details guard;
            checkRail(guard,curve,leg);
            require(!guard.parts.empty(),"missing check rail");
        }
    }
    // A yard with insufficient room for a service still has a live stand.
    net->edges.clear();
    Simulation sim;
    Simulation::Input input;
    input.network=net;
    auto& pivot=net->points.front();
    input.eye=net->curves[pivot.through].at(pivot.throughDistance).position;
    sim.advance(input,1,1./120);
    auto normal=sim.draw(input);
    require(!sim.train && normal->levers.size()==1,"isolated turnout");
    std::vector<std::byte> mapped(Upload::capacity);
    input.upload=std::make_shared<Upload>(mapped);
    auto parked=sim.draw(input);
    require(parked && parked->slice && parked->slice->scenery && !parked->slice->count &&
            parked->slice->scenery->count==normal->vertices.size(),"seated turnout missing from resident mesh");
    auto written=input.upload->bytes.load();
    auto reused=sim.draw(input);
    require(reused && reused->slice->scenery==parked->slice->scenery &&
            input.upload->bytes==written && reused->levers.size()==1,"stationary turnout reuploaded");
    reused.reset();
    input.pickedLever=normal->levers.front().first;
    ++input.throwNumber;
    sim.advance(input,1,1./120);
    sim.advance(input,48,1./120);
    auto midway=sim.draw(input);
    require(midway && midway->slice && midway->slice->count && !midway->slice->scenery,
            "moving switch remained in stationary range");
    auto& state=sim.switches.at(0);
    require(std::abs(state.fraction-.5)<.001 &&
            length(midway->levers[0].second-normal->levers[0].second)>.3,"linkage");
    state.failed=true;
    ++input.throwNumber;
    require(sim.advance(input,60,1./120)->message=="Point detector failed" &&
            !state.confirmed(1,true),"failed throw");
    state.failed=false;
    sim.advance(input,60,1./120);
    require(state.fraction==1,"failed to seat");
    auto reverse=sim.draw(input);
    require(reverse && reverse->slice && reverse->slice->scenery && !reverse->slice->count &&
            reverse->slice->scenery!=parked->slice->scenery &&
            length(reverse->levers.front().second-parked->levers.front().second)>.6,
            "reverse switch reused the normal mesh");
    state.request(true,7);
    ++input.throwNumber;
    require(sim.advance(input,1,1./120)->message=="Points locked by train" && state.confirmed(7,true),
            "manual override of protected switch");
}
// Both timetables share a district with two directed road trips. Use recorded
// Overpass-shaped input so the streamed case is deterministic and offline.
void districtTrip(bool live) {
    using namespace trains;
    railway_fixture::District district(false);
    auto& track=district.track;
    auto roads=traffic::fromCurves(graph(track),track.curves,false,true,track.turnouts,track.contacts);
    Simulation sim;
    Simulation::Input input;
    input.network=roads.rail;
    input.origin={47,19,0};
    input.liveOnly=live;
    input.eye={200,0,20};
    input.gates.push_back({74,200,0,7,0,false,true});
    if(live) {
        require(!sim.advance(input,12,1./120)->message.empty() && !sim.train,"live schedule dispatched early");
        auto places=parsePlaces(R"({"elements":[
            {"type":"node","id":13,"tags":{"railway":"station","name":"Mühlau"},"lat":47,"lon":18.99685},
            {"type":"node","id":16,"tags":{"railway":"halt","name":"Hársfa"},"lat":47.00003,"lon":18.9998},
            {"type":"node","id":42,"tags":{"railway":"station","name":"Épernay"},"lat":47,"lon":19.00328}
        ]})");
        sim.provider.latest.store(std::make_shared<StationStream::Result>(world::tileFor(input.origin,12),places));
    }
    auto& gate=district.gate;
    traffic::Driver motorist,courier;
    auto route=[&](float sign) {
        auto access=[&](float y){return delivery::nearest(roads,{200+sign*1.6f,y,NAN});};
        auto plan=delivery::shortest(roads,access(-44*sign),access(44*sign));
        require(plan.length()>85 && plan.length()<90,"missing road trip across rails");
        return plan;
    };
    motorist.assign(route(-1));
    delivery::State jobs;
    jobs.next=4;
    jobs.jobs[3]={3,1,2};
    jobs.jobs[3].pay=500;
    require(jobs.accept(3) && jobs.load(3,4,{{},Id(1)<<48}),"delivery pickup");
    bool requested=false,stopped=false,protectedPass=false,released=false,indicated=false;
    for(int tick=1;tick<=7500;++tick) {
        input.utc=.1*tick;
        auto& report=input.gates[0];
        report.closed=gate.closed();
        report.clear=std::abs(motorist.pose.p.y)>7 && (!requested || std::abs(courier.pose.p.y)>7);
        auto state=sim.advance(input,12,1./120);
        require(sim.train && sim.error.empty(),"train did not bind district");
        auto& train=*sim.train;
        if(train.tail()<120 && train.lead()>120) {
            require(sim.switches.at(0).confirmed(train.service.id,false),"incorrect through indication");
            indicated=true;
        }
        bool hold=state->holds.contains(74);
        if(hold && !requested) {
            requested=true;
            courier.assign(route(1));
        }
        if(train.direction>0 && train.tail()<500 && train.lead()>506) {
            require(hold && report.clear && report.closed,"train crossed an open road");
            protectedPass=true;
        }
        gate.request(hold);
        gate.advance(.1f,!report.clear);
        if(protectedPass && !gate.active()) released=true;
        std::vector<traffic::Barrier> barriers;
        if(gate.active()) for(float y:{-8.f,8.f}) barriers.push_back({200,y,4,1,0,5,.25f,1,0});
        for(int i=0;i<3;++i) {
            motorist.advance(1.f/30,barriers,false,false,false);
            if(requested) courier.advance(1.f/30,barriers,false,false,false);
        }
        if(requested && gate.active()) {
            require(courier.pose.p.y< -7 || courier.finished,"delivery entered a closed crossing");
            if(courier.progress>20 && courier.pose.speed<.05f) stopped=true;
        }
        if(released && courier.finished && train.arrivals>=2) break;
    }
    require(indicated && motorist.finished && protectedPass && stopped && released &&
            courier.finished && sim.train->arrivals>=2,"district replay incomplete");
    require(jobs.deliver(3,4,5) && !jobs.deliver(3,4,5) && jobs.balance==500,"district payment");
}

void busyStation() {
    using namespace trains;
    railway_fixture::District district(false);
    auto& track=district.track;
    Simulation sim;
    Simulation::Input input;
    input.network=traffic::fromCurves(graph(track),track.curves,false,true,track.turnouts,track.contacts).rail;
    input.eye={155,0,15};
    input.gates.push_back({74,200,0,7,0,false,false});
    input.loads={1,{{73,wagonId(1,5)}}};
    std::vector<std::byte> mapped(Upload::capacity);
    input.upload=std::make_shared<Upload>(mapped);
    auto advance=[&] {input.utc+=.1;return sim.advance(input,12,1./120);};
    auto state=advance();
    auto& main=*sim.train;
    for(int i=0;i<2000 && !state->holds.contains(74);++i) state=advance();
    require(state->holds.contains(74) && main.speed>0,"crossing approach");
    Service local;
    local.id=3;
    local.add(Type::tank);
    local.speed=7;
    local.repeat=600;
    local.stops={{"Quay",.20,0,1},{"Market",.80,60,1}};
    auto line=Path::select(input.network,{155,-50,0},90,[](const Path& p){return p.metres<110;});
    Train shuttle(std::move(local),std::move(line),input.utc);
    auto blocks=sim.dispatch.blocks(shuttle.path);
    auto stepShuttle=[&] {
        shuttle.authority=sim.dispatch.authority(shuttle.service.id,blocks,shuttle.lead(),shuttle.tail(),60,false);
        for(int i=0;i<12;++i) shuttle.step(1./120,input.utc,Train::Detail::near);
        require(shuttle.lead()<42,"shuttle entered protected diamond");
    };
    // Delay retirement of all three frames and inject a lateral overload on
    // the loaded A4 at the approach to the obstructed level crossing.
    std::array<std::shared_ptr<Simulation::Visual>,3> frames;
    for(auto& f:frames) {
        f=sim.draw(input);
        require(f && f->slice && f->slice->count,"missing station frame");
    }
    auto& wagon=main.bodies.back();
    auto s=main.position(4);
    main.suspend(wagon,spec(Type::stake),main.pose(4),8,s,.18);
    require(main.emergency && wagon.derailed && wagon.payload==delivery::Body::mass,"loaded derailment");
    for(int i=0;i<300;++i) {
        state=advance();
        stepShuttle();
        require(state->holds.contains(74) && main.lead()<500 && wagon.payload==delivery::Body::mass,
                "wreck released gate or crate");
        if(i%100==0) require(!sim.draw(input) && frames.back()->slice->count,"lost last complete frame");
    }
    require(main.settled() && shuttle.speed<.05 && shuttle.centre>20.5 && input.upload->dropped==3,
            "station replay did not settle");
    ++input.recoverNumber;
    advance();
    require(main.emergency,"recovery through obstruction");
    input.gates.front().clear=input.gates.front().closed=true;
    ++input.recoverNumber;
    state=advance();
    frames.front().reset();
    auto restored=sim.draw(input);
    require(!main.emergency && state->holds.contains(74) && restored && restored->slice &&
            restored->slice->offset==0 && main.payloadMass==delivery::Body::mass,"station recovery");
}
void cargoHandoff() {
    using namespace trains;
    railway_fixture::District district(false);
    auto& track=district.track;
    Simulation sim;
    Simulation::Input input;
    input.network=std::make_shared<trains::Network>(graph(track),track.curves,track.turnouts,track.contacts);
    input.close=500;
    auto tick=[&] {input.utc+=1./120;return sim.advance(input,1,1./120);};
    auto wagon=wagonId(1,5),other=wagonId(1,4);
    input.loads={1,{{81,wagon},{82,wagon},{83,wagonId(1,2)},{84,wagonId(2,5)}}};
    auto receipt=tick();
    auto& t=*sim.train;
    auto& b=t.bodies.back();
    constexpr auto mass=delivery::Body::mass;
    require(receipt->tick==1 && receipt->accepted==1 && receipt->decks.size()==2 &&
            receipt->rejected==std::set<Id>{83,84} && b.payload==2*mass,"unresolved cargo accepted");
    input.loads={3,{{81,other}}};
    auto moved=tick();
    require(moved->tick==2 && moved->accepted==3 && !b.payload && t.payloadMass==mass &&
            t.bodies[3].payload==mass && moved->rejected.empty(),"transfer or release lost");
    input.loads={2,{{82,wagon}}};
    require(tick()->accepted==3 && !b.payload && t.payloadMass==mass,"stale load resurrected");
    input.loads={4,{{81,wagon}}};
    tick();
    t.emergency=b.derailed=b.grounded=true;
    b.freePose=t.path.at(t.position(4));
    b.freePose.position.y+=2;
    auto wreck=tick();
    require(wreck->decks.back().id==wagon && b.payload==mass &&
            std::abs(wreck->decks.back().frame.p.y-b.freePose.position.y)<.01,"wreck deck missing");
    input.eye={5000,0,0};
    ++input.recoverNumber;
    auto recovery=tick();
    require(!t.emergency && recovery->decks.empty() && t.payloadMass==mass,"remote recovery lost cargo");
    input.eye={};
    auto back=tick();
    require(back->accepted==4 && back->decks.size()==2 && b.payload==mass &&
            std::abs(back->decks.back().frame.p.y-wreck->decks.back().frame.p.y)>1,"return from recovery");
    input.loads={5,{}};
    require(tick()->accepted==5 && !b.payload && !t.payloadMass,"last crate release");
}
void remoteJourney() {
    using namespace trains;
    railway_fixture::District district(false);
    auto& track=district.track;
    auto net=std::make_shared<trains::Network>(graph(track),track.curves,track.turnouts,track.contacts);
    Simulation sim;
    Simulation::Input input;
    input.network=net;
    input.gates.push_back({74,200,0,7,0,false,true});
    input.eye={5000,0,0};
    auto tick=[&](unsigned steps=24) {
        input.utc+=steps/120.;
        return sim.advance(input,steps,1./120);
    };
    tick();
    auto& t=*sim.train;
    input.loads={1,{{73,wagonId(t.service.id,5)}}};
    input.gates.clear();
    auto missing=std::make_shared<trains::Network>(*net);
    missing->edges.clear();
    input.network=missing;
    auto start=t.centre;
    for(int i=0;i<80;++i) tick();
    require(sim.held && t.centre==start,"missing link entered");
    auto broken=std::make_shared<trains::Network>(*net);
    for(auto& edge:broken->edges) edge.exits.clear();
    input.network=broken;
    bool slowed=false;
    for(int i=0;i<100;++i) {
        auto speed=t.speed;
        tick();
        if(speed>.2 && t.speed<speed) slowed=true;
    }
    require(sim.held && t.centre>start && t.lead()<120 && t.speed<.05 && slowed,"missing exit brake");
    input.network=net;
    tick();
    input.network.reset();
    bool remote=false,clear=false,turnout=false,departed=false;
    for(int i=0;i<2200;++i) {
        auto control=tick();
        if(t.direction==1 && t.lead()>121 && t.tail()<118) {
            require(sim.switches.at(0).owner==t.service.id,"hidden switch release");
            turnout=true;
        }
        if(control->remoteClosed.contains(74)) remote=true;
        if(t.lead()>501 && t.tail()<500 && t.direction==1)
            require(control->remoteClosed.contains(74),"hidden crossing unprotected");
        if(remote && !control->holds.contains(74)) clear=true;
        if(clear && t.direction<0 && t.waiting) {departed=true;break;}
    }
    require(turnout && remote && clear && departed && t.arrivals==3 && !t.bodySteps,"unseen reversal");
    require(!sim.cloud.count() && sim.history.size()==35,"hidden plume cost");
    auto events=t.arrivals;
    auto centre=t.centre;
    double phase=t.bodies.front().spin+t.unseenTravel/spec(Type::tank).radius;
    for(int i=0;i<8;++i) {
        input.eye=t.path.at(centre).position;
        tick(1);
        auto frame=sim.draw(input);
        require(sim.cloud.count()>12 && frame && !frame->vertices.empty() && frame->cards.empty(),"cold return");
        require(t.centre==centre && t.service.id==1 && t.arrivals==events &&
                t.bodies.back().payload==delivery::Body::mass &&
                std::abs(t.bodies.front().spin-phase)<1e-6,"duplicate stop, wheel or load discontinuity");
        input.eye={5000,0,0};
        tick(24);
        require(sim.draw(input)->vertices.empty(),"hidden draw");
    }
}
void play() {
    using namespace trains;
    railway_fixture::District district(false);
    auto& track=district.track;
    Simulation sim;
    Simulation::Input input;
    input.network=std::make_shared<trains::Network>(graph(track),track.curves,track.turnouts,track.contacts);
    input.revision=1;
    input.close=500;
    input.lights=true;
    input.gates.push_back({74,200,0,7,9,false,false,1});
    auto start=sim.advance(input,12,1./120);
    require(bool(sim.train),"spawn");
    require(sim.offRoute.contains(74) && !sim.gates.contains(74),"unrelated layer projected onto railway");
    input.gates.front().layer=0;
    Simulation::Safety check;
    sim.protect(input,check,0);
    require(!sim.offRoute.contains(74) && sim.gates.contains(74),"cached miss hid a changed crossing");
    require(start->atlas.train && start->atlas.train->service==sim.train->service.id &&
            start->atlas.stations && start->atlas.stations->size()==3 &&
            start->atlas.stations->front().name==sim.train->service.stops.front().name,"atlas service and stations");
    auto& engine=*sim.train;
    auto testExhaust=[&] {sim.exhaust(input,Train::Detail::near,1./60);};
    engine.boiler.safety=true;
    testExhaust();
    require(sim.vents[4].source.flow>0 && sim.vents[0].source.flow==0,"stationary safety");
    engine.boiler.safety=engine.waiting=false;
    engine.throttle=1;
    testExhaust();
    require(sim.vents[3].source.flow>.5 && sim.vents[2].source.flow==0,"front drain timing");
    engine.bodies[0].spin=std::numbers::pi;
    testExhaust();
    require(sim.vents[3].source.flow==0 && sim.vents[2].source.flow>.5,"rear drain timing");
    engine.throttle=0;
    engine.bodies[0].spin=0;
    engine.waiting=true;
    testExhaust();
    require(std::ranges::all_of(sim.vents,[](auto& v){return v.source.flow==0;}),"valve closure");
    auto visual=sim.draw(input);
    auto rear=[](const auto& frame) {
        double centre=0;
        int n=0;
        for(auto& v:frame->vertices) if(v.material.w==.88f && v.material.x==.84f) {
            centre+=v.position.x;
            ++n;
        }
        return n?centre/n:0.;
    };
    capture("east",*visual);
    auto forward=rear(visual);
    engine.direction=-1;
    auto reverse=sim.draw(input);
    capture("west",*reverse);
    require(forward<rear(reverse) && reverse->light && reverse->lamp.x<visual->lamp.x &&
            dot(reverse->direction,visual->direction)<-.9,"night reversal");
    input.lights=false;
    auto day=sim.draw(input);
    capture("day",*day);
    require(!day->light && !rear(day),"day marker emission");
    engine.direction=1;
    input.lights=true;
    {
        Simulation effects;
        effects.train=engine;
        auto& e=*effects.train;
        auto run=[&](bool far) {
            for(int i=0;i<600;++i) effects.exhaust(input,far?Train::Detail::far:Train::Detail::near,.02);
            return effects.steam;
        };
        e.boiler.safety=true;
        auto idle=run(false);
        require(effects.vents[4].plume.count()>10,"safety lift");
        capture("idle",*effects.draw(input));
        e.boiler.safety=false;
        e.waiting=false;
        e.throttle=1;
        e.boiler.steam=.9;
        e.boiler.fire=.85;
        auto pulling=run(false);
        require(pulling.flow>idle.flow && pulling.velocity.z>idle.velocity.z &&
                pulling.colour.x>.95 && !effects.vents[4].plume.count(),"pulling stack");
        capture("pull",*effects.draw(input));
        e.throttle=e.boiler.steam=0;
        auto coast=run(false);
        require(coast.flow<pulling.flow && coast.colour.x<pulling.colour.x &&
                !effects.vents[3].plume.count(),"coasting drains");
        capture("coast",*effects.draw(input));
        auto distant=input;
        distant.close=10;
        e.boiler.steam=.9;
        for(int i=0;i<6;++i) {
            bool far=i%2;
            run(far);
            auto view=effects.draw(far?distant:input);
            require(!view->vertices.empty() && effects.cloud.count()==(far?24:96),"LOD stack samples");
            if(far) capture("far",*view);
        }
    }
    require(visual->decks.size()==2 && visual->decks.back().id==wagonId(1,5),"wagon deck bindings");
    input.loads={1,{{73,visual->decks.back().id}}};
    sim.advance(input,1,1./120);
    require(engine.bodies[4].payload==delivery::Body::mass && engine.payloadMass==delivery::Body::mass,"payload mass");
    if(!sim.error.empty()) throw std::runtime_error(sim.error);
    require(visual->vertices.size()>50000 && visual->light,"stock, station and lamp");
    for(auto& v:visual->vertices) require(std::isfinite(Vector3Length(v.position)),"invalid FBX pose");
    std::vector<std::byte> mapped(Upload::capacity);
    input.upload=std::make_shared<Upload>(mapped);
    {
        Simulation longRun;
        Service stock;
        stock.stops={{"North",.31,0,5},{"South",.69,120,5}};
        stock.add(Type::tank);
        for(int i=0;i<22;++i) stock.add(Type::coach);
        longRun.train.emplace(std::move(stock),engine.path,0);
        auto longInput=input;
        longInput.eye=longRun.train->path.at(longRun.train->centre).position;
        auto frame=longRun.draw(longInput);
        require(frame && frame->slice && !frame->cards.empty() && frame->cards.size()<23,
                "long consist exceeded upload budget");
        frame.reset();
        longInput.eye=longRun.train->pose(22).position;
        longInput.close=37;
        auto tail=longRun.draw(longInput);
        require(tail && tail->slice && tail->detail==Train::Detail::near && tail->cards.size()==19 &&
                tail->cards.front().type==Type::tank,"missing or duplicate stock across cutoff");
    }
    auto first=sim.draw(input),second=sim.draw(input),third=sim.draw(input);
    require(first && first->slice && second && third && !sim.draw(input),"overwriting active slot");
    input.loads={2,{{73,wagonId(1,4)}}};
    auto transferred=sim.advance(input,1,1./120);
    require(transferred->atlas.train && transferred->atlas.stations==start->atlas.stations,
            "map publication blocked by occupied upload slots");
    require(transferred->accepted==2 && transferred->decks.size()==2 && engine.bodies[3].payload==delivery::Body::mass &&
            !engine.bodies[4].payload,"transfer blocked by renderer");
    auto fixed=sim.scenery.mesh;
    require(fixed && fixed->size()>10000 && sim.scenery.buildings.size()==3,
            "station buffer missing or clipped");
    require(first->slice->scenery && first->slice->scenery==second->slice->scenery &&
            second->slice->scenery==third->slice->scenery &&
            first->slice->scenery->offset>=3*Upload::stride,"station lease not shared");
    auto slotBytes=first->slice->count*sizeof(SceneVertex);
    auto previous=input.upload->bytes.load(),saved=input.upload->reused.load();
    auto offset=first->slice->offset;
    first.reset();
    require(sim.draw(input)->slice->offset==offset && input.upload->dropped==1,"slot retirement");
    size_t fixedBytes=fixed->size()*sizeof(SceneVertex);
    require(input.upload->bytes-previous==slotBytes && input.upload->reused-saved==fixedBytes,
            "unchanged platform reuploaded");
    input.lights=false;
    auto relit=sim.draw(input);
    require(relit && relit->slice && sim.scenery.mesh!=fixed && input.upload->reused-saved==fixedBytes,
            "lighting change missed by station cache");
    auto replacement=std::make_shared<Batch>(*fixed);
    require(!input.upload->put({},replacement),"wrote over a live frame");
    second.reset();
    require(!input.upload->put({},replacement),"wrote over a leased station");
    relit.reset();
    require(bool(input.upload->put({},replacement)),"station range did not retire");
    third.reset();
    {
        auto distant=input;
        distant.eye=engine.path.at(engine.centre).position+Vec{0,0,300};
        distant.close=100;
        auto initial=sim.draw(distant);
        require(initial && initial->slice && initial->detail==Train::Detail::far,"billboard upload missing");
        auto sent=input.upload->bytes.load();
        distant.utc+=1./120;
        auto same=sim.draw(distant);
        require(same && same->slice==initial->slice && input.upload->bytes==sent &&
                same->cards.size()==initial->cards.size(),"unchanged distant pose retransferred");
        ++distant.revision;
        auto changed=sim.draw(distant);
        require(changed && changed->slice && changed->slice!=same->slice,"obsolete train slice reused");
        distant.utc+=.1;
        auto aged=sim.draw(distant);
        require(aged && aged->slice && aged->slice!=changed->slice,"distant plume and clock did not refresh");
    }
    auto bytes=input.upload->bytes.load();
    input.eye={5000,0,0};
    input.network.reset();
    auto oldOrigin=input.origin;
    input.origin.longitude_deg+=.05;
    auto oldPosition=engine.path.at(engine.centre).position;
    sim.rebase(input);
    require(length(engine.path.at(engine.centre).position-oldPosition)>3000,"pinned route rebase");
    input.origin=oldOrigin;
    sim.rebase(input);
    require(length(engine.path.at(engine.centre).position-oldPosition)<.01,"route return");
    auto& t=*sim.train;
    auto steps=t.bodySteps;
    for(int i=1;i<=200;++i) {
        input.utc=i;
        auto state=sim.advance(input,120,1./120);
        const auto& pin=state->atlas.train;
        require(pin && pin->service==t.service.id && state->atlas.stations->size()==3 &&
                std::abs(pin->position.x-t.pose(t.driver).position.x)<.001,"hidden locomotive pin");
        if(i==200) require(Vector3Distance(pin->position,start->atlas.train->position)>10,"stationary train pin");
    }
    auto hidden=sim.draw(input);
    require(hidden && hidden->vertices.empty() && !hidden->slice && t.bodySteps==steps &&
        input.upload->bytes==bytes && t.pointSteps>0,"point residency");
    require(t.arrivals==1 && t.lead()<500,"unprotected crossing");
    input.gates[0].closed=input.gates[0].clear=true;
    ++input.revision;
    for(int i=201;i<=210;++i) {
        input.utc=i;
        auto stale=sim.advance(input,120,1./120);
        require(stale->holds.contains(74) && t.lead()<500,"stale gate acknowledgement");
    }
    input.gates[0].revision=input.revision;
    bool held=false,released=false;
    for(int i=211;i<=490;++i) {
        input.utc=i;
        auto safety=sim.advance(input,120,1./120);
        if(t.tail()<500 && t.lead()>505) {
            require(safety->holds.contains(74),"early crossing release");
            held=true;
        }
        if(held && !safety->holds.contains(74)) released=true;
    }
    require(held && released && t.arrivals>=3,"crossing release or return journey");
    input.eye=t.path.at(t.centre).position;
    input.lights=false;
    auto old=t.centre;
    sim.advance(input,2,1./120);
    auto back=sim.draw(input);
    require(back && back->slice && !back->light && std::abs(t.centre-old)<4,"visibility transition");
}
}
int main() try {
    liveService();
    throws();
    stationData();
    plumes();
    districtTrip(false);
    districtTrip(true);
    busyStation();
    cargoHandoff();
    remoteJourney();
    play();
} catch(const std::exception& e) {
    std::cerr<<e.what()<<'\n';
    return 1;
}
