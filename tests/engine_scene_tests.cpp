#include "editor/engine_document.hpp"
#include "car/predictive_drive.hpp"
#include "audio/tire_sound.hpp"
#include "audio/stand_exhaust_loop.hpp"
#include "audio/vehicle_engine_sound.hpp"
#include <raylib.h>
#include "car/frame_pacing.hpp"
#include "car/presentation_worker.hpp"
#include "car/traffic.hpp"
#include "app/workshop_session.hpp"
#include "render/engine_scene.hpp"
#include "render/forward_plus.hpp"
#include "render/bridge_sweep.hpp"
#include "render/road_decks.hpp"
#include "render/ramp_survey.hpp"
#include "render/sun_shadows.hpp"
#include "render/scene_depth.hpp"
#include "render/sky_lighting.hpp"
#include "render/pipe_joints.hpp"
#include "world/chart.hpp"
#include <atomic>
#include <chrono>
#include <iostream>
#include <future>
#include <fstream>
#include <map>
#include <tuple>

namespace {
    constexpr float u = test_stand::unitsPerMeter;

    void require(bool condition, const char* message) {
        if (!condition) throw std::runtime_error(message);
    }

    // Synthetic fixture coordinates are in the terrain tile's UVs. Send
    // them down the same full-resolution path as the streamed footprints.
    world::MapWindow fullFootprints(const world::MapTile& tile) {
        std::array<std::shared_ptr<world::MapTile>,4> children{};
        for(auto b:tile.buildings) {
            const int x=b.u>=.5f,y=b.v>=.5f;
            auto& fine=children[2*y+x];
            if(!fine) {
                fine=std::make_shared<world::MapTile>();
                fine->key={tile.key.zoom+1,2*tile.key.x+x,2*tile.key.y+y};
                fine->cover.clear();
            }
            b.u=2*b.u-x; b.v=2*b.v-y;
            b.width*=2; b.length*=2;
            fine->buildings.push_back(b);
        }
        world::MapWindow result{};
        for(const auto& child:children) if(child) result[world::MapTile::slot(child->key)]=child;
        return result;
    }

    void checkVehicleExhaust(const std::shared_ptr<vehicle_audio::Feed>& feed,float rpm) {
        require(feed && rpm>400,"Running installation has no exhaust");
        vehicle_audio::Mixer mixer;
        spatial::Listener workshop;
        workshop.eye={850000,-120000,3000};
        const auto listener=workshop.inTerrainFrame({120,-53,7});
        require(listener.radioReach()==0 && listener.eye==spatial::Point{120,-53,7},
                "A remote listener must stay near the car and far from the workshop");
        spatial::LaunchSound source{{120,-50,7},feed,rpm,true};
        double energy=0;
        constexpr auto samples=vehicle_audio::Feed::capacity;
        static_assert(samples%vehicle_audio::Mixer::frames==0);
        for(unsigned i=0;i<samples/vehicle_audio::Mixer::frames;++i) {
            mixer.render(listener,source);
            for(auto s:mixer.output) {
                require(std::isfinite(s.left+s.right) && std::max(std::abs(s.left),std::abs(s.right))<=1,
                        "Invalid workshop exhaust output");
                energy+=s.left*s.left+s.right*s.right;
            }
        }
        require(mixer.measured==samples && !mixer.replayed && !mixer.unfilled && energy>1e-8,
                "Fresh vehicle exhaust must reach both ears without replay");
        std::cout<<"exhaust_rms,"<<rpm<<','<<std::sqrt(energy/(2*samples))<<std::endl;
        mixer.render(listener,source);
        require(mixer.measured==samples && mixer.replayed==240 && !mixer.unfilled,
                "Bridge the first absent block after the last fresh sample");
        const auto previous=mixer.output.back();
        mixer.render(listener,{});
        require(mixer.output.front().left==previous.left && mixer.output.back().left==0 &&
                mixer.output.back().right==0,"Stopping did not fade out the previous vehicle");
    }

    void checkExhaustGaps() {
        using vehicle_audio::Feed;
        auto source=std::make_shared<Feed>(2);
        const auto send=[&](unsigned n) {
            for(unsigned i=0;i<n;++i) source->observe(Feed::period,.01*std::sin(.03*i));
            source->publish();
        };
        vehicle_audio::Mixer mixer;
        spatial::LaunchSound active{{},source,150,true};
        send(1440);
        for(int i=0;i<6;++i) mixer.render({},active);
        require(mixer.measured==1440 && !mixer.replayed && !mixer.unfilled,"Fresh exhaust has priority");
        mixer.render({},active);
        require(mixer.replayed==240 && !mixer.unfilled,"Cover a short starvation with measured history");
        send(120);
        mixer.render({},active);
        require(mixer.measured==1560 && mixer.replayed==360,"Resume real exhaust immediately");
        active.allowBridge=false;
        mixer.render({},active);
        require(mixer.replayed==360 && mixer.unfilled==240,"Protected audio must never replay");
        send(Feed::capacity+24);
        mixer.render({},active);
        require(mixer.overwritten==24,"Bound vehicle audio latency during a stalled mixer");
        active.exhaust=std::make_shared<Feed>(1);
        active.allowBridge=true;
        mixer.render({},active);
        require(mixer.replayed==360 && mixer.output.back().left==0 && mixer.output.back().right==0,
                "A new installation must not replay old engine audio");
        for(bool unattended:{false,true}) {
            vehicle_audio::Mixer test;
            source=std::make_shared<Feed>(2);
            spatial::LaunchSound running{{},source,2400,true,unattended};
            send(1440);
            for(unsigned i=0;i<6;++i) test.render({},running);
            const unsigned blocks=unattended ? 200 : 25;
            for(unsigned i=0;i<500;++i) test.render({},running,true);
            require(test.replayed==500*240 && !test.unfilled,"Renderer downtime exhausted the audio bridge");
            for(unsigned i=0;i<=blocks;++i) test.render({},running);
            require(test.replayed==(500+blocks)*240 && test.unfilled==240,"Wrong replay cutoff for vehicle control");
            send(240);
            test.render({},running);
            require(test.measured==1680 && test.replayed==(500+blocks)*240,"Replay delayed fresh exhaust");
        }
    }

    void checkTrafficObstacles() {
        traffic::Grid<traffic::Barrier> reference;
        std::vector<traffic::Barrier> input;
        // Different heights at the same XY, negative cells and both edges
        // of the streamed region. Collision resolution depends on order.
        for(float y:{-4300.f,-24.f,-.01f,0.f,24.f,4300.f})
            for(float x:{4300.f,24.f,0.f,-24.f,-4300.f,23.99f,-.01f,0.f}) {
                input.push_back({x,y,float(input.size()),1,0,1,1,1,0});
                reference.put({x,y},input.back());
            }
        const traffic::Scenery snapshot(std::move(input));
        const traffic::Scenery empty({});
        const auto hits=[](const auto& grid,Vector2 p,float radius) {
            std::vector<float> ids;
            grid.visit(p,radius,[&](const auto& b) { ids.push_back(b.z); });
            return ids;
        };
        for(Vector2 p:std::array<Vector2,6>{{{0,0},{-24,24},{-4300,-4300},{4300,4300},{4400,0},{0,-4400}}})
            for(float radius:{0.f,20.f,45.f,125.f}) {
                require(hits(empty,p,radius).empty(),"Empty traffic scenery has no obstructions");
                require(hits(snapshot,p,radius)==hits(reference,p,radius),"Preserve ordered traffic contacts");
            }
    }

    void checkTrafficRendering() {
        checkTrafficObstacles();
        using Scene=EngineScene;
        const auto& models=Scene::trafficCarModels();
        require(&models==&Scene::trafficCarModels(),"Reuse the same immutable fleet geometry across frames");
        size_t full=0,light=0;
        for(int i=0;i<Scene::trafficDesigns;++i) {
            const auto& near=models[i];
            const auto& road=models[i+Scene::trafficDesigns];
            const auto cost=[](const auto& model){return model.body.size()+4*model.wheel.size();};
            full+=cost(near);
            light+=cost(road);
            require(!road.body.empty() && !road.wheel.empty() && road.panes.size()==near.panes.size() &&
                    cost(road)*4<cost(near),"Road mesh keeps wheels and glazing at under a quarter of the triangles");
            for(const auto* model:{&near,&road}) for(float mask:{-30.f,-31.f,-32.f})
                require(std::ranges::any_of(model->body,[&](const auto& v){return v.material.w==mask;}),
                        "Instanced cars retain separate head, tail and stop lenses");
            traffic::Pose car;
            car.model=garage::Model(i+1);
            car.p={10,0};
            car.lights=car.braking=true;
            car.steer=.3f;
            car.spin=PI/2;
            const auto draw=Scene::trafficDraw(car,{},{1,0,0},.65f,{.04f,0,0,0});
            const auto front=Vector3RotateByQuaternion({0,0,1},draw.wheels[0].sizeTint);
            const auto rear=Vector3RotateByQuaternion({0,0,1},draw.wheels[3].sizeTint);
            require(draw.model==i && draw.visible && draw.body.positionAngle.w==3 &&
                    std::abs(draw.wheels[0].positionAngle.z-draw.wheels[1].positionAngle.z-.04f*u)<.001f*u &&
                    std::abs(front.y-std::sin(.3f))<.001f && rear.x>.999f,
                    "Front steering, wheel spin, independent spring stroke and lights survive instancing");
            car.p={120,0};
            const auto distant=Scene::trafficDraw(car,{},{1,0,0},.65f);
            require(distant.model==i+Scene::trafficDesigns && distant.visible &&
                    !Scene::trafficDraw(car,{}, {-1,0,0},.65f).visible,
                    "Keep real 3D geometry down the road, skipping off-camera colour draws");
        }
        std::cout<<"Traffic triangles across three models: "<<full/3<<" close, "<<light/3
                 <<" road; transform bytes/car: "<<5*sizeof(Scene::Instance)<<'\n';
        traffic::Playback playback;
        std::vector<traffic::Pose> poses(2),shown;
        poses[0].id=1;
        poses[1].id=2;
        poses[1].spin=6.2f;
        playback.receive(poses);
        poses.resize(2);
        poses[0].id=2;
        poses[0].p.x=1;
        poses[0].spin=.1f;
        poses[1].id=3;
        poses[1].p.x=50;
        playback.receive(poses);
        playback.sample(.5f,shown);
        require(shown.size()==2 && shown[0].id==2 && shown[0].p.x==.5f && shown[0].spin>6.28f &&
                shown[1].p.x==50,"Interpolate by resident ID through spin wrap without blending a refill");
    }

    void checkDenseTraffic() {
        // Keep the entire fleet in mesh range instead of testing only
        // the cheap billboard population. No map loading or route searches.
        traffic::Simulation simulation;
        traffic::Input input;
        input.eye={0,0,2};
        input.seconds=traffic::Playback::tick;
        constexpr int lanes=30,columns=25,steps=60;
        static_assert(lanes*columns==traffic::Input::target);
        for(int lane=0;lane<lanes;++lane) for(int i=0;i<columns;++i) {
            const float y=(lane-.5f*(lanes-1))*3.3f,x=-90.f+7.5f*i;
            traffic::Route route;
            route.add({{x,y},0,0,9});
            route.add({{300,y},0,0,9});
            simulation.drive(std::move(route),{});
        }
        auto cars=simulation.advance(input);
        std::vector<EngineScene::TrafficDraw> draws;
        draws.reserve(cars.size());
        const auto start=std::chrono::steady_clock::now();
        for(int n=0;n<steps;++n) {
            cars=simulation.advance(input);
            draws.clear();
            for(const auto& car:cars)
                draws.push_back(EngineScene::trafficDraw(car,Vector3Scale(input.eye,u),input.forward,input.coneCos));
        }
        const auto ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-start).count();
        std::cout<<"Dense traffic: "<<cars.size()<<" cars, "<<ms/steps<<" ms per simulation tick + transforms\n";
        require(cars.size()==lanes*columns && cars.front().p.x>-90.f &&
                std::ranges::none_of(cars,[](const auto& car){return car.card;}),
                "Fully 3D traffic advances without thinning the fleet");
        for(size_t i=1;i<cars.size();++i) if(i%columns)
            require(cars[i].p.x-cars[i-1].p.x>4,"Keep separation within dense queues");
        const auto visible=std::ranges::count_if(draws,[](const auto& draw){return draw.visible;});
        require(visible>150 && visible<450,"Cull off-camera traffic while retaining a dense visible queue");

        EngineScene::Lighting lighting;
        std::vector<forward_plus::Light> sources;
        forward_plus::collect(sources,lighting,u);
        require(sources.empty() && forward_plus::Grid(1920,1080,0).bytes()==0,
                "Empty scenes skip the Forward+ pass");
        for(auto car:cars) {
            car.lights=car.braking=true;
            lighting.addTraffic(car,{});
        }
        forward_plus::collect(sources,lighting,u);
        require(lighting.vehicleLayerCount()==0 && lighting.unshadowed.size()==cars.size() &&
                sources.size()==6*cars.size() && sources.back().source==8*(cars.size()-1)+5,
                "Every head, tail and brake lamp reaches Forward+ without allocating traffic shadow maps");
        for(const auto& source:sources) {
            const auto& beam=lighting.unshadowed[source.source/8].faces[source.source%8];
            const auto s=source.sphere;
            const Vector3 center{s.x,s.y,s.z};
            const auto side=Vector3Normalize(Vector3CrossProduct(beam.axis,beam.up));
            const auto edge=Vector3Add(Vector3Scale(beam.axis,std::cos(beam.halfAngle)),
                                       Vector3Scale(side,std::sin(beam.halfAngle)));
            for(auto dir:{Vector3{},beam.axis,edge})
                require(Vector3Distance(center,Vector3Add(beam.position,Vector3Scale(dir,beam.reach)))<=s.w,
                        "A spot's culling sphere contains the lens, tip and outer cone edge");
        }

        lighting.unshadowed.clear();
        auto car=cars.front();
        car.card=car.lights=true;
        car.braking=false;
        car.p={180,0};
        lighting.addTraffic(car,{});
        car.p={193,0};
        lighting.addTraffic(car,{});
        car.p={0,0};
        car.lights=false;
        car.braking=true;
        lighting.addTraffic(car,{});
        lighting.addVehicle({{},8*u,true,6});
        lighting.lamp.color={1,1,1};
        lighting.flames.resize(12,{{},{1,1,1},u});
        forward_plus::collect(sources,lighting,u);
        require(lighting.unshadowed.size()==2 && sources.size()==1+4+2+1+12 &&
                sources[0].source==0 && sources[1].source==8 && sources[5].source==16 &&
                sources[7].source==forward_plus::Light::workshop && sources.back().source==forward_plus::Light::flame,
                "One point per shadow cube, in-range billboards, daytime braking, workshop and all flames");
    }

    void checkTraffic() {
        checkTrafficRendering();
        checkDenseTraffic();
        struct Listener : traffic::ArrivalListener {
            std::uint64_t last=0;
            int calls=0;
            void arrived(std::uint64_t id) override { last=id; ++calls; }
        };
        auto listener=std::make_shared<Listener>();
        auto roads=std::make_shared<traffic::Roads>();
        roads->exits.resize(1);
        roads->add({-1,0,{{{-80,0},0,0,8},{{-7,0},0,0,8}}});
        roads->add({0,-1,{{{0,7},0,0,6},{{0,90},0,0,6}}});
        roads->connect();
        std::mt19937 rng{1};
        traffic::Driver driver;
        driver.pose.id=27;
        driver.assign(roads->plan(0,rng,1),listener);
        require(driver.route.crossings.size()==1,"Follow the assigned lane through its junction");
        const traffic::Barrier barrier{-44,0,1,0,1,3,.08f,1,0};
        for(int i=0;i<600;++i) {
            driver.advance(.02f,{&barrier,1},false,false,true);
            require(driver.pose.speed<=8.001f,"Respect the approach limit");
            if(i==49) require(driver.pose.speed>.4f && driver.pose.speed<2.5f &&
                driver.pose.spin>0 && driver.pose.lights,"Finite acceleration, rolling wheels and headlights");
        }
        require(driver.pose.braking && driver.pose.speed==0 && driver.pose.p.x< -46 &&
                driver.pose.p.x> -51 && !listener->calls,"Stop short of a thin barrier without arriving");
        for(int i=0;i<650;++i) driver.advance(.02f,{},true,false,false);
        require(driver.pose.speed==0 && driver.pose.p.x< -9 && driver.pose.p.x> -12 &&
                !driver.pose.lights,"Give way before entering a reserved crossroads");
        bool turned=false;
        for(int i=0;i<1300;++i) {
            driver.advance(.02f,{},false,false,false);
            turned|=driver.pose.steer>.1f && std::abs(driver.pose.roll)>.001f;
            if(driver.pose.p.y>8) require(driver.pose.speed<=6.01f,"Respect the departure limit");
        }
        require(turned && driver.finished && driver.pose.speed==0 && driver.pose.p.y>89.99f &&
                listener->calls==1 && listener->last==27,"Steer, lean, stop and notify exactly once");
        driver.assign(roads->plan(0,rng,1));
        for(int i=0;i<650;++i) driver.advance(.02f,{},false,true,false);
        require(driver.pose.card && driver.pose.forward.y>.95f && driver.pose.p.y>7,
                "A billboard keeps following the turn");
        const auto leader=driver.pose.bounds();
        traffic::Driver follower;
        follower.assign(roads->plan(0,rng,1));
        for(int i=0;i<1000;++i) follower.advance(.02f,{&leader,1},false,true,false);
        require(follower.pose.speed==0 && driver.pose.p.y-follower.pose.p.y>4,
                "Billboards stop behind another vehicle");
        traffic::Simulation population;
        traffic::Input input{roads,{}, {0,0,2},.05f,25,1};
        require(population.advance(input).empty(),"Do not pick a short trip on an isolated road");
        population.drive(roads->plan(0,rng,1),listener);
        auto cars=population.advance(input);
        require(!cars.empty() && cars.front().card,"External plans also run at billboard distances");
        const auto before=cars.front();
        input.eye={before.p.x,before.p.y,1};
        cars=population.advance(input);
        require(cars.front().id==before.id && !cars.front().card && cars.front().speed>0 &&
                Vector2Distance(before.p,cars.front().p)<1,"Switch LOD without resetting the route");
        input.quality=.2f;
        require(population.advance(input).size()>=cars.size() &&
                traffic::Input::budget(.2f)<traffic::Input::budget(1),"Quality changes do not evict residents");
        traffic::Simulation impact;
        impact.drive(roads->plan(0,rng,1),listener);
        traffic::Input push;
        push.seconds=.02f;
        push.player={{-80,-1.7f,.8f,0,1,1.6f,.85f,.8f,0},{0,8},2500,2};
        push.obstacles={push.player.box};
        auto moving=impact.advance(push);
        require(moving.front().displaced && impact.takeReaction().velocity.y<0,
                "An impact transfers momentum to the car and back to the player");
        push.player={};
        push.obstacles.clear();
        float verge=0;
        for(int i=0;i<800;++i) {
            moving=impact.advance(push);
            verge=std::max(verge,moving.front().p.y);
        }
        require(verge>4 && !moving.front().displaced && std::abs(moving.front().p.y)<.2f &&
                moving.front().p.x>-70,"Slide onto the verge and drive back onto the assigned lane");
        traffic::Roads fork;
        fork.exits.resize(2);
        fork.add({-1,0,{{{-40,0}},{{-5,0}}}});
        fork.add({0,1,{{{0,5}},{{0,30}},{{40,30}},{{40,5}}}});
        fork.add({0,1,{{{5,0}},{{35,0}}}});
        fork.add({1,-1,{{{45,0}},{{70,0}}}});
        fork.connect();
        const auto shortest=fork.plan(0,rng,3);
        require(shortest.destination==3 && std::abs(shortest.length()-110)<.01f &&
                fork.plan(3,rng,0).points.empty(),"Shortest legal route, no wrong-way shortcuts");

        traffic::Simulation jam;
        jam.drive(shortest,{});
        traffic::Input block;
        block.roads=std::make_shared<traffic::Roads>(fork);
        // Block the outgoing mouth, not the common inbound lane.
        block.obstacles={{8,0,.8f,0,1,1.5f,.5f,.8f,0}};
        block.seconds=.1f;
        auto queued=jam.advance(block);
        for(int i=0;i<580;++i) queued=jam.advance(block);
        require(queued.front().speed==0 && queued.front().p.y==0,"A brief queue is not a detour");
        bool changedRoute=false;
        for(int i=0;i<400;++i) {
            queued=jam.advance(block);
            changedRoute|=queued.front().p.y>4;
        }
        require(changedRoute,"After a minute without progress replan around the blocked exit");

        traffic::Driver rescue;
        rescue.assign(roads->plan(0,rng,1));
        rescue.pose.p.y=9;
        rescue.pose.displaced=true;
        const traffic::Barrier fence{-72,5,1,1,0,2,.4f,1,0};
        require(traffic::rejoin(rescue,{&fence,1}) && rescue.mergeUntil>20,
                "A blocked straight return path requires a way around the fence");
        for(int i=0;i<1000 && rescue.pose.displaced;++i)
            rescue.advance(.02f,{&fence,1},false,false,false);
        require(!rescue.pose.displaced && std::abs(rescue.pose.p.y)<.1f,
                "Follow the collision-free recovery path back to the lane");

        auto avenues=std::make_shared<traffic::Roads>();
        avenues->exits.resize(160);
        for(int i=0;i<80;++i) {
            const float y=(i-40)*24.f;
            avenues->add({2*i,2*i+1,{{{-5700,y}},{{-700,y}}}});
            avenues->add({2*i+1,2*i,{{{-700,y+4}},{{-5700,y+4}}}});
        }
        avenues->connect();
        const auto longTrip=avenues->plan(0,rng,-1,{-1900,-960});
        require(!longTrip.points.empty() && Vector2Distance(longTrip.points.back().p,{-1900,-960})>=2000,
                "Destinations must be at least two kilometres from the actual spawn");
        traffic::Simulation city;
        view_settings::Scenery ranges;
        require(ranges.trafficTransition()==150 && traffic::Input{}.detail==150,
                "Both the scene and traffic worker start billboarding at 150 metres");
        ranges.quality=.25f;
        require(ranges.trafficTransition()==150 && ranges.vehicleTransition()==500,
                "Traffic and player vehicles have separate minimum billboard distances");
        traffic::Input view{avenues,{}, {0,0,2},.01f,ranges.trafficTransition(),1};
        view.reach=6500;
        require(!view.canSpawn({500,0,0}) && !view.canSpawn({-20,0,0}) &&
                !view.canSpawn({-6600,0,0}) && !view.canSpawn({-149,0,0}) && view.canSpawn({-160,0,0}),
                "Only populate off-screen in the billboard annulus");
        require(traffic::Input::budget(.2f)==250 && traffic::Input::budget(.8f)==480 &&
                traffic::Input::budget(1.1f)==750,"Clamp the FPS-adjusted traffic target to 250-750");
        view.quality=.2f;
        for(int i=0;i<40;++i) cars=city.advance(view);
        require(cars.size()==250,"Populate to the minimum even at the lowest quality");
        view.quality=1;
        for(int i=0;i<60;++i) cars=city.advance(view);
        require(cars.size()==750 && std::ranges::all_of(cars,[](const auto& c){return c.card && c.p.x<0;}),
                "Refill a road network to 750 moving cards");
        view.quality=.2f;
        view.forward={-1,0,0};
        view.roads.reset();
        const auto residents=city.advance(view);
        require(residents.size()==750 && residents.front().id==cars.front().id,
                "Do not despawn in range on a quality drop, camera turn or map handoff");
        view.eye.x=7500;
        require(city.advance(view).empty(),"Retire only beyond the billboard range");
    }

    void checkCurrents() {
        using namespace world;
        const Geodetic site{47.4318,19.0452,0};
        const auto key=tileFor(site,13);
        const auto centre=tileCenter(key);
        const std::string sea=R"({"latitude":54.04,"longitude":3.95,"current_units":{"ocean_current_velocity":"km/h"},"current":{"ocean_current_velocity":3.6,"ocean_current_direction":90}})";
        auto reading=CurrentService::decode(sea,{54,4,0},true);
        require(reading && std::abs(reading->marine_m_s.x-1)<.001f && std::abs(reading->marine_m_s.y)<.001f,
                "Marine velocities are km/h towards the bearing, not wind from a bearing");
        require(!CurrentService::decode(sea,site,true) && !CurrentService::decode("bad",site,false),
                "Discard distant or malformed forecast cells");
        auto river=std::make_shared<MapTile>();
        river->key=key;
        for(int y=251;y<261;++y) for(int x=0;x<512;++x) river->cover[y*512+x]=MapTile::channel;
        river->finishWater(false);
        MapWindow maps{};
        maps[MapTile::slot(key)]=river;
        const auto down=[](float x,float){return -.0004f*x;};
        auto polygon=waterCurrent(maps,{},centre,down,{});
        require(polygon.x>.2f && std::abs(polygon.y)<.5f*polygon.x,
                "Polygon-only river runs downhill along the banks");
        river->reaches.push_back({0,256,512,256,false,false});
        const auto flat=waterCurrent(maps,{},centre,{},{});
        const auto sloped=waterCurrent(maps,{},centre,down,{});
        const auto reversed=waterCurrent(maps,{},centre,[](float x,float){return x*.002f;},{});
        require(flat.x>0 && flat.y==0 && sloped.x>flat.x && reversed.x<0,
                "Prefer way order on flat terrain and correct a demonstrably reversed reach");
        require(waterCurrent(maps,{},tileCoordinate(key,.5,.1),down,{}).x==0,
                "No current on a dry bank");
        const auto forecast=[&](std::string q) {
            std::atomic<int> requests{};
            CurrentService service([&](const std::string& url,std::string& body) {
                ++requests;
                body=R"({"latitude":47.425,"longitude":19.025,"daily_units":{"river_discharge":"m\u00b3/s"},"daily":{"river_discharge":[)"+q+"]}}";
                return url.starts_with("https://flood-api.open-meteo.com/") && url.find("daily=river_discharge")!=std::string::npos;
            });
            std::optional<FlowReading> sample;
            for(int i=0;i<1000 && !sample;++i) {
                sample=service.sample(centre,false);
                if(!sample) std::this_thread::sleep_for(std::chrono::milliseconds(1));
            }
            require(sample && requests==1 && !service.sample({54,4,0},false),
                    "One cached asynchronous discharge sample, isolated from other locations");
            return waterCurrent(maps,{},centre,{}, {},&service).x;
        };
        const float low=forecast("45"),high=forecast("90");
        require(low>0 && std::abs(high-2*low)<.001f && forecast("90000")==flat.x,
                "Q/A scales with discharge; reject an adjacent much larger river");
        river->flowing.clear();
        require(waterCurrent(maps,{},centre,down,{}).x==0,"A stream through a lake cannot drive its entire surface");
        auto brook=std::make_shared<MapTile>();
        brook->key=key;
        for(int x=250;x<512;++x) brook->cover[256*512+x]=MapTile::channel;
        brook->finishWater(false);
        brook->reaches={{250,256.5f,254,256.5f,true,false,true},{254,256.5f,512,256.5f,true,false}};
        maps[MapTile::slot(key)]=brook;
        const auto speedAt=[&](double x) {
            return waterCurrent(maps,{},tileCoordinate(key,x/512,256.5/512),{},{}).x;
        };
        require(speedAt(256)>0 && speedAt(256)<speedAt(400),
                "A mapped spring should feed a smaller section near the source, even around a way vertex");
        brook->reaches.front().start=false;
        require(std::abs(speedAt(256)-speedAt(400))<.001f,"An arbitrary way vertex is not a spring");
    }

    void checkRoadMeshes() {
        using namespace roads;
        const auto dry=[](Vector2,Vector2){return false;};
        // No common vertex at this X, a T terminating on one of its
        // arms and an oppositely digitised way at a buffered tile seam.
        Plan plan;
        plan.add({-70,0},{33,0},5);
        plan.add({75,0},{33.2f,0},5,0,false,false,true);
        plan.add({0,55},{0,-55},4);
        plan.add({-34,-40},{-34,-.16f},3.5f);
        plan.add({18,-40},{18,40},3,1);
        roads::Mesh<EngineSceneVertex> mesh;
        mesh.patch={0,0,0,100*u};
        mesh.layout(plan,{},100,dry);
        require(mesh.joints.size()==2 && mesh.lines.size()==7,"Split at a T and X, not at a seam or overpass");
        const auto hill=[](Vector2 p){return std::max(0.f,p.x-42)*.32f+.075f*p.y;};
        mesh.grade(hill,u,nullptr,true);
        require(!mesh.indices.empty() && mesh.indices.size()%3==0,"Roads need a drawable, indexed mesh");
        for(auto& j:mesh.joints) {
            const auto centre=mesh.contact(j.p,u);
            require(centre && centre->material==asphalt,"Every junction has a paved centre");
            for(auto arm:j.arms) {
                const auto& end=mesh.mouth(arm);
                require(end.roll==0,"Rotate both edges into the crossing plane");
                for(float f:{-.98f,0.f,.98f}) for(int i=0;i<=12;++i) {
                    const auto p=Vector2Lerp(j.p,Vector2Add(end.p,Vector2Scale(railway::left(end.forward),f*end.half)),i/12.f);
                    const auto hit=mesh.contact(p,u);
                    require(hit && hit->material==asphalt && std::abs(hit->height-centre->height)<.001f,
                            "The full mouth must join the same apron without lips, seams or holes");
                }
            }
        }
        bool twisted=false,fill=false;
        for(const auto& l:mesh.lines) {
            const Section* prev=nullptr;
            for(const auto& s:l.rings) {
                require(std::abs(s.roll)<=.0981f*s.leftward,"Road bank budget");
                if(std::abs(s.roll)>.1f && std::abs(s.roll)<.35f) twisted=true;
                const auto mid=mesh.contact(s.p,u);
                if(!mid || (l.start<0 && l.end<0)) continue;
                if(mid->height>hill(s.p)+1) fill=true;
                if(prev && std::abs(s.p.x-18)>6 && std::abs(prev->p.x-18)>6) {
                    for(int sign:{-1,1}) {
                        const auto a=prev->edge(sign),b=s.edge(sign);
                        const auto x=mesh.contact(a,u),y=mesh.contact(b,u);
                        require(x && y && std::abs(y->height-x->height)<=.1201f*Vector2Distance(a,b)+.001f,
                                "Limit longitudinal grade on both edges during a twist");
                    }
                }
                prev=&s;
            }
        }
        require(twisted && fill,"Exercise changing cant and a grade-limited embankment");
        // A planar hillside is steep in both directions. The optional
        // longitudinal cap must not affect the independent bank limit.
        Plan incline;
        incline.add({-30,0},{30,0},4);
        roads::Mesh<EngineSceneVertex> slope;
        slope.layout(incline,{},80,dry);
        const auto hillside=[](Vector2 p){return .32f*p.x+.4f*p.y;};
        const auto checkSlope=[&](float expected) {
            const auto& rings=slope.lines.front().rings;
            const float rise=rings.back().elevation-rings.front().elevation;
            require(std::abs(rise-60*expected)<.002f,"Only constrain longitudinal grade when requested");
            for(const auto& r:rings)
                require(std::abs(r.roll/r.leftward-terrain::RoadGrade::maxBank)<.0001f,
                        "Keep cross slope limited in both modes");
        };
        slope.grade(hillside,u);
        checkSlope(.32f);
        slope.grade(hillside,u,nullptr,true);
        checkSlope(gradeLimit);
        slope.grade(hillside,u,nullptr,false);
        checkSlope(.32f);
        Plan approach;
        const bridge_layout::Strip bridge{{{-7.3f,0},{1,0},.06f,4,0},{{7.3f,0},{1,0},.06f,4,0}};
        DeckIndex spans(std::span(&bridge,1),{},80);
        approach.ports={bridge.a.reverse(),bridge.b};
        spans.add(approach,{-45,.25f},{45,.25f},3,0,false,false,false);
        spans.add(approach,{0,-30},{0,30},3,0,false,false,false);
        roads::Mesh<EngineSceneVertex> crossing;
        crossing.patch={0,0,0,80*u};
        crossing.layout(approach,{},80,dry);
        crossing.grade([](Vector2){return 0.f;},u);
        require(crossing.lines.size()==3 && crossing.joints.empty(),"Keep the crossing under a ramp independent");
        for(const auto& end:{bridge.a,bridge.b}) for(float offset:{-4.f,0.f,4.f}) {
            const auto h=crossing.contact(end.offset(offset),u);
            require(h && std::abs(h->height-end.z)<.001f,"Attach the full deck ring, not a nearby pitch sample");
        }
        require(std::abs(crossing.contact({},u)->height-lift)<.001f && !crossing.contact({5,0},u),
                "Preserve the ground road without duplicating the elevated deck");
        Plan boundary;
        boundary.add({5,0},{-25,0},4,std::numeric_limits<int>::max());
        boundary.add({5,0},{30,1},4);
        boundary.add({-12,-20},{-12,20},3);
        roads::Mesh<EngineSceneVertex> tagged;
        tagged.layout(boundary,{},60,dry);
        require(tagged.lines.size()==2 && tagged.joints.empty(),
                "A bridge tag ending midway down a road is not two capped roads or a junction below");
        // Two carriageways digitised in opposite directions, with staggered
        // ramp ends and different road and deck widths. Neither throat may
        // grow a cap or borrow the other carriageway's elevation or extent.
        Plan divided;
        const std::array<bridge_layout::Strip,2> pair{{
            {{{-32,-9},{1,0},3,6.1f,0},{{7,-9},{1,0},.52f,6.1f,-.064f}},
            {{{11,9},{-1,0},.34f,6.1f,.048f},{{-32,9},{-1,0},3,6.1f,0}}
        }};
        DeckIndex dual(pair,{},100);
        divided.ports={pair[0].b,pair[1].a.reverse()};
        dual.add(divided,{57,9.3f},{-32,9.3f},5.5f,0,false,false,false);
        dual.add(divided,{-32,-9.2f},{57,-9.2f},5.5f,0,false,false,false);
        dual.add(divided,{-15,30},{-15,-30},4,0,false,false,false);
        roads::Mesh<EngineSceneVertex> approaches;
        approaches.patch={0,0,0,100*u};
        approaches.layout(divided,{},100,dry);
        approaches.grade([](Vector2){return 0.f;},u);
        require(approaches.lines.size()==3 && approaches.joints.empty(),
                "Two independent landings and an independent road below");
        for(const auto& end:{pair[0].b,pair[1].a}) {
            for(float w:{-.99f,0.f,.99f}) {
                const auto p=end.offset(w*end.half);
                const auto contact=approaches.contact(p,u);
                require(contact && contact->material==asphalt && std::abs(contact->height-end.z)<.001f &&
                        !approaches.contact({p.x-.1f,p.y},u),"Match each ramp edge once without overlapping the deck");
            }
            require(!approaches.contact({end.p.x,0},u),"Keep the median open at both staggered ends");
        }
        // A slip lane separates slowly from the same deck. A cut through
        // the fork leaves an extra tip just 1.4 m off the centreline.
        // Also exercise a mapped split a few metres beyond the deck.
        for(bool clipped:{false,true}) {
            Plan fork;
            fork.ports.push_back({{0,0},{1,0},.52f,6.1f,-.064f});
            const Vector2 throat=clipped ? Vector2{} : Vector2{11,0};
            if(!clipped) fork.add({0,0},throat,5.5f);
            fork.add(throat,{180,0},5.5f);
            fork.add({180,-34},clipped ? Vector2{0,-1.4f} : throat,5.5f);
            roads::Mesh<EngineSceneVertex> forkMesh;
            forkMesh.patch={0,0,0,200*u};
            forkMesh.layout(fork,{},200,dry);
            forkMesh.grade([](Vector2){return 0.f;},u);
            int mouths=0;
            for(const auto& l:forkMesh.lines) for(const auto* s:{&l.rings.front(),&l.rings.back()})
                if(s->p.x<.1f) { ++mouths; require(s->deck!=railway::noDeck,"No loose cap alongside a ramp"); }
            require(mouths==1 && std::ranges::any_of(forkMesh.joints,[](const auto& j){
                return j.p.x>35 && j.arms.size()==3;
            }),"Keep one widening road until the slip lane has room to separate");
            for(int x=0;x<160;++x) for(float y:{0.f,clipped ? -1.4f-32.6f*x/180 : -34.f*std::max(0,x-11)/169}) {
                const auto h=forkMesh.contact({float(x),y},u);
                require(h && h->material==asphalt,"Both lanes drive continuously through the fork");
            }
        }
        // A narrow slip road ends inside the through pavement, 15 m
        // short of the centreline. Its first station is trimmed much
        // less than the highway's. Neither mapping order should matter.
        for(bool reverse:{false,true}) {
            Plan merge;
            if(reverse) {
                merge.add({15,1.5f},{180,18},2.5f);
                merge.add({180,0},{-60,0},5.5f);
            } else {
                merge.add({-60,0},{180,0},5.5f);
                merge.add({180,18},{15,1.5f},2.5f);
            }
            roads::Mesh<EngineSceneVertex> road;
            road.patch={0,0,0,200*u};
            road.layout(merge,{},200,dry);
            road.grade([](Vector2){return 0.f;},u);
            require(std::ranges::count_if(road.joints,[](const auto& j) {
                return j.fork && j.arms.size()==3 && j.divider==0 && j.p.x>80;
            })==1,"Make a single unstriped island nose only after the two roads separate");
            for(int x=0;x<=145;++x) for(float y:{-5.f,0.f,.1f*x,.1f*x+2.f}) {
                const auto hit=road.contact({float(x),y},u);
                require(hit && hit->material==asphalt,"Keep both wheel paths paved throughout the taper");
            }
            for(int x=12;x<80;++x) {
                int strips=0;
                for(const auto& l:road.lines)
                    if(std::min(l.rings.front().p.x,l.rings.back().p.x)<=x &&
                       std::max(l.rings.front().p.x,l.rings.back().p.x)>x) ++strips;
                require(strips==1,"Only one surface, shoulder pair and dash run in the overlap");
            }
            require(!road.contact({140,8},u),"Retain the real median beyond the split");
        }
        // A very gradual Y can overlap for more than 200 m. It still
        // has to leave the stem on its tangent, without an instant kink.
        Plan gradual;
        gradual.add({-70,0},{350,0},5.5f);
        gradual.add({0,0},{350,17.5f},5.5f);
        roads::Mesh<EngineSceneVertex> taper;
        taper.layout(gradual,{},400,dry);
        const auto trunk=std::ranges::find_if(taper.lines,[&](const auto& l) {
            return l.end>=0 && taper.joints[l.end].fork;
        });
        require(trunk!=taper.lines.end() && trunk->rings.back().p.x>220 &&
                std::abs(trunk->rings.front().p.y)<.001f && trunk->rings.front().half==5.5f &&
                std::abs(trunk->rings.front().forward.y)<.001f,
                "A gradual merge starts at the original road width and follows its heading");
        for(size_t i=1;i<trunk->rings.size();++i) {
            const auto& r=trunk->rings[i];
            const auto& prev=trunk->rings[i-1];
            require(r.half>=prev.half-.001f && r.half-prev.half<.15f,
                    "Widen gradually without steps or pinching the through road");
        }
        // Two close junctions with a short link and a slip road that
        // turns sharply out of the first mouth (as at a loop ramp).
        Plan loopRamp;
        loopRamp.add({-70,0},{70,0},3);
        loopRamp.add({0,0},{9,2},3);
        loopRamp.add({9,2},{40,26},3);
        loopRamp.add({-10,0},{-40,-18},3);
        roads::Mesh<EngineSceneVertex> compact;
        compact.patch={0,0,0,100*u};
        compact.layout(loopRamp,{},100,dry);
        compact.grade([](Vector2){return 0.f;},u);
        require(compact.joints.size()==2 && std::ranges::all_of(compact.joints,[](const auto& j) {
            return j.compact && j.divider==0;
        }),"Don't draw a crooked divider through a compact merge");
        for(const auto& v:compact.vertices) {
            const auto p=Vector3Scale(v.position,1/u);
            if(v.material.w==asphalt && p.x>=-6 && p.x<=-4 && std::abs(p.y)<=3.01f)
                require(v.material.z==0,"No shoulder or compressed dash fragments on a short connector");
        }
        for(int i=-35;i<=32;++i) {
            const float x=i+.17f;
            const float y=x< -10 ? .6f*(x+10) : x<0 ? 0 : x<9 ? x*2/9 : 2+(x-9)*24/31;
            for(float lane:{0.f,y}) for(float wheel:{-1.f,1.f}) {
                const auto hit=compact.contact({x,lane+wheel},u);
                require(hit && hit->material==asphalt,"Continuous wheel paths across both turning mouths");
            }
        }
        // Count actual top triangles rather than accepting whichever of
        // two overlapping, differently marked surfaces won the depth test.
        for(float x=.31f;x<19;x+=.5f) for(float y=-2.83f;y<9;y+=.5f) {
            int faces=0;
            for(size_t t=0;t<compact.indices.size();t+=3) {
                if(compact.vertices[compact.indices[t]].material.w!=asphalt) continue;
                bool inside=true;
                for(int e=0;e<3;++e) {
                    const auto a=compact.vertices[compact.indices[t+e]].position;
                    const auto b=compact.vertices[compact.indices[t+(e+1)%3]].position;
                    if(cross({b.x-a.x,b.y-a.y},{x*u-a.x,y*u-a.y})<=1e-6f*u*u) inside=false;
                }
                faces+=inside;
            }
            require(faces<=1,"A curved fork must not double-pave its inner wedge");
        }
        struct Sample { Vector2 p; float z,ground,run,low; };
        std::vector<Sample> ramp;
        for(int i=-10;i<=10;++i) ramp.push_back({{6.f*i,0},.05f,0,6.f*i,0});
        RampSurvey survey;
        survey.add({0,-50},{0,0},3);
        survey.add({0,0},{0,50},3);
        const auto open=survey.fit(ramp,8,.65f,true,[](Vector2){return 0.f;},
            [](Vector2,Vector2){return std::optional<Vector2>{};});
        require(open[10] && ramp[10].z>4 && ramp[9].z>4 && ramp.front().z<.1f && ramp.back().z<.1f,
                "Give a split through street headroom without raising the street itself");
        std::vector<Sample> shortRamp;
        for(int i=-2;i<=2;++i) shortRamp.push_back({{6.f*i,0},.05f,0,6.f*i,0});
        const auto failed=survey.fit(shortRamp,8,.65f,true,[](Vector2){return 0.f;},
            [](Vector2 p,Vector2 d)->std::optional<Vector2> {
                if(p.x>=18 || d.x<0) return {};
                return Vector2{p.x+6,0};
            });
        require(shortRamp.size()==5 && failed.size()==5 && std::ranges::count(failed,true)==0 &&
                std::ranges::all_of(shortRamp,[](const auto& s){return s.z==.05f;}),
                "Undo both the elevation and the extension when an overpass cannot land");
        // The deck starts in a cut: the outside shoulders of the two
        // roads are at different levels and both are above the centre.
        RampSurvey::levelSpan(shortRamp,8,[](Vector2 p){return .5f*std::abs(p.y)+p.x/24;},
            [](Vector2,Vector2){return std::optional<Vector2>{};});
        for(const auto& s:shortRamp)
            require(std::abs(s.z-(2+lift+s.p.x/24))<.001f,
                    "Carry the two road levels across the depression without sagging");
        Plan tee;
        tee.ports.push_back({{0,0},{1,0},.48f,3.5f,-.05f});
        tee.add({8,-35},{8,35},3);
        roads::Mesh<EngineSceneVertex> entrance;
        entrance.patch={0,0,0,65*u};
        entrance.layout(tee,{},65,dry);
        entrance.grade([](Vector2){return 0.f;},u);
        require(entrance.joints.size()==1 && entrance.joints[0].arms.size()==3,
                "A stone bridge meeting an unsplit through street creates one T");
        for(float x=0;x<=8;x+=.25f) for(float y:{-2.f,0.f,2.f}) {
            const auto h=entrance.contact({x,y},u);
            require(h && h->material==asphalt,"No dead-end bevel or hole across a stone bridge entrance");
        }
        Plan bend;
        bend.add({-45,0},{0,0},4);
        bend.add({0,45},{0,0},4);
        roads::Mesh<EngineSceneVertex> curved;
        curved.patch={0,0,0,40*u};
        curved.layout(bend,{},60,dry);
        curved.grade([](Vector2){return 0.f;},u);
        require(curved.lines.size()==1 && curved.joints.empty(),"Round reversed ways as one continuous sweep");
        const auto& r=curved.lines.front().rings;
        require(r[r.size()/2].p.x<-1 && r[r.size()/2].p.y>1,"Round the corner instead of following the map kink");
        for(size_t i=1;i<r.size();++i) if(Vector2Length(r[i].p)<34) {
            for(int sign:{-1,1}) {
                const auto p=Vector2Lerp(r[i].edge(sign),r[i-1].edge(sign),.5f);
                const auto h=curved.contact(p,u);
                require(h && std::abs(h->height-lift)<.001f,"Unbroken edges through the bend");
            }
        }
        const auto lip=curved.contact({-24,4.2f},u);
        require(lip && lip->material==shoulder && lip->height>0 && lip->height<lift &&
                !curved.contact({-24,5},u) && !curved.contact({-41,0},u),
                "A thin bevel reaches ground and contact ends at the painted LOD boundary");
        curved.patch.w=60*u;
        const auto cap=curved.contact({-45.15f,0},u);
        require(cap && cap->material==shoulder && cap->height<lift,"Close the road end with a drivable bevel");
        Plan circle;
        circle.add({0,0},{32,0},3,0,true);
        circle.add({32,32},{32,0},3,0,true);
        circle.add({32,32},{0,32},3,0,true);
        circle.add({0,32},{0,0},3,0,true);
        roads::Mesh<EngineSceneVertex> loop;
        loop.patch={0,0,0,80*u};
        loop.layout(circle,{},80,dry);
        loop.grade([](Vector2 p){return -.04f*p.x+.08f*p.y;},u);
        require(loop.lines.size()==1 && loop.closed(loop.lines.front()),"Keep the closing arc of a loop");
        const auto& rings=loop.lines.front().rings;
        const auto seam=loop.contact(rings.front().p,u);
        require(rings.front().roll==rings.back().roll && rings.front().level==rings.back().level &&
                seam && seam->material==dirt,"A closed dirt road shares its seam and stays unpaved");
        Plan repeated;
        repeated.add({-20,0},{20,0},4);
        repeated.add({20,0},{0,0},4);
        repeated.add({0,0},{-20,0},4);
        roads::Mesh<EngineSceneVertex> crest;
        crest.patch={0,0,0,50*u};
        crest.layout(repeated,{},50,dry);
        require(crest.lines.size()==1 && crest.joints.empty() && crest.lines[0].rings.size()==21,
                "Differently segmented duplicates cannot generate coplanar pavement");
        crest.grade([](Vector2 p){return std::max(0.f,.13f*(1-std::abs(p.x-1)));},u);
        const auto summit=crest.contact({1,0},u);
        require(summit && summit->height>=.13f+lift-.0001f,"The diagonal must clear an inter-station crest");
        // Two T nodes and a short way break describe a single crossing.
        Plan stagger;
        stagger.add({-34,0},{0,0},5.5f);
        stagger.add({0,0},{34,0},5.5f);
        stagger.add({-2,-30},{-2,0},3.5f);
        stagger.add({2,0},{2,30},3.5f);
        roads::Mesh<EngineSceneVertex> merged;
        merged.patch={0,0,0,100*u};
        merged.layout(stagger,{},100,dry);
        require(merged.joints.size()==1 && merged.lines.size()==4 && merged.joints[0].arms.size()==4 &&
                Vector2Length(merged.joints[0].p)<.001f,"One graph node and one crossing for staggered arms");
        const auto& hub=merged.joints[0];
        require(hub.divider==5.5f && std::abs(hub.axis.x)>.999f &&
                std::abs(hub.markings({4,0},asphalt).x)<.001f && hub.markings({0,3},asphalt).z<0,
                "Continue only the main divider, without painting a rim through the junction");
        // A small peak strictly inside the apron misses the centre, all
        // sampled rings and their diagonals. The clipped triangle must lift
        // the entire junction and propagate the correction down every arm.
        merged.grade([](Vector2){return 0.f;},u,[&](std::vector<float>& raise) {
            merged.clearTerrain({2*u,u,.25f*u},{2.5f*u,u,0},{2*u,1.5f*u,0},u,raise);
        });
        const auto high=merged.contact({2,1},u);
        require(high && high->height>.26f,"Clear the exact terrain triangles between road profile taps");
        for(const auto arm:hub.arms) {
            const auto h=merged.contact(merged.mouth(arm).p,u);
            require(h && std::abs(h->height-high->height)<.001f,"An apron correction cannot introduce seams");
        }
        Plan gaps;
        gaps.add({-45,0},{45,0},5);
        gaps.add({0,35},{0,4},4);
        gaps.add({0,-3},{0,-35},4);
        gaps.add({-35,8},{-15,8},3); // close, but running parallel
        gaps.add({20,4},{20,35},4,1); // different layer
        gaps.add({-42,-23},{-27,-23},3);
        gaps.add({-12,-23},{-23,-23},3);
        roads::Mesh<EngineSceneVertex> welded;
        welded.patch={0,0,0,100*u};
        welded.layout(gaps,{},100,dry);
        welded.grade([](Vector2 p){return p.y*.06f;},u);
        require(welded.joints.size()==1 && welded.joints.front().arms.size()==4 && welded.lines.size()==7,
                "Weld two loose approaches onto one centre, not the parallel street or another layer");
        for(int i=-24;i<=24;++i) {
            const auto h=welded.contact({0,float(i)},u);
            require(h && h->material==asphalt,"No missing pavement across a snapped crossing");
        }
        require(welded.contact({-25,-23},u).has_value(),"Join opposing dead ends across a short gap");
    }

    void checkBridgeSweeps() {
        using namespace bridge_layout;
        using Item=EngineScene::Instance;
        const auto road=[](Vector2 a,Vector2 b,float w=10,float z=8,bool arm=false) {
            return Panel{w,false,1,false,a,b,z,z,0,false,arm};
        };
        auto climb=road({0,0},{10,0});
        climb.zb+=1;
        for(const auto& bay:smoothDecks(std::vector<Panel>{road({-10,0},{0,0}),climb}))
            require(bay.deck.a.z>=8 && bay.deck.b.z>=8,"Rounding a grade change cannot sag below a flat landing");
        // A reversed approach at a bend shares both corners with the
        // main span. A short intervening segment should not fold the deck.
        const std::vector<Panel> bend{road({0,0},{-10,0}),road({0,0},{.4f,.1f}),
                                      road({.4f,.1f},{9,4})};
        auto curved=smoothDecks(bend);
        require(curved.size()>10,"Resolve a bend instead of overlapping straight boxes");
        // Traverse the reversed first ramp from its toe to the span.
        auto pivot=std::ranges::find_if(curved,[](const Bay& bay){return bay.panel!=0;});
        std::reverse(curved.begin(),pivot);
        Ring previous{};
        for(const auto& bay:curved) {
            auto s=Strip::unpack(bay.deck.pack<Item>(u),u);
            if(bay.panel==0) s={s.b.reverse(),s.a.reverse()};
            const ContactDeck surface(s);
            for(float side:{-1.f,1.f}) {
                const auto p=s.a.offset(side*s.a.half),q=s.b.offset(side*s.b.half);
                require(Vector2DotProduct(Vector2Subtract(q,p),s.a.forward)>0,"Inner rail must not double back");
                require(surface.height(Vector2Lerp(p,q,.5f)).has_value(),"Wheel support to both edges of the sweep");
            }
            if(&bay!=&curved.front()) {
                for(float side:{-5.f,5.f})
                    require(Vector2Distance(previous.offset(side),s.a.offset(side))<.001f,
                            "Identical packed corners even where the bank ramp was reversed");
            }
            previous=s.b;
        }

        // A narrow stream crosses two touching carriageways obliquely.
        // The second way runs backwards and its abutments are staggered.
        std::vector<Panel> twins{road({-12,0},{0,0},10,2),road({0,0},{10,0},10,2),
                                 road({13,9},{0,9},10,1.6f),road({0,9},{-9,9},10,1.6f)};
        for(auto& panel:twins) panel.stone=true;
        auto paired=smoothDecks(twins);
        pairStoneDecks(paired,twins);
        const auto coping=perimeter(paired,twins);
        require(coping.size()==4 && std::ranges::all_of(coping,[](const Edge& e) {
            return e.a.p.y<0 || e.a.p.y>9;
        }),"No masonry stubs along the median of staggered stone bridges");
        for(const auto& bay:paired) {
            const auto& r=bay.deck.a.p.x==0 ? bay.deck.a : bay.deck.b;
            require(std::abs(r.offset(r.half).y-4.5f)<.001f && std::abs(r.z-2)<.001f,
                    "Both carriageways meet on the same seam at the same height");
        }
        for(auto& panel:twins) if(panel.a.y>0) { panel.a.y+=3; panel.b.y+=3; }
        paired=smoothDecks(twins);
        pairStoneDecks(paired,twins);
        require(perimeter(paired,twins).size()==8,"Keep the inner walls across a real median gap");

        // Two entrances just a few metres apart. One bends immediately;
        // the road below the span must not open either railing.
        std::vector<Panel> plan;
        for(int i=-3;i<4;++i) plan.push_back(road({10.f*i,0},{10.f*i+10,0}));
        for(float x:{0.f,12.f}) {
            plan.push_back(road({x,0},{x,6},8,8,true));
            plan.push_back(road({x,6},{x+(x==0 ? 2 : 0),15},8,8,true));
        }
        plan.push_back(road({-15,-8},{-15,2},8,0));
        auto bays=smoothDecks(plan);
        auto boundary=perimeter(bays,plan);
        std::vector<Strip> rails;
        std::vector<ContactDeck> apron;
        auto fill=[&](Strip s,size_t){ apron.emplace_back(Strip::unpack(s.pack<Item>(u),u)); };
        auto rail=[&](Strip s,size_t){ if(s.a.z>4) rails.push_back(Strip::unpack(s.pack<Item>(u),u)); };
        roundTurns(boundary,bays,fill,rail,plan.size());
        require(apron.size()>=32,"Round and support all four corners, including the narrow island");
        for(const auto& s:rails) {
            const auto p=Vector2Lerp(s.a.p,s.b.p,.5f);
            for(float x:{0.f,12.f})
                require(!(p.y>0 && p.y<7 && std::abs(p.x-x)<3),"No barrier through either traffic lane");
            if(s.b.p.x<-29.99f || s.b.p.x>39.99f || s.b.p.y>13) continue;
            require(std::ranges::any_of(rails,[&](const Strip& t) {
                return Vector2Distance(s.b.p,t.a.p)<.003f && Vector2DotProduct(s.b.forward,t.a.forward)>.999f;
            }),"Continuous guard tangent across clips, turns and through lanes");
        }

        // A T located beyond the buried toe still overlaps the last
        // barrier, but must not generate another bridge over dry land.
        std::vector<Panel> toe{road({0,0},{10,0}),road({12,0},{12,10},8,8,true)};
        auto landing=smoothDecks(toe);
        auto limits=perimeter(landing,toe);
        rails.clear();
        apron.clear();
        roundTurns(limits,landing,fill,rail,1);
        require(apron.empty() && rails.size()>2,"Flare a low approach without paving the dry side street");
        for(const auto& r:rails)
            require(r.a.p.y<0 || r.a.p.x<8.3f,"A guard must not protrude across the nearby side street");

        // On a graded bridge the uphill shoulder is higher even when
        // the connection itself leaves at right angles.
        std::vector<Panel> spur;
        auto advance=[](Vector2 p,Vector2,bool)->std::optional<Vector2>{return Vector2{p.x,p.y+6};};
        auto ground=[](Vector2){return 0.f;};
        auto dry=[](Vector2)->std::optional<bool>{return false;};
        auto pier=[](Vector2,Vector2,float,float,float,float){};
        require(connect(spur,{0,0},{0,1},8,3,6,{.055f,0},advance,ground,dry,pier,true),"Land a graded junction");
        const auto turn=smoothDecks(spur);
        for(float x:{-3.f,3.f}) {
            bool supported=false;
            for(const auto& bay:turn) {
                const auto top=ContactDeck(Strip::unpack(bay.deck.pack<Item>(u),u)).height({x,5});
                if(top && std::abs(*top-(3+.055f*x))<.02f) supported=true;
            }
            require(supported,"Both sides of the throat meet the sloped host pavement");
        }
    }

    void checkTireSounds(const std::filesystem::path& directory) {
        using namespace tire_audio;
        using Ground=Mud::Ground;
        Contact c{.ground={.paved=true},.treadSpeed=8,.travelSpeed=8,.load_N=7500};
        const auto clean=levels(c);
        c.treadSpeed=-8;
        require(clean.gain[asphalt]>0 && levels(c).gain==clean.gain,"Reverse rolls at the same volume");
        c.treadSpeed=14;
        require(levels(c).rollingRate>clean.rollingRate && levels(c).gain[asphalt]>clean.gain[asphalt],
                "Speed must affect pitch and volume");
        c.treadSpeed=8;
        c.ground.finish=Ground::concrete;
        require(levels(c).gain[concrete]>0 && !levels(c).gain[asphalt],"Concrete has its own tread loop");
        c.ground.finish=Ground::rail;
        require(levels(c).gain[rail]>0,"Raised rails clatter");
        c.ground={.saturation=1,.paved=true};
        require(levels(c).gain[wet]>0 && levels(c).gain[asphalt]<clean.gain[asphalt],"Wet pavement spray");
        c.ground.saturation=0;
        c.coating=.7f;
        require(levels(c).gain[mud]>0 && levels(c).gain[asphalt]<clean.gain[asphalt],"Mud carried onto pavement");
        c.coating=0;
        c.treadSpeed=0;
        c.slip=8;
        require(levels(c).gain[skid]>0 && !levels(c).gain[asphalt],"Locked tire squeals without rolling");
        c.ground={.gravel=.6f,.finish=Ground::grass};
        c.treadSpeed=8;
        c.travelSpeed=0;
        const auto spin=levels(c);
        require(spin.gain[slide]>0 && !spin.gain[skid] && spin.gain[grass]>0 && spin.gain[gravel]>0,
                "Wheelspin on mixed ground must scuff both materials");
        c.ground={.saturation=.95f,.puddleDepth=.04f};
        require(levels(c).gain[water]>0 && levels(c).gain[mud]>0 && levels(c).gain[dirt]>0,"Muddy puddle");
        c.load_N=0;
        require(levels(c).gain==Mix{}.gain,"Airborne tires and uncontacted puddles must be silent");
        c.immersion_m=.25f;
        const auto splash=levels(c);
        c.immersion_m=1.5f;
        require(splash.gain[water]>0 && levels(c).gain[water]<splash.gain[water],
                "Water contact without bed contact, muffled below the surface");

        Mixer mixer(directory,[](const std::filesystem::path& file) {
            Wave wave=LoadWave(file.string().c_str());
            require(wave.data && wave.channels==1 && wave.sampleSize==16 &&
                    wave.sampleRate==sampleRate && wave.frameCount>sampleRate,"Missing or invalid tire loop");
            auto* p=static_cast<const std::int16_t*>(wave.data);
            std::vector<std::int16_t> pcm(p,p+wave.frameCount);
            UnloadWave(wave);
            return pcm;
        });
        Frame frame{};
        spatial::Listener ears;
        ears.eye={0,0,0};
        for(int i=0;i<4;++i) {
            float side=i%2 ? 1.f : -1.f;
            frame[i]={.position={side*2,0,0},.ground={.paved=true},.treadSpeed=12,.travelSpeed=12,.load_N=7500};
            mixer.update(ears,frame);
            double left=0,right=0;
            for(unsigned k=0;k<sampleRate;++k) {
                const auto x=mixer.process();
                left+=x.left*x.left;
                right+=x.right*x.right;
            }
            require(left+right>.001 && side*(right-left)>0,"Each tire must reach the correct ear independently");
            frame[i]={};
            mixer.update(ears,frame);
            for(unsigned k=0;k<sampleRate;++k) mixer.process();
            const auto silence=mixer.process();
            require(silence.left==0 && silence.right==0,"No tire sound after parking");
        }
        for(int i=0;i<2;++i) {
            SplashFrame hits{};
            const float side=i ? 1.f : -1.f;
            hits[i]={{side*2,0,0},.8f};
            mixer.update(ears,{},hits);
            double left=0,right=0;
            for(unsigned k=0;k<sampleRate/4;++k) {
                const auto x=mixer.process();
                left+=x.left*x.left;
                right+=x.right*x.right;
            }
            require(left+right>.001 && side*(right-left)>0,"Positioned launch and truck impacts without tire noise");
            mixer.update(ears,{});
            for(unsigned k=0;k<sampleRate;++k) mixer.process();
            const auto silence=mixer.process();
            require(!silence.left && !silence.right,"A splash must not loop after water contact ends");
        }
    }

    void checkVehicleMass() {
        // A 2 kg rectangular part, spun 90 degrees about Z and mounted
        // off-centre, plus a 2 kg point counterweight at the origin.
        vehicle_mass::Parts child,total;
        layout_mass::addBox(child,2.f,{1,0,0},{1,.5f,.25f});
        total.add(2,{0,0,0});
        vehicle_mass::attach(total,child,{2,0,0},{{0,1,0,-1,0,0,0,0,1}});
        require(total.mass_kg==4 && length(vehicle_mass::centre(total)-Car::Vec3{1,.5f,0})<1e-5f,
                "Child mass times its rotated and translated centre contributes to all first moments");
        const Car::Vec3 expected{1+17.f/24,4+5.f/24,5+20.f/24};
        require(length(vehicle_mass::inertia(total)-expected)<1e-5f,
                "Rotate the centroidal moments before applying the parallel-axis shift exactly once");
        const vehicle_mass::Tank tank{{1,2,3},{1,1,2}};
        vehicle_mass::Parts half;
        tank.addFuel(half,10,20);
        const auto fill=vehicle_mass::balance(half);
        require(fill.mass_kg==10 && length(fill.cg-Car::Vec3{1,2,2.5f})<1e-5f &&
                std::abs(fill.inertia.x-10.f/6)<1e-4f,"Half a tank fills the lower half of its box");
    }

    void checkWinch(const std::filesystem::path& file) {
        Car tug;
        tug.install(file);
        tug.heading=0;
        tug.board();
        const auto dry=[](float,float){return Car::Ground{0,0,true};};
        for(int i=0;i<50;++i) tug.advance(.02f,{.lamp=i==0},dry);
        auto& w=tug.winch;
        const auto from=tug.anchor(Winch::fairlead).position;
        const auto p=from-Car::Vec3{12,0,0};
        {
            Winch test;
            const auto tip=from-Car::Vec3{20,0,0};
            require(!test.attach({Winch::Kind::tree,0,tip},from,tip-Car::Vec3{.01f,0,0}) &&
                    test.attach({Winch::Kind::tree,0,tip},from,tip) && test.paid==20 && !test.command(-1),
                    "A 20 m hookup is valid but neither hookup nor payout can exceed 20 m");
            // Compare at fixed motor terminal voltages, independently of
            // the battery's state of charge and the vehicle's traction.
            const auto power=[&](float volts) {
                test.wind(.002f,1,std::max(0.f,(volts-test.backEmf(1))/Winch::armature));
            };
            test.tension=33000;
            power(8);
            require(test.rate>0,"Motor should start a 33 kN pull at 8 V");
            test.tension=0;
            for(int i=0;i<200;++i) power(12);
            require(test.rate>.15f && test.rate<.16f,"Unloaded line speed at 12 V");
        }
        require(w.attach({Winch::Kind::tree,0,p},from,p),"Fairlead range gates hookup");
        {
            auto line=w;
            line.paid=11.94f;
            for(int i=0;i<200;++i) line.advance(.002f,{from,{}},{p,{}});
            require(line.trunk.offset.x>.01f && line.trunk.offset.x<.03f && line.trunk.offset.z==0 &&
                    std::abs(line.trunk.offset.x*Winch::Trunk::stiffness-line.tension)<10 &&
                    line.trunk.shakeEnergy()>0,"The tree balances the cable reaction towards the fairlead");
            for(int i=0;i<250;++i) line.advance(.002f,{from,{}},{p,{}});
            require(line.trunk.shakeEnergy()==0,"Steady load must not repeatedly shake the tree");
            line.paid=w.paid;
            for(int i=0;i<200;++i) line.advance(.002f,{from,{}},{p,{}});
            require(length(line.trunk.offset)<.001f && !line.trunk.shakeEnergy(),"Slack releases the trunk");
        }
        {
            auto ridge=w;
            ridge.sampleGround(.02f,from,p,[&](float x,float) {
                return Car::Ground{std::abs(x-from.x+6)<.12f ? from.z+1 : 0};
            });
            ridge.paid-=.10f;
            const auto force=ridge.advance(.002f,{from,{}},{p,{}});
            require(ridge.nodes[Winch::links/2].z>=1 && ridge.tension>1000 &&
                    force.source.z>0 && force.other.z>0,"A taut rope rides over the crest and redirects both pulls");
        }
        const auto start=w.paid;
        for(int i=0;i<25;++i) tug.advance(.02f,{},dry);
        require(w.nodes[Winch::links/2].z<-.06f && w.paid==start && w.current==0,
                "Slack steel line sags with brake holding the drum");
        const float volts=tug.volts,light=tug.bulbs.front().light,charge=tug.battery;
        const float x=tug.x;
        float peak=0;
        for(int i=0;i<70;++i) {
            tug.advance(.02f,{.winch=1},dry);
            peak=std::max(peak,w.tension);
        }
        const auto status=tug.engine->circuit().getStatus();
        const auto& m=status.devices.at(w.device);
        std::cout<<"Winch: paid "<<w.paid<<" m, "<<w.current<<" A, "<<tug.volts<<" V, "
                 <<peak<<" N, travel "<<tug.x-x<<std::endl;
        require(w.connected() && w.paid<start-.07f && w.current>5 && m.switchedOn &&
                m.voltage_V<tug.volts && tug.volts<volts && tug.battery<charge &&
                tug.bulbs.front().light<light && peak>1000,"Haul loads the live circuit and pulls against the brake");
        const float wound=w.paid;
        for(int i=0;i<16;++i) tug.advance(.02f,{.winch=-1},dry);
        require(w.paid>wound && w.current>0,"Powered payout reverses the motor");
        tug.engine->circuit().setBatteryCharge(0);
        const float held=w.paid;
        tug.advance(.02f,{.winch=-1},dry);
        require(w.paid==held && w.current==0,"A flat battery cannot power payout");
        tug.engine->circuit().setBatteryCharge(.9f);
        w.paid=Winch::limit-.0001f;
        tug.advance(.04f,{.winch=-1},dry);
        require(w.paid==Winch::limit && !w.current,"Payout limit switch");
        tug.disconnectWinch();
        tug.parking=false;
        const auto eye=tug.anchor(Winch::fairlead).position;
        require(w.attach({Winch::Kind::tree,0,p},eye,p),"Reconnect after manual release");
        const float before=tug.x;
        float excitation=0;
        for(int i=0;i<95;++i) {
            tug.advance(.02f,{.winch=1},dry);
            excitation=std::max(excitation,w.trunk.shakeEnergy());
        }
        require(w.connected() && tug.x<before-.06f,"A tree can pull the unbraked truck backwards");
        require(excitation>0,"A powered pull on an unbraked truck should also excite the crown");
        tug.x+=1;
        tug.advance(.02f,{.winch=1},dry);
        require(!w.connected() && w.snaps==1 && w.current==0 && w.paid==0 &&
                !tug.engine->circuit().getStatus().devices[w.device].switchedOn,
                "Shock overload parts the line once and opens the motor circuit");
    }

    void checkPredictiveTruck(const std::filesystem::path& file,bool fixed=false) {
        using namespace std::chrono_literals;
        const auto pavement=[](float,float){return Car::Ground{0,0,true};};
        if(!fixed) {
            // Hold the numerical grid fixed to isolate scheduling from the
            // interactive governor. Replay precisely the accepted intervals.
            auto asyncCar=std::make_unique<Car>();
            auto reference=std::make_unique<Car>();
            for(auto* car:{asyncCar.get(),reference.get()}) {
                car->install(file,{},Car::Timing::fixed);
                car->board();
            }
            const auto advance=[&](Car& car,float interval,bool first) {
                car.advance(interval,{.throttle=.2f,.start=true,.lamp=first},pavement);
            };
            truck_view::PresentationWorker worker;
            std::vector<float> accepted;
            std::atomic<int> completed{};
            worker.begin(.002f,[&](float interval,bool first) {
                advance(*asyncCar,interval,first);
                accepted.push_back(interval);
                ++completed;
            });
            std::this_thread::sleep_for(100ms);
            const int during=completed.load();
            worker.finish();
            for(std::size_t i=0;i<accepted.size();++i) advance(*reference,accepted[i],i==0);
            const auto& a=*asyncCar->roadDrive();
            const auto& b=*reference->roadDrive();
            require(during>0 && a.total.elapsed==b.total.elapsed && a.total.steps==b.total.steps &&
                    asyncCar->lights && asyncCar->rpm==reference->rpm && asyncCar->speed==reference->speed &&
                    a.state().tank_kg()==b.state().tank_kg() && a.state().charge().angle()==b.state().charge().angle() &&
                    a.total.work_J==b.total.work_J,"Presentation stall changed a fixed-grid predictive truck replay");
            std::cout<<"predictive_stall,"<<during<<','<<a.total.steps<<std::endl;
        }
        {
            // A single step from rest makes the block velocity observable
            // directly from the implicit position update. Account for the
            // complete output inertia once, in its own angular coordinates.
            auto doc=engine_document::load<float>(file);
            const auto mass=*doc.assemble(doc.design).getBlockMassProperties();
            const double polar=doc.crankInertia, inertia=5., ratio=3., torque=240.;
            cycle::PredictiveDrive test(std::move(doc),mass);
            test.locked=true;
            CombustionEngine<float>::HostInput input;
            input.throttle=0.f;
            input.ignition=input.starter=false;
            input.crank_Nm=0.f;
            input.shaft_Nm=float(torque);
            const auto out=test.advance(20us,input,ratio,inertia,0);
            const double dt=20e-6;
            const double block=mass.momentOfInertia_kgm2[0]*test.pose().orientation_rad[0]/dt;
            const double rotors=polar*test.state().speed_rad_s()+inertia*test.state().outputSpeed_rad_s();
            require(out.steps==1 && out.moment_Nms[0]>0 &&
                    std::abs(block+rotors+out.moment_Nms[0]-torque*dt)<1e-9,
                    "Gearbox, block and mount must balance the applied shaft impulse");
        }
        if(!fixed) {
            Car cab;
            cab.install(file,{},Car::Timing::interactive);
            cab.prioritizeDriving();
            cab.board();
            const auto& drive=*cab.roadDrive();
            const auto angle=drive.state().charge().angle();
            const auto fuel=drive.state().tank_kg();
            const Atmosphere air{100.075f,15};
            for(int i=0;i<500;++i) cab.advance(.002f,{.lamp=i==0},pavement,air);
            require(drive.resting==1s && drive.total.elapsed==1s && !drive.total.steps &&
                    drive.state().charge().angle()==angle && drive.state().tank_kg()==fuel &&
                    cab.volts>0 && cab.lights && cab.rpm==0,"Entry must retain a stopped crank and powered wiring");
            for(int i=0;i<100;++i) cab.advance(.002f,{.start=true},pavement,air);
            require(cab.rpm>0 && drive.resting==1s && drive.total.elapsed==1200ms &&
                    drive.total.steps<10000 && drive.total.longestTick==500us && drive.total.elapsed>0ms,
                    "Starter must wake the engine on the first input after boarding");
            std::cout<<"predictive_entry,"<<cab.rpm<<','<<drive.total.steps<<std::endl;
        }
        for(int direction:{0,1,-1}) {
            const bool tow=direction!=0;
            const auto label=!tow ? "drive" : direction>0 ? "tow" : "backward";
            Car t;
            t.install(file,{},fixed ? Car::Timing::fixed : Car::Timing::interactive);
            t.prioritizeDriving();
            require(t.roadDrive()->state().ductCells()==(fixed ? 72 : 24),
                    "Only interactive driving should use two cells per duct");
            t.heading=t.x=0;
            t.measureEngine=true;
            const auto& drive=*t.roadDrive();
            const auto cold=drive.state().tank_kg();
            if(tow) {
                t.gearbox.currentGear=3;
                t.gearbox.clutchEngagement=1;
                t.parking=false;
                t.leave();
                t.incoming=Winch::Tow{{},Winch::eyes.front(),{12000.f*direction,0,0}};
            } else t.board();
            double peakRoll=0,peakPitch=0,peakForce=0,peakTorque=0;
            const int count=tow ? 400 : 1500;
            for(int i=0;i<count;++i) {
                const auto before=drive.total;
                Car::Controls keys;
                keys.start=i<900;
                keys.park=i==1000;
                keys.shift=keys.park ? 1 : 0;
                keys.throttle=i>=1000 ? .75f : 0.f;
                t.advance(.002f,keys,pavement);
                const auto steps=drive.total.steps-before.steps;
                require(drive.total.elapsed-before.elapsed==2ms &&
                        steps*drive.lastTick==2ms && drive.lastTick>=20us && drive.lastTick<=500us,
                        "A scaled engine step crossed a chassis boundary");
                if(fixed || i==0 || (!tow && i==1000))
                    require(steps==100,"Qualification, initial cranking and throttle changes must stay on the base tick");
                peakRoll=std::max(peakRoll,std::abs(double(t.mount.orientation_rad[0])));
                peakPitch=std::max(peakPitch,std::abs(double(t.mount.orientation_rad[1])));
                peakForce=std::max(peakForce,std::abs(drive.total.force_Ns[2]-before.force_Ns[2])/.002);
                peakTorque=std::max(peakTorque,std::abs(drive.total.moment_Nms[0]-before.moment_Nms[0])/.002);
                if(i==999 && !tow) {
                    std::cout<<"predictive_idle,"<<t.rpm<<','<<t.volts<<','<<t.amps<<','<<t.oil<<std::endl;
                    require(t.rpm>500 && t.volts>0 && t.oil>0,"Predictive diesel must start from rest on its battery");
                }
            }
            if(!tow) {
                require(drive.state().charge().replaySeconds()==0,"Player physics replayed gas history");
                checkVehicleExhaust(t.audioFeed,t.rpm);
            }
            std::cout<<"predictive_road,"<<label<<','<<t.engineSteps<<','<<t.engineBusy_s
                     <<','<<t.rpm<<','<<t.speed<<','<<t.x<<','<<cold-drive.state().tank_kg()
                     <<','<<peakRoll<<','<<peakPitch<<','<<peakForce<<','<<peakTorque
                     <<','<<drive.total.work_J<<','<<drive.locked<<','<<t.exhaust<<std::endl;
            std::cout<<"road_ticks,"<<(fixed?"fixed":"interactive")<<','<<label<<','
                     <<drive.total.longestTick.count()/1000<<','<<drive.total.scaledSteps<<','
                     <<drive.total.scaledTime.count()/1000<<std::endl;
            require(drive.total.elapsed==count*2ms &&
                    drive.total.steps==t.engineSteps &&
                    drive.total.scaledTime+(drive.total.steps-drive.total.scaledSteps)*20us==drive.total.elapsed,
                    "Only the predictive engine must advance and every microsecond must be accounted for");
            require(peakRoll>0 && peakPitch<peakRoll && peakForce>0 && peakTorque>0 && std::isfinite(t.body.roll) &&
                    t.mount.orientation_rad==drive.pose().orientation_rad &&
                    t.mount.position_m==drive.pose().position_m,"Truck must receive the moving block and loads");
            const int sign=tow ? direction : 1;
            require(sign*t.x>0 && sign*t.speed>0 && sign*t.rpm>0 &&
                    sign*drive.state().outputSpeed_rad_s()>0 && !drive.resting.count(),
                    "In a forward gear both shafts must follow the direction of travel");
            if(tow) {
                require(!t.ignition && !t.driving && drive.locked && drive.state().outputConnected() &&
                        drive.state().tank_kg()==cold && !drive.state().charge().totals.metered_kg &&
                        drive.total.work_J<0,"Towed truck must absorb wheel work in gear without fuel");
            } else require(drive.state().tank_kg()<cold && t.exhaust>0 && t.rpm>500,
                           "Powered truck must draw fuel and discharge through the installed exhaust");
            const auto fuel = drive.state().tank_kg();
            t.park();
            require(!drive.locked && !drive.state().outputConnected() && drive.state().speed_rad_s()==0 &&
                    drive.state().outputSpeed_rad_s()==0 && drive.state().tank_kg()==fuel &&
                    drive.total.elapsed==count*2ms,
                    "Recovery must stop both predictive shafts without resetting time or refilling");
        }
    }

    void checkTruckPush(const std::filesystem::path& file) {
        const auto dry=[](float,float){return Car::Ground{0,0,true};};
        const auto push=[&](int gear,bool brake) {
            Car rear,front;
            rear.install(file);
            front.install(file);
            rear.board();
            front.board();
            rear.heading=front.heading=0;
            rear.x=0; front.x=5.93f;
            rear.parking=false;
            front.parking=brake;
            if(gear) {
                front.gearbox.currentGear=gear;
                front.gearbox.clutchEngagement=1;
                front.engine->locked=true;
            }
            front.leave();
            require(front.gearbox.currentGear==gear && front.parking==brake,
                    "Changing drivers must preserve the gear and handbrake");
            rear.speed=4;
            const float p=rear.speed*rear.body.mass_kg;
            require(rear.resolveTruck(front) && front.speed>1.8f && rear.speed<2.2f &&
                    std::abs(rear.speed*rear.body.mass_kg+front.speed*front.body.mass_kg-p)<.01f &&
                    std::abs(front.yaw)<.03f,"Bumpers share momentum without a sideways kick");
            const float start=front.x;
            for(int i=0;i<80;++i) {
                rear.advance(.008f,{},dry);
                front.advance(.008f,{},dry);
                rear.resolveTruck(front);
                require(front.x-rear.x>5.85f && std::abs(front.yaw)<.1f,"Stable sustained bumper contact");
            }
            if(gear) require(front.engine->locked &&
                std::abs(front.engine->state().speed_rad_s()-
                         front.gearbox.ratio(false)*front.engine->state().outputSpeed_rad_s())<.01f,
                "A push back-drives an unattended truck's crankshaft");
            return front.x-start;
        };
        const float neutral=push(0,false),first=push(1,false),braked=push(0,true);
        std::cout<<"Push travel: neutral "<<neutral<<" first "<<first<<" braked "<<braked<<std::endl;
        require(neutral>1 && first>0 && first<neutral && braked>0 && braked<neutral,
                "Neutral rolls farther than compression or brake-limited sliding");

        Car a,b;
        a.install(file); b.install(file);
        a.heading=b.heading=0;
        a.x=0; b.x=5.93f; b.y=.95f;
        a.speed=3;
        b.translateGround(4);
        require(!a.resolveTruck(b),"No impact between overpass and ground");
        b.translateGround(-4);
        require(a.resolveTruck(b) && b.coasting && b.speed>0 && std::abs(b.yaw)>.05f,
                "Off-centre push wakes and turns a sleeping truck");
        a.x=0; b.x=5.93f;
        a.speed=-2; b.speed=a.yaw=b.yaw=0;
        require(a.resolveTruck(b) && a.speed==-2 && b.speed==0,"Separating bumpers must not stick");
        b.x=.5f; b.y=2.15f;
        a.speed=5; a.sway=.25f; b.sway=0;
        require(a.resolveTruck(b) && b.sway>.06f && a.speed-b.speed>4.8f,
                "A glancing sideswipe transfers normal momentum without grabbing the other truck");

        for(auto* car:{&a,&b}) {
            car->park();
            car->heading=car->y=0;
            car->settle(0);
            car->parking=false;
            car->leave();
        }
        a.x=0; b.x=5.94f;
        for(int i=0;i<200;++i) {
            const float previous=b.speed;
            // A steady 2.7 kN shove from rest, not an impact at road speed.
            a.speed+=.008f*2700/a.body.mass_kg;
            a.advance(.008f,{},dry);
            b.advance(.008f,{},dry);
            a.resolveTruck(b);
            require(std::abs(b.speed-previous)<.03f && b.speed>-.01f && b.x-a.x>5.9f,
                    "Gentle sustained pressure must not chatter or interpenetrate");
        }
        require(b.x>6.25f && b.axles[0].wheels[0].omega>.5f,
                "A slow neutral push rolls the wheels rather than sliding a frozen body");
    }

    void checkTruckBank(const std::filesystem::path& file) {
        Car t;
        t.install(file);
        // Spin about a mixed axis while already tilted. With no contact,
        // axle articulation must not feed an accelerating tumble.
        t.park();
        t.settle(80);
        t.coasting=true;
        t.parking=false;
        t.body.roll=-.72f;
        t.body.pitch=-.83f;
        t.body.rollRate=3;
        t.body.pitchRate=4;
        const auto rotationEnergy=[&] {
            const auto& b=t.body;
            const auto w=t.tilt().transpose()*Car::Vec3{b.rollRate,-b.pitchRate,t.yaw};
            return .5f*(b.inertia.x*w.x*w.x+b.inertia.y*w.y*w.y+b.inertia.z*w.z*w.z);
        };
        const float initial=rotationEnergy();
        for(int i=0;i<60;++i) {
            t.advance(.05f,{},[](float,float){return Car::Ground{0,0,true};});
            require(std::abs(rotationEnergy()-initial)<.05f*initial,
                    "No self-acceleration in a tilted, airborne truck");
        }

        // Looking from the water, the left-hand open door overhangs
        // the bank. The nose passes underneath while the tail is higher.
        const auto hall=hangar::hall({},2.1f);
        std::array<Car::Barrier,2> doors;
        for(int i=0;i<2;++i) {
            const auto [p,r]=hall.doorLeaf(1,-1,i);
            doors[i]={p[0],p[1],p[2],1,0,r[0],r[1],r[2],0};
        }
        t.park();
        t.x=hall.fore_m-2.55f;
        t.y=-19;
        t.heading=0;
        t.settle(hall.floor_m-1.6f);
        t.body.pitch=-.7f;
        require(!t.resolveBarriers(doors),"An uphill tail must not catch the downhill nose on an overhead door");
        t.body.pitch=0;
        t.x=hall.fore_m-2;
        require(t.resolveBarriers(doors),"A level cab still strikes the visible door");

        // Approximate the oblique Budapest bank at one-metre intervals.
        // No network or local terrain cache is required for this replay.
        const auto bank=[&](float x,float y) {
            constexpr float drop[]={0,.14f,.54f,1.44f,2.83f,4.44f,5.62f,6.48f,6.90f,7.25f,7.58f,7.90f,8.07f};
            const float d=std::max(0.f,x-9-.6f*(y+20));
            constexpr int last=int(std::size(drop))-1;
            const int i=std::min(int(d),last);
            const float fall=i<last ? std::lerp(drop[i],drop[i+1],d-i) :
                             std::min(10.5f,drop[i]+.17f*(d-i));
            const float depth=std::max(0.f,fall-8.15f);
            return Car::Ground{hall.yardHeight_m()-fall,1,false,false,depth,depth>0,1};
        };
        for(float speed:{5.f,9.f}) {
            t.park();
            t.x=1; t.y=-19; t.heading=0;
            t.settle(bank(t.x,t.y).height);
            t.coasting=true;
            t.parking=false;
            t.speed=speed;
            const float spin=speed/Tire::loadedRadius_m;
            t.engine->recover(0,spin*DriveConnection::differentialRatio);
            for(auto& axle:t.axles) for(auto& w:axle.wheels) w.omega=spin;
            float lowest=t.body.z;
            for(int i=0;i<230;++i) {
                t.advance(i%2?.02f:.065f,{},bank,{},nullptr,doors);
                const auto& b=t.body;
                lowest=std::min(lowest,b.z);
                require(std::hypot(b.rollRate,b.pitchRate,t.yaw)<8 && b.vz<4 &&
                        b.z+(t.tilt()*b.cg).z<hall.floor_m+1,
                        "A bank or door impact must not spin up or launch the truck");
            }
            require(lowest<hall.yardHeight_m()-2,"The truck still drops down the steep bank");
        }
    }

    void checkTruckBalance(const std::filesystem::path& file) {
        const auto dry=[](float,float){return Car::Ground{0,0,true};};
        Car t;
        t.install(file);
        auto& b=t.body;
        const float runningKg=2*Axle::mass_kg+4*(Wheel::mass_kg+Tire::mass_kg+ShockAbsorber::mass_kg);
        const auto parked=b.cg;
        const float curb=b.mass_kg;
        require(std::abs(curb-b.dry.mass_kg-t.fuel-runningKg-Winch::limit*Winch::kgPerMeter)<.01f &&
                b.cg.z<vehicle_mass::centre(b.sprung).z,"Count the low running gear once, outside the springs");
        auto empty=b;
        empty.load(0,false);
        empty.weigh(t.axles,Car::wheelbase);
        require(std::abs(curb-empty.mass_kg-t.fuel)<.01f && empty.cg.x>parked.x && empty.cg.z>parked.z,
                "Emptying the low aft tank must move the CG forward and up");
        auto muddy=t.axles;
        muddy[0].wheels[0].tire.mudDepth_m=Tire::treadDepth_m;
        auto dirty=b;
        dirty.weigh(muddy,Car::wheelbase);
        require(dirty.mass_kg>curb && dirty.cg.x>parked.x && dirty.cg.y>parked.y && dirty.cg.z<parked.z,
                "Adhering mud must move the CG towards its actual wheel");
        t.board();
        require(std::abs(b.mass_kg-curb-vehicle_mass::operatorKg)<.01f && b.cg.y>parked.y && b.cg.z>parked.z,
                "Include the seated driver on the left");
        for(int i=0;i<75;++i) t.advance(.02f,{},dry);
        float weight=0;
        Car::Vec3 moment{};
        for(int a=0;a<2;++a) for(int i=0;i<2;++i) {
            const float normal=t.axles[a].wheels[i].tire.normal;
            weight+=normal;
            moment+=cross(t.tilt()*(t.localHub(a,i)-b.cg),Car::Vec3{0,0,normal});
        }
        require(std::abs(weight-b.mass_kg*9.81f)<.01f*weight && length(moment)<.01f*weight,
                "The four scales must recover the full weight and horizontal CG");
        const float height=b.z+(t.tilt()*b.cg).z;
        std::cout<<"T4: "<<b.mass_kg<<" kg, CG height "<<height<<" m, static stability factor "
                 <<Axle::trackWidth_m/(2*height)<<std::endl;

        // Coast into the same turn after the one-metre spawn drop.
        // Compare velocity in one frame (not the new heading against
        // the old one). A zero-grip or attitude-clamped truck must fail.
        const auto turn=[&](float steer,float bank,float wet,bool reverse=false) {
            t.park();
            t.board();
            t.heading=0;
            t.settle(1);
            const Car::Surface road=[=](float,float y){return Car::Ground{bank*y,wet,true};};
            for(int i=0;i<80;++i) t.advance(.02f,{},road);
            t.parking=false;
            t.speed=60/3.6f;
            const float spin=t.speed/Tire::loadedRadius_m;
            t.engine->recover(0,spin*DriveConnection::differentialRatio);
            for(auto& axle:t.axles) for(auto& w:axle.wheels) w.omega=spin;
            float peakG=0,roll=0,inside=weight;
            for(int i=0;i<125;++i) {
                const float v=t.sway,h=t.heading;
                t.advance(.02f,{.steer=reverse && i<15 ? -steer : steer},road);
                const float dh=t.heading-h;
                const float dv=std::sin(dh)*t.speed+std::cos(dh)*t.sway-v;
                peakG=std::max(peakG,std::abs(dv)/(.02f*9.81f));
                roll=std::max(roll,std::abs(b.roll));
                for(int side=0;side<2;++side)
                    inside=std::min(inside,t.axles[0].wheels[side].tire.normal+t.axles[1].wheels[side].tire.normal);
            }
            std::cout<<"Turn "<<steer<<" bank "<<bank<<" wet "<<wet<<" reverse "<<reverse<<": "
                     <<peakG<<" g, "<<roll*57.296f<<" deg, inside "<<inside<<" N\n";
            require(roll>.03f && roll<std::atan(std::abs(bank))+.2f && inside>0 && inside<.35f*weight,
                    "Load transfer must remain continuous through hard turns and steering reversals");
            return peakG;
        };
        for(float steer:{.2f,-.2f,.5f,1.f}) {
            const float g=turn(steer,0,0);
            require(g>.55f && g<.95f,"Dry pavement should still provide substantial cornering grip");
        }
        const float wet=turn(1,0,1);
        require(wet>.35f && wet<.6f,"Wet pavement reduces cornering grip");
        for(float bank:{.10f,.195f}) {
            require(turn(1,bank,0)>.45f && turn(1,bank,0,true)>.45f,
                    "The bank must not disappear as the uphill tires unload");
        }
    }

    // Look for a continuous shaft wall in the opaque hub geometry. The case,
    // a cap at either end or the X-ray selection highlight must not count.
    bool hasShaft(const EngineScene& scene, const ShaftLayout<float>& shaft) {
        const auto& mesh = scene.getPropellerVertices();
        const float start = std::min(shaft.from_m[0], shaft.to_m[0]);
        const float end = std::max(shaft.from_m[0], shaft.to_m[0]);
        for (std::size_t i = 0; i < scene.getHubVertexCount(); i += 3) {
            float lo = end, hi = start;
            bool wall = true;
            for (int j = 0; j < 3; ++j) {
                const auto p = mesh[i+j].position;
                lo = std::min(lo, p.x / u);
                hi = std::max(hi, p.x / u);
                wall &= std::abs(std::hypot(p.y, p.z) / u - shaft.radius_m) < 1e-5f;
            }
            if (wall && lo <= start + 1e-5f && hi >= end - 1e-5f) return true;
        }
        return false;
    }

    void checkStand(const EngineLayout<float>& layout, bool radial) {
        const auto mount = test_stand::radialMount(layout);
        require(bool(mount) == radial, "Wrong stand adapter for cylinder layout");
        if (!mount) return;
        require(shellContains(layout.shell, {mount->rearX_m, 0, mount->caseRadius_m}, 1e-5f),
                "Rear adapter must meet the crankcase");
        for (const auto& c : layout.cylinders) {
            require(mount->rearX_m < c.axialPosition_m - .5f*c.bore_m, "Ring overlaps a cylinder");
            require(mount->clearance_m > -c.point(c.headDistance_m())[2] + c.bore_m,
                    "Beam must clear the lower heads");
        }
    }
}

static void checkRoadTransmission(const std::filesystem::path& directory) {
    {
        Car t;
        t.install(directory/Car::stockDrawing);
        require(t.engine->ignition().magnetos==0 && t.motorLayout->cylinders.size()==6,
                "Truck must have the six-cylinder diesel");
        t.prioritizeDriving();
        t.driving=true;
        auto pavement=[](float,float){return Car::Ground{0,0,true};};
        // Keep the accelerator down across all upshifts. An undersized
        // clutch used to leave the engine at ignition cut even in fourth.
        require(t.clutchAssist,"A new truck must default to clutch assist");
        // Allow the predictive diesel time to pull through fourth at full load.
        for(int i=0;i<900;++i) {
            Car::Controls keys;
            keys.start=i<55;
            keys.range=i==80 || i==90 || i==275;
            keys.park=i==200;
            keys.throttle=i>=200;
            keys.shift=i==200 || i==300 || i==450 || i==620;
            t.advance(.02f,keys,pavement);
            require(t.drive.locked==(i>=80 && i<90),"Range must toggle at rest but not at road speed");
            if(i==199) require(t.rpm>600 && t.rpm<950,"T4 idle must settle below fast idle");
            if(i==340 || i==490 || i==660)
                require(t.engine->locked && t.rpm<2700,"Assisted upshift must drop RPM and lock");
            if(t.speed*3.6f>=60) {
                require(t.gearbox.currentGear==4 && t.engine->locked &&
                        t.rpm>1950 && t.rpm<2200,"Direct fourth should turn about 2070 RPM at 60 km/h");
                break;
            }
        }
        std::cout<<"predictive_acceleration,"<<t.time<<','<<t.speed*3.6f<<','<<t.rpm<<std::endl;
        require(t.speed*3.6f>=60,"Truck must reach road speed under its own power");
        for(int gear=5;gear<=7;++gear) {
            const float previous=t.gearbox.ratio(false);
            for(int i=0;i<50;++i)
                t.advance(.02f,{.throttle=.5f,.shift=i==0},pavement);
            const float ratio=t.gearbox.ratio(false);
            const float crank=t.engine->state().speed_rad_s();
            const float shaft=t.engine->state().outputSpeed_rad_s();
            require(t.gearbox.currentGear==gear && ratio>0 && ratio<previous &&
                    t.engine->locked && shaft>0 && std::abs(crank-ratio*shaft)<.01f,
                    "Each overdrive must lock the running engine to the new shaft ratio");
        }
        t.advance(.02f,{.shift=1},pavement);
        require(t.gearbox.currentGear==7 && t.engine->locked,
                "Shifting above seventh must not interrupt drive");
        for(int gear=6;gear>=4;--gear) {
            t.advance(.02f,{.shift=-1,.clutch=true},pavement);
            require(t.gearbox.currentGear==gear,"Downshift through the overdrives to direct fourth");
        }
        // With the tires in the air there is no road drag to hide an
        // open clutch. Test the assisted low-RPM cutoff in both directions.
        const auto freeSpin=[&](int gear,bool pedal) {
            Car coast;
            coast.install(directory/Car::stockDrawing);
            coast.driving=coast.ignition=coast.clutchAssist=true;
            coast.parking=false;
            coast.settle(20);
            coast.gearbox.currentGear=gear;
            const float ratio=gear ? coast.gearbox.ratio(false) : 6.f;
            const float shaft=45.f/ratio;
            coast.engine->recover(45,shaft);
            if(gear) {
                coast.gearbox.clutchEngagement=1;
                coast.engine->locked=true;
            }
            for(auto& axle:coast.axles) for(auto& wheel:axle.wheels)
                wheel.omega=shaft/DriveConnection::differentialRatio;
            for(int i=0;i<15;++i) coast.advance(.02f,{.stop=i==0,.clutch=pedal},pavement);
            require(!coast.ignition && coast.engine->locked==(gear!=0 && !pedal),
                    "K must not disengage an assisted gearbox, but Shift and neutral must");
            const float output=coast.engine->state().outputSpeed_rad_s();
            if(gear && !pedal)
                require(std::abs(coast.engine->state().speed_rad_s()-ratio*output)<.01f,
                        "The wheels must back-drive the unpowered crank below idle");
            std::cout<<"T4 coast: gear "<<gear<<" clutch pedal "<<pedal<<" retained "<<output/shaft<<std::endl;
            return output/shaft;
        };
        const float neutral=freeSpin(0,false);
        require(neutral>.5f && neutral<.97f && freeSpin(1,true)>.5f,
                "Unloaded neutral and declutched axles should coast with bearing losses");
        require(std::abs(freeSpin(1,false))<neutral && std::abs(freeSpin(-1,false))<neutral,
                "Compression must slow both forward and reverse more than neutral");
        // A sloped railing must catch the bumper before either front tire,
        // without blocking the road beneath it or beyond the end of the ramp.
        const std::array guards{Car::Barrier{0,0,3.8f,0,1,6,.17f,.31f,-.05f}};
        const auto driveAtRail=[&](float y,float height) {
            t.park();
            t.driving=true;
            t.parking=false;
            t.settle(height);
            t.x=-3.3f;
            t.y=y;
            t.heading=0;
            t.speed=22;
            t.advance(.06f,{},[&](float,float){return Car::Ground{height,0,true};},{},nullptr,guards);
        };
        driveAtRail(4,3.3f);
        require(t.blocked && t.x<=-2.92f && std::abs(t.speed)<.5f,"Fast bumper impact must stop at the guard");
        t.speed=-4;
        t.advance(.04f,{},[](float,float){return Car::Ground{3.3f,0,true};},{},nullptr,guards);
        require(!t.blocked && t.x<-3,"Truck must be free to reverse away from a guard");
        driveAtRail(4,0);
        require(!t.blocked && t.x>-2.5f,"Elevated guard must not block an underpass");
        driveAtRail(8,3.3f);
        require(!t.blocked && t.x>-2.5f,"Guard must end with the bridge panel");
        // Slide along connected panels under repeated pressure, including
        // the instant the bumper reaches the next panel's end cap.
        const std::array wall{Car::Barrier{-6,0,1,1,0,6,.2f,2,0},
                              Car::Barrier{6,0,1,1,0,6,.2f,2,0}};
        t.park();
        t.driving=true;
        t.parking=false;
        t.settle(0);
        t.heading=0;
        t.x=-3;
        t.y=1.285f;
        t.speed=7;
        for(int k=0;k<8;++k) {
            t.sway=-1;
            t.advance(.04f,{},pavement,{},nullptr,wall);
            require(t.y>=1.279f && t.speed>4,"A long wall must not trap a truck pressed against its side");
        }
        require(t.x>-1.5f,"The truck must travel along the wall across a joint");
        const Vector2 n{.6f,.8f};
        Vector2 v{-5,0}; // -3 inward, +4 tangent
        planar_contact::slide(n,v.x,v.y);
        require(std::abs(Vector2DotProduct(n,v))<1e-5f && std::abs(Vector2Length(v)-3.82f)<1e-5f,
                "Cancel only normal approach plus load-limited sliding friction");
        v={1,2};
        planar_contact::slide(n,v.x,v.y);
        require(v.x==1 && v.y==2,"A separating velocity must not be damped");
    }
    {
        Car t;
        t.install(directory/"danube-t4.xml");
        t.prioritizeDriving();
        t.driving=true;
        auto pavement=[](float,float){return Car::Ground{0,0,true};};
        const auto initial=t.fuel;
        // Select the full range with the manual clutch while parked.
        t.advance(.02f,{.range=true,.toggleAssist=true},pavement);
        require(!t.clutchAssist,"V disables assist independently on this truck");
        for(int gear=1;gear<=7;++gear) {
            t.advance(.02f,{.shift=1,.clutch=true},pavement);
            require(t.gearbox.currentGear==gear && t.drive.locked &&
                    std::abs(t.gearbox.ratio(true)-1.87f*t.gearbox.ratio(false))<1e-5f,
                    "All seven manual gears are available in low range");
        }
        for(int gear=6;gear>=0;--gear) t.advance(.02f,{.shift=-1,.clutch=true},pavement);
        t.advance(.02f,{.range=true},pavement);
        const auto started=std::chrono::steady_clock::now();
        for(int i=0;i<200;++i) {
            Car::Controls keys;
            keys.start=i<55;
            keys.shift=i==58 || i==60;
            keys.clutch=i>=59 && i<65;
            keys.park=i==60;
            keys.throttle=i>=60?.65f:0;
            keys.lamp=i==8;
            t.advance(.02f,keys,pavement);
            if(i==0) require(t.amps>100 && t.volts<12,"DC starter must draw battery current");
            if(i==58) require(t.gearbox.currentGear==0,"Manual shifts require the clutch pedal");
            if(i==64) require(t.gearbox.currentGear==1 && t.gearbox.clutchEngagement==0,
                             "Holding the pedal keeps first gear disconnected");
        }
        require(t.fuel<initial && t.speed>1 && t.rpm>400 && t.rpm<3400 && t.bulbs[0].light>.5f,
                "The installed engine must start from its battery, burn fuel and drive the loaded wheels");
        const auto elapsed=std::chrono::duration<double>(std::chrono::steady_clock::now()-started);
        std::cout<<"T4: "<<t.time<<" simulated seconds in "<<elapsed.count()<<" s (physics only), "
                 <<t.speed<<" m/s, "<<t.rpm<<" rpm\n";
        require(t.engine->airSpeed()>4.f,"Fan and road motion should cool the radiator");
        const auto bare=t.drive.reflected(t.axles);
        require(t.engine->locked && std::abs(t.engine->state().outputInertia_kgm2()-bare)<.001f
                && t.exhaust>0 && t.oil>0,
                "The road transmission must reflect running gear, not test propeller inertia");
        Car::Controls brake;
        brake.brake=1;
        brake.clutch=true;
        for(int i=0;i<100;++i) t.advance(.02f,brake,pavement);
        require(std::abs(t.speed)<.25f,"Drum brakes should stop the truck");
        auto bog=[](float,float){return Car::Ground{0,1,false};};
        for(int i=0;i<65;++i) t.advance(.02f,brake,bog);
        const auto& tire=t.axles[0].wheels[0].tire;
        require(tire.sink>.06f && tire.mudDepth_m>0 && t.drive.reflected(t.axles)>bare &&
                t.body.z<-.04f,"Soft soil must deform, stick, increase inertia and lower the body");
        Tire casing;
        casing.support(.46f,0);
        float area=casing.area();
        casing.support(.41f,0);
        require(casing.area()>area && casing.normal>15000,"Tire footprint should grow under load");
        t.park();
        float fuel=t.fuel;
        t.advance(.05f,{},pavement);
        require(t.fuel==fuel && !t.driving && t.rpm==0,"Parked trucks should sleep");
        t.driving=true;
        t.settle(0);
        const float initialAngle=t.heading;
        for(int i=0;i<140;++i) {
            Car::Controls keys;
            keys.start=i<55;
            if(i==60) {keys.shift=-1; keys.range=true; keys.park=true; keys.clutch=true;}
            if(i>=60) {keys.throttle=.6f; keys.steer=.55f;}
            t.advance(.02f,keys,[](float x,float y) {
                return Car::Ground{.06f*std::sin(x*1.6f+y),0,true};
            });
        }
        require(t.speed<-.5f && t.drive.locked && std::abs(std::remainder(t.heading-initialAngle,6.2831853f))>.01f &&
                std::abs(t.body.roll)<.25f && t.axles[0].wheels[0].steer>t.axles[0].wheels[1].steer,
                "Low reverse should steer over an uneven road with more lock on the inside wheel");
        require(!t.water && t.splashes.pending.empty(),"Dry roads need neither a CFD grid nor water spray");
        float depth=0;
        auto ford=[&](float,float){return Car::Ground{0,.62f,false,false,depth,true};};
        workshop::CanalWater ambient({0,0});
        const Car::WaterEnvironment current{ambient,0,[](float,float){return 1.f;},
            [&](float,float){return depth;},[](float,float){return Vector2{.3f,-.2f};}};
        t.advance(.02f,{},ford,{},&current);
        require(t.water && t.displaced_m3==0,"Approaching a bank should prime the water grid without lift");
        require(t.water->current().y==-.2f,"A ford must sample the current into the truck's own patch");
        for(int i=1;i<=35;++i) {
            depth=.01f*i;
            t.advance(.02f,{.throttle=.6f},ford);
        }
        float wake=0;
        for(int i=0;i<t.water->side;++i) for(int j=0;j<t.water->side;++j)
            wake=std::max(wake,std::abs(t.water->disturbanceCell(i,j).height));
        require(!t.blocked && !t.drowned && t.ignition && t.rpm>400 && t.intakeDepth<0 &&
                t.displaced_m3>.03f && wake>.0001f && t.speed<-.1f,
                "Shallow water must admit a running truck and receive tire displacement");
        for(int k=0;k<4;++k)
            require(t.contacts[k].waterDepth==depth && t.immersion_m[k]>.05f,
                    "Each tire should report its own water contact in a ford");
        require(!t.splashes.pending.empty(),"Treads cutting the ford surface throw water");
        t.splashes.pending.clear();
        depth=2.2f;
        t.advance(.04f,{},ford);
        require(t.intakeDepth>0 && !t.drowned,"A brief splash should not drown the intake");
        for(int i=0;i<70;++i) t.advance(.02f,{.start=true},ford);
        std::cout<<"Flooded truck: "<<t.rpm<<" rpm, displacement "<<t.displaced_m3<<" m3"<<std::endl;
        require(t.drowned && !t.ignition && !t.engine->locked && std::abs(t.rpm)<30 &&
                t.displaced_m3>.8f,"Sustained submersion must arrest the crank and inhibit restart");
        auto deep=[](float,float){return Car::Ground{-5,.62f,false,false,7.2f,true};};
        t.splashes.pending.clear();
        // The cab roof is initially still above the surface. Its plunge
        // should throw spray; only test for silence once it is underwater.
        for(int i=0;i<200;++i) t.advance(.02f,{},deep);
        require(t.intakeDepth>3 && !t.splashes.pending.empty(),"The sinking cab displaces water at the surface");
        t.splashes.pending.clear();
        for(int i=0;i<100;++i) t.advance(.02f,{},deep);
        require(t.splashes.pending.empty(),"Fully submerged truck must not throw airborne spray");
        require(t.drowned && t.intakeDepth>5 && std::abs(t.body.z+5)<.2f && std::abs(t.body.vz)<.25f &&
                std::abs(t.body.pitch)<.15f && std::abs(t.body.roll)<.15f,
                "A flooded truck must sink completely and settle on the submerged bed");
        t.advance(.02f,{},pavement);
        require(!t.water && t.drowned,"Leaving water releases the patch before the intake drains");
        t.park();
        require(!t.drowned && !t.water && !t.ignition,"Recovery must clear flooding without starting the engine");
    }
}

#include "world_travel.hpp"

int main(int argc, char** argv) try {
    checkWorldTravel();
    {
        auto travel=std::make_unique<EngineScene>();
        const auto home=travel->getGlobalLocation();
        const auto epoch=travel->deliveryGeneration();
        const auto key=world::tileFor(home,15);
        travel->setTerrainTile({key,2,{550,550,550,550}});
        for(auto site:{world::Geodetic{-home.latitude_deg,home.longitude_deg-180},
                       world::workshopLocation(6).coordinate,home}) {
            site.height_m=600;
            auto p=travel->flightPosition(site);
            travel->setObserver(p,true);
            require(world::bearingTo(travel->locationAt(travel->observerPosition()),site).distance_m<1 &&
                    std::abs(p.z/u+travel->terrainDatum_m()-600)<.01 &&
                    travel->deliveryGeneration()==epoch && travel->terrainCalibrated(),
                    "A long flight step preserves geographic data and height through rebasing");
        }
        require(!travel->remoteFlight(),"Return to the workshop frame");
        require(travel->terrainTileCount()==1,"A camera rebase leaves geographic tiles available");
        const auto singapore=world::workshopLocation(6).coordinate;
        const auto simulate=[&](world::travel::Pose from,world::Geodetic to,bool delayed) {
            world::travel::Journey trip{world::travel::Flight(from,to,550),{}};
            double peak=from.eye.height_m;
            Vector3 eye{};
            while(!trip.arrived()) {
                const double dt=1./60;
                trip.advance(dt,true);
                if(!delayed || trip.elapsed>trip.flight.duration-.05) trip.refine(550,dt);
                const auto pose=trip.pose();
                peak=std::max(peak,pose.eye.height_m);
                eye=travel->flightPosition(pose.eye);
                travel->setObserver(eye,true);
                require(world::bearingTo(travel->locationAt(travel->observerPosition()),pose.eye).distance_m<1,
                        "The projected ground track follows the geodesic across frame changes");
            }
            if(delayed) trip.refine(550,1);
            const auto pose=trip.pose();
            require(std::abs(pose.eye.height_m-600)<1 &&
                    world::bearingTo(travel->locationAt(eye),to).distance_m<1,"Flight endpoint at 50 m");
            std::cout<<"World travel "<<trip.flight.route.distance()<<" m in "<<trip.elapsed
                     <<" s, peak "<<peak<<" m, clearance "<<pose.eye.height_m-550<<" m\n";
            return pose;
        };
        const world::travel::Pose start{{home.latitude_deg,home.longitude_deg,600},0,0};
        simulate(start,{47.44,19.05},false);
        const auto arrival=simulate(start,singapore,false);
        simulate(arrival,home,true);
        simulate(world::travel::globePose(0,-160,80),home,false);
        require(!travel->remoteFlight(),"End the return flight at home");
        const auto original=travel->getWorkshopLocationIndex();
        bool rejected=false;
        try { travel->teleportWorkshop(1,"nonexistent-flight-test-launch.xml"); }
        catch(const std::exception&) { rejected=true; }
        require(rejected && travel->getWorkshopLocationIndex()==original &&
                travel->deliveryGeneration()==epoch,"Failed preparation preserves the active workshop");
        travel->setFlightOrigin(home);
        require(travel->deliveryGeneration()!=epoch,"A destructive origin change invalidates deliveries");
    }
    if(argc==3 && std::string_view(argv[2])=="--world-travel") return 0;
    if(argc==3 && std::string_view(argv[2])=="--transmission") {
        checkRoadTransmission(argv[1]);
        return 0;
    }
    if(argc==3 && std::string_view(argv[2])=="--predictive-petrol") {
        const Car::Surface road=[](float,float){return Car::Ground{0,0,true};};
        unsigned failures=0;
        for(const auto& model:garage::catalogue) {
            if(model.model==garage::Model::truck) continue;
            for(bool live:{false,true})
            try {
                Car car;
                const garage::Livery finish{model.model,model.body,model.wings};
                const auto file=std::filesystem::path(argv[1])/model.drawing;
                car.install(file,finish,live ? Car::Timing::interactive : Car::Timing::fixed);
                car.board();
                if(live) car.prioritizeDriving();
                const auto* drive=car.roadDrive();
                require(drive && !car.diesel,"Missing predictive petrol installation");
                const auto fuel=drive->state().tank_kg();
                for(int i=0;i<65;++i) car.advance(.02f,{.throttle=.2f,.start=true},road);
                std::cout<<"predictive_petrol_start,"<<model.drawing<<','<<car.rpm<<','
                         <<drive->state().charge().totals.sparks<<std::endl;
                require(car.rpm>500 && drive->state().charge().totals.sparks>0,
                        "Petrol engine did not start under its own ignition");
                for(int i=0;i<100;++i)
                    car.advance(.02f,{.throttle=.8f,.shift=i==0,.park=i==0},road);
                std::cout<<"predictive_petrol_drive,"<<model.drawing<<','<<car.rpm<<','<<car.speed
                         <<','<<fuel-drive->state().tank_kg()<<std::endl;
                require(car.speed>1 && car.rpm>450 && std::abs(car.body.roll)<.2f &&
                        drive->state().tank_kg()<fuel && drive->total.steps>0 &&
                        (live ? drive->total.longestTick>std::chrono::microseconds(20) :
                                drive->total.longestTick==std::chrono::microseconds(20)),
                        "Invalid predictive petrol launch, fuel use or solver identity");
                checkVehicleExhaust(car.audioFeed,car.rpm);
                Car restored;
                restored.install(file,finish);
                require(restored.roadDrive() && restored.engine->total.elapsed.count()==0,
                        "Passenger car refit must create a cold predictive drive");
            } catch(const std::exception& e) {
                std::cerr<<model.drawing<<": "<<e.what()<<'\n';
                ++failures;
            }
        }
        return failures ? 1 : 0;
    }
    if(argc==3 && (std::string_view(argv[2])=="--predictive-road" ||
                   std::string_view(argv[2])=="--predictive-road-fixed")) {
        checkExhaustGaps();
        checkPredictiveTruck(std::filesystem::path(argv[1])/Car::stockDrawing,
                             std::string_view(argv[2])=="--predictive-road-fixed");
        return 0;
    }
    checkRoadTransmission(argv[1]);
    checkTireSounds(std::filesystem::path(argv[1]).parent_path()/"assets"/"ambience"/"tires");
    checkExhaustGaps();
    checkCurrents();
    checkTraffic();
    checkRoadMeshes();
    for(const auto& model:garage::catalogue) {
        if(model.model==garage::Model::truck) continue;
        Car car;
        car.install(std::filesystem::path(argv[1])/model.drawing,{model.model,model.body,model.wings});
        require(!car.hasWinch() && !car.diesel && car.motorLayout->cylinders.size()==4 &&
                car.engine->ignition().magnetos==1 && car.gearbox.highest==4,"Civilian running gear and ignition");
        car.board();
        const Car::Surface road=[](float,float){return Car::Ground{0,0,true};};
        for(int i=0;i<65;++i) car.advance(.02f,{.throttle=.2f,.start=true,.range=i==0},road);
        std::cerr<<model.name<<" start "<<car.rpm<<" rpm, "<<car.body.mass_kg<<" kg\n";
        require(car.rpm>500 && !car.drive.locked,"Each petrol four must self-start without a low range");
        for(int i=0;i<100;++i) car.advance(.02f,{.throttle=.8f,.shift=i==0,.park=i==0},road);
        std::cerr<<model.name<<" road "<<car.rpm<<" rpm, "<<car.speed<<" m/s\n";
        require(car.speed>1 && car.rpm>450 && std::abs(car.body.roll)<.2f,"Rear drive launch on level pavement");
        checkVehicleExhaust(car.audioFeed,car.rpm);
    }
    {
        const Vector2 way[]={{-40,0},{0,0},{24,9},{44,10}};
        const auto parts=railway::curve(way,false);
        require(parts.size()==5,"Both railway corners need circular fillets");
        for(size_t i=1;i<parts.size();++i) {
            const auto a=parts[i-1].at(1),b=parts[i].at(0);
            require(Vector2Distance(a.p,b.p)<.001f && Vector2Distance(a.forward,b.forward)<.0001f,
                    "Railway arcs must match both adjacent tangents without a kink");
        }
        railway::Network network;
        auto& line=network.lines.emplace_back();
        railway::sample(parts,{},[&](int,railway::Station s){line.push_back(s);});
        network.index();
        const auto incline=[](Vector2 p){
            return std::max(0.f,p.x*.07f)+(p.x< -18 ? -.08f : .08f)*p.y;
        };
        network.profile(incline,2.5f); // enough engineered fill to meet the full grade target
        for(size_t i=1;i<line.size();++i) {
            const auto& a=line[i-1];
            const auto& b=line[i];
            const float length=Vector2Distance(a.p,b.p);
            require(length>.63f && length<.67f && std::abs(b.z-a.z)<=.04f*length+.0001f,
                    "Keep uniform sleeper spacing and a bounded rail grade through bends");
            for(float side:{-railway::axis,railway::axis})
                require(std::abs((b.z-a.z)+side*(b.bank-a.bank))<=.04f*length+.0002f,
                        "Changing cant cannot spend the same grade budget twice");
        }
        const auto hillside=[](Vector2 p){return p.x*.3f+.08f*p.y*p.y;};
        network.profile(hillside);
        for(const auto& s:line)
            require(s.z==hillside(s.p) && std::abs(s.bank)<=.10001f,
                    "Smoothing railway cant must never raise or lower the track centre");
        network.profile([](Vector2){return 0.f;});
        const auto height=[&](Vector2 p){return network.support(p,0,1,Tire::outerRadius_m);};
        for(const auto& a:line) for(float side:{-1.f,1.f}) {
            const auto p=Vector2Add(a.p,Vector2Scale(railway::left(a.forward),side*railway::axis));
            require(std::abs(height(p)-railway::crown)<.001f,
                    "A tire on either rail must not drop through a curved joint");
        }
        const auto sleeper=Vector2Lerp(line[3].p,line[4].p,.5f);
        require(height(sleeper)>height(line[3].p)+.025f && height(sleeper)<railway::crown,
                "Sleepers have lower, separate impacts between rail heads");
    }
    {
        StandExhaustLoop loop(.001);
        std::vector<float> main(40,1),other(40,-1);
        loop.fresh(main,other,3000);
        main.assign(5,2);
        other.assign(5,-2);
        loop.fresh(main,other,3000);
        require(main.size()==5 && other.size()==5 && main.front()==2 && other.front()==-2 &&
            !loop.bridge(main,other,5),"Do not prepend replay to available exhaust");
        main.clear(); other.clear();
        require(loop.bridge(main,other,5) && main.front()==2 && other.front()==-2 && main.back()==1,
                "Crossfade both banks on a short gap");
        main.assign(5,3); other.assign(5,-3);
        loop.fresh(main,other,1500);
        require(main.size()==5 && main.front()==1 && main.back()==3 && other.back()==-3,
                "Smooth the return to fresh pressure without adding time");
        main.clear(); other.clear();
        require(loop.bridge(main,other,5) && main.size()==5 && other.size()==5,
                "Use a short measured fragment before an entire cycle is available");
        main.clear(); other.clear();
        loop.clear();
        require(!loop.bridge(main,other,5),"Leaving the cab must discard old exhaust");
        main.assign(200,1);
        loop.fresh(main,other,3000);
        main.clear();
        require(loop.bridge(main,other,40) && other.empty(),"Single bank playback");
        loop.fresh(main,other,0);
        main.clear();
        require(!loop.bridge(main,other,5),"Stopped engine must not loop");
    }
    {
        truck_view::FramePacing pacing;
        float elapsed=0,sim=0;
        for(int i=0;i<60;++i) {
            const float dt=i==10 ? .065f : .016f;
            elapsed+=dt;
            const float step=pacing.advance(dt);
            require(step<.030f,"One missed frame must not triple next frame's engine workload");
            sim+=step;
        }
        require(std::abs(elapsed-sim)<.00001f,"Pay back a presentation stall without slowing the truck");
        truck_view::FramePacing live;
        const auto first=live.live(.150f);
        live.observe(first,.240,.150f);
        const auto next=live.live(.150f);
        require(first<=.012f && next<=.002001f && live.deferred==0 &&
                std::abs(live.skipped_s+first+next-.300)<1e-7,"Live overload must shed and report wall debt");
        live.observe(next,.001,.010f);
        require(live.live(.010f)>next && pacing.skipped_s==0,"Only the live clock can skip and recover");
        truck_view::FramePacing starter;
        starter.observe(.012f,.080,.2f,true);
        require(std::abs(starter.live(.2f)-.012f)<1e-6f,"Starter must use the additional slow-frame budget");
        starter.observe(.012f,.080,.2f,false);
        require(std::abs(starter.live(.2f)-.006f)<1e-6f,"Release must restore normal driving limits");
        for(int i=0;i<20;++i) starter.observe(.010f,.004,.050f);
        require(starter.live(.05f)==.05f,"A fast solver must be allowed to cover the full frame");
        starter.observe(.025f,.034,.025f);
        require(starter.live(.05f)==.05f,"One preempted frame must not discard the next grant");
        const double skippedBefore=starter.skipped_s;
        const float delayed=starter.live(.085f);
        const float caught=starter.live(.025f);
        require(std::abs(delayed+caught-.110f)<1e-6f && starter.skipped_s-skippedBefore<1e-6 && starter.deferred<1e-6f,
                "Repay a short presentation delay with the available spare capacity");
        for(int i=0;i<4;++i) starter.observe(.025f,.034,.025f);
        require(starter.live(.05f)<.012f && starter.skipped_s>skippedBefore,
                "Persistent overload must exhaust the bounded spare time and shed demand");
    }
    for(auto band:{scene_depth::floating,scene_depth::fixed}) {
        float previous=0;
        for(float altitude:{0.f,300.f,1000.f,8500.f,14000.f,22000.f,45000.f,80000.f,18000000.f}) {
            const auto v=scene_depth::flight(band,altitude,40000,.07f);
            const double tangent=std::sqrt(std::pow(6371000.+altitude,2)-6371000.*6371000.);
            require(v.groundRadius_m>=40000 && v.cloudRadius_m>=20000 &&
                    v.cloudRadius_m<=v.groundRadius_m && v.cloudRadius_m/1.2+1>=tangent,
                    "Ground and cloud ranges cover the tangent from low flight through orbit");
            require(v.groundRadius_m>previous && v.near_m<v.split_m && v.split_m<v.far_m &&
                    v.far_m>std::hypot(altitude,v.groundRadius_m),"Horizon grows and both depth passes stay valid");
            previous=v.groundRadius_m;
        }
        const auto mountain=scene_depth::flight(band,20,40000,.07f,2800);
        const auto flight=scene_depth::flight(band,2820,40000,.07f);
        const scene_depth::LocalView highland{20,2800,40000},coast{20,0,40000};
        const auto local=highland.planes(band,10);
        require(local.near_m==.025f && local.split_m==band.split_m && local.cloudRadius_m==flight.cloudRadius_m &&
                local.far_m==mountain.far_m && highland.aerialAltitude_m()==2820 && coast.aerialAltitude_m()==0,
                "All local cameras must use flight clipping, lighting and spherical terrain at the same sea altitude");
        require(highland.groundDistance_m([]{return 17.f;})==3 && coast.groundDistance_m([]{return 25.f;})==1 &&
                highland.lookahead_m(10)==30 && highland.lookahead_m(100000)==22000,
                "Terrain LOD uses camera clearance, not boom length, with one bounded travel prediction");
        const scene_depth::LocalView orbit{18000000,0,40000};
        require(orbit.groundDistance_m([]()->float {throw std::runtime_error("No ground in orbit");})==18000000,
                "Orbit must not query unloaded terrain");
        require(mountain.groundRadius_m==flight.groundRadius_m && mountain.far_m>190000 &&
                mountain.near_m==.07f && mountain.split_m==band.split_m,
                "Sea-level altitude sets the horizon without moving the local near plane");
    }
    {
        constexpr terrain::Lod detail{};
        const auto band=terrain::Lod::regional(10000);
        require(detail.fine_m()>=500 && detail.inner()%8==0 &&
                detail.inner()*10>=detail.fine_m()+200 && band.start>=500 &&
                band.end>band.start && band.end<=10000,"Protect the terrain core and bound the atlas blend");
    }
    for(double lon:{-179.99,0.,179.99}) {
        require(world::aerialPlan({47,lon,0},0).empty() && !world::aerialPlan({47,lon,0},120).empty(),
                "The local mesh can request aerial coverage before a 300 m climb");
        const auto plan=world::aerialPlan({47,lon,0},5000);
        std::array<bool,world::AerialTile::count> used{};
        for(auto key:plan) {
            const auto i=world::AerialTile::slot(key);
            require(i>=0 && i<int(used.size()) && !used[i],"Unique aerial slots, including the date line");
            used[i]=true;
        }
        require(plan.size()==116 && world::aerialPlan({47,lon,0},18000000).size()==64,
                "Only the global level needs to be drawn in orbit");
        require(world::aerialPlan({47,lon,0},75000).size()==116,
                "High-altitude flight keeps fine aerial coverage regardless of frame time");
    }
    {
        auto roof=std::make_shared<world::MapTile>();
        roof->key={14,8889,5777};
        roof->buildings.push_back({.02f,.02f,.2f,.08f,.6f,12});
        world::SkylineTile original;
        original.children[3]=roof;
        const auto image=EngineScene::bakeRoofs(original);
        require(image && (image->texels[32*64+32]>>24)>0 && image->texels.front()==0,
                "Downsampled top views cover only the rotated roof footprint");
    }
    require(argc == 2, "Expected engine directory");
    {
        world::CrossingGate gate;
        gate.request(true);
        gate.advance(1,false);
        require(gate.active() && gate.closure()==0,"Give traffic advance warning before descending");
        gate.advance(4,true);
        require(gate.closure()==0,"Do not lower the arm through an occupied lane");
        gate.advance(2,false);
        require(gate.closure()==.5f,"Gate should rotate rather than snap into place");
        gate.request(false);
        gate.advance(1,false);
        require(gate.closure()>0 && gate.closure()<.5f,"Reverse an in-flight gate without teleporting");
        gate.advance(2,false);
        require(!gate.active(),"Reopening must clear the warning lights");
    }
    for(auto band:{scene_depth::floating,scene_depth::fixed}) {
        const float split=band.split_m*u, end=85000*u;
        const auto vp=MatrixPerspective(.65,16./9.,.1,end);
        const auto close=scene_depth::projection(vp,.1f,split);
        const auto distant=scene_depth::projection(vp,split,end);
        const auto depth=[](Matrix m,float d,float low,float high) {
            return std::lerp(low,high,(m.m14-d*m.m10)/(m.m15-d*m.m11));
        };
        const auto nearZ=[&](float d){ return depth(close,d,band.boundary,1); };
        const auto farZ=[&](float d){ return depth(distant,d,0,band.boundary); };
        require(std::abs(nearZ(.1f)-1)<1e-6f && std::abs(farZ(end))<1e-6f &&
                std::abs(nearZ(split)-farZ(split))<1e-6f &&
                nearZ(split-10*u)>band.boundary && farZ(split+10*u)<band.boundary,
                "Two complementary camera frusta must meet at one reversed depth");
        require(farZ(14000*u)>farZ(14000.1f*u) && farZ(65000*u)>0,
                "Preserve depth separation at the skyline and room beyond the terrain fade");

        // scenery.vert relies on the projected eye's Z to move only the
        // depth of a card. Check that contract with a translated camera.
        const Vector3 eye{1480*u,-590*u,4*u};
        const auto view=MatrixLookAt(eye,Vector3Add(eye,{1,0,0}),{0,0,1});
        const auto camera=MatrixMultiply(view,vp);
        for(bool far:{false,true}) {
            const float n=far ? split : .1f,f=far ? end : split;
            const auto translated=MatrixMultiply(MatrixTranslate(-56000*u,24000*u,-7*u),camera);
            const auto relative=scene_depth::eyeRelative(scene_depth::projection(translated,.1f,split),n,f);
            const auto reference=scene_depth::projection(vp,n,f);
            require(relative.m12==0 && relative.m13==0 && relative.m15==0 &&
                    relative.m14==reference.m14 && relative.m2==-reference.m10 &&
                    relative.m3==1 && relative.m4==-vp.m0 && relative.m9==vp.m5,
                    "Eye-relative grass retains the camera axes and both reversed-depth constants");
        }
        const auto cardDepth=[&](bool far,float distance,float pull) {
            const auto m=far ? scene_depth::projection(camera,split,end) :
                               scene_depth::projection(camera,.1f,split);
            const auto z=[&](Vector3 p){ return m.m2*p.x+m.m6*p.y+m.m10*p.z+m.m14; };
            const auto p=Vector3Add(eye,{distance,0,0});
            const float w=m.m3*p.x+m.m7*p.y+m.m11*p.z+m.m15;
            return (z(p)+z(eye)*pull/(distance-pull))/w;
        };
        for(float d:{1400*u,14000*u}) {
            const auto m=d>split ? distant : close;
            const float card=cardDepth(d>split,d,10*u);
            require(card>depth(m,d-6*u,0,1) && card<depth(m,d-11*u,0,1) && card<depth(m,d-250*u,0,1),
                    "Billboard should clear local ground but remain behind closer terrain");
        }
        require(cardDepth(false,split+4*u,10*u)>0 && cardDepth(true,split+4*u,10*u)>1,
                "A card pulled across the depth split must survive only in the near pass");
    }
    {
        using namespace sun_shadow;
        uint32_t right=0, previousSide=atlasWidth;
        float previousRadius=0;
        const Vector3 eye{1480*u,-590*u,4*u};
        for(const auto& level:levels) {
            require(level.x>=right && level.x+level.side<=atlasWidth && atlasWidth+level.side<=atlasHeight,
                    "Sun shadow tiles must not overlap each other or the lamp atlas");
            require(level.radius>previousRadius && level.side<previousSide,
                    "Farther sun shadows must use fewer pixels for a larger area");
            previousSide=level.side;
            previousRadius=level.radius;
            right=level.x+level.side;
            for(auto sun:{Vector3{0,0,1},Vector3{.6f,0,.8f},Vector3Normalize({1,-1,.01f})}) {
                const auto matrix=level.projection(eye,sun);
                const auto center=Vector3Transform(eye,matrix);
                const auto blocker=Vector3Scale(sun,150*u);
                const auto caster=Vector3Transform(Vector3Add(eye,blocker),matrix);
                require(std::abs(center.x)<=1.05f/level.side && std::abs(center.y)<=1.05f/level.side &&
                        std::abs(center.z)<1e-4f,"Snapping must keep the eye within half a texel");
                require(std::abs(caster.x-center.x)<1e-4f && std::abs(caster.y-center.y)<1e-4f &&
                        caster.z<center.z && caster.z>-1 && level.casts(blocker,sun,0),
                        "A sunward caster must survive culling and win the depth test, even at grazing angles");
                require(!level.casts(Vector3Scale(sun,-2*level.radius),sun,0),
                        "Reject objects entirely behind all receivers");
            }
            const float texel=2*level.radius/level.side;
            const Vector3 edge{level.radius+texel,0,0};
            require(!level.casts(edge,{0,0,1},0) && level.casts(edge,{0,0,1},2*texel),
                    "Cull distant lateral casters without clipping objects straddling a cascade edge");
            const auto stable=level.projection({.4f*texel,0,0},{0,0,1});
            const auto moved=level.projection({.6f*texel,0,0},{0,0,1});
            require(std::abs(stable.m12)<1e-6f && std::abs(moved.m12+2.f/level.side)<1e-6f,
                    "Light-space translation must advance by whole texels");
        }
    }
    {
        world::CelestialSky sky{};
        sky.sun.up=-.5;
        sky.moon={0,0,1};
        sky.angularRadius=std::asin(1737.4/384400.);
        sky.illuminated=1;
        const auto full=sky_light::evaluate(sky,0);
        require(std::abs(sky_light::moonLux(sky)-.25f)<.001f && full.direction.z==1 &&
                full.direct.z>0 && full.direct.z<.05f,"Full Moon should be a faint directional source");
        sky.illuminated=.5;
        const auto quarter=sky_light::evaluate(sky,0);
        require(quarter.direct.z>.06f*full.direct.z && quarter.direct.z<.12f*full.direct.z,
                "A quarter Moon is much dimmer than half a full Moon");
        sky.illuminated=0;
        const auto dark=sky_light::evaluate(sky,0);
        require(dark.direct.z==0 && dark.ambient.z<quarter.ambient.z,"No direct light from a new Moon");
        sky.illuminated=1;
        sky.moon={0,0,-1};
        require(sky_light::moonLux(sky)==0,"No moonlight below the horizon");
        sky.sun.up=1;
        const auto noon=sky_light::evaluate(sky,0);
        const auto overcast=sky_light::evaluate(sky,1);
        require(noon.direction.z==1 && noon.direct.z>10*full.direct.z &&
                overcast.ambient.x<noon.ambient.x && overcast.ambient.z<noon.ambient.z,
                "Daylight follows the Sun and thick clouds reduce diffuse sky light");
        sky.sun.up=std::sin(5.*std::numbers::pi/180.);
        sky.sun.east=std::sqrt(1-sky.sun.up*sky.sun.up);
        const auto golden=sky_light::evaluate(sky,0);
        require(golden.ambient.x>golden.ambient.z && noon.ambient.x<noon.ambient.z,
                "Low sunlight warms the diffuse fill as well as the direct beam");
    }
    world::PlanetWorld planet;
    {
        using namespace std::chrono;
        const auto wall=sys_days{year{2026}/12/31}+hours{22}+seconds{33};
        world::RealTimeClock clock;
        constexpr int east=5*3600+45*60;
        const auto live=clock.localTime(85,east,wall);
        require(!live.manual && !live.approximate && live.date==2027y/January/1 && live.minuteOfDay==3*60+45,
                "Civil offsets include fractional hours and local calendar rollover");
        clock.setLocalTime(23*60+59,east,wall);
        require(clock.now(wall)==sys_days{year{2027}/1/1}+hours{18}+minutes{14} &&
                clock.localTime(85,east,wall+minutes{1}).minuteOfDay==0,
                "Manual time keeps the local date, clears seconds and ticks through midnight");
        require(clock.localTime(-74,-5*3600,wall).minuteOfDay==13*60+14,
                "Travel converts the same manual instant into the destination's time");
        const auto before=clock.generation();
        clock.setLocalTime(world::LocalDateTime{2027y/July/1,30},east,wall);
        require(clock.generation()==before+1 && clock.now(wall)==sys_days{2027y/June/30}+hours{18}+minutes{45} &&
                clock.localTime(85,east,wall).date==2027y/July/1 &&
                clock.localTime(-74,-5*3600,wall).date==2027y/June/30,
                "A single date edit refreshes billboards and crosses local midnight correctly");
        bool rejected=false;
        try { clock.setLocalTime(world::LocalDateTime{2027y/February/29,30},east,wall); }
        catch(const std::invalid_argument&) { rejected=true; }
        require(rejected && clock.generation()==before+1 && clock.localTime(85,east,wall).date==2027y/July/1,
                "Invalid dates must not roll into another month or change the clock");
        const auto generation=clock.generation();
        clock.setLocalTime(0,-5*3600,wall);
        require(generation && clock.generation()!=generation && clock.localTime(-74,-5*3600,wall).manual &&
                clock.now(wall)==sys_days{2027y/June/30}+hours{5},"A time-only edit retains the chosen local date");
        clock.setLocalTime(std::nullopt,0,wall);
        const auto solar=clock.localTime(-90,{},wall);
        require(clock.now(wall)==wall && !solar.manual && solar.approximate && solar.minuteOfDay==16*60 &&
                solar.date==2026y/December/31 && clock.generation()==generation+2,
                "Going live invalidates billboards and restores the wall clock and date");
    }
    {
        using namespace std::chrono;
        const auto epoch=world::skyAt({0,79.53938163,0},sys_days{year{2000}/1/1}+hours{12});
        require(epoch.equatorX[2]>.999999 && epoch.equatorY[0]>.999999 && epoch.pole[1]>.999999,
                "J2000 meridian must put RA 0 overhead, increasing RA to the east");
        // JPL Horizons, airless topocentric observation in Budapest, UTC.
        const auto sky=world::skyAt({47.4318,19.0686,0},sys_days{year{2026}/12/22}+hours{22});
        constexpr double deg=180/std::numbers::pi;
        require(std::abs(std::atan2(sky.moon[0],sky.moon[1])*deg+360-199.312589)<.2 &&
                std::abs(std::asin(sky.moon[2])*deg-68.564611)<.1 &&
                std::abs(sky.angularRadius*7200*deg-2031.600)<4 &&
                std::abs(sky.illuminated-.9782378)<.004 && sky.sun.up<0,
                "Lunar position, diameter and phase must track Horizons");
        const auto crescent=world::skyAt({-33.8688,151.2093,0},sys_days{year{2026}/6/18}+hours{10});
        require(std::abs(std::atan2(crescent.moon[0],crescent.moon[1])*deg+360-295.438085)<.15 &&
                std::abs(std::asin(crescent.moon[2])*deg-3.143224)<.1 &&
                std::abs(crescent.angularRadius*7200*deg-1951.507)<4 &&
                std::abs(crescent.illuminated-.1481442)<.004 && crescent.pole[2]<0,
                "Southern sky must match Horizons near the Sydney horizon including lunar parallax");
    }
    require(std::abs(planet.location().latitude_deg - 47.4318) < 1e-9,
            "The default workshop must be at the Budapest Danube shipyard");
    const auto weather = world::parseOpenMeteo(
        R"({"utc_offset_seconds":7200,"current_units":{"temperature_2m":"C","surface_pressure":"hPa","cloud_cover":"%"},
           "current":{"temperature_2m":18.5,"relative_humidity_2m":71,"surface_pressure":1012.4,
           "wind_speed_10m":5,"wind_direction_10m":90,"cloud_cover":62,"precipitation":1.2,
           "cloud_cover_low":10,"cloud_cover_mid":23,"cloud_cover_high":55,"dew_point_2m":12,
           "snowfall":0,"weather_code":61}})", 1234.0);
    {
        using namespace std::chrono;
        const auto day=sys_days{year{2026}/12/22};
        const auto rooms=[&](int utc,double sun=-.1,float cover=0) {
            return world::roomLighting(day+hours{utc},19,weather.utcOffsetSeconds,sun,cover);
        };
        require(rooms(4).hour==6 && rooms(4).darkness==1 && rooms(18).evening==1 &&
                rooms(18).darkness==1,"Room schedules use the observer's civil time");
        require(rooms(21).darkness==0 && rooms(0).darkness==0 && rooms(10,-.1,1).darkness==0 &&
                rooms(16,.25).darkness==0 && rooms(16,.25,1).darkness>0 &&
                world::roomLighting(day+hours{2},-90,{},-.2,0).hour==20,
                "Only dim mornings and evenings, with longitude fallback, allow window lights");
    }
    require(weather.lowCover==.10f && weather.midCover==.23f && weather.highCover==.55f && weather.dewPoint_C==12,
            "Cloud decks must be read independently");
    const auto clear = world::parseOpenMeteo(R"({"current":{"temperature_2m":10,"relative_humidity_2m":65,
        "surface_pressure":1010,"wind_speed_10m":1,"wind_direction_10m":0,"cloud_cover":0,"cloud_cover_low":99}})");
    require(clear.valid && clear.lowCover+clear.midCover+clear.highCover==0, "Clear sky must suppress all cloud layers");
    {
        using namespace std::chrono_literals;
        std::promise<std::string> moved;
        auto url=moved.get_future();
        world::WeatherService service;
        service.start(planet.location(),[&](const std::string& request,std::string& body) {
            if (request!=world::weatherUrl(planet.location())) moved.set_value(request);
            body=R"({"current":{"temperature_2m":10,"relative_humidity_2m":65,"surface_pressure":1010,
                "wind_speed_10m":1,"wind_direction_10m":0,"cloud_cover":0}})";
            return true;
        });
        const auto deadline=std::chrono::steady_clock::now()+2s;
        while (service.status()!="LIVE WEATHER" && std::chrono::steady_clock::now()<deadline)
            std::this_thread::sleep_for(1ms);
        auto next=planet.location();
        next.height_m=3000;
        service.follow(next);
        next.latitude_deg+=.04;
        next.height_m=0;
        service.follow(next);
        require(url.wait_for(2s)==std::future_status::ready && url.get()==world::weatherUrl(next),
                "Weather must follow horizontal travel, not climbing");
        require(service.sample().valid,"Keep the last reading through a travel refresh");
    }
    auto west=planet.location();
    west.longitude_deg-=.01;
    auto home=world::nearestWorkshop(west);
    require(home.index==0 && home.distance_m>740 && home.distance_m<770
            && std::abs(home.radians-std::numbers::pi/2)<.001, "Hangar should be east of the camera");
    require(weather.valid && std::abs(weather.temperature_C - 18.5f) < 1e-4f,
            "Weather JSON temperature must be parsed");
    require(!world::parseOpenMeteo(R"({"error":true})").valid &&
            !world::parseOpenMeteo(R"({"current":{"temperature_2m":null}})").valid,
            "Missing weather must not be presented as a live reading");
    require(std::abs(weather.relativeHumidity - .71f) < 1e-4f
                && std::abs(weather.pressure_kPa - 101.24f) < 1e-3f,
            "Weather humidity and pressure must use simulation units");
    require(weather.windEast_m_s < -4.99f && std::abs(weather.windNorth_m_s) < 1e-4f,
            "Meteorological wind direction must become an ENU wind-to vector");
    require(std::abs(weather.cloudCover - .62f) < 1e-4f && weather.precipitation_mm_h > 1.19f,
            "Cloud and precipitation fields must be retained");
    require(std::abs(world::terrariumElevation(128, 0, 0) + 0.0f) < 1e-4f,
            "Terrarium RGB elevation decoding must preserve the zero datum");
    {
        const auto empty=world::terrariumElevation(0,0,0);
        const auto transparent=world::terrariumElevation(128,4,0,0);
        require(!std::isfinite(empty) && !std::isfinite(transparent) &&
                !std::isfinite(world::terrariumElevation(255,255,255)),
                "Empty, transparent and impossible elevation pixels are not ground");
        world::TerrainTile partial{{},2,{empty,transparent,1200,1600}};
        require(std::abs(partial.sample(.25,.5)-1300)<.01 && !std::isfinite(partial.sample(.5,0)),
                "Renormalize valid DEM weights and leave empty footprints for the parent");
        partial.elevation_m={-430,-430,-430,-430};
        require(partial.sample(.5,.5)==-430,"Below-sea-level dry terrain must survive");
        partial.elevation_m={-5800,-5800,-5800,-5800};
        require(partial.sample(.5,.5)==0,"Do not draw the abyss while waiting for ocean coverage");
        require(partial.seabed(.5,.5)==-5800,"Seafloor must remain available to bathymetry");
        world::DepthTile depth;
        depth.key={10,512,512};
        depth.bed=partial;
        require(depth.readLakes(R"({"features":[{"attributes":{"Depth_avg":3.3},"geometry":{"rings":[[[0,0],[2000,0],[2000,-2000],[0,-2000],[0,0]]]}}]})")
                && std::abs(depth.sample(.01f,.01f,false)-3.3f)<.1f &&
                depth.sample(.2f,.2f,false)==0 && depth.sample(.01f,.01f,true)==5800,
                "Clip lake depths to the right water body; never apply negative land heights as inland depth");
        require(depth.readLakes(R"({"features":[{"attributes":{"Depth_avg":3.3,"Elevation":100},"geometry":{"rings":[[[0,0],[2000,0],[2000,-2000],[0,-2000],[0,0]],[[500,-500],[1500,-500],[1500,-1500],[500,-1500],[500,-500]]]}}]})") &&
                depth.level(.01f,.01f)==100 && !std::isfinite(depth.level(.025f,.025f)) &&
                std::abs(depth.sample(.01f,.01f,false)-3.3f)<.1f,"Lake surfaces and depths respect islands");
        require(!depth.readLakes(R"({"features":[{"attributes":{"Depth_avg":7},"geometry":{"rings":[[[0,0]})"),
                "Reject truncated lake polygons");
    }
    {
        using Tile=world::MapTile;
        auto map=std::make_shared<Tile>();
        map->key={13,4529,2866};
        for(int y=0;y<512;++y) {
            std::fill_n(map->cover.begin()+y*512+200,48,Tile::channel);
            std::fill_n(map->cover.begin()+y*512+30,3,Tile::channel);
        }
        map->finishWater(false);
        require(!map->wideChannel(31,80,6.5f) && map->wideChannel(215,80,6.5f),
                "A narrow tributary and a broad river need different surface treatment");
        auto lake=std::make_shared<world::DepthTile>();
        lake->key=world::DepthTile::parent(map->key);
        lake->lakes.assign(512*512,100);
        world::DepthWindow surveys{};
        surveys[world::DepthTile::slot(lake->key)]=lake;
        world::MapWindow maps{};
        maps[Tile::slot(map->key)]=map;
        require(world::sounding(surveys,maps,map->key,215.f/512,80.f/512,6.5f).source==world::Sounding::estimated,
                "A coarse lake texel may not replace a classified river's sounding");
    }
    const auto localTiles = world::TileStreamPlanner{}.visibleTiles(planet.location(), 0);
    require(localTiles.size() == 9 && localTiles.front() == world::tileFor(planet.location(), 15),
            "Local terrain must preload only the centred 3x3 bubble");
    const auto globalTiles = world::TileStreamPlanner{}.visibleTiles(planet.location(), 10'000'000);
    require(globalTiles.size() == 1 && globalTiles.front().zoom == 3,
            "Planet view must retain only one coarse tile instead of downloading the whole globe");
    const auto budapestTile = world::tileFor(planet.location(), 15);
    {
        using namespace foliage;
        using namespace std::chrono;
        const auto mild=climateAt({47.5,19,0}),north=climateAt({65,20,0});
        const auto med=climateAt({38,15,0}),savanna=climateAt({-2,37,0});
        const auto equator=climateAt({0,22,0}),south=climateAt({-47,169,0});
        const auto census=[](Climate c,float elevation) {
            std::array<int,foliage::count> n{};
            for(unsigned i=0;i<2000;++i) ++n[foliage::choose(c,elevation,i)];
            return n;
        };
        auto woods=census(mild,100),peak=census(mild,1700),ice=census(north,50);
        auto beach=census(med,0),plain=census(savanna,300),jungle=census(equator,10);
        require(woods[oak]+woods[maple]+woods[birch]>1400 && peak[fir]+peak[spruce]>1100 &&
                ice[spruce]+ice[larch]+ice[fir]>1300,"Cold and alpine sites should favour conifers");
        require(beach[olive]>300 && beach[stonePine]>300 && beach[cypress]>100 &&
                plain[acacia]>500 && plain[baobab]>100 && jungle[palm]>300 && jungle[banana]>100,
                "Distinct lowland communities should mix characteristic plants");
        const double jan=duration<double>(sys_days{2024y/January/1}.time_since_epoch()).count();
        const auto winter=palette(mild,jan),summer=palette(mild,jan+184*86400.);
        const auto autumn=palette(mild,jan+295*86400.);
        require(census(climateAt({30,109,0}),550)[dawnRedwood]>100 &&
                census(climateAt({40,-123.8,0}),200)[coastRedwood]>900 &&
                woods[coastRedwood]+woods[dawnRedwood]==0 && woods[hazel]+woods[hawthorn]>120,
                "Distinct redwood habitats and a mixed temperate understory");
        require(winter[dawnRedwood].w==0 && summer[dawnRedwood].w==1 && winter[coastRedwood].w==1 &&
                winter[larch].w==0 && winter[fir].w==1 && palette(south,jan)[maple].w>.98f &&
                autumn[maple].w>0 && autumn[maple].w<1 && autumn[stride+maple].w<autumn[maple].w &&
                autumn[woodland].w>.9f && summer[woodland].w==0,
                "Crown density, alpine senescence and autumn shedding follow the local season");
        for(int day=250;day<364;++day) {
            const float a=palette(mild,jan+day*86400.)[oak].w,b=palette(mild,jan+(day+1)*86400.)[oak].w;
            require(a>=b && a-b<.02f,"Autumn leaf loss must be gradual and monotone");
        }
        const auto diff=[](Vector4 a,Vector4 b){return std::abs(a.x-b.x)+std::abs(a.y-b.y)+std::abs(a.z-b.z);};
        require(autumn[maple].x>2*autumn[maple].y && summer[maple].y>winter[maple].y &&
                diff(winter[meadow],summer[meadow])>.15f && diff(summer[meadow],summer[stride+meadow])>.08f,
                "Broadleaf and grass colours should respond to season and absolute altitude");
        require(diff(winter[fir],summer[fir])<diff(winter[oak],summer[oak]) &&
                diff(palette(equator,jan)[palm],palette(equator,jan+184*86400.)[palm])<.02f &&
                diff(palette(south,jan)[oak],summer[oak])<.04f,"Respect evergreens, tropical damping and hemisphere");
        for(int day=0;day<=366;++day) {
            const auto a=palette(mild,jan+day*86400.-1),b=palette(mild,jan+day*86400.+1);
            for(size_t i=0;i<a.size();++i)
                require(diff(a[i],b[i])<.0001f,"Seasonal colours must be continuous even at leap day and New Year");
        }
    }
    const auto window = world::TileStreamPlanner{}.streamTiles(planet.location(), 0);
    {
        const auto corner=world::tileCoordinate(budapestTile,.001,.001);
        const auto keys=world::TileStreamPlanner{}.streamTiles(corner,0);
        const world::LocalFrame frame(corner);
        for(int i=0;i<64;++i) {
            const float a=2*PI*i/64;
            const auto p=world::FloatingOrigin::fromEcef(frame.toEcef(world::LocalPosition{1000*std::cos(a),1000*std::sin(a),0}));
            require(std::ranges::find(keys,world::tileFor(p,15))!=keys.end(),
                    "The high-detail ring must cover a kilometre even near a Budapest tile corner");
        }
        require(keys.size()<=world::StreamPolicy{}.maxVisibleTiles,"Bound the extra elevation requests");
        const world::Geodetic arctic{85.,179.9999,0};
        const world::LocalFrame polar(arctic);
        const world::TileStreamPlanner planner;
        const auto cold=planner.streamTiles(arctic,0);
        for(int i=0;i<64;++i) {
            const float a=2*PI*i/64;
            const auto p=world::FloatingOrigin::fromEcef(polar.toEcef(world::LocalPosition{500*std::cos(a),500*std::sin(a),0}));
            require(std::ranges::find(cold,world::tileFor(p,15))!=cold.end(),
                    "At high latitudes cover the 500 m core across the date line");
        }
    }
    {
        // A nearly diagonal route beside a locked low riverbank used to
        // project the entire gradient onto the one remaining free vertex.
        constexpr int n=9;
        std::vector<Vector2> atlas;
        std::vector<float> axis,heights;
        auto tile=std::make_shared<world::MapTile>();
        tile->key={13,budapestTile.x/4,budapestTile.y/4};
        world::mvt::Routes network(tile->key);
        int budget=10000;
        network.add(*tile,{{246,246},{266,265.75f}},8,false,false,budget);
        network.finish(*tile);
        world::MapWindow maps{};
        maps[world::MapTile::slot(tile->key)]=tile;
        for(int y=0;y<n;++y) {
            axis.push_back(float(y*10));
            for(int x=0;x<n;++x) {
                constexpr int mask=world::StreamPolicy::horizonSpan*4-1;
                atlas.push_back({float(tile->key.x&mask)+.5f+(x-4)/256.f,
                                 float(tile->key.y&mask)+.5f-(y-4)/256.f});
                heights.push_back(y<4 ? -90.f : 20.f);
            }
        }
        terrain::RoadGrade grade;
        grade.build(maps,budapestTile,atlas,axis,[](int i){return i/n<4;});
        const auto original=heights;
        const auto solve=[&] {
            const auto base=heights;
            const auto original=[&](float x,float y) {
                const int a=std::min(int(x),n-2),b=std::min(int(y),n-2);
                const int i=b*n+a;
                return std::lerp(std::lerp(base[i],base[i+1],x-a),
                                 std::lerp(base[i+n],base[i+n+1],x-a),y-b);
            };
            for(int i=0;i<n*n;++i) heights[i]=grade.sample(i%n,i/n,base[i],original);
        };
        solve();
        require(!grade.active(),"Mapped roads must not run a terrain correction beside a fixed bank");
        require(heights==original,"A fixed bank must not create pits in a flat dry road");
        // A 60% climb used to trigger the unbounded network-wide fallback,
        // raising the bottom and cutting a trench into the top of the hill.
        auto incline=std::make_shared<world::MapTile>();
        incline->key=tile->key;
        world::mvt::Routes road(incline->key);
        road.add(*incline,{{246,256},{266,256}},8,false,false,budget);
        road.finish(*incline);
        maps[world::MapTile::slot(tile->key)]=incline;
        grade.build(maps,budapestTile,atlas,axis,[](int){return false;});
        for(int y=0;y<n;++y) for(int x=0;x<n;++x) heights[y*n+x]=6.f*x;
        const auto hill=heights;
        solve();
        require(heights==hill,"Crossfall correction cannot flatten a steep climb or change its surroundings");
        for(int y=0;y<n;++y) for(int x=0;x<n;++x) heights[y*n+x]+=3.f*(y-4);
        const auto ungraded=heights;
        solve();
        require(heights==ungraded,"The terrain must retain both gradients under a road");
        // Sub-cell centreline; neither original edge has the same
        // height offset from the pivot. Rotate, never average or clip
        // the two displacements separately, even in a very steep cut.
        for(bool rail:{false,true}) {
            auto skew=std::make_shared<world::MapTile>();
            skew->key=tile->key;
            world::mvt::Routes network(skew->key);
            const float width=rail ? 4.f : 11.f;
            network.add(*skew,{{246,248.25f},{266,263.25f}},int(width),rail,false,budget);
            network.finish(*skew);
            maps[world::MapTile::slot(tile->key)]=skew;
            grade.build(maps,budapestTile,atlas,axis,[](int){return false;});
            const Vector2 tangent{.8f,-.6f},normal{.6f,.8f};
            for(float tilt:{-1.6f,.06f,1.3f}) {
                const auto dem=[&](float x,float y) {
                    const Vector2 d{10*(x-4),10*(y-4.125f)};
                    const float t=Vector2DotProduct(tangent,d),s=Vector2DotProduct(normal,d);
                    return 20+.18f*t+.008f*t*t+tilt*s+.12f*s*s;
                };
                for(int t=-15;t<=15;++t) {
                    const auto h=[&](float s) {
                        const float x=4+.1f*(t*tangent.x+s*normal.x);
                        const float y=4.125f+.1f*(t*tangent.y+s*normal.y);
                        return grade.sample(x,y,dem(x,y),dem);
                    };
                    const float centre=20+.18f*t+.008f*t*t;
                    constexpr float limit=terrain::RoadGrade::maxBank;
                    static_assert(limit<=.10f);
                    const float expected=std::clamp(tilt,-limit,limit);
                    const float projected=width*.5f/std::hypot(1.f,expected);
                    const float lo=h(-projected),hi=h(projected);
                    if(!rail) {
                        require(std::abs((hi-lo)/(2*projected)-tilt)<.0001f &&
                                std::abs(.5f*(lo+hi)-centre-.12f*projected*projected)<.0001f,
                                "Roads must leave terrain curvature and cross slope intact");
                        continue;
                    }
                    require(std::abs(h(0)-centre)<.0001f && std::abs(.5f*(lo+hi)-centre)<.0001f,
                            "Preserve the interpolated pivot, not the midpoint of the old edge heights");
                    require(std::abs(std::hypot(hi-lo,2*projected)-width)<.0001f &&
                            std::abs((hi-lo)/(2*projected)-expected)<.0001f,
                            "Rotate the full rail width with one bounded, signed bank");
                }
            }
        }
        // Two separate shelves on a hillside must meet without a vertical
        // step at the nearest-segment boundary between the two shoulders.
        auto pair=std::make_shared<world::MapTile>();
        pair->key=tile->key;
        world::mvt::Routes adjacent(pair->key);
        for(float y:{254.f,258.f}) adjacent.add(*pair,{{246,y},{266,y}},8,false,false,budget);
        adjacent.finish(*pair);
        maps[world::MapTile::slot(tile->key)]=pair;
        grade.build(maps,budapestTile,atlas,axis,[](int){return false;});
        const auto plane=[](float,float y){return 6*y;};
        const auto h=[&](float y){return grade.sample(4,y,plane(4,y),plane);};
        require(h(3)==18 && h(5)==30 && std::abs(h(4.0001f)-h(3.9999f))<.01f,
                "Overlapping shoulders should blend without moving either pivot");

        // A provider margin extends through longitude 180. Clamping the
        // second endpoint to its owner tile would turn this diagonal and
        // incorrectly move the surveyed centre even before the seam.
        auto seam=std::make_shared<world::MapTile>();
        seam->key={13,8191,4096};
        world::mvt::Routes buffered(seam->key);
        buffered.add(*seam,{{508,252},{516,260}},9,false,false,budget);
        buffered.finish(*seam);
        maps={};
        maps[world::MapTile::slot(seam->key)]=seam;
        const world::LocalFrame frame(world::tileCoordinate(seam->key,511./512,255./512));
        constexpr int mask=world::StreamPolicy::horizonSpan*4-1;
        for(int y=0;y<n;++y) for(int x=0;x<n;++x)
            atlas[y*n+x]={(seam->key.x&mask)+(511+x-4)/512.f,(seam->key.y&mask)+(255-y+4)/512.f};
        grade.build(maps,world::tileFor(frame.origin(),15),atlas,axis,[](int){return false;},{},1,&frame,{-40,-40});
        require(!grade.active() && h(4)==24 && h(4.1f)==plane(4,4.1f),
                "A buffered road must not edit the terrain across the date line");
    }
    {
        const world::Geodetic here{.0001,179.9999,0}, ahead{-.0001,-179.9999,0};
        const world::TileStreamPlanner planner;
        const auto stationary=planner.streamTiles(here,0);
        const auto predicted=planner.streamTiles(here,0,ahead);
        require(predicted.size()==stationary.size()+5 && predicted.front()==stationary.front() &&
                predicted[1]==stationary[1] && predicted.size()<=planner.settings().maxVisibleTiles,
                "Lookahead must preserve the observer and parent at a diagonal date-line crossing");
        for(auto key:planner.visibleTiles(ahead,0))
            require(std::ranges::find(predicted,key)!=predicted.end(),"Preload the next detail window");
    }
    {
        const auto fine=window.front(),coarse=window[1];
        std::atomic<int> downloads{};
        world::TileStreamService tiles([&](world::TileKey k,std::string& data) {
            ++downloads;
            data=std::to_string(k.zoom);
            return true;
        },2,1);
        const std::vector<world::TileKey> full{fine,coarse};
        tiles.request(full);
        const auto deadline=std::chrono::steady_clock::now()+std::chrono::seconds(2);
        while(tiles.size()<2 && std::chrono::steady_clock::now()<deadline)
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        const auto ready=tiles.collect(full);
        require(ready.size()==2 && ready[0].second=="15" && ready[1].second=="13" &&
                tiles.collect(full).empty(),"Collect both source resolutions exactly once in priority order");
        tiles.retain({coarse},full);
        require(tiles.deliveredCount()==1,"A demoted tile is no longer active");
        tiles.retain(full);
        tiles.request(full);
        require(tiles.takeReady(fine)=="15" && !tiles.takeReady(coarse) && downloads==2,
                "Promotion redelivers only changed chunks without another download");
        tiles.retain({});
        require(!tiles.size(),"Release even warm DEMs after leaving the neighbourhood");
    }
    {
        const world::TileStreamPlanner planner;
        const world::Geodetic here{0,179.9999,0},ahead{0,-179.8,0};
        require(planner.fastFlight(here,100000,false) && !planner.fastFlight(here,0,true) &&
                !planner.fastFlight(here,50,false),"Only sustained fast horizontal travel needs the cruise grid");
        const auto plan=planner.transitTiles(here,ahead);
        require(plan.elevation[0]==world::tileFor(here,15) && plan.elevation[1]==world::tileFor(here,11) &&
                plan.ground[0]==world::tileFor(here,11) && plan.ground[1]==world::tileFor(here,13) &&
                std::ranges::find(plan.ground,world::tileFor(here,14))!=plan.ground.end(),
                "Keep the UV origin, broad relief, local ground and fine footprints in transit");
        require(world::tileSteps(world::tileFor(here,15),world::tileFor({0,-179.9999,0},15))==1 &&
                world::tileSteps(plan.elevation[2],plan.elevation[1])==1 &&
                plan.elevation[3]==world::tileFor(ahead,11),"Lead the flight across the date line, not around the globe");
        for(auto site:{here,ahead,world::Geodetic{85,34,0},world::Geodetic{-85,151,0}}) {
            const auto travel=planner.transitTiles(site,ahead);
            std::array<std::array<bool,64>,4> slots{};
            for(auto key:travel.ground) {
                const int slot=key.zoom==11 ? world::horizonSlot(key) : world::MapTile::slot(key);
                require(!slots[key.zoom-11][slot],"No aliases in the moving map and coverage atlases");
                slots[key.zoom-11][slot]=true;
            }
        }
    }
    {
        // Simulate an interrupted request, including an API that returns
        // old bytes even after it has seen cancellation.
        using namespace std::chrono;
        const auto a=window.front(),b=world::tileFor({-33.86,151.21,0},15);
        std::atomic<int> starts=0;
        std::atomic<bool> cancelled=false;
        const auto deadline=steady_clock::now()+seconds(4);
        const auto wait=[&](auto condition) {
            while(!condition() && steady_clock::now()<deadline) std::this_thread::sleep_for(milliseconds(1));
        };
        world::TileStreamService workers([&](world::TileKey k,std::string& data,std::stop_token stop) {
            if(++starts==1) {
                wait([&]{return stop.stop_requested();});
                cancelled=stop.stop_requested();
                data="obsolete";
            } else data=k==b ? "destination" : "return";
            return true;
        },4,1);
        workers.retarget({a,window[1]});
        wait([&]{return starts>0;});
        workers.retarget({b});
        wait([&]{return workers.size()!=0;});
        require(cancelled && starts==2 && !workers.get(a) && workers.takeReady(b)=="destination",
                "Drop obsolete active and queued transfers before loading the new hemisphere");
        workers.retarget({a});
        wait([&]{return workers.size()!=0;});
        require(starts==3 && !workers.get(b) && workers.takeReady(a)=="return",
                "Revisit without stale bytes, delivery flags or retry delay");
    }
    {
        // A -> B -> A while the first A is still inside a blocking read.
        // Deliver the original bytes before the replacement finishes.
        using namespace std::chrono;
        const auto key=window.front();
        std::atomic<int> starts=0;
        std::atomic<bool> releaseOld=false,releaseNew=false;
        const auto deadline=steady_clock::now()+seconds(5);
        const auto wait=[&](auto condition) {
            while(!condition() && steady_clock::now()<deadline) std::this_thread::sleep_for(milliseconds(1));
        };
        world::TileStreamService workers([&](world::TileKey k,std::string& data,std::stop_token) {
            if(k!=key) { data="marker"; return true; }
            const bool old=++starts==1;
            wait([&]{return old ? releaseOld.load() : releaseNew.load();});
            data=old ? "obsolete" : "latest";
            return true;
        },4,2);
        workers.retarget({key});
        wait([&]{return starts>0;});
        workers.retarget({});
        workers.retarget({key});
        wait([&]{return starts==2;});
        releaseOld=true;
        workers.request({window[1]});
        wait([&]{return workers.get(window[1]).has_value();});
        const bool stale=workers.get(key).has_value();
        releaseNew=true;
        wait([&]{return workers.get(key).has_value();});
        require(starts==2 && !stale && workers.takeReady(key)=="latest",
                "Only the current request may publish a tile after a rapid return trip");
    }
    {
        using Water=terrain::WaterSurface;
        Water surface;
        constexpr int n=101;
        std::vector<float> axis(n);
        std::vector<Water::Sample> data(n*n);
        for(int x=0;x<n;++x) {
            axis[x]=10.f*x;
            for(int y=1;y<=7;++y)
                data[y*n+x]={Water::river,3,100-.05f*x+.4f*(y-4)+(x==60 ? 90.f : 0.f)};
            data[10*n+x]={Water::lake,3,x%3 ? 80.f : 95.f};
            data[20*n+x]={Water::lake,3,44.f};
            data[30*n+x]={Water::sea,3,7.f};
        }
        surface.solve(data,axis,-3,0,0,0,false);
        for(int x=0;x<n;++x) {
            require(surface.height(10*n+x)==80 && surface.height(20*n+x)==44 &&
                    surface.height(30*n+x)==-3,"Separate lakes and ocean need independent flat datums");
            const float h=surface.height(n+x);
            require(std::abs(h-surface.height(7*n+x))<.001f,"No cross-channel tilt from the bank DEM");
            if(x) require(h<=surface.height(n+x-1)+.0001f && surface.height(n+x-1)-h<=.151f,
                          "River reaches must descend continuously despite terrain spikes");
        }
        require(surface.height(n)>surface.height(2*n-1)+3,"Long rivers should retain the valley gradient");
        for(int x=0;x<n;++x) data[10*n+x].z+=10;
        surface.solve(data,axis,-3,0,0,0,true);
        for(int i=0;i<20;++i) surface.advance(.05f);
        require(std::abs(surface.height(10*n)-85)<.001f && surface.height(10*n)==surface.height(11*n-1),
                "Changing lake measurements should lift the entire surface at the same rate");
        // A U bend has two arms at the same eastings but different levels.
        // A plane fit across the valley would connect them through dry land.
        std::ranges::fill(data,Water::Sample{});
        for(int k=0;k<=80;++k) {
            data[10*n+10+k]={Water::river,3,20-.04f*k};
            data[(10+k)*n+90]={Water::river,3,20-.04f*(80+k)};
            data[90*n+90-k]={Water::river,3,20-.04f*(160+k)};
        }
        data[90*n+9]={Water::lake,3,10};
        surface.solve(data,axis,0,0,0,0,false);
        require(surface.height(10*n+10)>19 && std::abs(surface.height(90*n+10)-10.f)<.001f &&
                surface.height(10*n+90)>surface.height(90*n+90)+2 &&
                !surface.wet(50*n+50),"River stations must follow bends and meet the receiving lake at its elevation");

        // The middle tile arrives last, joining two reaches whose old DEMs
        // disagreed. New stations must not make steps at either tile edge.
        std::ranges::fill(data,Water::Sample{});
        for(int x=0;x<n;++x) if(x<40 || x>60)
            data[50*n+x]={Water::river,7,x<40 ? 80.f : 125.f};
        surface.solve(data,axis,0,0,0,0,false);
        for(int x=0;x<n;++x) data[50*n+x]={Water::river,7,90.f};
        surface.solve(data,axis,0,0,0,0,true);
        for(int frame=0;frame<=41;++frame) {
            for(int x=1;x<n;++x)
                require(std::abs(surface.height(50*n+x)-surface.height(50*n))<.001f,
                        "A streaming river join must stay level throughout the blend");
            surface.advance(.05f);
        }
        require(std::abs(surface.height(50*n)-90)<.001f,"Merged water reaches the new survey");

        // Inconsistent feature classifications and bank DEMs must not
        // turn a single channel into a staircase of fixed lake heights.
        for(int x:{20,55,80}) data[50*n+x]={Water::lake,7,x==55 ? 180.f : 90.f};
        data[50*n+45].berth=true;
        surface.solve(data,axis,0,90,0,0,false);
        for(int x=0;x<n;++x)
            require(data[50*n+x].kind==Water::lake || std::abs(surface.height(50*n+x)-90)<.001f,
                    "A noisy lake contact cannot lift a level river off its berth");

        std::ranges::fill(data,Water::Sample{});
        for(int x=0;x<n;++x) {
            data[10*n+x]={Water::lake,7,32,false,true};
            data[11*n+x]={Water::lake,7,75};
            data[50*n+x]={Water::river,7,12+.04f*x};
        }
        data[50*n].kind=data[51*n-1].kind=Water::sea;
        surface.solve(data,axis,12,0,0,0,false);
        for(int x=0;x<n;++x)
            require(surface.height(10*n+x)==32 && surface.height(11*n+x)==75,
                    "Water support corners on opposite sides of a dry quad must stay independent");
        require(surface.height(50*n)==12 && surface.height(51*n-1)==12 &&
                surface.height(51*n-2)==12 && surface.height(50*n+50)>13.5f,
                "Tidal mouths join the ocean without flattening the inland channel");
        std::ranges::fill(data,Water::Sample{});
        for(int x=0;x<n;++x) data[50*n+x]={x<=10 || x>=90 ? Water::lake : Water::river,7,-6.f-.01f*x};
        data[50*n+50].berth=true;
        data[50*n].level_m=145;
        data[50*n+100].level_m=102;
        surface.solve(data,axis,-100,4,0,0,false);
        require(surface.height(50*n)==45 && surface.height(50*n+100)==2 &&
                std::abs(surface.height(50*n+15)+6.15f)<.01f && surface.height(50*n+89)==2,
                "Reject a grossly mismatched lake and keep the upstream channel independent of the dock");
        for(int x=0;x<n;++x) data[49*n+x]={Water::dry,3,2};
        surface.solve(data,axis,-100,4,0,0,false);
        require(surface.height(50*n)<0 && surface.height(50*n+100)==2,
                "Reject lake elevations high above independent bank measurements");
        // Changing the downstream level and the optical depth must not move any
        // sounding, including at a mouth being eased to the sea.
        std::ranges::fill(data,Water::Sample{});
        std::vector<float> tint(n*n,1);
        for(int x=0;x<n;++x) {
            data[50*n+x]={x<=10 ? Water::sea : Water::river,7,4};
            data[70*n+x]={x<=10 ? Water::lake : Water::stream,7,x<=10 ? 2.f : 3.f};
            if(x<=10) tint[50*n+x]=12;
        }
        surface.solve(data,axis,-1,0,0,0,false,&tint);
        require(surface.height(50*n+10)==-1 && surface.height(50*n+11)==-1 &&
                surface.height(50*n+71)==4 && surface.height(50*n+12)<-.99f &&
                tint[50*n+11]>11 && tint[50*n+41]>5 && tint[50*n+41]<8 && tint[50*n+80]==1 &&
                surface.height(70*n+11)==2 && !surface.wet(70*n+28),
                "Mouth elevation and colour ease over wet distance; narrow streams recover their native grade");
        require(surface.mouthCut(50*n+11)==5 && surface.mouthCut(50*n+71)==0 &&
                surface.mouthCut(50*n+10)==0 && surface.mouthCut(70*n+11)==1 &&
                surface.mouthCut(70*n+28)==0 && surface.mouthCut(49*n+11)>surface.mouthCut(48*n+11) &&
                surface.mouthCut(48*n+11)>0 && surface.mouthCut(47*n+11)==0,
                "Lower the approach and feather both banks without changing the basin or upstream grade");
        for(int x=12;x<n;++x) {
            require(std::abs(4-surface.mouthCut(50*n+x)-surface.height(50*n+x))<.001f,
                    "The channel reference must follow the same smooth confluence as the water");
            const float rise=surface.height(50*n+x)-surface.height(50*n+x-1);
            require(rise>=0 && rise<.13f,"No abrupt steps on a five metre river-to-sea transition");
        }
        surface.solve(data,axis,1,0,0,0,false);
        require(surface.height(50*n)==1 && surface.height(50*n+11)==1 &&
                surface.soundingDatum(50*n+11)==4 &&
                surface.height(70*n)==2 && surface.height(50*n+90)==4,
                "Changing the downstream boundary leaves inland bed and freshwater lake unchanged");
        data[70*n].level_m=2; // at this datum, lake level 3 rather than 2
        surface.solve(data,axis,1,0,0,0,false);
        require(surface.height(70*n+11)==3 && surface.mouthCut(70*n+11)==1 &&
                surface.bedGrade(70*n+11,3.f)==2 && surface.bedGrade(70*n+28,3.f)==3,
                "A new lake reading does not pull the tributary bed or shoulders up with the water");
        // Two different receiving surfaces are closer than the normal
        // easing length. The fronts must not meet in a new midpoint step.
        std::ranges::fill(data,Water::Sample{});
        for(int x=0;x<n;++x) {
            data[20*n+x]={x<=30 || x>=70 ? Water::lake : Water::river,7,x<=30 ? 6.f : x>=70 ? 2.f : 4.f};
            data[30*n+x]={x<=10 ? Water::sea : Water::lake,7,3.f};
        }
        surface.solve(data,axis,0,0,0,0,false);
        require(surface.height(20*n+31)==6 && surface.height(20*n+69)==2 &&
                std::abs(surface.height(20*n+50)-4)<.001f &&
                surface.height(30*n+11)==0 && surface.height(30*n+71)==1.5f,
                "Overlapping mouths meet both basins and a large-water step eases over 1.2 km");
        for(int x=32;x<=69;++x) {
            const float fall=surface.height(20*n+x-1)-surface.height(20*n+x);
            require(fall>=0 && fall<.22f,"A short connection must not snap between competing levels");
        }
    }
    {
        terrain::Spline patch;
        auto ridge=[](int x,int y){return float(std::abs(x-50)+std::abs(y));};
        patch.retarget(0,0,ridge,true);
        const float h=patch.sample(50,0,0);
        require(std::abs(patch.sample(49.99f,0,0)+patch.sample(50.01f,0,0)-2*h)<.0002f &&
                std::abs(patch.sample(50,-.01f,0)+patch.sample(50,.01f,0)-2*h)<.0002f,
                "A sharp DEM ridge at 500 m must have continuous slope in both directions");
        patch.retarget(0,0,[&](int x,int y){return ridge(x,y)+10;},true);
        patch.advance(1.f);
        const float started=patch.sample(50,0,0);
        for(int y=-patch.half;y<=patch.half;y+=7) for(int x=-patch.half;x<=patch.half;++x)
            require(std::abs(patch.atKnot(x,y,13)-patch.sample(float(x),float(y),13))<.0001f,
                    "Fast knot evaluation must match the contact spline, including the edge blend");
        require(started>h && started<h+.05f,"A stalled frame must not finish the elevation blend");
        patch.retarget(24,0,[&](int x,int y){return ridge(x+24,y)+10;},true);
        require(patch.sample(26,0,0)==started,"A moving mesh must retain in-progress world heights");
        for(int i=0;i<19;++i) patch.advance(.05f);
        require(std::abs(patch.sample(26,0,0)-h-5)<.001f,"Shifting the patch must not reset blend time");
    }
    {
        // A diagonal road has three pinned corners and one high shoulder
        // in the same quad. The fourth tap must never bend the road half.
        terrain::Spline patch;
        const auto pinned=[](int x,int y){return x>=y;};
        const auto bed=[&](int x,int y){return .5f*x-.25f*y+(pinned(x,y) ? 0.f : 18.f);};
        patch.retarget(0,0,bed,false,16,pinned);
        const float shoulder=patch.sample(0,1,0);
        require(shoulder>10 && shoulder<bed(0,1) && shoulder==patch.atKnot(0,1,0),
                "Smooth only the unpinned side of the graded strip");
        patch.retarget(0,0,[&](int x,int y){return bed(x,y)+4;},true,16,pinned);
        for(int frame=0;frame<20;++frame) {
            patch.advance(.05f);
            const float datum=patch.atKnot(0,0,0);
            for(int i=0;i<=10;++i) for(int j=0;j<=i;++j) {
                const float x=i*.1f,y=j*.1f;
                require(std::abs(patch.sample(x,y,0)-datum-(.5f*x-.25f*y))<.00001f,
                        "A streaming grade stays planar right up to a diagonal edge");
            }
        }
        require(std::abs(patch.atKnot(0,0,0)-2)<.0001f,"Graded knots share the terrain clock");
        // A later tile changes only the far edge. Independently restarting
        // that row would steepen the road while the other row moved ahead.
        patch.retarget(0,0,[&](int x,int y){return bed(x,y)+4+(y==1 ? .1f : 0.f);},true,16,pinned);
        for(int frame=0;frame<40;++frame) {
            patch.advance(.05f);
            const float across=patch.atKnot(1,1,0)-patch.atKnot(1,0,0);
            require(across>=-.251f && across<=-.149f,"A late edge edit must not twist a moving road");
        }
        require(std::abs(patch.atKnot(1,1,0)-4.35f)<.0001f,"Reach the corrected edge height");
    }
    std::array<bool,std::tuple_size_v<world::MapWindow>> seen{};
    for (auto k:window) if (k.zoom==13) {
        require(!seen[world::MapTile::slot(k)], "No alias in the cover atlas");
        seen[world::MapTile::slot(k)]=true;
    }
    const world::Geodetic balaton{46.97,17.93,0};
    for (const auto location:{planet.location(),balaton,world::Geodetic{0,179.9999,0},world::Geodetic{0,-179.9999,0}}) {
        const auto keys=world::TileStreamPlanner{}.streamTiles(location,0);
        const auto center=world::tileFor(location,15);
        const int side=world::tileSide(15);
        require(keys.size()<=world::StreamPolicy{}.maxVisibleTiles && keys[1]==world::tileFor(location,13),
                "Keep the fine window bounded and prioritize the central parent");
        view_settings::Scenery low;
        low.quality=.2f;
        require(world::planMaps(keys,location,{},low.buildingBudget()).skyline==
                world::planMaps(keys,location,{},view_settings::Scenery{}.buildingBudget()).skyline,
                "Frame pressure cannot remove footprint requests");
        const auto plan=world::planMaps(keys,location,{},view_settings::Scenery::maxBuilding_m);
        require(plan.local.size()>=3 && plan.local[0]==keys[1] && plan.local[1]==world::tileFor(location,14) &&
                plan.local[2]==world::tileFor(location,11),
                "Schedule the central shoreline, nearby footprints and broad fallback first");
        auto occupiedStorage=std::make_unique<world::SkylineWindow>();
        auto& occupied=*occupiedStorage;
        const auto mark=[&](world::TileKey key) {
            auto& target=world::footprintSlot(occupied,key);
            require(!target,"No duplicate local tiles or aliased skyline slots across the date line");
            target=std::make_shared<world::MapTile>(world::MapTile{.key=key,.cover={}});
        };
        for(auto key:plan.local) if(key.zoom==13 || key.zoom==14) mark(key);
        require(!plan.skyline.empty() && world::planMaps(keys,location,{},0).skyline.empty(),
                "Only request the extra skyline ring when buildings are enabled");
        const auto overhead=world::planMaps(keys,location,{},0,true);
        for(const auto& stream:{&overhead.skyline,&plan.skyline})
            require(!stream->empty() && stream->front().zoom==13 && stream->back().zoom==14 &&
                    std::ranges::is_sorted(*stream,{},&world::TileKey::zoom),
                    "Cover missing buildings first, then refine the entire skyline and ground-roof bake");
        const auto normal=world::planMaps(keys,location,{},15000);
        const auto withRoofs=world::planMaps(keys,location,{},15000,true);
        require(withRoofs.skyline.size()>normal.skyline.size() &&
                std::equal(normal.skyline.begin(),normal.skyline.end(),withRoofs.skyline.begin()),
                "Roof bakes must not delay any visible building request");
        for(auto key:plan.skyline) mark(key);
        for(int dy=-44;dy<=44;++dy) for(int dx=-44;dx<=44;++dx) {
            if(dx*dx+dy*dy>44*44) continue;
            const world::TileKey key{14,((center.x+dx+side)%side)/2,(center.y+dy)/2};
            const auto& fine=world::footprintSlot(occupied,key);
            require(fine && fine->key==key,"Full-resolution building data must extend through the skyline");
        }
        std::array<bool,std::tuple_size_v<world::HorizonWindow>> masks{};
        for(auto key:keys) if(key.zoom==11) {
            require(!masks[world::horizonSlot(key)],"Horizon masks must not overwrite one another");
            masks[world::horizonSlot(key)]=true;
        }
        for(int dy=-48;dy<=48;++dy) for(int dx=-48;dx<=48;++dx) {
            if(dx*dx+dy*dy>48*48) continue;
            const world::TileKey k{11,((center.x+dx+side)%side)/16,(center.y+dy)/16};
            require(std::ranges::find(keys,k)!=keys.end(),"Cover the doubled horizon across the date line");
        }
        require(std::ranges::find(keys,world::TileKey{13,center.x/4,(center.y+20)/4})==keys.end(),
                "The opposite bank should not request z13 ground detail");
        for(int dy=-12;dy<=12;++dy) for(int dx=-12;dx<=12;++dx) {
            if(dx*dx+dy*dy>12*12) continue;
            const world::TileKey k{13,((center.x+dx+side)%side)/4,(center.y+dy)/4};
            require(std::ranges::find(keys,k)!=keys.end(),"Stream through the fade band across the date line");
        }
    }
    {
        // Tiny MVT fixture with a square in the middle half of each axis.
        auto field=[](char tag,std::string bytes) { return std::string{tag,char(bytes.size())}+bytes; };
        auto polygon=field(34,std::string{9,8,8,26,16,0,0,16,15,0,15});
        auto layer=[&](std::string name) {
            return field(26,field(10,name)+field(18,std::string{24,3}+polygon)+std::string{40,16,120,2});
        };
        auto payload=layer("building")+layer("water")+layer("park");
        std::string dense;
        const auto footprint=layer("building");
        for(int i=0;i<30001;++i) dense+=footprint;
        const auto city=world::decodeMap(window[1],dense,false,nullptr,true);
        require(city && city->buildings.size()==30001,"Keep every footprint in dense vector tiles");
        const auto skyline=world::decodeMap(window[1],payload,false,nullptr,true);
        require(skyline && skyline->buildings.size()==1 && skyline->cover.empty() &&
                skyline->surface.empty() && skyline->transport.empty(),
                "Skyline tiles keep footprints without ground or transport layers");
        const auto mask=world::decodeHorizon(world::tileFor(balaton,11),payload);
        require(mask && mask->cover[256*512+256]==255 && mask->cover.front()==0 &&
                mask->buildings.empty() && mask->transport.empty() && mask->surface.empty(),
                "Distant water must not load a second set of ground objects or detailed surface");
        const auto tile=world::decodeMap(window[1],payload);
        require(tile && tile->buildings.size()==1 && tile->buildings.front().u==.5f
                && tile->cover[256*512+256]==world::MapTile::water && tile->cover.front()==world::MapTile::land,
                "Vector tiles decode footprints and water with priority over park");
        auto polygonLayer=[&](std::string name,std::string kind) {
            const auto feature=field(18,std::string{0,0})+std::string{24,3}+polygon;
            return field(26,field(10,name)+field(18,feature)+field(26,"class")+
                         field(34,field(10,kind))+std::string{40,16,120,2});
        };
        auto waterLayer=[&](std::string kind) {return polygonLayer("water",kind);};
        {
            using Tile=world::MapTile;
            const auto city=polygonLayer("landuse","residential");
            const auto distant=[&](std::string bytes) {
                return world::decodeHorizon(world::tileFor(balaton,11),city+bytes);
            };
            const auto townMask=distant(""),parkMask=distant(polygonLayer("landcover","grass")),
                       woodMask=distant(polygonLayer("landcover","wood")),seaMask=distant(waterLayer("ocean"));
            const int center=256*512+256;
            require(townMask && parkMask && woodMask && seaMask &&
                    townMask->cover[center]==Tile::concrete && townMask->waterIn(0,0,511,511)==-1 &&
                    townMask->wetness(256,256)==0 && townMask->cover.front()==Tile::land &&
                    parkMask->cover[center]==Tile::grass && woodMask->cover[center]==Tile::trees &&
                    seaMask->cover[center]==255 && seaMask->wetness(256,256)==1,
                    "Horizon materials must retain land-use priority without becoming water");
            const auto urban=world::decodeMap(window[1],city);
            require(urban && urban->concreteAt(256,256) && !urban->concreteAt(100,256) &&
                    urban->wetness(256,256)==0 && urban->waterIn(0,0,511,511)==-1,
                    "Concrete is dry and limited to the mapped settlement");
            const auto park=world::decodeMap(window[1],city+polygonLayer("landcover","grass"));
            const auto forest=world::decodeMap(window[1],polygonLayer("landcover","wood")+city);
            const auto beach=world::decodeMap(window[1],polygonLayer("landcover","sand")+city);
            const auto river=world::decodeMap(window[1],city+waterLayer("river"));
            require(park && forest && beach && river &&
                    park->cover[256*512+256]==Tile::grass && forest->cover[256*512+256]==Tile::trees &&
                    !park->concreteAt(256,256) && !forest->concreteAt(256,256) &&
                    !beach->concreteAt(256,256) && !river->concreteAt(256,256) &&
                    river->wetness(256,256)==1 && river->surface==world::decodeMap(window[1],waterLayer("river"))->surface,
                    "Zoning must not overwrite natural land or change the shore distance field");
            Tile town;
            for(int i=0;i<36;++i) town.buildings.push_back({.47f+.012f*(i%6),.47f+.012f*(i/6),.01f,.01f,0,18});
            town.buildings.push_back({.2f,.2f,.12f,.1f,0,8});
            world::mvt::Ground ground;
            ground.estimate(town,1000);
            require(ground.paved(256*512+256) && !ground.paved(102*512+102) && !ground.paved(0),
                    "Dense blocks, but not a single large building, imply urban ground without zoning");
        }
        auto flow=world::decodeMap(window[1],waterLayer("river"));
        auto still=world::decodeMap(window[1],waterLayer("lake")+waterLayer("river"));
        auto sea=world::decodeHorizon(world::tileFor(balaton,11),waterLayer("ocean"));
        require(flow && !flow->flowing.empty() && flow->flowing[256*512+256] &&
                still && still->flowing.empty() && sea && !sea->ocean.empty() && sea->ocean[256*512+256],
                "Keep water classes across LODs and never split a lake with a river centreline");
        payload.pop_back();
        require(!world::decodeMap(window[1],payload),"Truncated vector tiles must not reach renderer");
        auto line=[&](std::string kind,std::string structure) {
            auto feature=field(18,std::string{0,0,1,1})+std::string{24,2}
                        +field(34,std::string{9,8,16,10,16,0});
            return field(26,field(10,"transportation")+field(18,feature)+field(26,"class")+field(26,"brunnel")
                       +field(34,field(10,kind))+field(34,field(10,structure))+std::string{40,16,120,2});
        };
        {
            // Exercise the real protobuf decoder rather than injecting route metadata.
            auto speedRoad=field(18,std::string{0,0,1,1,2,2})+std::string{24,2}
                           +field(34,std::string{9,8,16,10,16,0});
            auto way=field(26,field(10,"transportation")+field(18,speedRoad)
                     +field(26,"class")+field(26,"maxspeed")+field(26,"oneway")
                     +field(34,field(10,"minor"))+field(34,field(10,"35 mph"))
                     +field(34,field(10,"-1"))+std::string{40,16,120,2});
            auto site=field(18,std::string{0,0,1,1})+std::string{24,1}+field(34,std::string{9,16,16});
            auto place=field(26,field(10,"place")+field(18,site)+field(26,"class")+field(26,"name")
                       +field(34,field(10,"village"))+field(34,field(10,"Pilis"))+std::string{40,16,120,2});
            auto signedRoad=world::decodeMap(window[1],way+place);
            require(signedRoad && signedRoad->places.size()==1 && signedRoad->places[0].name=="Pilis" &&
                    !signedRoad->signs.empty() && std::ranges::all_of(signedRoad->signs,[](const auto& sign) {
                        return sign.kind==world::MapTile::TrafficSign::speed && sign.limit==-35 && sign.travel.x<0;
                    }),"Keep the signed limit, reverse one-way flow and settlement label");
            const auto trunk=world::decodeMap(window[1],line("trunk",""));
            const auto motorway=world::decodeMap(window[1],line("motorway",""));
            require(trunk && motorway && !trunk->signs.empty() && !motorway->signs.empty() &&
                    !trunk->signs[0].motorway && motorway->signs[0].motorway,
                    "Equal pavement widths do not imply motorway speed limits");
        }
        auto routes=world::decodeMap(window[1],line("primary","bridge")+line("rail","")
                             +line("minor","tunnel")+line("ferry",""));
        {
            auto air=[&](std::string kind,std::string ref,bool area=false) {
                auto geometry=area ? polygon : field(34,std::string{9,28,16,10,23,0});
                auto feature=field(18,std::string{0,0,1,1})+std::string{24,char(area?3:2)}+geometry;
                return field(26,field(10,"aeroway")+field(18,feature)+field(26,"class")+field(26,"ref")
                    +field(34,field(10,kind))+field(34,field(10,ref))+std::string{40,16});
            };
            const auto flight=air("runway","09L/27R")+air("taxiway","A2")+air("apron","P1",true);
            auto fieldTile=world::decodeMap(window[1],flight+layer("water"));
            require(fieldTile && fieldTile->runwaySegments==1 && fieldTile->taxiSegments==1 &&
                    !fieldTile->roads && fieldTile->crossings.empty(),"Aeroways never become roads or bridges");
            auto& data=fieldTile->transport;
            auto bin=data.at(64*128+64);
            auto strip=data.at(bin>>8);
            require((bin&255)==2 && data.at(strip+3)==world::aviation::inscription("27R") &&
                    data.at(strip+4)==world::aviation::inscription("09L") &&
                    data.at(data.at((bin>>8)+1)+3)==world::aviation::inscription("A2") &&
                    (data.at(data.at(16385)+256*32+16)&3)==1,
                    "Runway numbers must follow approach direction, with taxi references and apron mask");
            auto chart=world::chart::decode(flight);
            require(chart && chart->features.size()==3 && chart->features.back().name=="09L/27R",
                    "Airport geometry and references must appear on the navigation map");
            const world::aviation::Catalog catalog(
                R"(1,2,"LHBP",12162,148,"CON",1,0,"13L",47.4454,19.2575,495,132,100,"31R",47.423,19.2939,417,312,)");
            world::aviation::Paint paint;
            world::TileKey k{13,4534,2866};
            catalog.match(k,887.f/8,1709.f/8,3565.f/8,4160.f/8,world::mvt::Routes(k).metersPerPixel,paint);
            require(paint.surveyed && paint.lighted && paint.width==45 && paint.first==world::aviation::designation("13L") &&
                    paint.toEnd>3500 && paint.fromStart<0,"Clipped Budapest runway retains its distant threshold");
            // Model a curved, width-tagged taxiway and a missing runway
            // centreline over two adjacent Budapest airport tiles.
            const auto turn=field(18,std::string{0,0,1,1,2,2})+std::string{24,2}
                           +field(34,std::string{9,4,4,26,8,0,6,6,0,8});
            const auto taxi=field(26,field(10,"aeroway")+field(18,turn)+field(26,"class")+field(26,"ref")
                +field(26,"width")+field(34,field(10,"taxiway"))+field(34,field(10,"A1"))
                +field(34,field(10,"23 m"))+std::string{40,16});
            world::MapWindow detail{};
            world::AirportAtlas atlas;
            for(int y:{5732,5733}) {
                world::TileKey child{14,9068,y};
                auto fine=world::decodeMap(child,taxi+air("apron","A",true)+layer("building")
                                           +line("primary",""),true,&catalog);
                require(fine && fine->taxiSegments==3 && fine->runwaySegments==1 &&
                        fine->matchedRunways==1 && fine->roads==0 && fine->buildings.size()==1 &&
                        fine->cover.empty(),"Fine tiles keep airport paths and buildings without duplicating roads");
                const auto& records=fine->transport;
                const auto s=world::mvt::Routes::header;
                require((records.at(s+2)&255)==23 && records.at(s+3)==world::aviation::inscription("A1") &&
                        records.at(s+1)==records.at(s+7) && records.at(s+8)==records.at(s+14),
                        "Taxiway segments must follow each bend at the tagged width");
                const auto r=s+3*7;
                require(records.at(r+3)==world::aviation::designation("13L") &&
                        records.at(r+4)==world::aviation::designation("31R") &&
                        (y==5732 ? std::bit_cast<float>(records.at(r+5))<0 :
                                   std::bit_cast<float>(records.at(r+5))>100),
                        "Catalog runway retains its displaced threshold across the seam");
                detail[world::MapTile::slot(child)]=fine;
            }
            atlas.select(detail);
            for(int y:{5732,5733}) {
                const auto entry=atlas.directory[(y&31)*32+(9068&31)];
                require((entry&31)==25 && atlas.tiles.at(entry>>5)->key.y==y,
                        "Fine atlas replaces only available apron, taxi and runway layers");
            }
            atlas.select({});
            require(std::ranges::all_of(atlas.directory,[](auto x){return x==0;}),
                    "Eviction must restore the generalized airport layout");
        }
        require(routes && routes->roads==1 && routes->rails==1 && routes->nearRoute(256,256)
                && !routes->nearRoute(0,0),"Map routes must index roads and rail but exclude tunnels and ferries");
        const auto& data=routes->transport;
        auto bin=data.at(64*128+64);
        require((bin&255)==2 && data.at(data.at(bin>>8)+2)==(512|11)
                && data.at(data.at((bin>>8)+1)+2)==(256|4),"GPU route layout must retain bridge and rail attributes");
        for(auto [kind,width]:{std::pair{"service",7},{"minor",9},{"residential",9},
                               {"tertiary",10},{"primary",11},{"motorway",14},{"track",4}}) {
            const auto mapped=world::decodeMap(window[1],line(kind,""));
            require(mapped && mapped->roads==1 &&
                    (mapped->transport.at(world::mvt::Routes::header+2)&255u)==unsigned(width),
                    "Two-lane paved widths must reflect route priority without widening dirt tracks");
        }
        auto river=world::decodeMap(window[1],line("primary","bridge")+line("rail","")+layer("water"));
        require(river && river->crossings.size()==2 && river->crossings[0].tagged &&
                river->crossings[1].rail && !river->crossings[1].tagged,
                "Both tagged and inferred water crossings must survive reversed layer order");
        require(river->wetness(127.75f,256)<.5f && river->wetness(128.25f,256)>.5f &&
                std::abs(river->wetness(128,256)-.5f)<.001f,"Shore should interpolate at the vector boundary");
        {
            // A one-cell MVT waterway from (128,128) to (384,384).
            auto stream=world::decodeMap(window[1],field(26,field(10,"waterway")+
                field(18,std::string{24,2}+field(34,std::string{9,8,8,10,16,16}))+std::string{40,16,120,2}));
            require(stream && !stream->surface.empty(),"Decode narrow waterway");
            for(int i=0;i<=256;++i) {
                const float t=256.5f+i/256.f;
                for(float offset:{-.15f,0.f,.15f})
                    require(stream->wetness(t+offset,t-offset)>.5f,"Diagonal river must retain width between cells");
            }
            require(stream->wetness(256.6f,257.4f)<.5f && stream->wetness(257.4f,256.6f)<.5f,
                    "Connecting a river must not flood the dry corners");
            world::MapWindow maps{};
            maps[world::MapTile::slot(stream->key)]=stream;
            require(world::sounding({},maps,stream->key,257.1f/512,256.9f/512,6).meters>0,
                    "The channel has depth even on the dry side of a cell boundary");
            const auto v=world::waterCurrent(maps,{},world::tileCoordinate(stream->key,257.1/512,256.9/512),{},{});
            require(v.x>0 && std::abs(v.x+v.y)<.001f,"Directed MVT stream survives diagonal smoothing and south-to-north conversion");
        }
        {
            // Opposite diagonal, unequal packed bank distances, four tiles
            // meeting at the date line. Even the weakest wet samples must join.
            world::MapWindow maps{};
            for(int j=0;j<2;++j) for(int i=0;i<2;++i) {
                auto part=std::make_shared<world::MapTile>();
                part->key={13,i ? 0 : world::tileSide(13)-1,127+j};
                const int k=(j ? 0 : 511)*512+(i ? 0 : 511);
                part->surface.resize(part->cover.size());
                if(i!=j) part->cover[k]=world::MapTile::water;
                const int value=i!=j ? 32+j : 20*i;
                part->surface[k]=static_cast<unsigned char>((value<<2)|part->cover[k]);
                maps[world::MapTile::slot(part->key)]=part;
            }
            for(const auto& part:maps) if(part) {
                const float x=part->key.x ? 512.f : 0.f,y=part->key.y==127 ? 512.f : 0.f;
                require(world::waterCoverage(maps,*part,x,y)>.55f,"Same wet junction from each tile");
                if(part->key.x==0 && part->key.y==127)
                    for(int i=0;i<=64;++i) {
                        const float t=i/128.f;
                        require(world::waterCoverage(maps,*part,t,512-t)>.5f,
                                "Unequal bank distances must not break the opposite diagonal");
                    }
            }
        }
        auto house=[&](std::string key,std::string val) {
            return world::decodeMap(window[1],field(26,field(10,"building")+
                field(18,field(18,std::string{0,0})+std::string{24,3}+polygon)+field(26,key)+
                field(34,field(10,val))+std::string{40,16,120,2}));
        };
        require(house("render_height","27")->buildings.at(0).height==27 &&
                house("height","18 m")->buildings.at(0).height==18 &&
                std::abs(house("building:levels","4")->buildings.at(0).height-12.4f)<.01f,
                "Map heights and level estimates are metres");
        require(house("building","warehouse")->buildings.at(0).use==architecture::Use::industrial &&
                house("building:use","office")->buildings.at(0).use==architecture::Use::office &&
                house("subclass","detached")->buildings.at(0).use==architecture::Use::house,
                "Keep recognized building uses when present in the map");
        auto tower=house("height","300 ft")->buildings.at(0);
        tower.length=.04f;
        tower.width=.02f;
        require(tower.skyscraper(1000) && !tower.skyscraper(1500),
                "Use the full mapped footprint in metres, not its half extent or the narrow axis alone");
        std::swap(tower.length,tower.width);
        require(tower.skyscraper(1000) && !tower.skyscraper(1500),"Tower detection must be rotation independent");
        tower.bottom=70;
        require(!tower.skyscraper(1000),"A short rooftop part is not another skyscraper");
        tower={.5f,.5f,.002f,.002f,0,14};
        require(!tower.skyscraper(1000),"A tiny footprint must not turn a shed into a tower");
    }
    {
        using namespace architecture;
        require(regionAt({47.5,19,0})==continental && regionAt({60,11,0})==nordic &&
                regionAt({38,24,0})==mediterranean && regionAt({35,139,0})==eastAsian &&
                regionAt({40,-74,0})==northAmerican && regionAt({-23,-46,0})==latinAmerican &&
                regionAt({30,31,0})==arid && regionAt({-1,36,0})==subSaharan &&
                regionAt({13,100,0})==monsoon && regionAt({-34,151,0})==pacific &&
                regionAt({28,77,0})==southAsian,"Distinguish regional building palettes");
        const auto climate=foliage::climateAt({47,19,0});
        Building home{.5f,.5f,.017f,.012f,0,9};
        const auto pick=[&](Building b,District d={},float altitude=100) {
            return design(continental,climate,altitude,d,b,1000,12345);
        };
        require(pick(home).use==Use::house && pick(home,{1,false}).use==Use::apartments,
                "Dense neighbourhoods favour multi-family housing at the same dimensions");
        require(pick(home,{},2500).highland && pick(home,{},2500).roof==gable &&
                pick(home,{0,true},12).coastal && !pick(home,{0,true},500).coastal,
                "Steep alpine roofs and low seaside buildings follow terrain");
        auto hall=home;
        hall.length=.065f;
        require(pick(hall).use==Use::industrial,"Long, low rural structures use shed cladding");
        hall.height=36;
        require(pick(hall).use==Use::office && !pick(hall).tower && pick(hall).height==36,
                "Wide mid-rise buildings keep their mapped height and get office glazing");
        hall.use=Use::apartments;
        require(pick(hall).use==Use::apartments,"An explicit tag overrides geometric use inference");
        hall.height=145;
        require(pick(hall).tower,"Slender high rises keep the tower mesh even with a residential tag");
        std::array<bool,roofCount> seen{};
        for(unsigned s=0;s<128;++s) for(auto r:{continental,eastAsian,arid}) {
            auto d=design(r,climate,20,{0,true},home,1000,s);
            seen[d.roof]=true;
            require(roofIndex(d.identity(s,true))==d.roof && roofIndex(d.identity(s,false))==d.roof,
                    "Packed roof index must round trip for elevated and ground parts");
        }
        require(std::ranges::all_of(seen,[](bool selected){return selected;}),"All roof profiles must be reachable");

        world::MapWindow maps{},detail{};
        auto west=std::make_shared<world::MapTile>(),east=std::make_shared<world::MapTile>();
        west->key={13,8191,4000}; east->key={13,0,4000};
        maps[world::MapTile::slot(west->key)]=west;
        maps[world::MapTile::slot(east->key)]=east;
        west->buildings.push_back({.99f,.5f,.04f,.04f,0,10});
        detail=fullFootprints(*west);
        east->cover.assign(512*512,world::MapTile::basin);
        east->finishWater(false);
        auto sample=[&] { return Neighbourhoods(maps,detail,1200).sample(west->key,.99f,.5f); };
        require(sample().urban==0 && !sample().seaside,"An isolated large building and a lake are not a coastal city");
        east->cover.assign(512*512,world::MapTile::sea);
        east->finishWater(false);
        for(int i=0;i<30;++i) west->buildings.push_back({.91f+.01f*(i%6),.51f+.018f*(i/6),.01f,.016f,0,18});
        detail=fullFootprints(*west);
        const auto city=sample();
        require(city.seaside && city.urban>.7f,"Count developed land and see the ocean across the date line");
        auto fine=std::make_shared<world::MapTile>();
        fine->key={14,16383,8001};
        fine->buildings.push_back({.98f,0,.08f,.08f,0,10});
        detail[world::MapTile::slot(fine->key)]=fine;
        require(sample().urban==0,"Do not count generalized ground-tile buildings alongside real placements");
        // The local stream owns the southeast quadrant. A completed,
        // empty skyline tile covers the northwest, but not the northeast.
        west->buildings.push_back({.2f,.2f,.01f,.01f,0,6});
        west->buildings.push_back({.8f,.2f,.01f,.01f,0,7});
        world::SkylineTile partial;
        partial.parent=west;
        auto empty=std::make_shared<world::MapTile>();
        empty->key={14,16382,8000};
        partial.children[0]=empty;
        std::vector<Building> placed;
        forBuildings(west->key,detail,[&](Building b){placed.push_back(b);},partial,west.get());
        require(placed.size()==2 && std::ranges::count_if(placed,[](const Building& b){
                    return b.u==.8f && b.v==.2f;
                })==1 && std::ranges::count_if(placed,[](const Building& b){
                    return std::abs(b.u-.99f)<.00001f && b.v==.5f;
                })==1,"Mix only uncovered parent buildings with the matching full-resolution quadrants");
    }
    require(world::tileCenter(budapestTile).valid(), "A streamed tile must have a valid globe centre");
    for (std::size_t i = 0; i < world::workshopLocations.size(); ++i) {
        planet.teleportTo(i);
        require(world::nearestWorkshop(planet.location()).index==i,"Bearing must choose the nearest hangar globally");
        require(planet.workshopIndex() == i && planet.location().valid(),
                "Workshop teleport must preserve a valid WGS-84 location");
        const auto local = planet.localFrame().toLocal(world::LocalFrame::toEcef(planet.location()));
        require(std::hypot(local.east_m, local.north_m, local.up_m) < 0.01f,
                "The local frame must keep its origin numerically stable");
    }
    const auto farAway = world::LocalFrame::toEcef(world::Geodetic{-33.8688, 151.2093, 0});
    require(planet.rebaseIfNeeded(farAway, 2048), "Long-distance travel must rebase the floating origin");
    require(std::hypot(planet.floatingOrigin().frame().toLocal(farAway).east_m,
                       planet.floatingOrigin().frame().toLocal(farAway).north_m,
                       planet.floatingOrigin().frame().toLocal(farAway).up_m) < 0.01f,
            "Rebasing must keep the active camera near the float origin");
    PipeRoute<float> a{PipeRole::oil,{},{{0,0,0},{.1f,0,0}},.01f};
    PipeRoute<float> b{PipeRole::oil,{},{{.1f,0,0},{.1f,.1f,0}},.01f};
    PipeRoute<float> elbow{PipeRole::oil,{},{{.08f,0,0},{.1f,0,0},{.1f,.02f,0}},.01f};
    pipe_mesh::seat(a,elbow);
    pipe_mesh::seat(b,elbow);
    require(a.path_m.back()[0]>.08f && a.path_m.back()[0]<.09f &&
            b.path_m.front()[1]>.01f && b.path_m.front()[1]<.02f,"Elbow must replace both square ends");
    auto scene = std::make_unique<EngineScene>();
    scene->boat.install(std::filesystem::path(argv[1]) / "canal-launch.xml");
    scene->truck.install(std::filesystem::path(argv[1])/Car::stockDrawing);
    {
        // Sample widely spaced sites, including negative coordinates. Pool
        // margins are continuous, so count fractional coverage, not pixels.
        int eligible=0;
        double ponds=0,energy=0,repeat=0,wetEnergy=0,wetRepeat=0;
        for(int i=-100;i<100;++i) for(int j=-100;j<100;++j) {
            const float x=7.31f*i,y=11.87f*j;
            const auto wet=Mud::moisture(x,y,1),dry=Mud::moisture(x,y,0);
            const auto close=Mud::moisture(x+.01f,y,1);
            require(wet.saturation>=dry.saturation && wet.puddleDepth>=dry.puddleDepth &&
                    std::abs(wet.saturation-close.saturation)<.012f &&
                    std::abs(wet.puddleDepth-close.puddleDepth)<.007f,
                    "Rain fills the same hollows, without hard edges in the mud or pools");
            if(wet.saturation>.77f) {
                ++eligible;
                ponds+=wet.puddleDepth/(.5f*(wet.saturation-.77f));
            } else require(wet.puddleDepth==0,"Dry ground never pools");
            const float h=Mud::roughness(x,y);
            require(std::abs(h)<=.03201f && std::abs(h-Mud::roughness(x+.01f,y))<.0016f,
                    "Off-road relief is bounded and continuous at tire scale");
            // Neither field should repeat at the old sinusoidal periods.
            energy+=h*h;
            repeat+=h*Mud::roughness(x+1.393f,y+3.893f);
            wetEnergy+=(wet.saturation-.62f)*(wet.saturation-.62f);
            wetRepeat+=(wet.saturation-.62f)*(Mud::moisture(x+22.978f,y+5.546f,1).saturation-.62f);
        }
        require(eligible>5000 && ponds>.04*eligible && ponds<.06*eligible,
                "About five percent of wet hollows should pool");
        require(energy>1 && std::abs(repeat)<.15*energy && wetEnergy>600 && std::abs(wetRepeat)<.25*wetEnergy,
                "Mud patches and bumps must vary instead of repeating or flattening out");
        Wheel testWheel;
        require(Axle::resistedTorque(testWheel,.1f,.002f)==0,"Axle seals should resist breakaway");
        for(float direction:{-1.f,1.f}) {
            testWheel.omega=direction*10;
            testWheel.tire.normal=0;
            const float drag=Axle::resistedTorque(testWheel,0,.002f);
            testWheel.tire.normal=6000;
            require(direction*drag<0 && direction*Axle::resistedTorque(testWheel,0,.002f)<direction*drag,
                    "Bearing drag opposes either direction and increases with wheel load");
            testWheel.omega=direction*.0001f;
            require(std::abs(testWheel.omega+.002f*Axle::resistedTorque(testWheel,0,.002f)/testWheel.inertia())<1e-8f,
                    "Friction cannot reverse a nearly stopped axle");
        }
        Axle beam;
        for(float sign:{-1.f,1.f}) {
            beam.wheels[0].hubZ=sign*100;
            beam.wheels[1].hubZ=-sign*100;
            beam.wheels[0].hubRate=sign*10000;
            beam.wheels[1].hubRate=-sign*10000;
            beam.integrate(.002f,0,sign*1000);
            require(std::abs(std::hypot(2*beam.halfSpan(),beam.wheels[0].hubZ-beam.wheels[1].hubZ)-
                             Axle::trackWidth_m)<1e-5f && beam.wheels[0].hubRate==beam.wheels[1].hubRate,
                    "An extreme terrain impulse cannot stretch the axle or wind up its roll stop");
        }
    }
    checkVehicleMass();
    checkWinch(std::filesystem::path(argv[1])/"danube-t4.xml");
    checkTruckPush(std::filesystem::path(argv[1])/Car::stockDrawing);
    checkPredictiveTruck(std::filesystem::path(argv[1])/Car::stockDrawing);
    checkTruckBank(std::filesystem::path(argv[1])/Car::stockDrawing);
    checkTruckBalance(std::filesystem::path(argv[1])/"danube-t4.xml");
    {
        Car t;
        t.install(std::filesystem::path(argv[1])/"danube-t4.xml");
        t.driving=true;
        t.heading=0;
        // Tumble in free flight. The centre of mass, not the model's
        // ground datum, must follow the same ballistic arc at every angle.
        const auto flat=[](float,float){return Car::Ground{0,0,true};};
        for(bool noseOver:{false,true}) {
            t.settle(10);
            t.heading=t.yaw=t.speed=t.sway=0;
            const float launchHeight=t.body.z+t.body.cg.z;
            (noseOver ? t.body.pitchRate : t.body.rollRate)=5;
            for(int i=0;i<16;++i) t.advance(.04f,{},flat);
            const auto pose=t.tilt();
            const auto cg=pose*t.body.cg;
            std::cout<<"T4 tumble: up "<<pose.m[8]<<", CG drop "<<launchHeight-t.body.z-cg.z<<std::endl;
            require(pose.m[8]<-.98f && std::abs(t.body.z+cg.z-launchHeight+2.01f)<.08f,
                    "Truck must tumble about its airborne CG through vertical in either axis");
            for(int a=0;a<2;++a) {
                const auto left=t.hubPosition(a,0),right=t.hubPosition(a,1);
                require(std::abs(length(left-right)-Axle::trackWidth_m)<1e-4f && left.z>t.body.z-.6f,
                        "Inverted axles must stay attached to the frame at full track width");
            }
        }
        // A broadside impact below the centre of mass should initiate
        // a real roll, without setting an angular velocity by hand.
        t.settle(10);
        t.x=0; t.y=1.3f; t.heading=t.speed=t.yaw=0;
        t.sway=-13;
        const std::array obstacle{Car::Barrier{0,0,10.68f,1,0,10,.2f,.25f,0}};
        t.advance(.02f,{},flat,{},nullptr,obstacle);
        require(t.blocked && t.body.rollRate>2,"An impact below the CG must transfer angular impulse");
        for(int i=0;i<30 && t.tilt().m[8]>0;++i) t.advance(.04f,{},flat);
        require(t.tilt().m[8]<0,"A broadside collision can overturn the truck");
        t.settle(2.6f);
        t.body.roll=3.14f;
        t.body.rollRate=.5f;
        for(int i=0;i<90;++i) t.advance(.02f,{},flat);
        std::cout<<"T4 roof: up "<<t.tilt().m[8]<<", height "<<t.body.z<<", vz "<<t.body.vz<<std::endl;
        require(t.tilt().m[8]<-.96f && t.body.z>2.35f && t.body.z<2.55f && std::abs(t.body.vz)<.1f,
                "The roof must support an overturned truck without auto-righting");
        for(const auto& axle:t.axles) for(const auto& wheel:axle.wheels)
            require(wheel.tire.normal==0,"No tire traction while resting on the roof");
        t.settle(0);
        t.yaw=t.speed=t.sway=0;
        t.heading=0;
        int samples=0;
        std::array<float,4> heights{};
        const auto road=[&](float x,float y) {
            ++samples;
            return Car::Ground{heights[(x<t.x?2:0)+(y<t.y?1:0)],0,true};
        };
        // A single bad corner must not rebase the entire chassis. Vary
        // frame times so the same sample can span many physics steps.
        float excursion=0;
        for(int i=0;i<32;++i) {
            heights={};
            if(i%2==0) heights[(i/2)%4]=i%8<4?18.f:-18.f;
            t.advance(i%3==0?.065f:.012f,{},road);
            excursion=std::max(excursion,std::abs(t.body.z));
        }
        require(samples==4*32,"Dry collision handling should sample each wheel just once per frame");
        heights={};
        t.settle(4);
        t.advance(.02f,{},road);
        const float inFlight=t.body.z;
        float bottom=0,rebound=0,hub=1;
        for(int i=0;i<120;++i) {
            t.advance(.02f,{},road);
            bottom=std::min(bottom,t.body.z);
            rebound=std::max(rebound,t.body.vz);
            for(int a=0;a<2;++a) for(int j=0;j<2;++j) hub=std::min(hub,t.hubPosition(a,j).z);
        }
        std::cout<<"T4 ground: spike excursion "<<excursion<<" m, drop "<<inFlight
                 <<" m, bottom "<<bottom<<" m, lowest hub "<<hub<<" m, rebound "<<rebound<<" m/s"<<std::endl;
        require(excursion<.12f,"A bad contact cannot throw the truck to the mean terrain height");
        require(inFlight>3.98f && inFlight<4,"Lost support should allow free fall, not snap to the ground");
        require(bottom>-.32f && hub>.33f && rebound<1.6f &&
                std::abs(t.body.z)<.02f && std::abs(t.body.vz)<.05f,
                "A hard landing must respect tire and suspension travel and settle without launching");

        // A persistent tile correction must carry every wheel without
        // kicking the chassis, while a genuine short step must articulate it.
        heights.fill(12);
        for(int i=0;i<5;++i) t.advance(.02f,{},road);
        require(std::abs(t.body.z-12)<.02f && std::abs(t.body.vz)<.08f,
                "A sustained rise under all four wheels must rebase without a spring impulse");
        heights={12.20f,12.12f,12.08f,12};
        for(int i=0;i<75;++i) t.advance(.02f,{},road);
        require(t.body.pitch>.02f && t.body.roll>.025f && std::abs(t.body.vz)<.04f,
                "Small obstacles and cambers must still articulate the suspension");
        heights[0]=23;
        for(int i=0;i<15;++i) t.advance(.04f,{},road);
        require(t.blocked && std::abs(t.body.z-12.1f)<.05f && std::abs(t.body.roll)<.12f,
                "A ledge taller than the hub must block the tire rather than jack up the frame");
        t.settle(0);
        t.parking=false;
        t.speed=16;
        t.x=-4;
        const auto ramp=[](float x,float y) {
            return Car::Ground{.25f*std::clamp(x,0.f,10.f)+.04f*y,0,true};
        };
        for(int i=0;i<34;++i) {
            t.advance(i%2?.012f:.04f,{},ramp);
            require(!t.blocked && std::abs(t.body.roll)<.2f && t.body.vz<6,
                    "A real uphill grade must not become a wall or launch the truck");
        }
        require(t.x>7 && t.body.z>1.5f,"The contact plane must keep up with a moving truck on a grade");

        // Drive off a cliff. Once the rear tires clear the edge the
        // distant valley floor must not affect the trajectory at all.
        t.park();
        t.settle(0);
        t.driving=true;
        t.parking=false;
        t.x=-4;
        t.heading=0;
        t.speed=16;
        const auto cliff=[](float x,float) {
            return Car::Ground{x<0?0.f:-200.f,0,true};
        };
        for(int i=0;i<100;++i) {
            t.advance(.06f,{},cliff);
            if(i<10) continue;
            require(t.x>2 && !t.blocked,"Truck must clear the edge with forward momentum");
            for(const auto& axle:t.axles) for(const auto& w:axle.wheels)
                require(w.tire.normal==0,"Airborne wheels cannot receive support from the valley floor");
        }
        std::cout<<"T4 cliff: "<<t.body.z<<" m, "<<t.body.vz<<" m/s"<<std::endl;
        require(t.body.z<-145 && t.body.z>-175 && t.body.vz<-52 && t.body.vz>-59,
                "The truck must continue accelerating under gravity for the entire fall");
        // Allow time to rock off an end or side after the first impact.
        float bounce=0;
        for(int i=0;i<400;++i) {
            t.advance(.02f,{},cliff);
            bounce=std::max(bounce,t.body.vz);
        }
        // A 200 m tumble can land on the cab, bed or bumpers. Measure
        // actual support, not the height of the upright authoring origin.
        const auto landed=t.tilt();
        float bottomZ=1e6f;
        for(auto point:Car::shell) for(float side:{-1.f,1.f})
            bottomZ=std::min(bottomZ,t.body.z+(landed*Car::Vec3{point.x,point.y*side,point.z}).z);
        for(int a=0;a<2;++a) for(int i=0;i<2;++i) {
            const auto& axle=t.axles[a];
            const auto axis=landed*axle.wheelFrame(i).axis;
            const float radius=std::hypot(axle.wheels[i].tire.radius()*std::hypot(axis.x,axis.y),
                                          .5f*Tire::outerWidth_m*axis.z);
            bottomZ=std::min(bottomZ,t.hubPosition(a,i).z-radius);
        }
        std::cout<<"T4 cliff landing: "<<bottomZ<<" m, peak rebound "<<bounce<<" m/s, vz "<<t.body.vz
                 <<", pitch "<<t.body.pitch<<", roll "<<t.body.roll<<std::endl;
        require(bounce<3 && std::abs(bottomZ+200)<.08f && std::abs(t.body.vz)<.1f,
                "Even a high fall should end in ground contact without a second launch");
    }
    {
        Mud patch;
        Tire rubber;
        rubber.support(.455f,0);
        auto dry=rubber.contact(patch,{0,0,true},0,0,0,.002f,9,1,0,1,0);
        auto wet=rubber.contact(patch,{0,1,true},0,0,0,.002f,9,1,0,1,0);
        require(dry.x<wet.x && wet.x<0 && dry.y<0 && std::hypot(dry.x,dry.y)<.9f*rubber.normal,
                "Wet pavement should reduce braking grip and cornering should share the traction budget");
        require(patch.compress(0,0,0,.1f,1,0,2)==0,"An airborne spinning wheel cannot dig");
        require(!patch.hasTracks(),"Airborne and paved contacts must not allocate a mud field");
        Mud::Ground gravel{.gravel=1};
        const auto braking=rubber.contact(patch,gravel,0,0,0,.002f,9,1,0,1,0);
        gravel.saturation=1;
        gravel.waterDepth=.4f;
        const auto submerged=rubber.contact(patch,gravel,0,0,0,.002f,9,1,0,1,0);
        require(dry.x<braking.x && braking.x<submerged.x && submerged.x<0 &&
                !patch.hasTracks() && rubber.mudDepth_m==0 && rubber.sink==0,
                "Loose gravel has less grip than pavement and does not produce mud ruts or pickup");
        const float rut=patch.compress(0,0,0,.1f,1,150000,0);
        const float deeper=patch.compress(0,0,.1f,.1f,1,150000,3);
        require(deeper>rut && patch.rut(0,1) && patch.rut(0,1)->depth<0,
                "Churned ruts must deepen and displace material to the sides");
        std::vector<std::uint32_t> tracks(Mud::resolution*Mud::resolution/4);
        const auto height=[&](int i,int j) {
            const unsigned x=unsigned(i)%Mud::resolution,y=unsigned(j)%Mud::resolution;
            const int value=(tracks[(y*Mud::resolution+x)/4]>>(8*(x%4)))&255;
            return 3*(value>=128 ? value-256 : value);
        };
        patch.writeTracks(tracks.data(),0,0);
        require(height(0,0)<height(0,1) && height(0,1)<0 && height(0,3)>0 &&
                height(-1,-1)==height(0,0) && height(-1,-4)==height(0,3),
                "A tread and its berms must span subcell samples on both sides of the wrap");
        patch.writeTracks(tracks.data(),Mud::side*Mud::spacing,0);
        require(std::ranges::all_of(tracks,[](auto word){return word==0;}),
                "Moving the local window must not repeat old tracks");
        Mud diagonal;
        for(int i=-100;i<=100;++i) {
            float p=i*.01f;
            diagonal.compress(p,p,(100+i)*.002f,.002f,1,150000,0,.707107f,.707107f);
        }
        diagonal.writeTracks(tracks.data(),0,0);
        for(int i=-12;i<=12;++i)
            require(height(i,i)<0 && height(i-2,i+2)>0 && height(i+2,i-2)>0,
                    "Diagonal tire passes must leave an unbroken groove with shoulders aligned to travel");
        patch.compress(Mud::side*Mud::spacing,0,.2f,.1f,1,150000,0);
        require(!patch.rut(0,0),"Old tracks should not repeat after a grid wrap");
    }
    {
        const auto dir=std::filesystem::path(argv[1]);
        const auto launch=dir/"canal-launch.xml";
        const auto homeBoat=scene->boat.layout;
        const auto* homeTruck=scene->truck.engine.get();
        scene->fishing.caught=42;
        scene->placeEngineer({-3,2},1.5f);
        const auto makeStand=[&](std::size_t site) {
            const auto index=workshops::defaultEngine(0,site);
            auto stand=std::make_unique<workshops::Stand>(index,engine_document::loadStock(dir,index),
                                                         workshops::Radio::preset(site));
            stand->engine=stand->profile.assemble(stand->profile.design);
            return stand;
        };
        auto active=makeStand(0);
        active->engine.setThrottle(.37f);
        active->radio.powered=true;
        const auto homeLayout=active->engine.getEngineLayout();
        for (std::size_t i=1;i<world::workshopLocations.size();++i) {
            auto next=makeStand(i);
            scene->teleportWorkshop(i,launch);
            require(scene->truck.engine && scene->truck.engine.get()!=homeTruck && scene->truck.nearBay(),
                    "Each workshop must have a different parked truck");
            std::swap(*active,*next);
            require(active->engineIndex==i && active->engine.getEngineLayout()!=homeLayout &&
                    !active->radio.powered && active->radio.tuning!=next->radio.tuning,
                    "Each workshop must have an independent receiver and engine");
            require(scene->boat.layout && scene->boat.layout!=homeBoat && scene->fishing.caught==0 &&
                    std::abs(scene->locationAt({}).longitude_deg-world::workshopLocation(i).coordinate.longitude_deg)<1e-6,
                    "Launch and fishing state must belong to this particular shore");
            scene->fishing.caught=int(i);
            scene->placeEngineer({float(i),0},0);
            scene->boat.time=float(i);
            scene->teleportWorkshop(0,launch);
            require(scene->truck.engine.get()==homeTruck,"Return to the same truck and battery");
            std::swap(*active,*next);
            require(active->engine.getEngineLayout()==homeLayout && std::abs(active->engine.getThrottle()-.37f)<1e-5 &&
                    active->radio.powered && scene->boat.layout==homeBoat && scene->fishing.caught==42 &&
                    scene->getEngineerFeet_m()[0]==-3,
                    "Returning must restore the exact engine, tuning and boat");
        }
        scene->teleportWorkshop(3,launch);
        require(scene->boat.time==3 && scene->fishing.caught==3 && scene->getEngineerFeet_m()[0]==3,
                "Revisiting a foreign berth restores its launch and workshop equipment");
        scene->teleportWorkshop(0,launch);
    }
    scene->setEngineerEnabled(false);
    scene->setSmokeLines(false);
    scene->setWing(false);
    for (auto name : engine_document::stockNames) {
        std::cout << name << std::endl;
        const auto doc = engine_document::load<float>(std::filesystem::path(argv[1]) / (std::string(name) + ".xml"));
        auto engine = doc.assemble(doc.design);
        auto state = engine.getEngineSceneState(doc.exhaustPipes, doc.tailpipes, true);
        if(name=="v8" && std::filesystem::exists("landing-13-4529-2866.bin")) {
            std::ofstream out("landing-results.log");
            for(const auto site:{world::Geodetic{47.43025,19.04186,0},world::Geodetic{47.46807,19.07263,0}}) {
                auto sample=std::make_unique<EngineScene>();
                sample->setFlightOrigin(site);
                sample->setObserver({});
                world::MapWindow maps{};
                for(int zoom:{13,15}) {
                    auto key=world::tileFor(site,zoom);
                    for(int i=-1;i<=1;i++) for(int j=-1;j<=1;j++) {
                        auto k=key; k.x+=i; k.y+=j;
                        std::ifstream in("landing-"+std::to_string(zoom)+"-"+std::to_string(k.x)+"-"+std::to_string(k.y)+".bin",std::ios::binary);
                        if(!in) continue;
                        if(zoom==15) {
                            world::TerrainTile t{k,256,std::vector<float>(65536)};
                            in.read(reinterpret_cast<char*>(t.elevation_m.data()),262144);
                            sample->setTerrainTile(std::move(t));
                        } else {
                            std::string b((std::istreambuf_iterator<char>(in)),{});
                            maps[world::MapTile::slot(k)]=world::decodeMap(k,b);
                        }
                    }
                }
                sample->setMapWindow(maps);
                sample->build(state);
                sample->selectScenery({},{});
                const auto& mesh=sample->roadMesh();
                out<<"site "<<site.latitude_deg<<" mesh "<<mesh.lines.size()<<" z "<<sample->terrainHeightAt({})/u<<std::endl;
                std::map<std::pair<float,float>,std::vector<bridge_layout::Ring>> ends;
                for(auto& d:sample->instances()[EngineScene::bridgeDeck]){
                    const auto s=bridge_layout::Strip::unpack(d,u);
                    for(const auto& r:{s.a.reverse(),s.b}) ends[{r.p.x,r.p.y}].push_back(r);
                }
                out<<"deck nodes: "<<ends.size()<<std::endl;
                for(auto& map:maps) if(map) for(const auto& c:map->crossings) if(!c.rail) {
                    const auto position=[&](auto v){auto l=sample->terrainFrame().toLocal(world::tileCoordinate(map->key,v.x/512.,v.y/512.));return Vector2{float(l.east_m),float(l.north_m)};};
                    auto a=position(c.line.front()),b=position(c.line.back());
                    if(std::min(Vector2Length(a),Vector2Length(b))<720)out<<"cross "<<a.x<<" "<<a.y<<" to "<<b.x<<" "<<b.y<<" tag "<<c.tagged<<std::endl;
                }
                for(const auto& [key,rs]:ends) if(rs.size()==1) {
                    const auto& r=rs[0];
                    if(Vector2Length(r.p)>1000)continue;
                    out<<"deck "<<r.p.x<<" "<<r.p.y<<" dir "<<r.forward.x<<" "<<r.forward.y<<" half "<<r.half<<" z "<<r.z<<" ground "<<sample->terrainHeightAt({r.p.x*u,r.p.y*u,0})/u<<" road";
                    for(float w:{-.99f,0.f,.99f}) {const auto h=mesh.contact(r.offset(w*r.half),u);out<<" "<<(h?h->height:-9999);}
                    out<<std::endl;
                }
                for(const auto& l:mesh.lines) {
                    const auto& a=l.rings.front();const auto& b=l.rings.back();
                    if(std::min(Vector2Length(a.p),Vector2Length(b.p))>155)continue;
                    out<<"way "<<a.p.x<<" "<<a.p.y<<" to "<<b.p.x<<" "<<b.p.y<<" joints "<<l.start<<" "<<l.end<<" width "<<a.half<<" "<<b.half<<std::endl;
                }
            }
        }

        state.model = doc.model;
        const auto& layout = *state.layout;
        const auto shaft = std::ranges::find(layout.shafts, ShaftRole::propeller, &ShaftLayout<float>::role);
        require(shaft != layout.shafts.end(), "Missing stock output shaft");
        checkStand(layout, name == "continental-r975-c4");
        if(name=="v12") {
            auto view=std::make_unique<EngineScene>();
            auto sample=state;
            const auto glowingVertices=[&] {
                const auto& mesh=view->build(sample);
                return std::ranges::count_if(mesh,[](const auto& vertex) {
                    const auto& m=vertex.material;
                    return std::abs(m.x-.90f)<1e-5f && std::abs(m.y-.46f)<1e-5f &&
                           std::abs(m.z-.06f)<1e-5f && std::abs(m.w-.80f)<1e-5f;
                });
            };
            const auto cold=glowingVertices();
            for(auto& pipe:sample.pipeGas) pipe.wallTemperature_K=1100;
            const auto hot=glowingVertices();
            require(hot>cold && glowingVertices()==hot,"Cached V12 exhaust retains its hot finish");
            sample.pipeGas=state.pipeGas;
            require(glowingVertices()==cold,"Cooling must invalidate the exterior pipe finish");
        }
        if(name=="v8") {
            {
                auto all=std::make_unique<EngineScene>();
                const auto dir=std::filesystem::path(argv[1]);
                const auto launch=dir/"canal-launch.xml";
                all->truck.install(dir/Car::stockDrawing);
                all->boat.install(launch);
                const auto site=all->getWorkshopLocationIndex();
                all->teleportWorkshop(site+1,launch);
                require(all->truck.roadDrive() && all->boat.predictiveInstalled(),"Predictive workshop transfer");
                all->teleportWorkshop(site,launch);
                require(all->boat.predictiveInstalled(),"Predictive launch retained on return");
                all->build(state);
                for(const auto model:{garage::Model::seven,garage::Model::balilla,garage::Model::saloon,garage::Model::truck})
                    require(all->spawnInHangar({model,7,5},dir) && all->truck.roadDrive() &&
                            all->truck.livery.model==model,"Predictive garage reselection");
            }
            auto bay=std::make_unique<EngineScene>();
            const auto directory=std::filesystem::path(argv[1]);
            bay->truck.install(directory/Car::stockDrawing);
            const auto original=bay->truck.roadDrive();
            require(original,"Live T4 must have a predictive drive");
            const auto home=bay->getWorkshopLocationIndex();
            bay->teleportWorkshop(home+1,directory/"canal-launch.xml");
            require(bay->truck.roadDrive() && bay->truck.roadDrive()!=original,
                    "A new workshop must honour the session road solver");
            bay->teleportWorkshop(home,directory/"canal-launch.xml");
            require(bay->truck.roadDrive()==original,"Returning must preserve the original T4 drive");
            bay->build(state);
            for(const auto model:{garage::Model::seven,garage::Model::balilla,garage::Model::saloon}) {
                require(bay->spawnInHangar({model,7,5},directory) && bay->vehicleCount()==1 &&
                        bay->truck.livery.model==model && bay->truck.roadDrive(),
                        "A passenger car must have a predictive drive");
                const auto& vertices=bay->build(state);
                const auto finish=[&](int index) {
                    const auto& c=garage::paints[index];
                    return std::ranges::count_if(vertices,[&](const auto& v) {
                        return v.material.x==c.r && v.material.y==c.g && v.material.z==c.b;
                    });
                };
                require(finish(7)>160 && finish(5)>160,"Both vehicle paint channels reach the coachwork mesh");
                const auto origin=Vector3Add(bay->truckPosition(),{0,3*u,.65f*u});
                require(bay->pickTruckTarget(origin,{0,-1,0}).has_value(),"Click a parked civilian car");
                bay->takeControl(EngineScene::FlightTarget::truck,bay->selectedVehicle());
                require(bay->winchTargets().empty(),"No civilian winch even when piloting");
                bay->parkTruck();
            }
            const auto saved=bay->truck.engine.get();
            require(!bay->spawnInHangar({},directory/"missing") && bay->truck.engine.get()==saved,
                    "A failed install must keep the original vehicle");
            bay->truck.y+=10;
            require(bay->spawnInHangar({},directory) && bay->vehicleCount()==2 && bay->truck.hasWinch() &&
                    bay->truck.roadDrive(),
                    "A car outside the bay survives spawning a truck");
            require(bay->spawnInHangar({garage::Model::seven,2,1},directory) && bay->vehicleCount()==2,
                    "Reuse occupied nonzero bay slots too");
            bay->takeControl(EngineScene::FlightTarget::truck,bay->selectedVehicle());
            bay->parkTruck();
            bay->takeControl(EngineScene::FlightTarget::truck,bay->selectedVehicle());
            require(bay->truck.livery.model==garage::Model::seven,"Return to the car in the bay, not the original slot");
        }

        state.propellerAngle_rad = 1.2f;
        const Vector3 hub{state.propellerHubX_m * u, 0, 0};
        const auto mount = doc.propeller.hubGeometry();
        if (name == "continental-r975-c4") {
            // The direct-drive hub sits just beyond the tapered nose, not at the V12 stand datum.
            float nose = 0;
            for (const auto& part : layout.shell)
                nose = std::max({nose, part.a_m[0], part.b_m[0]});
            const float gap = state.propellerHubX_m - mount.rear * state.propellerDiameter_m * .5f - nose;
            require(gap > 0 && gap < .06f, "Radial hub must clear the nose without a long extension");
        }
        require(shaft->to_m[0] >= state.propellerHubX_m - mount.rear * state.propellerDiameter_m * .5f,
                "Stock shaft must reach the hub back plate");
        require(Vector3Distance(Vector3Transform(hub, scene->getPropellerTransform(state)), hub) < 1e-5f,
                "The shutter must place the hub on the output axis, even above a lowered crank");
        state.block.orientation_rad = {.004f, -.002f, .001f};
        state.block.position_m = {.001f, 0, -.002f};
        for (bool xray : {false, true}) {
            scene->setXRay(xray);
            scene->build(state);
            if (name == "v8" && !xray) {
                const auto eye = Vector3Scale({-3.5f,1,.6f}, u);
                const auto pick = [&](Vector3 offset) {
                    const auto point = Vector3Add(scene->boatPosition(), Vector3Scale(offset, u));
                    return scene->pickBoat(eye, Vector3Normalize(Vector3Subtract(point, eye))).has_value();
                };
                require(pick({0,0,.30f}), "Clicking the visible hull should board the launch");
                const auto& lighting=scene->getLighting();
                const auto parkedAt=scene->truckPosition();
                require(parkedAt.x>lighting.hallMin.x+3.2f*u && parkedAt.x<-8*u && std::abs(parkedAt.y)<u &&
                        std::abs(parkedAt.z-lighting.hallMin.z)<.001f*u && std::cos(scene->truck.heading)<-.99f,
                        "The workshop truck starts on the floor, clear of the test stand and facing the rear doors");
                const auto cab=Vector3Add(parkedAt,{0,0,1.3f*u});
                require(scene->pickTruck(eye,Vector3Normalize(Vector3Subtract(cab,eye))).has_value(),
                        "A click on the parked truck should hit its cab");
                require(pick({0,.6f,1.8f}), "Clicking the striped canopy should board the launch");
                require(!pick({0,-1.45f,1.6f}), "Empty space above the stern must not board the launch");
                using Target=EngineScene::FlightTarget;
                const auto clickAbove=[&](Vector3 point,Target expected) {
                    const auto above=Vector3Add(point,{0,0,(expected==Target::truck ? 4.f : 30.f)*u});
                    const auto hit=scene->pickFlightTarget(above,{0,0,-1});
                    require(hit && hit->target==expected && hit->distance>0,
                            "Free camera should select the closest rendered target");
                    scene->takeControl(hit->target);
                };
                require(!scene->pickFlightTarget({0,0,30*u},{0,0,1}),"Empty sky does not switch cameras");
                clickAbove(cab,Target::hangar);
                clickAbove(cab,Target::truck);
                scene->truck.x-=25;
                scene->truck.speed=3;
                scene->build(state);
                clickAbove(scene->truckPosition(),Target::truck);
                require(scene->truck.driving && scene->truck.speed==3,"Rejoining the driver does not park");
                clickAbove(scene->boatPosition(),Target::boat);
                require(scene->boat.aboard && !scene->truck.driving && scene->truck.parking &&
                        scene->truck.x==Car::homeX-25,"Boarding leaves the truck in place");
                require(scene->boat.rig.mooring.deployed() && scene->toggleMooring(),
                        "Boarding keeps the hangar boat tied until the player casts off");
                const auto beforeRelease=scene->truck.x;
                const auto nearObserver=scene->observerPosition();
                scene->setObserver(Vector3Add(scene->truckPosition(),{0,0,510*u}));
                scene->advanceUncontrolled(.04f);
                require(scene->truck.x==beforeRelease && scene->truck.speed==3,
                        "A truck billboard freezes without erasing momentum");
                scene->setObserver(nearObserver);
                scene->advanceUncontrolled(.04f);
                require(scene->truck.coasting && scene->truck.x<beforeRelease && !scene->truck.driving,
                        "The unattended truck keeps moving under its existing brake and inertia");
                scene->boat.y=40;
                scene->boat.heading=.7f;
                scene->boat.throttle=.4f;
                scene->build(state);
                clickAbove(scene->boatPosition(),Target::boat);
                require(scene->boat.throttle==.4f,"Rejoining the helm preserves throttle");
                {
                    // Inspect the actual metal rim and first smoke ring in
                    // hull metres, including the scene scale and both poses.
                    auto& launch=scene->boat;
                    launch.rpm=2400;
                    launch.speed=3;
                    launch.roll=.08f;
                    launch.pitch=-.04f;
                    for(float lock:{-.45f,0.f,.45f}) {
                        launch.steer=lock;
                        launch.tilt=.2f+lock*.6f;
                        launch.water.breeze={};
                        launch.time+=.05f;
                        const auto& mesh=scene->build(state);
                        const auto inverse=MatrixTranspose(launch.rotation());
                        const auto centre=scene->boatPosition();
                        const auto fromRim=[&](size_t k) {
                            const auto local=Vector3Transform(Vector3Subtract(mesh[k].position,centre),inverse);
                            return Vector3Subtract(Vector3Scale(local,1/u),{-2.2f,.46f,.36f});
                        };
                        size_t lip=0,smoke=0;
                        for(auto k=scene->boatCasterStart();k<scene->vehicleCasterStart();++k) {
                            const auto p=fromRim(k);
                            if(std::abs(p.x)<.0001f && std::abs(std::hypot(p.y,p.z)-.014f)<.0001f) ++lip;
                        }
                        Vector3 ring{};
                        bool aft=false;
                        for(auto k=scene->getDustVertexStart();k<scene->getGlassVertexStart();++k) {
                            const auto& m=mesh[k].material;
                            if(std::abs(m.z-m.x-.04f)>.0001f || m.w<=0 || m.w>=1) continue;
                            const auto p=fromRim(k);
                            if(Vector3Length(p)>2) continue;
                            if(smoke<48 && smoke%6==0) ring=Vector3Add(ring,Vector3Scale(p,.125f));
                            aft|=p.x<-.15f;
                            ++smoke;
                        }
                        require(lip>=16 && smoke>=48 && Vector3Length(ring)<.0001f && aft,
                                "Launch smoke must start inside the fixed stern pipe and trail aft at every helm angle");
                    }
                }
                clickAbove({0,0,0},Target::hangar);
                scene->build(state);
                require(!scene->truck.driving && !scene->boat.aboard && scene->boat.y==40 &&
                        scene->boat.heading==.7f,"Returning to the workshop moors the boat where it was left");
                scene->boat.y=scene->boat.dockPoint.y;
                scene->boat.dock();
                scene->truck.park();
                scene->takeControl(Target::truck);
                scene->advanceTruck(.016f,{});
                scene->build(state);
                require(!scene->pickTruck(eye,Vector3Normalize(Vector3Subtract(cab,eye))) &&
                        scene->truckSurface(Car::homeX,Car::homeY).paved,
                        "A driving truck cannot be boarded again and should start on the firm hangar floor");
                auto& truck=scene->truck;
                const auto truckBeams=[&]() -> std::span<const EngineScene::ShadowBeam> {
                    for(const auto& rig:scene->getLighting().vehicles)
                        if(!rig.lantern) return {rig.faces.data(),rig.count};
                    return {};
                };
                require(truckBeams().empty(),"The parking brake is not a stop-light switch");
                {
                    // Crossed axles: the front left and rear right wheels
                    // ride high. Check the actual tire and hub cap centres
                    // after steering, wheel spin and a non-axis-aligned yaw.
                    const auto savedAxles=truck.axles;
                    const float savedHeading=truck.heading;
                    truck.heading=.73f;
                    for(int a=0;a<2;++a) for(int i=0;i<2;++i) {
                        auto& wheel=truck.axles[a].wheels[i];
                        wheel.hubZ=a==i?.63f:.32f;
                        wheel.steer=a?0.f:(i?.28f:.36f);
                        wheel.spin=1.27f;
                    }
                    const auto& mesh=scene->build(state);
                    // The newly seated driver can already have tilted the cab.
                    const auto tilt=MatrixMultiply(MatrixRotateX(truck.body.roll),MatrixRotateY(-truck.body.pitch));
                    const auto rotation=MatrixMultiply(tilt,MatrixRotateZ(truck.heading));
                    for(int a=0;a<2;++a) {
                        const auto& wheels=truck.axles[a].wheels;
                        const float dz=wheels[0].hubZ-wheels[1].hubZ;
                        const float span=std::sqrt(Axle::trackWidth_m*Axle::trackWidth_m-dz*dz);
                        const auto beam=Vector3Normalize({0,span,dz});
                        for(int i=0;i<2;++i) {
                            const auto& w=wheels[i];
                            const auto axis=Vector3Add(Vector3Scale(beam,std::cos(w.steer)),{-std::sin(w.steer),0,0});
                            const Vector3 hub{Car::longitudinal(a),(i?-.5f:.5f)*span,w.hubZ};
                            const float width=.11f+.16f*w.tire.compression;
                            for(float radius:{width,width+.095f}) {
                                const auto end=Vector3Add(hub,Vector3Scale(axis,i?-radius:radius));
                                const auto point=Vector3Scale(Vector3Add({truck.x,truck.y,truck.body.z},
                                                                      Vector3Transform(end,rotation)),u);
                                require(std::any_of(mesh.begin()+scene->vehicleCasterStart(),mesh.begin()+scene->vehicleCasterEnd(),
                                    [&](const auto& v){return Vector3DistanceSqr(v.position,point)<1e-8f;}),
                                    "Each tire and hub must follow its tilted axle and steering knuckle");
                            }
                        }
                    }
                    truck.axles=savedAxles;
                    truck.heading=savedHeading;
                }
                const auto initialCharge=truck.battery;
                Car::Controls night;
                night.lamp=true;
                scene->advanceTruck(.02f,night);
                for(int i=0;i<12;++i) scene->advanceTruck(.02f,{});
                scene->build(state);
                require(truckBeams().size()==4 && truck.battery<initialCharge && truck.amps>7 &&
                        truck.bulbs[0].current_A>3 && truck.bulbs[2].current_A>.3f &&
                        truck.bulbs[4].current_A==0 && truck.bulbs[6].current_A==0,
                        "Head and tail pairs should drain the battery with ignition off");
                const float runningLight=truck.bulbs[0].light;
                const float runningAmps=truck.amps;
                Car::Controls backing;
                backing.brake=1;
                backing.clutch=true;
                backing.shift=-1;
                scene->advanceTruck(.02f,backing);
                backing.shift=0;
                for(int i=0;i<10;++i) scene->advanceTruck(.02f,backing);
                scene->build(state);
                const auto beams=truckBeams();
                require(beams.size()==8 && truck.amps>runningAmps+5 && truck.bulbs[0].light<runningLight,
                        "Stop and reverse pairs should load the bus and dim the other lamps");
                const auto checkLantern=[&] {
                    const auto& rigs=scene->getLighting().vehicles;
                    const auto lantern=std::ranges::find(rigs,true,&EngineScene::VehicleLights::lantern);
                    require(lantern!=rigs.end() && lantern->count==6 && scene->boatCasterStart()<scene->vehicleCasterStart(),
                            "A nearby launch needs shadow casters and an independent lantern");
                    const auto centre=Vector3Add(scene->boatPosition(),Vector3Transform(
                        Vector3Scale({.12f,0,1.525f},u),scene->boat.rotation()));
                    for(size_t i=0;i<6;++i) {
                        const auto& face=lantern->faces[i];
                        Vector3 direction{};
                        const float sign=i%2 ? -1.f : 1.f;
                        if(i<2) direction.x=sign;
                        else if(i<4) direction.y=sign;
                        else direction.z=sign;
                        const auto tile=face.shadowTile;
                        require(Vector3Distance(face.position,centre)<.001f*u &&
                                face.color.x>face.color.y && face.color.y>face.color.z && face.color.z>0 &&
                                tile.x==256.f*(i%4) && tile.z==256 && tile.y==256.f*(i/4) && tile.w==0,
                                "All lantern faces must share one warm source and separate atlas tiles");
                        auto project=[&](Vector3 offset) {
                            auto p=Vector3Add(centre,Vector3Scale(offset,u));
                            return QuaternionTransform({p.x,p.y,p.z,1},face.shadowMatrix());
                        };
                        const auto glass=project(Vector3Scale(direction,.10f));
                        const auto blocker=project(Vector3Scale(direction,.35f));
                        const auto receiver=project(Vector3Scale(direction,4.f));
                        const auto corner=project({direction.x ? direction.x : 1.f,
                                                   direction.y ? direction.y : 1.f,
                                                   direction.z ? direction.z : 1.f});
                        require(glass.z < -glass.w && blocker.w>0 && blocker.z > -blocker.w &&
                                blocker.z/blocker.w<receiver.z/receiver.w && receiver.z<receiver.w &&
                                std::abs(receiver.x)+std::abs(receiver.y)<.001f*receiver.w &&
                                std::max(std::abs(corner.x),std::abs(corner.y))<corner.w,
                                "Lantern shadows must exclude their own glass and cover all six faces to the corners");
                    }
                };
                checkLantern();
                {
                    // Replay real rigs across a paired and an unpaired layer,
                    // then two fully lit trucks. No clear can erase a peer.
                    const auto& source=scene->getLighting().vehicles;
                    require(source.size()==2 && source[0].lantern && !source[1].lantern,
                            "The nearby launch and truck both cast shadows");
                    EngineScene::Lighting mixed;
                    mixed.addVehicle({});
                    require(mixed.vehicleLayerCount()==0,"No shadow layers for unpowered vehicles");
                    for(int i=0;i<3;++i) mixed.addVehicle(source[0]);
                    for(int i=0;i<2;++i) mixed.addVehicle(source[1]);
                    require(mixed.vehicleLayerCount()==4 && mixed.vehicles.size()==5,
                            "Three lanterns and two trucks use four independent shadow layers");
                    std::vector<Vector4> tiles;
                    for(const auto& rig:mixed.vehicles) for(unsigned j=0;j<rig.count;++j) {
                        const auto tile=rig.faces[j].shadowTile;
                        require(tile.w==rig.layer() && tile.w<4 && tile.x+tile.z<=1024 && tile.y+tile.z<=1024,
                                "All faces of one rig fit in the same layer");
                        for(auto prev:tiles)
                            require(tile.w!=prev.w || tile.x>=prev.x+prev.z || prev.x>=tile.x+tile.z ||
                                    tile.y>=prev.y+prev.z || prev.y>=tile.y+tile.z,
                                    "No two fleet lights may write the same depth texel");
                        tiles.push_back(tile);
                    }
                    require(tiles.size()==34,"All 18 cube faces and 16 truck beams get shadow maps");
                }
                const auto circuit=truck.engine->circuit().getStatus();
                float current=0;
                for(size_t i=0;i<truck.bulbs.size();++i) {
                    const auto& bulb=truck.bulbs[i];
                    const auto& load=circuit.devices.at(bulb.device);
                    current+=bulb.current_A;
                    require(load.current_A<0 && load.voltage_V<truck.volts && load.switchedOn &&
                            bulb.light>.5f && beams[i].headlight==(i<2) &&
                            (i<2 ? beams[i].axis.x<-.8f : beams[i].axis.x>.8f),
                            "Each lit lens needs loaded copper, an individual filament and outward beam");
                    const auto& beam=beams[i];
                    const auto tile=beam.shadowTile;
                    const auto matrix=beam.shadowMatrix();
                    auto remote=beam;
                    remote.position={16000*u,-14000*u,500*u};
                    const auto relative=MatrixToFloatV(beam.shadowMatrix(true));
                    const auto distant=MatrixToFloatV(remote.shadowMatrix(true));
                    for(int j=0;j<16;++j)
                        require(relative.v[j]==distant.v[j],"Local shadow projection must not depend on map origin");
                    auto depth=[&](float fraction) {
                        auto point=Vector3Add(beam.position,Vector3Scale(beam.axis,beam.reach*fraction));
                        // raymath's homogeneous vec4-by-matrix operation.
                        auto clip=QuaternionTransform({point.x,point.y,point.z,1},matrix);
                        require(clip.w>0 && std::abs(clip.x)+std::abs(clip.y)<.001f*clip.w,
                                "The reflector axis must pass through the centre of its shadow camera");
                        return .5f+.5f*clip.z/clip.w;
                    };
                    const float blocker=depth(.2f),receiver=depth(.8f);
                    require(blocker>0 && blocker<receiver && receiver<1 &&
                            tile.x>=0 && tile.x+tile.z<=1024 && tile.y>=0 && tile.y+tile.z<=1024 &&
                            tile.z==(i<2 ? 512.f : 256.f) && tile.w==1,
                            "Closer occluders must shadow farther receivers inside a valid atlas tile");
                    for(size_t j=0;j<i;++j) {
                        const auto other=beams[j].shadowTile;
                        require(tile.x>=other.x+other.z || other.x>=tile.x+tile.z ||
                                tile.y>=other.y+other.z || other.y>=tile.y+tile.z,
                                "Each shadow map must have its own atlas region");
                        require(bulb.device!=truck.bulbs[j].device &&
                                Vector3Distance(beams[i].position,beams[j].position)>.1f*u,
                                "Lights must not share a terminal pair or a shadow origin");
                    }
                }
                require(std::abs(current-truck.amps)<.05f,"Lamp current must balance the battery with engine off");
                Car::Controls crank;
                crank.start=true;
                crank.clutch=true;
                crank.shift=1;
                scene->advanceTruck(.04f,crank);
                require(truck.bulbs[0].light<runningLight*.9f && truck.bulbs[4].current_A==0 &&
                        truck.bulbs[6].current_A==0,"Cranking should dim headlights; neutral and pedal release open rear circuits");
                scene->parkTruck();
                const auto parkedTime=truck.time;
                scene->advanceUncontrolled(.02f);
                scene->build(state);
                require(!truck.driving && truck.time>parkedTime && truck.lights && truck.ignition &&
                        truck.bulbs.front().light>0 && !truckBeams().empty(),
                        "Leaving the cab must not open the ignition or headlight circuits");
                truck.coasting=false;
                scene->build(state);
                scene->build(state);
                require(!truckBeams().empty(),"Reusing a parked truck mesh must not drop its beams");
                {
                    const auto savedEye=scene->observerPosition();
                    const auto savedPower=state.hangarLampLight;
                    state.hangarLampLight=1;
                    const auto distantLantern=[&] {
                        return std::ranges::any_of(lighting.unshadowed,[](const auto& rig){
                            return rig.lantern && rig.count==1 && rig.shadowStrength==0 && rig.faces[0].color.x>0;
                        });
                    };
                    scene->setObserver({0,0,72*u});
                    scene->build(state);
                    require(std::abs(lighting.lampShadow-.5f)<.001f,"Fade workshop shadows before dropping the pass");
                    scene->setObserver(Vector3Add(scene->boatPosition(),{0,0,110*u}));
                    scene->build(state);
                    checkLantern();
                    require(lighting.vehicles.front().shadowStrength>0 && lighting.vehicles.front().shadowStrength<1,
                            "Lantern shadows fade independently of lamp power");
                    scene->setObserver({0,0,315*u});
                    scene->build(state);
                    require(lighting.lamp.color.x>0 && !lighting.lampShadow && scene->getPropellerVertices().empty() &&
                            distantLantern() && lighting.vehicleLayerCount()==1 && !truckBeams().empty(),
                            "Only the truck still casts shadows; the workshop and launch stay lit");
                    scene->setObserver(Vector3Add(scene->boatPosition(),{0,0,475*u}));
                    scene->build(state);
                    require(distantLantern() && lighting.lamp.color.x==0,"The boat light outlasts the workshop light");
                    scene->setObserver(Vector3Add(scene->boatPosition(),{0,0,490*u}));
                    scene->build(state);
                    require(!distantLantern() && std::ranges::none_of(lighting.vehicles,[](const auto& rig){return rig.lantern;}),
                            "Cull launch lanterns beyond 480 m");
                    scene->setObserver(Vector3Add(scene->truckPosition(),{0,0,450*u}));
                    scene->build(state);
                    require(std::ranges::any_of(lighting.vehicles,[](const auto& rig){
                                return !rig.lantern && std::abs(rig.shadowStrength-.5f)<.001f;
                            }),"Truck shadows fade before the billboard transition");
                    scene->setObserver(Vector3Add(scene->truckPosition(),{0,0,1990*u}));
                    scene->build(state);
                    require(!lighting.vehicleLayerCount() && !scene->activeTruckVisible() &&
                            std::ranges::any_of(lighting.unshadowed,[](const auto& rig){
                                return !rig.lantern && rig.faces[0].headlight && rig.faces[0].color.x>0;
                            }),"A truck billboard lights the road without shadow passes");
                    scene->setObserver(Vector3Add(scene->truckPosition(),{0,0,2010*u}));
                    scene->build(state);
                    require(truckBeams().empty() && lighting.unshadowed.empty(),
                            "Cull truck beams beyond four times mesh range");
                    state.hangarLampLight=savedPower;
                    scene->setObserver(savedEye);
                    scene->build(state);
                }
                scene->takeControl(Target::truck);
                truck.engine->circuit().setBatteryCharge(0);
                Car::Controls cut;
                cut.stop=true;
                for(int i=0;i<14;++i) scene->advanceTruck(.02f,cut);
                scene->build(state);
                require(truckBeams().empty() && truck.bulbs[0].current_A==0,"No headlights on a depleted battery without generation");
                truck.engine->circuit().setBatteryCharge(initialCharge);
                scene->truck.park();
                truck.driving=true;
                const auto weather=scene->getWeather();
                auto crosswind=weather;
                crosswind.windEast_m_s=0;
                crosswind.windNorth_m_s=2;
                scene->setWeather(crosswind);
                for(int i=0;i<75;++i) scene->advanceTruck(.02f,{.start=i<55});
                const auto& smoking=scene->build(state);
                require(truck.tailpipeFlow[0]>0 && truck.tailpipeFlow[1]>0,
                        "Both silencers must pass exhaust at idle");
                const auto tilt=MatrixMultiply(MatrixRotateX(truck.body.roll),MatrixRotateY(-truck.body.pitch));
                const auto inverse=MatrixTranspose(MatrixMultiply(tilt,MatrixRotateZ(truck.heading)));
                for(float side:{-1.f,1.f}) {
                    size_t count=0;
                    Vector3 rimCentre{};
                    bool tail=false;
                    for(auto k=scene->getDustVertexStart();k<scene->getGlassVertexStart();++k) {
                        const auto& v=smoking[k];
                        const auto p=Vector3Transform(Vector3Scale(Vector3Subtract(v.position,scene->truckPosition()),1/u),inverse);
                        const auto offset=Vector3Subtract(p,{Car::pipeEnd,.486f*side,.506f});
                        if(std::abs(offset.x)>.8f || offset.y<-.75f || offset.y>.15f || std::abs(offset.z)>.5f ||
                           std::abs(v.material.z-v.material.x-.04f)>.0001f) continue;
                        // The crosswind tilts the opening ring. Its centre,
                        // not each vertex, must coincide with the outlet.
                        if(count<48 && count%6==0) {
                            rimCentre=Vector3Add(rimCentre,Vector3Scale(offset,1.f/8));
                            require(std::abs(Vector3Length(offset)-.0248f)<.001f && v.material.w>0 && v.material.w<1,
                                    "The first ring must fit inside the pipe and emit translucent smoke");
                        }
                        if(offset.x<-.3f && offset.y<-.2f && v.material.w<.01f) tail=true;
                        ++count;
                    }
                    require(Vector3Length(rimCentre)<.001f && tail && count>=48 && count%48==0,
                            "Each pipe needs connected eight-sided translucent rings, fading aft in the wind");
                }
                scene->setWeather(weather);
                scene->truck.park();
                scene->build(state);
                scene->selectScenery(eye,{});
                require(scene->instances()[EngineScene::detailedHouse].empty() &&
                        scene->getGlassVertexStart()==scene->getSortedGlassStart() &&
                        !scene->rainSurfaceAt(40,0).water,
                        "No artificial wharf or canal while waiting for the map");
                const auto nearCount=scene->getMeshVertexCount();
                const Vector3 above{0,0,1200*u};
                scene->setObserver(above);
                // A fresh launch may first be seen outside its mesh range.
                scene->boat.install(std::filesystem::path(argv[1]) / "canal-launch.xml");
                scene->build(state);
                require(scene->getLighting().vehicles.empty(),"Cull distant vehicle shadow passes");
                scene->selectScenery(above,{});
                const auto& distant=scene->instances();
                require(distant[EngineScene::houseCard].empty() && distant[EngineScene::detailedHouse].empty() &&
                        distant[EngineScene::hangarCard].size()==1 && distant[EngineScene::truckCard].size()==1 &&
                        distant[EngineScene::boatCard].size()==1 && scene->getMeshVertexCount()==0 &&
                        scene->getPropellerVertices().empty(),"Switch directly from three actual meshes to unique cards");
                require(distant[EngineScene::boatCard].front().sizeTint.z>0 &&
                        distant[EngineScene::truckCard].front().sizeTint.z==0,"Per-instance lamp power on cards");
                for(const auto card:{EngineScene::truckCard,EngineScene::boatCard}) {
                    const auto& source=scene->cardSources()[card-EngineScene::hangarCard];
                    require(source && std::ranges::any_of(source->mesh,[](const auto& v){return v.material.w==-18;}),
                            "Each vehicle atlas source includes lamp glass even when captured unlit");
                }
                scene->boat.lantern=false;
                scene->truck.bulbs.front().light=.7f;
                scene->selectScenery(above,{});
                require(distant[EngineScene::boatCard].front().sizeTint.z==0 &&
                        distant[EngineScene::truckCard].front().sizeTint.z==.7f,
                        "Card lamps update even when the camera and atlas stay still");
                scene->truck.bulbs.front().light=0;
                scene->boat.lantern=true;
                const float parked=distant[EngineScene::truckCard].front().positionAngle.x;
                scene->truck.x+=4;
                scene->selectScenery(above,{});
                require(std::abs(distant[EngineScene::truckCard].front().positionAngle.x-parked-4*u)<.01f,
                        "A moving truck card updates without moving the observer");
                scene->truck.x-=4;
                scene->selectScenery(above,{});
                const auto hit=scene->pickFlightTarget(above,{0,0,-1});
                require(hit && hit->target==EngineScene::FlightTarget::hangar,"The baked hall is still clickable");
                view_settings::Scenery lodBudget;
                lodBudget.quality=.5f;
                scene->setObjectRanges(lodBudget);
                scene->selectScenery({lodBudget.buildingReach()*u+u,0,0},lodBudget);
                require(distant[EngineScene::hangarCard].empty(),"Configured building cutoff includes the hangar");
                scene->selectScenery({lodBudget.buildingReach()*u-u,0,0},lodBudget);
                require(distant[EngineScene::hangarCard].size()==1,"Retain the hall to the building range");
                scene->setObserver({0,0,540*u});
                scene->build(state);
                scene->selectScenery({0,0,540*u},lodBudget);
                require(distant[EngineScene::hangarCard].size()==1,"Mesh transition follows the building budget");
                scene->setObjectRanges({});
                scene->build(state);
                scene->selectScenery({0,0,540*u},{});
                require(distant[EngineScene::hangarCard].empty() && scene->workshopDetailed() &&
                        scene->getMeshVertexCount()<nearCount,"Keep the real shell below the normal mesh transition");
                scene->setObserver({});
                scene->build(state);
                const world::TileStreamPlanner planner;
                const auto dock = planner.streamTiles(scene->getGlobalLocation(), 0);
                scene->evictTerrainTiles(dock);
                require(scene->fadeStart()>16200*u && scene->fadeStart()<16800*u &&
                        std::abs(scene->cameraRadius()-1.2f*scene->fadeStart())<.01f*u &&
                        scene->cameraRadius()==2*scene->loadRadius(),
                        "Double the camera fade, not the Budapest detail atlas");
                auto shore=std::make_shared<world::MapTile>();
                shore->key=dock[1];
                world::MapWindow harbor{};
                harbor[world::MapTile::slot(shore->key)]=shore;
                scene->setMapWindow(harbor);
                scene->build(state);
                scene->selectScenery({},{});
                require(!scene->rainSurfaceAt(28,0).water && !scene->rainSurfaceAt(65,0).water,
                        "A dry map must not be overwritten with a rectangular launch basin");
                // With a wider dry bank a straight extension would vanish
                // under the yard several metres short of the water.
                {
                    auto inlet=std::make_shared<world::MapTile>();
                    inlet->key=dock[1];
                    const auto edge=world::tileUv(inlet->key,scene->locationAt({38*u,0,0}));
                    for(int y=0;y<512;++y) for(int x=int(edge[0]*512);x<512;++x)
                        inlet->cover[y*512+x]=world::MapTile::water;
                    harbor[world::MapTile::slot(inlet->key)]=inlet;
                    scene->setMapWindow(harbor);
                    scene->build(state);
                    const auto approach=scene->truckSurface(29,0);
                    require(approach.paved && !approach.waterDepth &&
                            approach.height>scene->rainSurfaceAt(29,8).height_m &&
                            scene->rainSurfaceAt(52,0).water,
                            "Slipway spans a dry bank without regrading the adjacent shore");
                }
                auto river=std::make_shared<world::MapTile>();
                river->key=dock[1];
                const auto bank=world::tileUv(river->key,scene->locationAt({18*u,0,0}));
                for(int y=0;y<512;++y) for(int x=int(bank[0]*512);x<512;++x)
                    river->cover[y*512+x]=world::MapTile::water;
                harbor[world::MapTile::slot(river->key)]=river;
                scene->setMapWindow(harbor);
                const auto& dockMesh=scene->build(state);
                {
                    const auto hall=hangar::hall(state.model,state.propellerDiameter_m);
                    const float toe=hall.fore_m+hall.slipRun_m;
                    using Base=hangar::Footings;
                    std::array<int,3> piles{};
                    bool frontPlanks=false,rearPlanks=false,foundation=false;
                    for(const auto& v:dockMesh) {
                        const auto p=Vector3Scale(v.position,1/u);
                        const auto m=v.material;
                        if(m.x==.34f && m.y==.30f && m.z==.26f && p.z<hall.yardHeight_m() &&
                           std::abs(p.x-hall.fore_m)<.001f && std::abs(p.y-hall.halfWidth_m)<.001f)
                            foundation=true;
                        if(m.x==.36f && m.y==.25f && m.z==.16f && p.z<hall.yardHeight_m()) {
                            for(int i=0;i<Base::bays;++i) for(size_t j=0;j<Base::rows.size();++j)
                                if(std::hypot(p.x-hall.fore_m-Base::run(i),p.y-Base::rows[j])<.17f)
                                    piles[j]|=1<<i;
                        }
                        if((m.w==-2 || m.w==-3) && v.normal.z>.9f && std::abs(p.y)<.001f &&
                           m.x>.36f && m.x<.45f && m.z>.17f && m.z<.25f) {
                            frontPlanks|=p.x>hall.fore_m && p.x<toe;
                            rearPlanks|=p.x<hall.aft_m && p.x>hall.aft_m-hall.entryRun_m;
                        }
                    }
                    require(foundation && frontPlanks && rearPlanks &&
                            std::ranges::all_of(piles,[](int row){return row==(1<<Base::bays)-1;}),
                            "Grounded plinth, full rows of timber piles and matching caulked decks at both doors");
                    const auto water=scene->rainSurfaceAt(toe,0);
                    require(water.water && std::ranges::any_of(dockMesh,[&](const auto& v) {
                        return std::abs(v.position.x/u-toe)<.001f &&
                               std::abs(v.position.y/u-hall.rampHalfWidth_m)<.001f &&
                               v.normal.z>.9f && v.position.z/u<water.height_m-1.49f;
                    }),"The extended slipway has a submerged deck beyond the old end");
                    const auto upper=scene->truckSurface(19,0);
                    require(upper.paved && upper.waterDepth==0 &&
                            std::abs(upper.height-scene->rainSurfaceAt(19,0).height_m)<.001f,
                            "Dry slipway planks support tires and shelter the water underneath");
                }
                require(!scene->terrainVertices().empty() && !scene->terrainCalibrated() &&
                        scene->rainSurfaceAt(28,0).water && scene->rainSurfaceAt(120,0).water &&
                        !scene->rainSurfaceAt(-35,0).water && !scene->rainSurfaceAt(19,0).water,
                        "Provisional water extends through the former wharf but the upper ramp is dry");
                scene->setTerrainTile({dock.front(),2,{-32768,-9999,world::missingElevation,32767}});
                scene->build(state);
                require(!scene->terrainCalibrated() && std::isfinite(scene->terrainHeightAt({})),
                        "A missing dock measurement must not poison the reference height");
                scene->setTerrainTile({dock.front(), 2, {100,100,100,100}});
                scene->build(state);
                // The dock is still inside the coarse mesh after the
                // flight, but its surveyed tile will have been evicted.
                const auto base=scene->terrainHeightAt({});
                {
                    auto& car=scene->truck;
                    car.driving=true;
                    car.x=120;
                    car.y=210;
                    const auto bed=scene->truckSurface(car.x,car.y);
                    car.settle(bed.height+bed.waterDepth-.35f);
                    car.speed=1;
                    scene->advanceTruck(.02f,{});
                    const auto& crossing=scene->build(state);
                    auto first=crossing.begin()+scene->getGlassVertexStart();
                    auto last=crossing.begin()+scene->getSortedGlassStart();
                    require(car.water && car.displaced_m3>0 && first<last &&
                            std::all_of(first,last,[&](auto& v){
                                return v.material.w==-5 && Vector3Distance(v.position,scene->truckPosition())<11*u;
                            }),"Fording must render the shared wake mesh at the truck, without the launch offset");
                    car.park();
                }
                {
                    auto& tug=scene->truck;
                    auto& hull=scene->boat;
                    const float x=hull.x,y=hull.y,heading=hull.heading;
                    tug.x=2;
                    tug.y=210;
                    tug.heading=3.14159265f;
                    tug.board();
                    tug.settle(scene->truckSurface(tug.x,tug.y).height);
                    hull.x=12;
                    hull.y=tug.y;
                    hull.heading=tug.heading;
                    scene->setObserver(scene->boatPosition());
                    scene->build(state);
                    const auto aboveHull=Vector3Add(scene->boatPosition(),{0,0,6*u});
                    require(scene->pickLaunchTarget(aboveHull,{0,0,-1}) &&
                            !scene->pickWinchAnchor(aboveHull,{0,0,-1}),
                            "Clicking a visible hull cannot bypass the 20 m cable limit");
                    require(std::ranges::none_of(scene->winchTargets(),[](const auto& a) {
                        return a.anchor.kind==Winch::Kind::boat;
                    }),"Do not offer boat anchors beyond the 20 m fairlead reach");
                    tug.x=8;
                    tug.settle(scene->truckSurface(tug.x,tug.y).height);
                    const auto hooks=scene->winchTargets();
                    const auto bow=std::ranges::find_if(hooks,[](const auto& a) {
                        return a.anchor.kind==Winch::Kind::boat && a.anchor.point.x>0;
                    });
                    require(bow!=hooks.end() && scene->connectWinch(bow->anchor),"Pick the bow without boarding");
                    auto scout=Vector3Add(scene->boatPosition(),{0,0,510*u});
                    const float tugTime=tug.time, hullTime=hull.time;
                    scene->advanceUncontrolled(.04f,&scout);
                    require(tug.time==tugTime && hull.time==hullTime && tug.winch.connected(),
                            "Freeze the tow beyond vehicle mesh range");
                    for(int i=0;i<100;++i) scene->advanceTruck(.016f,{.winch=1});
                    std::cout<<"Winch launch: "<<12-hull.x<<" m, "<<tug.winch.tension<<" N"<<std::endl;
                    require(!hull.aboard && hull.tow && hull.x<11.98f && tug.winch.connected(),
                            "Recovery must pull an uncrewed launch through the water");
                    scene->takeControl(Target::boat);
                    const auto truckClock=tug.time;
                    scene->advanceUncontrolled(.016f);
                    scene->advanceLaunch(.016f,{});
                    require(tug.winch.connected() && hull.tow && hull.aboard && !tug.driving &&
                            std::abs(tug.time-truckClock-.016f)<.003f,
                            "Switching into the target preserves the tow and advances the pair only once");
                    scene->takeControl(Target::truck);
                    scene->disconnectWinch();
                    require(!hull.tow && hull.adrift && !tug.winch.connected(),"Releasing the line frees the launch");
                    const auto releaseTime=hull.time;
                    scene->setObserver(scout);
                    scene->advanceUncontrolled(.02f);
                    require(hull.time==releaseTime,"A distant drifting launch freezes");
                    scene->setObserver({});
                    scene->advanceUncontrolled(.02f);
                    require(hull.time>releaseTime && !hull.aboard,"Uncrewed hull and water keep stepping");
                    hull.moor();
                    tug.park();
                    hull.x=x; hull.y=y; hull.heading=heading;
                }
                {
                    auto port=std::make_unique<EngineScene>();
                    const auto drawing=std::filesystem::path(argv[1])/"canal-launch.xml";
                    port->boat.install(drawing);
                    port->truck.install(drawing.parent_path()/"danube-t4.xml");
                    port->build(state);
                    auto& b=port->boat;
                    const auto& berth=b.rig.mooring;
                    require(berth.state==workshop::BoatRig::Rope::State::holding &&
                            berth.line.connected() && berth.line.target.kind==Winch::Kind::post &&
                            length(berth.tip-berth.goal)<.001f && berth.line.paid<1.5f,
                            "Hangar launch starts made fast even without map tiles");
                    port->evictTerrainTiles(dock);
                    port->setTerrainTile({dock.front(),2,{100,100,100,100}});
                    auto reach=std::make_shared<world::MapTile>(*river);
                    reach->finishWater(false);
                    world::MapWindow window{};
                    window[world::MapTile::slot(reach->key)]=reach;
                    port->setMapWindow(window);
                    port->build(state);
                    const auto hall=hangar::hall(state.model,state.propellerDiameter_m);
                    const auto checkBerth=[&] {
                        const auto center=Vector3Scale(port->boatPosition(),1.f/u);
                        require(b.nearDock() && port->berthBearing().distance_m<.001f &&
                                port->waterDepthAt(port->boatPosition())>.5f &&
                                !hall.rampFootprint(center.x,center.y,1) &&
                                !hall.rampFootprint(berth.goal.x,berth.goal.y,.15f) &&
                                port->waterDepthAt({berth.goal.x*u,berth.goal.y*u,0})>.2f &&
                                berth.line.connected() && berth.line.paid<1.5f,
                                "Launch and mooring pile occupy nearby open water clear of the slipway");
                    };
                    checkBerth();
                    const auto initial=port->boatPosition();
                    port->setTerrainLod(1);
                    port->build(state);
                    require(berth.line.connected() && port->launchVisible() &&
                            Vector2Distance({initial.x,initial.y},{port->boatPosition().x,port->boatPosition().y})<.001f,
                            "A simplified shoreline cannot evict the moored launch");
                    port->setTerrainLod(0);
                    port->build(state);
                    checkBerth();
                    auto dry=std::make_shared<world::MapTile>();
                    dry->key=river->key;
                    dry->finishWater(false);
                    window[world::MapTile::slot(dry->key)]=dry;
                    port->setMapWindow(window);
                    port->build(state);
                    port->takeControl(Target::boat);
                    require(!port->launchVisible() && !berth.deployed() && !b.aboard,
                            "No launch or mooring on a surveyed dry bank");
                    // Move the bank past the original berth and retain only
                    // the south side. The whole boat and its pile must move.
                    auto cove=std::make_shared<world::MapTile>();
                    cove->key=river->key;
                    const auto corner=world::tileUv(cove->key,port->locationAt({45*u,-14*u,0}));
                    for(int j=int(corner[1]*512);j<512;++j)
                        for(int i=int(corner[0]*512);i<512;++i) cove->cover[j*512+i]=world::MapTile::water;
                    cove->finishWater(false);
                    window[world::MapTile::slot(cove->key)]=cove;
                    port->setMapWindow(window);
                    port->build(state);
                    checkBerth();
                    require(port->boatPosition().x>initial.x+10*u && b.y<-10 &&
                            port->waterDepthAt(initial)==0,"Adapt to a different shoreline, not a fixed dock offset");
                    window[world::MapTile::slot(reach->key)]=reach;
                    port->setMapWindow(window);
                    port->build(state);
                    checkBerth();
                    port->takeControl(Target::boat);
                    require(std::abs(berth.tip.z-port->boatPosition().z/u-.87f)<.05f &&
                            length(berth.line.origin+berth.line.nodes.back()-berth.tip)<.001f,
                            "Initial rope and pile follow the loaded waterline");
                    const float tied=berth.line.paid;
                    port->advanceLaunch(.016f,{.mooring=-1});
                    require(berth.line.paid>tied && !b.rig.anchor.deployed() && !b.rig.winch.connected(),
                            "Helm can ease the initial mooring without activating other lines");
                    require(port->canMoor() && port->toggleMooring() && !berth.deployed(),
                            "Cast off the working starter line with the normal mooring control");
                    port->takeControl(Target::hangar);
                    port->build(state);
                    port->takeControl(Target::boat);
                    require(!berth.deployed() && port->canMoor() && port->toggleMooring() &&
                            port->toggleMooring() && !berth.deployed(),
                            "Reboarding leaves the boat free and the hangar pile available for reuse");
                    const float datum=port->boatPosition().x/u-b.x;
                    b.x=24-datum; b.y=60; b.heading=0;
                    port->setObserver(port->boatPosition());
                    port->build(state);
                    require(!port->canMoor(),"No posts along uninhabited stretches of river");
                    auto village=std::make_shared<world::MapTile>(*reach);
                    const auto home=world::tileUv(village->key,port->locationAt({6*u,60*u,0}));
                    village->buildings.push_back({float(home[0]),float(home[1]),.003f,.002f,0,6});
                    window[world::MapTile::slot(village->key)]=village;
                    port->setMapWindow(window,fullFootprints(*village));
                    port->build(state);
                    const auto find=[](const auto& items,Winch::Kind kind) {
                        return std::ranges::find_if(items,[&](const auto& t){return t.anchor.kind==kind;});
                    };
                    const auto targets=port->winchTargets();
                    const auto pile=find(targets,Winch::Kind::post);
                    require(pile!=targets.end() && port->connectWinch(pile->anchor) &&
                            port->toggleMooring() && port->toggleAnchor(),"A riverside home supplies a post for both lines");
                    for(int i=0;i<60;++i) port->advanceLaunch(.016f,{.winch=1});
                    require(b.rig.winch.paid>0 && b.rig.winch.current>0 && b.rig.chargeAh<65 &&
                            b.rig.anchor.deployed() && b.rig.mooring.deployed(),"Three independent lines on one launch");
                    for(int i=0;i<200 && !b.rig.anchor.adjustable();++i) port->advanceLaunch(.016f,{});
                    const float rode=b.rig.anchor.line.paid;
                    port->advanceLaunch(.016f,{.anchor=-1});
                    require(b.rig.anchor.line.paid>rode && b.rig.mooring.deployed() && b.rig.winch.connected(),
                            "Manual anchor payout preserves both other lines");
                    port->disconnectWinch();
                    {
                        port->advanceLaunch(.016f,{.mooring=-1});
                        const auto anchor=b.rig.anchor,mooring=b.rig.mooring;
                        const auto nearEye=port->boatPosition();
                        const float waterline=nearEye.z/u-b.originHeight();
                        const auto farEye=Vector3Add(nearEye,{0,0,900*u});
                        port->takeControl(Target::hangar);
                        port->setObserver(farEye);
                        port->build(state);
                        port->selectScenery(farEye,{});
                        port->advanceUncontrolled(.1f);
                        require(!port->launchVisible() && port->instances()[EngineScene::boatCard].size()==1 &&
                                b.rig.anchor.line.paid==anchor.line.paid && berth.line.paid==mooring.line.paid,
                                "The boat billboard suspends both lines without winding them in");
                        // Evict the local relief, then publish a different elevation
                        // at the same chart position before the first physics tick.
                        port->evictTerrainTiles({});
                        port->evictTerrainTiles(dock);
                        port->setTerrainTile({dock.front(),2,{124,124,124,124}});
                        port->setObserver(nearEye);
                        port->build(state);
                        const auto rise=[&]{return port->boatPosition().z/u-b.originHeight()-waterline;};
                        require(port->launchVisible() && rise()>12,"Return to a raised local water surface");
                        const auto preserved=[&](const auto& now,const auto& before) {
                            const Winch::Vec3 shift{0,0,rise()};
                            return now.state==before.state && now.line.connected() &&
                                   now.line.paid==before.line.paid && now.stop==before.stop &&
                                   length(now.tip-before.tip-shift)<.01f &&
                                   length(now.goal-before.goal-shift)<.01f &&
                                   length(now.line.target.point-before.line.target.point-shift)<.01f &&
                                   length(now.line.origin-before.line.origin-shift)<.01f;
                        };
                        require(preserved(b.rig.anchor,anchor) && preserved(berth,mooring),
                                "The first mesh frame restores both attachments before drawing their cables");
                        port->advanceUncontrolled(.016f);
                        require(preserved(b.rig.anchor,anchor) && preserved(berth,mooring),
                                "Streaming terrain must not snap or reset either belayed rope on return");
                        // This time wake physics first, with water coverage
                        // still resident but no elevation mesh yet.
                        port->setObserver(farEye);
                        port->build(state);
                        port->evictTerrainTiles({});
                        port->setObserver(nearEye);
                        port->advanceUncontrolled(.016f);
                        require(preserved(b.rig.anchor,anchor) && preserved(berth,mooring),
                                "Physics can wake before the first mesh without breaking either rope");
                        port->evictTerrainTiles(dock);
                        port->setTerrainTile({dock.front(),2,{100,100,100,100}});
                        port->build(state);
                        require(std::abs(rise())<.01f && preserved(b.rig.anchor,anchor) && preserved(berth,mooring),
                                "Repeated returns do not accumulate drift at the anchor or pile");
                        port->takeControl(Target::boat);
                    }
                    require(port->toggleMooring() && !b.rig.mooring.deployed() && b.rig.anchor.deployed(),
                            "Casting off does not affect the anchor");
                    const auto p=Vector3Add(port->boatPosition(),{11*u,0,4*u});
                    require(port->spawnBoat(p,0,drawing) && port->boat.predictiveInstalled(),
                            "Spawn a second predictive launch over open water");
                    port->build(state);
                    require(!port->boat.rig.mooring.deployed(),"An open-water launch has no starter line");
                    const auto& lamps=port->getLighting().vehicles;
                    require(lamps.size()==2 && lamps[0].lantern && lamps[1].lantern &&
                            lamps[0].count==6 && lamps[1].count==6 &&
                            Vector3Distance(lamps[0].center,lamps[1].center)>9*u &&
                            lamps[0].layer()==lamps[1].layer(),
                            "Both launches keep six shadow faces at their own lanterns");
                    for(size_t j=0;j<6;++j) {
                        const auto& a=lamps[0].faces[j];
                        const auto& b2=lamps[1].faces[j];
                        require(a.color.x==b2.color.x && a.reach==b2.reach &&
                                a.shadowTile.z==256 && b2.shadowTile.z==256 &&
                                a.shadowTile.y+256<=512 && b2.shadowTile.y>=512 && b2.shadowTile.y+256<=1024,
                                "Parked and controlled lanterns have equal, non-overlapping shadow tiles");
                    }
                    const auto eyes=port->winchTargets();
                    require(std::ranges::count_if(eyes,[](const auto& t){return t.anchor.kind==Winch::Kind::boat;})==6,
                            "Each other launch exposes a bow, stern and four side eyes");
                    require(port->connectWinch(find(eyes,Winch::Kind::boat)->anchor),"Launch to launch tow");
                    port->advanceLaunch(.02f,{.winch=1,.lamp=true});
                    port->takeControl(Target::boat,0);
                    require(b.tow && b.rig.anchor.deployed() && b.lantern,"Winch and anchor survive a launch swap");
                    port->build(state);
                    require(lamps.size()==1 && lamps.front().lantern && lamps.front().count==6,
                            "Switching one lantern off removes only its shadow faces");
                    port->advanceLaunch(.016f,{});
                    port->setObserver({0,0,900*u});
                    port->build(state);
                    port->selectScenery({0,0,900*u},{});
                    const auto& cards=port->instances()[EngineScene::boatCard];
                    require(cards.size()==2 && cards.front().sizeTint.z>0 && cards.back().sizeTint.z==0,
                            "Boats sharing an atlas retain independent lanterns");
                    port->takeControl(Target::boat,1);
                    port->disconnectWinch();
                    port->truck.x=port->boatPosition().x/u-9;
                    port->truck.y=b.y;
                    port->truck.settle(port->boatPosition().z/u);
                    port->setObserver(port->boatPosition());
                    port->build(state);
                    const auto cars=port->winchTargets();
                    require(std::ranges::count_if(cars,[](const auto& t){return t.anchor.kind==Winch::Kind::truck;})==8,
                            "Boat can choose either bumper or any of the six side eyes on an upright truck");
                    const auto aboveTruck=Vector3Add(port->truckPosition(),{0,0,6*u});
                    const auto chassis=port->pickWinchAnchor(aboveTruck,{0,0,-1});
                    require(chassis && chassis->kind==Winch::Kind::truck && chassis->id==0 && chassis->point.x==0 &&
                            port->connectWinch(*chassis) && b.aboard && port->truck.incoming &&
                            port->truck.incoming->source.kind==Winch::Kind::boat && port->truck.incoming->source.id==1,
                            "Clicking the truck centre hooks the nearest side eye without leaving the second boat");
                    port->disconnectWinch();
                    require(!port->truck.incoming,"Detaching the boat winch frees the truck");
                    port->takeControl(Target::truck);
                    port->build(state);
                    const auto aboveBow=Vector3Add(port->boatPosition(),{2*u,0,6*u});
                    const auto cleat=port->pickWinchAnchor(aboveBow,{0,0,-1});
                    require(cleat && cleat->kind==Winch::Kind::boat && cleat->id==1 &&
                            length(cleat->point-workshop::BoatRig::eyes.front())<.001f &&
                            port->connectWinch(*cleat) && port->truck.driving && b.tow &&
                            b.tow->source.kind==Winch::Kind::truck && b.tow->source.id==0,
                            "The reverse click hooks the second boat's bow, not the nearer boat or the truck itself");
                    port->takeControl(Target::boat,1);
                    b.roll=3.14f;
                    b.x+=6;
                    b.yaw=.75f;
                    require(port->recoverBoat() && b.aboard && !b.tow && !port->truck.winch.connected() &&
                            !b.lantern && b.roll==0 && b.yaw==0 && b.heading==0 &&
                            std::hypot(b.x+datum-p.x/u,b.y-p.y/u)<.01f,
                            "Recover the same spawned boat upright at its launch point and free the towing truck");
                    port->takeControl(Target::boat,0);
                    require(b.rig.anchor.deployed() && port->recoverBoat() && b.nearDock() && b.aboard &&
                            !b.rig.anchor.deployed() && b.lantern,"Stock recovery stows the anchor at the home berth");
                    const auto nearBank=port->terrainFrame().toLocal(world::tileCoordinate(
                        river->key,double(int(bank[0]*512))/512.,bank[1]));
                    const float edgeX=nearBank.east_m-datum;
                    b.x=edgeX+3.6f;
                    b.y=210;
                    b.heading=PI;
                    b.speed=7;
                    for(int i=0;i<70;++i) port->advanceLaunch(.04f,{});
                    std::cout<<"Mapped beach: "<<edgeX-b.x<<" m inland at "<<b.groundSpeed()<<" m/s"<<std::endl;
                    require(!port->waitingForWater() && b.x<edgeX && b.aground &&
                            b.groundSpeed()<.15f && b.heave>.15f,
                            "The launch coasts over a mapped gentle bank, lifts onto its keel and comes to rest");
                    require(port->recoverBoat() && !b.aground && b.nearDock() && b.groundSpeed()==0 &&
                            !b.ignition && b.heave==0 && b.pitch==0 && !port->waitingForWater(),
                            "Home refloats a beached launch without starting the motor or leaving the helm");
                    // Same shoreline and approach speed, but now the DEM
                    // rises steeply westward into the bank.
                    b.x=edgeX+2.2f;
                    b.y=210;
                    b.heading=PI;
                    const auto cliff=world::tileFor(port->locationAt(port->boatPosition()),15);
                    port->setTerrainTile({cliff,2,{700,100,700,100}});
                    port->setObserver(port->boatPosition());
                    port->build(state);
                    const auto height=[&](float dx) {
                        return port->terrainHeightAt({(edgeX+datum+dx)*u,b.y*u,0})/u;
                    };
                    require(height(-1)-height(1)>.8f,"Steep bank fixture needs a rising shore");
                    b.speed=7;
                    for(int i=0;i<8;++i) port->advanceLaunch(.04f,{});
                    require(b.x>=edgeX+2 && b.speed<1 && std::abs(b.heave)<1,
                            "A steep bank must still arrest forward travel without throwing the launch");
                }
                scene->boat.board();
                scene->boat.x=120;
                scene->boat.y=210;
                scene->boat.speed=2;
                scene->advanceLaunch(.04f,{});
                scene->setObserver(scene->boatPosition());
                const auto& sailing=scene->build(state);
                checkLantern();
                scene->setObserver({});
                auto wake=sailing.begin()+scene->getGlassVertexStart();
                auto wakeEnd=sailing.begin()+scene->getSortedGlassStart();
                require(scene->boat.x>120 && scene->boat.y>210 && !scene->waitingForWater() &&
                        wake<wakeEnd && std::all_of(wake,wakeEnd,[&](auto& v){
                            return v.material.w==-5 && Vector3Distance(v.position,scene->boatPosition())<12*u;
                        }),"Open river travel and wake must not hit the old canal limits");
                {
                    // A ramp in the disturbance must give one continuous
                    // slope across both triangles and the adjacent cell.
                    auto& patch=scene->boat.water;
                    auto saved=patch;
                    using Water=workshop::CanalWater;
                    constexpr int mid=Water::side/2;
                    patch.follow(0,0);
                    // Opposite displacements in alternating columns have
                    // energy in the solver but no resolvable visual wave.
                    for(int j=-5;j<=5;++j) for(int i=-5;i<=5;++i)
                        patch.displace(i*Water::dx,j*Water::dx,(i%2 ? -.02f : .02f)*Water::dx*Water::dx);
                    require(patch.disturbanceCell(mid,mid).height>.009f,"Missing grid-scale disturbance");
                    scene->build(state);
                    for(int j=-3;j<=3;++j) for(int i=-3;i<=3;++i)
                        require(std::abs(scene->wakeHeights()[(mid+j)*Water::side+mid+i])<1e-7f,
                                "Alternating CFD columns must not reach geometry or reflection normals");
                    patch=saved;
                    patch.follow(0,0);
                    // Leave room for deposition, the alternating-cell
                    // filter and the spline stencil beyond the second cell.
                    for(int j=-5;j<=5;++j) for(int i=-5;i<=5;++i)
                        patch.displace(i*Water::dx,j*Water::dx,
                                       (.08f*i-.04f*j)*Water::dx*Water::dx*Water::dx);
                    const auto& ramp=scene->build(state);
                    const auto start=scene->getGlassVertexStart()+6*(mid*(Water::side-1)+mid);
                    require(scene->getSortedGlassStart()>=start+12,"Missing wake triangles");
                    for(int k=0;k<12;++k) {
                        const auto m=ramp[start+k].material;
                        require(std::abs(m.x+.08f)<1e-5f && std::abs(m.y-.04f)<1e-5f && m.z==0,
                                "Reflect a smooth wake gradient without inventing foam");
                    }
                    patch=std::move(saved);
                }
                {
                    const auto edge=scene->terrainFrame().toLocal(world::tileCoordinate(
                        river->key,double(int(bank[0]*512))/512.,.5));
                    const float shoreline=float(edge.east_m)-18;
                    auto& boat=scene->boat;
                    const auto x=boat.x,y=boat.y,heading=boat.heading;
                    boat.x=shoreline+.93f;
                    boat.y=float(edge.north_m);
                    boat.heading=1.57079633f;
                    boat.speed=3;
                    boat.yaw=0;
                    boat.sway=1.5f;
                    scene->advanceLaunch(.04f,{});
                    require(!scene->waitingForWater() && boat.y>edge.north_m+.05 &&
                            boat.x>=shoreline+.91f && boat.speed>1 && std::abs(boat.sway)<.15f,
                            "A launch must keep moving along a mapped bank without rebounding through it");
                    const auto contact=boat.x;
                    boat.sway=-1;
                    scene->advanceLaunch(.04f,{});
                    require(boat.x>contact,"The launch must be free to turn away from the bank");
                    // Wooded banks may put the outer roots of water-tolerant
                    // trees within reach of the hull, but never plant offshore.
                    auto bankTrees=std::make_shared<world::MapTile>(*river);
                    const int column=int(bank[0]*512)-1;
                    require(column>=0,"Shoreline fixture must include the last dry column");
                    for(int j=0;j<512;++j) bankTrees->cover[j*512+column]=world::MapTile::trees;
                    auto wooded=harbor;
                    wooded[world::MapTile::slot(river->key)]=bankTrees;
                    scene->setMapWindow(wooded);
                    scene->build(state);
                    scene->selectScenery({},{});
                    bool brushed=false;
                    for(int i=EngineScene::solidTree;i<=EngineScene::treeCard && !brushed;++i) {
                        for(const auto& tree:scene->instances()[i]) {
                            const auto species=foliage::speciesOf(int(tree.sizeTint.w));
                            if(species!=foliage::willow && species!=foliage::alder) continue;
                            const auto p=tree.positionAngle;
                            const auto uv=world::tileUv(river->key,scene->locationAt({p.x,p.y,p.z}));
                            const auto bankPoint=scene->terrainFrame().toLocal(world::tileCoordinate(
                                river->key,(column+1)/512.,uv[1]));
                            const float gap=float(bankPoint.east_m)-p.x/u;
                            if(gap<0 || gap>.07f*tree.sizeTint.x/u || std::abs(p.y)<40*u) continue;
                            boat.x=float(bankPoint.east_m)-18+.96f;
                            boat.y=p.y/u;
                            boat.speed=boat.yaw=0;
                            boat.heading=PI/2;
                            boat.sway=3;
                            scene->advanceLaunch(.04f,{});
                            brushed=std::ranges::any_of(scene->treeImpulses(),[&](Vector4 j) {
                                return j.x==p.x && j.y==p.y && j.z<0;
                            });
                            if(brushed) break;
                        }
                    }
                    require(brushed,"A sideways hull impact should shake a riverside tree");
                    scene->setMapWindow(harbor);
                    scene->build(state);
                    scene->advanceLeaves(.25f,{},{});
                    boat.x=x;
                    boat.y=y;
                    boat.heading=heading;
                    boat.speed=2;
                    boat.sway=boat.yaw=0;
                }
                harbor[world::MapTile::slot(shore->key)]=shore;
                scene->setMapWindow(harbor);
                // A fully dry map has no shoreline gradient. It must still
                // supply real ground support, not the open-water fallback.
                for(int i=0;i<60;++i) scene->advanceLaunch(.04f,{.paddle=true});
                require(scene->boat.onLand && scene->boat.aground && scene->boat.load.wet==0 &&
                        !scene->boat.rowing.visible && scene->boat.groundSpeed()<.1f &&
                        !scene->waitingForWater(),"The hull settles on dry land without rowing or propeller loads");
                const auto stop=scene->boat.y;
                scene->setMapWindow({});
                scene->advanceLaunch(.04f,{});
                require(scene->boat.y==stop && scene->waitingForWater(),"Wait for unloaded shoreline data");
                Vector3 detached=scene->boatPosition();
                scene->boat.speed=2;
                scene->observeLaunch(.04f,detached);
                require(scene->boat.aboard && scene->boat.y==stop && scene->boat.speed==2,
                        "A detached camera without shoreline coverage must leave the launch in place");
                {
                    // Power across a z13 boundary with the bow in the
                    // neighbouring tile and the stern still in the first.
                    auto next=std::make_shared<world::MapTile>();
                    next->key=river->key;
                    ++next->key.x;
                    std::ranges::fill(next->cover,world::MapTile::water);
                    world::MapWindow crossing{};
                    crossing[world::MapTile::slot(river->key)]=river;
                    crossing[world::MapTile::slot(next->key)]=next;
                    scene->setMapWindow(crossing);
                    const auto seam=scene->terrainFrame().toLocal(world::tileCoordinate(next->key,0,.5));
                    scene->boat.x=seam.east_m-18.08f;
                    scene->boat.y=seam.north_m;
                    scene->boat.heading=0;
                    scene->boat.speed=2;
                    scene->advanceLaunch(.08f,{.throttle=1,.pull=true,.paddle=true});
                    require(!scene->waitingForWater() && scene->boat.x>seam.east_m-18 &&
                            world::tileFor(scene->locationAt(scene->boatPosition()),13)==next->key,
                            "Tile boundaries must not act like walls across connected water");
                    scene->boat.heading=1.04719755f;
                }
                // Double the old flight and stay inside one fine tile so
                // the height sample doesn't interpolate its unloaded neighbour.
                constexpr float east=13000, north=8400;
                const Vector3 flight{east*u, north*u, 150*u};
                const auto moved = planner.streamTiles(scene->locationAt(flight), 0);
                require(moved.size() <= planner.settings().maxVisibleTiles && std::ranges::find(moved, dock.front()) == moved.end(),
                        "A long flight should replace the original window");
                scene->evictTerrainTiles(moved);
                require(scene->terrainTileCount() == 0 && scene->terrainCalibrated(),
                        "Evict the dock tile without losing its datum");
                scene->setTerrainTile({moved[1], 2, {130,130,130,130}});
                auto channel=std::make_shared<world::MapTile>();
                channel->key=moved[1];
                std::ranges::fill(channel->cover,world::MapTile::water);
                world::MapWindow openWater{};
                openWater[world::MapTile::slot(channel->key)]=channel;
                scene->setMapWindow(openWater);
                scene->setObserver(flight);
                {
                    auto bed=scene->truckSurface(east,north);
                    require(!bed.blocked && bed.waterDepth>1 && bed.nearWater && bed.gravel==1,
                            "Mapped open water must expose its submerged gravel bed, not a truck barrier");
                }
                scene->boat.x=east-18;
                scene->boat.y=north;
                scene->boat.speed=2;
                scene->advanceLaunch(.04f,{});
                scene->build(state);
                require(scene->workshopVisible() && !scene->workshopDetailed() && scene->boat.y>north &&
                        scene->getSortedGlassStart()>scene->getGlassVertexStart() &&
                        std::abs(scene->boatPosition().z-scene->terrainHeightAt(flight))<u,
                        "A distant launch rides the new water level while the dock remains inside the longer camera range");
                {
                    scene->boat.x=24000;
                    scene->boat.y=0;
                    const auto destination=scene->locationAt(scene->boatPosition());
                    auto sea=std::make_shared<world::MapTile>();
                    sea->key=world::tileFor(destination,13);
                    std::ranges::fill(sea->cover,world::MapTile::water);
                    sea->ocean.resize(sea->cover.size(),true);
                    world::MapWindow ocean{};
                    ocean[world::MapTile::slot(sea->key)]=sea;
                    scene->setMapWindow(ocean);
                    auto data=std::make_shared<world::DepthTile>();
                    data->key=world::DepthTile::parent(sea->key);
                    data->bed={data->key,2,{-2300,-2300,-2300,-2300}};
                    world::DepthWindow depths{};
                    depths[world::DepthTile::slot(data->key)]=data;
                    // A very deep chart must not create a cliff at the first
                    // wet raster cell. Keep the launch chart unmodified.
                    const int land=256*world::MapTile::side+255;
                    sea->cover[land]=world::MapTile::grass;
                    const float edge=world::fordDepth(depths,ocean,sea->key,256.5f/512,256.5f/512,6,8);
                    const float nextCell=world::fordDepth(depths,ocean,sea->key,257.5f/512,256.5f/512,6,24);
                    require(edge>.3f && edge<.5f && nextCell>edge && nextCell<1.4f,
                            "A deep chart must still permit gradual entry on a mapped bank");
                    sea->cover[land]=world::MapTile::water;
                    scene->setDepthWindow(depths);
                    const auto point=scene->boatPosition();
                    const float top=scene->terrainHeightAt(point);
                    const Vector3 diving{point.x,point.y,top-4*u};
                    const auto column=scene->immersion(diving);
                    require(std::abs(column.y-2300)<.1f && std::abs(column.x*u-top)<.01f &&
                            std::abs((top-scene->cameraFloor(diving,1))/u-2299.65f)<.1f &&
                            scene->immersion({point.x,point.y,top+.1f}).y==0,
                            "Free camera may descend to the actual chart bottom, not the shore search limit");
                    detached=Vector3Add(scene->boatPosition(),{120*u,-70*u,80*u});
                    const auto cameraGeo=scene->locationAt(detached);
                    const auto throttle=scene->boat.throttle;
                    scene->observeLaunch(.04f,detached);
                    require(scene->boat.aboard && scene->boat.throttle==throttle &&
                            world::bearingTo(cameraGeo,scene->locationAt(detached)).distance_m<.05,
                            "Keep the camera stationary and the helm attached across a sailing rebase");
                    const auto after=scene->locationAt(scene->boatPosition());
                    require(scene->offshoreFrame() && !scene->waitingForWater() && scene->boat.y>0 &&
                            world::bearingTo(destination,after).distance_m<.5 &&
                            scene->berthBearing().distance_m>23000 && scene->boatDepth().meters>2299,
                            "Rebase at sea without losing position, bathymetry or bearing home");
                    auto home=scene->terrainFrame().toLocal(scene->getGlobalLocation());
                    scene->boat.x=home.east_m+scene->boat.dockPoint.x;
                    scene->boat.y=home.north_m+scene->boat.dockPoint.y;
                    scene->setMapWindow(harbor);
                    scene->advanceLaunch(0,{});
                    require(!scene->offshoreFrame() && scene->boat.nearDock(),"Rejoin the actual berth on return");
                    scene->boat.x=25000;
                    scene->advanceLaunch(0,{});
                    require(scene->offshoreFrame() && scene->recoverBoat() && !scene->offshoreFrame() &&
                            scene->boat.nearDock() && scene->boat.aboard,
                            "Home recovery restores the workshop frame after a long voyage");
                    scene->setDepthWindow({});
                }
                scene->boat.x=scene->boat.dockPoint.x;
                scene->boat.y=scene->boat.dockPoint.y;
                scene->boat.dock();
                scene->setObserver(flight);
                scene->setMapWindow({});
                scene->build(state);
                require(std::abs(scene->terrainHeightAt(flight) - base - 30*u) < .02f,
                        "Parent terrain should cover the flight before detail arrives");
                // A missing neighbour on a high plateau must not become a
                // vertical drop to the distant workshop's elevation.
                const Vector3 gap=Vector3Add(flight,{4500*u,0,0});
                require(std::abs(scene->terrainHeightAt(gap)-base-30*u)<.02f,
                        "A pending tile should continue the surrounding plateau");
                const auto gapKey=world::tileFor(scene->locationAt(gap),13);
                scene->setTerrainTile({gapKey,2,{1850,1850,1850,1850}});
                scene->build(state);
                require(std::abs(scene->terrainHeightAt(gap)-base-1750*u)<.02f &&
                        std::ranges::all_of(scene->terrainVertices(),[&](const auto& v){
                            return v.position.z>=base+29.9f*u && v.position.z<=base+1750.1f*u;
                        }),"Delayed real heights replace estimates without dropping unmeasured vertices to zero");
                scene->setTerrainTile({moved.front(),2,{-32768,-32768,-32768,-32768}});
                scene->build(state);
                require(std::abs(scene->terrainHeightAt(flight)-base-30*u)<.02f,
                        "A void detail tile must not punch a pit through its parent");
                scene->setTerrainTile({moved.front(),2,{-390,-390,-390,-390}});
                scene->build(state);
                require(std::abs(scene->terrainHeightAt(flight)-base-30*u)<.02f,
                        "A delayed water mask must not expose seafloor below the neighbouring terrain");
                scene->setMapWindow(openWater);
                scene->build(state);
                require(std::abs(scene->terrainHeightAt(flight)-base+490*u)<.02f,
                        "A below-sea-level inland water mask must not raise the terrain");
                auto marine=std::make_shared<world::MapTile>(*channel);
                marine->ocean.assign(marine->cover.size(),true);
                openWater[world::MapTile::slot(marine->key)]=marine;
                scene->setMapWindow(openWater);
                scene->build(state);
                require(std::abs(scene->terrainHeightAt(flight)-base+100*u)<.02f,
                        "Mapped seafloor must be drawn at sea level relative to the dock");
                auto dry=std::make_shared<world::MapTile>();
                dry->key=moved[1];
                world::MapWindow basin{};
                basin[world::MapTile::slot(dry->key)]=dry;
                scene->setMapWindow(basin);
                scene->build(state);
                require(std::abs(scene->terrainHeightAt(flight)-base+490*u)<.02f,
                        "Confirmed land below sea level must keep its elevation");
                {
                    auto plaza=std::make_shared<world::MapTile>(*dry);
                    plaza->surface.assign(plaza->cover.size(),world::MapTile::concrete);
                    const auto uv=world::tileUv(plaza->key,scene->locationAt(flight));
                    const float x=float(uv[0])*512,y=float(uv[1])*512;
                    auto bank=std::make_shared<world::MapTile>(*dry);
                    // Same biased six-bit distances as a rasterized bank.
                    bank->surface.assign(bank->cover.size(),29u<<2);
                    basin[world::MapTile::slot(bank->key)]=bank;
                    scene->setMapWindow(basin);
                    const auto beach=scene->truckSurface(east,north);
                    require(beach.nearWater && beach.gravel==1 && !beach.paved && beach.waterDepth==0 &&
                            beach.puddleDepth==0,"The dry waterline is gravel, not soft dirt or open water");
                    require(Mud::gravelFraction(-18)==0 && Mud::gravelFraction(-11)==.5f &&
                            Mud::gravelFraction(-4)==1,"Blend gravel back into the inland material");
                    auto lane=std::make_shared<world::MapTile>(*bank);
                    world::mvt::Routes road(lane->key);
                    int remaining=10000;
                    road.add(*lane,{{x-10,y},{x+10,y}},9,false,false,remaining);
                    road.finish(*lane);
                    basin[world::MapTile::slot(lane->key)]=lane;
                    scene->setMapWindow(basin);
                    const auto roadbed=scene->truckSurface(east,north);
                    require(roadbed.gravel==0 && roadbed.paved,"A riverside road retains asphalt over gravel");
                    world::WeatherSample shower{};
                    shower.valid=true;
                    shower.precipitation_mm_h=2;
                    scene->setWeather(shower);
                    const auto slick=scene->truckSurface(east,north);
                    require(slick.paved && slick.gravel==0 && slick.saturation==scene->groundWetness().film &&
                            slick.saturation>roadbed.saturation+.6f && slick.height==roadbed.height,
                            "Ordinary rain wets asphalt without changing the grade");
                    Mud surface;
                    Tire tread;
                    tread.support(Tire::loadedRadius_m,0);
                    const auto dryForce=tread.contact(surface,roadbed,0,0,0,.002f,12,2,0,1,0);
                    const auto wetForce=tread.contact(surface,slick,0,0,0,.002f,12,2,0,1,0);
                    require(std::abs(wetForce.x)<.85f*std::abs(dryForce.x) &&
                            std::abs(wetForce.y)<.85f*std::abs(dryForce.y) && !surface.hasTracks(),
                            "Rain reduces braking and lateral grip without digging into asphalt");
                    basin[world::MapTile::slot(plaza->key)]=plaza;
                    scene->setMapWindow(basin);
                    const auto concrete=scene->truckSurface(east,north);
                    require(concrete.paved && concrete.saturation==slick.saturation,
                            "Concrete uses wet paved tire contact even away from roads");
                    auto track=std::make_shared<world::MapTile>(*plaza);
                    world::mvt::Routes network(track->key);
                    int budget=10000;
                    network.add(*track,{{x-10,y},{x+10,y}},5,false,false,budget,0,{.unpaved=true});
                    network.finish(*track);
                    basin[world::MapTile::slot(track->key)]=track;
                    scene->setMapWindow(basin);
                    require(!scene->truckSurface(east,north).paved,"An explicit dirt track overrides urban ground");
                    basin[world::MapTile::slot(dry->key)]=dry;
                    scene->setMapWindow(basin);
                    const auto soaked=scene->truckSurface(east,north);
                    require(!soaked.paved && soaked.saturation==Mud::moisture(east,north,.5f).saturation,
                            "Tire contact uses the retained rainfall on unmarked rural ground");
                    shower.precipitation_mm_h=0;
                    scene->setWeather(shower);
                    auto residual=scene->groundWetness();
                    require(scene->rainIntensity()==0 && residual.film==slick.saturation && residual.soil==.5f,
                            "Stopping rainfall stops impacts without instantly drying the ground");
                    residual.advance(120,0);
                    require(residual.film>0 && residual.film<.15f && residual.soil>.25f && residual.soil<.5f,
                            "Pavement dries sooner than soil");
                    residual.advance(1,15000);
                    require(residual.soil<.001f,"Fast travel must not carry a storm across weather cells");
                    scene->setWeather({});
                    const auto drained=scene->truckSurface(east,north);
                    require(drained.saturation<soaked.saturation && drained.height==soaked.height &&
                            scene->groundWetness().film==0,
                            "Resetting local weather drops retained rain");
                    Mud dampField,dryField;
                    require(dampField.compress(0,0,0,.1f,soaked.saturation,220000,2)>
                            dryField.compress(0,0,0,.1f,drained.saturation,220000,2),
                            "The same tire pressure and slip dig deeper in rain-soaked soil");
                    shower.precipitation_mm_h=shower.snowfall_mm_h=3;
                    scene->setWeather(shower);
                    require(scene->groundWetness().film==0 && scene->groundWetness().soil==0,
                            "Snow alone must not produce liquid wetness");
                    scene->setWeather({});
                    const float bump=Mud::roughness(east,north);
                    require(std::abs(scene->truckSurface(east,north).height-scene->terrainHeightAt(flight)/u-bump)<.001f,
                            "Natural ground must include the same relief as the shader");
                }
                {
                    // A steep planar hillside, with a longitudinal component
                    // that must survive grading. Sample the actual contact
                    // query, not just the centreline or averaged normals.
                    scene->setTerrainTile({moved.front(),2,{520,660,220,360}});
                    scene->build(state);
                    const auto h=[&](float x,float y) {
                        return scene->terrainHeightAt({(east+x)*u,(north+y)*u,0})/u;
                    };
                    const auto cross=h(2,2)-h(2,-2);
                    const auto along=h(20,0)-h(-20,0);
                    const float hillside=h(0,90),shoulder=h(0,20);
                    require(cross>.8f && along>3,"Test hillside must be steep along and across the road");
                    {
                        auto lot=std::make_shared<world::MapTile>();
                        lot->key=moved[1];
                        const auto uv=world::tileUv(lot->key,scene->locationAt(flight));
                        lot->buildings.push_back({float(uv[0]),float(uv[1]),.024f,.009f,.54f,6});
                        basin[world::MapTile::slot(lot->key)]=lot;
                        scene->setMapWindow(basin,fullFootprints(*lot));
                        scene->build(state);
                        scene->selectScenery({flight.x,flight.y,h(0,0)*u},{});
                        const auto& draws=scene->instances();
                        const auto& bases=draws[EngineScene::buildingBase];
                        require(bases.size()==1,"A hillside house needs one instanced basement");
                        const auto p=bases.front().positionAngle,s=bases.front().sizeTint;
                        const auto& houses=draws[EngineScene::detailedHouse+architecture::roofIndex(s.w)];
                        require(houses.size()==1 && Vector4Equals(houses.front().positionAngle,p) &&
                                houses.front().sizeTint.x==s.x && houses.front().sizeTint.y==s.y &&
                                s.z>houses.front().sizeTint.z*.2f,"Basement follows the footprint, not a fraction of roof height");
                        for(float dx:{-s.x,s.x}) for(float dy:{-s.y,s.y}) {
                            const Vector3 corner{p.x+dx*std::cos(p.w)-dy*std::sin(p.w),
                                                 p.y+dx*std::sin(p.w)+dy*std::cos(p.w),0};
                            require(p.z-s.z<scene->terrainHeightAt(corner),"Even the lowest rotated corner must be supported");
                        }
                        scene->selectScenery({p.x+1005*u,p.y,p.z},{});
                        require(bases.empty() && draws[EngineScene::houseCard].size()==1 &&
                                draws[EngineScene::houseCard].front().positionAngle.z==p.z,
                                "The skyline starts at the threshold and drops the entire basement draw");
                    }
                    for(int kind=0;kind<3;++kind) {
                        const bool rail=kind!=0,diagonal=kind==2;
                        auto route=std::make_shared<world::MapTile>();
                        route->key=moved[1];
                        const auto uv=world::tileUv(route->key,scene->locationAt(flight));
                        const float x=float(uv[0])*512,y=float(uv[1])*512;
                        world::mvt::Routes network(route->key);
                        int budget=100000;
                        const float dy=diagonal ? 20.f : 0.f;
                        network.add(*route,{{x-20,y-dy},{x+20,y+dy}},rail?4:9,rail,false,budget);
                        network.finish(*route);
                        basin[world::MapTile::slot(route->key)]=route;
                        scene->setMapWindow(basin);
                        scene->build(state);
                        const auto section=[&](float a,float b) {
                            return diagonal ? h((a+b)*.70710678f,(b-a)*.70710678f) : h(a,b);
                        };
                        for(int j=-20;j<=20;++j) for(int k=-3;k<3;++k) {
                            const float rise=section(j,(k+1)*.5f)-section(j,k*.5f);
                            if(rail) require(std::abs(rise)<=.0501f,"Rail crossfall must not exceed ten percent");
                            else require(std::abs(rise-cross/8)<.003f,"Keep the original hillside under a road");
                        }
                        const float expected=diagonal ? (along-10*cross)*.70710678f : along;
                        require(std::abs(section(20,0)-section(-20,0)-expected)<.08f,
                                "Crossfall adjustment must preserve the uphill component even on an oblique way");
                        if(diagonal) continue;
                        require(std::abs(h(0,90)-hillside)<.01f && (rail ? std::abs(h(0,20)-shoulder)>.01f :
                                std::abs(h(0,20)-shoulder)<.001f),"Only the railway has a graded terrain shoulder");
                        const auto street=scene->roadMesh().contact({east,north},u);
                        require(rail ? !street : street && street->height>h(0,0),
                                "Only road ways add a wearing course above the graded surface");
                        const auto support=street ? street->height : h(0,0);
                        require(std::abs(scene->truckSurface(east,north).height-support)<.001f,
                                "Tires must use the rendered road where present, otherwise the graded surface");
                        for(const auto& v:scene->terrainVertices())
                            if(std::abs(v.position.x-flight.x)<25*u && std::abs(v.position.y-flight.y)<25*u)
                                require(std::abs(v.position.z-scene->terrainHeightAt(v.position))<.002f,
                                        "Road mesh and contact samples must agree at shared vertices");
                    }
                }
                scene->setMapWindow({});
                scene->setTerrainTile({moved.front(), 2, {155,155,155,155}});
                scene->build(state);
                require(std::abs(scene->terrainHeightAt(flight) - base - 55*u) < .02f,
                        "Detail must replace the parent with the correct relative height");
                {
                    const float old=scene->terrainHeightAt(flight);
                    auto parked=std::move(scene->truck);
                    scene->truck=Car{};
                    scene->truck.x=east;
                    scene->truck.y=north;
                    scene->truck.settle(old/u);
                    scene->truck.driving=true;
                    const float hub=scene->truck.hubPosition(0,0).z;
                    scene->setTerrainTile({moved.front(),2,{161,161,161,161}});
                    scene->build(state,nullptr,.016f);
                    require(std::abs(scene->terrainHeightAt(flight)-old)<.001f,
                            "A late detail arrival must not step the ground under the player");
                    const auto revision=scene->terrainRevision();
                    float last=old;
                    for(int i=0;i<41;++i) {
                        scene->build(state,nullptr,.05f);
                        const float now=scene->terrainHeightAt(flight);
                        require(now>=last-.001f && now-last<.23f*u &&
                                std::abs(scene->truckSurface(east,north).height*u-now)<.01f &&
                                std::abs(scene->truckPosition().z-now)<.01f &&
                                std::abs((scene->truck.hubPosition(0,0).z-hub)*u-(now-old))<.01f,
                                "Vehicle contacts must track the eased terrain without steps or overshoot");
                        if(i==19) {
                            int copies=0;
                            for(const auto& v:scene->terrainVertices())
                                if(std::abs(v.position.x-flight.x)<.02f && std::abs(v.position.y-flight.y)<.02f) {
                                    ++copies;
                                    require(std::abs(v.position.z-now)<.01f,"Mesh must follow the contact surface");
                                }
                            require(copies==6,"All adjacent triangles must share the same blended corner");
                        }
                        last=now;
                    }
                    require(std::abs(last-old-6*u)<.02f &&
                            scene->terrainUpload(revision).second<scene->terrainVertices().size(),
                            "Late detail must converge using only local vertex uploads");
                    scene->setTerrainTile({moved.front(),2,{155,155,155,155}});
                    scene->build(state,nullptr,.016f);
                    scene->build(state,nullptr,.05f);
                    require(scene->terrainHeightAt(flight)<last && std::abs(scene->truckPosition().z-last)<.01f,
                            "Streaming lower terrain must not drag the chassis down before gravity acts");
                    scene->truck=std::move(parked);
                    scene->build(state);
                }
                for(auto key:moved) if(key.zoom==13)
                    scene->setTerrainTile({key,2,{130,130,130,130}});
                scene->build(state);
                for(float fraction:{.75f,.92f,.98f}) for(int i=0;i<16;++i) {
                    const float angle=i*PI/8;
                    const float radius=fraction*scene->loadRadius();
                    const Vector3 rim{flight.x+radius*std::cos(angle),flight.y+radius*std::sin(angle),0};
                    require(std::abs(scene->terrainHeightAt(rim)-base-30*u)<.02f,
                            "Coarse elevation must continue across the full-strength view and fade band");
                }
                require(!scene->terrainVertices().empty() && std::ranges::all_of(scene->terrainVertices(),
                        [](const auto& v){ return v.normal.z > 0; }), "Terrain must face the sky");
                const auto revision = scene->terrainRevision();
                scene->build(state);
                require(scene->terrainRevision() == revision, "Static terrain should not be uploaded every frame");
                auto tile=std::make_shared<world::MapTile>();
                tile->key=moved[1];
                auto uv=world::tileUv(tile->key,scene->locationAt(flight));
                tile->buildings.push_back({float(uv[0]),float(uv[1]),.01f,.005f,0,12});
                constexpr int side=world::MapTile::side;
                const int cell=(int(uv[1]*side)&~3)*side+(int(uv[0]*side)&~3);
                for(int y=0;y<4;++y) for(int x=0;x<4;++x)
                    tile->cover[cell+y*side+x]=world::MapTile::trees;
                world::MapWindow maps{};
                maps[world::MapTile::slot(tile->key)]=tile;
                const auto grid=scene->terrainVertices().size();
                {
                    auto meadow=std::make_shared<world::MapTile>(*tile);
                    for(int y=0;y<4;++y) for(int x=0;x<4;++x)
                        meadow->cover[cell+y*side+x]=world::MapTile::grass;
                    auto field=maps;
                    field[world::MapTile::slot(tile->key)]=meadow;
                    scene->setMapWindow(field);
                    scene->build(state);
                    Vector3 eye{flight.x,flight.y,scene->terrainHeightAt(flight)+u};
                    const auto& grass=scene->instances();
                    scene->selectScenery(eye,{});
                    const auto& close=grass[EngineScene::grassClose];
                    require(!close.empty() && grass[EngineScene::grassCard].empty(),
                            "A mapped meadow needs blade patches rather than close billboards");
                    const auto patch=close.front();
                    require((patch.positionAngle.z>0 || patch.positionAngle.w>0) &&
                        std::abs(patch.sizeTint.x-scene->terrainHeightAt(
                            {patch.positionAngle.x,patch.positionAngle.y,0}))<.01f,
                        "A populated patch must sit on the current terrain mesh");
                    const auto revision=scene->instanceRevision();
                    scene->selectScenery(eye,{});
                    require(scene->instanceRevision()==revision,"Wind must not require new grass buffers");
                    bool feathered=false;
                    for(const auto& item:close) for(float word:{item.positionAngle.z,item.positionAngle.w}) {
                        require(word>=0 && word<=16777215.f && std::floor(word)==word,
                                "Grass cover lattice must be exact in a float attribute");
                        for(int shift=0;shift<24;shift+=3) {
                            const auto density=(unsigned(word)>>shift)&3u;
                            feathered|=density==1 || density==2;
                        }
                    }
                    require(feathered,"A meadow boundary must include fractional root coverage");
                    eye.x=flight.x+90*u;
                    scene->selectScenery(eye,{});
                    const auto population=close.size();
                    require(population && grass[EngineScene::grassTuft].empty(),"Keep full ribbons at 90 m");
                    eye.x=flight.x+190*u;
                    scene->selectScenery(eye,{});
                    require(close.size()==population && grass[EngineScene::grassTuft].empty(),
                            "Keep the same full ribbon patches right up to the card band");
                    view_settings::Scenery reduced;
                    reduced.quality=.2f;
                    const Vector3 overhead{flight.x,flight.y,eye.z+205*u};
                    scene->selectScenery(overhead,reduced);
                    require(close.empty() && !grass[EngineScene::grassTuft].empty(),
                            "Under load, the meadow switches to tufts just beyond 200 m");
                    scene->selectScenery({flight.x,flight.y,eye.z+190*u},reduced);
                    require(!close.empty(),"Keep mesh blades inside the 200 m grass floor");
                    eye.x=flight.x+400*u;
                    scene->selectScenery(eye,{});
                    require(!grass[EngineScene::grassCard].empty() &&
                            close.empty(),"Only grouped grass cards beyond the mesh band");
                    for(float range:{1100.f,2900.f,5900.f}) {
                        eye.x=flight.x+range*u;
                        scene->selectScenery(eye,{});
                        require(grass[EngineScene::grassCard].empty() && grass[EngineScene::grassTuft].empty() &&
                                !grass[EngineScene::grassFarEdge].empty(),"A small meadow needs outer cards up to 6 km");
                    }
                    eye.x=flight.x+6100*u;
                    scene->selectScenery(eye,{});
                    require(grass[EngineScene::grassFarEdge].empty() && grass[EngineScene::grassFar].empty(),
                            "Do not submit grass beyond the six kilometre range");
                    eye.x=flight.x;
                    eye.z+=400*u;
                    scene->selectScenery(eye,{});
                    require(!grass[EngineScene::grassCard].empty() && close.empty(),
                            "Flying directly above a meadow must use camera distance, not just ground range");
                    auto bare=std::make_shared<world::MapTile>();
                    bare->key=meadow->key;
                    field[world::MapTile::slot(tile->key)]=bare;
                    scene->setMapWindow(field);
                    scene->build(state);
                    scene->selectScenery(eye,{});
                    require(grass[EngineScene::grassCard].empty(),"Replacing land cover must invalidate grass masks");
                    scene->setMapWindow(maps);
                    scene->build(state);
                    eye.z=scene->terrainHeightAt(flight)+u;
                    scene->selectScenery(eye,{});
                    require(!close.empty(),"Mapped woodland must include ground cover");
                    scene->setMapWindow({});
                    scene->build(state);
                    scene->selectScenery(eye,{});
                    for(int i=EngineScene::grassClose;i<=EngineScene::grassFar;++i)
                        require(grass[i].empty(),"Do not retain grass from evicted tiles");
                }
                const auto [firstShadow,countShadow]=scene->shadowTerrain(flight.y,sun_shadow::levels.front().radius);
                require(countShadow>0 && countShadow<grid && firstShadow+countShadow<=grid &&
                        scene->terrainVertices()[firstShadow].position.y<=flight.y &&
                        scene->terrainVertices()[firstShadow+countShadow-1].position.y>=flight.y,
                        "A near sun pass should draw only the terrain rows around the moving camera");
                scene->setMapWindow(maps,fullFootprints(*tile));
                scene->build(state);
                scene->selectScenery(flight,{});
                const auto& batches=scene->instances();
                const auto nearTrees=[&] {
                    std::vector<EngineScene::Instance> result;
                    for(int i=EngineScene::solidTree;i<EngineScene::treeCard;++i)
                        for(auto item:batches[i]) {
                            require(int(item.sizeTint.w)==i-EngineScene::solidTree,"Tree must use its selected model");
                            result.push_back(item);
                        }
                    return result;
                };
                const auto housesAt=[&](int lod) {
                    std::vector<EngineScene::Instance> result;
                    for(int i=0;i<architecture::roofCount;++i) for(auto item:batches[lod+i]) {
                        require(architecture::roofIndex(item.sizeTint.w)==i,"House must use its selected roof mesh");
                        result.push_back(item);
                    }
                    return result;
                };
                require(scene->terrainVertices().size()==grid && housesAt(EngineScene::detailedHouse).size()==1 &&
                        nearTrees().size()==4,"A 4x4 woodland patch should have four detailed trees");
                const auto closeTrees=nearTrees();
                const auto nearHome=housesAt(EngineScene::detailedHouse).front();
                const auto house=nearHome.positionAngle;
                const auto homeCards=[&] {
                    return std::ranges::count_if(batches[EngineScene::houseCard],[&](const auto& card) {
                        return card.positionAngle.x==house.x && card.positionAngle.y==house.y &&
                               Vector4Equals(card.sizeTint,nearHome.sizeTint);
                    });
                };
                auto viewHouse=[&](float distance) {
                    scene->selectScenery({house.x+distance*u,house.y,house.z},{});
                };
                viewHouse(445);
                require(housesAt(EngineScene::detailedHouse).size()==1,"Keep detailed houses to 450 m");
                viewHouse(455);
                require(housesAt(EngineScene::detailedHouse).size()==1 && batches[EngineScene::treeCard].size()==4 &&
                        nearTrees().empty(),"Distant trees must be billboards only");
                viewHouse(795);
                require(housesAt(EngineScene::detailedHouse).size()==1 &&
                        housesAt(EngineScene::detailedHouse).front().sizeTint.w==nearHome.sizeTint.w,
                        "Keep shaped roofs and room identity to 800 m");
                viewHouse(805);
                require(housesAt(EngineScene::detailedHouse).size()==1 &&
                        housesAt(EngineScene::detailedHouse).front().sizeTint.w==nearHome.sizeTint.w,
                        "Far buildings should keep their style on the full mesh");
                const auto faceHouse=[&](float distance,float direction) {
                    Vector3 eye{house.x+distance*u,house.y,house.z};
                    auto vp=MatrixMultiply(MatrixLookAt(eye,Vector3Add(eye,{direction,0,0}),{0,0,1}),
                                           MatrixPerspective(.65,1.6,.25,40000*u));
                    scene->selectScenery(eye,{},&vp);
                };
                faceHouse(5500,1);
                require(homeCards()==0,"Do not submit a city behind the camera");
                faceHouse(5500,-1);
                require(homeCards()==1,"Turning back restores visible buildings");
                faceHouse(400,1);
                require(housesAt(EngineScene::detailedHouse).size()==1,"Retain off-screen sun casters");
                viewHouse(995);
                require(housesAt(EngineScene::detailedHouse).size()==1 && homeCards()==0,
                        "Keep full geometry up to the skyline transition");
                viewHouse(1005);
                require(housesAt(EngineScene::detailedHouse).empty() && homeCards()==1,
                        "A skyline card replaces the mesh without losing dimensions or facade identity");
                view_settings::Scenery reduced;
                reduced.quality=.2f;
                const auto adaptiveHouse=[&](float distance) {
                    scene->selectScenery({house.x,house.y,house.z+distance*u},reduced);
                };
                adaptiveHouse(245);
                require(housesAt(EngineScene::detailedHouse).size()==1 && homeCards()==0,"Mesh up to adaptive floor");
                adaptiveHouse(255);
                require(housesAt(EngineScene::detailedHouse).empty() && homeCards()==1,"Only a card above adaptive floor");
                adaptiveHouse(5770);
                require(housesAt(EngineScene::detailedHouse).empty() && homeCards()==1,
                        "A low FPS target keeps distant footprints as billboards");
                adaptiveHouse(28795);
                require(homeCards()==1,"The skyline keeps its configured reach even at minimum quality");
                viewHouse(28795);
                require(batches[EngineScene::houseCard].size()==1,"Keep the skyline to 28800 m by default");
                viewHouse(28805);
                require(batches[EngineScene::houseCard].empty(),"Cull buildings beyond the new default");
                viewHouse(9500);
                const auto& cards=batches[EngineScene::treeCard];
                require(cards.size()==closeTrees.size() && nearTrees().empty() &&
                        scene->shadowCardCount()==0,"Keep all distant trees as instanced cards without shadow meshes");
                for(std::size_t k=0;k<cards.size();++k) {
                    require(std::ranges::any_of(closeTrees,[&](auto& t) {
                            return Vector4Equals(cards[k].positionAngle,t.positionAngle) &&
                                   Vector4Equals(cards[k].sizeTint,t.sizeTint); }),
                            "Mesh and card must share placement, scale and tint");
                }
                viewHouse(9700);
                require(cards.empty(),"Default card range ends at 9600 metres");
                {
                    // Use a year-round species so the test doesn't depend on the host's calendar.
                    auto grove=std::make_shared<world::MapTile>();
                    grove->key=tile->key;
                    const int x0=std::clamp(cell%side-16,0,side-32),y0=std::clamp(cell/side-16,0,side-32);
                    for(int y=y0;y<y0+32;++y) for(int x=x0;x<x0+32;++x)
                        grove->cover[y*side+x]=world::MapTile::trees;
                    auto field=maps;
                    field[world::MapTile::slot(tile->key)]=grove;
                    scene->setMapWindow(field);
                    scene->build(state);
                    scene->selectScenery(flight,{});
                    const auto stand=nearTrees();
                    const auto pine=std::ranges::find_if(stand,[](const auto& t) {
                        return foliage::speciesOf(int(t.sizeTint.w))==foliage::scotsPine;
                    });
                    require(pine!=stand.end(),"Woodland includes evergreen trees in winter");
                    const auto root=pine->positionAngle;
                    const Vector3 eye{root.x,root.y,root.z+3*u};
                    scene->selectScenery(eye,{});
                    const auto attachedCount=[&] {
                        size_t n=0;
                        for(int id=0;id<foliage::assets;++id)
                            n+=batches[EngineScene::solidTree+id].size()*EngineScene::leafLayout(id).size();
                        return n;
                    };
                    const auto attached=attachedCount();
                    require(attached>500 && batches[EngineScene::leafQuad].empty(),
                            "Close trees reference shared leaf instances, not a second near-only canopy");
                    auto parked=std::move(scene->truck);
                    auto& t=scene->truck;
                    t=Car{};
                    t.install(std::filesystem::path(argv[1])/"danube-t4.xml");
                    t.driving=true;
                    t.x=root.x/u-7;
                    t.y=root.y/u;
                    t.heading=3.14159265f;
                    t.settle(root.z/u);
                    const auto anchors=scene->winchTargets();
                    const auto trunk=std::ranges::find_if(anchors,[&](auto& a) {
                        return a.anchor.kind==Winch::Kind::tree && std::abs(a.position.x-root.x)<.001f &&
                               std::abs(a.position.y-root.y)<.001f && a.position.z>root.z;
                    });
                    require(trunk!=anchors.end() && scene->connectWinch(trunk->anchor) &&
                            scene->winchTargets().empty(),"Tree hookup grabs the trunk and hides other markers");
                    scene->advanceTruck(.002f,{});
                    const auto pulled=[&] {
                        return std::ranges::any_of(scene->treeImpulses(),[&](Vector4 j) {
                            return j.x==root.x && j.y==root.y && j.z<0;
                        });
                    };
                    require(!pulled() && t.winch.tension==0,"Slack hookup should not shake the trunk");
                    for(int i=0;i<70 && !pulled();++i) scene->advanceTruck(.02f,{.winch=1});
                    require(t.winch.tension>0 && scene->winchEnd().x<root.x && pulled(),
                            "Winching excites the hooked tree towards the truck without a collision");
                    scene->disconnectWinch();
                    require(length(t.winch.trunk.offset)==0,"Disconnect must not carry trunk motion to another anchor");
                    for(int i=0;i<60;++i) scene->advanceLeaves(.25f,eye,{});
                    t.parkInPlace();
                    t.board();
                    t.parking=false;
                    t.x=root.x/u-3.4f;
                    t.y=root.y/u;
                    t.heading=0;
                    t.speed=16;
                    t.settle(root.z/u);
                    scene->advanceTruck(.06f,{});
                    const auto& leaves=scene->fallingLeaves();
                    require(t.vegetationImpact.joules>100 && !leaves.empty() &&
                            std::ranges::any_of(scene->treeImpulses(),[&](Vector4 j) {
                                return j.x==root.x && j.y==root.y && j.z>0;
                            }),"Truck contact must shake and shed from the struck tree");
                    scene->truck=std::move(parked);
                    const auto first=leaves.front().positionAngle;
                    const auto dims=leaves.front().sizeTint;
                    const auto limits=foliage::leafRanges[int(dims.w)];
                    require(dims.x*foliage::inkLength*1000>=limits.minLength-.001f &&
                            dims.x*foliage::inkLength*1000<=limits.maxLength+.001f,
                            "Shedding preserves the dimensions of the source leaf");
                    scene->advanceLeaves(.1f,eye,{5,0});
                    require(!leaves.empty() && leaves.front().positionAngle.x>first.x &&
                            leaves.front().positionAngle.z<first.z,"Leaves descend and accelerate downwind");
                    for(int i=0;i<60;++i) scene->advanceLeaves(.25f,eye,{});
                    require(leaves.empty() && attachedCount()==attached &&
                            std::ranges::all_of(scene->treeImpulses(),[](Vector4 v){return !v.z && !v.w;}),
                            "Impact particles and shake expire without detaching permanent leaves");
                    for(int i=0;i<240 && leaves.empty();++i) scene->advanceLeaves(.25f,eye,{10,0});
                    require(!leaves.empty(),"Wind alone should occasionally shed leaves");
                    scene->setMapWindow(maps,fullFootprints(*tile));
                    scene->build(state);
                }
                const auto empty=[](const auto& batch){return batch.empty();};
                scene->selectScenery(flight,{0,0,0});
                require(std::ranges::all_of(batches,empty),"Zero range hides all scenery");
                checkBridgeSweeps();
                const auto models=EngineScene::sceneryModels();
                for(auto model:{EngineScene::bridgeDeck,EngineScene::deckCard}) {
                    const auto color=models[model].front().material;
                    require(color.x==.24f && color.y==.25f && color.z==.26f,
                            "Bridge meshes and impostors must match the terrain asphalt");
                }
                require(models[EngineScene::bridgeDeck].size()==6 &&
                        std::ranges::any_of(models[EngineScene::stoneGuard],[](const auto& v){
                            return v.normal.z>.2f && v.normal.z<.9f && std::abs(v.normal.y)>.2f;
                        }),"Keep the asphalt top independent of the fascia and round the masonry coping");
                require(models[EngineScene::grassClose].size()==3200*9 &&
                        models[EngineScene::grassClose].front().normal.y>=.03f &&
                        models[EngineScene::grassTuft].size()==16*6 && models[EngineScene::grassCard].size()==4*6 &&
                        models[EngineScene::grassFarEdge].size()==16*6 && models[EngineScene::grassFar].size()==4*6 &&
                        models[EngineScene::grassFar].front().material.y==20,
                        "Keep 3200 wide blades per patch or their equivalent in dense cards");
                for(int i=EngineScene::grassClose;i<EngineScene::grassCard;++i)
                    require(models[i].size()>models[i+1].size(),"Grass LOD must reduce vertex work");
                require(!models[EngineScene::shadowTree].empty() &&
                        models[EngineScene::shadowTree].size()*10<models[EngineScene::solidTree].size(),
                        "Distant shadow trees must use a cheap volumetric proxy");
                require(models[EngineScene::treeCard].size()==6,"A tree card needs just two triangles");
                require(models[EngineScene::houseCard].size()==6 && models[EngineScene::towerCard].size()==6,
                        "Both skyline models need just two triangles");
                for(int species=0;species<foliage::assets;++species) {
                    const auto& tree=models[EngineScene::solidTree+species];
                    // Check each side-to-side and cap seam of the central
                    // stem, not just nearby endpoints of independent tubes.
                    std::map<std::array<float,6>,int> edges;
                    std::map<std::array<float,3>,Vector2> stemUV;
                    int openEdges=0,downhill=0,wraps=0,outward=0,descending=0;
                    float stemTop=-1,stemBase=1;
                    for(size_t j=0;j<tree.size();++j) {
                        const auto& v=tree[j];
                        const auto p=v.position;
                        require(p.z>=-.251f && p.z<=1.05f && p.x*p.x+p.y*p.y<=1.1f*1.1f,
                                "Root and crown must fit the billboard");
                        require(v.material.w==-4.125f && std::abs(Vector3LengthSqr(v.normal)-1.f)<.001f,
                                "Wood only, with finite unit normals");
                        if(p.z<-.16f && std::hypot(p.x,p.y)>.30f) ++downhill;
                        if(j%3==0 && v.material.z>0) {
                            const auto a=v.material,b=tree[j+1].material,c=tree[j+2].material;
                            const float du=b.x-a.x,dw=c.x-a.x;
                            require(du*(c.y-a.y)-dw*(b.y-a.y)>0 && std::max(std::abs(du),std::abs(dw))<.334f,
                                    "Unwrapped bark coordinates must not fold or jump across the seam");
                            // Recover dP/dV. A world-up projection misses lateral branches and dangling roots.
                            const auto along=Vector3Normalize(Vector3Subtract(
                                Vector3Scale(Vector3Subtract(tree[j+2].position,p),du),
                                Vector3Scale(Vector3Subtract(tree[j+1].position,p),dw)));
                            outward+=p.z>.1f && std::abs(along.z)<.55f;
                            descending+=p.z<.05f && along.z<-.05f;
                        }
                        // The trunk is the first closed component, before
                        // the eight spreading roots and the finer branches.
                        if(j && !openEdges) continue;
                        if(v.material.z>0) {
                            const auto [it,inserted]=stemUV.try_emplace({p.x,p.y,p.z},Vector2{v.material.x,v.material.y});
                            if(!inserted) {
                                const float du=v.material.x-it->second.x;
                                require(std::abs(std::remainder(du,1.f))<1.e-5f && v.material.y==it->second.y,
                                        "Adjacent trunk rings must agree on both bark coordinates");
                                wraps+=std::abs(du)>.9f;
                            }
                        }
                        stemTop=std::max(stemTop,p.z);
                        stemBase=std::min(stemBase,p.z);
                        const auto q=tree[j-j%3+(j+1)%3].position;
                        std::array<float,6> edge{p.x,p.y,p.z,q.x,q.y,q.z};
                        if(std::tie(p.x,p.y,p.z)>std::tie(q.x,q.y,q.z))
                            std::rotate(edge.begin(),edge.begin()+3,edge.end());
                        const int uses=++edges[edge];
                        openEdges+=uses==1 ? 1 : -1;
                    }
                    require(!openEdges && stemBase<-.23f && stemTop>.45f &&
                            std::ranges::all_of(edges,[](const auto& e){return e.second==2;}),
                            "Every trunk edge must belong to exactly two triangles");
                    require(wraps>=3 && outward>10 && descending>10,"Bark wraps stems and follows branches and roots");
                    require(downhill>=24 && tree.size()<=13000,"Descending roots within the wood budget");
                    const auto layout=EngineScene::leafLayout(species);
                    const auto kind=foliage::speciesOf(species);
                    const float radius=1.1f*foliage::forms[kind].width;
                    const auto limits=foliage::leafRanges[kind];
                    require(layout.size()>=(kind==foliage::banana ? 15u : 1800u) && layout.size()<10500,
                            "Dense individual leaf stream within a bounded instance budget");
                    for(const auto& leaf:layout) {
                        const auto w=leaf.acrossTint;
                        const float length=1000*foliage::inkLength*Vector3Length(leaf.axis);
                        const float width=2000*foliage::inkWidth*Vector3Length({w.x,w.y,w.z});
                        require(length>=limits.minLength-.001f && length<=limits.maxLength+.001f &&
                                width>=limits.minWidth-.001f && width<=limits.maxWidth+.001f,
                                "Real blade length and width must respect the species, excluding stamp margins");
                        require(Vector3LengthSqr(Vector3CrossProduct(leaf.axis,{w.x,w.y,w.z}))>1.e-16f &&
                                w.w>0 && w.w<1.6f,"Each leaf needs a non-degenerate blade and pigment");
                        for(float x:{-1.f,1.f}) for(float y:{0.f,1.f}) {
                            const auto p=leaf.corner(x,y,foliage::captureHeight_m(kind));
                            require(p.z>=-.25f && p.z<=1.05f && p.x*p.x+p.y*p.y<=radius*radius,
                                    "Entire blade inside the capture, including rolled tips");
                        }
                    }
                }
                EngineScene::IndexedScenery indexed;
                for(int i=0;i<EngineScene::lodCount;++i) {
                    const auto first=indexed.indices.size(),base=indexed.vertices.size();
                    indexed.append(models[i]);
                    require(indexed.indices.size()-first==models[i].size(),"Keep all scenery triangles");
                    if(i==EngineScene::treeCard || i==EngineScene::houseCard || i==EngineScene::towerCard ||
                       i>=EngineScene::grassTuft)
                        require(indexed.vertices.size()-base==models[i].size()/6*4,"Only four transforms per card");
                    if(i==EngineScene::grassClose)
                        require(indexed.vertices.size()-base==models[i].size()/9*5,"Share the articulated ribbon joints");
                    for(size_t j=0;j<models[i].size();++j) {
                        const auto& original=models[i][j];
                        const auto& packed=indexed.vertices.at(indexed.indices[first+j]);
                        require(Vector3Equals(original.position,packed.position) && Vector3Equals(original.normal,packed.normal) &&
                                Vector4Equals(original.material,packed.material) && original.part==packed.part,
                                "Indexing must preserve all vertex attributes and winding");
                    }
                }
                for(int i=EngineScene::detailedHouse;i<EngineScene::detailedTower;++i) {
                    int walls=0;
                    float peak=0;
                    for(auto v:models[i]) {
                        peak=std::max(peak,v.position.z);
                        require(v.position.z>=0 && Vector3Length(v.normal)>.99f,
                                "No foundation or degenerate faces in the baked house model");
                        if(v.material.w==-6) {
                            require(Vector3DotProduct(v.position,v.normal)>.99f,"Windows face outwards");
                            ++walls;
                        }
                    }
                    require(walls==24 && peak==2.f,
                            "Four lit walls and a roof that reaches mapped height at every LOD");
                }
                {
                    const auto& base=models[EngineScene::buildingBase];
                    require(base.size()==24,"A basement has four walls and no overlapping cap");
                    for(const auto& v:base)
                        require((v.position.z==0 || v.position.z==-1) && v.normal.z==0 &&
                                Vector3DotProduct(v.position,v.normal)>.99f,"Outward basement sides end at grade");
                    const auto lod=EngineScene::detailedTower;
                    int windows=0;
                    float roof=0;
                    for(const auto& v:models[lod]) {
                        require(v.position.z>=0,"No basement in the baked tower model");
                        roof=std::max(roof,v.position.z);
                        if(v.material.w==-10) {
                            ++windows;
                            require(v.material.x==u && v.material.y>0 &&
                                    Vector3DotProduct(v.position,v.normal)>.5f && v.normal.z==0,
                                    "Tower windows belong to the outward walls, not extra pane geometry");
                        } else require(v.material.w==-11 && v.normal.z>=0,
                                       "The crown and exposed terrace rings must face outward");
                    }
                    require(roof==1 && windows>=24,"Tower keeps the full height and four lit facades");
                }
                using Atlas=EngineScene::PlantAtlas;
                const auto atlas=EngineScene::foliageAtlas(models,.36f,scene->cardSources());
                require(atlas.pixels.size()==Atlas::layerPixels*Atlas::layers && Atlas::views==17 &&
                        Atlas::bearings==8 && Atlas::assets==68 && Atlas::buildings==6 && Atlas::layers<=256 &&
                        Atlas::interval==std::chrono::minutes(5),"Two rings plus a pole per asset, refreshed off-thread");
                constexpr int n=Atlas::side;
                require(Atlas::trafficView({0,-1,0},0)==0 &&
                        Atlas::trafficView({1,0,0},0)==Atlas::trafficBearings/4 &&
                        Atlas::trafficView({1,0,0},1.57079633f)==0 &&
                        Atlas::trafficView({-.01f,-1,0},0)==0 &&
                        Atlas::trafficView({0,0,1},2)==Atlas::trafficViews-1,
                        "A single car view in model space, including the wrap seam and pole");
                for(int i=0;i<EngineScene::trafficDesigns;++i) {
                    const auto& src=scene->cardSources()[EngineScene::sevenCard-EngineScene::hangarCard+i];
                    const auto& body=EngineScene::trafficCarModels()[i].body;
                    require(src && !src->mesh.empty(),"Traffic billboard has a captured model");
                    // Undo the atlas crop. The front and rear of the shared
                    // coachwork must be in the same frame as the mesh.
                    const auto byX=[](const auto& v){return v.position.x;};
                    const auto [rear,front]=std::ranges::minmax_element(body,{},byX);
                    for(auto it:{rear,front}) {
                        const auto& v=src->mesh.at(it-body.begin());
                        require(Vector3Distance(Vector3Add(v.position,src->centre),it->position)<.001f*u,
                                "Traffic cards and meshes share an origin and heading");
                    }
                }
                std::array<bool,Atlas::frames> seen{};
                for(int s=0;s<foliage::count;++s) {
                    const auto* layer=atlas.pixels.data()+s*Atlas::layerPixels;
                    for(int mode=3;mode<Atlas::planes;++mode) {
                        int ink=0,low=255,high=0,across=0,along=0;
                        constexpr int period=n-16;
                        for(int y=0;y<n;++y) for(int x=0;x<n;++x) {
                            const auto* p=layer+(y*Atlas::planes+mode)*n+x;
                            ink+=p->a!=0;
                            if(x>=Atlas::leafSide || y>=Atlas::leafSide)
                                require(!p->a,"Leaf ink stays inside its reduced sprite tile");
                            low=std::min(low,int(p->b));
                            high=std::max(high,int(p->b));
                            if(x && y && mode==3) {
                                across+=std::abs(p->b-p[-1].b);
                                along+=std::abs(p->b-p[-n*Atlas::planes].b);
                            }
                            if(x+period<n) require(p->b==p[period].b,"Bark must wrap around the branch");
                            if(y+period<n) require(p->b==p[period*n*Atlas::planes].b,"Bark must tile along the branch");
                        }
                        require(high-low>5,"Species bark must have both tone and relief");
                        if(mode==3 && s==foliage::palm) require(along>across,"Palm scars ring the stem");
                        if(mode==3 && s==foliage::coastRedwood) require(across>along,"Redwood fibres grow lengthwise");
                        constexpr int leaf=Atlas::leafSide;
                        static_assert(leaf==32);
                        require(ink>leaf*leaf/5 && ink<leaf*leaf*9/10,"Single leaf cutout with a transparent border");
                        int starts=0;
                        for(int x=1;x<leaf;++x) {
                            const auto* p=layer+(leaf/2*Atlas::planes+mode)*n+x;
                            starts+=p->a && !p[-1].a;
                        }
                        require(starts==1,"Each stamp has a single blade, not a spray");
                    }
                    const auto first=Atlas::frame(s,0),second=Atlas::frame(s+foliage::count,0);
                    const auto* a=atlas.pixels.data()+Atlas::layer(first)*Atlas::layerPixels+Atlas::offset(first);
                    const auto* b=atlas.pixels.data()+Atlas::layer(second)*Atlas::layerPixels+Atlas::offset(second);
                    int different=0,patterned=0;
                    for(int y=0;y<n/2;++y) for(int x=0;x<n/2;++x) {
                        const int k=y*n*Atlas::planes+x;
                        different+=a[k].a!=b[k].a;
                        patterned+=a[k].a==255 && !a[k].r && std::abs(int(a[k].g)-170)>2;
                    }
                    if(s==foliage::oak) require(patterned>10,"Tree captures must include the bark markings");
                    require(different>50,"Each species needs distinct silhouettes for its two variants");
                }
                for(int frame=Atlas::objectStart;frame<Atlas::frames;++frame) {
                    seen[frame]=true;
                    const auto* p=atlas.pixels.data()+Atlas::layer(frame)*Atlas::layerPixels+Atlas::offset(frame);
                    int opaque=0;
                    for(int y=0;y<n/2;++y) for(int x=0;x<n/2;++x)
                        opaque+=p[y*n*Atlas::planes+x].a!=0;
                    require(opaque>20,"Each object has genuine ground, elevated and overhead captures");
                }
                require(models[EngineScene::crossingGate].size()>300 &&
                        models[EngineScene::crossingCard].size()==12,"Two quads replace each articulated gate");
                for(int view=0;view<Atlas::views;++view) {
                    const int frame=Atlas::crossingStart+view;
                    seen[frame]=true;
                    const auto* p=atlas.pixels.data()+Atlas::layer(frame)*Atlas::layerPixels+Atlas::offset(frame);
                    int pixels=0,lenses=0;
                    for(int y=0;y<n/2;++y) for(int x=0;x<n/2;++x) {
                        const int k=y*n*Atlas::planes+x;
                        pixels+=p[k].a!=0;
                        lenses+=p[k+n].a!=0;
                    }
                    require(pixels>40,"Bake the crossing post from all side and aerial angles");
                    if(view==4) require(lenses>0 && lenses<pixels/4,"Only signal lenses should flash on the distant card");
                }
                for(int asset=0;asset<Atlas::assets+Atlas::buildings;++asset) {
                    const auto capture=[&](int view) {
                        const int frame=Atlas::frame(asset,view);
                        return atlas.pixels.data()+Atlas::layer(frame)*Atlas::layerPixels+Atlas::offset(frame);
                    };
                    for(int view=0;view<Atlas::views;++view) {
                        const int frame=Atlas::frame(asset,view);
                        require(frame>=0 && frame<Atlas::frames && !seen[frame],"Each view has a unique atlas address");
                        seen[frame]=true;
                        const bool packed=frame>=Atlas::fullLayers;
                        const int width=packed ? n/2 : n;
                        const auto* p=capture(view);
                        int opaque=0,up=0,roof=0,invalidSlopes=0,canopy=0;
                        for(int y=0;y<width;++y) for(int x=0;x<width;++x) {
                            const int k=y*n*Atlas::planes+x;
                            opaque+=p[k].a>0;
                            up+=p[k].r && p[k+n].b>150;
                            roof+=p[k].a && p[k].r;
                            if(asset<foliage::assets) {
                                const int leaf=p[k+2*n].b;
                                require(leaf<=p[k].a,"Leaf persistence stays within the silhouette");
                                canopy+=leaf>0;
                            }
                            if(asset>=Atlas::assets && p[k].a) {
                                const auto slope=p[k+n];
                                // The shader supplies wall normals. Only roof
                                // texels should contribute a tilt to a mip.
                                invalidSlopes+=slope.b<=128 || (!p[k].r &&
                                    (slope.r!=128 || slope.g!=128 || slope.b!=255));
                            }
                        }
                        require(opaque>40,"Every capture must contain geometry");
                        if(asset<foliage::assets && canopy<=width*width/32)
                            throw std::runtime_error("Missing canopy: asset "+std::to_string(asset)+
                                " view "+std::to_string(view)+" covered "+std::to_string(canopy)+" texels");
                        require(!invalidSlopes,"Wall and trim normals must not darken filtered roof texels");
                        if(view==16 && asset>=Atlas::assets) {
                            require(up>200 && roof>200,"Aerial buildings must expose their actual roof geometry");
                            require(opaque==width*width,"No cracks along the shared edges of a top-down building");
                        }
                        if(packed) {
                            const auto* last=atlas.pixels.data()+(Atlas::layer(frame)+1)*Atlas::layerPixels-5*Atlas::planes;
                            require(last[Atlas::offset(frame,2)].a,
                                    "Every packed view survives to its own 1x1 mip");
                        }
                    }
                    // Equal opaque counts need not mean identical views.
                    // Compare the actual projected depths, including roofs.
                    const auto* pole=capture(16);
                    for(int bearing=0;bearing<Atlas::bearings;++bearing) {
                        const auto* tilted=capture(8+bearing);
                        int changed=0;
                        for(int y=0;y<n/2;++y) for(int x=0;x<n/2;++x) {
                            const int k=y*n*Atlas::planes+x;
                            changed+=pole[k].b!=tilted[k].b;
                        }
                        require(changed>40,"Each elevated view must be distinct from the pole");
                    }
                }
                for(int asset=0;asset<Atlas::assets;++asset) for(int view=0;view<8;++view) {
                    const auto sideView=[&](int angle) {
                        const int frame=Atlas::frame(asset,angle);
                        return atlas.pixels.data()+Atlas::layer(frame)*Atlas::layerPixels+Atlas::offset(frame);
                    };
                    const auto* p=sideView(view);
                    const auto* next=sideView((view+1)%8);
                    const bool tree=asset<foliage::assets;
                    const int width=tree?n/2:n;
                    int opaque=0,wood=0,leaves=0,casters=0,different=0,sloped=0;
                    for(int y=0;y<width;++y) for(int x=0;x<width;++x) {
                        const int k=y*n*Atlas::planes+x;
                        opaque+=p[k].a>0;
                        wood+=tree ? p[k+n].a>0 : p[k].a && p[k].g;
                        leaves+=p[k].a && p[k].r;
                        sloped+=p[k].a && std::abs(int(p[k+n].r)-128)>4;
                        casters+=p[k+2*n].a && p[k+2*n].r;
                        different+=p[k].b!=next[k].b;
                    }
                    require(opaque>width*width/55 && opaque<width*width && leaves>width*width/165 && wood>0 && sloped>10,
                            "Capture cutouts with distinct materials and surface normals");
                    require(different>width*width/165 && casters>width*width/165,"Each direction must capture geometry and light-space depth");
                    const int frame=Atlas::frame(asset,view);
                    const auto* last=atlas.pixels.data()+(Atlas::layer(frame)+1)*Atlas::layerPixels-(tree?5:1)*Atlas::planes;
                    if(tree) last+=Atlas::offset(frame,2);
                    require(last[0].a && last[tree?4:2].a,
                            "Coverage must survive down to the last view and shadow mip");
                }
                const auto overhead=EngineScene::foliageAtlas(models,1.f);
                int changedDepth=0;
                for(int y=0;y<n;++y) for(int x=0;x<n;++x) {
                    const int k=y*n*Atlas::planes+x;
                    require(atlas.pixels[k].b==overhead.pixels[k].b,"Light motion cannot rotate the camera cutout");
                    changedDepth+=atlas.pixels[k+2*n].r!=overhead.pixels[k+2*n].r;
                }
                require(changedDepth>100,"A higher sun must change the projected canopy shadows");
                auto detail=std::make_shared<world::MapTile>();
                detail->key=world::tileFor(scene->locationAt(flight),14);
                auto part=world::tileUv(detail->key,scene->locationAt(flight));
                detail->buildings.push_back({float(part[0]),float(part[1]),.02f,.01f,0,45,5});
                world::MapWindow parts{};
                parts[world::MapTile::slot(detail->key)]=detail;
                scene->setMapWindow({},parts);
                scene->build(state);
                scene->selectScenery(flight,{});
                require(housesAt(EngineScene::detailedHouse).size()==1,
                        "A nearby detail tile can render before its shoreline arrives");
                scene->setMapWindow(maps);
                scene->build(state);
                auto before=scene->terrainRevision();
                scene->setMapWindow(maps,parts);
                scene->build(state);
                scene->selectScenery(flight,{});
                const auto raised=housesAt(EngineScene::detailedHouse);
                require(batches[EngineScene::buildingBase].empty(),"Do not fill the space below raised building parts");
                require(before==scene->terrainRevision() && raised.size()==1 && raised.front().sizeTint.w<0 &&
                        std::abs(raised.front().sizeTint.z-40*u)<.01f,
                        "Detailed parts replace parent buildings without rebuilding terrain");
                {
                    auto warehouse=std::make_shared<world::MapTile>(*detail);
                    warehouse->buildings.front().length=.24f;
                    warehouse->buildings.front().bottom=0;
                    parts[world::MapTile::slot(warehouse->key)]=warehouse;
                    scene->setMapWindow(maps,parts);
                    scene->build(state);
                    scene->selectScenery(flight,reduced);
                    const auto hall=housesAt(EngineScene::detailedHouse).at(0);
                    const auto p=hall.positionAngle,s=hall.sizeTint;
                    const Vector3 center{p.x,p.y,p.z+.5f*s.z};
                    const auto inspect=[&](float distance) {
                        scene->selectScenery(Vector3Add(center,{distance*std::cos(p.w),distance*std::sin(p.w),0}),reduced);
                    };
                    require(s.x>130*u,"Warehouse must extend well into the adaptive billboard band");
                    inspect(255*u);
                    require(housesAt(EngineScene::detailedHouse).size()==1 && batches[EngineScene::houseCard].empty(),
                            "An end-on warehouse still close to the eye needs its solid footprint");
                    inspect(2.2f*s.x);
                    require(housesAt(EngineScene::detailedHouse).empty() && batches[EngineScene::houseCard].size()==1 &&
                            batches[EngineScene::buildingBase].empty(),"Return to just one quad once the footprint fits");
                }
                auto high=std::make_shared<world::MapTile>(*detail);
                high->buildings.front().height=365;
                parts[world::MapTile::slot(high->key)]=high;
                scene->setMapWindow(maps,parts);
                scene->build(state);
                scene->selectScenery(flight,{});
                require(housesAt(EngineScene::detailedHouse).empty() && batches[EngineScene::detailedTower].size()==1 &&
                        batches[EngineScene::buildingBase].empty() &&
                        std::abs(batches[EngineScene::detailedTower].front().sizeTint.z-360*u)<.01f,
                        "A raised tower replaces the parent without a basement spanning its open ground floor");
                const auto foot=batches[EngineScene::detailedTower].front().positionAngle;
                const Vector3 crown{foot.x,foot.y,foot.z+360*u};
                scene->selectScenery(crown,{});
                require(batches[EngineScene::detailedTower].size()==1,"Close to a tower top still needs full detail");
                scene->selectScenery(Vector3Add(crown,{445*u,0,0}),{});
                require(batches[EngineScene::detailedTower].size()==1,"Tower detail should match houses");
                scene->selectScenery(Vector3Add(crown,{795*u,0,0}),{});
                require(batches[EngineScene::detailedTower].size()==1,"Full tower at 795 m");
                scene->selectScenery(Vector3Add(crown,{995*u,0,0}),{});
                require(batches[EngineScene::detailedTower].size()==1,"Full tower until billboard switch");
                scene->selectScenery(Vector3Add(crown,{1005*u,0,0}),{});
                require(batches[EngineScene::detailedTower].empty() && batches[EngineScene::towerCard].size()==1,
                        "Only one tower card immediately past the mesh transition");
                scene->selectScenery(Vector3Add(crown,{28795*u,0,0}),{});
                require(batches[EngineScene::towerCard].size()==1 && batches[EngineScene::detailedTower].empty(),
                        "Skyscraper skyline uses cards rather than submitting both models");
                scene->selectScenery(Vector3Add(crown,{28805*u,0,0}),{});
                require(batches[EngineScene::towerCard].empty(),"Cull towers beyond 28800 m by default");
                scene->setMapWindow(maps,{});
                scene->build(state);
                scene->selectScenery(flight,{});
                require(batches[EngineScene::detailedTower].empty() && housesAt(EngineScene::detailedHouse).size()==1,
                        "Only the temporary parent footprint remains when detail is unavailable");
                {
                    auto tileWithGaps=std::make_shared<world::MapTile>();
                    tileWithGaps->key=tile->key;
                    world::mvt::Routes network(tile->key);
                    int remaining=100000;
                    network.add(*tileWithGaps,{{40,240},{400,240}},6,false,false,remaining);
                    network.add(*tileWithGaps,{{60,237},{240,243}},4,true,false,remaining);
                    network.add(*tileWithGaps,{{365,160},{365,239.9375f}},4,true,false,remaining);
                    network.add(*tileWithGaps,{{300,160},{300,239.75f}},4,true,false,remaining);
                    network.add(*tileWithGaps,{{280,160},{280,239.625f},{280,270}},4,true,false,remaining);
                    network.add(*tileWithGaps,{{320,160},{320,239}},4,true,false,remaining);
                    network.finish(*tileWithGaps);
                    require(tileWithGaps->levelCrossings.size()==4 &&
                            std::ranges::all_of(tileWithGaps->levelCrossings,[](const auto& s) {
                                return s.centre.x!=320 && std::abs(s.centre.y-240)<.001f;
                            }),
                            "Recover shallow, quantized and in-pavement endpoints, not a road-width near miss");
                }
                auto crossing=std::make_shared<world::MapTile>();
                crossing->key=tile->key;
                constexpr float cx=256,cy=256;
                {
                    auto tileWithBranch=std::make_shared<world::MapTile>();
                    tileWithBranch->key=tile->key;
                    world::mvt::Routes network(tile->key);
                    int remaining=100000;
                    network.add(*tileWithBranch,{{80,cy},{330,cy},{420,cy}},8,false,true,remaining);
                    // One real T, a near miss, a road below the deck, a
                    // split four-way crossing and an unrelated railway.
                    network.add(*tileWithBranch,{{140,100},{140,cy}},6,false,false,remaining);
                    network.add(*tileWithBranch,{{190,100},{190,cy-1}},6,false,false,remaining);
                    network.add(*tileWithBranch,{{240,100},{240,cy}},6,false,false,remaining,0,{},-1);
                    network.add(*tileWithBranch,{{330,100},{330,cy},{330,400}},6,false,true,remaining);
                    network.add(*tileWithBranch,{{370,100},{370,cy}},4,true,true,remaining);
                    network.finish(*tileWithBranch);
                    require(tileWithBranch->roadJunctions.size()==1 &&
                            tileWithBranch->roadJunctions.front().centre.x==140,
                            "Require a terminating road on a matching layer, not just intersecting pavement");
                }
                const auto center=scene->terrainFrame().toLocal(world::tileCenter(tile->key));
                {
                    using Tile=world::MapTile;
                    using Sign=Tile::TrafficSign;
                    auto town=std::make_shared<Tile>();
                    town->key=tile->key;
                    world::mvt::Routes road(town->key);
                    int left=100000;
                    road.add(*town,{{80,cy},{330,cy},{440,cy}},11,false,false,left);
                    road.add(*town,{{cx,cy-50},{cx,cy}},9,false,false,left);
                    road.add(*town,{{310,cy},{310,cy-45}},9,false,false,left,0,{},0,{1});
                    road.add(*town,{{330,cy-50},{330,cy},{330,cy+50}},10,false,false,left);
                    road.add(*town,{{345,cy},{345,cy+50}},7,false,false,left,0,{},-1);
                    road.finish(*town);
                    const auto count=[&](Sign::Kind kind) {
                        return std::ranges::count_if(town->signs,[&](const auto& s){return s.kind==kind;});
                    };
                    require(count(Sign::stop)==1 && count(Sign::yield)==2,
                            "Only inbound minor arms at shared nodes receive priority controls");
                    world::mvt::Ground zoning;
                    zoning.zones.resize(side*side);
                    for(int y=0;y<side;++y) for(int x=210;x<side;++x)
                        zoning.zones[y*side+x]=world::mvt::Ground::developed;
                    world::mvt::signLimits(*town,road,zoning);
                    town->places.push_back({{cx,cy},"Pilis",2000});
                    require(count(Sign::enter)==1 && count(Sign::exit)==1 && count(Sign::speed)>=2,
                            "Paired entry/exit names and changed speeds at a built-up boundary");
                    maps[Tile::slot(tile->key)]=town;
                    scene->setMapWindow(maps);
                    scene->build(state);
                    const Vector3 centre{float(center.east_m)*u,float(center.north_m)*u,0};
                    scene->selectScenery(centre,{});
                    const auto& posts=batches[EngineScene::signPost];
                    require(!posts.empty(),"Place near signs on the verge");
                    bool entry=false,exit=false;
                    scene->selectScenery(Vector3Add(centre,{0,0,700*u}),{});
                    for(const auto& item:batches[EngineScene::signCard]) {
                        int kind=int(std::bit_cast<unsigned>(item.sizeTint.x)>>24)-1;
                        if(kind!=Sign::enter && kind!=Sign::exit) continue;
                        require((std::bit_cast<unsigned>(item.sizeTint.x)&63)==26,"Keep the settlement initial on the billboard");
                        entry|=kind==Sign::enter && item.positionAngle.y<centre.y;
                        exit|=kind==Sign::exit && item.positionAngle.y>centre.y;
                    }
                    require(posts.empty() && entry && exit,"Separate approach sides survive the billboard switch");
                }
                {
                    // Neither tile alone sees a junction. Two different
                    // approaches share one node, with no provider buffer.
                    using Tile=world::MapTile;
                    auto west=std::make_shared<Tile>(),east=std::make_shared<Tile>();
                    east->key=west->key=tile->key;
                    ++east->key.x;
                    world::mvt::Routes roads(west->key),rails(east->key);
                    int remaining=100000;
                    roads.add(*west,{{460,cy},{512,cy}},7,false,false,remaining);
                    roads.add(*west,{{512,cy},{460,cy-52}},4,false,false,remaining,0,{.unpaved=true});
                    roads.add(*west,{{460,cy+12},{512,cy+12}},9,false,false,remaining,0,{},-1);
                    roads.add(*west,{{460,cy+18},{512,cy+18}},9,false,true,remaining);
                    rails.add(*east,{{0,cy-50},{0,cy},{0,cy+50}},4,true,false,remaining);
                    roads.finish(*west);
                    rails.finish(*east);
                    world::MapWindow both{};
                    both[Tile::slot(west->key)]=west;
                    both[Tile::slot(east->key)]=east;
                    const auto seam=scene->terrainFrame().toLocal(world::tileCoordinate(east->key,0,.5));
                    const Vector3 eye{float(seam.east_m)*u,float(seam.north_m)*u,10*u};
                    scene->setObserver(eye);
                    scene->setMapWindow(both);
                    scene->build(state);
                    scene->selectScenery(eye,{});
                    const auto& sites=scene->levelCrossings();
                    require(sites.size()==2 && sites[0].id!=sites[1].id &&
                            Vector2Distance(sites[0].centre,sites[1].centre)<.1f &&
                            batches[EngineScene::crossingGate].size()==4 &&
                            !batches[EngineScene::trackCrossing].empty(),
                            "Both streets at a shared seam node need gates and infill, not the bridge or underpass");
                    both[Tile::slot(west->key)].reset();
                    scene->setMapWindow(both);
                    scene->build(state);
                    scene->selectScenery(eye,{});
                    require(sites.empty() && batches[EngineScene::trackCrossing].empty(),
                            "Unload inferred seam crossings with the neighbouring road");
                    // Opposite digitisation and one packed sample of seam
                    // disagreement must not place a second set of gates.
                    auto buffered=std::make_shared<Tile>();
                    buffered->key=east->key;
                    world::mvt::Routes overlap(buffered->key);
                    overlap.add(*buffered,{{.0625f,cy-50},{.0625f,cy+50}},4,true,false,remaining);
                    overlap.add(*buffered,{{52,cy},{-1,cy}},7,false,false,remaining);
                    overlap.finish(*buffered);
                    both[Tile::slot(east->key)]=buffered;
                    both[Tile::slot(west->key)]=west;
                    scene->setMapWindow(both);
                    scene->build(state);
                    require(sites.size()==2,"Deduplicate the buffered road while retaining the other road axis");
                }
                {
                    auto skew=std::make_shared<world::MapTile>();
                    skew->key=tile->key;
                    world::mvt::Routes network(skew->key);
                    int remaining=100000;
                    network.add(*skew,{{100,cy},{400,cy}},9,false,false,remaining);
                    network.add(*skew,{{cx-40,cy-2},{cx+40,cy+2}},4,true,false,remaining);
                    network.add(*skew,{{cx,200},{cx,300}},4,true,false,remaining,0,{},1);
                    network.finish(*skew);
                    maps[world::MapTile::slot(tile->key)]=skew;
                    const Vector3 eye{float(center.east_m)*u,float(center.north_m)*u,10*u};
                    scene->setObserver(eye);
                    scene->setMapWindow(maps);
                    scene->build(state);
                    scene->selectScenery(eye,{});
                    const auto& panels=batches[EngineScene::trackCrossing];
                    require(std::ranges::any_of(panels,[&](const auto& b) {
                                return std::abs(b.positionAngle.x-eye.x)>85*u;
                            }) && std::ranges::all_of(panels,[&](const auto& b) {
                                return std::abs(b.positionAngle.x-b.sizeTint.x)>.4f*u;
                            }),"Embed the full oblique crossing, never the nearby track on another layer");
                }
                {
                    auto level=std::make_shared<world::MapTile>();
                    level->key=tile->key;
                    world::mvt::Routes network(level->key);
                    int remaining=1000000;
                    network.add(*level,{{100,cy},{cx,cy},{400,cy}},6,false,false,remaining);
                    network.add(*level,{{cx,100},{cx,cy},{cx,400}},4,true,false,remaining);
                    network.add(*level,{{180,100},{180,400}},4,true,true,remaining);
                    network.add(*level,{{360,100},{360,400}},4,true,false,remaining,0,{},1);
                    network.add(*level,{{100,120},{400,120}},8,false,false,remaining,world::mvt::Routes::taxi);
                    network.add(*level,{{130,100},{130,400}},4,true,false,remaining);
                    level->cover[256*side+130]=level->cover[255*side+130]=
                        level->cover[255*side+129]=level->cover[256*side+129]=world::MapTile::water;
                    network.finish(*level);
                    require(level->levelCrossings.size()==1 && level->levelCrossings[0].centre.x==cx,
                            "Only one crossing at a shared node; exclude overpasses, separated layers, water and taxiways");
                    maps[world::MapTile::slot(tile->key)]=level;
                    scene->setMapWindow(maps);
                    scene->build(state);
                    require(scene->levelCrossings().size()==1,"Place the crossing on the terrain");
                    const auto site=scene->levelCrossings().front();
                    const Vector3 eye{site.centre.x*u,site.centre.y*u,site.posts[0].foot.z*u};
                    scene->setObserver(eye);
                    scene->build(state);
                    scene->selectScenery(eye,{});
                    const auto& plain=batches[EngineScene::trackBed];
                    const auto& inset=batches[EngineScene::trackCrossing];
                    require(!plain.empty() && !inset.empty(),"Generate both open and embedded track sections");
                    for(auto model:{EngineScene::trackBed,EngineScene::trackCrossing}) {
                        for(float side:{-1.f,1.f}) {
                            float face=1;
                            for(const auto& v:models[model]) {
                                const float y=side*v.position.y;
                                if(v.position.z>=railway::crown-.0061f && y>0)
                                    face=std::min(face,y);
                            }
                            require(std::abs(face-.7175f)<.0001f,"Both swept profiles use 1435 mm inside gauge");
                        }
                    }
                    require(std::ranges::any_of(plain,[&](const auto& bed) {
                        return Vector4Equals(bed.sizeTint,inset.front().positionAngle);
                    }),"Crossing panels start on exactly the same ring where the open track stops");
                    const auto& bay=inset[inset.size()/2];
                    const Vector2 middle{(bay.positionAngle.x+bay.sizeTint.x)/(2*u),
                                         (bay.positionAngle.y+bay.sizeTint.y)/(2*u)};
                    const float datum=(bay.positionAngle.z+bay.sizeTint.z)/(2*u);
                    scene->truck.settle(datum);
                    const float deck=scene->truckSurface(middle.x,middle.y).height;
                    const auto crossingRoad=scene->roadMesh().contact(middle,u);
                    require(crossingRoad && std::abs(crossingRoad->height-deck)<.025f,
                            "Embed the crossing slab in the road rather than leaving a step above it");
                    require(std::abs(deck-datum-railway::panel)<.01f &&
                            std::abs(scene->truckSurface(middle.x+railway::axis,middle.y).height-deck)<.025f,
                            "Panel infill carries a tire nearly flush with the rails");
                    const auto& run=plain[plain.size()/4];
                    const float rx=run.positionAngle.x/u,ry=run.positionAngle.y/u;
                    scene->truck.settle(run.positionAngle.z/u);
                    const auto bump=scene->truckSurface(rx+railway::axis,ry).height;
                    require(bump>scene->truckSurface(rx,ry).height+.10f,
                            "Unprotected steel rail must lift the tire above the ties");
                    scene->selectScenery(Vector3Add(eye,{0,0,400*u}),{});
                    require(plain.empty() && inset.empty() &&
                            scene->truckSurface(rx+railway::axis,ry).height==bump,
                            "Switch to ground paint without unloading physical rails");
                    scene->selectScenery(Vector3Add(eye,{995*u,0,0}),{});
                    require(batches[EngineScene::crossingGate].size()==2 && batches[EngineScene::crossingCard].empty(),
                            "Both approaches have gate meshes within 1 km");
                    scene->selectScenery(Vector3Add(eye,{1005*u,0,0}),{});
                    require(batches[EngineScene::crossingCard].size()==2 && batches[EngineScene::crossingGate].empty(),
                            "Switch both gates to billboards beyond 1 km");
                    require(scene->setCrossingClosed(site.id,true),"A dispatcher must be able to request closure");
                    scene->build(state,nullptr,6.f);
                    scene->selectScenery(eye,{});
                    require(scene->crossingState(site.id).closed() &&
                            std::abs(batches[EngineScene::crossingGate].front().sizeTint.w)<.16f,
                            "Both the controller and the visible boom must close");
                    auto& car=scene->truck;
                    const auto drive=[&] {
                        car.park();
                        car.driving=true;
                        car.parking=false;
                        car.heading=0;
                        car.x=site.centre.x-6.4f;
                        car.y=site.centre.y;
                        car.settle(scene->terrainHeightAt({car.x*u,car.y*u,0})/u);
                        car.speed=12;
                        scene->advanceTruck(.06f,{});
                    };
                    drive();
                    require(car.blocked && car.speed<1,"The lowered arm must block the approaching truck");
                    scene->toggleNearestCrossing();
                    scene->build(state,nullptr,4.f);
                    drive();
                    require(!car.blocked && car.speed>8,"An open gate must clear the traffic lane");
                    // Begin with the front axle between the ballast edge and
                    // first rail. A single slow frame spans the whole head.
                    car.park();
                    car.driving=true;
                    car.parking=false;
                    car.heading=0;
                    car.x=rx-1.28f-Car::longitudinal(0);
                    car.y=ry;
                    car.settle(scene->terrainHeightAt({rx*u,ry*u,0})/u);
                    const float startZ=car.body.z;
                    car.speed=19;
                    scene->advanceTruck(.04f,{});
                    require(!car.blocked && car.axles[0].wheels[0].groundZ>startZ+.08f &&
                            car.axles[0].wheels[1].groundZ>startZ+.08f,
                            "A fast truck must load both front tires even between presentation frames");
                    car.park();
                }
                for(int y=0;y<side;++y) for(int x=216;x<296;++x)
                    crossing->cover[y*side+x]=world::MapTile::water;
                int budget=1'000'000;
                world::mvt::Routes track(tile->key);
                track.add(*crossing,{{40,cy},{cx,cy}},4,true,true,budget);
                track.add(*crossing,{{472,cy},{cx,cy}},4,true,true,budget);
                track.add(*crossing,{{211,200},{211,300}},4,true,false,budget);
                track.finish(*crossing);
                track.crossings(*crossing,budget);
                require(crossing->crossings.size()==2,"The two rail ways should meet midstream");
                maps[world::MapTile::slot(tile->key)]=crossing;
                scene->setObserver(flight);
                scene->setMapWindow(maps);
                scene->build(state);
                scene->selectScenery(flight,{});
                require(!batches[EngineScene::bridgeDeck].empty() && !batches[EngineScene::bridgeRail].empty()
                        && batches[EngineScene::bridgeSlab].size()==batches[EngineScene::bridgeDeck].size()
                        && batches[EngineScene::bridgePier].size()>4,"Long split rail crossings need slabs, supports and rails");
                // The GPU now consumes paired cross-sections. Reconstruct
                // chord bounds for tests of grade, reach and vehicle pose.
                const auto bridgeBounds=[&](EngineScene::SceneryLod kind) {
                    std::vector<EngineScene::Instance> result;
                    for(const auto& item:batches[kind]) {
                        const auto s=bridge_layout::Strip::unpack(item,u);
                        result.push_back(s.bounds<EngineScene::Instance>(u,kind==EngineScene::bridgeGuard ? .31f : -.23f));
                    }
                    return result;
                };
                const auto nearDeck=bridgeBounds(EngineScene::bridgeDeck).front().positionAngle;
                scene->selectScenery({nearDeck.x,nearDeck.y,nearDeck.z+2100*u},{});
                require(batches[EngineScene::bridgeDeck].empty() && !batches[EngineScene::deckCard].empty(),
                        "Draw distant spans with instanced impostors only");
                scene->selectScenery(flight,{});
                bool slope=false;
                for(auto& beam:bridgeBounds(EngineScene::bridgeDeck)) {
                    float grade=std::abs(beam.sizeTint.w);
                    slope|=grade>.005f;
                    require(grade<.023f,"Railway ramps should be gentle");
                }
                require(slope,"Bridge approaches must descend to land");
                {
                    using Paint=bridge_layout::RoadPaint;
                    const auto& patch=scene->roadPaint()[world::MapTile::slot(crossing->key)];
                    require(patch && patch->source==crossing,"Rail approaches need terrain paint cuts");
                    auto gpu=crossing->transport;
                    gpu.resize(Paint::capacity);
                    patch->apply(std::span<uint32_t,Paint::capacity>{gpu});
                    constexpr unsigned at=world::mvt::Routes::header+2;
                    require(gpu[at+6]==crossing->transport[at+6],"Leave the independent track below the ramp visible");
                    // Oppositely digitised ways both end at midspan.
                    const auto hidden=[&](float x) {
                        const unsigned record=x<cx ? at : at+3;
                        const float t=1-std::abs(x-cx)/216.f;
                        if(!(gpu[record]&Paint::clipped)) return false;
                        const auto header=Paint::capacity-(gpu[record]>>16);
                        if(header==Paint::capacity) return true;
                        for(unsigned i=1;i<=(gpu[header]&65535);++i) {
                            const auto interval=gpu[header-i];
                            if(t>=(interval&65535)/65535.f && t<=(interval>>16)/65535.f) return true;
                        }
                        return false;
                    };
                    require(!hidden(50) && hidden(211) && hidden(cx) && hidden(301) && !hidden(462),
                            "Replace ground track on both ramps and across the span, not beyond the landings");
                    for(const auto& beam:bridgeBounds(EngineScene::bridgeDeck)) {
                        const auto a=beam.positionAngle;
                        const Vector3 p{a.x,a.y,0};
                        if(a.z+beam.sizeTint.z<=scene->terrainHeightAt(p)) continue;
                        const auto uv=world::tileUv(crossing->key,scene->locationAt(p));
                        require(hidden(float(uv[0]*side)),"Every exposed rail panel should replace the track below");
                    }
                }
                {
                    const auto toe=bridgeBounds(EngineScene::bridgeDeck).back();
                    const auto p=toe.positionAngle,s=toe.sizeTint;
                    const float c=std::cos(p.w),sn=std::sin(p.w);
                    require(s.w<0,"The last approach must reach the road on a descending panel");
                    auto& car=scene->truck;
                    car.park();
                    car.driving=true;
                    car.parking=false;
                    car.heading=p.w;
                    car.x=(p.x+c*s.x)/u;
                    car.y=(p.y+sn*s.x)/u;
                    car.settle(scene->terrainHeightAt({car.x*u,car.y*u,0})/u);
                    scene->selectScenery(flight,{});
                    for(float lane:{-1.f,0.f,1.f}) {
                        const float x=car.x-lane*sn,y=car.y+lane*c;
                        const auto a=scene->truckSurface(x-.1f*c,y-.1f*sn);
                        const auto b=scene->truckSurface(x+.1f*c,y+.1f*sn);
                        const float h=scene->terrainHeightAt({(x-.1f*c)*u,(y-.1f*sn)*u,0})/u;
                        require(a.height>=h-.001f && std::abs(a.height-b.height)<.06f,
                                "Wheels must follow exposed road, not the buried approach panel");
                    }
                    car.park();
                }
                for(auto& pier:batches[EngineScene::bridgePier])
                    require(std::abs(pier.positionAngle.x-center.east_m*u)>74*u,"Keep the central fairway clear");
                {
                    const Vector3 midspan{center.east_m*u,center.north_m*u,nearDeck.z};
                    scene->setObserver(midspan);
                    scene->build(state);
                    scene->selectScenery(midspan,{});
                    const auto& rail=batches[EngineScene::trackBed];
                    require(std::ranges::any_of(rail,[&](const auto& bay) {
                        const auto a=bay.positionAngle;
                        return std::abs(a.x-midspan.x)<u && std::abs(a.y-midspan.y)<u &&
                               std::abs(a.z-midspan.z-.23f*u)<.03f*u;
                    }),"Swept track follows the bridge deck across the wet way split");
                    const auto below=scene->terrainFrame().toLocal(world::tileCoordinate(crossing->key,211./side,cy/double(side)));
                    const Vector3 eye{float(below.east_m)*u,float(below.north_m)*u,nearDeck.z};
                    scene->setObserver(eye);
                    scene->build(state);
                    scene->selectScenery(eye,{});
                    bool upper=false,lower=false;
                    for(const auto& bay:rail) {
                        const auto a=bay.positionAngle,b=bay.sizeTint;
                        if(std::abs(a.x-eye.x)>3*u || std::abs(a.y-eye.y)>3*u) continue;
                        const bool along=std::abs(a.x-b.x)>std::abs(a.y-b.y);
                        const float lift=(a.z-scene->terrainHeightAt({a.x,a.y,0}))/u;
                        require(along ? lift>.5f : std::abs(lift)<.1f,
                                "Only the approach track should climb the rail bridge");
                        upper|=along;
                        lower|=!along;
                    }
                    require(upper && lower,"Keep both the ramp rails and the perpendicular track under them");
                    scene->setObserver(flight);
                }
                {
                    // Exercise the real suspension and obstacle cache, not
                    // just a height query at the end of the slab.
                    auto map=std::make_shared<world::MapTile>();
                    map->key=tile->key;
                    map->cover=crossing->cover;
                    world::mvt::Routes road(map->key);
                    road.add(*map,{{40,cy},{472,cy}},9,false,true,budget);
                    road.add(*map,{{211,200},{211,300}},7,false,false,budget);
                    road.finish(*map);
                    road.crossings(*map,budget);
                    maps[world::MapTile::slot(map->key)]=map;
                    scene->setMapWindow(maps);
                    scene->build(state);
                    scene->selectScenery(flight,{});
                    const auto panels=bridgeBounds(EngineScene::bridgeDeck);
                    require(!panels.empty() && panels.back().sizeTint.w<0,"Road bridge needs a graded landing");
                    require(!batches[EngineScene::roadStripe].empty(),"Mark the divider on a minor road bridge");
                    // One long way runs under both ramps. Check the actual
                    // words consumed by transportation(), including the
                    // visible stretch beyond the toe and a crossing road.
                    const auto& patch=scene->roadPaint()[world::MapTile::slot(map->key)];
                    require(patch && patch->source==map,"Publish paint cuts with the finished bridge");
                    using Paint=bridge_layout::RoadPaint;
                    auto gpu=map->transport;
                    gpu.resize(Paint::capacity);
                    const std::span<uint32_t,Paint::capacity> slot{gpu};
                    patch->apply(slot);
                    constexpr unsigned at=world::mvt::Routes::header+2;
                    require((gpu[at]&Paint::clipped) && gpu[at+3]==map->transport[at+3],
                            "Hide matching segments only, not a road crossing below");
                    const auto header=Paint::capacity-(gpu[at]>>16);
                    require(header<Paint::capacity && (gpu[header]&65535)==2,
                            "Preserve two separate approach intervals on one segment");
                    const auto hidden=[&](float x) {
                        const float t=(x-40)/432.f;
                        for(unsigned i=1;i<=2;++i) {
                            const auto interval=gpu[header-i];
                            if(t>=(interval&65535)/65535.f && t<=(interval>>16)/65535.f) return true;
                        }
                        return false;
                    };
                    require(hidden(211) && hidden(301) && !hidden(80) && !hidden(440),
                            "Clip under both raised approaches and retain the road after landing");
                    patch->restore(slot);
                    require(std::ranges::equal(slot.first(map->transport.size()),map->transport),
                            "Regrading must restore the immutable map, including the divider phase");
                    const auto p=panels.back().positionAngle,s=panels.back().sizeTint;
                    const float c=std::cos(p.w),sn=std::sin(p.w);
                    // The last slab is buried below the downhill shoulder.
                    // Start on exposed deck, not inside the cambered terrain.
                    const auto start=std::find_if(panels.rbegin(),panels.rend(),[&](const auto& beam) {
                        const auto a=beam.positionAngle;
                        return a.z+beam.sizeTint.z>scene->terrainHeightAt({a.x,a.y,0})+.35f*u;
                    });
                    require(start!=panels.rend(),"Start the drive on the raised deck");
                    auto& car=scene->truck;
                    car.park();
                    car.driving=true;
                    car.parking=false;
                    car.heading=p.w;
                    car.x=start->positionAngle.x/u;
                    car.y=start->positionAngle.y/u;
                    car.settle((start->positionAngle.z+start->sizeTint.z)/u);
                    car.speed=10;
                    for(int i=0;i<160 && (car.x-p.x/u)*c+(car.y-p.y/u)*sn<s.x/u+4;++i) {
                        scene->advanceTruck(.04f,{});
                        if(car.blocked || car.water) std::cerr<<"Toe "<<i<<" blocked "<<car.blocked<<" water "<<bool(car.water)
                            <<" distance "<<(car.x-p.x/u)*c+(car.y-p.y/u)*sn-s.x/u<<" z "<<car.body.z<<" end "<<(p.z+s.z)/u
                            <<" contact "<<scene->truckSurface(car.x,car.y).height<<" front "<<car.contacts[0].height<<","<<car.contacts[1].height<<" pitch "<<car.body.pitch<<"\n";
                        require(!car.blocked && !car.water,"No impact or falling through at the bridge toe");
                    }
                    require((car.x-p.x/u)*c+(car.y-p.y/u)*sn>s.x/u+3 && car.speed>5,
                            "The truck must drive off the approach and onto the mapped road");
                    car.park();
                }
                {
                    // Two river arms with an island too short to fit the
                    // descending and ascending ramps on the same road.
                    // Reset the 25 m step from the earlier streaming test:
                    // both river arms must have the same design clearance.
                    scene->setTerrainTile({moved.front(),2,{130,130,130,130}});
                    auto map=std::make_shared<world::MapTile>();
                    map->key=tile->key;
                    for(int y=200;y<312;++y) for(int x=220;x<292;++x)
                        if(x<250 || x>=262) map->cover[y*side+x]=world::MapTile::water;
                    world::mvt::Routes road(map->key);
                    road.add(*map,{{40,cy},{472,cy}},6,false,true,budget);
                    road.finish(*map);
                    road.crossings(*map,budget);
                    maps[world::MapTile::slot(map->key)]=map;
                    scene->setMapWindow(maps);
                    scene->build(state);
                    scene->selectScenery(flight,{});
                    float overIsland=0;
                    for(const auto& deck:bridgeBounds(EngineScene::bridgeDeck)) {
                        const auto p=deck.positionAngle,s=deck.sizeTint;
                        if(std::abs(p.x/u-center.east_m)>4*road.metersPerPixel) continue;
                        overIsland+=2*s.x/u;
                        require(std::abs(s.w)<.001f,"The island must not receive overlapping downhill ramps");
                    }
                    require(std::abs(overIsland-8*road.metersPerPixel)<12,
                            "Join the river spans over the island with one continuous deck");
                    scene->setTerrainTile({moved.front(),2,{155,155,155,155}});
                }
                {
                    // A bend split into separate features with a side arm
                    // listed BETWEEN the halves, as at Margit-hid. The arm
                    // leaves over water and continues on an island.
                    const auto junction=std::make_shared<world::MapTile>();
                    junction->key=tile->key;
                    for(int y=0;y<side;++y) for(int x=216;x<296;++x) {
                        if(y>=248 || x<236 || x>=276)
                            junction->cover[y*side+x]=world::MapTile::water;
                    }
                    world::mvt::Routes network(junction->key);
                    int remaining=100000;
                    network.add(*junction,{{30,cy},{cx,cy}},9,false,true,remaining);
                    network.add(*junction,{{cx,cy},{cx,cy-3}},9,false,true,remaining);
                    network.add(*junction,{{cx,cy-3},{cx,cy-15}},9,false,true,remaining);
                    network.add(*junction,{{cx,175},{cx,cy-15}},6,false,false,remaining);
                    network.add(*junction,{{cx,cy},{cx+18,cy+5},{480,cy+5}},9,false,true,remaining);
                    // A dry-side connection to the approach, a dead end
                    // in the river, and a narrow parallel service lane.
                    network.add(*junction,{{209,175},{209,cy}},6,false,false,remaining);
                    network.add(*junction,{{232,cy},{232,cy-4}},6,false,true,remaining);
                    network.add(*junction,{{30,cy+.5f},{cx,cy+.5f},{cx+18,cy+5.5f},{480,cy+5.5f}},4,false,true,remaining);
                    network.finish(*junction);
                    network.crossings(*junction,remaining);
                    require(junction->roadJunctions.size()==3,"Recognize the T despite split and reversed ways");
                    scene->setTerrainTile({moved.front(),2,{130,130,130,130}});
                    maps[world::MapTile::slot(junction->key)]=junction;
                    scene->setMapWindow(maps);
                    scene->build(state);
                    const Vector3 origin{float(center.east_m)*u,float(center.north_m)*u,0};
                    scene->selectScenery(origin,{});
                    const auto panels=bridgeBounds(EngineScene::bridgeDeck);
                    const auto localY=[&](const auto& beam){ return (beam.positionAngle.y-origin.y)/u; };
                    const auto localX=[&](const auto& beam){ return (beam.positionAngle.x-origin.x)/u; };
                    float top=-1e5f,reach=0;
                    for(const auto& beam:panels) {
                        if(std::abs(localX(beam))>3) continue;
                        const float y=localY(beam);
                        if(y>0 && y<7) top=(beam.positionAngle.z+beam.sizeTint.z)/u;
                        reach=std::max(reach,y);
                        require(std::abs(beam.sizeTint.w)<=.1201f,"Side approach must obey the road grade limit");
                    }
                    const auto spur=[&](float x,float y) {
                        return std::ranges::any_of(panels,[&](const auto& beam) {
                            return std::abs(localX(beam)-(x-cx)*network.metersPerPixel)<3 && localY(beam)>y;
                        });
                    };
                    require(spur(209,80),"Build a dry ramp at a T on an elevated approach");
                    require(!spur(232,10),"Do not build an unfinished branch into open water");
                    require(reach>140 && top>5,"Extend over the channel and down onto the island");
                    const auto guarded=[&](float x,float sign) {
                        return std::ranges::any_of(bridgeBounds(EngineScene::bridgeGuard),[&](const auto& beam) {
                            return std::abs(localX(beam)-(x-cx)*network.metersPerPixel)<6 &&
                                   sign*localY(beam)>4 && std::abs(std::cos(beam.positionAngle.w))>.9f;
                        });
                    };
                    require(guarded(cx,-1),"Keep the opposite side of the host protected");
                    require(guarded(232,1),"Leave the guard intact at an unlanded spur");
                    auto& car=scene->truck;
                    car.park();
                    car.driving=true;
                    car.parking=false;
                    car.heading=PI*.5f;
                    car.x=origin.x/u;
                    car.y=origin.y/u;
                    car.settle(top);
                    scene->selectScenery(origin,{});
                    const auto corner=scene->truckSurface(car.x-5.8f,car.y+5.6f);
                    require(corner.paved && std::abs(corner.height-top)<.05f,"Support the inside wheel on a turn");
                    car.speed=9;
                    for(int i=0;i<40;++i) {
                        scene->advanceTruck(.04f,{});
                        require(!car.blocked && !car.water && std::abs(car.body.z-top)<.2f,
                                "The truck must cross the junction without striking a guard or falling in");
                    }
                    require(car.y-origin.y/u>9,"The junction opening must be drivable");
                    // Walk both wheel lines, refreshing the collision cache
                    // as the truck advances from the deck to dry pavement.
                    float previous[2]={top,top};
                    for(int i=0;i<=int(reach+14);++i) {
                        car.y=origin.y/u+i;
                        scene->selectScenery(origin,{});
                        for(int j=0;j<2;++j) {
                            auto g=scene->truckSurface(car.x+(j?1.f:-1.f),car.y);
                            if(!g.paved || std::abs(g.height-previous[j])>.122f)
                                std::cerr<<"Side landing at "<<i<<" / "<<reach<<" lane "<<j<<" paved "<<g.paved
                                         <<" from "<<previous[j]<<" to "<<g.height<<"\n";
                            require(g.paved && std::abs(g.height-previous[j])<=.122f,
                                    "Continuous wheel support down the side arm and through its buried toe");
                            previous[j]=g.height;
                        }
                    }
                    car.park();
                    scene->selectScenery(Vector3Add(origin,{0,0,1800*u}),{});
                    require(std::ranges::any_of(bridgeBounds(EngineScene::deckCard),[&](const auto& b) {
                        return std::abs(localX(b))<3 && localY(b)>100;
                    }),"Side spans share the distant bridge impostor pass");
                    scene->setTerrainTile({moved.front(),2,{155,155,155,155}});
                }
                // A disconnected road and a taxiway beyond each bank must
                // not turn a short mapped road into miles of elevated highway.
                auto roadCrossing=[&](int spanPixels,int riverExtent,bool tagged,int approach=2,float bend=0) {
                    auto map=std::make_shared<world::MapTile>();
                    map->key=tile->key;
                    int left=256-spanPixels/2,right=left+spanPixels;
                    for(int y=256-riverExtent;y<256+riverExtent;++y)
                        for(int x=left;x<right;++x)
                            map->cover[y*side+x]=world::MapTile::water;
                    world::mvt::Routes road(map->key);
                    float a=left-approach,b=right+approach;
                    road.add(*map,{{a,cy},{b,cy}},6,false,tagged,budget);
                    road.add(*map,{{0,cy},{a-1,cy}},6,false,false,budget);
                    road.add(*map,{{b,cy},{512,cy}},6,false,false,budget,world::mvt::Routes::taxi);
                    road.finish(*map);
                    road.crossings(*map,budget);
                    if(bend!=0) map->crossings={{{{a,cy},{.5f*(a+b),cy+bend},{b,cy}},6,false,true}};
                    maps[world::MapTile::slot(map->key)]=map;
                    scene->setMapWindow(maps);
                    scene->build(state);
                    scene->selectScenery(flight,{});
                };
                scene->setObserver({float(center.east_m)*u,float(center.north_m)*u,flight.z});
                roadCrossing(80,40,false);
                require(!scene->roadPaint()[world::MapTile::slot(tile->key)],"Do not erase roads for discarded ramps");
                require(!batches[EngineScene::bridgeDeck].empty(),"Infer an untagged crossing of a broad river");
                require(!scene->roadMesh().lines.empty() &&
                        std::ranges::all_of(scene->roadMesh().lines,[](const auto& line) {
                            return line.rings.front().deck==railway::noDeck && line.rings.back().deck==railway::noDeck;
                        }),"An unlanded span must not pin nearby streets to the exposed deck ends");
                scene->setObserver(flight);
                {
                    const auto panels=bridgeBounds(EngineScene::bridgeDeck);
                    require(batches[EngineScene::bridgeGuard].size()==2*panels.size(),
                            "Each road panel needs two side barriers, independent of railway tracks");
                    const auto panel=panels[panels.size()/2];
                    const auto p=panel.positionAngle;
                    const float c=std::cos(p.w),s=std::sin(p.w);
                    const float limit=panel.sizeTint.y/u-.24f-.17f-1.08f;
                    auto& car=scene->truck;
                    for(float side:{-1.f,1.f}) {
                        car.park();
                        car.driving=true;
                        car.parking=false;
                        car.heading=p.w;
                        car.settle((p.z+panel.sizeTint.z)/u);
                        car.x=p.x/u-side*s*(limit-.4f);
                        car.y=p.y/u+side*c*(limit-.4f);
                        car.speed=7;
                        car.sway=side*16;
                        scene->advanceTruck(.06f,{});
                        const float lateral=side*((car.y-p.y/u)*c-(car.x-p.x/u)*s);
                        // Check the actual projected contact edge, not the
                        // model origin, which swings away during a roll.
                        const auto orientation=linearalgebra::rotateZ(car.heading-p.w)*
                            vehicle_rotation::tilt(car.body.roll,car.body.pitch);
                        float edge=lateral;
                        for(float x:{-3.18f,2.76f}) for(float y:{-1.08f,1.08f}) for(float z:{.45f,2.44f})
                            edge=std::max(edge,lateral+side*(orientation*Car::Vec3{x,y,z}).y);
                        require(car.blocked && !car.water && std::abs(edge-(limit+1.08f))<.04f && car.speed>5,
                                "A sideways skid must slide along either mapped railing, not through it");
                    }
                    car.park();
                }
                for(auto& beam:bridgeBounds(EngineScene::bridgeDeck))
                    require(beam.sizeTint.w==0 && std::abs(beam.positionAngle.x-center.east_m*u)<41*track.metersPerPixel*u,
                            "No elevated approaches over gaps or airport pavement");
                roadCrossing(80,1,false);
                require(batches[EngineScene::bridgeDeck].empty(),"Do not bridge a road following a narrow bank");
                roadCrossing(1,40,false);
                require(batches[EngineScene::bridgeDeck].empty(),"Do not promote a drain to an inferred river bridge");
                roadCrossing(1,40,true);
                require(!batches[EngineScene::bridgeDeck].empty(),"Keep a tagged stream bridge");
                const auto openings=[&] {
                    std::vector<std::vector<bridge_layout::Ring>> arcs;
                    for(const auto& item:batches[EngineScene::stoneArch]) {
                        const auto [a,b]=bridge_layout::Strip::unpack(item,u);
                        if(arcs.empty() || Vector2Distance(arcs.back().back().p,a.p)>.01f)
                            arcs.push_back({a});
                        require(std::abs(arcs.back().back().z-a.z)<.001f,"No step in the vault");
                        arcs.back().push_back(b);
                    }
                    return arcs;
                };
                require(openings().size()==1 && !batches[EngineScene::stoneGuard].empty() &&
                        !batches[EngineScene::stoneWall].empty() && batches[EngineScene::bridgeSteel].empty() &&
                        batches[EngineScene::bridgeSlab].empty() && batches[EngineScene::bridgePier].empty(),
                        "Only masonry, not exposed slab or pier boxes, should flank a stream bridge");
                {
                    scene->setTerrainTile({moved.front(),2,{130,130,130,130}});
                    roadCrossing(4,40,true,0);
                    const auto isolated=bridgeBounds(EngineScene::bridgeDeck);
                    require(!batches[EngineScene::stoneArch].empty() &&
                            std::ranges::any_of(isolated,[](const auto& beam){ return beam.sizeTint.w>.01f; }) &&
                            std::ranges::any_of(isolated,[](const auto& beam){ return beam.sizeTint.w<-.01f; }),
                            "Round the road over the arches even when the mapped way stops at the banks");
                    // Reproduce the old protrusion: a bend inside an
                    // opening where the straight chord cut across the road.
                    roadCrossing(4,40,true,0,.45f);
                    const auto& walls=batches[EngineScene::stoneWall];
                    require(!walls.empty() && batches[EngineScene::bridgeSlab].empty(),
                            "A curved road still needs a masonry wall without slab fascia");
                    for(const auto& item:batches[EngineScene::bridgeDeck]) {
                        const auto deck=bridge_layout::Strip::unpack(item,u);
                        for(const auto& ring:{deck.a,deck.b}) for(float sign:{-1.f,1.f}) {
                            const auto p=ring.offset(sign*ring.half);
                            const auto matches=[&](Vector4 v) {
                                return std::abs(v.z/u-ring.z)<.002f &&
                                       Vector2Distance(p,{v.x/u,v.y/u})<.002f;
                            };
                            require(std::ranges::any_of(walls,[&](const auto& w) {
                                return matches(w.positionAngle) || matches(w.sizeTint);
                            }),"Both wall tops must meet every corner of the curved and graded road");
                        }
                    }
                    scene->setObserver({float(center.east_m)*u,float(center.north_m)*u,10*u});
                    {
                        // The stream shifts by one cell between opposite carriageways.
                        // Both stone decks must still land on their own dry approach.
                        auto twin=std::make_shared<world::MapTile>();
                        twin->key=tile->key;
                        for(int y=216;y<296;++y) {
                            const int left=y<256 ? 253 : 254;
                            for(int x=left;x<left+4;++x) twin->cover[y*side+x]=world::MapTile::water;
                        }
                        world::mvt::Routes network(twin->key);
                        const float offset=3.25f/network.metersPerPixel;
                        network.add(*twin,{{220,cy-offset},{292,cy-offset}},6,false,true,budget);
                        network.add(*twin,{{292,cy+offset},{220,cy+offset}},6,false,true,budget);
                        network.finish(*twin);
                        network.crossings(*twin,budget);
                        maps[world::MapTile::slot(twin->key)]=twin;
                        scene->setMapWindow(maps);
                        scene->build(state);
                        scene->selectScenery(flight,{});
                        const auto& guards=batches[EngineScene::stoneGuard];
                        require(!guards.empty() && std::ranges::all_of(guards,[&](const auto& item) {
                            const auto s=bridge_layout::Strip::unpack(item,u);
                            return std::abs(s.a.p.y-center.north_m)>4 && std::abs(s.b.p.y-center.north_m)>4;
                        }),"Staggered stone decks need only the two exterior parapets");
                        int landed=0;
                        for(const auto& line:scene->roadMesh().lines)
                            for(const auto* s:{&line.rings.front(),&line.rings.back()}) {
                                if(s->deck==railway::noDeck) continue;
                                ++landed;
                                for(int sign:{-1,1}) {
                                    const auto p=Vector2Lerp(s->p,s->edge(sign),.98f);
                                    const auto hit=scene->roadMesh().contact(p,u);
                                    require(hit && hit->material==roads::asphalt && std::abs(hit->height-s->deck)<.003f,
                                            "Neither carriageway can end in an exposed wall above the road");
                                }
                            }
                        require(landed==4,"Both halves of a divided stone bridge need two road landings");
                    }
                    {
                        // A one-cell creek under a divided road. The second way
                        // enters the water in the last sample before its bend.
                        auto twin=std::make_shared<world::MapTile>();
                        twin->key=tile->key;
                        std::fill_n(twin->cover.begin()+255*side+245,24,world::MapTile::water);
                        world::mvt::Routes network(twin->key);
                        network.add(*twin,{{255.75f,251.75f},{255.625f,260.125f}},11,false,true,budget);
                        network.add(*twin,{{257.25f,260.125f},{257,255.75f},{257.375f,252.125f}},11,false,true,budget);
                        network.finish(*twin);
                        network.crossings(*twin,budget);
                        require(twin->crossings.size()==2 && twin->crossings[1].line.size()==3 &&
                                std::abs(twin->crossings[1].line.front().y-256)<.01f &&
                                std::abs(twin->crossings[1].line.back().y-255)<.01f,
                                "Keep the whole wet interval on both sides of a bend");
                        maps[world::MapTile::slot(twin->key)]=twin;
                        scene->setMapWindow(maps);
                        scene->build(state);
                        scene->selectScenery(flight,{});
                        for(bool east:{false,true}) for(int sign:{-1,1}) {
                            std::optional<bridge_layout::Ring> end;
                            for(const auto& item:batches[EngineScene::bridgeDeck]) {
                                const auto s=bridge_layout::Strip::unpack(item,u);
                                for(const auto& r:{s.a.reverse(),s.b})
                                    if((r.p.x>center.east_m)==east && (!end || sign*r.p.y>sign*end->p.y)) end=r;
                            }
                            require(end.has_value(),"Both stone decks must be present");
                            for(float side:{-.98f,0.f,.98f}) {
                                const auto hit=scene->roadMesh().contact(end->offset(side*end->half),u);
                                require(hit && hit->material==roads::asphalt && std::abs(hit->height-end->z)<.003f,
                                        "Each bank must have a full-width road at the stone deck height");
                            }
                            const auto next=scene->roadMesh().contact(Vector2Add(end->p,end->forward),u);
                            require(next && std::abs(next->height-end->z)<.13f,
                                    "The road must descend from the abutment without a step");
                        }
                    }
                    roadCrossing(4,40,true,30);
                    const auto& vaults=batches[EngineScene::stoneArch];
                    const auto arcs=openings();
                    require(arcs.size()>1 && batches[EngineScene::bridgeSlab].empty() &&
                            batches[EngineScene::bridgePier].empty(),"Keep shared supports inside the masonry");
                    for(const auto& arc:arcs) {
                        const auto center=Vector2Lerp(arc.front().p,arc.back().p,.5f);
                        const float radius=Vector2Distance(center,arc.front().p);
                        require(arc.size()>=25,"Resolve the entire semicircle, including its springings");
                        for(const auto& r:arc) {
                            const float rise=r.z-arc.front().z;
                            require(rise>-.01f && std::abs(std::hypot(Vector2Distance(center,r.p),rise)-radius)<.01f,
                                    "Each opening stays circular even under the graded road");
                        }
                    }
                    const float pitch=arcs[1].front().p.x-arcs[0].front().p.x;
                    const float west=arcs.front().front().p.x-.07f*pitch;
                    const float east=arcs.back().back().p.x+.07f*pitch;
                    auto roadway=bridgeBounds(EngineScene::bridgeDeck);
                    std::ranges::sort(roadway,{},[](const auto& beam){ return beam.positionAngle.x; });
                    require(!roadway.empty(),"Stone crossing needs a road");
                    float lastZ=0,lastGrade=0;
                    bool uphill=false,downhill=false;
                    for(const auto& beam:roadway) {
                        const auto p=beam.positionAngle,s=beam.sizeTint;
                        const float x=p.x/u,z=(p.z+s.z)/u,grade=s.w*std::cos(p.w);
                        const float half=s.x/u;
                        require(z<=scene->terrainHeightAt({p.x,p.y,0})/u+2 && std::abs(s.w)<=.12f,
                                "Keep the stone bridge low and within the road grade limit");
                        if(&beam!=&roadway.front())
                            require(std::abs(z-grade*half-lastZ)<.01f,"No step at either bank or the crest");
                        if(&beam!=&roadway.front()) require(std::abs(grade-lastGrade)<.03f,"Ease the grade through the whole crossing");
                        if(x>west && x<east) {
                            uphill|=grade>.025f;
                            downhill|=grade<-.025f;
                        }
                        lastZ=z+grade*half;
                        lastGrade=grade;
                    }
                    require(uphill && downhill && std::abs(lastGrade)<.12f,"Rise and fall over the actual arches");
                    // The stone work stops on a slope; the shared edge and
                    // the final easing now belong to the approach mesh.
                    for(int sign:{-1,1}) {
                        bridge_layout::Ring end{};
                        float farthest=-1e9f;
                        for(const auto& item:batches[EngineScene::bridgeDeck]) {
                            const auto s=bridge_layout::Strip::unpack(item,u);
                            for(const auto& r:{s.a.reverse(),s.b}) if(sign*r.p.x>farthest) {
                                farthest=sign*r.p.x;
                                end=r;
                            }
                        }
                        for(float side:{-.98f,0.f,.98f}) {
                            const auto hit=scene->roadMesh().contact(end.offset(side*end.half),u);
                            if(!hit || hit->material!=roads::asphalt || std::abs(hit->height-end.z)>=.003f)
                                std::cerr<<"Stone end "<<end.p.x<<" "<<end.p.y<<" "<<end.z<<" at "<<side<<" road "<<(hit ? hit->height : -9999.f)<<" lines "<<scene->roadMesh().lines.size()<<"\n";
                            require(hit && hit->material==roads::asphalt && std::abs(hit->height-end.z)<.003f,
                                    "Each stone abutment meets the road at both corners and the centre");
                        }
                        const auto next=scene->roadMesh().contact(Vector2Add(end.p,end.forward),u);
                        require(next && std::abs(next->height-end.z-end.grade)<.03f,
                                "Continue the stone bridge grade onto the dry approach");
                    }
                    const auto& a=roadway.front();
                    const auto& b=roadway.back();
                    const float left=west-(a.positionAngle.x-a.sizeTint.x)/u;
                    const float right=(b.positionAngle.x+b.sizeTint.x)/u-east;
                    require(left>3 && left<18.1f && right>3 && right<18.1f,
                            "End masonry before the paved apron, retaining both graded approaches");
                    auto& car=scene->truck;
                    car.park();
                    car.driving=true;
                    car.parking=false;
                    car.heading=0;
                    car.x=west-left-4;
                    car.y=a.positionAngle.y/u;
                    const float ground=scene->terrainHeightAt({car.x*u,car.y*u,0})/u;
                    car.settle(ground);
                    car.speed=10;
                    float peak=ground;
                    for(int i=0;i<260 && car.x<east+right+4;++i) {
                        scene->advanceTruck(.04f,{});
                        peak=std::max(peak,car.body.z);
                        require(!car.blocked && !car.water,"The truck must cross both abutments without impact");
                    }
                    require(peak>ground+1 && car.x>east+right+3 && std::abs(car.body.z-ground)<.2f,
                            "Drive up the arch and settle back on the road across the river");
                    car.park();
                    scene->setObserver(flight);
                    scene->selectScenery(Vector3Add(flight,{0,0,1800*u}),{});
                    require(vaults.empty() && batches[EngineScene::stoneWall].empty() && batches[EngineScene::stoneGuard].empty() &&
                            !batches[EngineScene::deckCard].empty() && !batches[EngineScene::stoneGuardCard].empty() &&
                            batches[EngineScene::pierCard].size()==arcs.size()+1,
                            "One distant support per shared pier, with no remaining detailed stonework");
                    scene->setTerrainTile({moved.front(),2,{155,155,155,155}});
                }
                roadCrossing(512,40,true);
                require(batches[EngineScene::bridgeDeck].empty(),"An open-ended route in water has no banks");
                scene->setMapWindow({});
                scene->build(state);
                scene->selectScenery(flight,{});
                for(int i=0;i<EngineScene::lodCount;++i) {
                    if(i>=EngineScene::hangarCard && i<=EngineScene::boatCard)
                        require(batches[i].size()==1,"Each local object retains its own billboard after tile eviction");
                    else if(i>=EngineScene::sevenCard && i<=EngineScene::saloonCard)
                        require(batches[i].size()<=scene->roadTraffic().size(),"Moving residents are not tile scenery");
                    else require(batches[i].empty(),"Eviction must unload the scenery");
                }
                const Vector3 beyondDock=Vector3Scale(flight,1.5f);
                scene->setObserver(beyondDock);
                scene->build(state);
                require(!scene->workshopVisible() && scene->getMeshVertexCount()==0 &&
                        scene->getPropellerVertices().empty() && scene->getCharacterVertices().empty() &&
                        scene->getGlassVertexStart()==scene->getSortedGlassStart() && !pick({0,0,.3f}) &&
                        !scene->terrainVertices().empty(),"Flight must unload dock objects but retain streamed terrain");
                world::WeatherSample shower{};
                shower.valid=true;
                shower.precipitation_mm_h=3;
                scene->setWeather(shower);
                const auto& rain=scene->build(state);
                require(!rain.empty() && Vector3Distance(rain.front().position,beyondDock)<60*u,
                        "Precipitation must stay with the observer after dock eviction");
                scene->setWeather({});
                scene->setObserver({});
                scene->evictTerrainTiles(dock);
                scene->setTerrainTile({dock.front(),2,{100,100,100,100}});
                harbor[world::MapTile::slot(river->key)]=river;
                scene->setMapWindow(harbor);
                scene->build(state);
                require(scene->workshopVisible() && pick({0,0,.3f}),"Returning must restore dock geometry and picking");
                const auto roof=scene->rainSurfaceAt(0,0), edge=scene->rainSurfaceAt(16.35f,15);
                // Sample beside the ramp here: the planks now stand above the yard at (-35,0).
                const auto yard=scene->rainSurfaceAt(-35,8), canal=scene->rainSurfaceAt(40,0);
                require(!roof.water && roof.height_m>yard.height_m+13 && edge.height_m>yard.height_m+8 &&
                        !yard.water && canal.water && canal.height_m<roof.height_m &&
                        scene->rainSurfaceAt(19,0).water && std::abs(scene->rainSurfaceAt(19,0).height_m-canal.height_m)<.001f,
                        "Rain lands on the arch, overhang, yard or water above the now submerged ramp");
                shower.precipitation_mm_h=8;
                shower.windEast_m_s=11;
                shower.windNorth_m_s=-9;
                scene->setWeather(shower);
                require(scene->rainIntensity()>0,"Liquid precipitation drives water ripples");
                const auto& wet=scene->build(state);
                bool sawRain=false,sawSplash=false;
                for (auto k=scene->getDustVertexStart();k<scene->getGlassVertexStart();++k) {
                    const auto& v=wet[k];
                    const bool drop=v.material.x==.45f && v.material.y==.68f && v.material.z==.92f;
                    const bool splash=v.material.x==.62f && v.material.y==.83f && v.material.z==1;
                    if (!drop && !splash) continue;
                    const Vector3 p=Vector3Scale(v.position,1/u);
                    if (p.x>=-26.4f && p.x<=16.4f && std::abs(p.y)<=15.3f)
                        require(p.z+.001f>=scene->rainSurfaceAt(p.x,p.y).height_m,
                                "Crosswind must not push precipitation through the roof");
                    sawRain |= drop;
                    sawSplash |= splash && std::abs(p.y)>16 && p.x<15 && std::abs(p.z-yard.height_m)<.2f;
                }
                require(sawRain && sawSplash,"A shower must emit streaks and ground-level splash particles");
                shower.snowfall_mm_h=8;
                scene->setWeather(shower);
                require(scene->rainIntensity()==0,"Snow must not produce raindrop rings");
                const auto home=scene->getGlobalLocation();
                // Simulate a low southern bank 14 km across Lake Balaton.
                // Only the north shore has local data. Keep the two source
                // heights distinct to detect hole filling instead of sampling.
                scene->setFlightOrigin(balaton);
                const auto shores=planner.streamTiles(balaton,0);
                scene->evictTerrainTiles(shores);
                // This point is less than one grid cell from a tile edge.
                // Populate the entire 3x3 near window for interpolation.
                for(auto key:shores) {
                    if(key.zoom==15) scene->setTerrainTile({key,2,{105,105,105,105}});
                    if(key.zoom==11) scene->setTerrainTile({key,2,{145,145,145,145}});
                }
                scene->build(state);
                const auto level=scene->terrainHeightAt({});
                require(scene->loadRadius()<11000*u && scene->terrainRadius()==4*scene->loadRadius() &&
                        scene->terrainRadius()>39000*u && scene->fadeStart()>14000*u &&
                        scene->buildingRadiusLimit()==scene->terrainRadius(),
                        "Extend both fades around Balaton independently of building and map detail limits");
                require(std::abs(scene->terrainHeightAt({0,-14000*u,0})-level-40*u)<.1f*u,
                        "Sample the far shore from the horizon tiles");
                {
                    // This footprint is outside the ground atlas but within
                    // the default building range on the opposite bank.
                    const auto site=scene->locationAt({0,-28000*u,0});
                    const auto key=world::tileFor(site,13);
                    const auto plan=world::planMaps(shores,balaton,{},28800);
                    require(std::ranges::find(plan.skyline,key)!=plan.skyline.end(),
                            "Stream provisional footprints beyond the ground atlas at Balaton");
                    auto farTile=std::make_shared<world::MapTile>();
                    farTile->key=key;
                    farTile->cover.clear();
                    const auto uv=world::tileUv(key,site);
                    for(int i=0;i<256;++i)
                        farTile->buildings.push_back({float(uv[0])+.001f*(i%16),float(uv[1])+.001f*(i/16),
                                                      .0009f,.0008f,0,6});
                    auto skylineStorage=std::make_unique<world::SkylineWindow>();
                    auto& skyline=*skylineStorage;
                    world::footprintSlot(skyline,key)=farTile;
                    scene->setMapWindow({},{},{},skyline);
                    scene->build(state);
                    scene->selectScenery({0,0,level},{});
                    const auto& cards=scene->instances()[EngineScene::houseCard];
                    require(cards.size()==farTile->buildings.size() &&
                            std::abs(cards.front().positionAngle.z-level-40*u)<.1f*u,
                            "Show terrain-anchored parent billboards while original footprints load");
                    auto fine=std::make_shared<world::MapTile>();
                    fine->key=world::tileFor(site,14);
                    fine->cover.clear();
                    require(std::ranges::find(plan.skyline,fine->key)!=plan.skyline.end(),
                            "Stream full-detail footprints even beyond the local atlas");
                    const auto origin=world::tileUv(fine->key,site);
                    for(int i=0;i<512;++i)
                        fine->buildings.push_back({float(origin[0])+.001f*(i%32),float(origin[1])+.001f*(i/32),
                                                   .0009f,.0008f,0,6});
                    world::footprintSlot(skyline,fine->key)=fine;
                    scene->setMapWindow({},{},{},skyline);
                    scene->build(state);
                    scene->selectScenery({0,0,level},{});
                    require(cards.size()==fine->buildings.size(),
                            "Every original footprint replaces the provisional billboards without duplication");
                    auto vacant=std::make_shared<world::MapTile>();
                    vacant->key=fine->key;
                    vacant->cover.clear();
                    world::footprintSlot(skyline,vacant->key)=vacant;
                    scene->setMapWindow({},{},{},skyline);
                    scene->build(state);
                    scene->selectScenery({0,0,level},{});
                    require(cards.empty(),"An empty full-resolution quadrant suppresses parent buildings");
                }
                for(int i=0;i<32;++i) {
                    const float r=.99f*scene->terrainRadius(),a=i*PI/16;
                    require(std::abs(scene->terrainHeightAt({r*std::cos(a),r*std::sin(a),0})-level-40*u)<.1f*u,
                            "Mesh and height queries must reach the end of the coarse fade");
                }
                require(level/u<scene->localSnowLine_m()-540 &&
                        world::mountainSnowLine_m(0)>world::mountainSnowLine_m(46) &&
                        world::mountainSnowLine_m(46)>world::mountainSnowLine_m(70) &&
                        world::mountainSnowLine_m(46)==world::mountainSnowLine_m(-46),
                        "Keep lowlands green and lower the snowline towards either pole");
                {
                    // Generate the trees with the camera already 9 km away.
                    // A nearby-only placement pass would miss this whole tile.
                    const Vector3 eye{0,0,level+20*u},ridge{9000*u,0,level};
                    auto wood=std::make_shared<world::MapTile>();
                    const auto site=scene->locationAt(ridge);
                    wood->key=world::tileFor(site,13);
                    const auto uv=world::tileUv(wood->key,site);
                    const int x0=int(uv[0]*side)&~15,y0=int(uv[1]*side)&~15;
                    for(int j=0;j<16;++j) for(int i=0;i<16;++i)
                        wood->cover[(y0+j)*side+x0+i]=world::MapTile::trees;
                    world::MapWindow woods{};
                    woods[world::MapTile::slot(wood->key)]=wood;
                    scene->setMapWindow(woods);
                    scene->build(state);
                    const auto facing=[&](float x) {
                        auto vp=MatrixMultiply(MatrixLookAt(eye,Vector3Add(eye,{x,0,0}),{0,0,1}),
                                               MatrixPerspective(.65,1.6,.25,40000*u));
                        scene->selectScenery(eye,{},&vp);
                    };
                    facing(1);
                    require(cards.size()==64 && scene->shadowCardCount()==0 &&
                            nearTrees().empty(),"Full woodland density on a distant ridge");
                    auto revision=scene->instanceRevision();
                    facing(1);
                    require(revision==scene->instanceRevision(),"Stationary forests must reuse the instance upload");
                    facing(-1);
                    require(cards.empty(),"Turn away from the ridge to cull the whole patch");
                    facing(1);
                    require(cards.size()==64,"Turning in place must restore distant cards");
                    scene->selectScenery(eye,{2400,300,7200});
                    require(cards.empty(),"Respect an explicit shorter tree range");
                }
                {
                    // This canal crosses the wide LOD cells between their
                    // corners and centres. The underlying DEM is a hillside.
                    const auto site=world::tileCenter(world::tileFor(balaton,13));
                    scene->setFlightOrigin(site);
                    scene->setObserver({});
                    const auto tiles=planner.streamTiles(site,0);
                    scene->evictTerrainTiles(tiles);
                    scene->setTerrainTile({tiles[1],2,{80,260,80,260}});
                    auto canal=std::make_shared<world::MapTile>();
                    canal->key=tiles[1];
                    const auto uv=world::tileUv(canal->key,scene->locationAt({0,770*u,0}));
                    const int row=int(uv[1]*side);
                    std::fill_n(canal->cover.begin()+row*side,side,world::MapTile::basin);
                    canal->finishWater(false);
                    world::MapWindow maps{};
                    maps[world::MapTile::slot(canal->key)]=canal;
                    scene->setMapWindow({});
                    scene->build(state);
                    std::vector<float> hillside;
                    for(const auto& v:scene->terrainVertices()) hillside.push_back(v.position.z);
                    std::vector<float> section;
                    for(int x=-1400;x<=1400;x+=50) section.push_back(scene->terrainHeightAt({x*u,770*u,0}));
                    require(std::ranges::max(section)-std::ranges::min(section)>30*u,
                            "Canal test must span a real change in terrain elevation");
                    scene->setMapWindow(maps);
                    scene->build(state);
                    require(hillside.size()==scene->terrainVertices().size(),"The water mask must not change mesh LOD");
                    for(size_t i=0;i<hillside.size();++i)
                        require(std::abs(scene->terrainVertices()[i].position.z-hillside[i])<.002f,
                                "Adding a narrow canal must not cut or lift terrain, even at coarse LODs");
                    for(int x=-1400;x<=1400;x+=50)
                        require(std::abs(scene->terrainHeightAt({x*u,770*u,0})-section[(x+1400)/50])<.002f,
                                "The contact surface must follow the same unaltered hillside");
                }
                {
                    // A single-pixel peak narrower than the normal mesh pitch.
                    const world::TileKey key{15,32767,16384},east{15,0,16384};
                    scene->setFlightOrigin(world::tileCenter(key));
                    scene->setObserver({});
                    scene->setTerrainLod(0);
                    scene->evictTerrainTiles({key,east});
                    constexpr int n=256,x=148,y=123;
                    std::vector<float> heights(n*n,100);
                    heights[y*n+x]=152.5f;
                    heights[y*n+x+2]=world::missingElevation;
                    heights[(y+6)*n+x-8]=65; // A narrow hollow under the middle of a wall.
                    heights[y*n+252]=132;
                    scene->setTerrainTile({key,n,std::move(heights)});
                    scene->build(state);
                    const auto p=scene->terrainFrame().toLocal(world::tileCoordinate(key,(x+.5)/n,(y+.5)/n));
                    const Vector3 peak{p.east_m*u,p.north_m*u,0};
                    const auto samples=scene->nativeVertices();
                    const auto indices=scene->terrainIndices();
                    const size_t base=scene->terrainVertices().size(),hit=(n-1-y)*n+x;
                    const float z=(152.5f-scene->terrainDatum_m())*u;
                    require(samples.size()==n*n && samples[hit].position.z==z &&
                            std::isfinite(samples[hit+2].position.z) &&
                            std::abs(scene->terrainHeightAt(peak)-z)<.05f*u,
                            "Use each DEM cell centre without filtering and fill only missing readings");
                    const size_t center=base/2+3*size_t(std::sqrt(base/6));
                    require(!indices.empty() && indices.size()%3==0 &&
                            std::ranges::max(indices)<base+samples.size() &&
                            std::ranges::find(indices,center)==indices.end(),
                            "Native triangles must replace, not cover, the central mesh");
                    const auto [start,count]=scene->shadowTerrain(peak.y,10*u);
                    require(start+count<=indices.size() &&
                            std::ranges::count(indices.subspan(start,count),base+hit)==6,
                            "Row-cropped shadow passes include the measured peak");
                    {
                        auto lot=std::make_shared<world::MapTile>();
                        lot->key={13,key.x/4,key.y/4};
                        const auto centre=world::tileCoordinate(key,(x-8+.5)/n,(y+5+.5)/n);
                        const auto uv=world::tileUv(lot->key,centre);
                        lot->buildings.push_back({float(uv[0]),float(uv[1]),.008f,.002f,0,6});
                        world::MapWindow lots{};
                        lots[world::MapTile::slot(lot->key)]=lot;
                    scene->setMapWindow(lots,fullFootprints(*lot));
                        scene->build(state);
                        scene->selectScenery({},{});
                        const auto& bases=scene->instances()[EngineScene::buildingBase];
                        require(bases.size()==1 && bases.front().positionAngle.z-bases.front().sizeTint.z<
                                (65-scene->terrainDatum_m())*u,"A hollow between corners must reach the native DEM minimum");
                        scene->setMapWindow({});
                    }
                    scene->setTerrainTile({east,n,std::vector<float>(n*n,101)});
                    scene->build(state);
                    const auto joined=scene->nativeVertices();
                    const auto fullCount=joined.size();
                    require(joined.size()>n*n && std::abs(joined[n].position.z-joined[n-1].position.z-u)<.001f &&
                            std::abs(joined[n].position.x-joined[n-1].position.x-4.78f*u)<.02f*u,
                            "Across longitude 180 keep both measurements one pixel apart");
                    scene->setObserver({0,0,1100*u});
                    scene->build(state);
                    require(scene->nativeVertices().size()==fullCount && std::abs(scene->terrainHeightAt(peak)-z)<.05f*u,
                            "Climbing above a resident patch keeps native measurements and contact heights");
                    scene->setObserver({-115*u,0,0});
                    view_settings::Scenery lowFps;
                    lowFps.quality=.2f;
                    scene->setObjectRanges(lowFps);
                    scene->build(state);
                    require(scene->terrainVertices().size()==base && std::abs(scene->terrainHeightAt(peak)-z)<.05f*u,
                            "Low FPS keeps the ground lattice and native contact heights");
                    const auto lowCount=scene->nativeVertices().size();
                    scene->build(state);
                    require(lowCount>n*n && scene->nativeVertices().size()==lowCount,
                            "Native terrain remains resident at minimum scenery quality");
                    const auto beforeMove=scene->terrainRevision();
                    scene->setObserver({115*u,0,0});
                    scene->build(state);
                    const auto edge=scene->terrainFrame().toLocal(world::tileCoordinate(key,252.5/n,(y+.5)/n));
                    const float edgeHeight=scene->terrainHeightAt({edge.east_m*u,edge.north_m*u,0});
                    require(scene->terrainRevision()==beforeMove && std::abs(edgeHeight/u+scene->terrainDatum_m()-132)<.05f,
                            "Moving to the far edge of a snap cell keeps full detail within 500 m without a rebuild");
                    scene->setObserver({});
                    scene->setObjectRanges({});
                    scene->build(state);
                    require(scene->terrainVertices().size()==base,"Recover the original terrain lattice");
                    // This tile is centred on a 100 m plateau. The lake
                    // includes a 152 m DEM spike. Changing its level must
                    // never move that measurement, even when it spills west.
                    auto water=std::make_shared<world::MapTile>();
                    water->key=world::tileFor(world::tileCenter(key),13);
                    const auto centre=world::tileUv(water->key,world::tileCenter(key));
                    const int col=int(centre[0]*512),line=int(centre[1]*512);
                    for(int j=line-20;j<line+20;++j)
                        std::fill_n(water->cover.begin()+j*512+col,22,world::MapTile::basin);
                    water->finishWater(false);
                    world::MapWindow window{};
                    window[world::MapTile::slot(water->key)]=water;
                    auto chart=std::make_shared<world::DepthTile>();
                    chart->key=world::DepthTile::parent(water->key);
                    chart->levels.assign(512*512,101);
                    world::DepthWindow surveys{};
                    surveys[world::DepthTile::slot(chart->key)]=chart;
                    std::vector<float> shore(n*n,100);
                    shore[y*n+x]=152.5f;
                    for(int j=0;j<n;++j) std::fill_n(shore.begin()+j*n+88,8,115.f);
                    scene->setTerrainTile({key,n,std::move(shore)});
                    scene->setMapWindow(window);
                    scene->setDepthWindow(surveys);
                    scene->build(state,nullptr,.02f);
                    const Vector3 inside{64*u,0,0},outside{-70*u,0,0},behindRidge{-260*u,0,0};
                    const auto msl=[&](Vector3 q){return scene->terrainHeightAt(q)/u+scene->terrainDatum_m();};
                    const float bed=msl(inside)-scene->waterDepthAt(inside);
                    // The native stitch now includes part of the eastern
                    // tile, so the first patch's row stride no longer applies.
                    const auto& patch=scene->nativeVertices();
                    const auto peakCell=std::ranges::min_element(patch,{},[&](const auto& v) {
                        return std::hypot(v.position.x-peak.x,v.position.y-peak.y);
                    });
                    require(!scene->nativeVertices().empty() && std::abs(msl(inside)-101)<.001f &&
                            std::abs(msl(outside)-101)<.001f && std::abs(scene->waterDepthAt(outside)-1)<.001f &&
                            scene->rainSurfaceAt(-70,0).water && scene->getMapWindow()==window &&
                            std::abs(msl(behindRidge)-100)<.001f && scene->waterDepthAt(behindRidge)==0 &&
                            std::abs(peakCell->position.z/u+scene->terrainDatum_m()-152.5f)<.001f &&
                            std::abs(peakCell->material.z/u+scene->terrainDatum_m()-101)<.001f,
                            "Spill over connected low ground without crossing a ridge or changing the native DEM");
                    const auto nativeCount=patch.size(),indexCount=scene->terrainIndices().size();
                    // The two candidate borders have the same XY. The one
                    // shared vertex there must split the vertical difference
                    // equally, including in the vehicle contact query.
                    int welded=0;
                    for(const auto& v:patch) {
                        if(!v.shoreCorner() || std::abs(v.position.y)>50*u ||
                           v.position.x<0 || v.position.x>15*u) continue;
                        const float px=v.material.x-std::floor(v.material.x);
                        const float py=v.material.y-std::floor(v.material.y);
                        const float distance=(world::waterCoverage(window,*water,px*512,py*512)-.5f)*63;
                        const auto geo=scene->locationAt(v.position);
                        const float cell=float(world::DepthTile::circumference*
                            std::cos(geo.latitude_deg*std::numbers::pi/180)/(8192*512));
                        const float depth=world::fordDepth(surveys,window,water->key,px,py,cell,distance);
                        const float midpoint=v.position.z-.5f*depth*u;
                        const auto tire=scene->truckSurface(v.position.x/u,v.position.y/u);
                        require(depth>0 && std::abs(v.solidHeight()-midpoint)<.002f*u &&
                                std::abs(tire.height-midpoint/u)<.005f && v.normal.x>0,
                                "The first wet ring shares a midpoint and a bank-facing normal with the dry slope");
                        ++welded;
                    }
                    require(welded>10,"Weld the shore on both sides of the native grid diagonal");
                    const auto bedIndex=std::ranges::min_element(patch,{},[&](const auto& v) {
                        return std::hypot(v.position.x-inside.x,v.position.y-inside.y);
                    })-patch.begin();
                    const float solid=patch[bedIndex].solidHeight();
                    require(solid<patch[bedIndex].material.z && solid<patch[bedIndex].position.z,
                            "The submerged bed uses the same native vertices as the banks");
                    auto lower=std::make_shared<world::DepthTile>(*chart);
                    lower->levels.assign(512*512,100);
                    surveys[world::DepthTile::slot(chart->key)]=lower;
                    scene->setDepthWindow(surveys);
                    scene->build(state,nullptr,.02f);
                    require(std::abs(msl(inside)-100)<.001f &&
                            std::abs(msl(inside)-scene->waterDepthAt(inside)-bed)<.001f &&
                            std::abs(msl(outside)-100)<.001f && scene->waterDepthAt(outside)==0 &&
                            !scene->rainSurfaceAt(-70,0).water,"Falling water changes depth, not the bed or bank");
                    auto low=std::make_shared<world::DepthTile>(*chart);
                    low->levels.assign(512*512,80);
                    surveys[world::DepthTile::slot(chart->key)]=low;
                    scene->setDepthWindow(surveys);
                    scene->build(state,nullptr,.02f);
                    const auto dryPatch=scene->nativeVertices();
                    require(dryPatch.size()==nativeCount && scene->terrainIndices().size()==indexCount &&
                            std::abs(dryPatch[bedIndex].solidHeight()-solid)<.001f &&
                            dryPatch[bedIndex].solidHeight()>dryPatch[bedIndex].material.z &&
                            scene->waterDepthAt(inside)==0 &&
                            !scene->rainSurfaceAt(64,0).water &&
                            std::abs(msl(inside)-bed)<.001f,
                            "A lower survey exposes the same solid bed rather than dragging it down");
                    surveys[world::DepthTile::slot(chart->key)]=chart;
                    scene->setDepthWindow(surveys);
                    scene->build(state,nullptr,.02f);
                    require(std::abs(msl(inside)-scene->waterDepthAt(inside)-bed)<.001f &&
                            scene->rainSurfaceAt(-70,0).water,"Rewetting restores the same bed and inundated bank");
                    auto ocean=std::make_shared<world::MapTile>();
                    ocean->key=world::tileFor(world::tileCenter(key),11);
                    std::ranges::fill(ocean->cover,world::MapTile::sea);
                    ocean->finishWater(true);
                    world::HorizonWindow horizon{};
                    horizon[world::horizonSlot(ocean->key)]=ocean;
                    scene->setMapWindow({},{},horizon);
                    scene->build(state,nullptr,.02f);
                    require(std::abs(scene->terrainHeightAt(peak)/u+scene->terrainDatum_m())<.001f,
                            "A coarse ocean mask arriving first pins even positive native heights to zero MSL");
                    scene->setDepthWindow({});
                    // A two-pixel tributary descends from a higher floodplain.
                    // Test the actual native triangles as well as the solver:
                    // a level water plane alone can disappear under this bank.
                    auto mouth=std::make_shared<world::MapTile>();
                    mouth->key=water->key;
                    for(int j=line-20;j<line+20;++j)
                        std::fill_n(mouth->cover.begin()+j*512+col-30,30,world::MapTile::basin);
                    for(int j=line-1;j<line+1;++j)
                        std::fill_n(mouth->cover.begin()+j*512+col,42,world::MapTile::channel);
                    mouth->finishWater(false);
                    window[world::MapTile::slot(mouth->key)]=mouth;
                    std::vector<float> floodplain(n*n,100);
                    for(int j=0;j<n;++j) std::fill_n(floodplain.begin()+j*n+n/2,n/2,105.f);
                    scene->setTerrainTile({key,n,std::move(floodplain)});
                    scene->setMapWindow(window);
                    scene->build(state,nullptr,.02f);
                    for(int a=-10;a<=140;a+=2)
                        require(scene->waterDepthAt({a*u,0,0})>.05f,
                                "A descending tributary remains open through the native bank and bed");
                    int channelCorners=0;
                    for(const auto& v:scene->nativeVertices()) {
                        if(std::abs(v.position.y)>3*u || v.position.x<0 || v.position.x>100*u) continue;
                        require(v.solidHeight()<v.material.z-.05f*u,
                                "The native bed must stay below the projected water all the way to the lake");
                        ++channelCorners;
                    }
                    require(channelCorners>20,"The mouth must be covered by both sides of the native lattice");
                    int mouthJoins=0;
                    for(const auto& v:scene->nativeVertices()) {
                        if(!v.shoreCorner() || std::abs(v.position.y)>12*u ||
                           v.position.x<25*u || v.position.x>70*u) continue;
                        const float px=v.material.x-std::floor(v.material.x);
                        const float py=v.material.y-std::floor(v.material.y);
                        const float bank=(world::waterCoverage(window,*mouth,px*512,py*512)-.5f)*63;
                        const auto geo=scene->locationAt(v.position);
                        const float cell=float(world::DepthTile::circumference*
                            std::cos(geo.latitude_deg*std::numbers::pi/180)/(8192*512));
                        const float depth=world::fordDepth({},window,mouth->key,px,py,cell,bank);
                        // No survey offset in this fixture: the graded channel
                        // datum coincides with the finished water plane.
                        const float bottom=std::min(v.position.z,v.material.z)-depth*u;
                        const float midpoint=.5f*(v.position.z+bottom);
                        require(v.position.z/u+scene->terrainDatum_m()<104.5f &&
                                std::abs(v.solidHeight()-midpoint)<.004f*u &&
                                std::abs(scene->truckSurface(v.position.x/u,v.position.y/u).height-midpoint/u)<.008f,
                                "Weld the finished bank to the leveled riverbed, not the upstream DEM");
                        ++mouthJoins;
                    }
                    require(mouthJoins>10,"Check both banks along the descent into the lake");
                    require(msl({30*u,24*u,0})<105 && std::abs(msl({30*u,90*u,0})-105)<.01f &&
                            std::abs(msl({180*u,0,0})-105)<.01f,
                            "Grade only the mouth and its nearby shoulder, not the upstream or surrounding land");
                    {
                        // Run a bank right through the native/regular stitch.
                        // At this altitude that join also crosses the fine
                        // slant-range limit, including its dry outer corners.
                        auto flood=std::make_shared<world::MapTile>();
                        flood->key=water->key;
                        for(int j=0;j<512;++j)
                            std::fill_n(flood->cover.begin()+j*512,col,world::MapTile::basin);
                        flood->finishWater(false);
                        window[world::MapTile::slot(flood->key)]=flood;
                        scene->setMapWindow(window);
                        scene->setTerrainTile({key,n,std::vector<float>(n*n,100)});
                        const Vector3 eye{0,0,720*u};
                        scene->setObserver(eye);
                        scene->build(state);
                        const auto& grid=scene->terrainVertices();
                        const auto fine=scene->nativeVertices();
                        const auto triangles=scene->terrainIndices();
                        int full=0,partial=0,coarseWet=0;
                        const auto check=[&](const EngineSceneVertex& v) {
                            const float r=Vector3Distance(eye,v.position)/u;
                            if(r>=1000) {
                                require(!v.shoreCorner() && v.bedOffset()==0 && v.shoreDetail()==0,
                                        "No bed displacement outside the finest terrain band");
                                if(v.material.w<-8) ++coarseWet;
                            } else if(v.bedOffset()>0) {
                                if(v.shoreDetail()==1) ++full;
                                else if(v.shoreDetail()>0) ++partial;
                            }
                        };
                        for(const auto& v:grid) check(v);
                        for(const auto& v:fine) check(v);
                        require(full && partial && coarseWet,"Resolve, feather, then retire the bed, not the water map");

                        // Each edge crossing from one lattice to the other
                        // must be shared by two oppositely wound faces.
                        std::vector<std::pair<uint32_t,uint32_t>> inward,outward;
                        int joins=0;
                        for(size_t i=0;i<triangles.size();i+=3) for(int j=0;j<3;++j) {
                            auto a=triangles[i+j],b=triangles[i+(j+1)%3];
                            if((a<grid.size())==(b<grid.size())) continue;
                            if(a<grid.size()) inward.emplace_back(a,b);
                            else { std::swap(a,b); outward.emplace_back(a,b); }
                            const auto& outer=grid[a];
                            const auto& inner=fine[b-grid.size()];
                            require(std::abs(outer.shoreDetail()-inner.shoreDetail())<.35f,
                                    "Both sides of the stitch use one continuous detail ramp");
                            if(outer.bedOffset()>0 && inner.bedOffset()>0) ++joins;
                        }
                        std::ranges::sort(inward);
                        std::ranges::sort(outward);
                        require(joins>20 && inward==outward,"Watertight indexed join across the wet bed");

                        const auto flatBed=[&] {
                            const auto& mesh=scene->terrainVertices();
                            return std::ranges::any_of(mesh,[](const auto& v) {
                                return v.material.w<-8 && v.material.z>-1.e19f;
                            }) && std::ranges::all_of(mesh,[](const auto& v) {
                                return v.shoreDetail()==0 && !v.shoreCorner() && v.solidHeight()==v.position.z;
                            });
                        };
                        scene->setObserver({0,0,1800*u});
                        scene->build(state);
                        require(flatBed() && !scene->nativeVertices().empty(),
                                "High flight keeps native terrain while fading subpixel shoreline cuts");
                        scene->setObserver({});
                        scene->setTerrainLod(1);
                        scene->build(state);
                        require(flatBed() && scene->nativeVertices().empty(),"An explicit coarse LOD must not carve a sparse bed");
                    }
                    scene->setMapWindow({});
                    scene->setTerrainLod(1);
                    scene->build(state);
                    const auto coarse=scene->terrainRevision();
                    scene->build(state);
                    require(scene->nativeVertices().empty() && scene->terrainRevision()==coarse,
                            "Native patch is not built for coarser LODs");
                    scene->setTerrainLod(0);
                    // A dry, continuous route across a V with overlapping
                    // ramps. The deck spans the original valley rather than
                    // filling it in. No bridge on a flat road.
                    auto valley=std::make_shared<world::MapTile>();
                    valley->key=world::tileFor(world::tileCenter(key),13);
                    world::mvt::Routes road(valley->key);
                    const auto uv=world::tileUv(valley->key,world::tileCenter(key));
                    const float px=512*float(uv[0]),py=512*float(uv[1]);
                    int budget=10000;
                    road.add(*valley,{{px-40,py},{px+40,py}},8,false,false,budget);
                    road.finish(*valley);
                    world::MapWindow corridor{};
                    corridor[world::MapTile::slot(valley->key)]=valley;
                    scene->setMapWindow(corridor);
                    // A shelf one row outside the road used to bleed into
                    // the grade solver. Exercise the fallback spline and
                    // the native pixel grid, including their edge normals.
                    scene->evictTerrainTiles({key});
                    for(int size:{120,n}) {
                        std::vector<float> shelf(size*size,100);
                        std::fill_n(shelf.begin(),(size/2-2)*size,140.f);
                        scene->setMapWindow({});
                        scene->setTerrainTile({key,size,std::move(shelf)});
                        scene->build(state);
                        const bool native=size==n;
                        require(scene->nativeVertices().empty()!=native,"Check both terrain representations");
                        const auto zAt=[&](float y){return scene->terrainHeightAt({0,y*u,0})/u+scene->terrainDatum_m();};
                        const float edgeY=native ? scene->terrainFrame().toLocal(
                            world::tileCoordinate(key,.5,(size/2-1.5)/size)).north_m : terrain::Spline::spacing_m;
                        const auto samples=[&] {
                            std::vector<float> result;
                            const auto vertices=native ? scene->nativeVertices() :
                                std::span<const EngineSceneVertex>(scene->terrainVertices());
                            for(const auto& v:vertices) {
                                if(std::abs(v.position.x)>20*u || std::abs(v.position.y/u-edgeY)>.1f) continue;
                                result.insert(result.end(),{v.position.z,v.normal.x,v.normal.y,v.normal.z});
                            }
                            return result;
                        };
                        const auto shelfBefore=samples();
                        scene->setMapWindow(corridor);
                        scene->build(state);
                        require(zAt(35)>135 && !shelfBefore.empty() && samples()==shelfBefore,
                                "Inserting a road cannot edit terrain vertices or their lighting normals");
                        // The native grid has no row exactly through this interpolated
                        // pivot. The two sides of the hill
                        // rise at different rates; the edge average is not ground truth.
                        std::vector<float> cut(size*size);
                        for(int j=0;j<size;++j) for(int i=0;i<size;++i) {
                            const float cross=(.5f-(j+.5f)/size)*1220;
                            cut[j*size+i]=200+std::clamp(cross,-50.f,50.f)*(cross<0 ? .8f : 1.65f);
                        }
                        scene->setMapWindow({});
                        scene->setTerrainTile({key,size,std::move(cut)});
                        scene->build(state);
                        const float pivot=zAt(0);
                        scene->setMapWindow(corridor);
                        scene->build(state);
                        require(std::abs(zAt(0)-pivot)<.002f,"Grading must follow interpolation without moving the centre");
                        const float edge=4/std::hypot(1.f,terrain::RoadGrade::maxBank);
                        for(int j=1;j<=16;++j) {
                            const float r=(edge-.005f)*j/16,hi=zAt(r),lo=zAt(-r);
                            const auto a=scene->roadMesh().contact({0,-r},u),b=scene->roadMesh().contact({0,r},u);
                            require(hi-lo>.20f*r && a && b && std::abs(b->height-a->height)<=.20f*r+.002f &&
                                    b->height+scene->terrainDatum_m()>=hi-.01f,
                                    "The road limits its own bank without altering the hillside");
                        }
                        require(scene->truckSurface(24,edge-.005f).paved && !scene->truckSurface(24,edge+.005f).paved,
                                "Tire contact uses the actual road surface width");
                    }
                    std::vector<float> profile(n*n,100);
                    scene->setTerrainTile({key,n,profile});
                    scene->build(state);
                    scene->selectScenery({},{});
                    require(scene->instances()[EngineScene::bridgeDeck].empty(),"Do not bridge level dry ground");
                    require(!scene->roadMesh().indices.empty() && scene->roadMesh().patch.w>0 &&
                            scene->roadMesh().contact({0,0},u).has_value(),"Fine roads replace map paint at the observer");
                    scene->setTerrainLod(1);
                    scene->build(state);
                    require(scene->roadMesh().indices.empty() && scene->roadMesh().patch.w==0 &&
                            scene->truckSurface(0,0).paved,"Transit LOD restores the map route without a road mesh");
                    scene->setTerrainLod(0);
                    for(int j=0;j<n;++j) for(int i=0;i<n;++i)
                        profile[j*n+i]+=std::min(16.f,std::abs(i-128)*1.5f);
                    scene->setTerrainTile({key,n,std::move(profile)});
                    scene->build(state);
                    scene->selectScenery({},{});
                    require(scene->instances()[EngineScene::bridgeDeck].empty() &&
                            scene->roadMesh().contact({0,0},u).has_value(),
                            "By default a road follows the dip without a slope-induced viaduct");
                    scene->setRoadSlopeLimit(true);
                    scene->build(state);
                    scene->selectScenery({},{});
                    const auto& roadDeck=scene->instances()[EngineScene::bridgeDeck];
                    require(!roadDeck.empty(),"Span a dry depression when two approach ramps overlap");
                    require(!scene->roadMesh().contact({0,0},u),"Do not build a second road or fill under a viaduct");
                    int landings=0;
                    float lowerRoad=std::numeric_limits<float>::infinity();
                    for(const auto& l:scene->roadMesh().lines) for(const auto* s:{&l.rings.front(),&l.rings.back()}) {
                        if(s->deck==railway::noDeck) continue;
                        const auto road=scene->roadMesh().contact(s->p,u);
                        require(road && std::abs(road->height-s->deck)<.002f,"Weld road height to the finished bridge ring");
                        lowerRoad=std::min(lowerRoad,road->height);
                        ++landings;
                    }
                    require(landings==2,"Rejoin the swept road on both banks of a valley bridge");
                    for(const auto& beam:roadDeck) {
                        const auto s=bridge_layout::Strip::unpack(beam,u);
                        require(std::min(s.a.z,s.b.z)>=lowerRoad-.002f,"No dip below both roads across the valley");
                        require(std::abs(s.b.z-s.a.z)<=.1201f*Vector2Distance(s.a.p,s.b.p),
                                "The viaduct itself must meet the road grade");
                    }
                    auto h=[&](float x,float y){return scene->terrainHeightAt({x*u,y*u,0})/u;};
                    require(h(80,0)-h(0,0)>14,"Keep the valley floor below the viaduct");
                    for(int i=-100;i<100;++i)
                        require(std::abs(h(i,-1)-h(i,1))<=.2002f,"Keep the native crossfall under the viaduct");
                    scene->setRoadSlopeLimit(false);
                    scene->build(state);
                    scene->selectScenery({},{});
                    require(scene->instances()[EngineScene::bridgeDeck].empty() &&
                            scene->roadMesh().contact({0,0},u).has_value(),
                            "Turning off the limit restores the original road without reloading tiles");
                    scene->setMapWindow({});
                }
                // A mountain that becomes the flight origin has a local
                // height near zero but must still be above the snowline.
                const world::Geodetic summit{45.83,6.86,0};
                scene->setFlightOrigin(summit);
                const auto alpine=planner.streamTiles(summit,0);
                scene->evictTerrainTiles(alpine);
                scene->setTerrainTile({alpine[1],2,{4100,4100,4100,4100}});
                scene->build(state);
                require(scene->terrainHeightAt({})/u>scene->localSnowLine_m()+500,
                        "Coarse elevation must retain snow before detail arrives");
                for(auto key:alpine) if(key.zoom==15)
                    scene->setTerrainTile({key,2,{4700,4700,4700,4700}});
                scene->build(state);
                require(std::abs(scene->terrainHeightAt({})/u-scene->localSnowLine_m()-
                                 (4700-world::mountainSnowLine_m(summit.latitude_deg)))<.1f,
                        "Snow follows absolute elevation after fine tile calibration");
                const auto winterDate=std::chrono::year{2026}/1/15;
                const auto summerDate=std::chrono::year{2026}/7/15;
                const auto mapleDensity=[&] {
                    return foliage::palette(foliage::climateAt(summit),scene->worldClock().unixSeconds())[foliage::maple].w;
                };
                scene->setLocalTime(world::LocalDateTime{winterDate,0});
                scene->build(state);
                require(scene->localTime().manual && scene->getSolarPosition().up<0 &&
                        scene->getLighting().rooms.hour<.1f,"Midnight drives both sky and room schedules");
                require(scene->localTime().date==winterDate && mapleDensity()<.1f,"Winter edit sheds maple leaves");
                scene->setLocalTime(world::LocalDateTime{summerDate,0});
                require(scene->localTime().date==summerDate && mapleDensity()>.95f,
                        "Changing just the date restores the summer canopy");
                scene->setLocalTime(world::LocalDateTime{summerDate,12*60});
                scene->build(state);
                require(scene->getSolarPosition().up>0 && std::abs(scene->getLighting().rooms.hour-12)<.1f &&
                        std::abs(scene->weatherSeconds()-world::weatherUnixNow())<1,
                        "Changing the Sun does not time-warp live weather");
                scene->setPlanetOverview(true);
                scene->setTerrainTile({world::tileFor(summit,3),2,{4700,4700,4700,4700}});
                const auto& globe=scene->build(state);
                require(std::ranges::any_of(globe,[](const auto& v){
                    return v.position.z>25 && v.material.x>.8f && v.material.z>.95f;
                }),"The globe also shows high alpine snow");
                scene->setPlanetOverview(false);
                scene->setLocalTime(std::nullopt);
                require(!scene->localTime().manual,"Return from a manual sky to real time");
                const world::Geodetic target{-33.86,151.21,0};
                scene->setFlightOrigin(target);
                const auto remote=planner.streamTiles(target,0);
                {
                    auto yard=std::make_unique<EngineScene>();
                    const auto drawing=std::filesystem::path(argv[1])/"danube-t4.xml";
                    yard->truck.install(drawing);
                    const auto* stock=yard->truck.engine.get();
                    using Target=EngineScene::FlightTarget;
                    const auto site=world::tileCenter(remote.front());
                    const auto maps=[&](bool wet) {
                        auto tile=std::make_shared<world::MapTile>();
                        tile->key=world::tileFor(site,13);
                        if(wet) std::ranges::fill(tile->cover,world::MapTile::water);
                        world::MapWindow window{};
                        window[world::MapTile::slot(tile->key)]=tile;
                        yard->setMapWindow(window);
                    };
                    const auto terrain=[&](float rise) {
                        yard->setFlightOrigin(site);
                        yard->evictTerrainTiles(remote);
                        yard->setTerrainTile({remote.front(),2,{22,22+rise,22,22+rise}});
                        maps(false);
                        yard->build(state);
                    };
                    const auto eye=[&](float x,float height) {
                        Vector3 p{x*u,0,0};
                        p.z=yard->terrainHeightAt(p)+height*u;
                        return p;
                    };
                    require(!yard->canSpawnTruck({},0),"Truck spawning needs a resident terrain patch");
                    terrain(480);
                    require(!yard->canSpawnTruck(eye(0,6),0),"Reject steep ground");
                    terrain(0);
                    const auto first=eye(0,6),second=eye(12,6);
                    require(!yard->canSpawnTruck(eye(0,25),0) && !yard->canSpawnTruck(eye(0,-1),0),
                            "Spawning is only for low, above-ground flight");
                    maps(true);
                    require(!yard->spawnTruck(first,0,drawing),"No trucks on a mapped lake");
                    yard->setMapWindow({});
                    require(!yard->canSpawnTruck(first,0),"Unknown shoreline is not dry land");
                    auto bank=std::make_shared<world::MapTile>();
                    bank->key=world::tileFor(site,13);
                    constexpr int pixels=world::MapTile::side;
                    const int edge=int(std::round(world::tileUv(bank->key,site)[0]*pixels));
                    for(int j=0;j<pixels;++j) for(int i=edge;i<pixels;++i)
                        bank->cover[j*pixels+i]=world::MapTile::water;
                    world::MapWindow shoreline{};
                    shoreline[world::MapTile::slot(bank->key)]=bank;
                    yard->setMapWindow(shoreline);
                    require(!yard->canSpawnTruck(eye(-2,6),0) && yard->canSpawnTruck(eye(-2,6),1.57079633f),
                            "A dry centre is insufficient when the front overhang crosses the shoreline");
                    maps(false);
                    const float floor=yard->truckSurface(0,0).height;
                    require(yard->spawnTruck(first,0,drawing) && yard->truck.clutchAssist && yard->truck.driving && yard->truckInFrame() &&
                            yard->truck.engine.get()!=stock && std::abs(yard->truck.body.z-floor-1)<.001f,
                            "Remote truck has its own engine and starts one metre above the surface");
                    const auto* engine=yard->truck.engine.get();
                    yard->build(state);
                    auto scoutEye=Vector3Add(yard->truckPosition(),{0,0,510*u});
                    const auto dropTime=yard->truck.time;
                    view_settings::Scenery reduced;
                    reduced.quality=.5f;
                    yard->setObjectRanges(reduced);
                    yard->advanceUncontrolled(.01f,&scoutEye);
                    require(yard->truck.time==dropTime,"A detached truck beyond the 500 m floor is a billboard");
                    scoutEye.z-=20*u;
                    yard->setObjectRanges({});
                    yard->advanceUncontrolled(.01f,&scoutEye);
                    require(yard->truck.time>dropTime,"A detached mesh resumes falling without driver input");
                    for(int i=1;i<10;++i) yard->advanceTruck(.01f,{});
                    require(yard->truck.body.z<floor+.99f && yard->truck.body.z>floor+.8f && yard->truck.body.vz<0,
                            "Gravity, not a snap to terrain, lowers a new truck during the glide");
                    for(int i=0;i<140;++i) yard->advanceTruck(.01f,{.lamp=i==0});
                    require(std::abs(yard->truck.body.z-floor)<.25f && !yard->canSpawnTruck(first,0),
                            "Truck lands and prevents another spawn on top of it");
                    require(yard->spawnTruck(second,1.1f,drawing) && yard->truck.engine.get()!=engine &&
                            std::abs(yard->truck.x-second.x/u)<.001f && std::abs(yard->truck.heading-1.1f)<.001f,
                            "A second truck follows the camera position and yaw");
                    yard->build(state);
                    const auto hit=yard->pickFlightTarget(first,{0,0,-1});
                    require(hit && hit->target==Target::truck && !yard->isActiveTruck(hit->truckId) &&
                            !yard->canSpawnTruck(first,0),"Parked truck is pickable and occupies its own site");
                    for(int i=0;i<70;++i) yard->advanceTruck(.02f,{.lamp=i==0});
                    yard->build(state);
                    const auto checkTruckLights=[&] {
                        const auto& rigs=yard->getLighting().vehicles;
                        require(rigs.size()==2 && rigs[0].count==4 && rigs[1].count==4 &&
                                !rigs[0].lantern && !rigs[1].lantern && rigs[0].layer()!=rigs[1].layer() &&
                                Vector3Distance(rigs[0].center,rigs[1].center)>5*u,
                                "Two lit trucks keep independent head and tail beams");
                        for(unsigned j=0;j<4;++j) {
                            const auto& a=rigs[0].faces[j];
                            const auto& b2=rigs[1].faces[j];
                            require(a.headlight==(j<2) && a.headlight==b2.headlight &&
                                    a.shadowTile.z==b2.shadowTile.z && a.reach==b2.reach &&
                                    a.color.x>0 && b2.color.x>0 && Vector3DotProduct(a.axis,b2.axis)<.9f,
                                    "Uncontrolled headlights and tails retain resolution, throw and vehicle pose");
                        }
                    };
                    checkTruckLights();
                    const auto points=yard->winchTargets();
                    require(points.size()==8 && points.front().anchor.id==hit->truckId &&
                            yard->connectWinch(points.front().anchor),"Two bumper and six side anchors, no self hookup");
                    const auto oldEnd=yard->winchEnd();
                    yard->build(state);
                    for(int i=0;i<110;++i) yard->advanceTruck(.02f,{.winch=1});
                    const auto newEnd=yard->winchEnd();
                    std::cout<<"Winch tow: "<<(newEnd.x-oldEnd.x)/u<<" m, "<<yard->truck.winch.tension<<" N"<<std::endl;
                    require(yard->truck.winch.connected() && newEnd.x>oldEnd.x+.03f*u,
                            "The parked truck rolls towards the tug without starting its engine");
                    yard->disconnectWinch();
                    yard->truck.body.roll=3.14159265f;
                    yard->truck.body.z=floor+2.44f;
                    yard->takeControl(hit->target,hit->truckId);
                    require(yard->truck.engine.get()==engine && yard->truck.driving,"Pick the exact parked truck");
                    yard->build(state);
                    checkTruckLights();
                    const auto inverted=yard->winchTargets();
                    require(inverted.size()==11 && inverted.back().position.z>(floor+1.5f)*u,
                            "An overturned truck retains its pose and exposes three chassis eyes");
                    const auto high=eye(0,900);
                    yard->setObserver(high);
                    yard->build(state);
                    yard->selectScenery(high,{});
                    const auto card=yard->pickFlightTarget(high,{0,0,-1});
                    require(yard->instances()[EngineScene::truckCard].size()==2 &&
                            card && card->truckId==hit->truckId,"Each remote truck card retains its picking identity");
                    yard->setFlightOrigin(std::nullopt);
                    require(!yard->truckInFrame(),"Detached driver is not at the same XY in another frame");
                    yard->returnFromFlight();
                    require(yard->remoteFlight() && yard->truckInFrame(),"Return restores the remote driving frame");
                    yard->teleportWorkshop(yard->getWorkshopLocationIndex(),{});
                    require(yard->truck.engine.get()==stock && !yard->truck.driving,"Teleport restores the berth truck");
                    yard->setObserver({});
                    terrain(0);
                    const auto again=yard->pickFlightTarget(first,{0,0,-1});
                    require(again && again->truckId==hit->truckId,"Spawned trucks survive revisiting their map area");
                    yard->takeControl(again->target,again->truckId);
                    yard->truck.x+=8;
                    yard->recoverTruck();
                    require(yard->truck.driving && std::abs(yard->truck.x)<.001f && !yard->atTruckBay(),
                            "Recovery uses the spawn site, not a fictional remote garage");
                    yard->teleportWorkshop(yard->getWorkshopLocationIndex(),{});
                    const auto dock=yard->getGlobalLocation();
                    const auto local=planner.streamTiles(dock,0);
                    yard->evictTerrainTiles(local);
                    yard->setTerrainTile({local.front(),2,{40,40,40,40}});
                    auto land=std::make_shared<world::MapTile>();
                    land->key=world::tileFor(dock,13);
                    world::MapWindow dry{};
                    dry[world::MapTile::slot(land->key)]=land;
                    yard->setMapWindow(dry);
                    yard->build(state);
                    require(!yard->canSpawnTruck(eye(0,6),0) && !yard->canSpawnTruck(eye(Car::homeX,6),0),
                            "The workshop and its existing truck block the drop");
                    yard->takeControl(Target::truck);
                    {
                        const auto hall=hangar::hall(state.model,state.propellerDiameter_m);
                        const float toe=hall.aft_m-hall.entryRun_m;
                        for(float x=toe;x<=hall.aft_m;x+=.5f) {
                            const auto ground=yard->truckSurface(x,0);
                            const float target=std::lerp(hall.yardHeight_m(),hall.floor_m,(x-toe)/hall.entryRun_m);
                            require(ground.paved && !ground.waterDepth && std::abs(ground.height-target)<.001f &&
                                    std::abs(yard->terrainHeightAt({x*u,0,0})/u-target)<.001f,
                                    "Tires and the camera follow the rear ramp from the yard to the sill");
                        }
                        auto& t=yard->truck;
                        const auto coast=[&](float heading,float target) {
                            t.heading=heading;
                            t.parking=false;
                            t.speed=7;
                            const float spin=t.speed/Tire::loadedRadius_m;
                            t.engine->recover(0,spin*DriveConnection::differentialRatio);
                            for(auto& axle:t.axles) for(auto& w:axle.wheels) w.omega=spin;
                            for(int i=0;i<150 && (target-t.x)*std::cos(heading)>0;++i)
                                yard->advanceTruck(.04f,{});
                            require((target-t.x)*std::cos(heading)<=0 && std::abs(t.y)<1 &&
                                    std::abs(t.body.roll)<.1f && !t.blocked,
                                    "A truck can roll through the rear doorway and over the ramp in both directions");
                        };
                        yard->recoverTruck();
                        coast(t.heading,toe-5);
                        t.settle(yard->truckSurface(t.x,t.y).height);
                        coast(0,Car::homeX);
                        yard->recoverTruck();
                        yard->build(state);
                    }
                    const auto cab=Vector3Add(yard->truckPosition(),{0,0,5*u});
                    require(yard->spawnTruck(eye(-60,6),0,drawing),"Spawn in the workshop frame while driving");
                    yard->build(state);
                    const auto original=yard->pickFlightTarget(cab,{0,0,-1});
                    require(original && original->target==Target::truck && original->truckId==0,
                            "The original truck remains visible next to a spawned truck");
                    yard->takeControl(original->target,original->truckId);
                    require(yard->truck.engine.get()==stock && yard->truck.driving && yard->atTruckBay(),
                            "Picking the workshop truck restores the original vehicle");
                    const auto pusher=yard->pickFlightTarget(eye(-60,8),{0,0,-1});
                    require(pusher && pusher->target==Target::truck,"Select the second local truck");
                    yard->truck.x=-53;
                    yard->truck.heading=0;
                    yard->truck.settle(yard->truckSurface(-53,0).height);
                    yard->truck.parking=false;
                    const auto clock=yard->truck.time;
                    yard->takeControl(Target::truck,pusher->truckId);
                    yard->truck.settle(yard->truckSurface(-60,0).height);
                    yard->truck.parking=false;
                    yard->truck.speed=4;
                    for(int i=0;i<40;++i) {
                        yard->advanceUncontrolled(.016f);
                        yard->advanceTruck(.016f,{});
                    }
                    yard->takeControl(Target::truck);
                    require(yard->truck.x>-52.7f && yard->truck.speed>.5f &&
                            std::abs(yard->truck.time-clock-.64f)<.004f,
                            "Driving into a neutral truck pushes it and advances its clock only once");
                }
                scene->evictTerrainTiles(remote);
                scene->setTerrainTile({remote.front(),2,{22,22,22,22}});
                auto lake=std::make_shared<world::MapTile>();
                lake->key=remote[1];
                std::ranges::fill(lake->cover,world::MapTile::water);
                world::MapWindow window{};
                window[world::MapTile::slot(lake->key)]=lake;
                scene->setMapWindow(window);
                scene->build(state);
                require(scene->terrainCalibrated() && !scene->workshopVisible() &&
                        std::abs(scene->locationAt({}).latitude_deg-target.latitude_deg)<1e-6 &&
                        scene->getGlobalLocation().latitude_deg==home.latitude_deg &&
                        scene->rainSurfaceAt(0,0).water && !scene->getWeather().valid,
                        "A remote flight must anchor the new terrain without copying the dock or its weather");
                scene->setTerrainTile({remote.front(),2,{40,70,25,48}});
                scene->build(state,nullptr,.02f);
                for(int i=0;i<10;++i) scene->build(state,nullptr,.05f);
                const float surface=scene->terrainHeightAt({});
                int wetCorners=0;
                float relief=0;
                for(const auto& v:scene->terrainVertices()) {
                    if(std::hypot(v.position.x,v.position.y)>300*u ||
                       !world::tileContains(lake->key,scene->locationAt(v.position))) continue;
                    relief=std::max(relief,std::abs(v.material.z-surface));
                    require(std::abs(scene->terrainHeightAt(v.position)-v.material.z)<.002f,
                            "During a DEM blend lake rendering and contacts share the same spline knots");
                    ++wetCorners;
                }
                require(wetCorners>100 && relief<.001f*u,"A lake must stay flat while its provisional survey blends");
                const Vector3 dive{0,0,surface-2*u};
                const float bottom=surface-scene->waterDepthAt(dive)*u;
                const auto bedAtOrigin=[&](float height) {
                    int copies=0;
                    for(const auto& v:scene->terrainVertices()) if(v.position.x==0 && v.position.y==0) {
                        if(std::abs(v.solidHeight()-height)>.003f*u) return false;
                        ++copies;
                    }
                    return copies==6;
                };
                require(scene->immersion(dive).y>2 && bedAtOrigin(bottom),
                        "All six terrain corners share the same chart bottom as vehicle and camera");
                const auto generation=scene->terrainRevision();
                const auto originalSize=scene->terrainVertices().size();
                auto lakeSurvey=std::make_shared<world::DepthTile>();
                lakeSurvey->key=world::DepthTile::parent(lake->key);
                lakeSurvey->lakes.assign(side*side,64);
                world::DepthWindow surveyed{};
                surveyed[world::DepthTile::slot(lakeSurvey->key)]=lakeSurvey;
                const float originalDepth=scene->waterDepthAt(dive);
                const float referenceDepth=world::sounding({},window,lake->key,
                    float(world::tileUv(lake->key,target)[0]),float(world::tileUv(lake->key,target)[1]),
                    float(world::DepthTile::circumference*std::cos(target.latitude_deg*std::numbers::pi/180)/(8192*side))).meters;
                scene->setDepthWindow(surveyed);
                scene->build(state,nullptr,0);
                require(scene->terrainRevision()>generation && scene->terrainVertices().size()==originalSize &&
                        std::abs(scene->waterDepthAt(dive)-originalDepth+referenceDepth-std::expm1(2.f))<.01f &&
                        bedAtOrigin(surface-scene->waterDepthAt(dive)*u),
                        "A late chart updates the shared terrain bottom without adding geometry or changing the surface");
                scene->setDepthWindow({});
                scene->setMapWindow({});
                require(scene->immersion(dive).y==0 && scene->cameraFloor(dive,1)>=scene->terrainHeightAt(dive)+.99f*u,
                        "A missing shoreline must not let the camera go underground");
                scene->setFlightOrigin(std::nullopt);
                scene->build(state);
                require(scene->workshopVisible() && !scene->terrainCalibrated() &&
                        std::abs(scene->locationAt({}).latitude_deg-home.latitude_deg)<1e-6,"Return restores the dock");
                scene->teleportWorkshop(0);
                require(!scene->terrainCalibrated(), "Teleport must reset the datum");
                // Continuous southbound travel, not a series of search jumps.
                // Keep 32 mm ribbons distinct, even across the equator.
                {
                    Vector3 eye{0,0,85*u};
                    scene->setObserver({0,0,18000000*u},true);
                    require(!scene->remoteFlight(),"Altitude alone must not detach the dock frame");
                    const auto fly=[&](float north) {
                        eye.y+=north*u;
                        const auto intended=scene->locationAt(eye);
                        scene->setObserver(eye,true);
                        eye=scene->observerPosition();
                        const auto actual=scene->locationAt(eye);
                        require(world::bearingTo(actual,intended).distance_m<.02 && eye.z==85*u &&
                                std::abs((eye.y+.032f*u)-eye.y-.032f*u)<.002f*u,
                                "Rebasing preserves location, altitude and grass-scale precision");
                    };
                    for(int i=0;i<120;++i) fly(-50000);
                    require(scene->remoteFlight() && scene->locationAt(eye).latitude_deg<0,
                            "Reach southern Africa in bounded flight coordinates");
                    for(int i=0;i<120;++i) fly(50000);
                    require(!scene->remoteFlight() && world::bearingTo(scene->locationAt(eye),scene->getGlobalLocation()).distance_m<5,
                            "Rejoin the workshop frame on the way home");
                    scene->setObserver({});
                }
                // Restore the default ranges before submitting the first
                // worker job, not halfway through the late-footprint test.
                scene->selectScenery({},{});
                scene->enableTerrainWorker();
                scene->setFlightOrigin(summit);
                scene->evictTerrainTiles(alpine);
                scene->setTerrainTile({alpine.front(),2,{4500,4500,4500,4500}});
                scene->build(state,nullptr,.016f);
                scene->setFlightOrigin(target);
                scene->evictTerrainTiles(remote);
                scene->setTerrainTile({remote.front(),256,std::vector<float>(256*256,30)});
                auto lawn=std::make_shared<world::MapTile>();
                lawn->key=remote[1];
                std::ranges::fill(lawn->cover,world::MapTile::grass);
                window[world::MapTile::slot(lawn->key)]=lawn;
                scene->setMapWindow(window);
                const auto deadline=std::chrono::steady_clock::now()+std::chrono::seconds(10);
                while(scene->terrainVertices().empty() && std::chrono::steady_clock::now()<deadline) {
                    scene->build(state,nullptr,.016f);
                    std::this_thread::sleep_for(std::chrono::milliseconds(1));
                }
                require(!scene->terrainVertices().empty() && !scene->nativeVertices().empty() &&
                        std::abs(scene->terrainHeightAt({})-base)<.02f*u,
                        "Publish a completed native terrain job after a teleport");
                scene->selectScenery({0,0,base+u},{});
                require(!scene->instances()[EngineScene::grassClose].empty(),
                        "Publish only the destination terrain and its prepared grass masks");
                const auto groundRevision=scene->terrainRevision();
                auto closeTile=std::make_shared<world::MapTile>();
                closeTile->key=world::tileFor(target,14);
                closeTile->buildings.push_back({.5f,.5f,.01f,.005f,0,12});
                world::MapWindow closeWindow{};
                closeWindow[world::MapTile::slot(closeTile->key)]=closeTile;
                scene->setMapWindow(window,closeWindow);
                const auto timeout=std::chrono::steady_clock::now()+std::chrono::seconds(10);
                const auto hasHouse=[&] {
                    for(int i=EngineScene::detailedHouse;i<=EngineScene::houseCard;++i)
                        if(!scene->instances()[i].empty()) return true;
                    return false;
                };
                do {
                    scene->build(state,nullptr,.016f);
                    scene->selectScenery({0,0,base+u},{});
                    std::this_thread::sleep_for(std::chrono::milliseconds(1));
                } while(!hasHouse() && std::chrono::steady_clock::now()<timeout);
                require(hasHouse(),"Publish late buildings on the scenery worker");
                require(scene->terrainRevision()==groundRevision && !scene->terrainIndices().empty(),
                        "Late buildings must not replace native terrain");
                require(!scene->instances()[EngineScene::grassClose].empty(),"Keep grass when adding buildings");
                {
                    // Submit identical decoded geometry, then queue a real
                    // removal behind it. Only the removal needs an upload.
                    const Vector3 eye{0,0,base+u};
                    const auto revision=scene->instanceRevision();
                    auto duplicate=closeWindow;
                    duplicate[world::MapTile::slot(closeTile->key)]=std::make_shared<world::MapTile>(*closeTile);
                    scene->setMapWindow(window,duplicate);
                    scene->build(state,nullptr,.016f);
                    const auto waitForHouse=[&](bool expected) {
                        const auto end=std::chrono::steady_clock::now()+std::chrono::seconds(10);
                        do {
                            scene->build(state,nullptr,.016f);
                            scene->selectScenery(eye,{});
                            if(hasHouse()==expected) return;
                            std::this_thread::sleep_for(std::chrono::milliseconds(1));
                        } while(std::chrono::steady_clock::now()<end);
                        require(false,"Timed out publishing replacement footprints");
                    };
                    scene->setMapWindow(window);
                    waitForHouse(false);
                    require(scene->instanceRevision()==revision+1,"Duplicate footprint forced another upload");
                    scene->setMapWindow(window,closeWindow);
                    waitForHouse(true);
                    require(scene->instanceRevision()==revision+2,"Restored footprint was not uploaded once");
                }
                const auto fullSize=scene->terrainVertices().size();
                const auto nativeCount=scene->nativeVertices().size();
                for(float quality:{.8f,.2f,1.1f,1.f}) {
                    view_settings::Scenery ranges;
                    ranges.quality=quality;
                    scene->setObjectRanges(ranges);
                    scene->selectScenery({0,0,base+u},ranges);
                    scene->build(state,nullptr,.016f);
                    require(scene->terrainRevision()==groundRevision && scene->terrainVertices().size()==fullSize &&
                            scene->nativeVertices().size()==nativeCount && hasHouse(),
                            "Changing the billboard threshold keeps the worker mesh and resident footprints");
                }
                {
                    // A disk fallback may be refreshed even when the camera is stationary.
                    const auto slot=world::MapTile::slot(lawn->key);
                    const auto solved=scene->getMapWindow()[slot];
                    window[slot]=std::make_shared<world::MapTile>(*lawn);
                    scene->setMapWindow(window,closeWindow);
                    require(solved && scene->getMapWindow()[slot]==solved,
                            "Keep the last solved map until its same-key refresh can be published");
                    const auto until=std::chrono::steady_clock::now()+std::chrono::seconds(10);
                    while(scene->terrainRevision()==groundRevision && std::chrono::steady_clock::now()<until) {
                        scene->build(state,nullptr,.016f);
                        std::this_thread::sleep_for(std::chrono::milliseconds(1));
                    }
                    require(scene->getMapWindow()[slot]==window[slot],
                            "Publish the refreshed ground and its mesh together");
                }
                {
                    // A loaded meadow stays on screen while the worker moves
                    // the grid. Camera motion after submission must survive.
                    Vector3 eye{13000*u,0,base+u};
                    const auto nextTiles=planner.streamTiles(scene->locationAt(eye),0);
                    scene->evictTerrainTiles(nextTiles);
                    scene->setTerrainTile({nextTiles.front(),256,std::vector<float>(256*256,30)});
                    auto field=std::make_shared<world::MapTile>();
                    field->key=nextTiles[1];
                    std::ranges::fill(field->cover,world::MapTile::grass);
                    world::MapWindow maps{};
                    maps[world::MapTile::slot(field->key)]=field;
                    scene->setMapWindow(maps);
                    scene->setObserver(eye,true);
                    scene->build(state,nullptr,.016f);
                    require(!scene->terrainVertices().empty(),"Keep visible terrain during a frame change");
                    eye.x+=2*u;
                    const auto intended=scene->locationAt(eye);
                    const auto limit=std::chrono::steady_clock::now()+std::chrono::seconds(10);
                    do {
                        scene->setObserver(eye,true);
                        scene->build(state,nullptr,.016f);
                        eye=scene->observerPosition();
                        std::this_thread::sleep_for(std::chrono::milliseconds(1));
                    } while(eye.x>100*u && std::chrono::steady_clock::now()<limit);
                    scene->selectScenery(eye,{});
                    require(std::abs(eye.x-2*u)<.02f*u && world::bearingTo(scene->locationAt(eye),intended).distance_m<.02 &&
                            !scene->nativeVertices().empty() && !scene->instances()[EngineScene::grassClose].empty() &&
                            std::abs(scene->terrainHeightAt(eye)-base)<.02f*u,
                            "Publish reprojected grass and native ground together at the current eye");
                    scene->setObserver({});
                }
                {
                    // Simulate crossing several fine tiles before a cruise
                    // build finishes. First show its usable broad surface,
                    // then converge on the latest observer without a stop.
                    scene->setTerrainLod(1);
                    const auto origin=scene->locationAt({});
                    const auto cruise=planner.transitTiles(origin,origin);
                    scene->evictTerrainTiles(cruise.elevation);
                    scene->setTerrainTile({cruise.elevation[1],2,{30,30,30,30}});
                    scene->build(state,nullptr,.016f);
                    const auto rev=scene->terrainRevision();
                    const Vector3 eye{2300*u,0,base+u};
                    const auto destination=scene->locationAt(eye);
                    const auto moved=planner.transitTiles(destination,destination);
                    scene->evictTerrainTiles(moved.elevation);
                    scene->setObserver(eye,true);
                    scene->setTerrainTile({moved.elevation.front(),2,{40,40,40,40}});
                    const auto until=std::chrono::steady_clock::now()+std::chrono::seconds(10);
                    const auto awaitMesh=[&](auto previous) {
                        do {
                            scene->build(state,nullptr,.016f);
                            std::this_thread::sleep_for(std::chrono::milliseconds(1));
                        } while(scene->terrainRevision()==previous && std::chrono::steady_clock::now()<until);
                        require(scene->terrainRevision()!=previous && !scene->terrainVertices().empty(),
                                "Cruise builds must make progress across tile changes");
                    };
                    awaitMesh(rev);
                    awaitMesh(scene->terrainRevision());
                    const auto far=planner.transitTiles({0,-179.999,0},{0,179.9,0});
                    scene->evictTerrainTiles(far.elevation);
                    scene->setMapWindow({});
                    scene->selectScenery(eye,{});
                    require(scene->terrainTileCount()==0 && scene->terrainVertices().empty() &&
                            scene->nativeVertices().empty() && !hasHouse() &&
                            scene->instances()[EngineScene::grassClose].empty(),
                            "Immediately retire unreachable geometry and foliage on a large jump");
                    scene->setTerrainLod(0);
                }
                scene->setFlightOrigin(std::nullopt);
                // The worker borrows the terrain frame. That must not turn a
                // local job into a remote flight and resurrect a mapped house
                // on top of the hangar when the camera backs away.
                auto homes=std::make_shared<world::MapTile>();
                homes->key=world::tileFor(scene->getGlobalLocation(),13);
                const auto berth=world::tileUv(homes->key,scene->getGlobalLocation());
                const float bx=float(berth[0]),by=float(berth[1]);
                homes->buildings.push_back({bx,by,.006f,.004f,0,9});
                homes->buildings.push_back({bx+(bx>.5f ? -.1f : .1f),by,.006f,.004f,0,9});
                world::MapWindow port{};
                port[world::MapTile::slot(homes->key)]=homes;
                scene->setMapWindow(port,fullFootprints(*homes));
                scene->setObserver(above);
                scene->evictTerrainTiles(dock);
                scene->setTerrainTile({dock.front(),2,{30,30,30,30}});
                const auto untilPort=std::chrono::steady_clock::now()+std::chrono::seconds(10);
                do {
                    scene->build(state,nullptr,.016f);
                    scene->selectScenery(above,{});
                    std::this_thread::sleep_for(std::chrono::milliseconds(1));
                } while(!hasHouse() && std::chrono::steady_clock::now()<untilPort);
                require(batches[EngineScene::houseCard].size()==1 && batches[EngineScene::hangarCard].size()==1 &&
                        std::abs(batches[EngineScene::houseCard].front().positionAngle.x)>50*u,
                        "Worker retains the neighbouring house, never a generic copy of the hangar");
                scene->setObserver({});
                scene->setFlightOrigin(std::nullopt);
                scene->build(state);
            }
            require(hasShaft(*scene, *shaft), "Output shaft missing from rotor");
            std::vector<Matrix> transforms;
            scene->getMovingPartTransforms(state, transforms);
            const auto pose = scene->getPropellerTransform(state);
            for (Vector3 p : {hub, Vector3{0,1,0}, Vector3{0,0,1}})
                require(Vector3Distance(Vector3Transform(p, transforms.front()), Vector3Transform(p, pose)) < 1e-5f,
                        "Shutter and opaque rotor disagree under block motion");
        }

        view_settings::XRayGroups groups;
        groups[view_settings::XRayGroup::drive] = false;
        scene->setXRayGroups(groups);
        scene->build(state);
        require(!hasShaft(*scene, *shaft), "Hidden drive still visible");
        scene->setXRayGroups({});

        if (doc.propeller.bladeType==BladeType::marine) {
            scene->boat.board();
            scene->boat.advance(.02f,{});
            const auto& view=scene->build(state);
            const auto first=view.begin()+scene->getGlassVertexStart();
            const auto end=view.begin()+scene->getSortedGlassStart();
            require(first==end,"Boarding without terrain must not create artificial water");
            scene->boat.dock();
        }
        const auto removed = *shaft;
        auto stripped = std::make_shared<EngineLayout<float>>(layout);
        std::erase_if(stripped->shafts, [](const auto& s) { return s.role == ShaftRole::propeller; });
        state.layout = stripped;
        scene->setXRay(false);
        scene->build(state);
        require(!hasShaft(*scene, removed), "A removed shaft must not be redrawn as hub hardware");
    }
} catch (const std::exception& e) {
    std::cerr << e.what() << std::endl;
    return 1;
}
