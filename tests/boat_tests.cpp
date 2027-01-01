#include "workshop/fishing_boat.hpp"
#include "workshop/fishing_game.hpp"
#include "editor/engine_document.hpp"
#include "audio/vehicle_exhaust.hpp"
#include <iostream>
#include <map>

using namespace SimulatorSandbox;

using Boat = workshop::FishingBoat;
void require(bool ok,const char* why) { if(!ok) throw std::runtime_error(why); }

void testHull() {
    using Hull=workshop::LaunchHull;
    using Point=std::array<float,3>;
    std::map<std::pair<Point,Point>,int> edges;
    float volume=0;
    for (const auto& panel : Hull::panels()) {
        const auto a=panel.a,b=panel.b,c=panel.c;
        const auto normal=Vector3CrossProduct(Vector3Subtract(b,a),Vector3Subtract(c,a));
        require(Vector3Length(normal)>1e-7f,"Degenerate hull triangle");
        volume+=Vector3DotProduct(a,normal)/6;
        if (panel.exterior()) {
            require(Vector3DotProduct(normal,{0,(a.y+b.y+c.y)/3,0})>=-1e-6f,
                    "Hull sides must face outward on both sides");
        }
        auto previous=c;
        for (auto v : {a,b,c}) {
            ++edges[{{previous.x,previous.y,previous.z},{v.x,v.y,v.z}}];
            previous=v;
        }
    }
    for (const auto& [edge,count] : edges) {
        const auto reverse=edges.find({edge.second,edge.first});
        require(count==1 && reverse!=edges.end() && reverse->second==1,
                "Hull must have two oppositely wound faces per seam, including the cockpit and both ends");
    }
    require(volume>0,"Closed hull must be wound outward");
}

void testFishing() {
    workshop::FishingGame game;
    using State = workshop::FishingGame::State;
    game.advance(.02f,0,true,false,false);
    for (int i=0;i<360 && game.state==State::waiting;++i) game.advance(.02f,0,false,false,false);
    require(game.state==State::bite,"No bite");
    game.advance(.02f,0,false,true,true);
    for (int i=0;i<800 && game.state==State::fighting;++i) game.advance(.02f,0,false,false,game.tension<.55f);
    require(game.state==State::landed && game.caught==1 && game.weight>0,"Reeling in a fish");
    game.stow();
    game.advance(.02f,0,true,false,false);
    game.advance(.02f,2,false,false,false);
    require(game.state==State::lost && game.caught==1,"Broken line");
}

void testWater() {
    {
        workshop::CanalWater flow({0,0});
        flow.follow(0,0);
        flow.updateCurrent(0,0,[](float,float){return Vector2{1.5f,-.5f};});
        flow.advance(.5f);
        flow.follow(2,-1);
        const auto water=flow.resolved(2,-1);
        require(water.u==1.5f && water.v==-.5f && water.height==0 &&
                flow.sample(2,-1).u==0 && flow.surfaceCell(0,0).u==1.5f,
                "Uniform inflow must survive damping and grid shifts without creating a wake");
        flow.displace(2,-1,.0005f);
        flow.advance(.1f);
        float mass=0,east=0,north=0;
        for(int j=0;j<flow.side;++j) for(int i=0;i<flow.side;++i) {
            const float h=flow.disturbanceCell(i,j).height;
            mass+=h;
            east+=h*(flow.left()+i*flow.dx-2);
            north+=h*(flow.bottom()+j*flow.dx+1);
        }
        require(mass>0 && std::abs(east/mass-.15f)<.015f && std::abs(north/mass+.05f)<.015f,
                "The disturbance must drift downstream, not just report current in a velocity getter");
        flow.setBanks([](float x,float){return x>2 ? 0.f : 1.f;});
        require(flow.surfaceCell(36,28).u==0,"Dry cells cannot carry a prescribed current");
        flow.updateCurrent(2,-1,[](float,float){return Vector2{-1,0};});
        flow.advance(.1f);
        require(flow.current().x>0 && flow.current().x<1.5f,"Forecast updates must blend, not snap");
    }
    {
        workshop::CanalWater calm;
        calm.follow(0,0);
        calm.weather(1800000000.,true,workshop::Breeze{0,0});
        calm.advance(.5f);
        calm.follow(.25f,-.5f);
        calm.advance(.5f);
        for(const auto& mode:calm.waves.modes)
            require(mode.amplitude==0,"Still water must not generate swell or optical ripples");
        for(int j=0;j<calm.side;++j) for(int i=0;i<calm.side;++i) {
            const auto v=calm.surfaceCell(i,j);
            require(v.height==0 && v.u==0 && v.v==0,"Calm grid must stay flat through patch shifts");
        }
    }
    {
        workshop::CanalWater waves({7,0});
        waves.time=1800000000.;
        waves.setDepth(.35f);
        const auto shallow=waves.waves.modes[0];
        const float phase=waves.phaseAt(shallow);
        waves.setDepth(4200);
        const auto deep=waves.waves.modes[0];
        require(deep.omega>shallow.omega && deep.depthGain>shallow.depthGain &&
                std::abs(std::remainder(waves.phaseAt(deep)-phase,6.2831853f))<.0001f,
                "Changing bathymetry must change dispersion without teleporting wave crests");
        for(auto wind:{workshop::Breeze{0,-7},{7,0},{-7,0},{0,7}}) {
            waves.waves.drive(wind,1);
            float energy=0;
            for(int i=workshop::CanalWaves::swellCount;i<int(waves.waves.modes.size());++i) {
                auto m=waves.waves.modes[i];
                energy+=m.amplitude*(m.kx*wind.x+m.ky*wind.y);
            }
            require(energy>0,"All compass directions must generate downwind ripples");
        }
        waves.follow(20000,45);
        waves.impulse(20000,45,20,0);
        float impulse=waves.sample(20000,45).u;
        waves.translate(-20000,-45);
        require(impulse>0 && waves.sample(0,0).u==impulse,"Rebasing must carry the wake with the launch");
    }
    {
        workshop::CanalWater ripples({7,0});
        for(int i=0;i<workshop::CanalWaves::swellCount;++i)
            ripples.waves.modes[i].amplitude=0;
        ripples.follow(0,0);
        float detail=0;
        for(int i=0;i<ripples.side;++i) {
            const auto cell=ripples.surfaceCell(i,ripples.side/2);
            require(cell.height==0 && cell.u==0 && cell.v==0,
                    "Sub-grid ripples must not alias into the wake mesh or water velocity");
            detail=std::max(detail,std::abs(ripples.surface(i*.01f,0).height));
        }
        require(detail>.0001f,"Filtering the coarse grid must preserve fine surface waves");
    }
    workshop::CanalWater water;
    workshop::CanalWater weak({0,.6f}), strong({0,1.2f});
    require(strong.waves.peakPeriod > weak.waves.peakPeriod &&
            strong.waves.significantHeight > weak.waves.significantHeight,
            "A stronger along-quay breeze should develop longer and higher ripples");
    for (int i=0; i<1200; ++i) {
        const auto wind=workshop::Breeze::at(.1*i);
        require(wind.speedSquared()<2, "The canal breeze should remain mild");
    }
    // A render-only wave added after the solver would leave both impulse
    // responses identical. Check the transported disturbance itself.
    for (auto* patch : {&weak,&strong}) {
        patch->follow(15,10);
        patch->impulse(15,10,40,0);
        patch->advance(.2f);
    }
    require(std::abs(weak.sample(15,10).height-strong.sample(15,10).height)>1e-9f,
            "Wave velocities and slopes must participate in CFD transport");
    const auto crest=strong.surface(15,10);
    strong.follow(16,11);
    require(std::abs(strong.surface(15,10).height-crest.height)<1e-6f,
            "Grid translation must preserve the wave phase and wake");
    water.follow(15,10);
    water.impulse(15,10,40,0);
    const auto speed=water.sample(15,10).u;
    water.follow(16,11);
    require(speed>0 && water.sample(15,10).u==speed,"Moving frame must preserve world momentum");
    water.advance(.02f);
    require(water.sample(15,10).height<0 && water.sample(15.25f,10).height>0,"Wake from divergence");
    water.follow(55,40);
    require(water.sample(55,40).u==0,"Incoming water must have no residual wake");
}

void testLaunchContacts(const engine_document::Document& drawing) {
    Boat b;
    b.install(drawing);
    b.heading=0;
    b.tilt=.45f;
    b.steer=.35f;
    b.rod=workshop::FishingGame::Rod{true,.4f};
    const auto contains=[&](Vector3 local) {
        const auto p=Vector3Transform(local,b.attitude());
        return std::ranges::any_of(b.colliders(),[&](const auto& box) {
            return std::abs(p.x-box.x)<=box.halfLength+.0001f &&
                std::abs(p.y-box.y)<=box.halfWidth+.0001f && std::abs(p.z-box.z)<=box.halfHeight+.0001f;
        });
    };
    for(float angle:{0.f,1.3f,3.14f}) {
        b.roll=angle;
        require(contains(b.screwPosition()) && contains(b.rod->point(1)) && contains({1.65f,0,2.54f}) && contains({.7f,.8f,1.68f}) &&
                contains({-.93f,.97f,.25f}) && contains({-2.1f,.44f,.67f}) && contains({.12f,0,1.51f}),
                "Outfit and trimmed, steering drive have colliders through a capsize");
        for(const auto& panel:workshop::LaunchHull::panels())
            require(contains(panel.a),"No panel outside launch collision geometry");
    }
    b.rod.reset();
    b.roll=.14f;
    b.tilt=.14f;
    b.heave=.28f;
    b.rollRate=1.5f;
    b.adrift=true;
    b.tow=Winch::Tow{{Winch::Kind::truck},workshop::BoatRig::eyes[0],{1950,180,0}};
    workshop::LaunchBed bed;
    float peak=0;
    for(int i=0;i<600;++i) {
        bed.fill(b.x,b.y,[](float x,float y) {
            return workshop::LaunchBed::Column{.055f*std::sin(1.7f*x+.8f*y),0,0};
        });
        if(i==320) b.tow.reset();
        b.advance(.008f,{},&bed);
        peak=std::max(peak,std::abs(b.rollRate));
    }
    std::cout<<"Dry tow: x "<<b.x<<" peak roll speed "<<peak<<" final "<<b.rollRate<<std::endl;
    require(b.x>Boat::dockX+1 && peak<4 && b.onLand && b.aground && std::abs(b.rollRate)<.15f &&
            b.splashes.pending.empty(),"Towing over dry ground must dissipate rolling motion after release");

    Boat inverted;
    inverted.install(drawing);
    inverted.adrift=true;
    inverted.roll=PI;
    inverted.heave=2.4f;
    bed.fill(inverted.x,inverted.y,[](float,float){return workshop::LaunchBed::Column{0,0,0};});
    for(int i=0;i<350;++i) inverted.advance(.008f,{},&bed);
    const auto mast=Vector3Transform({1.65f,0,2.565f},inverted.attitude());
    require(inverted.aground && inverted.originHeight()+mast.z>-.03f,
            "The mast must contact the ground instead of passing through it during a rollover");
}

void testSpray(const engine_document::Document& drawing) {
    Boat b;
    b.install(drawing);
    b.water=workshop::CanalWater({0,0});
    b.board();
    b.advance(.02f,{});
    require(b.splashes.pending.empty(),"A resting hull makes no spray");
    b.speed=6;
    for(int i=0;i<5;++i) b.advance(.02f,{});
    require(!b.splashes.pending.empty(),"A fast bow wave breaks into spray without a vertical drop");
    b.splashes.pending.clear();
    b.heaveRate=-1.8f;
    b.advance(.02f,{});
    workshop::SplashCloud cloud;
    cloud.collect(b.splashes,{18,0,2});
    const auto hit=cloud.sound({28,0,2});
    require(!cloud.drops.empty() && hit.strength>0 && Vector3Length(hit.offset)<4 &&
            b.splashes.pending.empty(),"Hull impact creates a localized splash and sound once");
    const auto z=cloud.drops.front().position.z;
    cloud.advance(.02f);
    require(cloud.drops.front().position.z>z,"Water leaves the surface");
    cloud.advance(1.5f);
    require(cloud.drops.empty() && !cloud.sound({}).strength,"Spray and sound expire");
}

void testGrounding(const engine_document::Document& drawing) {
    const auto step=[](Boat& b,float slope) {
        workshop::LaunchBed bed;
        const auto coverage=[](float x,float){return std::clamp(.5f-x*.1f,0.f,1.f);};
        bed.fill(b.x,b.y,[&](float x,float y) {
            return workshop::LaunchBed::Column{slope*std::max(x,0.f),.14f*std::max(-x,0.f),coverage(x,y)};
        });
        b.water.setBanks(coverage);
        b.advance(.02f,{},&bed);
    };
    const auto run=[&](float speed,float slope) {
        Boat b;
        b.install(drawing);
        b.x=-3.6f;
        b.heading=0;
        b.speed=speed;
        b.water=workshop::CanalWater({0,0});
        b.board();
        for(int i=0;i<150;++i) step(b,slope);
        std::cout<<"Beach run "<<speed<<" m/s, grade "<<slope<<": "<<b.x<<" m, speed "<<b.groundSpeed()
                 <<", lift "<<b.originHeight()<<", pitch "<<b.pitch<<", grounded "<<b.aground<<std::endl;
        require(std::isfinite(b.x) && std::abs(b.heave)<1 && std::abs(b.pitch)<.7f,
                "Bed contact must not launch or bury the hull");
        return b;
    };
    const auto slow=run(1.f,.06f);
    auto cruise=run(2.8f,.06f);
    auto fast=run(7.f,.06f);
    const auto flat=run(7.f,0.f);
    require(slow.x<0 && cruise.aground && cruise.x+2.4f>0 && cruise.x>slow.x &&
            fast.x>0 && fast.x>cruise.x+1 && flat.x>fast.x,
            "Momentum carries the hull up a beach; climbing costs kinetic energy");
    require(fast.aground && fast.groundSpeed()<.1f && fast.originHeight()>.18f,
            "A beached hull rests on the bed and loses speed to friction");
    cruise.tow=Winch::Tow{{Winch::Kind::truck},{-2,0,.4f},{-1800,0,0}};
    for(int i=0;i<120 && cruise.x>-5;++i) step(cruise,.06f);
    require(cruise.x<-4 && !cruise.aground,"A stern tow must refloat the boat without recovery");
    const auto stop=fast.x;
    workshop::LaunchBed dry;
    dry.fill(fast.x,fast.y,[](float,float){return workshop::LaunchBed::Column{0,0,0};});
    fast.tilt=.48f;
    for(int i=0;i<70;++i) fast.advance(.02f,{.paddle=true},&dry);
    require(fast.aground && fast.load.wet==0 && std::abs(fast.x-stop)<.1f,
            "No phantom paddling, propeller immersion or water thrust on land");
    dry.fill(fast.x,fast.y,[](float,float){return workshop::LaunchBed::Column{0,0,1};});
    fast.advance(.02f,{.paddle=true},&dry);
    require(fast.onLand && fast.load.wet==0 && !fast.rowing.visible,
            "An exposed chart polygon with zero remaining water cannot wet a shaft or blade");
}

int main(int argc,char** argv) try {
    require(argc==2,"Expected a launch drawing");
    testHull();
    testFishing();
    testWater();
    Boat b;
    auto d=engine_document::load<float>(argv[1]);
    {
        Boat launch;
        launch.install(d);
        require(launch.predictiveInstalled(),"Predictive launch installation");
        launch.board();
        const auto initialMass=launch.hull.mass;
        for(int i=0;i<350;++i)
            launch.advance(.02f,{.trim=i>=100?1.f:0.f,.pull=i==0});
        std::cout<<"Predictive wet idle "<<launch.rpm<<" RPM, "<<launch.load.thrust<<" N"<<std::endl;
        require(launch.rpm>500 && launch.load.wet>0 && launch.load.thrust>0 && launch.hull.mass<initialMass,
                "Predictive launch must sustain wet idle after a cold pull");
        std::vector<float> samples;
        unsigned lost=0;
        require(launch.audioFeed && launch.audioFeed->read(samples,2400,true,lost)==2400 &&
                std::ranges::any_of(samples,[](float x){return std::isfinite(x) && std::abs(x)>1e-7f;}),
                "Predictive launch must publish measured exhaust");
        const float idle=launch.rpm;
        const auto feed=launch.audioFeed;
        auto draft=d;
        draft.layout.incomplete=true;
        bool rejected=false;
        try { launch.install(draft); }
        catch(const std::invalid_argument&) { rejected=true; }
        require(rejected && launch.predictiveInstalled() && launch.rpm==idle &&
                launch.ignition && launch.audioFeed==feed,
                "A dismantled refit must leave the running launch and exhaust stream intact");
        for(int i=0;i<80;++i) launch.advance(.02f,{.throttle=1.f});
        require(launch.rpm>idle && launch.load.thrust>20,"Predictive launch must respond to throttle");
        for(int i=0;i<100;++i) launch.advance(.02f,{.kill=true});
        require(!launch.ignition && !launch.audioFeed && std::abs(launch.rpm)<idle,
                "Predictive launch must coast down with ignition cut");
        launch.install(d);
        require(launch.predictiveInstalled() && launch.rpm==0,"Cold launch refit");
    }
    testGrounding(d);
    testLaunchContacts(d);
    testSpray(d);
    {
        Boat rowboat;
        rowboat.install(d);
        rowboat.board();
        const auto stowed=rowboat.colliders().size();
        rowboat.water.weather(0,true,workshop::Breeze{0,0});
        for(int i=0;i<15;++i) rowboat.advance(.02f,{.paddle=true});
        const auto first=rowboat.rowing.pose(1,0);
        require(rowboat.rowing.visible && first.point(workshop::Rowing::tip).z<0 &&
                first.normal.x>.8f && rowboat.colliders().size()>stowed,"Square and immerse the sculls at the catch");
        for(int i=0;i<30;++i) rowboat.advance(.02f,{.paddle=true});
        const auto last=rowboat.rowing.pose(1,0);
        require(last.point(1.7f).x<first.point(1.7f).x-1 && last.point(-.8f).x>first.point(-.8f).x &&
                Vector3Distance(first.pin,last.pin)<1e-5f && rowboat.speed>.05f,
                "The grip and blade move oppositely about the lock during the drive");
        for(int i=0;i<30;++i) rowboat.advance(.02f,{.paddle=true});
        const auto recovery=rowboat.rowing.pose(-1,0);
        require(recovery.point(workshop::Rowing::tip).z>.1f && std::abs(recovery.normal.z)>.9f &&
                !rowboat.splashes.pending.empty(),"Recover with feathered blades after splashing at the waterline");
        for(int i=0;i<12;++i) rowboat.advance(.02f,{});
        require(!rowboat.rowing.visible && rowboat.colliders().size()==stowed,"Stow the oars after release");
    }
    {
        Boat drifting;
        drifting.install(d);
        drifting.board();
        drifting.water.weather(0,true,workshop::Breeze{0,0});
        drifting.water.updateCurrent(0,0,[](float,float){return Vector2{0,1.2f};});
        for(int i=0;i<25;++i) drifting.advance(.02f,{});
        require(drifting.y>.01f && drifting.speed>0,"A northward current should carry the unpowered launch");
    }
    {
        Boat reverse;
        reverse.install(d);
        reverse.board();
        for(int i=0;i<15;++i) reverse.advance(.04f,{.backPaddle=true});
        require(reverse.y<-.01f,"Back rowing must let the launch pull away from shore");
    }
    {
        Boat capsize;
        capsize.install(d);
        capsize.board();
        capsize.heave=5;
        capsize.pitchRate=5;
        for(int i=0;i<32;++i) capsize.advance(.02f,{});
        require(Vector3Transform({0,0,1},capsize.rotation()).z<-.99f,
                "The launch must pitch through vertical without a stop");
        capsize.pitch=capsize.pitchRate=0;
        capsize.roll=3.12f;
        capsize.rollRate=1;
        capsize.heave=capsize.heaveRate=0;
        for(int i=0;i<150;++i) capsize.advance(.02f,{});
        require(Vector3Transform({0,0,1},capsize.rotation()).z<-.7f &&
                std::abs(capsize.heave)<1 && std::abs(capsize.heaveRate)<1,
                "A capsized hull should remain afloat without snapping upright");
    }
    b.install(d);
    auto bench=d.assemble(d.design);
    bench.setStarterEngaged(true);
    require(bench.getStarterTorque_Nm()>0, "Manual pull needs no battery");
    for (int i=0;i<20000;++i) bench.evolveState(.00002f);
    require(!bench.isStarterEngaged() && bench.getStarterTorque_Nm()==0,"Holding the cord must not keep cranking");
    const auto rpm=bench.getCranckshaftRPM();
    bench.reconfigurePropeller(d.propeller,std::pair{2.1f,.0002f});
    const auto fitted=bench.getSceneState(d.exhaustPipes,d.tailpipes);
    require(fitted.propellerHubX_m==2.1f && bench.getCranckshaftRPM()==rpm,"Live shaft resize must preserve RPM");
    require(std::ranges::any_of(fitted.layout->shafts,[](const auto& s){
        return s.role==ShaftRole::propeller && s.to_m[0]==2.1f;
    }),"Shaft and hub must move together");
    require(b.layout && b.layout->electricDevices.empty() && !b.layout->starter && !d.electrical,"No electrical starter");
    require(b.shaft==d.hubX_m && b.propeller.bladeType==BladeType::marine && b.pullDuration>0,"Shared marine drive");
    Propeller<float> screw(d.propeller);
    screw.calculateLoads(500);
    const auto bollard=-screw.getTorque_Nm();
    screw.setWaterInflow(1,3);
    screw.calculateLoads(500);
    const auto underway=-screw.getTorque_Nm();
    screw.setWaterInflow(0,0);
    screw.calculateLoads(500);
    require(bollard>underway && underway>0 && -screw.getTorque_Nm()<.01f*bollard,"BET load vs advance and immersion");
    screw.sampleWaterDisc(1,1,[](float){return 3.f;});
    screw.calculateLoads(500);
    float waterTorque=0,waterThrust=0;
    screw.waterLoads([&](float r,float axial,float tangential){
        waterTorque+=r*tangential;
        waterThrust+=axial;
    });
    require(std::abs(waterTorque-underway)<.001f && std::abs(waterThrust-screw.getThrust_N())<.001f,
            "Wet ring reactions must recover shaft torque and thrust");
    screw.sampleWaterDisc(-.25f*d.propeller.diameter_m,1,[](float r){return 2.f+r;});
    screw.calculateLoads(500);
    int wetRings=0;
    screw.waterLoads([&](float r,float,float){
        require(r>.25f*d.propeller.diameter_m,"Dry inner blade sections must not drive water");
        ++wetRings;
    });
    require(wetRings>0,"Outer blades must bite even with the hub above water");
    {
        workshop::CanalWater pool;
        pool.follow(0,0);
        pool.displace(.07f,-.08f,.001f);
        float volume=0;
        for(int i=0;i<pool.side;++i) for(int j=0;j<pool.side;++j)
            volume+=pool.disturbanceCell(i,j).height*pool.dx*pool.dx;
        require(std::abs(volume-.001f)<1e-7f,"A sub-cell displacement must conserve volume");
        pool.setBanks([](float x,float){return .49f-.05f*x;});
        pool.displace(-.5f,0,.002f);
        pool.advance(.02f);
        pool.follow(.5f,0);
        pool.advance(.02f);
        require(pool.sample(.25f,0).height==0 && pool.sample(-.25f,0).u==0,
                "A mapped bank must stop wake flux even while the patch translates");
        Boat coast;
        coast.install(d);
        coast.board();
        coast.heading=0;
        coast.speed=2;
        for(int i=0;i<25;++i) coast.advance(.02f,{});
        float crest=0,trough=0;
        for(int i=0;i<pool.side;++i) for(int j=0;j<pool.side;++j) {
            float delta=coast.water.disturbanceCell(i,j).height;
            if(coast.water.left()+i*pool.dx>coast.x+1) crest=std::max(crest,delta);
            trough=std::min(trough,delta);
        }
        std::cout<<"Coast: crest "<<crest<<" m, trough "<<trough<<" m"<<std::endl;
        require(coast.load.wet==0 && coast.rpm==0 && crest>.001f && trough<-.001f,
                "The hull alone must produce a bow wave and drawdown with the screw dry");
    }
    {
        using Rig=workshop::BoatRig;
        using State=Rig::Rope::State;
        Rig rig;
        const Winch::End bow{{0,0,1},{}};
        auto& a=rig.anchor;
        a.start(bow,Rig::eyes[0],{0,0,-5},false);
        for(int i=0;i<800;++i) a.step(.008f,bow,false,{});
        require(a.state==State::holding && std::abs(a.tip.z+5)<.001f &&
                a.line.paid>6 && a.line.paid<6.1f,"Anchor sinks, lands and takes up only slack");
        const auto paid=a.line.paid;
        const auto pull=a.step(.008f,{{2,0,1},{}},false,{});
        require(pull.x<0 && a.line.paid==paid,"Fixed rode resists drift without more payout");
        auto& m=rig.mooring;
        m.start(bow,Rig::eyes[2],{4,0,1},true);
        m.step(.008f,bow,true,{});
        require(m.tip.z>bow.position.z && m.tip.x>0,"Hook begins on a ballistic arc");
        Winch::Vec3 force{};
        for(int i=0;i<175;++i) force=m.step(.008f,bow,true,{});
        require(m.state==State::hauling && m.tip.x==4 && force.x>0 && a.line.connected(),
                "Caught hook draws the cleat toward the post independently of the anchor");
        const float hauling=m.line.paid;
        m.step(.008f,bow,true,{},-1);
        const float eased=m.line.paid;
        m.step(.008f,bow,true,{});
        require(eased>hauling && m.line.paid==eased && m.state==State::holding && a.line.paid==paid,
                "Letting out the mooring overrides automatic haul; release holds the new length");
        for(int i=0;i<1000;++i) m.step(.008f,bow,true,{},-1);
        require(m.line.paid==Rig::throwRange,"Manual payout stops at the end of the mooring rope");
        m.step(.008f,bow,true,{},1);
        require(m.line.paid<Rig::throwRange && m.tip.x==4,"Haul in without unhooking the post");
        a.step(.008f,bow,false,{},-1);
        require(a.line.paid>paid,"Anchor payout works independently of the mooring");
        for(int i=0;i<100;++i) a.step(.008f,bow,false,{},1);
        require(a.line.paid==6 && a.tip.z==-5 && a.state==State::holding,
                "Hauling in slack stops at the bed depth without weighing the anchor");
        a.start(bow,Rig::eyes[0],{0,0,-60},false);
        for(int i=0;i<5000 && a.deployed();++i) {
            a.step(.008f,bow,false,{},-1);
            require(a.line.paid<=Rig::anchorLength && a.state!=State::holding,
                    "No fictitious bottom beyond the end of the rode");
        }
        require(!a.deployed(),"Recover the anchor if the bed is out of reach");
    }
    const auto empty=b.hull;
    {
        auto heavy=d;
        heavy.design.pistonMass_kg+=.5f;
        Boat refit;
        refit.install(heavy);
        require(refit.predictiveInstalled() && std::abs(refit.hull.mass-empty.mass-.5f*b.layout->cylinders.size())<.002f &&
                refit.hull.cg.x<empty.cg.x && refit.hull.pitchInertia>empty.pitchInertia,
                "A heavier stern motor must affect the launch at spawn, before any water steps");
        refit.install(d);
        require(std::abs(refit.hull.mass-empty.mass)<.001f && Vector3Distance(refit.hull.cg,empty.cg)<.0001f,
                "A refit replaces, rather than accumulates, the previous mass distribution");
    }
    b.board();
    std::cout<<"Hull: "<<b.hull.mass<<" kg, yaw inertia "<<b.hull.yawInertia<<std::endl;
    require(std::abs(b.hull.mass-empty.mass-vehicle_mass::operatorKg)<.001f &&
            b.hull.cg.z>empty.cg.z && b.hull.cg.x<empty.cg.x,"Boarding must add the operator at the helm");
    require(b.hull.mass>300 && b.hull.mass<400 && b.hull.yawInertia>450,
            "Include structure, outfitting, operator and motor in the mass distribution");
    // Steering swivels the shaft, propeller and tank as one assembly;
    // a dry stationary motor must not gain or lose mass when it turns.
    Boat steering;
    steering.install(d);
    steering.board();
    const auto straight=steering.hull;
    for(int i=0;i<20;++i) steering.advance(.02f,{.steer=1});
    require(std::abs(steering.hull.mass-straight.mass)<.001f &&
            std::abs(steering.hull.cg.y-straight.cg.y)>.0001f &&
            std::abs(steering.hull.rollInertia-straight.rollInertia)>.01f,
            "The live motor transform must move the CG and rotate its inertia");
    steering.speed=2;
    steering.roll=.18f;
    steering.leave();
    steering.updateWeather(3);
    const auto drift=steering.time;
    require(!steering.aboard && steering.adrift && steering.speed==2 && steering.roll==.18f,
            "Leaving the helm does not reset a moving hull or pin it to the mooring");
    steering.advance(.02f,{});
    require(steering.time>drift && steering.groundSpeed()>0,"An uncrewed boat coasts");
    steering.moor();
    require(std::abs(steering.hull.mass-empty.mass)<.001f &&
            Vector3Distance(steering.hull.cg,empty.cg)<.0001f,"Mooring removes the operator and centres the motor");
    Boat idle;
    idle.install(d);
    idle.updateWeather(1800000000.);
    auto phase=idle.water.phaseAt(idle.water.waves.modes[0]);
    idle.updateWeather(1800000000.+1./60);
    require(std::abs(idle.water.phaseAt(idle.water.waves.modes[0])-phase)>.01f,
            "Waves must move between frames even with Unix timestamps");
    idle.updateWeather(0);
    const auto startRoll=idle.roll;
    idle.updateWeather(1.5);
    require(!idle.aboard && idle.x==Boat::dockX && idle.y==0 &&
            std::abs(idle.roll-startRoll)>.005f && std::abs(idle.roll)<.025f &&
            std::abs(idle.pitch)<.01f && std::abs(idle.heave)<.02f,
            "Mooring should rock slightly without drifting");
    const auto lastRoll=idle.roll;
    idle.board();
    idle.updateWeather(7);
    require(idle.roll==lastRoll && idle.water.time==1.5f,"Boarding should preserve pose and wave phase");
    const float fullMass=idle.hull.mass;
    float minRoll=0,maxRollAtIdle=0;
    for (int i=0;i<650;++i) {
        idle.advance(.02f,{.trim=i>=100?1.f:0.f,.pull=i==0});
        if (i>400) {
            minRoll=std::min(minRoll,idle.rotor.block.orientation_rad[0]);
            maxRollAtIdle=std::max(maxRollAtIdle,idle.rotor.block.orientation_rad[0]);
        }
    }
    std::cout<<"Idle RPM "<<idle.rpm<<", thrust "<<idle.load.thrust<<" N, speed "<<idle.groundSpeed()
             <<" m/s, mount twist range "<<maxRollAtIdle-minRoll<<" rad"<<std::endl;
    require(idle.throttle==0 && idle.load.wet==1 && idle.rpm>500 && idle.load.thrust>0 &&
            idle.load.thrust<22 && idle.groundSpeed()<.45f,"Idle must keep firing without strong thrust");
    require(idle.hull.mass<fullMass,"Fuel consumed by the marine engine must leave the boat's mass budget");
    std::vector<float> exhaust;
    unsigned lost=0;
    require(idle.audioFeed && std::abs(idle.audioFeed->cycleRevolutions-1)<.001 &&
            idle.audioFeed->read(exhaust,2400,true,lost)==2400 &&
            std::ranges::any_of(exhaust,[](float x){return std::isfinite(x) && std::abs(x)>1e-7f;}),
            "The launch must publish measured two-stroke exhaust flow");
    require(minRoll<0 && maxRollAtIdle>0 && maxRollAtIdle-minRoll<.2f &&
            idle.water.time>14,"Elastic engine twist and live CFD must take over after boarding");
    idle.leave();
    const float uncrewedTime=idle.time;
    idle.advance(.02f,{});
    require(idle.ignition && idle.rpm>500 && idle.time>uncrewedTime && idle.lantern,
            "The launch idles with the lantern burning after leaving the helm");
    idle.board();
    // A heavier stern changes the still-water equilibrium. Isolate wave
    // response from settling, engine vibration and that static trim.
    const auto motion=[&](workshop::Breeze wind) {
        Boat boat;
        boat.install(d);
        boat.water.weather(0,true,wind);
        boat.board();
        std::array<Vector3,100> samples;
        for(auto& sample:samples) {
            boat.advance(.02f,{});
            sample={boat.heave,boat.roll,boat.pitch};
        }
        return samples;
    };
    const auto calm=motion({0,0}),swell=motion({3,5});
    float minHeave=1,maxHeave=-1,maxRoll=0,maxPitch=0;
    for(size_t i=0;i<calm.size();++i) {
        const auto delta=Vector3Subtract(swell[i],calm[i]);
        minHeave=std::min(minHeave,delta.x);
        maxHeave=std::max(maxHeave,delta.x);
        maxRoll=std::max(maxRoll,std::abs(delta.y));
        maxPitch=std::max(maxPitch,std::abs(delta.z));
    }
    std::cout<<"Hull: wave heave range "<<maxHeave-minHeave<<" m, max roll "<<maxRoll<<" rad, max pitch "
             <<maxPitch<<" rad"<<std::endl;
    require(maxHeave-minHeave>.02f && maxRoll>.01f && maxPitch>.01f, "Wave-driven heave, roll and pitch");

    bool partial=false,screwSpray=false;
    for(int i=0;i<450;++i){
        Boat::Controls k;
        k.pull=i==0;
        k.throttle=i>50 && i<130;
        k.trim=i>100 && i<175;
        k.steer=i>320 && i<410 ? -1.f : 0.f;
        b.advance(.02f,k);

        partial |= b.load.wet>0 && b.load.wet<1;
        if(b.load.wet>0 && b.load.wet<1) {
            const auto screw=Vector3Transform(b.screwPosition(),b.rotation());
            for(const auto& drop:b.splashes.pending)
                screwSpray|=std::hypot(drop.position.x-b.x-screw.x,drop.position.y-b.y-screw.y)<.2f;
        }
        b.splashes.pending.clear();
        if(i==90) require(b.rpm>1000 && b.load.wet==0,"Dry pull start");
    }
    std::cout<<"RPM "<<b.rpm<<" speed "<<b.speed<<" m/s, thrust "<<b.load.thrust<<" N, inlet "<<b.inletSpeed
             <<", heading "<<b.heading<<std::endl;
    require(screwSpray,"Lowering the spinning long-tail through the surface must throw spray at the screw");
    require(partial && b.load.wet==1 && b.load.torque>0 && b.speed>1 && b.rpm>1000,"Sustained propulsion");

    require(b.heading<1.4f && b.heading>.85f,"Turn under helm without pivoting in place");
    require(b.inletSpeed>0 && std::abs(b.inletSpeed-b.speed*std::cos(b.steer)*std::cos(b.tilt))>.001f,
            "The screw must see local flow and yaw, not just hull speed");
    require(b.rotor.block.position_m[0]<0 && b.rotor.block.position_m[0]>-.04f &&
            std::abs(Vector3Distance(b.motorPosition(),b.screwPosition())-b.shaft)<1e-5f,
            "Thrust should compress the elastic mounting without stretching the shaft");
    const auto hub=Vector3Transform(b.screwPosition(),b.rotation());
    const auto wake=b.water.sample(b.x+hub.x,b.y+hub.y);
    require(std::hypot(wake.u,wake.v)>.01f && std::abs(wake.height)>.00001f,"Prop wash drives the free surface");
    require(!b.nearDock(),"Dock only in reach");
    for (int i=0;i<400;++i) {
        b.advance(.02f,{.steer=-1});
        require(std::abs(b.yaw)<.4f && std::abs(b.roll)<.45f && std::abs(b.pitch)<.2f &&
                std::abs(b.heave)<.24f,"Loaded boat must stay stable at full helm");
    }
    require(b.yaw<-.08f && std::abs(b.sway)>.01f,"Water must resist turning and permit sideslip");
    b.dock();
    require(b.aboard,"Cannot dock from the far canal");
    b.x=Boat::dockX; b.y=Boat::dockRadius-.1f;
    require(b.nearDock(),"Mooring must be available on approach without a hidden speed gate");
    b.dock();
    require(!b.aboard && b.secured && b.ignition && b.rpm>0,"Dock lines secure the boat without cutting the engine");
    const auto dockTime=b.time;
    b.advance(.02f,{});
    require(b.time>dockTime && !b.groundSpeed() && !b.yaw,"Docked engine runs without drifting");
    b.moor();
    const auto originalYaw=b.hull.yawInertia;
    d.propeller.bladeCount=4;
    d.hubX_m=2;
    b.install(d);
    require(b.hull.yawInertia>originalYaw,"New stern equipment must change mass properties");
    require(b.propeller.bladeCount==4 && b.shaft==2 && !b.ignition,"Re-fit from workshop");
    return 0;
} catch(const std::exception& e){std::cerr<<e.what();return 1;}
