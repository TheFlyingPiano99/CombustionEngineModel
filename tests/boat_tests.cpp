#include "workshop/fishing_boat.hpp"
#include "workshop/fishing_game.hpp"
#include "editor/engine_document.hpp"
#include <iostream>

using Boat = workshop::FishingBoat;
void require(bool ok,const char* why) { if(!ok) throw std::runtime_error(why); }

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

int main(int argc,char** argv) try {
    require(argc==2,"Expected a launch drawing");
    testFishing();
    testWater();
    Boat b;
    auto d=engine_document::load<float>(argv[1]);
    b.install(d);
    auto bench=d.assemble(d.design);
    bench.setStarterEngaged(true);
    require(bench.getStarterTorque_Nm()>0, "Manual pull needs no battery");
    for (int i=0;i<20000;++i) bench.evolveState(.00002f);
    require(!bench.isStarterEngaged() && bench.getStarterTorque_Nm()==0,"Holding the cord must not keep cranking");
    const auto rpm=bench.getCranckshaftRPM();
    bench.reconfigurePropeller(d.propeller,std::pair{2.1f,.0002f});
    const auto fitted=bench.getEngineSceneState(d.exhaustPipes,d.tailpipes);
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
    std::cout<<"Hull: "<<b.hull.mass<<" kg, yaw inertia "<<b.hull.yawInertia<<std::endl;
    require(b.hull.mass>300 && b.hull.mass<400 && b.hull.yawInertia>450,
            "Include structure, outfitting, operator and motor in the mass distribution");
    b.aboard = true;
    float minHeave=1,maxHeave=-1,maxRoll=0,maxPitch=0;
    bool partial=false;
    for(int i=0;i<450;++i){
        Boat::Controls k;
        k.pull=i==0;
        k.throttle=i>50 && i<130;
        k.trim=i>100 && i<175;
        k.steer=i>320 && i<410 ? -1.f : 0.f;
        b.advance(.02f,k);
        if (i<100) {
            minHeave=std::min(minHeave,b.heave);
            maxHeave=std::max(maxHeave,b.heave);
            maxRoll=std::max(maxRoll,std::abs(b.roll));
            maxPitch=std::max(maxPitch,std::abs(b.pitch));
        }
        partial |= b.load.wet>0 && b.load.wet<1;
        if(i==90) require(b.rpm>1000 && b.load.wet==0,"Dry pull start");
    }
    std::cout<<"RPM "<<b.rpm<<" speed "<<b.speed<<" m/s, thrust "<<b.load.thrust<<" N, inlet "<<b.inletSpeed<<'\n';
    require(partial && b.load.wet==1 && b.load.torque>0 && b.speed>1 && b.rpm>1000,"Sustained propulsion");
    require(maxHeave-minHeave>.02f && maxRoll>.01f && maxPitch>.01f, "Wave-driven heave, roll and pitch");
    require(b.heading<1.4f && b.heading>.85f,"Turn under helm without pivoting in place");
    require(b.inletSpeed>0 && std::abs(b.inletSpeed-b.speed*std::cos(b.steer)*std::cos(b.tilt))>.001f,
            "The screw must see local flow and yaw, not just hull speed");
    const auto px=b.x-2.04f*std::cos(b.heading)-b.shaft*std::cos(b.tilt)*std::cos(b.heading-b.steer);
    const auto py=b.y-2.04f*std::sin(b.heading)-b.shaft*std::cos(b.tilt)*std::sin(b.heading-b.steer);
    const auto wake=b.water.sample(px,py);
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
    require(!b.aboard && !b.ignition && b.rpm==0,"Secure launch and stop engine");
    require(!b.groundSpeed() && !b.roll && !b.pitch && !b.heave && !b.yaw,"Dock clears residual motion");
    const auto originalYaw=b.hull.yawInertia;
    d.propeller.bladeCount=4;
    d.hubX_m=2;
    b.install(d);
    require(b.hull.yawInertia>originalYaw,"New stern equipment must change mass properties");
    require(b.propeller.bladeCount==4 && b.shaft==2 && !b.ignition,"Re-fit from workshop");
    return 0;
} catch(const std::exception& e){std::cerr<<e.what();return 1;}
