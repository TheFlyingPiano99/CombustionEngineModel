// The workshop drawing supplies the complete cold engine. Only the test
// propeller, vehicle harness and downstream exhaust differ in the truck.
#include "editor/engine_document.hpp"
#include "car/predictive_drive.hpp"

void Car::DeleteDrive::operator()(cycle::PredictiveDrive* drive) const { delete drive; }

void Car::prioritizeDriving() {
    if(engine) engine->prioritizeDriving();
}

void Car::clutchLocked(bool locked) {
    if(engine) engine->locked=locked;
}

void Car::configureChassis(garage::Livery finish) {
    livery=finish;
    const auto& car=spec();
    const float runScale=hasWinch() ? 1.f : car.kerb*.185f/520.f;
    drive.rearOnly=!hasWinch();
    drive.finalDrive=car.finalDrive;
    for(auto& axle:axles) {
        axle=Axle{};
        axle.track=car.track;
        axle.massScale=runScale;
        for(auto& v:axle.inertiaTensor.m) v*=runScale*std::pow(car.track/Axle::trackWidth_m,2.f);
        for(auto& wheel:axle.wheels) {
            wheel.tire.outer=car.radius;
            wheel.tire.width=car.tread;
            if(!hasWinch()) wheel.tire.rate=car.kerb*9.81f/(4*.018f);
            const float scale=runScale*std::pow(car.radius/Tire::outerRadius_m,2.f);
            for(auto& v:wheel.inertiaTensor.m) v*=scale;
            for(auto& v:wheel.tire.inertiaTensor.m) v*=scale;
        }
        if(!hasWinch()) for(auto& shock:axle.shocks) {
            shock.springConstant_N_per_m=car.kerb*18;
            shock.dampingCoefficient_Ns_per_m=car.kerb*1.6f;
        }
    }
    bulbs=stockLamps;
    if(!hasWinch()) for(size_t i=0;i<bulbs.size();++i) {
        const float side=i%2 ? -1.f : 1.f;
        const float front=car.centre+.5f*car.length;
        bulbs[i].lens=i<2 ? std::array{front-.19f,side*.33f*car.width,car.radius*2.35f} :
            std::array{exhaustX()+.075f,side*(.4f*car.width-.078f*float(i/2-1)),car.radius*1.55f};
        if(i<2) bulbs[i].watts=30;
    }
    if(!hasWinch()) body.seat={-.13f*car.wheelbase,(car.model==garage::Model::seven ? -.21f : .21f)*car.width,.78f};
    else body.seat=truck_structure::driverSeat;
}

void Car::install(const std::filesystem::path& file,garage::Livery finish,Timing timing) {
    install(engine_document::load<float>(file),finish,timing);
}

void Car::install(engine_document::Document doc,garage::Livery finish,Timing timing) {
    if(doc.layout.incomplete) throw std::invalid_argument("Incomplete road assembly");
    engine.reset();
    audioFeed.reset();
    configureChassis(finish);
    const auto& car=spec();
    const float base=car.wheelbase;
    if(!doc.electrical || !doc.starter || doc.inertiaStarter || !doc.coolant || !doc.oil)
        throw std::invalid_argument("T4 requires the liquid-cooled DC starter drawing");
    for(int i=0;i<2;++i) {
        auto& connection=doc.passages.at(doc.tailpipes[i]);
        const auto freeAir=connection.to;
        const auto collector=std::ranges::find_if(doc.layout.pipes,[&](const auto& route){
            return route.outlet && route.pipeId==connection.from && !route.path_m.empty();
        });
        if(collector==doc.layout.pipes.end()) throw std::invalid_argument("Truck exhaust collector missing");
        collectors[i]=collector->path_m.back();
        // One lumped silencer and tube volume per bank. Preserve the
        // original manifold, valve indices and ambient pressure boundary.
        auto muffler=doc.volumes.at(connection.from);
        const float bore=hasWinch() ? .00212f : .00086f;
        const float volume=.005f+bore*(motorX()+collectors[i][0]-exhaustX());
        muffler.charge.mass_kg*=volume/muffler.volume_m3;
        muffler.volume_m3=volume;
        connection.to=doc.volumes.size();
        connection.area_m2=bore;
        doc.volumes.push_back(muffler);
        doc.passages.push_back({connection.to,freeAir,bore,.72f});
    }
    auto& devices=doc.layout.electricDevices;
    const auto bus=std::ranges::find(devices,ElectricDeviceRole::bus,&ElectricDeviceLayout<float>::role);
    if(bus==devices.end()) throw std::invalid_argument("Truck junction box missing");
    const auto junction=std::size_t(bus-devices.begin());
    const auto origin=bus->centre_m;
    for(auto& bulb:bulbs) {
        bulb.device=devices.size();
        const auto& p=bulb.lens;
        const LayoutPoint<float> socket{p[0]-motorX(),p[1],p[2]-motorZ()};
        devices.push_back({ElectricDeviceRole::accessoryLoad,socket,{.026f,.042f,.042f}});
        const float area=bulb.kind==Lamp::head?2.5e-6f:1.5e-6f;
        for(auto pin:{DevicePin::a,DevicePin::b})
            doc.layout.wires.push_back({junction,bulb.device,
                {origin,{-.51f,.31f,.18f},{socket[0],.31f,-.14f},socket},area,pin,pin});
    }
    crane={};
    winch={};
    if(hasWinch()) {
        winch.device=devices.size();
        const LayoutPoint<float> motor{Winch::drum.x-engineX,.415f,Winch::drum.z-engineZ};
        devices.push_back({ElectricDeviceRole::accessoryLoad,motor,{.094f,.11f,.094f}});
        for(auto pin:{DevicePin::a,DevicePin::b})
            doc.layout.wires.push_back({junction,winch.device,
                {origin,{-.51f,.31f,-.19f},{motor[0],.31f,-.19f},motor},50e-6f,pin,pin});
    }
    // Assemble once for the physical layout and chassis mass. The drive owns all running state.
    auto assembly=doc.assemble(doc.design);
    motorLayout=assembly.getEngineLayout();
    diesel=doc.diesel.has_value();
    body.tankCapacity_kg=assembly.getFuelTankCapacity_kg();
    body.hasDrum=hasWinch();
    body.dry=hasWinch() ? truck_structure::structure(base,pipeEnd,false) : vehicle_mass::Parts{};
    body.tank=truck_structure::tank;
    vehicle_mass::attach(body.dry,vehicle_mass::engine(*assembly.getBlockMassProperties(),
                         *motorLayout,doc.design.pistonMass_kg),{motorX(),0,motorZ()});
    if(!hasWinch()) {
        body.tank={{-.48f*base,0,.37f},{.4f,.78f,.145f}};
        const float rest=car.kerb-body.dry.mass_kg-body.tankCapacity_kg-520*axles.front().massScale;
        vehicle_mass::box(body.dry,.50f*rest,{car.centre,0,.37f},{car.length,.78f*car.width,.24f});
        vehicle_mass::box(body.dry,.36f*rest,{-.18f*base,0,.73f},{.86f*base,.87f*car.width,car.height-.54f});
        vehicle_mass::box(body.dry,.14f*rest,{-.4f*base,0,.52f},{.44f*base,.8f*car.width,.4f});
    }
    // Reserve terminals on the live bus after weighing the permanent
    // assembly. The removable crane mass includes its harness and relays.
    if(hasWinch()) {
        for(size_t i=0;i<4;i++) {
            auto& device=crane.devices[i];
            device=devices.size();
            LayoutPoint<float> socket{-1.66f-engineX,.12f*float(i)-.18f,.92f-engineZ};
            devices.push_back({ElectricDeviceRole::accessoryLoad,socket,{.02f,.02f,.02f}});
            for(auto pin:{DevicePin::a,DevicePin::b})
                doc.layout.wires.push_back({junction,device,
                    {origin,{-.51f,.31f,-.19f},{socket[0],.31f,-.19f},socket},35e-6f,pin,pin});
        }
    }
    body.permanent=body.dry;
    engine.reset(new cycle::PredictiveDrive(std::move(doc),*assembly.getBlockMassProperties(),
                                               timing==Timing::interactive,assembly.getCycleGeometry()));
    fuel=float(engine->state().tank_kg());
    battery=engine->circuit().getStatus().batteryCharge;
    fit(finish.mount);
    settle(0);
    park();
}

void Car::fit(garage::Mount mount) {
    if(!hasWinch()) return;
    if(engine) for(auto device:crane.devices) engine->circuit().setAccessoryMotor(device,Crane::resistance,0,false);
    crane.reset();
    livery.mount=mount;
    body.equipment=hasBed()?truck_structure::structure(0,0,true,false):vehicle_mass::Parts{};
    if(hasCrane()) body.equipment=crane.mass();
    body.load(fuel,driving,winch.paid);
    body.weigh(axles,spec().wheelbase);
    coasting=true;
    quietSeconds=0;
}

Winch::End Car::anchor(Vec3 point) const {
    const auto turn=linearalgebra::rotateZ(heading);
    const auto pose=tilt();
    const auto arm=pose*(point-body.cg);
    const auto velocity=Vec3{speed,sway,body.vz}+cross(Vec3{body.rollRate,-body.pitchRate,yaw},arm)-pose*body.cgRate;
    return {Vec3{x,y,body.z}+turn*(pose*point),turn*velocity};
}

void Car::disconnectWinch() {
    winch.disconnect();
    if(engine && hasWinch()) engine->circuit().setAccessoryMotor(winch.device,Winch::armature,0,false);
}

void Car::settle(float height) {
    splashes={};
    travelRemainder={};
    contacts={};
    immersion_m={};
    body.z=height;
    body.pitch=body.roll=body.vz=body.pitchRate=body.rollRate=0;
    for(auto& axle:axles) for(auto& wheel:axle.wheels) {
        wheel.hubZ=rideRadius();
        wheel.hubRate=0;
        wheel.groundZ=height;
        wheel.aboveHub=false;
        wheel.tire.sink=0;
        wheel.tire.compression=hasWinch() ? Tire::staticCompression_m : .018f;
    }
    body.load(fuel,driving,winch.paid);
    body.weigh(axles,spec().wheelbase);
}

void Car::translateGround(float dz) {
    body.z+=dz;
    for(auto& axle:axles) for(auto& wheel:axle.wheels) {
        wheel.groundZ+=dz;
    }
}

void Car::switchLamps(bool brakePedal) {
    for(const auto& bulb:bulbs) {
        const bool closed=bulb.kind==Lamp::stop ? brakePedal :
                          bulb.kind==Lamp::reverse ? gearbox.currentGear<0 : lights;
        if(engine) engine->circuit().setFilament(bulb.device,bulb.watts,closed);
    }
}

void Car::board() {
    if(driving) return;
    driving=true;
    coasting=false;
    parkedClearance.reset();
    body.load(fuel,true,winch.paid);
    body.weigh(axles,spec().wheelbase);
}

void Car::park() {
    parkedClearance.reset();
    drowned=false;
    x=homeX;
    y=homeY;
    heading=3.14159265f;
    parkInPlace();
}

void Car::leave() {
    crane.operating=false;
    if(engine && hasCrane()) crane.contacts(engine->circuit(),{});
    // Release the pedals, not the gear lever, transfer case or handbrake.
    // A push can back-drive this engine even after the driver gets out.
    coasting=true;
    quietSeconds=0;
    driving=braking=false;
    body.load(fuel,false,winch.paid);
    body.weigh(axles,spec().wheelbase);
}

void Car::parkInPlace() {
    audioFeed.reset();
    leave();
    drive.locked=false;
    gearbox={};
    if(!hasWinch()) {
        gearbox.highest=4;
        gearbox.speeds[0]=spec().gears[0];
        std::copy_n(spec().gears.begin()+1,4,gearbox.speeds.begin()+2);
    }
    clutchLocked(false);
    disconnectWinch();
    incoming.reset();
    ignition=lights=false;
    throttle=rpm=exhaust=0;
    tailpipeFlow={};
    for(auto& bulb:bulbs) bulb.current_A=bulb.light=0;
    if(engine) engine->recover();
    switchLamps(false);
    coasting=false;
    travelRemainder={};
    contacts={};
    immersion_m={};
    splashes={};
    water.reset();
    displaced_m3=intakeDepth=wetTime=flooding=0;
    hydro={};
    parking=true;
    blocked=false;
    speed=sway=yaw=0;
    for(auto& axle:axles) {
        axle.steeringAngle_rad=0;
        for(auto& wheel:axle.wheels) wheel.steer=wheel.omega=0;
    }
}

Car::ContactFrame Car::prepareContacts(const Surface& surface,const WaterEnvironment* environment) {
    // Sample once per wheel on ordinary ground. Narrow raised features
    // can request extra probes inside the existing integration loop.
    auto& ground=contacts;
    const float c=std::cos(heading),s=std::sin(heading);
    blocked=false;
    const auto pose=tilt();
    const Vec3 up=pose*Vec3{0,0,1};
    probingShell=up.z<.87f || std::hypot(body.rollRate,body.pitchRate)>3;
    float lift=std::numeric_limits<float>::max();
    bool buriedLastFrame=true;
    std::array<Vec3,4> hubs;
    for(int a=0;a<2;++a) for(int i=0;i<2;++i) {
        auto& g=ground[2*a+i];
        const auto& w=axles[a].wheels[i];
        const auto p=hubs[2*a+i]=pose*localHub(a,i);
        g=surface(x+c*p.x-s*p.y,y+s*p.x+c*p.y);
        if(!std::isfinite(g.height)) g={w.groundZ+w.tire.sink,0,true};
        lift=std::min(lift,g.height-w.tire.sink-body.z-p.z);
        buriedLastFrame&=w.aboveHub;
    }
    if(probingShell) {
        shellOrigin={x,y};
        const float reach=.6f+.065f*(std::abs(body.vz)+std::hypot(speed,sway)+
                                    4*std::hypot(body.rollRate,body.pitchRate,yaw));
        for(size_t j=0;j<shellGround.size();++j) {
            auto point=shellProbe(j/2);
            if(j%2) point.y=-point.y;
            const auto p=pose*point;
            const float dx=c*p.x-s*p.y,dy=s*p.x+c*p.y;
            const auto height=[&](float a,float b){return surface(x+dx+a,y+dy+b).height;};
            const float h=height(0,0);
            auto& plane=shellGround[j];
            plane={{},0};
            // A corner sweeping uphill can strike a bank even while rising.
            // Only probe the local gradient within reach of this frame.
            const float gap=body.z+p.z-h;
            if(!std::isfinite(h) || gap<-.6f || gap>reach) continue;
            constexpr float r=.18f;
            const Vec3 slope{height(-r,0)-height(r,0),height(0,-r)-height(0,r),2*r};
            if(!std::isfinite(slope.x) || !std::isfinite(slope.y)) continue;
            const auto n=normalize(slope);
            plane={n,dot(n,Vec3{dx,dy,h})};
        }
    }
    // Only a persistent overlap of ALL four hubs warrants a datum
    // correction. Never teleport down into a hole or up to the mean
    // of a cliff edge. Preserve the existing suspension deflections.
    if(buriedLastFrame && lift>0) translateGround(lift+rideRadius());
    for(int k=0;k<4;++k) {
        auto& w=axles[k/2].wheels[k%2];
        auto& g=ground[k];
        // A step above the spindle is a wall, not a loaded spring.
        // Keep the previous support; ignore a one-frame map outlier.
        const bool high=g.height-w.tire.sink>body.z+hubs[k].z;
        g.blocked|=high && w.aboveHub;
        w.aboveHub=high;
        blocked|=g.blocked;
    }
    // A tall terrain step has no explicit wall geometry. Infer its dry-side
    // normal from the supporting wheels. Only an isolated blocked wheel
    // needs extra probes to distinguish a side scrape from a frontal step.
    Vector2 ledgeNormal{};
    if(blocked) {
        int count=0,last=0;
        for(int i=0;i<4;++i) if(ground[i].blocked) {
            ledgeNormal.x+=i<2 ? -1.f : 1.f;
            ledgeNormal.y+=(i%2) ? 1.f : -1.f;
            last=i;
            ++count;
        }
        if(count==1) {
            const auto& axle=axles[last/2];
            const auto& wheel=axle.wheels[last%2];
            const float dx=hubs[last].x,dy=hubs[last].y;
            const auto clear=[&](float a,float b) {
                const auto g=surface(x+c*a-s*b,y+s*a+c*b);
                return !g.blocked && g.height-wheel.tire.sink<=body.z+hubs[last].z;
            };
            const bool along=clear(dx+.6f*ledgeNormal.x,dy);
            const bool across=clear(dx,dy+.6f*ledgeNormal.y);
            if(along!=across) {
                if(along) ledgeNormal.y=0;
                else ledgeNormal.x=0;
            }
        }
        ledgeNormal=Vector2Normalize(ledgeNormal);
    }
    const bool shore=std::ranges::any_of(ground,[](Ground a){return a.nearWater || a.waterDepth>0;});
    if(shore && !water) {
        water=std::make_unique<workshop::CanalWater>();
        if(environment) {
            water->waves=environment->ambient.waves;
            water->time=environment->ambient.time;
            water->translate(environment->datumX,0);
        }
    }
    if(shore && environment) {
        water->breeze=environment->ambient.breeze;
        water->follow(x,y);
        water->setBanks(environment->coverage);
        if(environment->current) {
            // When entering a ford the centre may still be on dry land.
            const auto deepest=std::max_element(ground.begin(),ground.end(),
                [](const auto& a,const auto& b){return a.waterDepth<b.waterDepth;});
            const auto p=hubs[deepest-ground.begin()];
            const bool wet=deepest->waterDepth>0;
            water->updateCurrent(wet ? x+c*p.x-s*p.y : x,wet ? y+s*p.x+c*p.y : y,environment->current);
        }
    }
    if(!shore && water) {
        water.reset();
        immersion_m={};
        flooding=0;
        displaced_m3=intakeDepth=0;
        hydro={};
    }
    RoadContact roadPatch;
    roadPatch.sample(hubs,ground);
    return {roadPatch,ledgeNormal};
}

void Car::advance(float dt,Controls k,const Surface& surface,Atmosphere air,
                  const WaterEnvironment* environment,std::span<const Barrier> barriers,bool fineContact,Tow* tow,Flatbed* flatbed) {
    vegetationImpact={};
    if(!engine || (!driving && !coasting) || !(dt>0)) return;
    if(!crane.secured || crane.operating) {
        parking=true;
        k.park=k.range=k.toggleAssist=false;
        k.throttle=k.steer=0;
        k.winch=k.shift=0;
    }
    if(flatbed) k.winch=0;
    if(driving) {
        if(k.start && !drowned) ignition=true;
        if(k.stop) ignition=false;
        if(k.park) parking=!parking;
        if(k.lamp) lights=!lights;
        if(k.refuel && nearBay() && !ignition) {
            engine->fillTank();
        }
        if(k.toggleAssist) clutchAssist=!clutchAssist;
        const int shiftGear=(clutchAssist || k.clutch) ? k.shift : 0;
        const int gear=std::clamp(gearbox.currentGear+shiftGear,-1,gearbox.highest);
        const bool changeRange=hasWinch() && k.range && std::abs(speed)<.5f;
        const bool changeGear=gear!=gearbox.currentGear && (gear>=0 || speed<.5f) && (gear<=0 || speed>-.5f);
        if(changeGear || changeRange) {
            clutchLocked(false);
            gearbox.clutchEngagement=0;
            if(changeRange) drive.locked=!drive.locked;
            if(changeGear) gearbox.currentGear=gear;
        }
        braking=k.brake>0 || parking;
    } else {
        k={};
        braking=parking;
        k.brake=parking ? 1.f : 0.f;
    }
    if(ignition && !audioFeed) {
        audioFeed=std::make_shared<vehicle_audio::Feed>(2);
    } else if(!ignition && audioFeed) {
        audioFeed.reset();
    }
    // Belt fan and forward motion supply airflow without a propeller.
    const float airflow=std::hypot(std::max(0.f,speed),rpm*.0035f);
    {
        engine->ambient(air,airflow);
        auto& circuit=engine->circuit();
        circuit.setBatteryMaster(true);
        circuit.setLoadSwitch(ElectricDeviceRole::instruments,ignition);
        circuit.setLoadSwitch(ElectricDeviceRole::primingPump,k.start && ignition);
        circuit.setLoadSwitch(ElectricDeviceRole::coolantPump,ignition && coolant>95);
    }
    switchLamps(driving && k.brake>0);
    if(hasCrane()) {
        crane.unstable=std::abs(body.roll)>.23f || std::abs(body.pitch)>.28f;
        body.equipment=crane.mass();
        if(!crane.secured) {
            auto p=crane.hook.position;
            crane.ground=surface(p.x,p.y).height;
            const auto local=linearalgebra::rotateZ(-heading)*(p-anchor({}).position);
            auto allowed=crane.clearPath(k.crane,local,flatbed!=nullptr);
            crane.obstructed=allowed!=k.crane;
            k.crane=allowed;
            crane.rope.sampleGround(dt,anchor(crane.tip()).position,p+Vec3{0,0,rig::block},surface,false);
        }
    }
    if(flatbed) flatbed->probe(surface);
    body.load(float(engine->state().tank_kg()),driving,winch.paid);
    body.weigh(axles,spec().wheelbase);
    auto frame=prepareContacts(surface,environment);
    auto& ground=contacts;
    if(winch.connected()) {
        const auto end=tow ? tow->end.position : winch.target.point;
        winch.sampleGround(dt,anchor(Winch::fairlead).position,end,surface);
    }
    remainder+=std::min(dt,.065f);
    bool wallContact=false;
    float probeTravel=0;
    constexpr float step_s=.002f;
    while(remainder>=step_s) {
        const int steps=std::min(5,int(remainder/step_s));
        const float interval=steps*step_s;
        if(water) waterForces(interval,ground,surface,environment);

        if(intakeDepth>0) wetTime=std::min(.12f,wetTime+interval);
        else wetTime=std::max(0.f,wetTime-interval*(drowned?.06f:1.f));
        if(wetTime>=.12f && !drowned) {
            drowned=true;
            ignition=false;
            clutchLocked(false);
            gearbox.clutchEngagement=0;
            engine->circuit().setLoadSwitch(ElectricDeviceRole::primingPump,false);
            engine->circuit().setGeneratorField(false);
        }
        if(wetTime==0) drowned=false;
        for(int i=0;i<steps;++i) {
            if(fineContact && probeTravel>=.10f && !blocked) {
                const auto current=tilt();
                std::array<Vec3,4> hubs;
                for(int j=0;j<4;++j) {
                    const auto& wheel=axles[j/2].wheels[j%2];
                    hubs[j]=current*localHub(j/2,j%2);
                    const auto hub=hubPosition(j/2,j%2);
                    const auto g=surface(hub.x,hub.y);
                    // Leave large steps and wall classification to the
                    // normal four-hub check, never inject a map jump.
                    if(!wheel.aboveHub && !g.blocked && g.height-wheel.tire.sink<=hub.z &&
                       std::abs(g.height-ground[j].height)<.25f) ground[j]=g;
                }
                frame.road.sample(hubs,ground);
                probeTravel=0;
            }
            Winch::Pull pull{};
            const auto eye=winch.target.point;
            const int cmd=winch.command(k.winch);
            if(winch.connected()) {
                const auto from=anchor(Winch::fairlead);
                Winch::End end{eye,{}};
                if(tow) {
                    end=tow->end;
                    end.position+=end.velocity*tow->elapsed;
                }
                pull=winch.advance(step_s,from,end);
                if(!winch.connected()) disconnectWinch();
                else if(cmd || winch.direction) {
                    engine->circuit().setAccessoryMotor(winch.device,Winch::armature,winch.backEmf(cmd),cmd!=0);
                }
            }
            if(hasCrane()) {
                crane.contacts(engine->circuit(),k.crane);
                auto head=anchor(crane.tip());
                head.velocity+=linearalgebra::rotateZ(heading)*(tilt()*crane.tipRate);
                crane.swing(step_s,head);
            }
            hitchForce=flatbed?flatbed->advance(step_s,anchor(rig::pintle),heading,braking):Vec3{};
            step(step_s,k,frame,Winch::fairlead,pull.source);
            if(hasCrane()) crane.move(step_s,engine->circuit(),engine->circuit().busVoltage());
            if(winch.connected()) {
                const float current=engine->circuit().motorDraw(winch.device);
                winch.wind(step_s,cmd,cmd ? current : 0);
            }
            if(tow) {
                tow->impulse+=pull.other*step_s;
                tow->elapsed+=step_s;
            }
            if(fineContact) probeTravel+=step_s*(std::abs(speed)+std::abs(sway)+2*std::abs(yaw));
            if(!barriers.empty()) wallContact|=resolveBarriers(barriers);
        }
        if(water) water->advance(interval);
        remainder-=interval;
    }
    blocked|=wallContact;
    if(!driving) {
        // Only sleep a braked, settled chassis on dry support. A free
        // roller, falling vehicle or flooded truck still needs its solver.
        const bool quiet=crane.secured && !flatbed && !ignition && !lights && !winch.connected() && !incoming &&
            parking && !water && speed==0 && sway==0 && yaw==0 &&
            std::abs(body.vz)<.008f && std::hypot(body.rollRate,body.pitchRate)<.008f &&
            std::ranges::all_of(axles,[](const auto& a) {
                return std::ranges::all_of(a.wheels,[](const auto& w) {
                    return w.tire.normal>0 && std::abs(w.hubRate)<.01f && std::abs(w.omega)<.02f;
                });
            });
        quietSeconds=quiet ? quietSeconds+std::min(dt,.065f) : 0.f;
        if(quietSeconds>=1) coasting=false;
    }
    if(audioFeed) audioFeed->publish();
    const auto status=engine->circuit().getStatus();
    volts=status.busVoltage_V;
    battery=status.batteryCharge;
    amps=status.batteryCurrent_A;
    for(auto& bulb:bulbs) {
        const auto& device=status.devices.at(bulb.device);
        bulb.current_A=-device.current_A;
        bulb.light=device.filamentLight;
    }
    fuel=float(engine->state().tank_kg());
    body.load(fuel,driving,winch.paid);
    body.weigh(axles,spec().wheelbase);
    coolant=float(engine->state().temperatures().coolant_K())-273.15f;
    oil=float(.001*engine->state().oilPressure_Pa());
}

void Car::waterForces(float dt,const std::array<Ground,4>& ground,const Surface& surface,
                      const WaterEnvironment* environment) {
    hydro={};
    immersion_m={};
    displaced_m3=0;
    const float c=std::cos(heading),s=std::sin(heading);
    auto east=[&](float a,float b){return x+c*a-s*b;};
    auto north=[&](float a,float b){return y+s*a+c*b;};
    auto& pool=*water;
    pool.follow(x,y);
    const auto drift=pool.current();
    const Vec3 ambient{c*drift.x+s*drift.y,c*drift.y-s*drift.x,0};
    float depth=0;
    for(auto g:ground) depth=std::max(depth,g.waterDepth);
    pool.setDepth(std::max(.4f,depth));
    auto level=[&](float a,float b,Ground g) {
        return g.waterDepth>0 ? g.height+g.waterDepth+pool.resolved(east(a,b),north(a,b)).height :
                               -std::numeric_limits<float>::infinity();
    };
    auto sample=[&](float a,float b) {
        const float ex=east(a,b),ny=north(a,b);
        if(!environment) return level(a,b,surface(ex,ny));
        if(environment->coverage(ex,ny)<.5f) return -std::numeric_limits<float>::infinity();
        return environment->elevation(ex,ny)+pool.resolved(ex,ny).height;
    };
    const auto pose=tilt();
    const auto cg=pose*body.cg;
    const Vec3 omega{body.rollRate,-body.pitchRate,yaw};
    const auto intake=pose*Vec3{motorX()+mount.position_m[0],mount.position_m[1],motorZ()+(hasWinch() ? .39f : .26f)+mount.position_m[2]};
    const float inlet=sample(intake.x,intake.y);
    intakeDepth=std::isfinite(inlet) ? inlet-body.z-intake.z : 0;
    // Air escapes through the door seams, engine bay and open timber
    // tray. Flooded cavities still resist motion but provide no lift.
    flooding+=std::clamp(std::clamp((intakeDepth+.35f)/.8f,0.f,1.f)-flooding,-dt*.4f,dt*.8f);
    // Sample all elements before writing impulses: opposite wheels must
    // see the same undisturbed time slice. Positions below are body metres.
    struct Source {float a,b,fx,fy,flux;};
    std::array<Source,144> sources;
    size_t count=0;
    auto load=[&](float a,float b,float z,float fx,float fy,float fz,int wheel=-1) {
        hydro.forward+=fx;
        hydro.left+=fy;
        hydro.yaw+=(a-cg.x)*fy-(b-cg.y)*fx;
        hydro.pitch-=(z-body.z-cg.z)*fx;
        hydro.roll-=(z-body.z-cg.z)*fy;
        if(wheel>=0) hydro.hubLift[wheel]+=fz;
        else {
            hydro.up+=fz;
            hydro.pitch+=(a-cg.x)*fz;
            hydro.roll+=(b-cg.y)*fz;
        }
    };
    constexpr float rho=1000,g=9.81f;
    // Floodable cab and timber tray displace only their solid parts.
    // Each half section clips independently as the truck pitches or rolls.
    struct Section { float x,z,length,width,height,solid,drag,flooded; };
    static constexpr Section sections[]{
        {1.56f,.71f,1.14f,.83f,.72f,.55f,.86f,.29f}, // block and radiator
        {0,.63f,1.58f,.66f,.32f,.65f,.64f,.36f},     // transmission
        {truck_structure::tank.centre.x,truck_structure::tank.centre.z-.5f*truck_structure::tank.size.z,
         truck_structure::tank.size.x,truck_structure::tank.size.y,truck_structure::tank.size.z,1,.65f,1},
        {.32f,.91f,1.34f,1.78f,1.43f,.12f,.85f,.045f},
        {-1.75f,.91f,2.7f,2.12f,.21f,.54f,.66f,.23f},
        {1.68f,.36f,.18f,1.42f,.18f,.76f,.91f,.76f},
        {-1.68f,.36f,.18f,1.42f,.18f,.76f,.91f,.76f}
    };
    for(auto part:sections) for(float side:{-1.f,1.f}) {
        if(part.x==-1.75f && hasWinch() && !hasBed()) {
            if(!hasCrane()) continue;
            part={rig::spindle.x,.925f,1.22f,1.1f,.82f,.42f,.74f,.35f};
        }
        if(!hasWinch()) {
            part.x*=spec().wheelbase/wheelbase;
            part.length*=spec().length/5.94f;
            part.width*=spec().width/2.16f;
            part.z*=spec().height/2.44f;
            part.height*=spec().height/2.44f;
        }
        const float width=part.width*.5f;
        const auto centre=pose*Vec3{part.x,side*width*.5f,part.z+part.height*.5f};
        const float a=centre.x,b=centre.y;
        // Project the box onto world up. Preserve its total volume at
        // every attitude, even when its local vertical is horizontal.
        const float extent=std::abs(pose.m[2])*part.length+std::abs(pose.m[5])*width+
                           std::abs(pose.m[8])*part.height;
        const float fraction=std::clamp(.5f+(sample(a,b)-body.z-centre.z)/extent,0.f,1.f);
        const float h=part.height*fraction;
        if(h<=0) continue;
        const float solid=std::lerp(part.solid,part.flooded,flooding);
        const float plan=width*part.length*solid;
        displaced_m3+=plan*h;
        const auto w=pool.resolved(east(a,b),north(a,b));
        const auto velocity=Vec3{speed,sway,body.vz}+cross(omega,centre-cg);
        const float u=velocity.x,v=velocity.y,vz=velocity.z;
        const float du=u-w.u*c-w.v*s,dv=v+w.u*s-w.v*c;
        if(fraction<1) {
            // A plunging bumper or tray can slap the surface even when
            // all four wheels are already completely under water.
            const float impact=.48f*std::hypot(du,dv)+2.f*std::max(0.f,-vz);
            const float u=.40f*du,v=.42f*dv+side*.56f*impact;
            splashes.eject(dt,{east(a,b),north(a,b),body.z+centre.z+(fraction-.5f)*extent},
                           {c*u-s*v,s*u+c*v},impact,width*solid);
        }
        const float q=-.5f*rho*part.drag*h;
        const float fx=q*width*du*std::abs(du),fy=q*part.length*.5f*dv*std::abs(dv);
        const float lift=rho*(plan*g*h-.8f*width*part.length*part.solid*vz*std::abs(vz)*std::min(1.f,h/.1f));
        load(a,b,body.z+centre.z-.5f*extent*(1-fraction),fx,fy,lift);
        sources[count++]={a,b,fx,fy,h<part.height?-plan*vz:0};
        for(float end:{-1.f,1.f}) {
            sources[count++]={a+end*.5f*part.length,b,0,0,end*(u-ambient.x)*width*h*solid};
            sources[count++]={a,b+end*.5f*width,0,0,end*(v-ambient.y)*part.length*h*solid};
        }
    }
    // Rotating tread elements act as short paddles. The section pressure
    // opposes normal motion and the lugs drag tangentially; their moment
    // returns through each differential even when there is no bed contact.
    constexpr int strips=16;
    constexpr float angle=6.2831853f/strips;
    static_assert(5*2*std::size(sections)+4*strips<=144);
    for(int k=0;k<4;++k) {
        if(ground[k].waterDepth<=0) continue;
        const auto& wheel=axles[k/2].wheels[k%2];
        auto frame=axles[k/2].wheelFrame(k%2);
        frame={pose*frame.forward,pose*frame.axis,pose*frame.up};
        const auto hub=pose*localHub(k/2,k%2);
        const float a=hub.x,b=hub.y;
        const float r=wheel.tire.radius(),width=spec().tread;
        const float h=level(a,b,ground[k])-body.z-hub.z;
        const float verticalRadius=std::hypot(r*std::hypot(frame.forward.z,frame.up.z),.5f*width*frame.axis.z);
        const auto hubSpeed=hubVelocity(pose,hub-cg,k/2,k%2);
        immersion_m[k]=std::max(0.f,h+verticalRadius);
        const float f=std::clamp(h/verticalRadius,-1.f,1.f);
        if(std::abs(f)<1) {
            const auto flow=pool.resolved(east(a,b),north(a,b));
            const float du=hubSpeed.x-c*flow.u-s*flow.v,dv=hubSpeed.y+s*flow.u-c*flow.v;
            const float tread=wheel.omega*r;
            const float impact=.75f*std::hypot(du,dv)+.55f*std::abs(tread)+
                               2.f*std::max(0.f,-hubSpeed.z);
            const float side=k%2 ? -1.f : 1.f;
            const float u=.28f*du-.42f*tread*frame.forward.x;
            const float v=.28f*dv-.42f*tread*frame.forward.y+side*.49f*impact;
            splashes.eject(dt,{east(a,b),north(a,b),body.z+hub.z+h},{c*u-s*v,s*u+c*v},
                           impact,width*std::sqrt(1-f*f));
        }
        const float area=r*r*(std::acos(-f)+f*std::sqrt(1-f*f));
        const float volume=.76f*area*width;
        displaced_m3+=volume;
        hydro.hubLift[k]+=rho*g*volume;
        for(int i=0;i<strips;++i) {
            const float nx=std::sin((i+.5f)*angle),nz=-std::cos((i+.5f)*angle);
            const auto radial=frame.forward*nx+frame.up*nz;
            const float wet=std::clamp(.5f+(h-r*radial.z)/(angle*r),0.f,1.f);
            if(wet==0) continue;
            const auto tangent=frame.forward*nz-frame.up*nx;
            const float px=a+r*radial.x,py=b+r*radial.y;
            const auto w=pool.resolved(east(px,py),north(px,py));
            const Vec3 velocity=hubSpeed-Vec3{c*w.u+s*w.v,c*w.v-s*w.u,0};
            const float across=dot(velocity,frame.axis);
            const float vn=dot(velocity,radial);
            const float vt=dot(velocity,tangent)+wheel.omega*r;
            const float strip=r*angle*width*wet;
            const float normal=-.5f*rho*strip*vn*std::abs(vn)*(vn>0?1.f:.25f);
            const float shear=-.5f*rho*strip*.13f*vt*std::abs(vt);
            const float lateral=-.5f*rho*strip*across*std::abs(across);
            const auto force=radial*normal+tangent*shear+frame.axis*lateral;
            hydro.torque[k]+=r*shear;
            load(px,py,body.z+hub.z+r*radial.z,force.x,force.y,force.z,k);
            sources[count++]={px,py,force.x,force.y,.76f*strip*dot(radial,hubSpeed-ambient)};
        }
    }
    // Motions well below the surface no longer drive a shallow-water wake.
    const float coupling=std::exp(-std::max(0.f,intakeDepth-1.f));
    for(size_t i=0;i<count;++i) {
        auto [a,b,fx,fy,flux]=sources[i];
        const float ex=east(a,b),ny=north(a,b);
        pool.impulse(ex,ny,-dt*coupling*(c*fx-s*fy),-dt*coupling*(s*fx+c*fy));
        pool.displace(ex,ny,dt*coupling*flux);
    }
}

void Car::step(float dt,Controls keys,ContactFrame& contactFrame,Vec3 eye,Vec3 pull) {
    auto& roadPatch=contactFrame.road;
    const auto ledgeNormal=contactFrame.ledge;
    const auto& ground=contacts;
    time+=dt;
    const float g=9.81f, diff=drive.finalDrive;
    const float ratio=gearbox.ratio(drive.locked);
    const float shaftSpeed=float(engine->state().outputSpeed_rad_s());
    const float crankSpeed=float(engine->state().speed_rad_s());
    const auto locked=[&]{return engine->locked;};
    const float mismatch=crankSpeed-ratio*shaftSpeed;
    // The assisted clutch also lifts the accelerator during shifts. Let
    // the driver blip the throttle when holding the clutch manually.
    // Diesel high idle is governed by its injection pump, not the petrol throttle stop.
    float limitRPM=diesel ? std::numeric_limits<float>::max() : spec().limit;
    if(clutchAssist && ratio && !keys.clutch && !parking && !locked()) {
        const float syncRPM=ratio*shaftSpeed*(60.f/6.2831853f);
        limitRPM=std::min(limitRPM,std::max(1450.f,syncRPM+400.f));
    }
    const float pedal=keys.throttle*std::clamp((limitRPM-rpm)/300,0.f,1.f);
    const float demand=!ignition ? 0 : diesel ? pedal : std::max(pedal,std::clamp((720-rpm)*.00032f,0.f,.14f));
    throttle+=(demand-throttle)*dt*10;
    CombustionEngine<float>::HostInput command;
    command.throttle=throttle;
    command.starter=keys.start && ignition && rpm<450 && intakeDepth<=0;
    command.ignition=ignition && rpm<spec().limit+500;
    const float inertia=drive.reflected(axles);
    // Dry clutch: limit friction torque until the two sides synchronise.
    // Once locked, use the simulator's momentum-conserving transmission.
    const float autoClutch=parking ? 0.f : std::clamp((rpm-480)/460,0.f,1.f);
    float& engagement=gearbox.clutchEngagement;
    // K cuts spark and fuel, not the mechanical link. Anti-stall assist
    // must not open the clutch as the unpowered crank winds down. The
    // gear then reflects cylinder compression, pumping and oil friction.
    const bool antiStall=clutchAssist && ignition;
    const float target=ratio && !keys.clutch && !drowned ? (antiStall ? autoClutch : 1.f) : 0.f;
    engagement+=std::clamp(target-engagement,-dt*12,dt*2);
    if(locked() && ((antiStall && rpm<520) || target==0)) clutchLocked(false);
    // Two friction faces, 5 kN clamp force, 0.11 m mean radius, mu=0.36.
    const float capacity=engagement*spec().clutch;
    const float crankInertia=float(engine->state().crankInertia());
    // Lock when friction can actually close the gap in one timestep.
    // A fixed shaft-speed tolerance leaves a loaded clutch slipping.
    const float syncTorque=mismatch/(dt*(1/crankInertia+ratio*ratio/inertia));
    if(!locked() && target>0 && engagement>.9f && std::abs(syncTorque)<=capacity)
        clutchLocked(true);
    const float clutch=locked()?0:std::clamp(syncTorque,-capacity,capacity);
    // Ingested water arrests the crank, not the wheels of a coasting truck.
    const float lock=drowned ? std::clamp(crankSpeed*crankInertia/dt,-550.f,550.f) : 0;
    command.crank_Nm=-clutch-lock;

    auto& steering=axles[0].steeringAngle_rad;
    steering+=std::clamp(keys.steer*.55f-steering,-dt*1.35f,dt*1.35f);
    const float c=std::cos(heading),s=std::sin(heading);
    float fx=hydro.forward-spec().drag*speed*std::abs(speed),fy=hydro.left,fz=hydro.up-g*body.mass_kg;
    float pitch=hydro.pitch,roll=hydro.roll,turn=hydro.yaw,torque=0;
    const float mass=body.mass_kg;
    const auto pose=tilt();
    const auto up=pose*Vec3{0,0,1};
    const auto cg=pose*body.cg;
    const auto sprung=vehicle_mass::centre(body.sprung);
    const Vec3 omega{body.rollRate,-body.pitchRate,yaw};
    // The contact frame follows the road; the suspension guide follows the chassis.
    const auto n=roadPatch.normal;
    const float climb=speed*pose.m[2]+sway*pose.m[5];
    const float rise=dt*std::clamp(std::max(.20f*std::abs(speed),climb+1.f),2.f,8.f);
    std::array<float,4> reaction{},minRadius{};
    struct Patch { Vec3 hub, offset, force; float spring; };
    std::array<Patch,4> patches;
    const auto apply=[&](Vec3 arm,Vec3 force) {
        fx+=force.x; fy+=force.y; fz+=force.z;
        const auto m=cross(arm,force);
        roll+=m.x; pitch-=m.y; turn+=m.z;
    };
    const auto forwardAxis=pose*Vec3{1,0,0};
    for(int a=0;a<2;++a) {
        auto& axle=axles[a];
        const float dx=axleX(a);
        for(int i=0;i<2;++i) {
            const int j=2*a+i;
            auto& w=axle.wheels[i];
            auto& tire=w.tire;
            auto& shock=axle.shocks[i];
            const auto road=ground[j];
            const auto local=localHub(a,i);
            const auto hub=pose*local;
            const auto arm=hub-cg;
            const auto motion=hubVelocity(pose,arm,a,i);
            // Only sprung weight preloads the leaf packs. Equal left/right
            // free lengths let an off-centre driver bias the wheel loads.
            const float preload=(1+sprung.x/dx)*body.sprung.mass_kg*g/(4*shock.springConstant_N_per_m);
            const float spring=shock.load(preload+w.hubZ-rideRadius(),w.hubRate);
            w.steer=a?0:std::atan2(spec().wheelbase*std::tan(steering),spec().wheelbase-local.y*std::tan(steering));
            const auto frame=axle.wheelFrame(i);
            const auto axis=pose*frame.axis;
            // The rolling direction is tangent to the road and perpendicular
            // to the spindle. A sidewall can slide, but not drive like tread.
            const auto tangent=cross(axis,n);
            const float span=length(tangent);
            const auto forward=span>.001f ? tangent*(1/span) : normalize(Vec3{n.z,0,-n.x});
            const auto left=cross(n,forward);
            const float radius=std::hypot(tire.outer*span,.5f*spec().tread*dot(axis,n));
            const float verticalGap=radius/n.z;
            minRadius[j]=verticalGap*(1-Tire::maxCompression_m/Tire::outerRadius_m);
            const float z=body.z+hub.z;
            if(!w.aboveHub)
                w.groundZ=std::min(roadPatch.height(j,hub)-tire.sink,std::max(w.groundZ,z-verticalGap)+rise);
            const float normal=tire.support((z-w.groundZ)*n.z+tire.outer-radius,dot(motion,n));
            const float rollingRadius=radius*tire.radius()/tire.outer;
            const float grip=std::clamp((span-.1f)*2,0.f,1.f);
            const auto patch=n*(-rollingRadius);
            const auto velocity=motion+cross(omega+forwardAxis*body.gear[a].rollRate,patch);
            // Standing rain on the terrain has no canal grid. Only tires
            // bearing on the puddle can expel that thin film of water.
            if(normal>0 && road.waterDepth<=0 && road.puddleDepth>.001f) {
                const float tread=w.omega*rollingRadius;
                const float film=std::min(1.f,road.puddleDepth/.04f);
                const float impact=(.62f*std::hypot(velocity.x,velocity.y)+.4f*std::abs(tread))*std::sqrt(film);
                const float u=-.23f*tread*forward.x,v=(i ? -.5f : .5f)*impact-.23f*tread*forward.y;
                splashes.eject(dt,{x+c*hub.x-s*hub.y,y+s*hub.x+c*hub.y,road.height+road.puddleDepth},
                               {c*u-s*v,s*u+c*v},impact,spec().tread*film);
            }
            const auto force=tire.contact(soil,road,x+c*hub.x-s*hub.y,y+s*hub.x+c*hub.y,time,dt,
                dot(velocity,forward),dot(velocity,left),w.omega*grip,
                c*forward.x-s*forward.y,s*forward.x+c*forward.y);
            patches[j]={hub,patch,forward*force.x+left*force.y+n*normal,spring};
            reaction[j]=Axle::resistedTorque(w,grip*force.z+hydro.torque[j],dt);
            if(a || !drive.rearOnly) torque+=reaction[j];
        }
    }
    const float brake=std::max(parking && driving ? 1.f : 0.f,keys.brake)*(drive.rearOnly ? .5f*mass*spec().radius*9.81f : 6800)/diff;
    float shaftTorque=clutch*ratio+torque/diff;
    shaftTorque-=std::clamp(shaftTorque+shaftSpeed*inertia/dt,-brake,brake);
    auto external=[&](Vec3 point,Vec3 f) {apply(pose*point-cg,{c*f.x+s*f.y,c*f.y-s*f.x,f.z});};
    if(trailer) external(rig::pintle,hitchForce);
    if(!crane.secured) external(crane.tip(),crane.reaction);
    if(dot(pull,pull)>0) apply(pose*eye-cg,{c*pull.x+s*pull.y,c*pull.y-s*pull.x,pull.z});
    if(incoming) {
        const auto f=incoming->worldForce;
        apply(pose*incoming->eye-cg,{c*f.x+s*f.y,c*f.y-s*f.x,f.z});
    }
    {
        command.shaft_Nm=shaftTorque;
        using Clock=std::chrono::steady_clock;
        const auto start=measureEngine ? Clock::now() : Clock::time_point{};
        const auto duration=std::chrono::round<cycle::Time>(std::chrono::duration<float>(dt));
        const auto reaction=engine->advance(duration,command,ratio,inertia,clutch,audioFeed.get());
        if(measureEngine) {
            engineBusy_s+=std::chrono::duration<double>(Clock::now()-start).count();
            engineSteps+=reaction.steps;
        }
        rpm=float(engine->state().speed_rad_s()*30/std::numbers::pi);
        mount=engine->pose();
        const auto mean=[dt](const auto& impulse) {
            return Vec3{float(impulse[0]/dt),float(impulse[1]/dt),float(impulse[2]/dt)};
        };
        apply(pose*Vec3{motorX(),0,motorZ()}-cg,pose*mean(reaction.force_Ns));
        const auto twist=pose*mean(reaction.moment_Nms);
        roll+=twist.x;
        pitch-=twist.y;
        turn+=twist.z;
        for(size_t i=0;i<tailpipeFlow.size();++i) {
            const float flow=engine->flow[i];
            tailpipeFlow[i]+=dt*12*(std::max(0.f,flow)-tailpipeFlow[i]);
        }
        exhaust=tailpipeFlow[0]+tailpipeFlow[1];
    }
    // The transfer case fixes the mean speed. Open differentials allow
    // opposite deviations on each axle, not a second copy of shaft inertia.
    const float outputSpeed=float(engine->state().outputSpeed_rad_s());
    for(int a=0;a<2;++a) {
        auto& pair=axles[a].wheels;
        float delta=.5f*(pair[0].omega-pair[1].omega);
        delta+=dt*(reaction[a*2]-reaction[a*2+1])/(pair[0].inertia()+pair[1].inertia());
        delta*=std::max(0.f,1-dt*(drive.locked?500.f:2.f+brake*.15f));
        for(int i=0;i<2;++i) {
            auto& w=pair[i];
            if(!a && drive.rearOnly) {
                w.omega+=dt*reaction[i]/w.inertia();
                const float stop=.5f*brake*diff*dt/w.inertia();
                w.omega-=std::clamp(w.omega,-stop,stop);
            } else w.omega=outputSpeed/diff+(i?-delta:delta);
            w.spin=std::remainder(w.spin+w.omega*dt,6.2831853f);
        }
    }
    // Each patch already contains the full normal and tangent reactions.
    // Adding a second "grade force" here would count the bank twice.
    std::array<float,2> axleForce{},axleMoment{};
    for(int j=0;j<4;++j) {
        const int a=j/2;
        const auto& p=patches[j];
        const Vec3 contact=p.force;
        const Vec3 lift{0,0,hydro.hubLift[j]};
        apply(p.hub-cg+p.offset,contact);
        apply(p.hub-cg,lift);
        // The couple below the spindle rolls the axle, not the cab
        // directly. Springs are internal and never enter the net force.
        const auto beamArm=p.hub-pose*body.gear[a].cg;
        const auto net=contact+lift-up*p.spring;
        axleForce[a]+=dot(net,up);
        axleMoment[a]+=dot(cross(beamArm,net)+cross(p.offset,contact),forwardAxis);
    }
    const Vec3 acceleration{fx/mass,fy/mass,fz/mass};

    // Eliminate the two independent heave and roll coordinates of each
    // live axle from the whole-vehicle moment balance. Along a suspension
    // guide each assembly carries its own net force; normal to the guide
    // they accelerate together. Keep the parallel-axis terms for that
    // shared motion, and the complete yaw inertia. Gravity cancels in
    // relative acceleration, even with no wheels on the ground.
    const auto localMoment=pose.transpose()*Vec3{roll,-pitch,turn};
    const float sprungForce=dot(Vec3{fx,fy,fz+mass*g},up)-axleForce[0]-axleForce[1];
    const auto offset=sprung-body.cg;
    auto chassisMoment=localMoment-cross(offset,Vec3{0,0,sprungForce});
    float coupled=body.sprung.mass_kg*offset.z*offset.z;
    for(int a=0;a<2;++a) {
        const auto& beam=body.gear[a];
        const auto r=beam.cg-body.cg;
        coupled+=beam.mass*r.z*r.z;
        chassisMoment-=cross(r,Vec3{0,0,axleForce[a]})+Vec3{axleMoment[a],0,0};
    }
    const auto own=vehicle_mass::inertia(body.sprung);
    const Vec3 localAlpha{chassisMoment.x/(own.x+coupled),chassisMoment.y/(own.y+coupled),
                          chassisMoment.z/body.inertia.z};
    const auto alpha=pose*localAlpha;
    for(int a=0;a<2;++a) {
        const auto& beam=body.gear[a];
        const auto arm=pose*(beam.cg-sprung);
        // This reduced moment balance solves I*alpha, not the full
        // gyroscopic equations. Eliminate only the matching tangential
        // acceleration. Treating centripetal acceleration as relative
        // spring travel creates an unopposed torque even in free flight.
        const auto guide=cross(alpha,arm);
        const float heave=axleForce[a]/beam.mass-sprungForce/body.sprung.mass_kg-dot(guide,up);
        axles[a].integrate(dt,heave,axleMoment[a]/beam.inertia.x-localAlpha.x);
    }
    body.vz+=dt*acceleration.z;
    body.rollRate+=dt*alpha.x;
    body.pitchRate-=dt*alpha.y;
    yaw+=dt*alpha.z;
    speed+=dt*acceleration.x;
    sway+=dt*acceleration.y;
    if(braking && winch.tension<100 && std::hypot(speed,sway)<.06f && std::abs(yaw)<.04f) speed=sway=yaw=0;
    if(blocked) {
        planar_contact::tip(ledgeNormal,speed,sway,(body.cg.z-rideRadius())*up.z,
                            mass,body.inertia.x,body.inertia.y,
                            body.rollRate,body.pitchRate);
        planar_contact::slide(ledgeNormal,speed,sway);
        const float separating=std::max(0.f,speed*ledgeNormal.x+sway*ledgeNormal.y);
        for(int i=0;i<4;++i) if(ground[i].blocked) {
            const float lever=axleX(i/2)*ledgeNormal.y-axles[i/2].lateral(i%2)*ledgeNormal.x;
            planar_contact::limitTurn(lever,separating,yaw);
        }
    }
    const float angle=vehicle_rotation::advance(dt,heading,body.roll,body.pitch,body.rollRate,body.pitchRate,yaw);
    const float cs=std::cos(angle),sn=std::sin(angle);
    const auto nextPose=tilt();
    const float top=rideRadius()+.14f,bottom=rideRadius()-.22f;
    for(auto& axle:axles) for(auto& w:axle.wheels) {
        w.hubZ=std::clamp(w.hubZ,bottom,top);
        if(w.hubZ==top) w.hubRate=std::min(0.f,w.hubRate);
        if(w.hubZ==bottom) w.hubRate=std::max(0.f,w.hubRate);
    }
    body.weigh(axles,spec().wheelbase);
    const auto nextCG=nextPose*body.cg;
    // Keep the whole CG on its trajectory as the axles move relative
    // to the chassis. Suspension travel alone cannot launch the truck.
    const float du=dt*speed+cg.x-cs*nextCG.x+sn*nextCG.y;
    const float dv=dt*sway+cg.y-sn*nextCG.x-cs*nextCG.y;
    roadPatch.move(du,dv,cs,sn);
    body.z+=dt*body.vz+(cg.z-nextCG.z);
    const float forward=cs*speed+sn*sway;
    sway=cs*sway-sn*speed;
    speed=forward;

    // Project penetrations out without turning them into launch velocity.
    // Let the suspension use its jounce travel before a hard chassis stop.
    float correction=0;
    bool projected=false;
    // On a catastrophic impact the excess energy goes into crushing
    // the casing/coachwork, not a spring or a catapulting corner impulse.
    // Only at actual hard contact, never during the fall.
    const auto absorbCrush=[&] {
        constexpr float crushSpeed=4.f;
        if(body.vz>=-crushSpeed) return;
        body.vz=-crushSpeed;
        for(auto& axle:axles) for(auto& w:axle.wheels)
            w.hubRate=std::clamp(w.hubRate,-crushSpeed,crushSpeed);
    };
    const auto pointVelocity=[&](Vec3 r) {
        return Vec3{speed,sway,body.vz}+cross(Vec3{body.rollRate,-body.pitchRate,yaw},r);
    };
    const auto support=[&](Vec3 r,Vec3 axis,float limit=std::numeric_limits<float>::infinity()) {
        const float closing=-dot(pointVelocity(r),axis);
        if(closing<=0) return 0.f;
        const Vec3 lever=cross(r,axis);
        const auto local=nextPose.transpose()*lever;
        const auto spin=nextPose*Vec3{local.x/body.inertia.x,local.y/body.inertia.y,local.z/body.inertia.z};
        const float push=std::min(limit,closing/(1/body.mass_kg+dot(lever,spin)));
        speed+=axis.x*(push/body.mass_kg);
        sway+=axis.y*(push/body.mass_kg);
        body.vz+=axis.z*(push/body.mass_kg);
        body.rollRate+=push*spin.x;
        body.pitchRate-=push*spin.y;
        yaw+=push*spin.z;
        return push;
    };
    const float guideZ=nextPose.m[8];
    for(int j=0;j<4;++j) {
        auto& w=axles[j/2].wheels[j%2];
        const auto hub=nextPose*localHub(j/2,j%2);
        float depth=w.groundZ+minRadius[j]-body.z-hub.z;
        if(depth<=0) continue;
        projected=true;
        absorbCrush();
        const auto r=hub-nextCG;
        const float vz=body.vz+body.pitchRate*r.x+body.rollRate*r.y;
        if(guideZ>.25f) {
            const float jounce=std::min(top-w.hubZ,depth/guideZ);
            w.hubZ+=jounce;
            depth-=jounce*guideZ;
            if(w.hubZ<top) {
                w.hubRate=std::max(w.hubRate,-vz/guideZ);
                continue;
            }
            w.hubRate=0;
        }
        correction=std::max(correction,depth);
        if(guideZ<.87f) support(r,{0,0,1});
        else if(vz<0) {
            body.vz=std::max(0.f,body.vz);
            if(body.pitchRate*r.x<0) body.pitchRate=0;
            if(body.rollRate*r.y<0) body.rollRate=0;
        }
    }
    body.z+=correction;
    float dx=c*du-s*dv,dy=s*du+c*dv;
    if(probingShell) {
        // Project and stop motion along the SAME terrain normal. A vertical
        // correction on a steep slope used to lift the CG each time a
        // rotating corner crossed the bank without slowing that rotation.
        const float ca=c*cs-s*sn,sa=s*cs+c*sn;
        const Vec3 origin{x-shellOrigin.x+dx,y-shellOrigin.y+dy,body.z};
        Vec3 shift{};
        for(size_t j=0;j<shellGround.size();++j) {
            const auto [normal,level]=shellGround[j];
            if(normal.z==0) continue;
            const Vec3 axis{ca*normal.x+sa*normal.y,ca*normal.y-sa*normal.x,normal.z};
            auto point=shellProbe(j/2);
            if(j%2) point.y=-point.y;
            const auto p=nextPose*point;
            const float depth=level-dot(normal,origin)-dot(axis,p+shift);
            if(depth<0) continue;
            shift+=axis*depth;
            const auto r=p-nextCG;
            if(dot(pointVelocity(r),axis)<-4.f) absorbCrush();
            const float impulse=support(r,axis);
            if(impulse>0) {
                const auto v=pointVelocity(r);
                const auto tangent=v-axis*dot(v,axis);
                const float slip=length(tangent);
                if(slip>1e-5f) support(r,tangent*(-1/slip),.48f*impulse);
            }
        }
        dx+=ca*shift.x-sa*shift.y;
        dy+=sa*shift.x+ca*shift.y;
        body.z+=shift.z;
        roadPatch.move(shift.x,shift.y,1,0);
    }
    if(projected) body.weigh(axles,spec().wheelbase);
    // Keep slow tangential travel even far from the local origin, where
    // one 2 ms step can be smaller than a float coordinate increment.
    dx+=travelRemainder.x;
    dy+=travelRemainder.y;
    const float nextX=x+dx,nextY=y+dy;
    travelRemainder={dx-(nextX-x),dy-(nextY-y)};
    x=nextX;
    y=nextY;
}

Car::Chassis Car::chassisBounds(const linearalgebra::Mat3& pose) const {
    // Bumper to tailboard, including the tray overhang beyond the tires.
    // Project the whole box continuously: never switch collision shapes
    // mid-roll. The authoring origin swings away from a guard as the
    // side of the cab rolls into it.
    // The full-length box starts at the underframe, not tire contact.
    // Rotating a box down to the road would bury its downhill corner
    // and make the uphill bumper strike piers underneath the deck.
    const float base=hasWinch() ? Chassis::base : .21f,roof=spec().height;
    const float overhang=hasCrane() && crane.secured ? .98f:0;
    const auto centreOffset=pose*Vec3{spec().centre-.5f*overhang,0,.5f*(base+roof)};
    const auto extent=[&](int row) {
        return .5f*(spec().length+overhang)*std::abs(pose.m[row])+.5f*spec().width*std::abs(pose.m[row+3])+.5f*(roof-base)*std::abs(pose.m[row+6]);
    };
    return {{centreOffset.x,extent(0),extent(1)},centreOffset.y,
            body.z+centreOffset.z-extent(2),body.z+centreOffset.z+extent(2)};
}

bool Car::resolveTruck(Car& other) {
    using namespace planar_contact;
    if(this==&other || body.mass_kg<=0 || other.body.mass_kg<=0) return false;
    // Work relative to the first axle datum, even far from the map origin.
    const auto box=[&](const Car& car) {
        const auto [shape,side,bottom,top]=car.chassisBounds(car.tilt());
        const float c=std::cos(car.heading),s=std::sin(car.heading);
        return Barrier{(car.x-x)+shape.offset*c-side*s,(car.y-y)+shape.offset*s+side*c,
                       .5f*(bottom+top),c,s,shape.halfLength,shape.halfWidth,.5f*(top-bottom),0};
    };
    const auto a=box(*this),b=box(other);
    const auto hit=deepest(std::span(&b,1),{0,a.halfLength,a.halfWidth},{a.x,a.y},{a.dx,a.dy},
                           a.z-a.halfHeight,a.z+a.halfHeight);
    if(hit.depth<=0) return false;
    const auto point=patchCentre(a,b,hit);
    const float invA=1/body.mass_kg,invB=1/other.body.mass_kg;
    // Resolve point velocities, including spin about each actual CG.
    // The drivetrain is not bolted to the bumper: tire forces spin up
    // the axles and feed any brake or compression torque back next step.
    const auto arm=[&](Car& car,const Barrier& box) {
        const auto cg=car.tilt()*car.body.cg;
        const auto p=localNormal({point.x-(car.x-x),point.y-(car.y-y)},{box.dx,box.dy});
        return Vector2{p.x-cg.x,p.y-cg.y};
    };
    const auto ra=arm(*this,a),rb=arm(other,b);
    const auto impulse=[&](Vector2 axis,float low,float high) {
        const auto u=localNormal(axis,{a.dx,a.dy}),v=localNormal(axis,{b.dx,b.dy});
        const float ha=ra.x*u.y-ra.y*u.x,hb=rb.x*v.y-rb.y*v.x;
        const float relative=speed*u.x+sway*u.y+ha*yaw
                            -(other.speed*v.x+other.sway*v.y+hb*other.yaw);
        const float inverseMass=invA+invB+ha*ha/body.inertia.z+hb*hb/other.body.inertia.z;
        const float j=std::clamp(-relative/inverseMass,low,high);
        speed+=u.x*j*invA;
        sway+=u.y*j*invA;
        yaw+=ha*j/body.inertia.z;
        other.speed-=v.x*j*invB;
        other.sway-=v.y*j*invB;
        other.yaw-=hb*j/other.body.inertia.z;
        return j;
    };
    const auto n=hit.normal;
    const float normal=impulse(n,0,std::numeric_limits<float>::max());
    if(normal>0) impulse({-n.y,n.x},-.18f*normal,.18f*normal);

    // Split overlap by inverse mass without adding any rebound velocity.
    const float overlap=std::clamp(hit.depth-.001f,0.f,.25f);
    if(normal==0 && overlap==0) return false;
    const auto move=[&](Car& car,float weight) {
        car.x+=n.x*weight*overlap;
        car.y+=n.y*weight*overlap;
        if(!car.driving && !car.coasting) {
            car.coasting=true;
            car.quietSeconds=0;
        }
    };
    move(*this,invA/(invA+invB));
    move(other,-invB/(invA+invB));
    return true;
}

bool Car::resolveBarriers(std::span<const Barrier> barriers) {
    const auto pose=tilt();
    const auto [chassis,side,bottom,top]=chassisBounds(pose);
    const Vector2 forward{std::cos(heading),std::sin(heading)};
    // Test the chassis-up separating axis as well as world Z. On a bank
    // the high tail of the truck cannot make its low nose hit a door
    // overhead (or the low nose make the tail hit a support below it).
    const auto up=pose*Vec3{0,0,1};
    const float nx=forward.x*up.x-forward.y*up.y,ny=forward.y*up.x+forward.x*up.y;
    const auto overlaps=[&](const Barrier& wall) {
        const float h=nx*(wall.x-x)+ny*(wall.y-y)+up.z*(wall.z-body.z);
        const float extent=wall.halfLength*std::abs(nx*wall.dx+ny*wall.dy+up.z*wall.grade)
                          +wall.halfWidth*std::abs(ny*wall.dx-nx*wall.dy)+wall.halfHeight*std::abs(up.z);
        return h+extent>=(hasWinch() ? Chassis::base : .21f) && h-extent<=spec().height;
    };
    // A second wall may become active after separating from the first.
    for(int pass=0;pass<3;++pass) {
        const Vector2 centre{x-side*forward.y,y+side*forward.x};
        const auto hit=planar_contact::deepest(barriers,chassis,centre,forward,bottom,top,overlaps);
        if(hit.depth<=0) return pass!=0;
        x+=hit.normal.x*(hit.depth+.002f);
        y+=hit.normal.y*(hit.depth+.002f);
        const auto n=planar_contact::localNormal(hit.normal,forward);
        const float inward=-(n.x*speed+n.y*sway+planar_contact::lever(chassis,n)*yaw);
        vegetationImpact.record(hit,inward,body.mass_kg);
        planar_contact::tip(n,speed,sway,(body.cg.z-.68f)*pose.m[8],body.mass_kg,
                            body.inertia.x,body.inertia.y,body.rollRate,body.pitchRate);
        planar_contact::slide(n,speed,sway);
        planar_contact::limitTurn(planar_contact::lever(chassis,n),std::max(0.f,n.x*speed+n.y*sway),yaw);
    }
    return true;
}
