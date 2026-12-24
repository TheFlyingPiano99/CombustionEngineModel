// The workshop drawing supplies the complete cold engine. Only the test
// propeller, vehicle harness and downstream exhaust differ in the truck.
#include "editor/engine_document.hpp"

void Car::install(const std::filesystem::path& file) {
    auto doc=engine_document::load<float>(file);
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
        const float bore=.00212f;
        const float volume=.005f+bore*(engineX+collectors[i][0]-pipeEnd);
        muffler.charge.mass_kg*=volume/muffler.volume_m3;
        muffler.volume_m3=volume;
        connection.to=doc.volumes.size();
        connection.area_m2=bore;
        doc.volumes.push_back(muffler);
        outlets[i]=doc.passages.size();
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
        const LayoutPoint<float> socket{p[0]-engineX,p[1],p[2]-engineZ};
        devices.push_back({ElectricDeviceRole::accessoryLoad,socket,{.026f,.042f,.042f}});
        const float area=bulb.kind==Lamp::head?2.5e-6f:1.5e-6f;
        for(auto pin:{DevicePin::a,DevicePin::b})
            doc.layout.wires.push_back({junction,bulb.device,
                {origin,{-.51f,.31f,.18f},{socket[0],.31f,-.14f},socket},area,pin,pin});
    }
    engine.reset(new CombustionEngine<float>(doc.assemble(doc.design)));
    engine->setClutchEngaged(false);
    engine->getDriveshaft()->setPropeller(std::nullopt);
    engine->setGroundPower(false);
    fuel=engine->getFuelTank_kg();
    body.weigh(*engine->getBlockMassProperties(),engineX,engineZ,fuel);
    battery=engine->getElectricalStatus()->batteryCharge;
    settle(0);
    park();
}

void Car::settle(float height) {
    travelRemainder={};
    contacts={};
    immersion_m={};
    body.z=height;
    body.pitch=body.roll=body.vz=body.pitchRate=body.rollRate=0;
    for(auto& axle:axles) for(auto& wheel:axle.wheels) {
        wheel.z=height+Tire::loadedRadius_m;
        wheel.vz=0;
        wheel.groundZ=height;
        wheel.aboveHub=false;
        wheel.tire.sink=0;
        wheel.tire.compression=Tire::staticCompression_m;
    }
}

void Car::translateGround(float dz) {
    body.z+=dz;
    for(auto& axle:axles) for(auto& wheel:axle.wheels) {
        wheel.z+=dz;
        wheel.groundZ+=dz;
    }
}

void Car::switchLamps(bool brakePedal) {
    for(const auto& bulb:bulbs) {
        const bool closed=bulb.kind==Lamp::stop ? brakePedal :
                          bulb.kind==Lamp::reverse ? gearbox.currentGear<0 : lights;
        engine->setFilament(bulb.device,bulb.watts,closed);
    }
}

void Car::park() {
    drowned=false;
    x=homeX;
    y=homeY;
    heading=3.14159265f;
    parkInPlace();
}

void Car::parkInPlace() {
    travelRemainder={};
    contacts={};
    immersion_m={};
    driving=ignition=lights=braking=false;
    water.reset();
    displaced_m3=intakeDepth=wetTime=flooding=0;
    hydro={};
    parking=true;
    blocked=false;
    drive.locked=false;
    throttle=speed=sway=yaw=rpm=exhaust=0;
    tailpipeFlow={};
    for(auto& bulb:bulbs) bulb.current_A=bulb.light=0;
    gearbox={};
    for(auto& axle:axles) {
        axle.steeringAngle_rad=0;
        for(auto& wheel:axle.wheels) wheel.steer=wheel.omega=0;
    }
    engine->setClutchEngaged(false);
    engine->setStarterEngaged(false);
    engine->setBatteryMaster(false);
    engine->setGeneratorField(false);
    switchLamps(false);
    engine->getDriveshaft()->setSpeed_rad_s(0);
    engine->getCrankshaft()->setSpeed_rad_s(0);
    for(std::size_t m=0;m<engine->getMagnetoCount();++m) engine->setMagnetoEnabled(m,false);
}

void Car::advance(float dt,Controls k,const Surface& surface,Atmosphere air,
                  const WaterEnvironment* environment,std::span<const Barrier> barriers,bool fineContact) {
    vegetationImpact={};
    if(!engine || !driving || !(dt>0)) return;
    auto& e=*engine;
    if(k.start && !drowned) ignition=true;
    if(k.stop) ignition=false;
    if(k.park) parking=!parking;
    if(k.lamp) lights=!lights;
    if(k.refuel && nearBay() && !ignition) e.refuel(e.getFuelTankCapacity_kg()-e.getFuelTank_kg());
    if(k.toggleAssist) clutchAssist=!clutchAssist;
    const int shiftGear=(clutchAssist || k.clutch) ? k.shift : 0;
    const int gear=std::clamp(gearbox.currentGear+shiftGear,-1,ManualGear::topGear);
    const bool changeRange=k.range && std::abs(speed)<.5f;
    const bool changeGear=gear!=gearbox.currentGear && (gear>=0 || speed<.5f) && (gear<=0 || speed>-.5f);
    if(changeGear || changeRange) {
        e.setClutchEngaged(false);
        gearbox.clutchEngagement=0;
        if(changeRange) drive.locked=!drive.locked;
        if(changeGear) gearbox.currentGear=gear;
        if(gearbox.currentGear) e.setTransmissionGearRatio(gearbox.ratio(drive.locked));
    }
    braking=k.brake>0 || parking;
    e.setAtmosphere(air);
    e.setBatteryMaster(true);
    e.setGeneratorField(ignition);
    e.setElectricLoadSwitch(ElectricDeviceRole::instruments,ignition);
    e.setElectricLoadSwitch(ElectricDeviceRole::fuelPump,ignition);
    e.setElectricLoadSwitch(ElectricDeviceRole::primingPump,k.start && ignition);
    e.setElectricLoadSwitch(ElectricDeviceRole::coolantPump,ignition && coolant>95);
    e.setFuelPumpEnabled(ignition);
    switchLamps(k.brake>0);
    e.setRadiatorOpening(std::clamp((coolant-65)/20,.12f,1.f));
    // Belt fan and forward motion supply airflow without a propeller.
    e.setRadiatorRamAirSpeed_m_s(std::hypot(std::max(0.f,speed),rpm*.0035f));
    body.weigh(*e.getBlockMassProperties(),engineX,engineZ,e.getFuelTank_kg());
    // Sample once per wheel on ordinary ground. Narrow raised features
    // can request extra probes inside the existing integration loop.
    auto& ground=contacts;
    const float c=std::cos(heading),s=std::sin(heading);
    blocked=false;
    float lift=std::numeric_limits<float>::max();
    bool buriedLastFrame=true;
    for(int a=0;a<2;++a) for(int i=0;i<2;++i) {
        auto& g=ground[2*a+i];
        const auto& w=axles[a].wheels[i];
        float dx=longitudinal(a),dy=axles[a].lateral(i);
        g=surface(x+c*dx-s*dy,y+s*dx+c*dy);
        if(!std::isfinite(g.height)) g={w.groundZ+w.tire.sink,0,true};
        lift=std::min(lift,g.height-w.tire.sink-w.z);
        buriedLastFrame&=w.aboveHub;
    }
    // Only a persistent overlap of ALL four hubs warrants a datum
    // correction. Never teleport down into a hole or up to the mean
    // of a cliff edge. Preserve the existing suspension deflections.
    if(buriedLastFrame && lift>0) translateGround(lift+Tire::loadedRadius_m);
    for(int k=0;k<4;++k) {
        auto& w=axles[k/2].wheels[k%2];
        auto& g=ground[k];
        // A step above the spindle is a wall, not a loaded spring.
        // Keep the previous support; ignore a one-frame map outlier.
        const bool high=g.height-w.tire.sink>w.z;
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
            const float dx=longitudinal(last/2),dy=axle.lateral(last%2);
            const auto clear=[&](float a,float b) {
                const auto g=surface(x+c*a-s*b,y+s*a+c*b);
                return !g.blocked && g.height-wheel.tire.sink<=wheel.z;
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
    }
    if(!shore && water) {
        water.reset();
        immersion_m={};
        flooding=0;
        displaced_m3=intakeDepth=0;
        hydro={};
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
            e.setStarterEngaged(false);
            e.setClutchEngaged(false);
            gearbox.clutchEngagement=0;
            e.setFuelPumpEnabled(false);
            e.setElectricLoadSwitch(ElectricDeviceRole::fuelPump,false);
            e.setElectricLoadSwitch(ElectricDeviceRole::primingPump,false);
            e.setGeneratorField(false);
        }
        if(wetTime==0) drowned=false;
        for(int i=0;i<steps;++i) {
            if(fineContact && probeTravel>=.10f && !blocked) {
                const float cs=std::cos(heading),sn=std::sin(heading);
                for(int j=0;j<4;++j) {
                    const auto& axle=axles[j/2];
                    const auto& wheel=axle.wheels[j%2];
                    const float dx=longitudinal(j/2),dy=axle.lateral(j%2);
                    const auto g=surface(x+cs*dx-sn*dy,y+sn*dx+cs*dy);
                    // Leave large steps and wall classification to the
                    // normal four-hub check, never inject a map jump.
                    if(!wheel.aboveHub && !g.blocked && g.height-wheel.tire.sink<=wheel.z &&
                       std::abs(g.height-ground[j].height)<.25f) ground[j]=g;
                }
                probeTravel=0;
            }
            step(step_s,k,ground,ledgeNormal);
            if(fineContact) probeTravel+=step_s*(std::abs(speed)+std::abs(sway)+2*std::abs(yaw));
            if(!barriers.empty()) wallContact|=resolveBarriers(barriers);
        }
        if(water) water->advance(interval);
        remainder-=interval;
    }
    blocked|=wallContact;
    const auto status=*e.getElectricalStatus();
    volts=status.busVoltage_V;
    battery=status.batteryCharge;
    amps=status.batteryCurrent_A;
    for(auto& bulb:bulbs) {
        const auto& device=status.devices.at(bulb.device);
        bulb.current_A=-device.current_A;
        bulb.light=device.filamentLight;
    }
    fuel=e.getFuelTank_kg();
    coolant=e.getCoolantState()->temperature_K-273.15f;
    oil=e.getLubricationState()->oilPressure_kPa;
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
    const float intakeX=engineX+mount.position_m[0],intakeY=mount.position_m[1];
    const float inlet=sample(intakeX,intakeY);
    intakeDepth=std::isfinite(inlet) ? inlet-
        (body.z+intakeZ+intakeX*body.pitch+intakeY*body.roll+mount.position_m[2]) : 0;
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
        hydro.yaw+=(a-body.cgX)*fy-b*fx;
        // step() already applies the road-plane moment of horizontal force.
        hydro.pitch-=(z-body.z)*fx;
        hydro.roll-=(z-body.z)*fy;
        if(wheel>=0) hydro.hubLift[wheel]+=fz;
        else {
            hydro.up+=fz;
            hydro.pitch+=(a-body.cgX)*fz;
            hydro.roll+=b*fz;
        }
    };
    constexpr float rho=1000,g=9.81f;
    // Floodable cab and timber tray displace only their solid parts.
    // Each half section clips independently as the truck pitches or rolls.
    struct Section { float x,z,length,width,height,solid,drag,flooded; };
    static constexpr Section sections[]{
        {1.56f,.71f,1.14f,.83f,.72f,.55f,.86f,.29f}, // block and radiator
        {0,.63f,1.58f,.66f,.32f,.65f,.64f,.36f},     // transmission
        {-.65f,.64f,.48f,1.18f,.18f,1,.65f,1},       // sealed tank
        {.32f,.91f,1.34f,1.78f,1.43f,.12f,.85f,.045f},
        {-1.75f,.91f,2.7f,2.12f,.21f,.54f,.66f,.23f},
        {1.68f,.36f,.18f,1.42f,.18f,.76f,.91f,.76f},
        {-1.68f,.36f,.18f,1.42f,.18f,.76f,.91f,.76f}
    };
    for(const auto& part:sections) for(float side:{-1.f,1.f}) {
        const float a=part.x,b=side*part.width*.25f;
        const float bottom=body.z+part.z+body.pitch*a+body.roll*b;
        const float h=std::clamp(sample(a,b)-bottom,0.f,part.height);
        if(h<=0) continue;
        const float width=part.width*.5f;
        const float solid=std::lerp(part.solid,part.flooded,flooding);
        const float plan=width*part.length*solid;
        displaced_m3+=plan*h;
        const auto w=pool.resolved(east(a,b),north(a,b));
        const float u=speed-yaw*b,v=sway+yaw*a,vz=body.vz+a*body.pitchRate+b*body.rollRate;
        const float du=u-w.u*c-w.v*s,dv=v+w.u*s-w.v*c;
        const float q=-.5f*rho*part.drag*h;
        const float fx=q*width*du*std::abs(du),fy=q*part.length*.5f*dv*std::abs(dv);
        const float lift=rho*(plan*g*h-.8f*width*part.length*part.solid*vz*std::abs(vz)*std::min(1.f,h/.1f));
        load(a,b,bottom+.5f*h,fx,fy,lift);
        sources[count++]={a,b,fx,fy,h<part.height?-plan*vz:0};
        for(float end:{-1.f,1.f}) {
            sources[count++]={a+end*.5f*part.length,b,0,0,end*u*width*h*solid};
            sources[count++]={a,b+end*.5f*width,0,0,end*v*part.length*h*solid};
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
        const auto frame=axles[k/2].wheelFrame(k%2);
        const float a=longitudinal(k/2),b=axles[k/2].lateral(k%2);
        const float r=wheel.tire.radius(),width=Tire::outerWidth_m;
        const float h=level(a,b,ground[k])-wheel.z;
        const float verticalRadius=r*std::hypot(frame.forward.z,frame.up.z);
        immersion_m[k]=std::max(0.f,h+verticalRadius);
        const float f=std::clamp(h/verticalRadius,-1.f,1.f);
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
            const float u=speed-yaw*py,v=sway+yaw*px;
            const linearalgebra::Vec3 velocity{u-c*w.u-s*w.v,v+s*w.u-c*w.v,wheel.vz};
            const float across=dot(velocity,frame.axis);
            const float vn=dot(velocity,radial);
            const float vt=dot(velocity,tangent)+wheel.omega*r;
            const float strip=r*angle*width*wet;
            const float normal=-.5f*rho*strip*vn*std::abs(vn)*(vn>0?1.f:.25f);
            const float shear=-.5f*rho*strip*.13f*vt*std::abs(vt);
            const float lateral=-.5f*rho*strip*across*std::abs(across);
            const auto force=radial*normal+tangent*shear+frame.axis*lateral;
            hydro.torque[k]+=r*shear;
            load(px,py,wheel.z+r*radial.z,force.x,force.y,force.z,k);
            sources[count++]={px,py,force.x,force.y,.76f*strip*dot(radial,{u,v,wheel.vz})};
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

void Car::step(float dt, Controls keys, const std::array<Ground,4>& ground,Vector2 ledgeNormal) {
    auto& e=*engine;
    time+=dt;
    constexpr float g=9.81f, diff=DriveConnection::differentialRatio;
    const float ratio=gearbox.ratio(drive.locked);
    auto& shaft=*e.getDriveshaft();
    const float shaftSpeed=shaft.getSpeed_rad_s();
    const float mismatch=e.getCrankshaft()->getSpeed_rad_s()-ratio*shaftSpeed;
    // The assisted clutch also lifts the accelerator during shifts. Let
    // the driver blip the throttle when holding the clutch manually.
    float limitRPM=3100; // the last 300 RPM progressively close the throttle
    if(clutchAssist && ratio && !keys.clutch && !parking && !e.isClutchEngaged()) {
        const float syncRPM=ratio*shaftSpeed*(60.f/6.2831853f);
        limitRPM=std::min(limitRPM,std::max(1450.f,syncRPM+400.f));
    }
    const float pedal=keys.throttle*std::clamp((limitRPM-rpm)/300,0.f,1.f);
    const float demand=ignition ? std::max(pedal,std::clamp((720-rpm)*.00032f,0.f,.14f)) : 0;
    throttle+=(demand-throttle)*dt*10;
    e.setThrottle(throttle);
    e.setStarterEngaged(keys.start && ignition && rpm<450 && intakeDepth<=0);
    for(std::size_t m=0;m<e.getMagnetoCount();++m)
        e.setMagnetoEnabled(m,ignition && rpm<3600);
    const float inertia=drive.reflected(axles);
    shaft.setBareInertia_kgm2(inertia);
    // Dry clutch: limit friction torque until the two sides synchronise.
    // Once locked, use the simulator's momentum-conserving transmission.
    const float autoClutch=parking ? 0.f : std::clamp((rpm-480)/460,0.f,1.f);
    float& engagement=gearbox.clutchEngagement;
    const float target=ratio && !keys.clutch && !drowned ? (clutchAssist ? autoClutch : 1.f) : 0.f;
    engagement+=std::clamp(target-engagement,-dt*12,dt*2);
    if(e.isClutchEngaged() && ((clutchAssist && rpm<520) || target==0)) e.setClutchEngaged(false);
    // Two friction faces, 5 kN clamp force, 0.11 m mean radius, mu=0.36.
    const float capacity=engagement*2*.36f*5000*.11f;
    const float crankInertia=e.getCrankshaft()->getEffectiveMomentOfInertia_kgm2();
    // Lock when friction can actually close the gap in one timestep.
    // A fixed shaft-speed tolerance leaves a loaded clutch slipping.
    const float syncTorque=mismatch/(dt*(1/crankInertia+ratio*ratio/inertia));
    if(!e.isClutchEngaged() && target>0 && engagement>.9f && std::abs(syncTorque)<=capacity)
        e.setClutchEngaged(true);
    const float clutch=e.isClutchEngaged()?0:std::clamp(syncTorque,-capacity,capacity);
    // Ingested water arrests the crank, not the wheels of a coasting truck.
    const float lock=drowned ? std::clamp(e.getCrankshaft()->getSpeed_rad_s()*crankInertia/dt,-550.f,550.f) : 0;
    e.setCrankshaftExternalTorque_Nm(-clutch-lock);

    auto& steering=axles[0].steeringAngle_rad;
    steering+=std::clamp(keys.steer*.55f-steering,-dt*1.35f,dt*1.35f);
    const float c=std::cos(heading),s=std::sin(heading);
    float fx=hydro.forward-2.2f*speed*std::abs(speed),fy=hydro.left,fz=hydro.up-g*body.mass_kg;
    float pitch=hydro.pitch,roll=hydro.roll,turn=hydro.yaw,torque=0,mass=body.mass_kg;
    // Spread upward steps over the fixed 2 ms ticks instead of loading
    // a whole frame of travel into the tire at once. Air gaps are free:
    // the limiter starts at the tread, not at the bottom of a pothole.
    const float climb=speed*body.pitch+sway*body.roll;
    const float rise=dt*std::clamp(std::max(.20f*std::abs(speed),climb+1.f),2.f,8.f);
    float normalLoad=0;
    std::array<float,4> reaction{};
    for(int a=0;a<2;++a) {
        auto& axle=axles[a];
        const float dx=longitudinal(a);
        std::array<float,2> vertical{};
        float axleMass=0, axleRoll=axle.inertiaTensor.m[0]+2*ShockAbsorber::momentOfInertia_kgm2;
        for(int i=0;i<2;++i) {
            const float dy=axle.lateral(i);
            auto& w=axle.wheels[i];
            auto& tire=w.tire;
            auto& shock=axle.shocks[i];
            const auto road=ground[2*a+i];
            const float hubMass=Wheel::mass_kg+Tire::mass_kg+.5f*Axle::mass_kg+ShockAbsorber::mass_kg+tire.mudMass();
            mass+=hubMass;
            axleMass+=hubMass;
            axleRoll+=(hubMass-.5f*Axle::mass_kg)*lateral(i)*lateral(i)+w.inertiaTensor.m[0]+tire.inertiaTensor.m[0];
            // Relative wheel travel about the static laden position.
            const float attach=body.z+body.pitch*dx+body.roll*dy;
            const float rate=w.vz-body.vz-body.pitchRate*dx-body.rollRate*dy;
            const float preload=(1+body.cgX/dx)*body.mass_kg*g/(4*shock.springConstant_N_per_m);
            const float spring=shock.load(preload+w.z-Tire::loadedRadius_m-attach,rate);
            if(!w.aboveHub)
                w.groundZ=std::min(road.height-tire.sink,std::max(w.groundZ,w.z-Tire::outerRadius_m)+rise);
            const float normal=tire.support(w.z-w.groundZ,w.vz);
            normalLoad+=normal;
            vertical[i]=normal+hydro.hubLift[2*a+i]-spring-hubMass*g;
            fz+=spring;
            pitch+=spring*(dx-body.cgX);
            roll+=spring*dy;
            w.steer=a?0:std::atan2(wheelbase*std::tan(steering),wheelbase-dy*std::tan(steering));
            // The tire brush and mud grid operate in the horizontal plane.
            const auto rolling=axle.wheelFrame(i).forward;
            const float horizontal=std::sqrt(rolling.x*rolling.x+rolling.y*rolling.y);
            const float cs=rolling.x/horizontal,sn=rolling.y/horizontal;
            const float u=speed-yaw*dy,v=sway+yaw*dx;
            auto force=tire.contact(soil,road,x+c*dx-s*dy,y+s*dx+c*dy,time,dt,
                                    u*cs+v*sn,v*cs-u*sn,w.omega,c*cs-s*sn,s*cs+c*sn);
            const float forward=cs*force.x-sn*force.y,left=sn*force.x+cs*force.y;
            fx+=forward; fy+=left; turn+=(dx-body.cgX)*left-dy*forward;
            reaction[2*a+i]=force.z+hydro.torque[2*a+i];
            torque+=reaction[2*a+i];
        }
        // A live axle heaves and rolls as one beam, coupling the hubs.
        const float heave=(vertical[0]+vertical[1])/axleMass;
        const float angular=(vertical[0]-vertical[1])*axle.halfSpan()/axleRoll;
        axle.integrate(dt,heave,angular);
        axle.stopAtGround();
    }
    const float brake=std::max(parking?1.f:0.f,keys.brake)*6800/diff;
    float shaftTorque=clutch*ratio+torque/diff;
    shaftTorque-=std::clamp(shaftTorque+shaftSpeed*inertia/dt,-brake,brake);
    e.setDriveshaftExternalTorque_Nm(shaftTorque);
    // Keep block, ignition, liquid and electric solvers in the same time
    // domain. No engine steps are taken by parked vehicles.
    constexpr int steps=16;
    for(int i=0;i<steps;++i) e.evolveState(dt/steps);
    rpm=e.getCranckshaftRPM();
    mount=*e.getEngineBlockPose();
    const auto load=e.mountReaction();
    fx+=load.force[0];
    fy+=load.force[1];
    fz+=load.force[2];
    pitch+=(engineX-body.cgX)*load.force[2]-load.torque[1];
    roll+=load.torque[0];
    turn+=load.torque[2]+(engineX-body.cgX)*load.force[1];
    for(size_t i=0;i<outlets.size();++i) {
        const float flow=e.getPipeConnectionFlowRate(outlets[i]);
        tailpipeFlow[i]+=dt*12*(std::max(0.f,flow)-tailpipeFlow[i]);
    }
    exhaust=tailpipeFlow[0]+tailpipeFlow[1];
    // The transfer case fixes the mean speed. Open differentials allow
    // opposite deviations on each axle, not a second copy of shaft inertia.
    for(int a=0;a<2;++a) {
        auto& pair=axles[a].wheels;
        float delta=.5f*(pair[0].omega-pair[1].omega);
        delta+=dt*(reaction[a*2]-reaction[a*2+1])/(pair[0].inertia()+pair[1].inertia());
        delta*=std::max(0.f,1-dt*(drive.locked?500.f:2.f+brake*.15f));
        for(int i=0;i<2;++i) {
            auto& w=pair[i];
            w.omega=shaft.getSpeed_rad_s()/diff+(i?-delta:delta);
            w.spin=std::remainder(w.spin+w.omega*dt,6.2831853f);
        }
    }
    // A hanging wheel cannot apply a grade force from the far side of
    // a drop. Only use pairs that are actually carrying load.
    const auto slope=[](const Wheel& a,const Wheel& b) {
        return a.tire.normal>0 && b.tire.normal>0 ? a.groundZ-b.groundZ : 0.f;
    };
    const auto& front=axles[0].wheels;
    const auto& rear=axles[1].wheels;
    const float frontSpan=axles[0].halfSpan(),rearSpan=axles[1].halfSpan();
    const float supported=std::min(mass*g,normalLoad);
    fx-=supported*std::clamp((slope(front[0],rear[0])+slope(front[1],rear[1]))/(2*wheelbase),-.8f,.8f);
    fy-=supported*std::clamp((slope(front[0],front[1])+slope(rear[0],rear[1]))/
                            (2*(frontSpan+rearSpan)),-.8f,.8f);
    body.vz+=dt*fz/body.mass_kg;
    body.z+=dt*body.vz;
    body.pitchRate+=dt*(pitch+.84f*fx)/body.inertiaTensor.m[4];
    body.rollRate+=dt*(roll+.84f*fy)/body.inertiaTensor.m[0];
    body.pitch+=dt*body.pitchRate;
    body.roll+=dt*body.rollRate;
    // Road-plane lever arms are not a tumbling six-DOF chassis. Respect
    // the articulation stops on dry banks as well as submerged ones.
    const auto limit=[](float& angle,float& rate) {
        if(std::abs(angle)<=Axle::maxRoll) return;
        angle=std::copysign(Axle::maxRoll,angle);
        if(rate*angle>0) rate=0;
    };
    limit(body.pitch,body.pitchRate);
    limit(body.roll,body.rollRate);

    // At full tire crush plus 14 cm of laden suspension jounce the
    // frame bottoms out. Do not feed any remaining penetration back
    // through the springs. Clip only motion into the stop, never add
    // a separating speed or disturb horizontal motion.
    constexpr float maxDrop=Tire::maxCompression_m-Tire::staticCompression_m+.14f;
    float correction=0;
    for(int a=0;a<2;++a) for(int i=0;i<2;++i) {
        const float dx=longitudinal(a),dy=(a?rearSpan:frontSpan)*(i?-1.f:1.f);
        const float depth=axles[a].wheels[i].groundZ-(body.z+body.pitch*dx+body.roll*dy)-maxDrop;
        if(depth<=0) continue;
        correction=std::max(correction,depth);
        if(body.vz+body.pitchRate*dx+body.rollRate*dy>=0) continue;
        body.vz=std::max(0.f,body.vz);
        if(body.pitchRate*dx<0) body.pitchRate=0;
        if(body.rollRate*dy<0) body.rollRate=0;
    }
    body.z+=correction;
    yaw+=dt*turn/(body.inertiaTensor.m[8]+(mass-body.mass_kg)*3.54f);
    speed+=dt*(fx/mass+yaw*sway);
    sway+=dt*(fy/mass-yaw*speed);
    if(braking && std::hypot(speed,sway)<.06f && std::abs(yaw)<.04f) speed=sway=yaw=0;
    if(blocked) {
        planar_contact::slide(ledgeNormal,speed,sway);
        const float separating=std::max(0.f,speed*ledgeNormal.x+sway*ledgeNormal.y);
        for(int i=0;i<4;++i) if(ground[i].blocked) {
            const float lever=longitudinal(i/2)*ledgeNormal.y-axles[i/2].lateral(i%2)*ledgeNormal.x;
            planar_contact::limitTurn(lever,separating,yaw);
        }
    }
    heading=std::remainder(heading+dt*yaw,6.2831853f);
    // Keep slow tangential travel even far from the local origin, where
    // one 2 ms step can be smaller than a float coordinate increment.
    const float dx=dt*(c*speed-s*sway)+travelRemainder.x;
    const float dy=dt*(s*speed+c*sway)+travelRemainder.y;
    const float nextX=x+dx,nextY=y+dy;
    travelRemainder={dx-(nextX-x),dy-(nextY-y)};
    x=nextX;
    y=nextY;
}

bool Car::resolveBarriers(std::span<const Barrier> barriers) {
    // Bumper to tailboard, including the tray overhang beyond the tires.
    constexpr planar_contact::Footprint chassis{-.21f,2.97f,1.08f};
    const Vector2 forward{std::cos(heading),std::sin(heading)};
    // A second wall may become active after separating from the first.
    for(int pass=0;pass<3;++pass) {
        const auto hit=planar_contact::deepest(barriers,chassis,{x,y},forward,body.z,body.z+2.42f);
        if(hit.depth<=0) return pass!=0;
        x+=hit.normal.x*(hit.depth+.002f);
        y+=hit.normal.y*(hit.depth+.002f);
        const auto n=planar_contact::localNormal(hit.normal,forward);
        const float inward=-(n.x*speed+n.y*sway+planar_contact::lever(chassis,n)*yaw);
        vegetationImpact.record(hit,inward,body.mass_kg);
        planar_contact::slide(n,speed,sway);
        planar_contact::limitTurn(planar_contact::lever(chassis,n),std::max(0.f,n.x*speed+n.y*sway),yaw);
    }
    return true;
}
