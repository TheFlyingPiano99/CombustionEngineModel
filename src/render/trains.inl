std::optional<trains::Atlas> Scene::railwayAtlas() const {
    if(!trainWorker) return trains::Atlas{};
    auto state=trainWorker->control(railRevision);
    if(!state) return std::nullopt; // Await the first update in the new frame.
    return state->atlas;
}
void Scene::detachTrainUpload() {
    trainWorker.reset();
    trainSlice.reset();
    trainUpload.reset();
}
bool Scene::pickPointLever(Vector3 eye,Vector3 direction) {
    auto frame=trainWorker?trainWorker->frame(railRevision):nullptr;
    if(!frame) return false;
    auto vec=[](trains::Vec p){return Vector3{float(p.x),float(p.y),float(p.z)};};
    float best=12;
    std::optional<Vector3> selected;
    for(auto& [base,tip]:frame->levers) {
        auto p=vec(base);
        for(int i=0;i<=6;++i) {
            auto delta=Vector3Subtract(Vector3Lerp(p,vec(tip),i/6.f),Vector3Scale(eye,1.f/unitsPerMeter));
            float d=Vector3DotProduct(direction,delta);
            if(d<=0 || d>=best || Vector3Length(Vector3Subtract(delta,Vector3Scale(direction,d)))>.17f) continue;
            best=d;
            selected=p;
        }
    }
    if(!selected) return false;
    pickedLever=selected;
    ++pointCommand;
    return true;
}
void Scene::buildTrains(double dt,BuildTimes* times) {
    trainSlice.reset();
    trainCards.clear();
#if ENGINE_RAILWAY
    if(benchmarkWithoutTrains) return;
    auto& traffic=trafficNetwork();
    trains::Simulation::Input in;
    if(traffic) in.network=traffic->rail;
    if(!trainWorker && (!in.network || in.network->edges.empty())) return;
    if(!trainWorker) trainWorker=std::make_unique<trains::RailwayWorker>();
    if(in.network && lastRail.lock()!=in.network) {
        ++railRevision;
        lastRail=in.network;
    }
    in.upload=trainUpload;
    if(deliveries) for(auto& [id,order]:deliveries->state.jobs)
        if(order.crate && delivery::wagon(order.cargo.carrier))
            in.loads.carriers.emplace(order.crate,order.cargo.carrier);
    if(in.loads.carriers!=loadCarriers) {
        loadCarriers=in.loads.carriers;
        ++loadSerial;
    }
    in.loads.serial=loadSerial;
    in.online=bool(trainUpload);
    if(auto service=std::getenv("ENGINE_RAILWAY_SERVICE")) in.liveOnly=std::string_view(service)=="live";
    in.origin=terrainFrame().origin();
    in.datum=terrainDatum_m();
    in.revision=railRevision;
    in.throwNumber=pointCommand;
    in.recoverNumber=recoveryCommand;
    if(pickedLever) in.pickedLever=trains::Vec{pickedLever->x,pickedLever->y,pickedLever->z};
    in.utc=worldClock().unixSeconds();
    in.lights=celestial.sun.up<.12;
    in.eye={observer.x/unitsPerMeter,observer.y/unitsPerMeter,observer.z/unitsPerMeter};
    if(weather.valid) in.wind={weather.windEast_m_s,weather.windNorth_m_s,0};
    in.reach=std::min(cameraRadius()/unitsPerMeter,objectRanges.buildingReach());
    in.close=objectRanges.trafficTransition();
    for(auto& gate:crossingSites) {
        const float reach=gate.width*.5f+4;
        bool clear=!truck.driving || Vector2Distance({truck.x,truck.y},gate.centre)>reach;
        for(auto& [id,b]:trailers) clear&=Vector2DistanceSqr({b.centre.x,b.centre.y},gate.centre)>reach*reach;
        for(auto& car:trafficPoses) if(Vector2DistanceSqr(car.p,gate.centre)<reach*reach) {clear=false;break;}
        in.gates.push_back({gate.id,gate.centre.x,gate.centre.y,reach,gate.layer,crossingState(gate.id).closed(),clear,in.revision});
    }
    trainWorker->submit(std::move(in),dt);
    if(auto control=trainWorker->control(railRevision)) {
        auto old=std::exchange(trainHolds,control->holds);
        for(auto id:old) if(!trainHolds.contains(id) && !manualHolds.contains(id)) {
            if(auto gate=gateStates.find(id);gate!=gateStates.end()) gate->second.request(false);
            gatesChanged=true;
        }
        for(auto id:trainHolds) {
            auto& gate=gateStates[id];
            if(!gate.requested) {gate.request(true);gatesChanged=true;}
            if(control->remoteClosed.contains(id) && !gate.closed()) {
                gate.warning=0;
                gate.travel=1;
                gatesChanged=true;
            }
        }
        if(!control->message.empty()) railMessage=control->message;
    }
    auto frame=trainWorker->frame(railRevision);
    if(!frame) return;
    trainSlice=frame->slice;
    if(times) {
        using Detail=trains::Train::Detail;
        times->detail=frame->detail==Detail::near?"near":frame->detail==Detail::far?"far":"point";
        times->simulation=frame->simulationMs;
        times->geometry=frame->geometryMs;
        times->railTick=frame->tick;
        times->railUpdates=frame->bodySteps+frame->pointSteps+frame->farSteps;
    }
    for(auto& c:frame->cards)
        trainCards.push_back({meters(float(c.p.x),float(c.p.y),float(c.p.z)),c.yaw,int(c.type)});
    if(!trainUpload) vertices.insert(vertices.end(),frame->vertices.begin(),frame->vertices.end());
    if(frame->light) {
        VehicleLights rig{};
        auto p=frame->lamp;
        auto d=frame->direction;
        rig.center=meters(float(p.x),float(p.y),float(p.z));
        rig.id=frame->lampOwner;
        rig.domain=uint32_t(forward_plus::Domain::railway);
        rig.radius=55*unitsPerMeter;
        rig.count=1;
        rig.shadowStrength=0;
        rig.faces[0]={rig.center,{float(d.x),float(d.y),float(d.z)},{0,0,1},{5,3.8f,1.8f},
                      rig.radius,.34f,true,{}};
        lighting.addVehicle(rig);
    }
#endif
}
