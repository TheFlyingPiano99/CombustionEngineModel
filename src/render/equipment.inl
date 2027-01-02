bool Scene::insideGarage(size_t id) const {
    if(!hangarReady || remoteFlight() || sailingFrame || id>=fleet.size()) return false;
    auto p=truckLocal(id);
    if(!p) return false;
    const auto& t=truckAt(id);
    const auto& s=t.spec();
    if(std::abs(t.body.z-hall.floor_m)>.2f || std::abs(t.body.roll)>.15f ||
       std::abs(t.body.pitch)>.15f || std::abs(t.body.vz)>.16f) return false;
    for(float sign:{-1.f,1.f}) for(float end:{-1.f,1.f}) {
        float rear=t.hasCrane()?-4.24f:rig::pintle.x;
        auto v=Vector2Rotate({end<0 && t.hasPintle()?rear:s.centre+.5f*end*s.length,sign*.5f*s.width},t.heading);
        if(!hall.inside(p->x+v.x,p->y+v.y)) return false;
    }
    return true;
}

bool Scene::canParkInside() const {
    return insideGarage(activeTruck) && std::hypot(truck.speed,truck.sway)<.1f && std::abs(truck.yaw)<.04f;
}

std::vector<Scene::ParkedTruck> Scene::parkedTrucks() const {
    std::vector<ParkedTruck> out;
    for(size_t id=0;id<fleet.size();++id) {
        const auto& t=truckAt(id);
        if(t.driving || !t.hasWinch() || !insideGarage(id) || !t.parking ||
           std::hypot(t.speed,t.sway)>=.1f || std::abs(t.yaw)>=.04f) continue;
        auto pos=*truckLocal(id);
        char label[144];
        std::snprintf(label,sizeof(label),"T4 #%zu   %s   (%.1f, %.1f m)    /    %s",id+1,
            garage::paints[t.livery.body].name,pos.x,pos.y,garage::mountNames[size_t(t.livery.mount)]);
        out.push_back({getWorkshopLocationIndex(),id,t.engine.get(),t.livery.mount,label});
    }
    return out;
}

bool Scene::refit(const ParkedTruck& bay,garage::Mount mount) {
    refitError="RESELECT A PARKED TRUCK INSIDE THIS HANGAR";
    if(size_t(mount)>=garage::mountNames.size() || truck.driving || boat.aboard ||
       bay.workshop!=getWorkshopLocationIndex() || !insideGarage(bay.slot)) return false;
    auto& t=truckAt(bay.slot);
    if(t.engine.get()!=bay.engine || t.livery.mount!=bay.mount || !t.hasWinch() || t.driving ||
       !t.parking || std::hypot(t.speed,t.sway)>=.1f || std::abs(t.yaw)>=.04f) return false;
    refitError="STOP THE ENGINE AND SWITCH OFF IGNITION";
    if(t.ignition || t.rpm>5) return false;
    refitError="UNHITCH THE TRAILER AND RELEASE RECOVERY LINES";
    if(t.trailer || t.incoming || t.winch.connected()) return false;
    refitError="RELEASE THE LOAD AND SECURE THE CRANE";
    if(!t.crane.secured || t.crane.attached()) return false;
    refitError="UNLOAD CARGO AND WAIT FOR DELIVERY SAVES";
    auto carrier=carrierId(false,bay.slot);
    if(deliveries) {
        if(deliveries->busy()) return false;
        for(auto& [id,o]:deliveries->state.jobs) if(o.crate && o.cargo.carrier==carrier) return false;
    }
    for(auto& [id,b]:crates) {
        auto p=linearalgebra::rotateZ(-t.heading)*(b.motion.p-t.anchor({}).position);
        if(b.support==carrier || (p.x<0 && p.x>-4.55f && std::abs(p.y)<1.42f && p.z>.42f && p.z<2.8f)) return false;
    }
    refitError="CLEAR INSTALLATION SPACE BEHIND THE CAB";
    auto pos=*truckLocal(bay.slot);
    const float end=mount==garage::Mount::crane?-4.24f:-3.38f;
    const Vector2 forward{std::cos(t.heading),std::sin(t.heading)};
    for(float side:{-1.f,1.f})
        if(!hall.inside(pos.x+end*forward.x-side*1.08f*forward.y,
                        pos.y+end*forward.y+side*1.08f*forward.x)) return false;
    refreshBarriers(pos,false);
    auto obstacles=barriers;
    for(size_t id=0;id<fleet.size();++id) if(id!=bay.slot) if(auto other=truckLocal(id)) {
        auto& car=truckAt(id);
        obstacles.push_back(parkedBody(*other,car.heading,car.body.z,car.spec()));
    }
    for(auto& [id,b]:trailers)
        obstacles.push_back({b.centre.x,b.centre.y,b.centre.z,std::cos(b.heading),std::sin(b.heading),1.5f,1,.6f,0});
    if(planar_contact::deepest(obstacles,{.5f*end,-.5f*end,1.1f},pos,forward,t.body.z+.7f,t.body.z+2.5f).depth>0) return false;
    refitError="";
    t.fit(mount);
    fleet[bay.slot].mesh.clear();
    fleet[bay.slot].panes.clear();
    previousDecks.erase(carrier);
    stationary.clear();
    barrierCenter.reset();
    selectedTerrain=~std::uint64_t{};
    return true;
}

void Scene::prepareYard() {
    if(!trailers.empty() || !hangarReady || remoteFlight() || sailingFrame) return;
    // The landward exit runs towards -X. Keep the whole rig, its
    // approach and the practice loads outside the five metre half-width.
    constexpr float side=hangar::Hall::rampHalfWidth_m+2.5f;
    for(float lane:{side,-side,side+3,-side-3}) {
        const Vector2 p{hall.aft_m-hangar::Hall::entryRun_m-4.f,lane};
        const auto g=truckSurface(p.x,p.y);
        if(!std::isfinite(g.height) || g.blocked || g.waterDepth>.1f) continue;
        refreshBarriers(p,false,true);
        if(planar_contact::deepest(barriers,{.65f,2.3f,1.08f},p,{-1,0},g.height,g.height+1.3f).depth>0) continue;
        Flatbed bed;
        bed.place({p.x,p.y,g.height},PI);
        bed.probe([&](float x,float y){return truckSurface(x,y,g.height);});
        if(!bed.canPark() || std::ranges::any_of(bed.wheels,[&](auto& w){return std::abs(w.floor-g.height)>.09f;})) continue;
        std::array<delivery::Body,practiceCount> loads{};
        bool clear=true;
        for(int i=0;i<practiceCount;++i) {
            Vector2 q{p.x+(i-1)*1.05f,p.y+std::copysign(2.2f,lane)};
            auto ground=truckSurface(q.x,q.y);
            if(!std::isfinite(ground.height) || ground.blocked || ground.waterDepth>.02f ||
               planar_contact::deepest(barriers,{0,.34f,.34f},q,{1,0},ground.height,ground.height+.65f).depth>0) {
                clear=false;
                break;
            }
            loads[i].motion.p={q.x,q.y,ground.height+delivery::Body::half};
        }
        if(!clear) continue;
        // A new session never binds a checkpoint to a recycled fleet index.
        std::random_device random;
        do {
            bed.id=delivery::trailerTag | (delivery::Id(random()&0xffff)<<32) | random();
        } while(bed.id==delivery::trailerTag);
        trailers.emplace(bed.id,bed);
        for(int i=0;i<practiceCount;++i) crates.emplace(practiceFirst+i,loads[i]);
        barrierCenter.reset();
        return;
    }
}

delivery::Id Scene::hitchCandidate(bool reversing) const {
    if(!truck.driving || !truck.hasPintle() || truck.winch.connected() || truck.incoming ||
       !truck.crane.secured || !truckInFrame()) return 0;
    const auto speed=std::hypot(truck.speed,truck.sway);
    if(reversing) {
        if(truck.trailer || truck.parking || truck.speed>=-.02f || speed>autoHitchSpeed ||
           std::abs(truck.yaw)>.1f) return 0;
    } else {
        if(!truck.parking || speed>.1f || std::abs(truck.yaw)>.04f) return 0;
        if(truck.trailer) return trailers.at(truck.trailer).canPark()?truck.trailer:0;
    }
    if(remoteFlight() || sailingFrame) return 0;
    const auto hitch=truck.anchor(rig::pintle);
    for(const auto& [id,b]:trailers) {
        if(b.tractor || !b.canPark() || std::cos(truck.heading-b.heading)<.966f) continue;
        const auto eye=b.anchor(rig::eye);
        const auto gap=eye.position-hitch.position;
        if(length(gap)>hitchRange) continue;
        const auto closing=hitch.velocity-eye.velocity;
        if(reversing) {
            // Ignore bounce on the suspension and a ring already passed.
            if(gap.x*closing.x+gap.y*closing.y<=0) continue;
        } else if(length(closing)>.14f) continue;
        if(!trailerInUse(id)) return id;
    }
    return 0;
}

void Scene::coupleTrailer(delivery::Id id) {
    auto& bed=trailers.at(id);
    bed.couplingGap=truck.anchor(rig::pintle).position-bed.anchor(rig::eye).position;
    bed.tractor=activeTruck;
    truck.trailer=id;
    hitchError="";
    barrierCenter.reset();
}

bool Scene::toggleHitch() {
    auto id=hitchCandidate();
    hitchError="";
    if(!id) {
        if(!truck.hasPintle()) hitchError="NO COMPATIBLE PINTLE";
        else if(!truck.parking || std::hypot(truck.speed,truck.sway)>.1f || std::abs(truck.yaw)>.04f)
            hitchError="STOP AND SET THE PARKING BRAKE";
        else if(truck.incoming || truck.winch.connected() || !truck.crane.secured)
            hitchError="SECURE THE CRANE AND DISCONNECT RECOVERY LINES";
        else if(truck.trailer) hitchError="WAIT FOR THE TRAILER TO SETTLE ON SUPPORTED GROUND";
        else hitchError="ALIGN WITH A FREE DRAWBAR WITHIN 30 CM ON LEVEL GROUND";
        return false;
    }
    if(truck.trailer) {
        trailers.at(id).tractor.reset();
        truck.trailer=0;
        barrierCenter.reset();
    } else coupleTrailer(id);
    return true;
}

void Scene::trailerContact(Flatbed& b) {
    auto& p=b.centre;
    auto hit=planar_contact::deepest(barriers,{0,1.5f,1},{p.x,p.y},
        {std::cos(b.heading),std::sin(b.heading)},p.z-.46f,p.z+.4f);
    if(hit.depth<=0) return;
    planar_contact::slide(hit.normal,b.velocity.x,b.velocity.y);
    p.x+=hit.normal.x*hit.depth;
    p.y+=hit.normal.y*hit.depth;
}

void Scene::stepTrailers(float dt) {
    if(remoteFlight() || sailingFrame) return;
    for(auto& [id,b]:trailers) if(!b.tractor) {
        auto p=b.centre;
        if(std::hypot(observer.x-p.x*unitsPerMeter,observer.y-p.y*unitsPerMeter)>cameraRadius()) continue;
        b.probe([&](float x,float y){return truckSurface(x,y,p.z-Flatbed::cg.z);});
        if(!b.supported) continue;
        refreshBarriers({p.x,p.y},false);
        for(float left=std::min(dt,.065f);left>0;left-=.002f)
            b.advance(std::min(left,.002f),{},0,true);
        trailerContact(b);
    }
}

bool Scene::toggleCrane() {
    auto& c=truck.crane;
    if(!truck.driving || !truck.hasCrane() || !truck.parking || truck.incoming ||
       truck.winch.connected() || std::hypot(truck.speed,truck.sway)>.10f || std::abs(truck.yaw)>.04f) return false;
    if(!c.operating && c.secured) c.deploy(truck.anchor(c.tip()));
    else if(c.operating && c.aligned()) {
        bool broken=c.broken;
        c.reset();
        c.broken=broken;
        return true;
    }
    c.operating=!c.operating;
    return true;
}

std::optional<Winch::Anchor> Scene::craneTarget() const {
    auto& c=truck.crane;
    if(!c.operating || c.broken || c.attached()) return {};
    std::optional<Hook> choice;
    float best=std::numeric_limits<float>::infinity();
    const auto key=[](const Hook& a){return std::tuple{a.kind,a.id,a.point.x,a.point.y,a.point.z};};
    for(auto& marker:winchTargets(true)) {
        auto a=marker.anchor;
        float d=length(winchEndpoint(a).position-c.hook.position);
        if(d<best || (d==best && choice && key(a)<key(*choice))) {best=d;choice=a;}
    }
    return choice;
}

bool Scene::toggleHook(std::optional<Hook> shown) {
    auto& c=truck.crane;
    if(!c.operating || !truck.driving || c.broken) return false;
    if(c.attached()) {
        if(Winch::vehicle(c.target.kind)) inbound(c.target).reset();
        c.release();
        return true;
    }
    auto a=craneTarget();
    if(!shown || !a || a->kind!=shown->kind || a->id!=shown->id || length(a->point-shown->point)>.001f) return false;
    c.target=*a;
    if(a->kind==Kind::crate) {
        auto forward=crates.at(a->id).motion.q*Car::Vec3{1,0,0};
        c.swivel=std::atan2(forward.y,forward.x);
    }
    if(Winch::vehicle(a->kind)) {
        inbound(*a)=Winch::Tow{{Kind::truck,activeTruck},a->point};
        if(a->kind==Kind::truck) truckAt(a->id).coasting=true;
        else launchAt(a->id).adrift=true;
    }
    return true;
}
