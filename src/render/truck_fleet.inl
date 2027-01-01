// The workshop truck stays with its berth. Extra trucks live in geographic
// coordinates between visits; only visible vehicles need local geometry.
bool EngineScene::truckInFrame() const {
    if(!activeTruck) return !remoteFlight() && !sailingFrame;
    if(!truckFlightOrigin) return !remoteFlight();
    return flightFrame && flightFrame->origin().latitude_deg==truckFlightOrigin->latitude_deg &&
           flightFrame->origin().longitude_deg==truckFlightOrigin->longitude_deg;
}

std::optional<Vector2> EngineScene::truckLocal(size_t id) const {
    const auto& t=id==activeTruck ? truck : *fleet[id].parked;
    if(!t.engine) return {};
    if(id==0 && (remoteFlight() || sailingFrame)) return {};
    if(!id || (id==activeTruck && truckInFrame())) return Vector2{t.x,t.y};
    const auto p=terrainFrame().toLocal(fleet[id].site);
    // East/north alone would alias a truck on the opposite side of Earth.
    if(std::abs(p.up_m)*unitsPerMeter>cameraRadius()) return {};
    return Vector2{p.east_m,p.north_m};
}

// Returning to the bench can reselect slot zero. Prefer the actual
// occupant of the bay, even if the original truck is now parked outside.
size_t EngineScene::selectedVehicle() const {
    if(truck.driving || remoteFlight() || sailingFrame) return activeTruck;
    float best=9.f;
    size_t result=activeTruck;
    for(size_t id=0;id<fleet.size();++id) {
        const auto p=truckLocal(id);
        if(!p) continue;
        const float distance=std::hypot(p->x-Car::homeX,p->y-Car::homeY);
        if(distance<best) { best=distance; result=id; }
    }
    return result;
}

// A geographic conversion is only needed when leaving a vehicle or
// changing the map projection, not in every driving substep.
void EngineScene::rememberTruckSite() {
    if(!activeTruck || !truckInFrame()) return;
    fleet[activeTruck].site=locationAt(truckPosition());
    truckDatum_m=terrainDatum_m();
}

void EngineScene::switchTruck(size_t id) {
    if(id==activeTruck) return;
    auto& old=fleet[activeTruck];
    stationary.clear();
    if(truck.driving) {
        rememberTruckSite();
        leaveTruck();
    }
    old.parked=std::move(fleet[id].parked);
    std::swap(*old.parked,truck);
    activeTruck=id;
    truckFlightOrigin=id && flightFrame ? std::optional{flightFrame->origin()} : std::nullopt;
    if(id) {
        const auto p=terrainFrame().toLocal(fleet[id].site);
        truck.x=p.east_m;
        truck.y=p.north_m;
    }
    fleet[id].mesh.clear();
    truckExhaustLines={};
    barrierCenter.reset();
    selectedTerrain=~std::uint64_t{};
}

void EngineScene::returnFromFlight() {
    if(truck.driving && activeTruck) {
        if(!truckInFrame()) setFlightOrigin(truckFlightOrigin);
    } else if(remoteFlight()) setFlightOrigin(std::nullopt);
}

void EngineScene::leaveTruck() {
    truck.parkedClearance=truck.body.z-truckSurface(truck.x,truck.y).height;
    truck.leave();
}

void EngineScene::parkTruck() {
    if(!truck.driving) return;
    truck.parking=true;
    takeControl(FlightTarget::hangar);
}

void EngineScene::recoverTruck() {
    if(truck.trailer) {
        trailers.at(truck.trailer).tractor.reset();
        truck.trailer=0;
    }
    if(Winch::vehicle(truck.crane.target.kind)) inbound(truck.crane.target).reset();
    bool damaged=truck.crane.broken;
    truck.crane.reset();
    truck.crane.broken=damaged;
    if(truck.incoming) releaseLine(truck.incoming->source);
    releaseLine({Kind::truck,activeTruck});
    truck.park();
    if(activeTruck) {
        auto& slot=fleet[activeTruck];
        slot.site=slot.spawn;
        const auto p=terrainFrame().toLocal(slot.site);
        truck.x=p.east_m;
        truck.y=p.north_m;
        truck.heading=slot.spawnHeading;
    }
    barrierCenter.reset();
    refreshBarriers({truck.x,truck.y},false);
    truck.driving=true;
    truck.settle(truckSurface(truck.x,truck.y).height);
    truckExhaustLines={};
}

namespace {
planar_contact::Barrier parkedBody(Vector2 p,float heading,float floor,const garage::Specification& spec) {
    const float c=std::cos(heading),s=std::sin(heading);
    return {p.x+spec.centre*c,p.y+spec.centre*s,floor+.5f*spec.height,c,s,
            .5f*spec.length,.5f*spec.width,.5f*spec.height,0};
}
}

void EngineScene::truckBarriers(Vector2 center,bool includeTrucks) {
    if(includeTrucks) for(const auto& car:trafficPoses)
        if(Vector2DistanceSqr(center,car.p)<30*30) barriers.push_back(car.bounds());
    if(!launchBarriers) launchObstacles(center);
    for(auto p:posts) if(std::hypot(p.x-center.x,p.y-center.y)<18)
        barriers.push_back({p.x,p.y,p.z-1,1,0,.135f,.135f,1.25f,0});
    if(!includeTrucks) return;
    for(size_t id=0;id<fleet.size();++id) {
        const auto p=truckLocal(id);
        const float reach=24+(truck.winch.connected() ? Winch::limit : 0);
        if(!p || Vector2DistanceSqr(center,*p)>reach*reach) continue;
        const auto& t=id==activeTruck ? truck : *fleet[id].parked;
        barriers.push_back(parkedBody(*p,t.heading,t.body.z,t.spec()));
    }
}

// Rendering and simulation share the same 3D distance and adaptive
// thresholds. A billboard retains its exact state; no elapsed time is banked.
bool EngineScene::boatInMeshRange(Vector3 eye,const Launch& b) const {
    if(planetOverview || remoteFlight() || !b.layout) return false;
    const auto distance=Vector3Distance(eye,boatPosition(b));
    return distance<=cameraRadius() && distance<objectRanges.vehicleTransition()*unitsPerMeter;
}

bool EngineScene::truckInMeshRange(Vector3 eye,Vector3 position) const {
    const auto distance=Vector3Distance(eye,position);
    return !planetOverview && distance<=cameraRadius() && distance<objectRanges.vehicleTransition()*unitsPerMeter;
}

bool EngineScene::playerAtOtherEnd(Hook target) const {
    return (target.kind==Kind::boat && launchAt(target.id).aboard) ||
           (target.kind==Kind::truck && truckAt(target.id).driving);
}

void EngineScene::advanceUncontrolled(float seconds,Vector3* freeEye) {
    if(!(seconds>0) || planetOverview) return;
    if(freeEye && boat.aboard && pairAwake({Kind::boat,activeLaunch},*freeEye))
        observeLaunch(seconds,*freeEye);
    const auto eye=freeEye ? *freeEye : observer;
    for(size_t id=0;id<launches.size();++id) {
        const auto& b=launchAt(id);
        const Hook v{Kind::boat,id};
        if(b.adrift && !b.tow && !playerAtOtherEnd(b.rig.winch.target) && pairAwake(v,eye))
            advancePair(v,seconds);
    }
    // At the wheel, wait for the driver's input and use the same paced
    // clock for both bumpers. In detached flight there is no later call.
    if(!truck.driving || freeEye) {
        const bool drive=truck.driving && truckInFrame() && vehicleGroundReady(activeTruck) &&
                         pairAwake({Kind::truck,activeTruck},eye);
        advanceTraffic(seconds,eye,drive);
        if(!boat.aboard) stepCargo(seconds);
    }
}

void EngineScene::advanceTraffic(float seconds,Vector3 eye,bool drive,Car::Controls keys) {
    if(!(seconds>0)) return;
    stepTrailers(seconds);
    const auto step=[&](size_t id,float dt) {
        const auto& t=truckAt(id);
        if(t.driving) advancePair({Kind::truck,id},dt,keys);
        else if(t.coasting && !t.incoming && !playerAtOtherEnd(t.winch.target))
            advancePair({Kind::truck,id},dt);
    };
    if(fleet.size()==1) {
        if(drive || (truck.coasting && pairAwake({Kind::truck,0},eye))) step(0,seconds);
        return;
    }
    // Cull before testing pairs. Include sleeping bodies but don't start
    // their engine/suspension clocks merely because another truck is near.
    struct Nearby { size_t id; Vector2 p; float reach; bool moving; };
    std::vector<Nearby> nearby;
    const float duration=std::min(seconds,.065f);
    for(size_t id=0;id<fleet.size();++id) {
        const auto& t=truckAt(id);
        if((t.driving && !drive) || !vehicleGroundReady(id)) continue;
        const auto p=truckLocal(id);
        if(!p) continue;
        if(!t.driving && !truckInMeshRange(eye,meters(p->x,p->y,t.body.z))) continue;
        if(!t.driving && (t.incoming || Winch::vehicle(t.winch.target.kind)) &&
           !pairAwake({Kind::truck,id},eye)) continue;
        // Even tilted, the farthest corner is within 4.4 m of the datum.
        nearby.push_back({id,*p,4.4f+duration*std::hypot(t.speed,t.sway),t.driving || t.coasting});
    }
    if(std::ranges::none_of(nearby,&Nearby::moving)) return;
    // Sweep bounds along east so distant parked trucks don't generate
    // quadratic work or force a lone driver onto the short contact clock.
    std::ranges::sort(nearby,{},[](const Nearby& v){return v.p.x-v.reach;});
    std::vector<std::pair<size_t,size_t>> pairs;
    for(size_t i=0;i<nearby.size();++i) for(size_t j=i+1;j<nearby.size();++j) {
        const auto& a=nearby[i];
        const auto& b=nearby[j];
        if(b.p.x-b.reach>a.p.x+a.reach) break;
        if(!a.moving && !b.moving) continue;
        const float reach=a.reach+b.reach;
        if(Vector2DistanceSqr(a.p,b.p)<reach*reach) pairs.emplace_back(a.id,b.id);
    }
    // Interleave only when footprints can meet. A winched pair already
    // advances on a shared clock, owned by its driver or cable source.
    for(float left=duration;left>0;) {
        const float dt=pairs.empty() ? left : std::min(left,.008f);
        for(const auto& item:nearby) step(item.id,dt);
        for(const auto& [a,b]:pairs) {
            auto& first=truckAt(a);
            auto& second=truckAt(b);
            if(!first.driving && !second.driving && !first.coasting && !second.coasting) continue;
            if(!first.resolveTruck(second)) continue;
            for(auto id:{a,b}) {
                auto& t=truckAt(id);
                // A push against a wall must not put the recipient inside
                // scenery, nor leave its cached mesh at the old location.
                refreshBarriers({t.x,t.y},false);
                if(!barriers.empty()) t.blocked|=t.resolveBarriers(barriers);
                if(!t.driving) rememberParkedTruck(id);
            }
        }
        keys.shift=0;
        keys.range=keys.toggleAssist=keys.park=keys.lamp=keys.refuel=false;
        left-=dt;
    }
}

// Use the same projected land and shoreline as driving. The centre, full
// chassis perimeter and both axle stations must all be on a gentle slope.
std::optional<float> EngineScene::spawnFloor(Vector3 eye,float heading) {
    constexpr float u=unitsPerMeter,maxHeight=15,maxGrade=.20f;
    if(planetOverview || terrainGrid.empty() || terrainVertices().empty() || !meshOrigin ||
       !std::isfinite(eye.x) || !std::isfinite(eye.y) || !std::isfinite(eye.z) || !std::isfinite(heading)) return {};
    const float floor=terrainHeightAt(eye)/u,agl=eye.z/u-floor;
    if(!(agl>=0 && agl<=maxHeight)) return {};
    const auto key=world::tileFor(locationAt(eye),world::StreamPolicy{}.localZoom);
    if(!terrainTiles.contains(key) || !coversObserver(meshOrigin,key,0)) return {};
    const Vector2 p{eye.x/u,eye.y/u},forward{std::cos(heading),std::sin(heading)};
    constexpr float stations[]{-3.18f,-Car::wheelbase/2,0,Car::wheelbase/2,2.76f};
    constexpr float halfWidth=1.12f;
    float previous[3]{};
    for(size_t i=0;i<std::size(stations);++i) {
        float row[3];
        for(int j=0;j<3;++j) {
            const float dx=stations[i],dy=(j-1)*halfWidth;
            const float x=p.x+dx*forward.x-dy*forward.y,y=p.y+dx*forward.y+dy*forward.x;
            if(mappedWater(x,y).value_or(true)) return {};
            row[j]=terrainHeightAt(meters(x,y,0))/u;
            if(!std::isfinite(row[j])) return {};
        }
        // Check both sides of each strip, including the first and last
        // corners. A diagonal grade can exceed the limit in combination.
        for(int j=0;j<2;++j) {
            if(!i) continue;
            const float across=std::max(std::abs(row[j+1]-row[j]),std::abs(previous[j+1]-previous[j]))/halfWidth;
            const float along=std::max(std::abs(row[j]-previous[j]),std::abs(row[j+1]-previous[j+1]))/
                              (stations[i]-stations[i-1]);
            if(along*along+across*across>maxGrade*maxGrade) return {};
        }
        std::copy_n(row,3,previous);
    }
    refreshBarriers(p,false,true);
    const auto blocked=[&](std::span<const Car::Barrier> obstacles) {
        return planar_contact::deepest(obstacles,{-.21f,2.97f,halfWidth},p,forward,floor-.2f,floor+3.5f).depth>0;
    };
    if(blocked(barriers)) return {};
    const auto surface=truckSurface(p.x,p.y);
    if(surface.waterDepth>0 || !std::isfinite(surface.height) || std::abs(surface.height-floor)>.35f) return {};
    return surface.height;
}

bool EngineScene::canSpawnTruck(Vector3 eye,float heading) {
    return spawnFloor(eye,heading).has_value();
}

bool EngineScene::spawnTruck(Vector3 eye,float heading,const std::filesystem::path& engineFile) {
    // Revalidate on click: a terrain job may have finished since drawing
    // the button. Don't disturb the current vehicle if installation fails.
    const auto floor=spawnFloor(eye,heading);
    if(!floor) return false;
    TruckSlot fresh;
    fresh.parked=std::make_unique<Car>();
    try {
        fresh.parked->install(engineFile);
    } catch(const std::exception& e) {
        std::cerr<<"Cannot spawn T4: "<<e.what()<<'\n';
        return false;
    }
    fresh.spawn=fresh.site=locationAt(eye);
    fresh.spawnHeading=heading;
    fleet.push_back(std::move(fresh));
    takeControl(FlightTarget::truck,fleet.size()-1);
    truck.x=eye.x/unitsPerMeter;
    truck.y=eye.y/unitsPerMeter;
    truck.heading=heading;
    truck.settle(*floor+1.f);
    return true;
}

bool EngineScene::spawnInHangar(garage::Livery finish,const std::filesystem::path& directory) {
    if(remoteFlight() || sailingFrame || truck.driving || boat.aboard ||
       size_t(finish.model)>=garage::catalogue.size() || size_t(finish.body)>=garage::paints.size() ||
       size_t(finish.wings)>=garage::paints.size()) return false;
    const auto& spec=finish.spec();
    const float floor=truckSurface(Car::homeX,Car::homeY).height;
    size_t id=fleet.size();
    // Replace only a vehicle whose oriented footprint occupies this bay.
    // Keep slot identities stable: tow endpoints elsewhere refer to them.
    for(size_t k=0;k<fleet.size();++k) {
        const auto p=truckLocal(k);
        if(!p) continue;
        const auto& t=truckAt(k);
        const auto parked=parkedBody(*p,t.heading,t.body.z,t.spec());
        if(planar_contact::deepest(std::span(&parked,1),{-spec.centre,.5f*spec.length,.5f*spec.width},
                {Car::homeX,Car::homeY},{1,0},floor-.2f,floor+spec.height).depth<=0) continue;
        if(t.trailer || !t.crane.secured || std::hypot(t.speed,t.sway)>.5f || id!=fleet.size()) return false;
        id=k;
    }
    auto fresh=std::make_unique<Car>();
    try {
        fresh->install(directory/spec.drawing,finish);
        fresh->settle(floor);
    } catch(const std::exception& e) {
        std::cerr<<"Cannot install "<<spec.name<<": "<<e.what()<<'\n';
        return false;
    }
    if(id==fleet.size()) {
        fleet.emplace_back();
        fleet.back().parked=std::move(fresh);
    } else {
        if(auto tow=truckAt(id).incoming) releaseLine(tow->source);
        releaseLine({Kind::truck,id});
        if(id==activeTruck) truck=std::move(*fresh);
        else fleet[id].parked=std::move(fresh);
    }
    auto& slot=fleet[id];
    slot.spawn=slot.site=locationAt(meters(Car::homeX,Car::homeY,floor));
    slot.spawnHeading=PI;
    slot.hangarSpawn=true;
    slot.mesh.clear();
    slot.panes.clear();
    switchTruck(id);
    truck.x=Car::homeX;
    truck.y=Car::homeY;
    truck.parkedClearance=0.f;
    truckExhaustLines={};
    barrierCenter.reset();
    selectedTerrain=~std::uint64_t{};
    return true;
}

void EngineScene::buildTrucks(Mesh& mesh) {
    constexpr float u=unitsPerMeter;
    detailedTruck=false;
    for(size_t id=0;id<fleet.size();++id) {
        auto& slot=fleet[id];
        const auto p=truckLocal(id);
        const auto release=[&] {
            if(slot.mesh.capacity() || slot.panes.capacity()) {
                Mesh{}.swap(slot.mesh);
                Mesh{}.swap(slot.panes);
            }
        };
        if(!p || std::hypot(observer.x-p->x*u,observer.y-p->y*u)>cameraRadius()) {
            release();
            continue;
        }
        auto& t=id==activeTruck ? truck : *slot.parked;
        // A search or a long flight can bring us back to the driver's
        // location in a different tangent frame. Rebase before resuming.
        if(id==activeTruck && !truckInFrame()) {
            if(terrainGrid.empty() || !terrainCalibrated()) continue;
            const auto dx=p->x-t.x,dy=p->y-t.y;
            t.x=p->x;
            t.y=p->y;
            if(t.water) t.water->translate(dx,dy);
            // Preserve clearance, including during a jump or while submerged.
            t.winch.translate({dx,dy,truckDatum_m-terrainDatum_m()});
            t.crane.translate({dx,dy,truckDatum_m-terrainDatum_m()});
            if(t.trailer) trailers.at(t.trailer).translate({dx,dy,truckDatum_m-terrainDatum_m()});
            t.translateGround(truckDatum_m-terrainDatum_m());
            truckFlightOrigin=flightFrame ? std::optional{flightFrame->origin()} : std::nullopt;
            truckExhaustLines={};
            barrierCenter.reset();
        }
        const bool towing=t.incoming.has_value();
        const float floor=t.driving || t.coasting || towing ? t.body.z : truckSurface(p->x,p->y).height+t.parkedClearance.value_or(0);
        const auto pos=meters(p->x,p->y,floor);
        const float distance=Vector3Distance(observer,pos);
        if(distance>cameraRadius()) { release(); continue; }
        if(!t.driving && !t.coasting && !towing && (t.x!=p->x || t.y!=p->y || t.body.z!=floor || !t.parkedClearance)) {
            t.x=p->x;
            t.y=p->y;
            if(t.parkedClearance) t.translateGround(floor-t.body.z);
            else { t.settle(floor); t.parkedClearance=0.f; }
            slot.mesh.clear();
        }
        const size_t first=mesh.size(),glassFirst=truckGlass.size();
        const bool drawMesh=!t.hasBed() || t.trailer || truckInMeshRange(observer,pos) || !t.hasWinch() || t.livery.body || t.livery.wings!=1;
        // A parked truck can still illuminate the road as a billboard.
        const float shadowRange=objectRanges.vehicleTransition()*u;
        if(drawMesh || distance<shadowRange*Lighting::drawScale)
            collectTruckLights(t,Lighting::rangeFade(distance,shadowRange));
        if(drawMesh) {
            if(id==activeTruck) detailedTruck=true;
            if(t.driving || t.coasting || towing) {
                slot.mesh.clear();
                buildTruck(mesh,t,slot.panes);
            } else {
                if(slot.mesh.empty()) buildTruck(slot.mesh,t,slot.panes);
                mesh.insert(mesh.end(),slot.mesh.begin(),slot.mesh.end());
            }
            truckGlass.insert(truckGlass.end(),slot.panes.begin(),slot.panes.end());
        } else release();
        if(t.hasBed() && !t.trailer && !t.livery.body && t.livery.wings==1 && !captures[truckCard-hangarCard]) {
            Mesh snapshot,panes;
            buildTruck(snapshot,t,panes,true);
            capture(truckCard,snapshot,pos,t.heading);
        }
        truckDraws.push_back({id,first,mesh.size(),glassFirst,truckGlass.size(),pos,t.heading,{}});
        if(first<mesh.size() && t.winch.connected()) buildWinch(mesh,t.winch,t.anchor(Winch::fairlead).position);
    }
    trailerDraws.clear();
    for(auto& [id,b]:trailers) {
        if((remoteFlight() || sailingFrame) && (!b.tractor || *b.tractor!=activeTruck || !truckInFrame())) continue;
        if(Vector3Distance(observer,Vector3Scale(rigPoint(b.centre),u))>cameraRadius()) continue;
        auto first=mesh.size();
        drawFlatbed(mesh,b);
        trailerDraws.push_back({id,first,mesh.size()});
    }
    truckEnd=mesh.size();
}

std::optional<EngineScene::TrailerHit> EngineScene::pickTrailer(Vector3 eye,Vector3 direction) const {
    std::optional<TrailerHit> result;
    for(const auto& draw:trailerDraws) {
        if(!trailers.contains(draw.id)) continue;
        auto hit=pickMesh(eye,direction,draw.first,draw.end);
        if(hit && (!result || *hit<result->distance)) result=TrailerHit{draw.id,*hit};
    }
    return result;
}

bool EngineScene::selectVehicleCards(Vector3 eye,float reach,SceneryLod card) {
    const auto& src=captures[card-hangarCard];
    auto& batch=batches[card];
    size_t count=0;
    bool changed=false;
    for(auto& draw:card==boatCard ? boatDraws : truckDraws) {
        draw.cardCentre.reset();
        if(card==truckCard && draw.id==activeTruck && truckInFrame()) {
            draw.position=truckPosition();
            draw.heading=truck.heading;
        }
        if(!src || draw.first!=draw.end || Vector3DistanceSqr(eye,draw.position)>=reach*reach) continue;
        const auto p=Vector3Add(draw.position,Vector3Transform(src->centre,MatrixRotateZ(draw.heading)));
        draw.cardCentre=p;
        if(count==batch.size()) {
            batch.push_back({});
            changed=true;
        }
        auto& item=batch[count++];
        const auto old=item.positionAngle;
        float emission=0;
        if(card==boatCard) emission=launchAt(draw.id).lantern ? 1.f : 0.f;
        else for(const auto& bulb:truckAt(draw.id).bulbs)
            if(bulb.kind==Car::Lamp::head || bulb.kind==Car::Lamp::tail)
                emission=std::max(emission,bulb.light);
        if(item.sizeTint.z!=emission || changed || old.x!=p.x || old.y!=p.y || old.z!=p.z || old.w!=draw.heading) {
            item=Instance{{p.x,p.y,p.z,draw.heading},{src->radius,src->halfHeight,emission,0}};
            changed=true;
        }
    }
    changed|=batch.size()!=count;
    batch.resize(count);
    return changed;
}

std::optional<EngineScene::FlightHit> EngineScene::pickTruckTarget(Vector3 eye,Vector3 direction) const {
    std::optional<FlightHit> closest;
    const auto ray=Vector3Normalize(direction);
    for(const auto& draw:truckDraws) {
        // Only intersect detailed triangles for trucks near the pick ray.
        const auto offset=Vector3Subtract(draw.position,eye);
        const auto along=std::max(0.f,Vector3DotProduct(offset,ray));
        if(Vector3DistanceSqr(offset,Vector3Scale(ray,along))>(truckAt(draw.id).hasCrane()?100:25)*unitsPerMeter*unitsPerMeter) continue;
        const auto accept=[&](std::optional<float> hit) {
            if(hit && (!closest || *hit<closest->distance)) closest=FlightHit{FlightTarget::truck,*hit,draw.id};
        };
        if(draw.cardCentre) {
            const auto back=MatrixRotateZ(-draw.heading);
            const auto& src=captures[truckCard-hangarCard];
            accept(pickSurface(Vector3Transform(Vector3Subtract(eye,*draw.cardCentre),back),
                               Vector3Transform(direction,back),src->mesh));
        } else if(draw.first<draw.end) {
            accept(pickMesh(eye,direction,draw.first,draw.end));
            accept(pickMesh(eye,direction,sortedGlassStart+draw.glassFirst,sortedGlassStart+draw.glassEnd));
        }
    }
    return closest;
}
