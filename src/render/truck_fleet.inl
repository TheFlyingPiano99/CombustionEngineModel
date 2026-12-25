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
    disconnectWinch();
    truck.parkedClearance=truck.body.z-truckSurface(truck.x,truck.y).height;
    truck.leave();
}

void EngineScene::parkTruck() {
    disconnectWinch();
    if(activeTruck) {
        truck.parking=true;
        switchTruck(0);
    }
    else truck.park();
    fleet[0].mesh.clear();
    barrierCenter.reset();
}

void EngineScene::recoverTruck() {
    disconnectWinch();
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
planar_contact::Barrier parkedBody(Vector2 p,float heading,float floor) {
    const float c=std::cos(heading),s=std::sin(heading);
    return {p.x-.21f*c,p.y-.21f*s,floor+1.22f,c,s,2.97f,1.08f,1.22f,0};
}
}

void EngineScene::truckBarriers(Vector2 center,std::optional<size_t> exclude) {
    for(size_t id=0;id<fleet.size();++id) {
        if(id==exclude) continue;
        if(truck.winch.target.kind==Winch::Kind::truck && truck.winch.target.id==id) continue;
        const auto p=truckLocal(id);
        const float reach=24+(truck.winch.connected() ? Winch::limit : 0);
        if(!p || Vector2DistanceSqr(center,*p)>reach*reach) continue;
        const auto& t=id==activeTruck ? truck : *fleet[id].parked;
        barriers.push_back(parkedBody(*p,t.heading,t.body.z));
    }
}

// Rendering and simulation share the same 3D distance and adaptive
// thresholds. A billboard retains its exact state; no elapsed time is banked.
bool EngineScene::boatInMeshRange(Vector3 eye) const {
    if(planetOverview || remoteFlight() || !boat.layout) return false;
    const auto distance=Vector3Distance(eye,boatPosition());
    return distance<=cameraRadius() && distance<objectRanges.transition(260)*unitsPerMeter;
}

bool EngineScene::truckInMeshRange(Vector3 eye,Vector3 position) const {
    const auto distance=Vector3Distance(eye,position);
    return !planetOverview && distance<=cameraRadius() && distance<objectRanges.transition(350)*unitsPerMeter;
}

void EngineScene::advanceUncontrolled(float seconds,Vector3* freeEye) {
    if(!(seconds>0) || planetOverview) return;
    if(freeEye) observeLaunch(seconds,*freeEye); // may rebase both the launch and the eye
    const auto eye=freeEye ? *freeEye : observer;
    // Towed bodies are integrated in the tug's substeps instead. An
    // uncrewed boat must never rebase the active vehicle's world frame.
    if(boat.adrift && !boat.tow && boatInMeshRange(eye) && mappedWater(boatDatumX()+boat.x,boat.y).has_value())
        advanceLaunch(seconds,{});
    for(size_t id=0;id<fleet.size();++id) {
        auto& t=id==activeTruck ? truck : *fleet[id].parked;
        if(!t.coasting || (truck.winch.target.kind==Winch::Kind::truck && truck.winch.target.id==id)) continue;
        const auto p=truckLocal(id);
        if(!p || (id && terrainGrid.empty()) || !truckInMeshRange(eye,meters(p->x,p->y,t.body.z))) continue;
        const auto surface=[&](float x,float y){return truckSurface(x,y,t.body.z);};
        refreshBarriers(*p,false,id);
        // Rebase once on returning to this truck's map, not every frame.
        const float dx=p->x-t.x,dy=p->y-t.y;
        if(std::hypot(dx,dy)>.01f) {
            t.x=p->x;
            t.y=p->y;
            if(t.water) t.water->translate(dx,dy);
            if(t.parkedClearance) t.translateGround(surface(t.x,t.y).height+*t.parkedClearance-t.body.z);
        }
        const Car::WaterEnvironment water{boat.water,boatDatumX(),
            [&](float x,float y){return mappedCoverage(x,y).value_or(0.f);},
            [&](float x,float y){return terrainHeightAt(meters(x,y,0))/unitsPerMeter;}};
        t.advance(seconds,{},surface,{},&water,barriers,tracks.nearby(*p));
        t.parkedClearance=t.body.z-surface(t.x,t.y).height;
        if(id) fleet[id].site=locationAt(meters(t.x,t.y,t.body.z));
        fleet[id].mesh.clear();
        shakeTree(t.vegetationImpact);
    }
    if(freeEye && truck.driving && truckInFrame() && truckInMeshRange(eye,truckPosition())) {
        // A taut line couples the two bodies. Sleep the whole assembly
        // rather than stretching the line against a frozen endpoint.
        const auto hook=truck.winch.target;
        bool awake=true;
        if(hook.kind==Winch::Kind::boat) awake=boatInMeshRange(eye);
        if(hook.kind==Winch::Kind::truck) {
            const auto& t=*fleet[hook.id].parked;
            awake=truckInMeshRange(eye,meters(t.x,t.y,t.body.z));
        }
        if(awake) advanceTruck(seconds,{});
    }
}

// Use the same projected land and shoreline as driving. The centre, full
// chassis perimeter and both axle stations must all be on a gentle slope.
std::optional<float> EngineScene::spawnFloor(Vector3 eye,float heading) {
    constexpr float u=unitsPerMeter,maxHeight=15,maxGrade=.20f;
    if(planetOverview || terrainGrid.empty() || terrainMesh.empty() || !meshOrigin ||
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
    refreshBarriers(p,false);
    const auto blocked=[&](std::span<const Car::Barrier> obstacles) {
        return planar_contact::deepest(obstacles,{-.21f,2.97f,halfWidth},p,forward,floor-.2f,floor+3.5f).depth>0;
    };
    if(blocked(barriers)) return {};
    if(truck.driving && truckInFrame()) {
        const auto body=parkedBody({truck.x,truck.y},truck.heading,truck.body.z);
        if(blocked(std::span(&body,1))) return {};
    }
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

void EngineScene::buildTrucks(Mesh& mesh) {
    constexpr float u=unitsPerMeter;
    const auto pad=meters(Car::homeX,Car::homeY,0);
    if(detailedWorkshop && truckInMeshRange(observer,pad) && (activeTruck || truck.engine)) {
        const float h=terrainHeightAt(pad);
        box(mesh,{pad.x,pad.y,h-.08f*u},meters(4.2f,2.9f,.12f),{.42f,.421f,.39f,-3.25f});
    }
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
            t.translateGround(truckDatum_m-terrainDatum_m());
            truckFlightOrigin=flightFrame ? std::optional{flightFrame->origin()} : std::nullopt;
            truckExhaustLines={};
            barrierCenter.reset();
        }
        const bool towing=truck.winch.target.kind==Winch::Kind::truck && truck.winch.target.id==id;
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
        if(truckInMeshRange(observer,pos)) {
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
        if(!captures[truckCard-hangarCard]) {
            if(first<mesh.size()) capture(truckCard,std::span(mesh).subspan(first),pos,t.heading);
            else {
                Mesh snapshot,panes;
                buildTruck(snapshot,t,panes);
                capture(truckCard,snapshot,pos,t.heading);
                lighting.beams.clear();
            }
        }
        truckDraws.push_back({id,first,mesh.size(),glassFirst,truckGlass.size(),pos,t.heading,{}});
    }
    if(detailedTruck && truck.winch.connected()) buildCable(mesh);
    truckEnd=mesh.size();
}

bool EngineScene::selectTruckCards(Vector3 eye,float reach) {
    const auto& src=captures[truckCard-hangarCard];
    auto& batch=batches[truckCard];
    size_t count=0;
    bool changed=false;
    for(auto& draw:truckDraws) {
        draw.cardCentre.reset();
        if(draw.id==activeTruck && truckInFrame()) {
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
        if(changed || old.x!=p.x || old.y!=p.y || old.z!=p.z || old.w!=draw.heading) {
            item=Instance{{p.x,p.y,p.z,draw.heading},{src->radius,src->halfHeight,0,0}};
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
        if(Vector3DistanceSqr(offset,Vector3Scale(ray,along))>25*unitsPerMeter*unitsPerMeter) continue;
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
