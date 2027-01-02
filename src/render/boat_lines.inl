// Search from the two flanks of the slipway, not from a fixed river
// coordinate. Keep a usable berth stable as finer surveys arrive.
std::optional<Scene::LaunchSite> Scene::findBerth(const Launch& b) const {
    const auto& home=launches.front();
    const float start=hall.fore_m+12.f,offset=hall.rampHalfWidth_m+4.5f;
    const auto candidate=[](Vector2 p,float heading,float side) {
        const size_t cleat=side>0 ? 5 : 3;
        const float aft=workshop::BoatRig::eyes[cleat].x;
        const auto pile=Vector2Add(p,Vector2Rotate({aft,-side*1.8f},heading));
        return LaunchSite{p,pile,heading,cleat};
    };
    // Preserve the launch preview while the map is unknown, but do not
    // treat a confirmed stretch of dry ground as provisional open water.
    const auto preferred=candidate({start,offset},60.f*DEG2RAD,1);
    const auto previous=home.berth.value_or(preferred);
    if(!mappedWater(previous.center.x,previous.center.y).has_value()) {
        if(home.waitingForBerth) return {};
        return previous;
    }

    const auto wet=[&](Vector2 p,float draft) {
        if(hall.rampFootprint(p.x,p.y,.45f) || hall.inside(p.x,p.y) ||
           !mappedWater(p.x,p.y).value_or(false)) return false;
        const auto q=meters(p.x,p.y,0);
        // A simplified bed is for distant rendering only. Its omission
        // must not turn a navigable berth into dry land during a flight.
        if(waterDepthAt(q)<draft) return false;
        const float z=terrainHeightAt(q);
        return !terrainSpline.active() || shoreDetailAt({q.x,q.y,z})<1 ||
               z-solidHeightAt(q)>=draft*unitsPerMeter;
    };
    const auto fits=[&](const LaunchSite& site) {
        const auto p=site.center;
        if(!wet(site.post,.25f)) return false;
        const auto at=[&](float x,float y) {
            return Vector2Add(p,Vector2Rotate({x,y},site.heading));
        };
        // Include the chines, projecting screw and a short run out from
        // the bow. A single wet centre pixel is not a navigable berth.
        if(!wet(at(workshop::LaunchHull::transom-b.shaft,0),.5f) ||
           !wet(at(3.5f,0),.45f)) return false;
        for(const auto& section:workshop::LaunchHull::lines)
            for(float side:{-1.f,1.f})
                if(!wet(at(section.x,side*(section.width+.15f)),.45f)) return false;
        return true;
    };
    // A passing truck or another launch must not evict an already moored
    // boat when a tile refreshes. Check traffic only for a new placement.
    if(home.berth && wet(previous.center,.55f) && fits(previous)) return previous;
    // Two-metre rings, checking both banks at the same distance. Prefer
    // pointing away from the ramp; fall back to lying parallel to it.
    for(int ring=0;ring<=28;++ring) {
        for(int dx=ring;dx>=-ring;--dx) for(int dy=-ring;dy<=ring;++dy) {
            if(std::max(std::abs(dx),std::abs(dy))!=ring) continue;
            const float x=start+2*dx,y=offset+2*dy;
            if(x<hall.fore_m+4.5f || y<0 || y>50) continue;
            for(float side:{1.f,-1.f}) {
                const Vector2 p{x,side*y};
                if(!wet(p,.55f)) continue;
                for(float angle:{60.f,30.f,0.f,90.f,-30.f,-60.f,-90.f}) {
                    const auto site=candidate(p,side*angle*DEG2RAD,side);
                    if(fits(site) && launchSiteClear(p,site.heading,0)) return site;
                }
            }
        }
    }
    return {};
}

static constexpr float mooringEyeHeight_m=.87f;

Winch::Vec3 Scene::hangarPost() const {
    const auto p=launches.front().berth->post;
    return {p.x,p.y,launchWaterline(meters(p.x,p.y,0))/unitsPerMeter+mooringEyeHeight_m};
}

void Scene::prepareHangarLaunch() {
    auto& home=launches.front();
    if(remoteFlight() || sailingFrame || home.distant || home.berthRevision==terrainGeneration) return;
    if(home.berth && !detailedWorkshop) return;
    auto& b=launchAt(0);
    // Never move a boat the player has taken out, towed or secured.
    if(!b.layout || b.aboard || b.adrift || b.secured || b.tow || b.rig.winch.connected() ||
       b.rig.anchor.deployed() || std::hypot(b.x-home.spawn.x,b.y-home.spawn.y)>.01f) return;
    home.berthRevision=terrainGeneration;
    const auto site=findBerth(b);
    auto& rope=b.rig.mooring;
    if(!site) {
        home.waitingForBerth=true;
        home.berth.reset();
        rope.stow();
        postCentre.reset();
        return;
    }
    home.waitingForBerth=false;
    const Vector2 spawn{site->center.x-boatDatumX(),site->center.y};
    const bool moved=!home.berth || home.spawn.x!=spawn.x || home.spawn.y!=spawn.y ||
                     home.spawnHeading!=site->heading;
    home.berth=site;
    if(moved) {
        home.spawn=spawn;
        home.spawnHeading=site->heading;
        for(size_t id=0;id<launches.size();++id) launchAt(id).dockPoint=spawn;
        b.x=spawn.x;
        b.y=spawn.y;
        b.heading=site->heading;
        b.water.follow(b.x,b.y);
        home.bed.reset();
        barrierCenter.reset();
        selectedTerrain=~std::uint64_t{};
    }
    const auto p=meters(site->center.x,site->center.y,0);
    if(const float depth=waterDepthAt(p);depth>0) b.water.setDepth(depth);
    const auto post=hangarPost();
    if(moved || !rope.deployed() || length(post-rope.goal)>.001f) {
        const auto cleat=workshop::BoatRig::eyes[site->cleat];
        rope.tie(boatEye(b,cleat),cleat,post,post.z-mooringEyeHeight_m);
        postCentre.reset();
    }
}

// The shore probe runs on streamed residential-sized footprints, not on
// every map pixel. A post needs both a dry bank and a mapped river cell.
void Scene::buildMoorings(Mesh& mesh) {
    constexpr float u=unitsPerMeter;
    const Vector2 here{observer.x/u,observer.y/u};
    if(!postCentre || postRevision!=terrainGeneration || Vector2DistanceSqr(here,*postCentre)>24*24) {
        posts.clear();
        postCentre=here;
        postRevision=terrainGeneration;
        // Reject inland homes with one query against the tile's packed
        // water rows. Do the finer bank search only near water or a seam.
        const auto inland=[&](Vector2 p,float reach) {
            const auto geo=locationAt(meters(p.x,p.y,0));
            const auto key=world::tileFor(geo,13);
            const auto& map=mapWindow[world::MapTile::slot(key)];
            if(!map || map->key!=key || map->cover.empty()) return true;
            const auto uv=world::tileUv(key,geo);
            constexpr int n=world::MapTile::side;
            const float cell=float(world::DepthTile::circumference*std::cos(geo.latitude_deg*std::numbers::pi/180)
                                   /(world::tileSide(key.zoom)*n));
            const int r=2+int(reach/std::max(.1f,cell)),x=int(uv[0]*n),y=int(uv[1]*n);
            if(x<r || y<r || x+r>=n || y+r>=n) return false;
            return map->flowing.empty() || map->waterIn(x-r,y-r,x+r,y+r)<0;
        };
        const auto river=[&](Vector2 p) {
            const auto geo=locationAt(meters(p.x,p.y,0));
            const auto key=world::tileFor(geo,13);
            const auto& map=mapWindow[world::MapTile::slot(key)];
            if(!map || map->key!=key || map->flowing.empty()) return false;
            const auto uv=world::tileUv(key,geo);
            constexpr int n=world::MapTile::side;
            const int k=std::clamp(int(uv[1]*n),0,n-1)*n+std::clamp(int(uv[0]*n),0,n-1);
            return map->flowing[k]!=0 && (map->ocean.empty() || !map->ocean[k]);
        };
        for(const auto& patch:buildingPatches) {
            if(std::hypot(patch.center.x-observer.x,patch.center.y-observer.y)>patch.radius+200*u) continue;
            for(const auto& house:std::span(houses).subspan(patch.firstHouse,patch.houseCount)) {
                const auto p=house.positionAngle,s=house.sizeTint;
                const auto use=architecture::Use((int(s.w)>>14)&7);
                if(use!=architecture::Use::house && use!=architecture::Use::apartments) continue;
                const Vector2 centre{p.x/u,p.y/u};
                if(Vector2DistanceSqr(centre,here)>185*185 || s.w<0 || s.x>22*u || s.y>14*u ||
                   s.z<2*u || s.z>21*u || inland(centre,22+std::hypot(s.x,s.y)/u) ||
                   mappedWater(centre.x,centre.y).value_or(true)) continue;
                // At most one pile per house, within 18 m of its wall.
                std::optional<Vector2> best;
                float closest=18;
                for(int i=0;i<8;++i) {
                    const float a=i*tau/8;
                    const Vector2 dir{std::cos(p.w+a),std::sin(p.w+a)};
                    const float wall=std::min(s.x/std::max(.01f,std::abs(std::cos(a))),
                                              s.y/std::max(.01f,std::abs(std::sin(a))))/u;
                    const auto point=[&](float d){return Vector2Add(centre,Vector2Scale(dir,wall+d));};
                    for(float d=0;d<closest+3;d+=3) {
                        auto q=point(d);
                        if(!mappedWater(q.x,q.y).value_or(false)) continue;
                        float lo=std::max(0.f,d-3),hi=d;
                        for(int j=0;j<5;++j) {
                            const float m=.5f*(lo+hi);
                            q=point(m);
                            if(mappedWater(q.x,q.y).value_or(false)) hi=m;
                            else lo=m;
                        }
                        q=point(hi+1.6f);
                        if(hi<closest && mappedWater(q.x,q.y).value_or(false) && river(q)) {
                            best=q;
                            closest=hi;
                        }
                        break;
                    }
                }
                if(!best || (!sailingFrame && hall.rampFootprint(best->x,best->y,.5f)) ||
                   std::ranges::any_of(posts,[&](auto v){
                    return std::hypot(v.x-best->x,v.y-best->y)<10;
                })) continue;
                const float surface=terrainHeightAt(meters(best->x,best->y,0))/u;
                posts.push_back({best->x,best->y,surface+mooringEyeHeight_m});
            }
        }
        // A caught line pins its pile even during map tile replacement.
        const auto keep=[&](Winch::Vec3 p) {
            if(std::hypot(p.x-here.x,p.y-here.y)>180) return;
            for(auto& q:posts) if(std::hypot(q.x-p.x,q.y-p.y)<2) { q=p; return; }
            posts.push_back(p);
        };
        if(!remoteFlight() && !sailingFrame && launches.front().berth) keep(hangarPost());
        const auto pinned=[&](const Winch& w) { if(w.target.kind==Kind::post) keep(w.target.point); };
        for(size_t id=0;id<fleet.size();++id)
            if(truckLocal(id)) pinned(truckAt(id).winch);
        for(size_t id=0;id<launches.size();++id) {
            if(launches[id].distant || remoteFlight()) continue;
            const auto& rig=launchAt(id).rig;
            pinned(rig.winch);
            if(rig.mooring.deployed()) keep(rig.mooring.goal);
        }
    }
    for(auto p:posts) {
        const auto at=[&](float z){return meters(p.x,p.y,p.z+z);};
        if(Vector3Distance(observer,at(0))>180*u) continue;
        const float depth=waterDepthAt(at(0));
        tube(mesh,at(-1.1f-depth),at(.24f),.15f*u,.118f*u,{.34f,.19f,.087f,0},true,10);
        tube(mesh,at(.24f),at(.26f),.118f*u,.095f*u,{.64f,.43f,.23f,0},true,10);
        for(float z:{-.55f,.13f}) tube(mesh,at(z),at(z+.056f),.14f*u,.14f*u,{.16f,.19f,.17f,0},true,12);
    }
}

std::optional<std::pair<Winch::Vec3,Winch::Vec3>> Scene::nearestPost() const {
    using Rig=workshop::BoatRig;
    std::optional<std::pair<Winch::Vec3,Winch::Vec3>> result;
    if(posts.empty()) return {};
    float best=Rig::throwRange;
    // Use the nearest gunwale cleat, never haul across the cockpit.
    for(const auto eye:Rig::eyes) {
        const auto start=boatEye(boat,eye).position;
        for(auto p:posts) {
            const float distance=length(p-start);
            if(distance<=best) { best=distance; result=std::pair{eye,p}; }
        }
    }
    return result;
}

bool Scene::canMoor() const {
    return boat.aboard && (boat.rig.mooring.deployed() || nearestPost().has_value());
}

bool Scene::toggleMooring() {
    if(!boat.aboard) return false;
    auto& rope=boat.rig.mooring;
    if(rope.deployed()) { rope.stow(); return true; }
    const auto target=nearestPost();
    if(!target) return false;
    const auto [eye,post]=*target;
    rope.start(boatEye(boat,eye),eye,post,true,post.z-mooringEyeHeight_m);
    return true;
}

bool Scene::toggleAnchor() {
    if(!boat.aboard) return false;
    auto& rope=boat.rig.anchor;
    if(rope.deployed()) {
        rope.state=workshop::BoatRig::Rope::State::raising;
        return true;
    }
    const auto eye=workshop::BoatRig::eyes.front();
    const auto from=boatEye(boat,eye);
    auto goal=from.position;
    const auto p=meters(goal.x,goal.y,0);
    const float depth=waterDepthAt(p);
    if(!(depth>0)) return false;
    const float surface=launchWaterline(p)/unitsPerMeter;
    goal.z=surface-depth+.13f;
    rope.start(from,eye,goal,false,surface);
    // Clear the stem before the anchor starts descending past the hull.
    rope.velocity+=Winch::Vec3{1.6f*std::cos(boat.heading),1.6f*std::sin(boat.heading),0};
    return true;
}

// A returning hull is already relative to the newly published waterline.
// Carry its fixed fittings and line solver into that same frame before
// drawing OR applying tension. The local nodes retain their sag and velocity.
void Scene::alignLaunchRopes(size_t id) {
    auto& slot=launches[id];
    if(slot.ropeRevision==terrainGeneration) return;
    auto& rig=launchAt(id).rig;
    for(auto* rope:{&rig.anchor,&rig.mooring}) if(rope->deployed()) {
        const auto p=meters(rope->goal.x,rope->goal.y,0);
        // Use the hull's fallback too: the chart can arrive before the DEM.
        const float dz=launchWaterline(p)/unitsPerMeter-rope->datum;
        if(std::abs(dz)<.0001f) continue;
        rope->translate({0,0,dz});
        if(rope==&rig.mooring) postCentre.reset();
    }
    slot.ropeRevision=terrainGeneration;
}

void Scene::stepRig(Launch& b,float dt,const Launch::Controls& controls) {
    using Rig=workshop::BoatRig;
    auto& rig=b.rig;
    b.lines={};
    auto& w=rig.winch;
    if(w.connected()) {
        const auto target=w.target;
        const auto from=boatEye(b,Rig::roller),to=winchEndpoint(target);
        w.sampleGround(dt,from.position,to.position,[&](float x,float y) {
            const auto p=meters(x,y,0);
            Car::Ground ground{};
            ground.height=terrainHeightAt(p)/unitsPerMeter-waterDepthAt(p);
            return ground;
        });
        Winch::Pull impulse{};
        for(float elapsed=0;elapsed<dt && w.connected();) {
            const float h=std::min(.002f,dt-elapsed);
            const auto pull=w.advance(h,{from.position+from.velocity*elapsed,from.velocity},
                                        {to.position+to.velocity*elapsed,to.velocity});
            impulse.source+=pull.source*h;
            impulse.other+=pull.other*h;
            rig.motor(h,controls.winch);
            elapsed+=h;
        }
        b.lines[0]={Rig::roller,impulse.source*(1/dt)};
        if(Winch::vehicle(target.kind) && inbound(target)) inbound(target)->worldForce=impulse.other*(1/dt);
        if(target.kind==Kind::crate && crates.contains(target.id)) {
            auto& body=crates.at(target.id);
            body.push(body.motion.q*target.point,impulse.other);
        }
        finishLine(w,target);
    }
    const auto flow=b.water.current();
    for(auto* rope:{&rig.anchor,&rig.mooring}) if(rope->deployed()) {
        const bool hook=rope==&rig.mooring;
        if(!hook && rope->state==Rig::Rope::State::casting) {
            const auto p=meters(rope->tip.x,rope->tip.y,0);
            const float depth=waterDepthAt(p);
            if(depth>0) rope->goal.z=terrainHeightAt(p)/unitsPerMeter-depth+.13f;
        }
        const auto eye=rope->eye;
        const auto force=rope->step(dt,boatEye(b,eye),hook,{flow.x,flow.y,0},
                                    hook ? controls.mooring : controls.anchor);
        b.lines[hook ? 2 : 1]={eye,force};
    }
}

void Scene::buildLaunches(Mesh& mesh) {
    if(remoteFlight()) return;
    for(size_t id=0;id<launches.size();++id) {
        auto& b=launchAt(id);
        if(!b.layout || launches[id].distant || launches[id].waitingForBerth) continue;
        const auto pos=boatPosition(b);
        const float distance=Vector3Distance(observer,pos);
        if(distance>cameraRadius()) continue;
        const auto first=mesh.size();
        if(distance<objectRanges.meshLimit_m*unitsPerMeter && boatInMeshRange(observer,b)) {
            alignLaunchRopes(id);
            if(id!=activeLaunch) {
                b.updateWeather(weatherSeconds(),boat.water.breeze);
                const float depth=waterDepthAt(pos);
                if(depth>0) b.water.setDepth(depth);
            }
            buildFishingBoat(mesh,b);
        } else if(!captures[boatCard-hangarCard]) {
            Mesh snapshot;
            buildFishingBoat(snapshot,b);
        }
        if(first!=mesh.size() || cardInRange(boatCard,observer,pos,vehicleCardRange(objectRanges)))
            collectLantern(b,id);
        boatDraws.push_back({id,first,mesh.size(),0,0,pos,b.heading,{}});
        if(first==mesh.size()) continue;
        const auto& rig=b.rig;
        if(rig.winch.connected()) buildWinch(mesh,rig.winch,boatEye(b,rig.roller).position);
        for(const auto* rope:{&rig.anchor,&rig.mooring}) if(rope->deployed()) {
            const auto p=rope->tip;
            buildCable(mesh,rope->line,boatEye(b,rope->eye).position,p,true);
            const auto at=[&](float x,float z){return meters(p.x+x,p.y,p.z+z);};
            constexpr Vector4 metal{.18f,.21f,.23f,-.5f};
            constexpr float u=unitsPerMeter;
            if(rope==&rig.anchor) {
                tube(mesh,at(0,.27f),at(0,-.08f),.023f*u,.033f*u,metal);
                for(float side:{-1.f,1.f}) {
                    tube(mesh,at(0,-.08f),at(side*.21f,.015f),.028f*u,.035f*u,metal);
                    tube(mesh,at(side*.21f,.015f),at(side*.19f,.12f),.057f*u,.008f*u,metal);
                }
            } else {
                // A forged hook wraps the near side of the pile.
                for(int i=0;i<12;++i) {
                    const auto arc=[&](float a){return meters(p.x+.16f*std::cos(a),p.y+.16f*std::sin(a),p.z);};
                    tube(mesh,arc(i*.43f),arc((i+1)*.43f),.016f*u,.016f*u,metal);
                }
            }
        }
    }
}
