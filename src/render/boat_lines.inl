// The hangar owns a permanent pile on the bank side of the berth, even
// without streamed buildings. Sample the water under the hull, not the bank.
Winch::Vec3 EngineScene::hangarPost() const {
    const float x=boatDatumX()+Launch::dockX;
    return {x-2.f,-.55f,launchWaterline(meters(x,0,0))/unitsPerMeter+.87f};
}

void EngineScene::prepareHangarLaunch() {
    if(remoteFlight() || sailingFrame || launches.front().distant) return;
    auto& b=launchAt(0);
    // Only the stock boat in its initial idle pose. Leaving the helm sets
    // adrift, so casting off and returning to the berth never re-ties it.
    if(!b.layout || b.aboard || b.adrift || b.tow || b.x!=Launch::dockX || b.y!=0) return;
    // Due north runs into the Budapest bank; depart along the channel.
    if(getWorkshopLocationIndex()==0) b.heading=60.f*DEG2RAD;
    const auto post=hangarPost();
    auto& rope=b.rig.mooring;
    if(rope.deployed()) {
        // The first terrain tile can replace the provisional water level.
        // Move the entire idle line with it, without introducing tension.
        const auto delta=post-rope.goal;
        if(length(delta)<.001f) return;
        rope.line.translate(delta);
        rope.tip=rope.goal=post;
    } else {
        constexpr auto cleat=workshop::BoatRig::eyes[3]; // port quarter
        rope.tie(boatEye(b,cleat),cleat,post);
    }
    postCentre.reset();
}

// The shore probe runs on streamed residential-sized footprints, not on
// every map pixel. A post needs both a dry bank and a mapped river cell.
void EngineScene::buildMoorings(Mesh& mesh) {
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
                if(!best || std::ranges::any_of(posts,[&](auto v){
                    return std::hypot(v.x-best->x,v.y-best->y)<10;
                })) continue;
                const float surface=terrainHeightAt(meters(best->x,best->y,0))/u;
                posts.push_back({best->x,best->y,surface+.87f});
            }
        }
        // A caught line pins its pile even during map tile replacement.
        const auto keep=[&](Winch::Vec3 p) {
            if(std::hypot(p.x-here.x,p.y-here.y)>180) return;
            for(auto& q:posts) if(std::hypot(q.x-p.x,q.y-p.y)<2) { q=p; return; }
            posts.push_back(p);
        };
        if(!remoteFlight() && !sailingFrame && launchAt(0).layout) keep(hangarPost());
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

std::optional<std::pair<Winch::Vec3,Winch::Vec3>> EngineScene::nearestPost() const {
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

bool EngineScene::canMoor() const {
    return boat.aboard && (boat.rig.mooring.deployed() || nearestPost().has_value());
}

bool EngineScene::toggleMooring() {
    if(!boat.aboard) return false;
    auto& rope=boat.rig.mooring;
    if(rope.deployed()) { rope.stow(); return true; }
    const auto target=nearestPost();
    if(!target) return false;
    const auto [eye,post]=*target;
    rope.start(boatEye(boat,eye),eye,post,true);
    return true;
}

bool EngineScene::toggleAnchor() {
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
    goal.z=terrainHeightAt(p)/unitsPerMeter-depth+.13f;
    rope.start(from,eye,goal,false);
    // Clear the stem before the anchor starts descending past the hull.
    rope.velocity+=Winch::Vec3{1.6f*std::cos(boat.heading),1.6f*std::sin(boat.heading),0};
    return true;
}

void EngineScene::stepRig(Launch& b,float dt,const Launch::Controls& controls) {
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

void EngineScene::buildLaunches(Mesh& mesh) {
    if(remoteFlight()) return;
    for(size_t id=0;id<launches.size();++id) {
        auto& b=launchAt(id);
        if(!b.layout || launches[id].distant) continue;
        const auto pos=boatPosition(b);
        if(Vector3Distance(observer,pos)>cameraRadius()) continue;
        const auto first=mesh.size();
        if(boatInMeshRange(observer,b)) {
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
