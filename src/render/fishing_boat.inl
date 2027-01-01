// Uses the workshop mesh primitives. Author in metres about the waterline,
// pose the screw inside the motor frame, then place the whole launch.
Vector3 EngineScene::boatPosition() const { return boatPosition(boat); }
float EngineScene::launchWaterline(Vector3 p) const {
    if(terrainGrid.empty() && !hall.rampFootprint(p.x/unitsPerMeter,p.y/unitsPerMeter))
        return hall.yardHeight_m()*unitsPerMeter;
    return terrainHeightAt(p);
}
Vector3 EngineScene::boatPosition(const Launch& b) const {
    auto p=meters(boatDatumX()+b.x,b.y,b.originHeight());
    p.z+=launchWaterline(p);
    return p;
}

void EngineScene::switchLaunch(size_t id) {
    if(id==activeLaunch) return;
    std::swap(boat,*launches[id].parked);
    launches[activeLaunch].parked=std::move(launches[id].parked);
    activeLaunch=id;
    boatExhaustLines.clear();
    boatExhaustTime=boat.time;
    selectedTerrain=~std::uint64_t{};
}

bool EngineScene::canSpawnBoat(Vector3 eye,float heading) const {
    // Launches share this berth's water frame, never a remote search preview.
    if(planetOverview || remoteFlight() || terrainGrid.empty() || !std::isfinite(heading)) return false;
    const auto p=Vector3Scale(eye,1.f/unitsPerMeter);
    const float h=p.z-terrainHeightAt(eye)/unitsPerMeter;
    if(!(h>=0 && h<=15)) return false;
    return launchSiteClear({p.x,p.y},heading);
}

bool EngineScene::launchSiteClear(Vector2 p,float heading,std::optional<size_t> skip) const {
    for(float a:{-2.f,0.f,2.f}) for(float y:{-1.f,1.f})
        if(!mappedWater(p.x+a*std::cos(heading)-y*std::sin(heading),
                        p.y+a*std::sin(heading)+y*std::cos(heading)).value_or(false)) return false;
    for(size_t id=0;id<launches.size();++id) {
        if(skip==id) continue;
        const auto& b=launchAt(id);
        if(!launches[id].distant && !launches[id].waitingForBerth && b.layout &&
           std::hypot(b.x+boatDatumX()-p.x,b.y-p.y)<5) return false;
    }
    for(size_t id=0;id<fleet.size();++id)
        if(auto t=truckLocal(id);t && std::hypot(t->x-p.x,t->y-p.y)<6) return false;
    return waterDepthAt(meters(p.x,p.y,0))>.45f;
}

bool EngineScene::spawnBoat(Vector3 eye,float heading,const std::filesystem::path& drawing) {
    if(!canSpawnBoat(eye,heading)) return false;
    auto b=std::make_unique<Launch>();
    try { b->install(drawing); }
    catch(const std::exception& e) { std::cerr<<"Cannot launch boat: "<<e.what()<<'\n'; return false; }
    b->x=eye.x/unitsPerMeter-boatDatumX();
    b->y=eye.y/unitsPerMeter;
    b->heading=heading;
    b->dockPoint=launchAt(0).dockPoint;
    b->water.setDepth(waterDepthAt(eye));
    const Vector2 spawn{b->x,b->y};
    launches.push_back({std::move(b),{},spawn,heading,sailingFrame});
    takeControl(FlightTarget::boat,launches.size()-1);
    return true;
}

bool EngineScene::recoverBoat() {
    if(!boat.aboard || remoteFlight() || planetOverview) return false;
    const auto& slot=launches[activeLaunch];
    const float heading=slot.spawnHeading;
    const auto& frame=slot.spawnFrame ? *slot.spawnFrame : planetWorld.localFrame();
    const auto& origin=frame.origin();
    const bool rebase=bool(sailingFrame)!=bool(slot.spawnFrame) ||
        origin.latitude_deg!=terrainFrame().origin().latitude_deg ||
        origin.longitude_deg!=terrainFrame().origin().longitude_deg;
    const Vector2 home{boatDatumX()+slot.spawn.x,slot.spawn.y};
    auto site=home;
    // Another launch may now occupy the berth. Prefer the original
    // location; search nearby open water before changing any tow state.
    if(!rebase && mappedWater(home.x,home.y).has_value() && !launchSiteClear(home,heading,activeLaunch)) {
        bool found=false;
        for(int ring=1;ring<=16 && !found;++ring) for(int j=0;j<16;++j) {
            const float a=j*tau/16;
            site={home.x+2*ring*std::cos(a),home.y+2*ring*std::sin(a)};
            if(!sailingFrame && hall.rampFootprint(site.x,site.y,2.5f)) continue;
            if(launchSiteClear(site,heading,activeLaunch)) { found=true; break; }
        }
        if(!found) return false;
    }
    if(boat.tow) releaseLine(boat.tow->source);
    releaseLine({Kind::boat,activeLaunch});
    fishing.stow();
    boat.moor();
    if(rebase) setSailingFrame(slot.spawnFrame);
    boat.x=site.x-boatDatumX();
    boat.y=site.y;
    boat.heading=heading;
    boat.tilt=.14f;
    boat.board();
    boatExhaustLines.clear();
    boatExhaustTime=boat.time;
    wakeRect={};
    barrierCenter.reset();
    observer=boatPosition();
    selectedTerrain=~std::uint64_t{};
    waitingForMap=!mappedWater(site.x,site.y).has_value();
    if(!waitingForMap) {
        boat.water.setDepth(waterDepthAt(observer));
        updateLaunchCurrent();
    }
    return true;
}

static std::optional<float> pickSurface(Vector3 eye,Vector3 direction,std::span<const EngineSceneVertex> vertices);

std::optional<float> EngineScene::pickBoat(Vector3 eye, Vector3 direction) const {
    if(boat.aboard || truck.driving) return {};
    const auto hit=pickLaunchTarget(eye,direction);
    return hit ? std::optional{hit->distance} : std::nullopt;
}

std::optional<EngineScene::FlightHit> EngineScene::pickLaunchTarget(Vector3 eye,Vector3 direction) const {
    std::optional<FlightHit> closest;
    for(const auto& draw:boatDraws) {
        std::optional<float> hit;
        if(draw.cardCentre) {
            const auto back=MatrixRotateZ(-draw.heading);
            const auto& src=captures[boatCard-hangarCard];
            if(src) hit=pickSurface(Vector3Transform(Vector3Subtract(eye,*draw.cardCentre),back),
                                    Vector3Transform(direction,back),src->mesh);
        } else if(draw.first<draw.end) hit=pickMesh(eye,direction,draw.first,draw.end);
        if(hit && (!closest || *hit<closest->distance)) closest=FlightHit{FlightTarget::boat,*hit,draw.id};
    }
    return closest;
}

std::optional<float> EngineScene::pickTruck(Vector3 eye, Vector3 direction) const {
    if(boat.aboard || truck.driving) return {};
    const auto hit=pickTruckTarget(eye,direction);
    return hit ? std::optional{hit->distance} : std::nullopt;
}

std::optional<EngineScene::FlightHit> EngineScene::pickOtherVehicle(Vector3 eye,Vector3 direction) const {
    auto hit=pickTruckTarget(eye,direction);
    if(hit && truck.driving && isActiveTruck(hit->truckId)) hit.reset();
    const auto launch=pickLaunchTarget(eye,direction);
    if(launch && !(boat.aboard && isActiveLaunch(launch->truckId)) &&
       (!hit || launch->distance<hit->distance)) hit=launch;
    return hit;
}

std::optional<EngineScene::FlightHit> EngineScene::pickFlightTarget(Vector3 eye,Vector3 direction) const {
    if(planetOverview) return {};
    auto closest=pickTruckTarget(eye,direction);
    if(remoteFlight()) return closest;
    const auto test=[&](FlightTarget target,size_t first,size_t end) {
        const auto hit=pickMesh(eye,direction,first,end);
        if(hit && (!closest || *hit<closest->distance)) closest=FlightHit{target,*hit};
    };
    if(auto hit=pickLaunchTarget(eye,direction);hit && (!closest || hit->distance<closest->distance)) closest=hit;
    // The stand and lamp precede the vehicles; the hall and propeller
    // follow them. Use the actual meshes so open doors remain clickable through.
    test(FlightTarget::hangar,0,boatStart);
    test(FlightTarget::hangar,hangarStart,meshVertexCount);
    // Test the same captured geometry even when only the card is drawn.
    if(!batches[hangarCard].empty() && captures[0]) {
        const auto& item=batches[hangarCard].front();
        const auto p=item.positionAngle;
        const auto back=MatrixRotateZ(-p.w);
        const auto& src=captures[0];
        const auto hit=pickSurface(Vector3Transform(Vector3Subtract(eye,{p.x,p.y,p.z}),back),
                                   Vector3Transform(direction,back),src->mesh);
        if(hit && (!closest || *hit<closest->distance))
            closest=FlightHit{FlightTarget::hangar,*hit};
    }
    if(auto hit=pickTrailer(eye,direction);hit && (!closest || hit->distance<closest->distance)) {
        auto owner=trailers.at(hit->id).tractor;
        if(!owner) return {};
        return FlightHit{FlightTarget::truck,hit->distance,*owner};
    }
    return closest;
}

void EngineScene::takeControl(FlightTarget target,size_t id) {
    if(target==FlightTarget::boat) {
        if(id==0) prepareHangarLaunch();
        if(id>=launches.size() || launches[id].waitingForBerth) return;
    }
    // A click is not a request to recover either vehicle to its home berth.
    switchTruck(target==FlightTarget::truck ? id : 0);
    barrierCenter.reset();
    if(truck.driving && target!=FlightTarget::truck) leaveTruck();
    if(boat.aboard && (target!=FlightTarget::boat || id!=activeLaunch)) {
        boat.leave();
        fishing.stow();
    }
    if(target==FlightTarget::boat && !boat.aboard) {
        switchLaunch(id);
        boat.board();
    }
    if(target==FlightTarget::truck) truck.board();
}

std::optional<float> EngineScene::pickMesh(Vector3 eye,Vector3 direction,size_t first,size_t end) const {
    return pickSurface(eye,direction,std::span(vertices).subspan(first,end-first));
}

static std::optional<float> pickSurface(Vector3 eye,Vector3 direction,std::span<const EngineSceneVertex> vertices) {
    // Ray/triangle intersection on click only. Empty space under the awning
    // and around the mast must not behave like an invisible boarding panel.
    const auto distance = [&](std::size_t i) {
        const auto a = vertices[i].position;
        const auto ab = Vector3Subtract(vertices[i+1].position, a);
        const auto ac = Vector3Subtract(vertices[i+2].position, a);
        const auto p = Vector3CrossProduct(direction, ac);
        const float det = Vector3DotProduct(ab, p);
        if (std::abs(det) < 1e-8f) return 0.f;
        const auto s = Vector3Subtract(eye, a);
        const float u = Vector3DotProduct(s, p) / det;
        if (u < 0 || u > 1) return 0.f;
        const auto q = Vector3CrossProduct(s, ab);
        const float v = Vector3DotProduct(direction, q) / det;
        return v >= 0 && u+v <= 1 ? Vector3DotProduct(ac, q) / det : 0.f;
    };
    float nearest = std::numeric_limits<float>::infinity();
    for (size_t i=0;i<vertices.size();i+=3) {
        const float t = distance(i);
        if (t > 0) nearest = std::min(nearest,t);
    }
    if (!std::isfinite(nearest)) return {};
    // The boat is a boarding target, not a visibility test.  The streamed
    // terrain and slipway may intersect
    // this ray before the boat even when the boat is clearly visible on
    // screen.  Rejecting those triangles made the boat impossible to click
    // from common camera angles.
    return nearest;
}

void EngineScene::buildFishingBoat(Mesh& mesh,const Launch& vessel) {
    const auto first = mesh.size();
    const auto place = [&](size_t start, Matrix rotation, Vector3 shift) {
        for (auto k=start; k<mesh.size(); ++k) {
            auto& v=mesh[k];
            v.position=Vector3Add(Vector3Transform(v.position,rotation),shift);
            v.normal=Vector3Transform(v.normal,rotation);
        }
    };
    static const auto& model=fbx::asset("launch");
    model.append(mesh,"Hull");
    model.append(mesh,"Deck");
    const auto flag=mesh.size();
    model.append(mesh,"Pennant");
    for(size_t i=flag;i<mesh.size();i+=3) {
        for(auto j=i;j<i+3;++j) {
            mesh[j].position.y+=mesh[j].part*.10f*std::sin(vessel.time*5)*unitsPerMeter;
            mesh[j].part=0;
        }
        const auto a=mesh[i].position;
        const auto n=Vector3Normalize(Vector3CrossProduct(Vector3Subtract(mesh[i+1].position,a),
                                                         Vector3Subtract(mesh[i+2].position,a)));
        for(auto j=i;j<i+3;++j) mesh[j].normal=n;
    }
    constexpr std::array<float,3> top{.12f,0,1.61f},bottom{.12f,0,1.44f};
    const auto lensStart=mesh.size();
    model.append(mesh,vessel.lantern ? "LanternLit" : "Lantern");
    const auto lensEnd=mesh.size();
    model.append(mesh,"Fairleads");
    using Rig=workshop::BoatRig;
    const auto drum=mesh.size();
    buildDrum(mesh,vessel.rig.winch);
    for(size_t i=drum;i<mesh.size();++i) {
        auto& p=mesh[i].position;
        const auto r=Rig::roller,d=Winch::fairlead;
        p=meters(r.x+.5f*(p.x-d.x),r.y+.5f*p.y,r.z+.5f*(p.z-d.z));
    }

    const auto pose=vessel.rotation();
    const auto origin=boatPosition(vessel);

    // Keep the source on the rocking launch, but the cube axes fixed in
    // world space. A small overlap leaves room for filtered taps at seams.
    const auto centre=Vector3Add(origin,Vector3Transform(Vector3Lerp(toScene(top),toScene(bottom),.5f),pose));
    const float distance=Vector3Distance(observer,centre)/unitsPerMeter;
    if(&mesh==&vertices && vessel.lantern && distance<Lighting::lanternDistance_m) {
        const float fade=Lighting::rangeFade(distance,Lighting::lanternDistance_m);
        const auto color=Vector3Scale({1.f,.55f,.19f},1.7f*fade);
        constexpr Vector3 axes[]={{1,0,0},{-1,0,0},{0,1,0},{0,-1,0},{0,0,1},{0,0,-1}};
        VehicleLights rig{centre,8*unitsPerMeter,true,6};
        rig.shadowStrength=Lighting::rangeFade(distance,Lighting::lanternShadow_m);
        if(!rig.shadowStrength) rig.count=1; // Just the point source, no cube faces.
        for(size_t i=0;i<rig.count;++i) {
            const Vector3 up=i<4 ? Vector3{0,0,1} : Vector3{0,1,0};
            // Start beyond the luminous glass and its end fittings so the
            // lantern cannot occlude its own light, even when heeled.
            rig.faces[i]={centre,axes[i],up,color,rig.radius,46*DEG2RAD,false,{},.15f};
        }
        lighting.addVehicle(rig);
    }

    // At this distance the engine is only a few pixels across.
    // Keep the hull, rigging and motor silhouette, not the internal fittings.
    if(captures[boatCard-hangarCard] && Vector3Distance(observer,origin)>125*unitsPerMeter) {
        model.append(mesh,"DistantMotor");
        place(first,pose,origin);
        return;
    }

    // Gimbal and long-tail drive. The XML casting, fins, intake and expansion
    // chamber use exactly the same mesh path as the bench engine.
    model.append(mesh,"Gimbal");
    const auto motorStart=mesh.size();
    shellParts(mesh,*vessel.layout);
    Mesh glass;
    auto pipes=vessel.layout->pipes;
    auto fuel=fuelSupplyRoutes(*vessel.layout);
    pipe_mesh::seatAll(pipes,fuel,vessel.rotor);
    // The expansion chamber feeds a hose, not an open rim on the motor.
    exteriorParts(mesh,glass,vessel.rotor,{},Groups{},false,pipes);
    serviceParts(mesh,glass,vessel.rotor,{},{},0,false,Groups{},pipes);
    if(fuel) {
        routeTube(mesh,fuel->mechanical,1,steel);
        if (fuel->boost) routeTube(mesh,*fuel->boost,1,steel);
        routeTube(mesh,fuel->delivery,1,steel);
    }
    model.append(mesh,"Tank");
    recoilStarter(mesh,vessel.pull/vessel.pullDuration);
    model.append(mesh,"Tiller");
    stretch(mesh,model.require("Shaft"),meters(.085f,0,0),meters(vessel.shaft-.018f,0,0));
    for(float x:{.11f,.5f*vessel.shaft,vessel.shaft-.075f})
        model.append(mesh,"Collar",meters(x,0,0));
    const auto screw=mesh.size();
    buildPropeller(vessel.rotor,mesh);
    place(screw,MatrixRotateX(vessel.spin),{});
    const auto motor=vessel.motorRotation();
    const auto pivot=vessel.motorPosition();
    place(motorStart,motor,Vector3Scale(pivot,unitsPerMeter));

    // Bridge the moving engine and the fixed stern fitting in hull space.
    // Start tangent to the XML stub, then bend down below the tiller.
    const auto outlets=exhaustOutlets(vessel.rotor);
    for(size_t i=0;i<outlets.size();++i) {
        const auto& outlet=outlets[i];
        const auto pipe=launchTailpipe(outlet,i);
        const auto [x,y,z]=pipe.rim;
        const auto& end=pipes[outlet.route].path_m.back();
        const auto stub=Vector3Add(pivot,Vector3Transform({end[0],end[1],end[2]},motor));
        const auto bend=Vector3Add(stub,Vector3Scale(Vector3Transform(outlet.axis,motor),.06f));
        constexpr float socket=-1.89f;
        PipeRoute<float> hose;
        hose.path_m={{stub.x,stub.y,stub.z},{bend.x,bend.y,bend.z},
                     {bend.x,bend.y,z},{-1.67f,y,z},{socket,y,z}};
        hose.diameter_m=2*pipe.radius;
        hose.diameters_m={2*outlet.radius/unitsPerMeter};
        routeTube(mesh,hose,1,dark,false);

        const float r=pipe.radius*unitsPerMeter;
        const auto rim=meters(x,y,z);
        tube(mesh,meters(socket,y,z),rim,r,r,steel,false,16,.13f*r);
        tube(mesh,meters(-1.99f,y,z),meters(-2.02f,y,z),1.9f*r,1.9f*r,brass,false,16,.91f*r);
        tube(mesh,meters(x+.04f,y,z),meters(x+.039f,y,z),.87f*r,.87f*r,{.016f,.011f,.009f,0});
    }

    if(!captures[boatCard-hangarCard]) {
        const auto unlit=model.require("Lantern").front().material;
        std::vector<Vector4> saved;
        for(auto i=lensStart;i<lensEnd;++i) {
            saved.push_back(mesh[i].material);
            mesh[i].material={unlit.x,unlit.y,unlit.z,-18};
        }
        capture(boatCard,std::span(mesh).subspan(first));
        for(auto i=lensStart;i<lensEnd;++i) mesh[i].material=saved[i-lensStart];
    }
    // Keep moving equipment out of the cached distant boat silhouette.
    if(vessel.rowing.visible) for(float side:{-1.f,1.f}) {
        const auto oar=vessel.rowing.pose(side,vessel.steer);
        const auto x=oar.axis,y=oar.width,z=Vector3Scale(oar.normal,side);
        const Matrix turn{x.x,y.x,z.x,0, x.y,y.y,z.y,0, x.z,y.z,z.z,0, 0,0,0,1};
        model.append(mesh,side>0 ? "OarLeft" : "OarRight",Vector3Scale(oar.pin,unitsPerMeter),turn);
    }
    if(&vessel==&boat) fishingGear(mesh,fishing,vessel);
    place(first,pose,origin);
}

// Replace just the moving solver footprint on the mapped surface.
// Its normal attribute carries the terrain atlas UV for shoreline clipping.
void EngineScene::buildWake(Mesh& mesh,const workshop::CanalWater& patch,float datumX) {
    using Water=workshop::CanalWater;
    constexpr float size=(Water::side-1)*Water::dx;
    const float x0=datumX+patch.left(),y0=patch.bottom();
    const auto first=mesh.size();
    wakeRect={x0,y0,x0+size,y0+size};
    constexpr int n=Water::side;
    constexpr float radius=.5f*size;
    const auto smooth=[](float t) {
        t=std::clamp(t,0.f,1.f);
        return t*t*(3-2*t);
    };
    // Render only: the separable [1 2 1]/4 filter cancels alternating
    // columns/rows without diffusing momentum in the hull solver.
    wakeGrid.fill(0);
    std::array<float,n*n> foam{};
    for(int j=1;j<n-1;++j) for(int i=1;i<n-1;++i) {
        const float r=std::hypot(i*Water::dx-radius,j*Water::dx-radius);
        // Keep the entire cubic support inside the circular patch.
        const float fade=smooth((radius-3*Water::dx-r)/1.5f);
        if(fade==0) continue;
        Water::Cell w{};
        for(int y=-1;y<=1;++y) for(int x=-1;x<=1;++x) {
            const auto v=patch.disturbanceCell(i+x,j+y);
            const float weight=(x ? .25f : .5f)*(y ? .25f : .5f);
            w.u+=weight*v.u;
            w.v+=weight*v.v;
            w.height+=weight*v.height;
        }
        const float flow=fade*std::hypot(w.u,w.v);
        wakeGrid[j*n+i]=fade*w.height;
        foam[j*n+i]=smooth((flow-.27f)/.38f)*smooth((fade*w.height+.035f*flow-.018f)/.038f);
    }

    // Value and negative gradient of the same cubic B-spline used by
    // xray_glass.frag, at integer knots. Reuse these slopes at distance.
    const auto knot=[&](int i,int j) -> Vector3 {
        if(i==0 || j==0 || i==n-1 || j==n-1) return {};
        const auto* p=&wakeGrid[j*n+i];
        const auto row=[&](int k){return (p[k-1]+4*p[k]+p[k+1])/6;};
        const auto col=[&](int k){return (p[k-n]+4*p[k]+p[k+n])/6;};
        const float a=row(-n),b=row(n);
        return {(col(-1)-col(1))/(2*Water::dx),(a-b)/(2*Water::dx),(a+4*row(0)+b)/6};
    };
    std::array<EngineSceneVertex,Water::side> row{};
    for(int j=0;j<Water::side;++j) {
        EngineSceneVertex previous{};
        for(int i=0;i<Water::side;++i) {
            Vector3 p=meters(x0+i*Water::dx,y0+j*Water::dx,0);
            // Interpolate the same unwrapped atlas coordinates and diagonal
            // as the terrain triangles, including on a tile boundary.
            const float x=terrainIndex(p.x-gridCenter.x);
            const float y=terrainIndex(p.y-gridCenter.y);
            if(x<0 || y<0 || x>=terrainCells || y>=terrainCells) {
                mesh.resize(first);
                wakeRect={};
                return;
            }
            const auto* cell=&terrainVertices()[6*(int(y)*terrainCells+int(x))];
            float tx=x-int(x),ty=y-int(y);
            const auto interpolate=[&](float a,float b,float c,float d) {
                return tx>ty ? a+tx*(b-a)+ty*(c-b) : a+ty*(d-a)+tx*(c-d);
            };
            auto a=cell[0].material,b=cell[1].material,c=cell[2].material,d=cell[5].material;
            const Vector3 uv{interpolate(a.x,b.x,c.x,d.x),interpolate(a.y,b.y,c.y,d.y),
                             -8-interpolate(a.w,b.w,c.w,d.w)};
            const auto wake=knot(i,j);
            const float swell=patch.surfaceCell(i,j).height-patch.disturbanceCell(i,j).height;
            const float fade=smooth((radius-std::hypot(i*Water::dx-radius,j*Water::dx-radius))/1.5f);
            const float ground=interpolate(cell[0].position.z,cell[1].position.z,cell[2].position.z,cell[5].position.z);
            const auto plane=waterPlane(x,y);
            p.z=(plane ? *plane : nativeTerrain ? nativeTerrain->surface(p.x,p.y).value_or(ground) : ground)
                +unitsPerMeter*(wake.z+fade*swell);
            const EngineSceneVertex point{p,uv,{wake.x,wake.y,foam[j*n+i],-5}};
            if (i && j)
                mesh.insert(mesh.end(),{previous,row[i],point,previous,point,row[i-1]});
            previous=row[i];
            row[i]=point;
        }
    }
}
