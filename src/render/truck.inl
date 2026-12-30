Vector3 EngineScene::truckPosition() const {
    return meters(truck.x,truck.y,truck.body.z);
}

namespace {
bool routeAt(const world::MapTile& tile,Vector2 p,float clearance,bool* onRoute,float bank,bool meshRoads) {
    using Routes=world::mvt::Routes;
    using Tile=world::MapTile;
    const auto& data=tile.transport;
    const int x=std::clamp(int(p.x),0,Tile::side-1),y=std::clamp(int(p.y),0,Tile::side-1);
    // Grass-clearance queries only need routes. Tire contacts also use
    // the same dry concrete code as the terrain shader, unless overridden
    // by a mapped soft track.
    bool paved=clearance==0 && tile.concreteAt(x,y);
    if(data.empty()) return paved;
    auto mask=data[Routes::header-1];
    unsigned cell=y*Tile::side+x;
    if(mask && ((data[mask+cell/16]>>(2*(cell%16)))&3)) {
        if(onRoute) *onRoute=true;
        return true;
    }
    unsigned bin=data[(y/4)*Tile::bins+x/4];
    float scale=std::bit_cast<float>(data[Routes::header-2]);
    // The map's metres/pixel is measured eastward. On WGS-84, one
    // Mercator pixel north is M/N times as long (also in transportation).
    const float relative=std::ldexp(scale/9.55462854f,tile.key.zoom-13);
    const float north=1-.00669438f*relative*relative;
    for(unsigned i=0;i<(bin&255);++i) {
        unsigned at=data[(bin>>8)+i],flags=data[at+2];
        if(meshRoads && !(flags&(256|Routes::taxi|Routes::runway))) continue;
        const bool soft=(flags&(256|Routes::soft))!=0;
        if(!onRoute && clearance==0 && soft && !paved) continue;
        auto a=Routes::unpack(data[at]),b=Routes::unpack(data[at+1]);
        Vector2 d{b.x-a.x,b.y-a.y},q{p.x-a.x,p.y-a.y};
        const bool air=flags&(Routes::taxi|Routes::runway);
        if(!air) { q.y*=north; d.y*=north; }
        float t=std::clamp(Vector2DotProduct(q,d)/std::max(.0001f,Vector2LengthSqr(d)),0.f,1.f);
        // Width is measured across the tilted surface, not its map projection.
        const float radius=.5f*(flags&255);
        const float width=air || bank==0 ? radius : terrain::RoadGrade::Bank{0,bank,radius}.projected();
        if(Vector2Distance(q,Vector2Scale(d,t))*scale<=width+clearance) {
            if(onRoute) *onRoute=true;
            if(clearance>0 || !soft) return true;
            paved=false;
        }
    }
    return paved;
}
}


Car::Ground EngineScene::truckSurface(float x,float y) const {
    return truckSurface(x,y,truck.body.z);
}

Car::Ground EngineScene::truckSurface(float x,float y,float chassisZ) const {
    using Ground=Car::Ground;
    const bool local=hangarReady && !remoteFlight() && !sailingFrame;
    if(local && hall.inside(x,y)) return {.height=hall.floor_m,.paved=true};
    const auto pos=meters(x,y,0);
    float crossSlope=0;
    const float h=groundHeight(pos,&crossSlope)/unitsPerMeter;
    const float rain=groundRain.film;
    if(presentingRoutes) {
        if(auto height=tyreHeight(x,y,chassisZ))
            return {.height=*height,.saturation=rain,.paved=true};
    }
    // The renderer shows the upper envelope of terrain and overlapping
    // panels. Follow that same envelope through bends and buried toes.
    // Only reject an overhead deck, not one a falling truck can land on.
    const auto street=presentingRoutes ? std::nullopt : streets.contact({x,y},unitsPerMeter);
    float support=street ? std::max(solidHeightAt(pos)/unitsPerMeter,street->height) : h;
    bool onDeck=false;
    if(!presentingRoutes) for(const auto& deck:truckDecks) {
        const auto top=deck.height({x,y});
        if(top && *top<=chassisZ+1.2f && *top>=support) {
            support=*top;
            onDeck=true;
        }
    }
    const float railTop=presentingRoutes ? support : tracks.support({x,y},support,chassisZ+1.2f,Tire::outerRadius_m);
    if(onDeck || railTop>support) return {.height=railTop,.saturation=rain,.paved=true,
                                         .finish=railTop>support ? Ground::rail : Ground::standard};
    auto geo=locationAt(pos);
    bool mapped=false,onRoute=false,vegetated=false;
    const auto pavement=[&](const world::MapWindow& maps,int zoom) {
        auto key=world::tileFor(geo,zoom);
        const auto& tile=maps[world::MapTile::slot(key)];
        if(!tile || tile->key!=key) return false;
        const auto uv=world::tileUv(key,geo);
        using Tile=world::MapTile;
        const Vector2 p{float(uv[0]*Tile::side),float(uv[1]*Tile::side)};
        if(zoom==13) {
            mapped=true;
            if(!tile->cover.empty()) {
                const auto cover=tile->cover[std::clamp(int(p.y),0,Tile::side-1)*Tile::side+
                                             std::clamp(int(p.x),0,Tile::side-1)];
                vegetated=cover==Tile::grass || cover==Tile::trees;
            }
        }
        const auto patch=streets.patch;
        const bool meshRoads=!presentingRoutes && patch.w>0 && Vector3DistanceSqr({pos.x,pos.y,h*unitsPerMeter},
            {patch.x,patch.y,patch.z})<patch.w*patch.w;
        return routeAt(*tile,p,0,&onRoute,crossSlope,meshRoads);
    };
    float bank;
    const float reference=bottomDepth(geo,bank);
    const auto water=waterColumn(pos,reference,h*unitsPerMeter,bank);
    if(local) {
        const auto deck=hall.rampHeight_m(x,y);
        if(deck && *deck>=water.floor()-.0001f)
            return {.height=*deck,.saturation=water.depth>0 ? 1.f : rain,.paved=true,
                    .waterDepth=water.depth,.nearWater=water.depth>0};
    }
    if(reference>0 || water.depth>0)
        return {water.floor(),1,false,false,water.depth,water.depth>0,1};
    const bool near=bank>=-20;
    if(street && street->material==roads::asphalt)
        return {.height=support,.saturation=rain,.paved=true,.nearWater=near};
    if(street && street->material==roads::shoulder)
        return {.height=support,.saturation=rain,.nearWater=near,.gravel=1};
    if(street) {
        const auto wet=Mud::moisture(x,y,groundRain.soil);
        return {support,wet.saturation,false,false,0,near,0,wet.puddleDepth};
    }
    const bool paved=pavement(mapWindow,13) || pavement(buildingWindow,14);
    const float gravel=onRoute ? 0.f : Mud::gravelFraction(bank);
    const float damp=gravel>0 ? std::max(rain,std::clamp((bank+8.f)/8.f,0.f,1.f)) : rain;
    if(paved || gravel==1) return {h,damp,paved && gravel<1,false,0,near,gravel,0,
                                   paved && !onRoute ? Ground::concrete : Ground::standard};
    const float bump=mapped && !onRoute ? Mud::roughness(x,y)*(1-gravel) : 0.f;
    const auto wet=Mud::moisture(x,y,groundRain.soil);
    return {h+bump,std::lerp(wet.saturation,damp,gravel),false,false,0,near,gravel,wet.puddleDepth,
            vegetated && !onRoute ? Ground::grass : Ground::standard};
}

namespace {
Matrix truckAttitude(const Car& t) {
    const auto tilt=MatrixMultiply(MatrixRotateX(t.body.roll),MatrixRotateY(-t.body.pitch));
    return MatrixMultiply(tilt,MatrixRotateZ(t.heading));
}
Vector3 tailpipeRim(const Car& t,size_t bank) {
    if(!t.hasWinch()) return {t.exhaustX(),bank ? .224f : .184f,.24f};
    return {Car::pipeEnd,bank ? .486f : -.486f,.506f};
}
constexpr float tailpipeRadius=.031f;
}

Car::WaterEnvironment EngineScene::truckWater() {
    return {boat.water,boatDatumX(),
        [this](float x,float y){return mappedCoverage(x,y).value_or(0.f);},
        [this](float x,float y){return terrainHeightAt(meters(x,y,0))/unitsPerMeter;},
        [this](float x,float y){return currentAt(x,y);}};
}

void EngineScene::advanceTruck(float seconds,Car::Controls keys) {
    if(!truck.driving || !truckInFrame() || !vehicleGroundReady(activeTruck)) return;
    advanceTraffic(seconds,observer,true,keys);
}

void EngineScene::stepTruck(size_t id,float seconds,Car::Controls keys) {
    auto& t=truckAt(id);
    const auto surface=[&](float x,float y){return truckSurface(x,y,t.body.z);};
    if(!t.driving && id) {
        const auto p=truckLocal(id);
        if(!p) return;
        // Rebase once on returning to this truck's map, not every frame.
        const float dx=p->x-t.x,dy=p->y-t.y,beforeZ=t.body.z;
        if(std::hypot(dx,dy)>.01f) {
            t.x=p->x;
            t.y=p->y;
            if(t.water) t.water->translate(dx,dy);
            if(t.parkedClearance) t.translateGround(surface(t.x,t.y).height+*t.parkedClearance-t.body.z);
            t.winch.translate({dx,dy,t.body.z-beforeZ});
        }
    }
    refreshBarriers({t.x,t.y},false);
    const auto air=weather.valid ? weather.atmosphere() : Atmosphere{};
    const auto water=truckWater();
    const float before=t.time;
    const auto target=t.winch.target;
    Car::Tow tow;
    const bool paired=Winch::vehicle(target.kind);
    if(paired) tow.end=winchEndpoint(target);
    t.advance(seconds,keys,surface,air,&water,barriers,tracks.nearby({t.x,t.y}),paired ? &tow : nullptr);
    waterSpray[1].collect(t.splashes);
    if(paired && tow.elapsed>0 && inbound(target)) inbound(target)->worldForce=tow.impulse*(1/tow.elapsed);
    if(target.kind!=Kind::none) finishLine(t.winch,target);
    if(!t.driving) rememberParkedTruck(id);
    shakeTree(t.vegetationImpact);
    if(id==activeTruck && t.time>before) advanceTruckExhaust(t.time-before);
}

void EngineScene::rememberParkedTruck(size_t id) {
    auto& t=truckAt(id);
    t.parkedClearance=t.body.z-truckSurface(t.x,t.y,t.body.z).height;
    if(id) fleet[id].site=locationAt(meters(t.x,t.y,t.body.z));
    fleet[id].mesh.clear();
}

Matrix EngineScene::ShadowBeam::shadowMatrix(bool relative) const {
    const Vector3 origin=relative ? Vector3{} : position;
    const auto view=MatrixLookAt(origin,Vector3Add(origin,axis),up);
    const auto projection=MatrixPerspective(2*halfAngle,1.,near_m*unitsPerMeter,reach);
    return MatrixMultiply(view,projection);
}

#include "render/truck_coachwork.inl"
#include "render/passenger.inl"
#include "render/winch_drum.inl"

static Vector3 lensTint(Car::Lamp kind) {
    if(kind==Car::Lamp::head) return {1,.81f,.49f};
    if(kind==Car::Lamp::reverse) return {1,.90f,.71f};
    return {1,.023f,.009f};
}

static EngineScene::VehicleLights carLights(Vector3 center,Matrix attitude,std::span<const Car::Bulb> bulbs,
                                            float shadowStrength) {
    EngineScene::VehicleLights rig{center};
    for(const auto& bulb:bulbs) {
        if(bulb.light<.003f) continue;
        const bool front=bulb.kind==Car::Lamp::head;
        const bool reverse=bulb.kind==Car::Lamp::reverse;
        const bool tail=bulb.kind==Car::Lamp::tail;
        const Vector3 outward{front?1.f:-1.f,0,0};
        const auto axis=Vector3Normalize(Vector3Add(outward,{0,0,front?-.085f:reverse?-.25f:-.12f}));
        const Vector3 lens{bulb.lens[0],bulb.lens[1],bulb.lens[2]};
        const auto origin=Vector3Add(lens,Vector3Scale(outward,.025f));
        const float intensity=front?6.f:reverse?2.45f:tail?.38f:1.75f;
        const float reach=(front?48.f:reverse?12.f:tail?4.f:7.f)*unitsPerMeter;
        rig.radius=std::max(rig.radius,reach+Vector3Length(origin)*unitsPerMeter);
        rig.faces[rig.count++]={
            Vector3Add(rig.center,Vector3Scale(Vector3Transform(origin,attitude),unitsPerMeter)),
            Vector3Transform(axis,attitude),Vector3Transform({0,0,1},attitude),
            Vector3Scale(lensTint(bulb.kind),intensity*bulb.light),reach,
            (front?29.f:reverse?50.f:65.f)*DEG2RAD,front,{}};
    }
    rig.shadowStrength=shadowStrength;
    return rig;
}

void EngineScene::collectTruckLights(const Car& t,float shadowStrength) {
    lighting.addVehicle(carLights(meters(t.x,t.y,t.body.z),truckAttitude(t),t.bulbs,shadowStrength));
}

void EngineScene::buildTruck(Mesh& mesh,const Car& t,Mesh& panes,bool portrait) {
    const auto& b=t.body;
    constexpr auto paint=Coachwork::green,trim=Coachwork::brass,iron=Coachwork::iron;
    constexpr Vector4 earth{.225f,.119f,.058f,0};
    // Suspension coordinates are chassis-local, including while inverted.
    const auto attitude=truckAttitude(t);
    auto place=[&](size_t first,Matrix turn,Vector3 position) {
        for(size_t i=first;i<mesh.size();++i) {
            auto& v=mesh[i];
            v.position=Vector3Scale(Vector3Add(Vector3Transform(v.position,turn),position),unitsPerMeter);
            v.normal=Vector3Transform(v.normal,turn);
        }
    };
    auto bar=[&](Vector3 a,Vector3 d,float r,Vector4 color,int sides=8) {
        tube(mesh,a,d,r,r,color,true,sides);
    };
    const size_t start=mesh.size();
    const auto& coach=[&]() -> const Coachwork& {
        if(t.hasWinch()) { static const Coachwork truckBody; return truckBody; }
        return Passenger::stock(t.livery.model);
    }();
    mesh.insert(mesh.end(),coach.body.begin(),coach.body.end());
    if(!t.hasWinch() || t.livery.body || t.livery.wings!=1) Passenger::paint(mesh,start,t);
    if(t.hasWinch()) {
        Coachwork::controls(mesh,t);
        buildDrum(mesh,t.winch);
    } else Passenger::controls(mesh,t);
    panes=coach.panes;
    for(auto& pane:panes) {
        pane.position=Vector3Scale(Vector3Add(Vector3Transform(pane.position,attitude),{t.x,t.y,b.z}),unitsPerMeter);
        pane.normal=Vector3Transform(pane.normal,attitude);
    }
    // A lens and its shadow camera use exactly the same sprung chassis pose.
    for(const auto& bulb:t.bulbs) {
        const bool front=bulb.kind==Car::Lamp::head;
        const bool reverse=bulb.kind==Car::Lamp::reverse;
        const bool tail=bulb.kind==Car::Lamp::tail;
        const Vector3 face{bulb.lens[0],bulb.lens[1],bulb.lens[2]};
        const Vector3 outward{front?1.f:-1.f,0,0};
        const Vector3 socket=Vector3Subtract(face,Vector3Scale(outward,.026f));
        if(t.hasWinch() && front) bar(Vector3Subtract(face,{.226f,0,0}),socket,.147f,iron,18);
        if(!t.hasWinch()) {
            const float size=front ? .099f : .036f;
            tube(mesh,Vector3Subtract(face,Vector3Scale(outward,front ? .16f : .07f)),socket,
                 size*.44f,size,iron,true,20);
            bar(socket,Vector3Subtract(face,Vector3Scale(outward,.012f)),size,Passenger::nickel,20);
        }
        const auto tint=lensTint(bulb.kind);
        const float glow=portrait ? 0.f : std::min(1.f,bulb.light*(tail?.24f:.82f));
        const auto glassColor=Vector3Scale(tint,((front||reverse)?.52f:.33f)+.67f*glow);
        bar(socket,face,t.hasWinch() ? (front?.123f:.059f) : (front?.086f:.032f),{glassColor.x,glassColor.y,glassColor.z,portrait && (front || tail) ? -18.f : glow},16);
    }
    // The intake, heads and manifolds ride on the engine solver's elastic pose.
    auto motor=[&](Vector3 v) {
        const auto& a=t.mount.orientation_rad;
        const auto& p=t.mount.position_m;
        return Vector3Add({t.motorX()+p[0],p[1],t.motorZ()+p[2]},
                          Vector3Transform(v,MatrixRotateXYZ({a[0],a[1],a[2]})));
    };
    // Keep the installed drawing's cylinder arrangement and collector routes
    // even in the simplified under-bonnet mesh.
    if(t.engine) {
        const auto layout=t.motorLayout;
        const auto point=[&](const LayoutPoint<float>& p){return motor({p[0],p[1],p[2]});};
        box(mesh,motor({}),{t.hasWinch() ? .36f : .18f,.118f,.11f},casting);
        for(const auto& c:layout->cylinders) {
            const auto rotation=MatrixRotateX(-c.bankAngle_rad);
            const float head=c.headDistance_m();
            box(mesh,point(c.point(.5f*head)),{.61f*c.bore_m,.105f,.5f*head},casting,rotation);
            box(mesh,point(c.point(head+.035f)),{.61f*c.bore_m,.095f,.035f},iron,rotation);
        }
        for(const auto& route:layout->pipes) {
            if(!isGasPipe(route.role) && route.role!=PipeRole::fuelSupply) continue;
            for(size_t j=1;j<route.path_m.size();++j)
                bar(point(route.path_m[j-1]),point(route.path_m[j]),
                    .25f*(route.outerDiameterAt_m(j-1)+route.outerDiameterAt_m(j)),steel);
        }
    }
    for(int i=0;i<2;++i) {
        auto port=t.collectors[i];
        Vector3 from=motor({port[0],port[1],port[2]});
        const auto rim=tailpipeRim(t,i);
        if(!t.hasWinch()) {
            const Vector3 joint{.45f,rim.y,rim.z};
            bar(from,joint,.016f,steel);
            bar(joint,rim,.016f,steel);
            if(i==0) bar({-.3f,.20f,.24f},{-.77f,.20f,.24f},.062f,iron);
            continue;
        }
        Vector3 elbow{.79f,rim.y,rim.z};
        bar(from,elbow,.035f,steel);
        bar(elbow,rim,tailpipeRadius,steel);
        bar({-.47f,elbow.y,elbow.z},{-1.23f,elbow.y,elbow.z},.093f,iron);
    }
    place(start,attitude,{t.x,t.y,b.z});

    for(int a=0;a<2;++a) {
        const auto& axle=t.axles[a];
        const float dx=t.axleX(a);
        const float z=axle.heightAt(0);
        auto first=mesh.size();
        const float span=axle.halfSpan();
        if(!t.hasWinch()) {
            bar({dx,span,axle.heightAt(span)},{dx,-span,axle.heightAt(-span)},.035f,iron);
            if(a) {
                bar({dx,.085f,z},{dx,-.085f,z},.095f,iron);
                bar({0,0,.32f},{dx,0,z},.026f,steel);
            }
            for(float sign:{-1.f,1.f}) for(float end:{-1.f,1.f}) for(int leaf=0;leaf<3;++leaf)
                bar({dx,sign*.29f,axle.heightAt(sign*.29f)-.047f+.011f*leaf},
                    {dx+end*(.35f-.05f*leaf),sign*.29f,.30f},.012f,iron);
        } else {
            bar({dx,span,axle.heightAt(span)},{dx,-span,axle.heightAt(-span)},.064f,iron);
            bar({dx,.14f,axle.heightAt(.14f)},{dx,-.14f,axle.heightAt(-.14f)},.161f,iron);
            bar({0,0,.68f},{dx,0,z},.046f,steel);
            for(int i=0;i<2;++i) {
                const float dy=i ? -.37f : .37f;
                const float seat=axle.lateral(i)*.76f;
                const Vector3 foot{dx,seat,std::min(.625f,axle.heightAt(seat))};
                for(float end:{-1.f,1.f})
                    bar(foot,{dx+end*.59f,dy,.68f},.034f,steel);
                const Vector3 eye{dx+.14f,dy,.64f};
                bar(eye,{dx+.14f,dy,.695f},.048f,iron);
                const float length=Vector3Distance(foot,eye);
                if(length>.005f) {
                    auto collar=Vector3Lerp(foot,eye,std::min(.72f,.30f/length));
                    bar(foot,collar,.047f,iron);
                    bar(collar,eye,.023f,steel);
                }
            }
        }
        place(first,attitude,{t.x,t.y,b.z});
        for(int i=0;i<2;++i) {
            const auto& w=axle.wheels[i];
            const auto& tire=w.tire;
            float side=i?-1.f:1.f;
            const auto p=t.hubPosition(a,i);
            const Vector3 centre{p.x,p.y,p.z};
            const auto [forward,axis,up]=axle.wheelFrame(i);
            const Matrix wheel{forward.x,axis.x,up.x,0,
                               forward.y,axis.y,up.y,0,
                               forward.z,axis.z,up.z,0,
                               0,0,0,1};
            const auto turn=MatrixMultiply(wheel,attitude);
            first=mesh.size();
            float mud=tire.mudDepth_m/Tire::treadDepth_m;
            Vector4 tread{.056f+.24f*mud,.053f+.114f*mud,.049f+.035f*mud,0};
            if(!t.hasWinch()) Passenger::wheel(mesh,t,w,side,tread);
            else {
                const float width=.11f+.16f*tire.compression;
                bar({0,-width,0},{0,width,0},.454f,tread,24);
                for(int j=0;j<20;++j) {
                    float angle=w.spin+tau*j/20;
                    box(mesh,{.461f*std::sin(angle),0,.461f*std::cos(angle)},
                        {.045f,width+.009f,.019f},j%3 || mud<.17f?tread:earth,MatrixRotateY(angle));
                }
                // Flatten after spin, before tipping the whole wheel onto
                // the axle plane. The contact patch must not rotate with the lugs.
                for(size_t j=first;j<mesh.size();++j)
                    mesh[j].position.z=std::max(-tire.radius(),mesh[j].position.z);
                bar({0,0,0},{0,side*(width+.012f),0},.261f,iron,18);
                bar({0,side*width,0},{0,side*(width+.035f),0},.212f,paint,18);
                bar({0,side*width,0},{0,side*(width+.095f),0},.095f,steel);
                for(int j=0;j<6;++j) {
                    float angle=w.spin+tau*j/6;
                    box(mesh,{.152f*std::cos(angle),side*(width+.041f),-.152f*std::sin(angle)},
                        {.017f,.012f,.017f},trim,MatrixRotateY(angle));
                }
            }
            place(first,turn,centre);
            if(t.driving && tire.normal>0 && tire.sink>.009f && tire.slip>.4f &&
               !(t.water && mappedWater(centre.x,centre.y).value_or(false))) {
                first=mesh.size();
                for(int j=0;j<6;++j) {
                    const float age=std::fmod(t.time+.079f*j,.47f);
                    float v=std::clamp(w.omega*.38f,-6.f,6.f);
                    const float h=age*(2.5f-4.9f*age);
                    box(mesh,{-age*v,side*(.14f+age*(j%3)*.52f),h-tire.radius()+tire.sink},
                        {.031f,.02f,.025f},earth,MatrixRotateY(age*22));
                }
                // Released mud falls vertically, not along the kingpin.
                place(first,MatrixRotateZ(t.heading+std::atan2(forward.y,forward.x)),centre);
            }
        }
    }
}

void EngineScene::advanceTruckExhaust(float dt) {
    // Keep released smoke in world metres. Only the rim and fresh jet
    // follow the suspension and steering, never the whole trail.
    const auto pose=truckAttitude(truck);
    const auto jet=Vector3Transform({-exhaustJet_m_s,0,0},pose);
    const Vector3 wind{weather.windEast_m_s,weather.windNorth_m_s,.8f};
    constexpr float spacing=.05f;
    constexpr size_t limit=160;
    for(size_t bank=0;bank<truckExhaustLines.size();++bank) {
        auto& line=truckExhaustLines[bank];
        const auto rim=Vector3Add({truck.x,truck.y,truck.body.z},Vector3Transform(tailpipeRim(truck,bank),pose));
        if(truck.water) {
            const auto bed=truckSurface(rim.x,rim.y);
            if(bed.waterDepth>0 && rim.z<bed.height+bed.waterDepth) {
                line={};
                continue;
            }
        }
        const auto& nozzle=line.nozzle_m;
        const auto delta=Vector3Subtract(rim,{nozzle[0],nozzle[1],nozzle[2]});
        // Never bridge a recovery or streamed terrain correction with smoke.
        if(Vector3LengthSqr(delta)>9) line={};
        const auto velocity=line.radius_m>0 ? Vector3Scale(delta,1/dt) : Vector3{};
        const auto relative=Vector3Subtract(wind,velocity);
        line.nozzle_m={rim.x,rim.y,rim.z};
        line.radius_m=truck.hasWinch() ? tailpipeRadius : .016f;
        const float fade=smokeFadeRate(Vector3Length(relative));
        const auto move=[&](SmokePuff& puff,Vector3 air,float step) {
            const float impulse=exhaustJetDecay_s*std::exp(-puff.age_s/exhaustJetDecay_s)*
                                (1-std::exp(-step/exhaustJetDecay_s));
            const auto shift=Vector3Add(Vector3Scale(air,step),Vector3Scale(jet,impulse));
            puff.position_m[0]+=shift.x;
            puff.position_m[1]+=shift.y;
            puff.position_m[2]+=shift.z;
            puff.age_s+=step;
            puff.fade_s+=step*fade;
        };
        auto& puffs=line.puffs;
        for(auto& puff:puffs) move(puff,wind,dt);
        while(!puffs.empty() && puffs.back().fade_s>=exhaustLife_s) puffs.pop_back();
        const float flow=truck.tailpipeFlow[bank];
        if(flow<.0001f) {
            line.travel_m=0;
            continue;
        }
        const float feed=std::max(1.f,Vector3Length(Vector3Add(relative,jet)));
        line.travel_m+=feed*dt;
        const int count=std::min(32,int(line.travel_m/spacing));
        line.travel_m=std::fmod(line.travel_m,spacing);
        if(!count) continue;
        if(puffs.size()+count>limit) puffs.resize(limit-count);
        const bool joined=puffs.empty() || puffs.front().age_s<dt+.1f;
        puffs.insert(puffs.begin(),count,SmokePuff{line.nozzle_m,0,true});
        puffs[count-1].joinedToOlder=joined;
        for(int i=0;i<count;++i) {
            puffs[i].density=std::clamp(flow*24.f,.08f,1.f);
            // Interpolate the moving rim over this frame's release times.
            move(puffs[i],relative,(line.travel_m+i*spacing)/feed);
        }
    }
}
