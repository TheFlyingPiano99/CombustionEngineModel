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
    const float rain=groundRain.film;
    if(presentingRoutes) {
        if(auto height=tyreHeight(x,y,chassisZ))
            return {.height=*height,.saturation=rain,.paved=true};
    }
    // The full suspension stencil can stay on the published pavement.
    // Only sample the fallback terrain when the tyre leaves that surface.
    const auto pos=meters(x,y,0);
    float crossSlope=0;
    const float h=groundHeight(pos,&crossSlope)/unitsPerMeter;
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
        return routeAt(*tile,p,0,&onRoute,crossSlope,false);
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

}

Car::WaterEnvironment EngineScene::truckWater() {
    return {boat.water,boatDatumX(),
        [this](float x,float y){return mappedCoverage(x,y).value_or(0.f);},
        [this](float x,float y){return terrainHeightAt(meters(x,y,0))/unitsPerMeter;},
        [this](float x,float y){return currentAt(x,y);}};
}

void EngineScene::advanceTruck(float seconds,Car::Controls keys) {
    if(!truck.driving || !truckInFrame() || !vehicleGroundReady(activeTruck)) return;
    if(crates.empty()) return advanceTraffic(seconds,observer,true,keys);
    for(float left=std::min(seconds,.065f);left>0;) {
        const float h=std::min(left,.008f);
        advanceTraffic(h,observer,true,keys);
        stepCargo(h);
        keys.shift=0;
        keys.stop=keys.toggleAssist=keys.park=keys.lamp=keys.range=keys.refuel=false;
        left-=h;
    }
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
            t.crane.translate({dx,dy,t.body.z-beforeZ});
            if(t.trailer) trailers.at(t.trailer).translate({dx,dy,t.body.z-beforeZ});
        }
    }
    refreshBarriers({t.x,t.y},false);
    const auto air=weather.valid ? weather.atmosphere() : Atmosphere{};
    const auto water=truckWater();
    const float before=t.time;
    const auto target=t.winch.target;
    Car::Tow tow;
    const bool paired=Winch::vehicle(target.kind);
    const bool moving=paired || target.kind==Kind::crate;
    if(moving) tow.end=winchEndpoint(target);
    auto* trailer=t.trailer?&trailers.at(t.trailer):nullptr;
    auto& hoist=t.crane;
    hoist.impulse={};
    if(!hoist.secured) {
        hoist.obstacle=-1e6f;
        // Limit a loose hook on the actual sprung support. A crate remains
        // a separate dynamic body even on the driver's own trailer.
        for(auto& d:cargoDecks()) {
            auto h=d.frame.q.conjugate()*(hoist.hook.position-d.frame.p);
            if(std::hypot(h.x,h.y)>4) continue;
            for(auto& box:d.boxes) {
                auto p=h-box.centre;
                if(std::abs(p.x)>box.half.x || std::abs(p.y)>box.half.y || p.z<-box.half.z) continue;
                h.z=box.centre.z+box.half.z;
                hoist.obstacle=std::max(hoist.obstacle,(d.frame.p+d.frame.q*h).z);
            }
        }
        auto h=linearalgebra::rotateZ(-t.heading)*(hoist.hook.position-t.anchor({}).position);
        if(h.x>-3.24f && h.x<0 && std::abs(h.y)<1.02f)
            hoist.obstacle=std::max(hoist.obstacle,t.body.z+1.15f);
        if(trailer && h.x<-3.24f && h.x>-4.68f && std::abs(h.y)<.56f)
            hoist.obstacle=std::max(hoist.obstacle,t.body.z+.7f);
    }
    const auto lift=hoist.target;
    if(hoist.attached()) hoist.fitting=winchEndpoint(lift);
    const auto prior=barriers.size();
    for(auto& [key,bed]:trailers) if(key!=t.trailer && !remoteFlight() && !sailingFrame)
        barriers.push_back({bed.centre.x,bed.centre.y,bed.centre.z,std::cos(bed.heading),std::sin(bed.heading),1.5f,1,.52f,0});
    t.advance(seconds,keys,surface,air,&water,barriers,nearRouteRail({t.x,t.y}),moving ? &tow : nullptr,trailer);
    barriers.resize(prior);
    if(trailer) trailerContact(*trailer);
    if(lift.kind==Kind::crate && crates.contains(lift.id)) {
        auto& b=crates.at(lift.id);
        hoist.applyEye(b,lift.point,hoist.impulse,seconds);
    } else if(lift.kind==Kind::trailer && trailers.contains(lift.id)) {
        auto& b=trailers.at(lift.id);
        b.impulse(hoist.impulse,cross(b.frame().q*(lift.point-Flatbed::cg),hoist.impulse));
    } else if(Winch::vehicle(lift.kind) && inbound(lift)) {
        if(hoist.attached()) inbound(lift)->worldForce=hoist.impulse*(1/seconds);
        else inbound(lift).reset();
    }
    if(target.kind==Kind::crate && crates.contains(target.id)) {
        auto& body=crates.at(target.id);
        body.push(body.motion.q*target.point,tow.impulse);
    }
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

#include "render/winch_drum.inl"
#include "render/equipment_draw.inl"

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


namespace {
void vehicleControls(Mesh& mesh,const Car& t,const fbx::Model& model) {
    model.append(mesh,"Instruments");
    const auto& spoke=model.require("Spoke");
    const auto& needleMesh=model.require("Needle");
    const auto lever=[&](Vector3 base,Vector3 knob) {
        stretch(mesh,model.require("GearLever"),base,knob);
        model.append(mesh,"GearKnob",knob);
    };
    if(t.hasWinch()) {
        const Vector3 hub{.425f,.431f,1.661f};
        const Vector3 axis=Vector3Normalize({-.35f,0,.401f});
        const Vector3 up{axis.z,0,-axis.x};
        const auto rim=[&](float angle) {
            return Vector3Add(hub,Vector3Scale(Vector3Add(Vector3Scale(up,std::cos(angle)),
                              {0,std::sin(angle),0}),.228f));
        };
        for(int j=0;j<3;++j) stretch(mesh,spoke,hub,rim(j*tau/3+16*t.axles[0].steeringAngle_rad));
        const int gear=t.gearbox.currentGear;
        // Five lateral gates: R | 1/2 | 3/4 | 5/6 | 7. Neutral centres the stick.
        const int gate=gear<0 ? 2 : gear==0 ? 0 : 1-(gear-1)/2;
        const Vector3 knob{.418f+(gear==0 ? 0.f : gear%2 ? .071f : -.071f),
                           .06f*gate,1.442f};
        lever({.46f,0,1.018f},knob);
        const auto needle=[&](float y,float radius,float fraction) {
            const float a=4.42f*(std::clamp(fraction,0.f,1.f)-.5f);
            stretch(mesh,needleMesh,{.666f,y,1.511f},{.666f,y-radius*std::sin(a),1.511f+radius*std::cos(a)});
        };
        needle(.474f,.066f,std::hypot(t.speed,t.sway)*3.6f/100);
        needle(.25f,.066f,t.rpm/4000);
        needle(.052f,.037f,t.fuel/std::max(.001f,t.body.tankCapacity_kg));
        needle(-.073f,.037f,t.volts/16);
        buildDrum(mesh,t.winch);
    } else {
        const auto& c=t.spec();
        const bool seven=c.model==garage::Model::seven,spider=c.model==garage::Model::balilla;
        const float dash=spider ? .145f : seven ? .36f : .49f,belt=spider ? .83f : seven ? 1.f : .97f;
        const float y=t.body.seat.y;
        const Vector3 hub{t.body.seat.x+.32f,y,belt-.047f};
        const Vector3 up{.55f,0,.835f};
        const auto rim=[&](float a) {
            return Vector3Add(hub,Vector3Scale(Vector3Add(Vector3Scale(up,std::cos(a)),{0,std::sin(a),0}),.176f));
        };
        for(int i=0;i<3;++i) stretch(mesh,spoke,hub,rim(tau*i/3+13*t.axles[0].steeringAngle_rad));
        if(t.driving || !t.engine) model.append(mesh,"Driver");
        for(int j=0;j<4;++j) {
            const float a=dash-.081f,b=(j-1.5f)*.136f,z=belt-.089f,r=j==1 ? .058f : .043f;
            const float fraction=j==0 ? t.volts/8 : j==1 ? t.speed*.036f : j==2 ? t.rpm/5000 :
                                 t.fuel/std::max(.01f,t.body.tankCapacity_kg);
            const float f=4.4f*(std::clamp(fraction,0.f,1.f)-.5f);
            stretch(mesh,needleMesh,{a-.006f,b,z},{a-.006f,b+.72f*r*std::sin(f),z+.72f*r*std::cos(f)});
        }
        const int gear=t.gearbox.currentGear;
        const Vector3 knob{.034f+(gear==0 ? 0.f : gear%2 ? .06f : -.06f),gear<=0 ? 0.f : gear>2 ? -.04f : .04f,.73f};
        lever({.067f,0,.43f},knob);
    }
}
}
void EngineScene::buildTruck(Mesh& mesh,const Car& t,Mesh& panes,bool portrait) {
    const auto& b=t.body;
    using namespace vehicle_parts;
    const auto& model=fbx::asset(names[size_t(t.livery.model)]);
    const auto iron=model.require("Axle").front().material;
    const auto applyPaint=[&](EngineSceneVertex& v) {
        const auto& stock=t.spec();
        int slot=-1;
        if((v.part&bodyPaint) && t.livery.body!=stock.body) slot=t.livery.body;
        if((v.part&wingPaint) && (t.livery.wings!=stock.wings || (t.hasWinch() && t.livery.body)))
            slot=t.livery.wings;
        if(slot>=0) {
            const auto& c=garage::paints.at(slot);
            v.material={c.r,c.g,c.b,v.material.w};
        }
        v.part=0;
    };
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
    model.append(mesh,"Body");
    if(t.hasPintle()) {
        model.append(mesh,"Pintle");
        model.append(mesh,"PintleLatch",{-3.255f,0,.563f},MatrixRotateY(t.trailer?0.f:.83f));
    }
    if(t.hasBed()) model.append(mesh,"Bed");
    if(t.hasCrane()) drawCrane(mesh,t,attitude);
    for(size_t j=start;j<mesh.size();++j) applyPaint(mesh[j]);
    vehicleControls(mesh,t,model);
    panes=model.require("Glass");
    for(auto& pane:panes) {
        pane.position=Vector3Scale(Vector3Add(Vector3Transform(pane.position,attitude),{t.x,t.y,b.z}),unitsPerMeter);
        pane.normal=Vector3Transform(pane.normal,attitude);
    }
    // A lens and its shadow camera use exactly the same sprung chassis pose.
    const auto lamps=mesh.size();
    model.append(mesh,"Lights");
    for(auto i=lamps;i<mesh.size();++i) {
        auto& v=mesh[i];
        if(!v.part) continue;
        const auto& bulb=t.bulbs.at(v.part-1);
        v.part=0;
        const bool front=bulb.kind==Car::Lamp::head;
        const bool reverse=bulb.kind==Car::Lamp::reverse;
        const bool tail=bulb.kind==Car::Lamp::tail;
        const float glow=portrait ? 0.f : std::min(1.f,bulb.light*(tail?.24f:.82f));
        const float k=((front||reverse)?.52f:.33f)+.67f*glow;
        auto& m=v.material;
        m={m.x*k,m.y*k,m.z*k,portrait && (front || tail) ? -18.f : glow};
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
    model.append(mesh,"Exhaust");
    const auto& downpipe=model.require("Downpipe");
    std::array<Vector3,2> displacement;
    for(int i=0;i<2;++i) {
        const auto port=t.collectors[i];
        const auto from=motor({port[0],port[1],port[2]});
        if(t.hasWinch()) displacement[i]=Vector3Subtract(from,collectorSeats[i]);
        else stretch(mesh,downpipe,from,exhaustJoint(false,tailpipeRim(false,t.exhaustX(),i)));
    }
    if(t.hasWinch()) for(auto v:downpipe) {
        flexDownpipe(v,displacement.at(v.part));
        mesh.push_back(v);
    }
    place(start,attitude,{t.x,t.y,b.z});

    const auto link=[&](const char* name,Vector3 a,Vector3 b) {
        stretch(mesh,model.require(name),a,b);
    };
    for(int a=0;a<2;++a) {
        const auto& axle=t.axles[a];
        const float dx=t.axleX(a);
        const float z=axle.heightAt(0);
        auto first=mesh.size();
        const float span=axle.halfSpan();
        if(!t.hasWinch()) {
            link("Axle",{dx,span,axle.heightAt(span)},{dx,-span,axle.heightAt(-span)});
            if(a) {
                link("Differential",{dx,.085f,z},{dx,-.085f,z});
                link("DriveShaft",{0,0,.32f},{dx,0,z});
            }
            for(float sign:{-1.f,1.f}) for(float end:{-1.f,1.f}) for(int leaf=0;leaf<3;++leaf)
                link("LeafSpring",{dx,sign*.29f,axle.heightAt(sign*.29f)-.047f+.011f*leaf},
                    {dx+end*(.35f-.05f*leaf),sign*.29f,.30f});
        } else {
            link("Axle",{dx,span,axle.heightAt(span)},{dx,-span,axle.heightAt(-span)});
            link("Differential",{dx,.14f,axle.heightAt(.14f)},{dx,-.14f,axle.heightAt(-.14f)});
            link("DriveShaft",{0,0,.68f},{dx,0,z});
            for(int i=0;i<2;++i) {
                const float dy=i ? -.37f : .37f;
                const float seat=axle.lateral(i)*.76f;
                const Vector3 foot{dx,seat,std::min(.625f,axle.heightAt(seat))};
                for(float end:{-1.f,1.f})
                    link("Arm",foot,{dx+end*.59f,dy,.68f});
                const Vector3 eye{dx+.14f,dy,.64f};
                link("Eye",eye,{dx+.14f,dy,.695f});
                const float length=Vector3Distance(foot,eye);
                if(length>.005f) {
                    auto collar=Vector3Lerp(foot,eye,std::min(.72f,.30f/length));
                    link("ShockBody",foot,collar);
                    link("ShockShaft",collar,eye);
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
            const auto rotation=MatrixRotateY(w.spin);
            const auto& rest=model.require(i ? "WheelRight" : "WheelLeft");
            for(auto v:rest) {
                if(v.part&spin) {
                    v.position=Vector3Transform(v.position,rotation);
                    v.normal=Vector3Transform(v.normal,rotation);
                }
                if(v.part&widen) v.position.y+=std::copysign(.16f*tire.compression,v.position.y);
                // Apply the contact patch after spin, in the wheel frame.
                if(v.part&contact) v.position.z=std::max(-tire.radius(),v.position.z);
                if((v.part&mudLug) && mud>=.17f) v.material=earth;
                else if(v.part&rubberTread) {
                    v.material.x+=.24f*mud;
                    v.material.y+=.114f*mud;
                    v.material.z+=.035f*mud;
                }
                applyPaint(v);
                mesh.push_back(v);
            }
            if(!t.hasWinch()) {
                // Transport the pins, then orient each fitting relative to
                // the hub. Rolling a pre-tessellated cap would twist its flats.
                const auto& pins=model.require(i ? "RimPinsRight" : "RimPinsLeft");
                const auto& linkMesh=model.require("RimLink");
                for(size_t j=0;j<pins.size();j+=3)
                    stretch(mesh,linkMesh,Vector3Transform(pins[j].position,rotation),
                                          Vector3Transform(pins[j+1].position,rotation));
                const auto& studs=model.require(i ? "StudPinsRight" : "StudPinsLeft");
                for(size_t j=0;j<studs.size();j+=3)
                    model.append(mesh,"Stud",Vector3Transform(studs[j].position,rotation));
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
        const auto rim=Vector3Add({truck.x,truck.y,truck.body.z},Vector3Transform(vehicle_parts::tailpipeRim(truck.hasWinch(),truck.exhaustX(),bank),pose));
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
        line.radius_m=truck.hasWinch() ? vehicle_parts::tailpipeRadius : .016f;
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
