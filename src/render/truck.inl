Vector3 EngineScene::truckPosition() const {
    return meters(truck.x,truck.y,truck.body.z);
}

namespace {
bool pavementAt(const world::MapTile& tile,world::Geodetic geo) {
    using Routes=world::mvt::Routes;
    using Tile=world::MapTile;
    const auto& data=tile.transport;
    if(data.empty()) return false;
    auto uv=world::tileUv(tile.key,geo);
    Vector2 p{float(uv[0]*Tile::side),float(uv[1]*Tile::side)};
    int x=std::min(int(p.x),Tile::side-1),y=std::min(int(p.y),Tile::side-1);
    auto mask=data[Routes::header-1];
    unsigned cell=y*Tile::side+x;
    if(mask && ((data[mask+cell/16]>>(2*(cell%16)))&3)) return true;
    unsigned bin=data[(y/4)*Tile::bins+x/4];
    float scale=std::bit_cast<float>(data[Routes::header-2]);
    for(unsigned i=0;i<(bin&255);++i) {
        unsigned at=data[(bin>>8)+i],flags=data[at+2];
        if(flags&(256|Routes::soft)) continue;
        auto a=Routes::unpack(data[at]),b=Routes::unpack(data[at+1]);
        Vector2 d{b.x-a.x,b.y-a.y},q{p.x-a.x,p.y-a.y};
        float t=std::clamp(Vector2DotProduct(q,d)/std::max(.0001f,Vector2LengthSqr(d)),0.f,1.f);
        if(Vector2Distance(q,Vector2Scale(d,t))*scale<=(flags&255)*.5f) return true;
    }
    return false;
}
}

void EngineScene::refreshTruckBridges() {
    // Physics follows the truck, not the camera or the scenery draw range.
    // Rebuild only after streaming changes or 8 m of travel, leaving room
    // for the whole chassis and a frame of motion inside the search margin.
    const Vector2 center{truck.x,truck.y};
    if(truckBridgeCenter && Vector2DistanceSqr(center,*truckBridgeCenter)<8*8) return;
    truckBridgeCenter=center;
    truckDecks.clear();
    truckGuards.clear();
    const auto nearby=[&](const Instance& item) {
        const auto& p=item.positionAngle;
        const float reach=item.sizeTint.x+item.sizeTint.y+18*unitsPerMeter;
        return std::abs(p.x-center.x*unitsPerMeter)<reach && std::abs(p.y-center.y*unitsPerMeter)<reach;
    };
    for(const auto& deck:bridges[bridgeDeck]) if(nearby(deck)) truckDecks.push_back(deck);
    for(const auto& guard:bridges[bridgeGuard]) if(nearby(guard)) {
        const auto p=guard.positionAngle,size=guard.sizeTint;
        constexpr float u=unitsPerMeter;
        truckGuards.push_back({p.x/u,p.y/u,p.z/u,std::cos(p.w),std::sin(p.w),
                               size.x/u,size.y/u,size.z/u,size.w});
    }
}

Car::Ground EngineScene::truckSurface(float x,float y) const {
    const auto pos=meters(x,y,0);
    const float h=terrainHeightAt(pos)/unitsPerMeter;
    const float rain=rainIntensity();
    if(std::abs(x-Car::homeX)<4.2f && std::abs(y-Car::homeY)<2.9f)
        return {h+.04f,rain,true};
    if(x>hall.aft_m-1.6f && x<hall.fore_m+1.6f && std::abs(y)<hall.halfWidth_m+1.2f)
        return {truck.body.z,rain,true,true};
    // A mapped deck takes precedence over its underlying water. Ignore
    // elevated roads when approaching underneath from the flood plain.
    for(const auto& deck:truckDecks) {
        const auto& p=deck.positionAngle;
        const auto& size=deck.sizeTint;
        float dx=pos.x-p.x,dy=pos.y-p.y;
        if(std::abs(dx)>size.x+size.y || std::abs(dy)>size.x+size.y) continue;
        float c=std::cos(p.w),s=std::sin(p.w),along=dx*c+dy*s;
        float top=(p.z+size.z+along*size.w)/unitsPerMeter;
        if(std::abs(along)<=size.x+.03f*unitsPerMeter && std::abs(dy*c-dx*s)<=size.y &&
           std::abs(top-truck.body.z)<1.2f) return {top,rain,true};
    }
    for(const auto& obstacle:truckObstacles) {
        const auto p=obstacle.positionAngle, size=obstacle.sizeTint;
        if(p.z>(truck.body.z+2.4f)*unitsPerMeter || p.z+size.z<truck.body.z*unitsPerMeter) continue;
        const float dx=pos.x-p.x,dy=pos.y-p.y;
        const float c=std::cos(p.w),s=std::sin(p.w);
        if(std::abs(dx*c+dy*s)<size.x+.68f*unitsPerMeter &&
           std::abs(dy*c-dx*s)<size.y+.68f*unitsPerMeter) return {h,rain,true,true};
    }
    auto geo=locationAt(pos);
    const auto pavement=[&](const world::MapWindow& maps,int zoom) {
        auto key=world::tileFor(geo,zoom);
        const auto& tile=maps[world::MapTile::slot(key)];
        return tile && tile->key==key && pavementAt(*tile,geo);
    };
    const auto key=world::tileFor(geo,13);
    const auto& map=mapWindow[world::MapTile::slot(key)];
    bool near=false;
    if(map && map->key==key) {
        const auto uv=world::tileUv(key,geo);
        constexpr int n=world::MapTile::side;
        const float u=float(uv[0]),v=float(uv[1]);
        const float bank=(world::waterCoverage(mapWindow,*map,u*n,v*n)-.5f)*63;
        near=bank>=-20;
        if(bank>=0) {
            // Terrain vertices on water represent the free surface, not
            // the bed. Feather even a deep chart sounding at the shoreline.
            const float cell=float(world::DepthTile::circumference*std::cos(geo.latitude_deg*std::numbers::pi/180)
                                   /(world::tileSide(key.zoom)*n));
            const float depth=world::fordDepth(depthWindow,mapWindow,key,u,v,cell,bank);
            return {h-depth,.62f,false,false,depth,true};
        }
    }
    if(pavement(mapWindow,13) || pavement(buildingWindow,14)) return {h,rain,true,false,0,near};
    return {h,Mud::moisture(x,y,rain),false,false,0,near};
}

namespace {
Matrix truckAttitude(const Car& t) {
    const auto tilt=MatrixMultiply(MatrixRotateX(t.body.roll),MatrixRotateY(-t.body.pitch));
    return MatrixMultiply(tilt,MatrixRotateZ(t.heading));
}
Vector3 tailpipeRim(size_t bank) {
    return {Car::pipeEnd,bank ? .486f : -.486f,.506f};
}
constexpr float tailpipeRadius=.031f;
}

void EngineScene::advanceTruck(float seconds,Car::Controls keys) {
    if(!truck.driving || remoteFlight()) return;
    refreshTruckBridges();
    auto air=weather.valid ? weather.atmosphere() : Atmosphere{};
    air.temperature_C=std::max(-70.f,air.temperature_C);
    const Car::WaterEnvironment water{boat.water,boatDatumX(),
        [&](float x,float y){return mappedCoverage(x,y).value_or(0.f);},
        [&](float x,float y){return terrainHeightAt(meters(x,y,0))/unitsPerMeter;}};
    const float before=truck.time;
    truck.advance(seconds,keys,[&](float x,float y){return truckSurface(x,y);},air,&water,truckGuards);
    if(truck.time>before) advanceTruckExhaust(truck.time-before);
}

Matrix EngineScene::ShadowBeam::shadowMatrix() const {
    const auto view=MatrixLookAt(position,Vector3Add(position,axis),up);
    const auto projection=MatrixPerspective(2*halfAngle,1.,near_m*unitsPerMeter,reach);
    return MatrixMultiply(view,projection);
}

void EngineScene::buildTruck(Mesh& mesh) {
    const auto& t=truck;
    const auto& b=t.body;
    constexpr Vector4 paint{.115f,.285f,.23f,-.41f}, trim{.77f,.58f,.29f,-.65f};
    constexpr Vector4 rubber{.045f,.043f,.041f,0},wood{.45f,.235f,.10f,0},iron{.12f,.135f,.14f,-.6f};
    constexpr Vector4 glass{.115f,.235f,.27f,-.96f},earth{.225f,.119f,.058f,0};
    const auto yaw=MatrixRotateZ(t.heading);
    const auto tilt=MatrixMultiply(MatrixRotateX(b.roll),MatrixRotateY(-b.pitch));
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
    // Ladder frame, bonnet with an exposed louvred engine bay and brass grille.
    box(mesh,{-.24f,0,.81f},{2.67f,.42f,.115f},iron);
    box(mesh,{1.71f,0,1.43f},{.79f,.59f,.085f},paint);
    box(mesh,{2.41f,0,1.09f},{.10f,.58f,.38f},paint);
    box(mesh,{2.518f,0,1.09f},{.025f,.51f,.33f},rubber);
    for(int i=-8;i<=8;++i) box(mesh,{2.55f,.056f*i,1.09f},{.014f,.009f,.32f},trim);
    box(mesh,{2.66f,0,.615f},{.095f,1.04f,.092f},iron);
    box(mesh,{2.575f,0,1.35f},{.025f,.095f,.047f},trim);
    // Split windscreen, rounded roof lip, framed side windows and running boards.
    box(mesh,{.33f,0,1.27f},{.68f,.89f,.40f},paint);
    box(mesh,{.33f,0,1.968f},{.65f,.855f,.31f},glass);
    box(mesh,{.33f,0,2.32f},{.736f,.94f,.066f},paint);
    box(mesh,{.33f,0,2.396f},{.66f,.84f,.021f},iron);
    box(mesh,{1,0,1.97f},{.027f,.022f,.315f},trim);
    box(mesh,{-.33f,0,1.96f},{.04f,.88f,.316f},paint);
    box(mesh,{-.373f,0,2.02f},{.01f,.48f,.16f},glass);
    box(mesh,{-1.75f,0,1.01f},{1.35f,1.075f,.105f},wood);
    for(int j=0;j<4;++j) for(float end:{-3.05f,-.45f})
        box(mesh,{end,0,1.21f+.15f*j},{.043f,1.07f,.068f},wood);
    for(float side:{-1.f,1.f}) {
        box(mesh,{.27f,side*.93f,.69f},{.79f,.18f,.047f},iron);
        box(mesh,{.27f,side*.898f,1.30f},{.55f,.018f,.35f},paint);
        box(mesh,{-.075f,side*.932f,1.53f},{.089f,.022f,.023f},trim);
        for(float x:{-.26f,.72f,.955f}) box(mesh,{x,side*.865f,1.97f},{.039f,.033f,.315f},paint);
        bar({.75f,side*.88f,1.9f},{.98f,side*1.17f,2.08f},.018f,iron);
        box(mesh,{.98f,side*1.17f,2.08f},{.025f,.077f,.129f},steel);
        for(int j=0;j<4;++j) box(mesh,{-1.75f,side*1.034f,1.21f+.15f*j},{1.31f,.04f,.068f},wood);
        for(float x:{-.49f,-1.34f,-2.16f,-3.02f})
            box(mesh,{x,side*1.088f,1.37f},{.047f,.035f,.405f},paint);
        for(int i=-2;i<=2;++i) {
            float a=.44f*i;
            box(mesh,{1.68f+.63f*std::sin(a),side*.855f,.465f+.63f*std::cos(a)},
                {.151f,.207f,.04f},paint,MatrixRotateY(a));
        }
        box(mesh,{-3.104f,side*.847f,.956f},{.04f,.22f,.078f},iron);
    }
    // A lens and its shadow camera use exactly the same sprung chassis pose.
    for(const auto& bulb:t.bulbs) {
        const bool front=bulb.kind==Car::Lamp::head;
        const bool reverse=bulb.kind==Car::Lamp::reverse;
        const bool tail=bulb.kind==Car::Lamp::tail;
        const Vector3 face{bulb.lens[0],bulb.lens[1],bulb.lens[2]};
        const Vector3 outward{front?1.f:-1.f,0,0};
        const Vector3 socket=Vector3Subtract(face,Vector3Scale(outward,.026f));
        if(front) bar(Vector3Subtract(face,{.226f,0,0}),socket,.147f,iron,18);
        const Vector3 tint=front ? Vector3{1,.81f,.49f} : reverse ? Vector3{1,.90f,.71f} : Vector3{1,.023f,.009f};
        const float glow=std::min(1.f,bulb.light*(tail?.24f:.82f));
        const auto glassColor=Vector3Scale(tint,((front||reverse)?.52f:.33f)+.67f*glow);
        bar(socket,face,front?.123f:.059f,{glassColor.x,glassColor.y,glassColor.z,glow},16);
        if(!t.driving || bulb.light<.003f) continue;
        const auto axis=Vector3Normalize(Vector3Add(outward,{0,0,front?-.085f:reverse?-.25f:-.12f}));
        const auto origin=Vector3Add(face,Vector3Scale(outward,.025f));
        const float intensity=front?6.f:reverse?2.45f:tail?.38f:1.75f;
        // Fixed slots keep every independent shadow camera in its own tile
        // even while another filament is fading out.
        const float side=face.y>0?0.f:1.f;
        const Vector4 tile=front ? Vector4{1536,512*side,512,0}
            : Vector4{1536+256*side,tail?1024.f:reverse?1536.f:1280.f,256,0};
        lighting.beams.push_back({
            Vector3Add(truckPosition(),Vector3Scale(Vector3Transform(origin,attitude),unitsPerMeter)),
            Vector3Transform(axis,attitude),Vector3Transform({0,0,1},attitude),
            Vector3Scale(tint,intensity*bulb.light),
            (front?48.f:reverse?12.f:tail?4.f:7.f)*unitsPerMeter,
            (front?29.f:reverse?50.f:65.f)*DEG2RAD,front,tile});
    }
    // The intake and two heads ride on the engine solver's elastic pose.
    auto motor=[&](Vector3 v) {
        const auto& a=t.mount.orientation_rad;
        const auto& p=t.mount.position_m;
        return Vector3Add({Car::engineX+p[0],p[1],Car::engineZ+p[2]},
                          Vector3Transform(v,MatrixRotateXYZ({a[0],a[1],a[2]})));
    };
    box(mesh,motor({}),{.39f,.23f,.23f},casting);
    bar(motor({0,0,.21f}),motor({0,0,Car::intakeZ-Car::engineZ}),.067f,iron);
    for(int i=0;i<2;++i) {
        float side=i?1.f:-1.f;
        box(mesh,motor({0,side*.21f,.206f}),{.354f,.132f,.115f},iron,MatrixRotateX(-side*.785f));
        auto port=t.collectors[i];
        Vector3 from=motor({port[0],port[1],port[2]});
        const auto rim=tailpipeRim(i);
        Vector3 elbow{.79f,rim.y,rim.z};
        for(int j=0;j<4;++j) {
            float x=-.22f+.144f*j;
            bar(motor({x,side*.246f,.19f}),motor({x,port[1],port[2]}),.026f,steel);
        }
        bar(motor({.245f,port[1],port[2]}),from,.036f,steel);
        bar(from,elbow,.035f,steel);
        bar(elbow,rim,tailpipeRadius,steel);
        bar({-.47f,elbow.y,elbow.z},{-1.23f,elbow.y,elbow.z},.093f,iron);
        for(int j=0;j<10;++j)
            box(mesh,{1.2f+.081f*j,side*.57f,1.21f},{.017f,.022f,.155f},paint,MatrixRotateY(-.21f));
    }
    place(start,attitude,{t.x,t.y,b.z});

    for(int a=0;a<2;++a) {
        const auto& axle=t.axles[a];
        const float dx=Car::longitudinal(a);
        const float z=axle.heightAt(0);
        auto first=mesh.size();
        bar({dx,Car::lateral(0),axle.wheels[0].z},{dx,Car::lateral(1),axle.wheels[1].z},.064f,iron);
        bar({dx,.14f,axle.heightAt(.14f)},{dx,-.14f,axle.heightAt(-.14f)},.161f,iron);
        bar({0,0,b.z+.71f},{dx,0,z},.046f,steel);
        for(int i=0;i<2;++i) {
            float dy=Car::lateral(i)*.76f;
            Vector3 hub{dx,dy,axle.heightAt(dy)};
            for(float end:{-1.f,1.f}) {
                auto eye=Vector3Transform({dx+end*.59f,dy,.746f},tilt);
                eye.z+=b.z;
                bar(hub,eye,.034f,steel);
            }
            bar(hub,{dx+.21f,dy,b.z+.89f},.047f,iron);
        }
        place(first,yaw,{t.x,t.y,0});
        for(int i=0;i<2;++i) {
            const auto& w=axle.wheels[i];
            const auto& tire=w.tire;
            float side=i?-1.f:1.f;
            const auto offset=Vector3Transform({dx,Car::lateral(i),w.z},yaw);
            const auto centre=Vector3Add({t.x,t.y,0},offset);
            const auto [forward,axis,up]=axle.wheelFrame(i);
            const Matrix wheel{forward.x,axis.x,up.x,0,
                               forward.y,axis.y,up.y,0,
                               forward.z,axis.z,up.z,0,
                               0,0,0,1};
            const auto turn=MatrixMultiply(wheel,yaw);
            first=mesh.size();
            float mud=tire.mudDepth_m/Tire::treadDepth_m;
            Vector4 tread{.056f+.24f*mud,.053f+.114f*mud,.049f+.035f*mud,0};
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
            place(first,turn,centre);
            if(t.driving && tire.sink>.009f && tire.slip>.4f &&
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
        const auto rim=Vector3Add({truck.x,truck.y,truck.body.z},Vector3Transform(tailpipeRim(bank),pose));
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
        line.radius_m=tailpipeRadius;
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
