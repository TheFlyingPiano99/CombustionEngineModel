// Bake an immutable, connected district on the terrain worker. Rendering
// resamples the final road deck as the local elevation mesh blends in.
void EngineScene::buildTrafficRoads(const roads::Mesh<EngineSceneVertex>& network) {
    constexpr float u=unitsPerMeter;
    auto map=std::make_shared<traffic::Roads>();
    map->exits.resize(network.joints.size());
    const float side=traffic::rules(terrainFrame().origin()).left ? 1.f : -1.f;
    // Share deck end nodes by position AND elevation. An underpass
    // at the same XY never acquires an exit onto the upper span.
    std::map<std::tuple<int,int,int>,int> ports;
    const auto port=[&](Vector2 p,float z) {
        const auto key=std::tuple{int(std::round(p.x*10)),int(std::round(p.y*10)),int(std::round(z*10))};
        const auto [it,inserted]=ports.emplace(key,int(map->exits.size()));
        if(inserted) map->exits.emplace_back();
        return it->second;
    };
    for(const auto& deck:network.roadDecks) {
        const int a=port(deck.a.p,deck.a.z),b=port(deck.b.p,deck.b.z);
        for(int sign:{1,-1}) {
            const auto lane=[&](const bridge_layout::Ring& r) {
                const float offset=sign*side*std::min(.46f*r.half,2.1f);
                return traffic::Sample{r.offset(offset),r.z+offset*r.bank,sign*r.bank,8.f};
            };
            if(sign>0) map->add({a,b,{lane(deck.a),lane(deck.b)}});
            else map->add({b,a,{lane(deck.b),lane(deck.a)}});
        }
    }
    for(const auto& road:network.lines) {
        if(terrainCancel.stop_requested()) return;
        if(road.rings.size()<2 || road.rings.front().half<2.35f) continue;
        int first=road.start,last=road.end;
        const auto& a=road.rings.front();
        const auto& b=road.rings.back();
        if(a.deck!=railway::noDeck) first=port(a.p,a.deck);
        if(b.deck!=railway::noDeck) last=port(b.p,b.deck);
        if(first<0 && last<0 && Vector2DistanceSqr(road.rings.front().p,road.rings.back().p)<.01f) {
            first=last=int(map->exits.size());
            map->exits.emplace_back();
        }
        // Separate turnaround nodes at each two-way cul-de-sac.
        if(!road.flow) {
            if(first<0) { first=int(map->exits.size()); map->exits.emplace_back(); }
            if(last<0) { last=int(map->exits.size()); map->exits.emplace_back(); }
        }
        for(int sign:{1,-1}) {
            if(road.flow && road.flow!=sign) continue;
            traffic::Roads::Lane lane{sign>0 ? first : last,sign>0 ? last : first,{}};
            lane.samples.reserve(road.rings.size());
            const float speed=std::min(road.soft ? 7.f : 22.f,road.speed>0 ? road.speed : 13.89f);
            for(size_t k=0;k<road.rings.size();++k) {
                const auto& r=road.rings[sign>0 ? k : road.rings.size()-1-k];
                const float offset=sign*side*std::min(.46f*r.half,2.1f);
                const auto point=meters(r.p.x,r.p.y,0);
                float bank=0;
                const float surface=groundHeight(point,&bank)/u;
                const float z=r.deck==railway::noDeck ? surface : r.deck;
                if(r.deck!=railway::noDeck) bank=r.deckBank;
                const auto p=Vector2Add(r.p,Vector2Scale(roads::left(r.forward),offset));
                lane.samples.push_back({p,z+offset*bank,sign*bank,speed});
            }
            map->add(std::move(lane));
        }
    }
    map->connect();
    trafficRoads=std::move(map);
}

void EngineScene::updateRoadTraffic(float seconds) {
    constexpr float u=unitsPerMeter;
    if(!(seconds>0)) return;
    if(terrainLod!=0) trafficRoads.reset();
    if(trafficRoads && !trafficScenery) {
        auto scenery=std::make_shared<traffic::Scenery>();
        // Keep the roadside clearances independent of visual tree LOD.
        const auto obstacles=[&](const auto& items,bool trunks) {
            for(const auto& item:items) {
                const auto p=item.positionAngle,s=item.sizeTint;
                if(std::abs(p.x-observer.x)>4300*u ||
                   std::abs(p.y-observer.y)>4300*u) continue;
                const float x=p.x/u,y=p.y/u;
                const float radius=std::clamp(.07f*s.x/u,.08f,1.3f);
                scenery->put({x,y},{x,y,(p.z+.5f*s.z)/u,std::cos(p.w),std::sin(p.w),
                    trunks ? radius : s.x/u,trunks ? radius : s.y/u,.5f*s.z/u,0});
            }
        };
        obstacles(houses,false);
        obstacles(towers,false);
        obstacles(trees,true);
        trafficScenery=std::move(scenery);
    }
    if(!trafficRoads && !trafficWorker) return;
    traffic::Input input;
    input.roads=trafficRoads;
    input.scenery=trafficScenery;
    input.eye=Vector3Scale(observer,1/u);
    input.seconds=seconds;
    input.quality=objectRanges.quality;
    input.detail=objectRanges.trafficTransition();
    input.forward=trafficForward;
    input.coneCos=trafficConeCos;
    input.reach=std::min(cameraRadius()/u,objectRanges.buildingReach());
    input.lights=celestial.sun.up<.12 || rainIntensity()>.25f;
    if(!remoteFlight() && !sailingFrame)
        input.obstacles.push_back({.5f*(hall.aft_m+hall.fore_m),0,hall.floor_m,1,0,
                                   .5f*(hall.fore_m-hall.aft_m),hall.halfWidth_m,hall.ridge_m,0});
    for(size_t i=0;i<fleet.size();++i) if(const auto p=truckLocal(i)) {
        const auto& t=truckAt(i);
        const auto bounds=parkedBody(*p,t.heading,t.body.z,t.spec());
        input.obstacles.push_back(bounds);
        if(t.driving && i==activeTruck && truckInFrame()) {
            input.player={bounds,Vector2Rotate({t.speed,t.sway},t.heading),t.body.mass_kg,i};
        }
    }
    for(const auto& site:crossingSites) if(crossingState(site.id).active()) {
        for(const auto& post:site.posts) {
            const auto p=post.foot;
            const float dx=std::cos(post.yaw),dy=std::sin(post.yaw),l=.5f*post.length;
            input.obstacles.push_back({p.x+dx*l,p.y+dy*l,p.z+1,dx,dy,l,.25f,1,0});
        }
    }
    if(!trafficWorker) trafficWorker=std::make_unique<traffic::Worker>();
    const auto reaction=trafficWorker->submit(std::move(input),trafficPoses);
    if(truck.driving && reaction.id==activeTruck && truckInFrame()) {
        const auto delta=Vector2Rotate(reaction.velocity,-truck.heading);
        truck.speed+=delta.x;
        truck.sway+=delta.y;
    }
    // Terrain can still be blending to a higher resolution DEM.
    for(auto& car:trafficPoses) {
        // The worker can be a frame behind a fast camera. Use this eye
        // for the presentation boundary and seat both LODs on the deck.
        const auto position=meters(car.p.x,car.p.y,car.z);
        car.card=Vector3Distance(observer,position)>=objectRanges.trafficTransition()*u;
        if(auto hit=streets.contact(car.p,u)) car.z=hit->height;
        else if(car.displaced) car.z=groundHeight(position,nullptr)/u;
    }
}

void EngineScene::buildTraffic(Mesh& mesh) {
    if(trafficPoses.empty() && captures[sevenCard-hangarCard]) return;
    if(!trafficProxy) trafficProxy=std::make_unique<Car>();
    auto& t=*trafficProxy;
    Mesh panes;
    // Bake three separate front/side/rear silhouettes with real lamp masks.
    for(int k=sevenCard;k<=saloonCard;++k) if(!captures[k-hangarCard]) {
        const auto& c=garage::catalogue[1+k-sevenCard];
        t.configureChassis({c.model,c.body,c.wings});
        t.x=t.y=t.heading=t.body.z=t.body.pitch=t.body.roll=0;
        for(auto& axle:t.axles) for(auto& wheel:axle.wheels) {
            wheel.hubZ=t.rideRadius();
            wheel.tire.compression=.018f;
        }
        Mesh portrait;
        buildTruck(portrait,t,panes,true);
        capture(SceneryLod(k),portrait);
    }
    int beams=0;
    for(const auto& car:trafficPoses) {
        if(car.card) continue;
        const auto& c=car.spec();
        t.configureChassis({c.model,c.body,c.wings});
        t.x=car.p.x;
        t.y=car.p.y;
        t.heading=std::atan2(car.forward.y,car.forward.x);
        t.body.z=car.z;
        t.body.pitch=car.pitch;
        t.body.roll=car.roll;
        t.speed=car.speed;
        t.rpm=car.rpm;
        t.volts=6.4f;
        t.axles[0].steeringAngle_rad=car.steer;
        for(int a=0;a<2;++a) for(int i=0;i<2;++i) {
            auto& wheel=t.axles[a].wheels[i];
            wheel.spin=car.spin;
            wheel.steer=a ? 0 : car.steer;
            wheel.tire.compression=.018f;
            const float x=t.axleX(a),y=t.axles[a].lateral(i);
            const auto p=Vector2Add(car.p,Vector2Rotate({x,y},t.heading));
            const auto ground=streets.contact(p,unitsPerMeter);
            const float stroke=ground ? ground->height-car.z-x*car.pitch-y*car.roll : 0;
            wheel.hubZ=t.rideRadius()+std::clamp(stroke,-.09f,.09f);
        }
        for(auto& bulb:t.bulbs)
            bulb.light=bulb.kind==Car::Lamp::stop ? float(car.braking) :
                       bulb.kind==Car::Lamp::reverse ? 0.f : float(car.lights);
        if(car.lights && beams<2 && Vector3Distance(observer,meters(t.x,t.y,t.body.z))<48*unitsPerMeter) {
            collectTruckLights(t);
            ++beams;
        }
        buildTruck(mesh,t,panes);
        truckGlass.insert(truckGlass.end(),panes.begin(),panes.end());
    }
    truckEnd=mesh.size();
}

bool EngineScene::selectTrafficCards(Vector3 eye,float reach) {
    bool changed=false,resized=false;
    for(int k=sevenCard;k<=saloonCard;++k) {
        auto& batch=batches[k];
        const auto previousSize=batch.size();
        const auto& src=captures[k-hangarCard];
        size_t count=0;
        if(src && !planetOverview) for(const auto& car:trafficPoses) {
            if(!car.card || int(car.model)!=k-sevenCard+1) continue;
            const auto pos=meters(car.p.x,car.p.y,car.z);
            if(Vector3DistanceSqr(eye,pos)>=reach*reach) continue;
            const float yaw=std::atan2(car.forward.y,car.forward.x);
            const auto p=Vector3Add(pos,Vector3Transform(src->centre,MatrixRotateZ(yaw)));
            const int view=PlantAtlas::trafficView(Vector3Subtract(eye,p),yaw);
            const int frame=PlantAtlas::trafficStart+(k-sevenCard)*PlantAtlas::trafficViews+view;
            const int ring=view/PlantAtlas::trafficBearings;
            const float angle=ring*tau/12;
            const float height=src->halfHeight*std::cos(angle)+src->radius*std::sin(angle);
            // A negative address tells the shader to rotate the pole UVs.
            const float address=float(ring==3 ? -frame : frame);
            const float light=car.lights || (car.braking && Vector2DotProduct(car.forward,
                {eye.x-pos.x,eye.y-pos.y})<0) ? 1.f : 0.f;
            if(count==batch.size()) batch.emplace_back();
            auto& item=batch[count++];
            const auto old=item.positionAngle;
            changed|=old.x!=p.x || old.y!=p.y || old.z!=p.z || old.w!=yaw ||
                     item.sizeTint.z!=light || item.sizeTint.w!=address;
            item={{p.x,p.y,p.z,yaw},{src->radius,height,light,address}};
        }
        resized|=previousSize!=count;
        batch.resize(count);
    }
    if(changed || resized) ++trafficGeneration;
    return resized;
}
