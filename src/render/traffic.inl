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

std::shared_ptr<const traffic::Scenery> EngineScene::buildTrafficScenery(std::span<const Instance> forest) const {
    constexpr float u=unitsPerMeter;
    std::vector<traffic::Barrier> nearby;
    nearby.reserve(std::min<size_t>(houses.size()+towers.size()+forest.size(),131072));
    // Keep the roadside clearances independent of visual tree LOD.
    const auto obstacles=[&](const auto& items,bool trunks) {
        for(const auto& item:items) {
            const auto p=item.positionAngle,s=item.sizeTint;
            if(std::abs(p.x-observer.x)>traffic::Scenery::reach*u ||
               std::abs(p.y-observer.y)>traffic::Scenery::reach*u) continue;
            const float x=p.x/u,y=p.y/u;
            const float radius=std::clamp(.07f*s.x/u,.08f,1.3f);
            nearby.push_back({x,y,(p.z+.5f*s.z)/u,std::cos(p.w),std::sin(p.w),
                trunks ? radius : s.x/u,trunks ? radius : s.y/u,.5f*s.z/u,0});
        }
    };
    obstacles(houses,false);
    obstacles(towers,false);
    obstacles(forest,true);
    return std::make_shared<traffic::Scenery>(std::move(nearby));
}

void EngineScene::updateRoadTraffic(float seconds) {
    constexpr float u=unitsPerMeter;
    if(!(seconds>0)) return;
    if(terrainLod!=0) trafficRoads.reset();
    const auto& roads=trafficNetwork();
    if(roads && !trafficScenery) trafficScenery=buildTrafficScenery(*trees);
    if(!roads && !trafficWorker) return;
    traffic::Input input;
    input.roads=roads;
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
        if(presentingRoutes) {
            if(auto z=routeHeight(car.p,car.z+1.2f,car.z)) car.z=*z;
            else if(car.displaced) car.z=groundHeight(position,nullptr)/u;
        } else if(auto hit=streets.contact(car.p,u)) car.z=hit->height;
        else if(car.displaced) car.z=groundHeight(position,nullptr)/u;
    }
}

// Bake each coach and a single outward-facing wheel once, not once per
// car per frame. The road version omits subpixel trim and interior hardware.
const EngineScene::TrafficModels& EngineScene::trafficCarModels() {
    static const auto assets=[] {
        TrafficModels result;
        auto jig=std::make_unique<Car>();
        for(int i=0;i<int(result.size());++i) {
            const bool light=i>=trafficDesigns;
            const auto& c=garage::catalogue[1+i%trafficDesigns];
            jig->configureChassis({c.model,c.body,c.wings});
            auto& out=result[i];
            out.bulbs=jig->bulbs;
            if(light) {
                Passenger road(c,true);
                out.body=std::move(road.body);
                out.panes=std::move(road.panes);
            } else {
                const auto& coach=Passenger::stock(c.model);
                out.body=coach.body;
                out.panes=coach.panes;
            }
            Passenger::paint(out.body,0,*jig);
            Passenger::controls(out.body,*jig,light);
            for(float x:{-.5f*c.wheelbase,.5f*c.wheelbase})
                tube(out.body,{x,-.5f*c.track,jig->rideRadius()},{x,.5f*c.track,jig->rideRadius()},
                     .035f,.035f,Coachwork::iron,false,6);
            for(const auto& bulb:jig->bulbs) {
                const bool head=bulb.kind==Car::Lamp::head;
                const float sign=head ? 1.f : -1.f,r=head ? .099f : .036f;
                const auto at=[&](float d) {return Vector3{bulb.lens[0]-sign*d,bulb.lens[1],bulb.lens[2]};};
                const int n=light ? 8 : 18;
                tube(out.body,at(head ? .16f : .07f),at(.026f),.44f*r,r,Coachwork::iron,true,n);
                tube(out.body,at(.026f),at(.012f),r,r,Passenger::nickel,true,n);
                const auto rgb=lensTint(bulb.kind);
                // The traffic vertex pass supplies the live emissive values.
                const float mask=head ? -30.f : bulb.kind==Car::Lamp::tail ? -31.f :
                                 bulb.kind==Car::Lamp::stop ? -32.f : -33.f;
                tube(out.body,at(.012f),at(0),.88f*r,.88f*r,{rgb.x,rgb.y,rgb.z,mask},true,n);
            }
            Passenger::wheel(out.wheel,*jig,jig->axles[0].wheels[0],1,{.056f,.053f,.049f,0},light);
            for(auto* mesh:{&out.body,&out.wheel,&out.panes})
                for(auto& v:*mesh) v.position=Vector3Scale(v.position,unitsPerMeter);
        }
        return result;
    }();
    return assets;
}

EngineScene::TrafficDraw EngineScene::trafficDraw(const traffic::Pose& car,Vector3 eye,Vector3 forward,
                                                  float coneCos,const std::array<float,4>& stroke) {
    const auto& c=car.spec();
    const auto origin=meters(car.p.x,car.p.y,car.z);
    const auto delta=Vector3Subtract(origin,eye);
    const float distance=Vector3Length(delta);
    const float yaw=std::atan2(car.forward.y,car.forward.x);
    const auto tilt=MatrixMultiply(MatrixRotateX(car.roll),MatrixRotateY(-car.pitch));
    const auto attitude=MatrixMultiply(tilt,MatrixRotateZ(yaw));
    TrafficDraw draw;
    draw.model=int(car.model)-1+(distance<trafficClose_m*unitsPerMeter ? 0 : trafficDesigns);
    // Keep off-screen bodies for shadow casters, but not the colour pass.
    draw.visible=Vector3DotProduct(delta,forward)>=distance*coneCos-3.2f*unitsPerMeter;
    draw.body={{origin.x,origin.y,origin.z,float(int(car.lights)+2*int(car.braking))},
               QuaternionFromMatrix(attitude)};
    const auto spin=MatrixRotateY(car.spin);
    for(int axle=0;axle<2;++axle) {
        const float x=(axle ? -.5f : .5f)*c.wheelbase;
        const auto turn=MatrixMultiply(spin,MatrixRotateZ(axle ? 0.f : car.steer));
        const auto wheel=MatrixMultiply(turn,attitude);
        for(int side=0;side<2;++side) {
            const int i=2*axle+side;
            const float y=(side ? -.5f : .5f)*c.track;
            const auto p=Vector3Add(origin,Vector3Transform(meters(x,y,c.radius-.018f+stroke[i]),attitude));
            // Turn the same wheel outward before applying the common spin.
            const auto q=QuaternionFromMatrix(side ? MatrixMultiply(MatrixRotateZ(PI),wheel) : wheel);
            draw.wheels[i]={{p.x,p.y,p.z,0},q};
        }
    }
    return draw;
}

void EngineScene::Lighting::addTraffic(const traffic::Pose& car,Vector3 eye) {
    if(!car.lights && !car.braking) return;
    const auto pos=meters(car.p.x,car.p.y,car.z);
    constexpr float range=trafficDistance_m*unitsPerMeter;
    if(Vector3DistanceSqr(eye,pos)>=range*range) return;
    // Reuse the lens layout; never configure a chassis per moving light.
    auto bulbs=trafficCarModels()[int(car.model)-1].bulbs;
    for(auto& bulb:bulbs)
        bulb.light=bulb.kind==Car::Lamp::stop ? float(car.braking) : float(car.lights && bulb.kind!=Car::Lamp::reverse);
    const auto tilt=MatrixMultiply(MatrixRotateX(car.roll),MatrixRotateY(-car.pitch));
    const auto attitude=MatrixMultiply(tilt,MatrixRotateZ(std::atan2(car.forward.y,car.forward.x)));
    addVehicle(carLights(pos,attitude,bulbs,0.f));
}

void EngineScene::buildTraffic() {
    if(trafficPoses.empty() && captures[sevenCard-hangarCard]) return;
    if(!trafficProxy) trafficProxy=std::make_unique<Car>();
    auto& t=*trafficProxy;
    for(int k=sevenCard;k<=saloonCard;++k) if(!captures[k-hangarCard]) {
        const auto& c=garage::catalogue[1+k-sevenCard];
        t.configureChassis({c.model,c.body,c.wings});
        // Capture in axle-midpoint coordinates, not the parked car's
        // hangar pose or the last light rig's pose. The instance supplies yaw.
        t.x=t.y=t.heading=0;
        t.body.z=t.body.pitch=t.body.roll=0;
        for(auto& axle:t.axles) for(auto& wheel:axle.wheels) {
            wheel.hubZ=t.rideRadius();
            wheel.tire.compression=.018f;
        }
        Mesh portrait,panes;
        buildTruck(portrait,t,panes,true);
        capture(SceneryLod(k),portrait);
    }
    constexpr float u=unitsPerMeter;
    for(const auto& car:trafficPoses) {
        lighting.addTraffic(car,observer);
        if(car.card) continue;
        const float d2=Vector3DistanceSqr(observer,meters(car.p.x,car.p.y,car.z));
        const auto& c=car.spec();
        std::array<float,4> stroke{};
        // Only the close mesh needs four extra triangle-contact queries.
        if(d2<trafficClose_m*trafficClose_m*u*u) for(int i=0;i<4;++i) {
            const float x=(i<2 ? .5f : -.5f)*c.wheelbase,y=(i%2 ? -.5f : .5f)*c.track;
            const auto p=Vector2Add(car.p,{x*car.forward.x-y*car.forward.y,x*car.forward.y+y*car.forward.x});
            if(const auto ground=streets.contact(p,u))
                stroke[i]=std::clamp(ground->height-car.z-x*car.pitch-y*car.roll,-.09f,.09f);
        }
        const auto& draw=trafficDraws.emplace_back(trafficDraw(car,observer,trafficForward,trafficConeCos,stroke));
        if(draw.visible) {
            // Keep the few transparent window quads in the sorted glass pass.
            const auto p=draw.body.positionAngle;
            for(auto pane:trafficCarModels()[draw.model].panes) {
                pane.position=Vector3Add({p.x,p.y,p.z},Vector3RotateByQuaternion(pane.position,draw.body.sizeTint));
                pane.normal=Vector3RotateByQuaternion(pane.normal,draw.body.sizeTint);
                truckGlass.push_back(pane);
            }
        }
    }
}

void EngineScene::selectTrafficCards(Vector3 eye,float reach) {
    for(int k=sevenCard;k<=saloonCard;++k) {
        auto& batch=batches[k];
        batch.clear();
        const auto& src=captures[k-hangarCard];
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
            batch.push_back({{p.x,p.y,p.z,yaw},{src->radius,height,light,address}});
        }
    }
}
