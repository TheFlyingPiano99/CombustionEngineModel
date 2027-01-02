std::shared_ptr<const traffic::Scenery> Scene::buildTrafficScenery(std::span<const Instance> forest) const {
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

void Scene::updateRoadTraffic(float seconds) {
    constexpr float u=unitsPerMeter;
    if(!(seconds>0)) return;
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
    input.reach=vehicleCardRange(objectRanges)/u;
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
    if(!remoteFlight() && !sailingFrame) for(auto& [id,b]:trailers)
        input.obstacles.push_back({b.centre.x,b.centre.y,b.centre.z,std::cos(b.heading),std::sin(b.heading),1.5f,1,.54f,0});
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
        if(auto z=routeHeight(car.p,car.z+1.2f,car.z)) car.z=*z;
        else if(car.displaced) car.z=groundHeight(position,nullptr)/u;
    }
}

// Bake each coach and a single outward-facing wheel once, not once per
// car per frame. The road version omits subpixel trim and interior hardware.
const Scene::TrafficModels& Scene::trafficCarModels() {
    static const auto assets=[] {
        TrafficModels result;
        auto jig=std::make_unique<Car>();
        for(int i=0;i<int(result.size());++i) {
            const bool light=i>=trafficDesigns;
            const auto& c=garage::catalogue[1+i%trafficDesigns];
            jig->configureChassis({c.model,c.body,c.wings});
            auto& out=result[i];
            out.bulbs=jig->bulbs;
            const auto& model=fbx::asset(vehicle_parts::names[size_t(c.model)]);
            const std::string prefix=light ? "Road" : "Traffic";
            out.body=model.require(prefix+"Body");
            out.panes=model.require(prefix+"Glass");
            out.wheel=model.require(prefix+"Wheel");
            for(auto* mesh:{&out.body,&out.wheel,&out.panes})
                for(auto& v:*mesh) v.position=Vector3Scale(v.position,unitsPerMeter);
        }
        return result;
    }();
    return assets;
}

Scene::TrafficDraw Scene::trafficDraw(const traffic::Pose& car,Vector3 eye,Vector3 forward,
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

void Scene::Lighting::addTraffic(const traffic::Pose& car) {
    if(!car.lights && !car.braking) return;
    const auto pos=meters(car.p.x,car.p.y,car.z);
    // Reuse the lens layout; never configure a chassis per moving light.
    auto bulbs=trafficCarModels()[int(car.model)-1].bulbs;
    for(auto& bulb:bulbs)
        bulb.light=bulb.kind==Car::Lamp::stop ? float(car.braking) : float(car.lights && bulb.kind!=Car::Lamp::reverse);
    const auto tilt=MatrixMultiply(MatrixRotateX(car.roll),MatrixRotateY(-car.pitch));
    const auto attitude=MatrixMultiply(tilt,MatrixRotateZ(std::atan2(car.forward.y,car.forward.x)));
    auto rig=carLights(pos,attitude,bulbs,0.f);
    rig.id=car.id;
    rig.domain=uint32_t(forward_plus::Domain::traffic);
    rig.priority=0;
    addVehicle(rig);
}

void Scene::buildTraffic() {
#if ENGINE_RAILWAY
    static_assert(stakeCard-tankCard+1==std::size(trains::fleet));
    for(int k=tankCard;k<=stakeCard;++k) if(!captures[k-hangarCard]) {
        const auto& d=trains::fleet[k-tankCard];
        const auto& model=fbx::asset(d.model);
        auto portrait=trains::portrait(d,model,unitsPerMeter);
        capture(SceneryLod(k),portrait);
    }
#endif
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
        if(car.card) {
            const auto card=SceneryLod(sevenCard+int(car.model)-1);
            if(cardInRange(card,observer,meters(car.p.x,car.p.y,car.z),vehicleCardRange(objectRanges)))
                lighting.addTraffic(car);
            continue;
        }
        lighting.addTraffic(car);
        const float d2=Vector3DistanceSqr(observer,meters(car.p.x,car.p.y,car.z));
        const auto& c=car.spec();
        std::array<float,4> stroke{};
        // Only the close mesh needs four extra triangle-contact queries.
        if(d2<trafficClose_m*trafficClose_m*u*u) for(int i=0;i<4;++i) {
            const float x=(i<2 ? .5f : -.5f)*c.wheelbase,y=(i%2 ? -.5f : .5f)*c.track;
            const auto p=Vector2Add(car.p,{x*car.forward.x-y*car.forward.y,x*car.forward.y+y*car.forward.x});
            if(const auto ground=routeHeight(p,car.z+1.2f,car.z))
                stroke[i]=std::clamp(*ground-car.z-x*car.pitch-y*car.roll,-.09f,.09f);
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

void Scene::selectTrafficCards(Vector3 eye,float reach) {
    for(int k=tankCard;k<=stakeCard;++k) batches[k].clear();
    if(!planetOverview) for(auto& car:trainCards) {
        const auto& src=captures[tankCard+car.type-hangarCard];
        if(!src || Vector3DistanceSqr(eye,car.p)>reach*reach) continue;
        auto p=Vector3Add(car.p,Vector3Transform(src->centre,MatrixRotateZ(car.yaw)));
        int view=PlantAtlas::trafficView(Vector3Subtract(eye,p),car.yaw,PlantAtlas::trainBearings);
        int address=PlantAtlas::trainStart+car.type*PlantAtlas::trainViews+view;
        const int ring=view/PlantAtlas::trainBearings;
        const float angle=ring*tau/12;
        float height=src->halfHeight*std::cos(angle)+src->radius*std::sin(angle);
        batches[tankCard+car.type].push_back({{p.x,p.y,p.z,car.yaw},
            {src->radius,height,0,float(ring==3?-address:address)}});
    }
    for(int k=sevenCard;k<=saloonCard;++k) {
        auto& batch=batches[k];
        batch.clear();
        const auto& src=captures[k-hangarCard];
        if(!planetOverview) for(const auto& car:trafficPoses) {
            if(!car.card || int(car.model)!=k-sevenCard+1) continue;
            const auto pos=meters(car.p.x,car.p.y,car.z);
            if(!cardInRange(SceneryLod(k),eye,pos,reach)) continue;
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
