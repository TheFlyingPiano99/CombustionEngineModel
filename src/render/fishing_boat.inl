// Uses the workshop mesh primitives. Author in metres about the waterline,
// pose the screw inside the motor frame, then place the whole launch.
Vector3 EngineScene::boatPosition() const {
    return meters(hall.fore_m + 2 + boat.x, boat.y, hall.floor_m - 1.2f + boat.originHeight());
}

std::optional<float> EngineScene::pickBoat(Vector3 eye, Vector3 direction) const {
    if (boatStart == boatEnd || boat.aboard) return {};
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
    for (auto i = boatStart; i < boatEnd; i += 3) {
        const float t = distance(i);
        if (t > 0) nearest = std::min(nearest,t);
    }
    if (!std::isfinite(nearest)) return {};
    // The test stand, propeller, walls and quay can hide the boat.
    const auto occluded = [&](std::size_t first, std::size_t end) {
        for (auto i = first; i < end; i += 3) {
            const float t = distance(i);
            if (t > 0 && t < nearest) return true;
        }
        return false;
    };
    if (occluded(0, boatStart) || occluded(boatEnd, dustVertexStart)) return {};
    return nearest;
}

void EngineScene::buildFishingBoat(Mesh& mesh) const {
    using Boat = workshop::FishingBoat;
    const auto first = mesh.size();
    constexpr Vector4 jade{.065f,.29f,.30f,-.35f}, blue{.042f,.15f,.21f,0},
        ivory{.89f,.78f,.56f,0}, red{.73f,.13f,.065f,0}, honey{.62f,.34f,.13f,0},
        teak{.34f,.17f,.083f,0}, amber{1,.59f,.16f,.6f};
    const auto place = [&](size_t start, Matrix rotation, Vector3 shift) {
        for (auto k=start; k<mesh.size(); ++k) {
            auto& v=mesh[k];
            v.position=Vector3Add(Vector3Transform(v.position,rotation),shift);
            v.normal=Vector3Transform(v.normal,rotation);
        }
    };
    // Loft the flared clinker hull from a transom to a raised stem.
    using Hull=workshop::LaunchHull;
    using Station=Hull::Station;
    const auto& lines=Hull::lines;
    constexpr float flare[]{0,Hull::flare,.88f,.95f,.985f,1,1};
    constexpr float height[]{Hull::keel,Hull::chine,.08f,.50f,.80f,.92f,1};
    constexpr Vector4 bands[]{red,ivory,blue,jade,ivory,teak};
    for(float side : {-1.f,1.f}) {
        const auto point = [=](Station s,int k) {
            return meters(s.x,side*s.width*flare[k],height[k]>.1f ? s.sheer*height[k] : height[k]);
        };
        for(size_t i=1;i<std::size(lines);++i) {
            const auto a=lines[i-1], b=lines[i];
            for(int k=0;k<6;++k)
                face(mesh,point(a,k),point(a,k+1),point(b,k+1),point(b,k),{0,side,0},bands[k]);
            beam(mesh,{a.x,side*a.width,a.sheer},{b.x,side*b.width,b.sheer},.043f,.035f,honey);
            face(mesh,point(a,6),point(b,6),meters(b.x,.86f*side*b.width,.15f),
                 meters(a.x,.86f*side*a.width,.15f),{0,-side,0},teak);
            face(mesh,meters(a.x,0,.15f),meters(b.x,0,.15f),meters(b.x,side*.87f*b.width,.15f),
                 meters(a.x,side*.87f*a.width,.15f),{0,0,1},i%2?teak:honey);
        }
        // Striped sun awning over the forward bench, hardwood stanchions.
        for(float x:{.08f,1.30f}) {
            rod(mesh,{x,side*.62f,.14f},{x,side*.62f,1.74f},.029f,teak);
            beam(mesh,{x,0,1.87f},{x,side*.79f,1.70f},.03f,.03f,honey);
        }
        for(int i=0;i<8;++i) {
            const float a=-.06f+i*.19f,b=a+.19f;
            const auto cloth=i%2?ivory:red;
            face(mesh,meters(a,0,1.9f),meters(b,0,1.9f),meters(b,side*.8f,1.73f),meters(a,side*.8f,1.73f),{0,0,1},cloth);
            block(mesh,{(a+b)/2,side*.8f,1.67f},{.095f,.009f,.065f},cloth);
        }
        for(float x : {-.93f,.58f}) {
            rod(mesh,{x,side*.86f,.49f},{x,side*.96f,.32f},.012f,ivory);
            sphere(mesh,meters(x,side*.96f,.25f),.102f*unitsPerMeter,ivory,12,8);
            rod(mesh,{x,side*.96f,.325f},{x,side*.96f,.37f},.055f,red);
        }
    }
    // Close the V bottom and the stem instead of a rectangular transom
    // sticking through the underwater planking.
    for (const auto& end : {lines[0],lines[std::size(lines)-1]}) {
        const float w=end.width*Hull::flare;
        const auto port=meters(end.x,w,Hull::chine), starboard=meters(end.x,-w,Hull::chine);
        const auto keel=meters(end.x,0,Hull::keel);
        if (end.x<0) tri(mesh,starboard,port,keel,red);
        else tri(mesh,port,starboard,keel,red);
        face(mesh,port,starboard,meters(end.x,-end.width,end.sheer),meters(end.x,end.width,end.sheer),
             {end.x,0,0},jade);
    }
    block(mesh,{-2,0,.48f},{.062f,.68f,.03f},honey);
    beam(mesh,{2.32f,0,-.17f},{2.4f,0,.84f},.055f,.05f,teak);
    for(float x:{-1.26f,-.15f,1.25f}) {
        block(mesh,{x,0,.42f},{.145f,.72f,.035f},honey);
        for(float s:{-.56f,.56f}) block(mesh,{x,s,.28f},{.11f,.031f,.14f},teak);
    }
    block(mesh,{.65f,.12f,.34f},{.35f,.38f,.19f},blue);
    block(mesh,{.65f,.12f,.54f},{.37f,.39f,.04f},ivory);
    rod(mesh,{1.65f,0,.14f},{1.65f,0,2.52f},.028f,teak);
    sphere(mesh,meters(1.65f,0,2.51f),.055f*unitsPerMeter,brass);
    const auto pennant=meters(1, .10f*std::sin(boat.time*5),2.29f);
    tri(mesh,meters(1.65f,0,2.45f),meters(1.65f,0,2.12f),pennant,red);
    tri(mesh,pennant,meters(1.65f,0,2.12f),meters(1.65f,0,2.45f),red);
    rod(mesh,{.12f,0,1.87f},{.12f,0,1.61f},.009f,dark);
    rod(mesh,{.12f,0,1.61f},{.12f,0,1.44f},.083f,amber);
    for(float z:{1.44f,1.61f})rod(mesh,{.12f,0,z},{.12f,0,z+.022f},.092f,dark);

    // Gimbal and long-tail drive. The XML casting, fins, intake and expansion
    // chamber use exactly the same mesh path as the bench engine.
    block(mesh,{-2.03f,0,.51f},{.07f,.13f,.065f},dark);
    const auto motorStart=mesh.size();
    shellParts(mesh,*boat.layout);
    Mesh glass;
    auto pipes=boat.layout->pipes;
    auto fuel=fuelSupplyRoutes(*boat.layout);
    pipe_mesh::seatAll(pipes,fuel,boat.rotor);
    exteriorParts(mesh,glass,boat.rotor,exhaustOutlets(boat.rotor),Groups{},false,pipes);
    serviceParts(mesh,glass,boat.rotor,{},{},0,false,Groups{},pipes);
    if(fuel) {
        routeTube(mesh,fuel->mechanical,1,steel);
        if (fuel->boost) routeTube(mesh,*fuel->boost,1,steel);
        routeTube(mesh,fuel->delivery,1,steel);
    }
    castBox(mesh,meters(-.13f,0,.06f),meters(.064f,.095f,.054f),red);
    rod(mesh,{-.13f,0,.10f},{-.13f,0,.13f},.028f,brass);
    rod(mesh,{-.13f,0,0},{0,0,0},.023f,dark);
    recoilStarter(mesh,boat.pull/boat.pullDuration);
    rod(mesh,{0,-.08f,0},{-.76f,-.22f,0},.018f,steel);
    rod(mesh,{-.60f,-.19f,0},{-.80f,-.23f,0},.026f,dark);
    rod(mesh,{.085f,0,0},{boat.shaft-.018f,0,0},.013f,steel);
    for(float x:{.11f,.5f*boat.shaft,boat.shaft-.075f})
        rod(mesh,{x,0,0},{x+.042f,0,0},.022f,dark);
    const auto screw=mesh.size();
    buildPropeller(boat.rotor,mesh);
    place(screw,MatrixRotateX(boat.spin),{});
    place(motorStart,MatrixMultiply(MatrixRotateY(boat.tilt),MatrixRotateZ(tau/2-boat.steer)),
          meters(-2.04f,0,Boat::pivot));

    fishingGear(mesh,fishing,boat);
    place(first,boat.rotation(),boatPosition());
}

// Four flat reaches surround the moving surface without a second opaque
// water plane underneath. At the edges the displacement fades to zero.
void EngineScene::buildCanal(Mesh& mesh) const {
    using Water=workshop::CanalWater;
    const float quay=hall.fore_m+2, sea=hall.floor_m-1.2f;
    constexpr float far=300;
    constexpr Vector4 canal{0,0,0,-4};
    const auto& patch=boat.water;
    if (!boat.aboard) {
        ground(mesh,quay,-far,far,far,sea,canal);
        return;
    }
    const float x0=quay+std::max(0.f,patch.left()), y0=patch.bottom();
    const float x1=quay+patch.left()+(Water::side-1)*Water::dx, y1=y0+(Water::side-1)*Water::dx;
    if (x0>quay) ground(mesh,quay,-far,x0,far,sea,canal);
    ground(mesh,x1,-far,far,far,sea,canal);
    ground(mesh,x0,-far,x1,y0,sea,canal);
    ground(mesh,x0,y1,x1,far,sea,canal);
    std::array<EngineSceneVertex,Water::side> row{};
    for(int j=0;j<Water::side;++j) {
        EngineSceneVertex previous{};
        for(int i=0;i<Water::side;++i) {
            const float x=patch.left()+i*Water::dx,y=y0+j*Water::dx;
            const auto w=patch.surfaceCell(i,j);
            const float edge=std::min({i,j,Water::side-1-i,Water::side-1-j});
            const float fade=std::min(1.f,edge*.25f);
            const EngineSceneVertex point{meters(quay+x,y,sea+fade*w.height),{0,0,1},
                                           {fade*w.height,fade*w.u,fade*w.v,-5}};
            if (i && j && x>0)
                mesh.insert(mesh.end(),{previous,row[i],point,previous,point,row[i-1]});
            previous=row[i];
            row[i]=point;
        }
    }
}
