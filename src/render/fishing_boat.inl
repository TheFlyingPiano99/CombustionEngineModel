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
    using Hull=workshop::LaunchHull;
    const auto paintHull=[&](Hull::Finish finish) {
        using F=Hull::Finish;
        switch (finish) {
        case F::bottom: return red;
        case F::boot: case F::stripe: return ivory;
        case F::blue: return blue;
        case F::jade: return jade;
        case F::rail: case F::cover: return honey;
        case F::lining: return teak;
        case F::sole: return Vector4{.49f,.245f,.105f,0};
        }
        return teak;
    };
    // Smooth only the flared planking. Keep the hard crease at the chine,
    // transom, gunwale and stem. Cache in boat space before posing the mesh.
    static const Mesh shell=[&] {
        Mesh hull;
        using Key=std::array<float,3>;
        std::map<Key,Vector3> normals;
        const auto key=[](Vector3 v) { return Key{v.x,v.y,v.z}; };
        const auto flank=[](const Hull::Panel& p) {
            return p.exterior() && p.finish!=Hull::Finish::bottom && (p.a.x!=p.b.x || p.a.x!=p.c.x);
        };
        for (const auto& p : Hull::panels()) {
            if (!flank(p)) continue;
            const auto area=Vector3CrossProduct(Vector3Subtract(p.b,p.a),Vector3Subtract(p.c,p.a));
            for (const auto v : {p.a,p.b,p.c}) {
                auto& n=normals[key(v)];
                n=Vector3Add(n,area);
            }
        }
        for (const auto& p : Hull::panels()) {
            const auto paint=paintHull(p.finish);
            if (flank(p)) {
                for (const auto v : {p.a,p.b,p.c})
                    hull.push_back({Vector3Scale(v,unitsPerMeter),Vector3Normalize(normals.at(key(v))),paint});
            } else {
                tri(hull,Vector3Scale(p.a,unitsPerMeter),Vector3Scale(p.b,unitsPerMeter),
                    Vector3Scale(p.c,unitsPerMeter),paint);
            }
        }
        return hull;
    }();
    mesh.insert(mesh.end(),shell.begin(),shell.end());

    for(float side : {-1.f,1.f}) {
        // Striped sun awning over the forward bench, hardwood stanchions.
        for(float x:{.08f,1.30f}) {
            const bool onBench=x>1;
            const float y=side*(onBench ? Hull::seatHalfWidth(Hull::seats[2])-.045f : .62f);
            rod(mesh,{x,y,onBench?.455f:Hull::floor},{x,y,1.87f-.215f*std::abs(y)},.029f,teak);
            beam(mesh,{x,0,1.87f},{x,side*.79f,1.70f},.03f,.03f,honey);
        }
        for(int i=0;i<8;++i) {
            const float a=-.06f+i*.19f,b=a+.19f;
            const auto cloth=i%2?ivory:red;
            face(mesh,meters(a,0,1.9f),meters(b,0,1.9f),meters(b,side*.8f,1.73f),meters(a,side*.8f,1.73f),{0,0,1},cloth);
            block(mesh,{(a+b)/2,side*.8f,1.67f},{.095f,.009f,.065f},cloth);
        }
        for(float x : {-.93f,.58f}) {
            const auto rail=Hull::station(x);
            const float y=side*(rail.width+.08f);
            rod(mesh,{x,side*(rail.width-.025f),rail.sheer},{x,y,.36f},.012f,ivory);
            sphere(mesh,meters(x,y,.25f),.102f*unitsPerMeter,ivory,12,8);
            rod(mesh,{x,y,.325f},{x,y,.37f},.055f,red);
        }
    }
    // Fit each thwart to the narrower end of its span. The forward
    // bench and its legs must stay inside the tapered bow.
    for(float x:Hull::seats) {
        const float reach=Hull::seatHalfWidth(x);
        block(mesh,{x,0,.42f},{.145f,reach,.035f},honey);
        for(float side:{-1.f,1.f})
            block(mesh,{x,side*.78f*reach,.27f},{.11f,.031f,.12f},teak);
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
    place(motorStart,boat.motorRotation(),Vector3Scale(boat.motorPosition(),unitsPerMeter));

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
