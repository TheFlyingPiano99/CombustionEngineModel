// Uses the workshop mesh primitives. Author in metres about the waterline,
// pose the screw inside the motor frame, then place the whole launch.
Vector3 EngineScene::boatPosition() const {
    auto p=meters(boatDatumX()+boat.x,boat.y,boat.originHeight());
    p.z+=terrainGrid.empty() ? (hall.floor_m-1.2f)*unitsPerMeter : terrainHeightAt(p);
    return p;
}

static std::optional<float> pickSurface(Vector3 eye,Vector3 direction,std::span<const EngineSceneVertex> vertices);

std::optional<float> EngineScene::pickBoat(Vector3 eye, Vector3 direction) const {
    if(boat.aboard || truck.driving) return {};
    return pickMesh(eye,direction,boatStart,boatEnd);
}

std::optional<float> EngineScene::pickTruck(Vector3 eye, Vector3 direction) const {
    if(boat.aboard || truck.driving) return {};
    auto hit=pickMesh(eye,direction,truckStart,truckEnd);
    auto pane=pickMesh(eye,direction,truckGlassStart,truckGlassEnd);
    return pane && (!hit || *pane<*hit) ? pane : hit;
}

std::optional<EngineScene::FlightHit> EngineScene::pickFlightTarget(Vector3 eye,Vector3 direction) const {
    if(planetOverview || remoteFlight()) return {};
    std::optional<FlightHit> closest;
    const auto test=[&](FlightTarget target,size_t first,size_t end) {
        const auto hit=pickMesh(eye,direction,first,end);
        if(hit && (!closest || *hit<closest->distance)) closest=FlightHit{target,*hit};
    };
    test(FlightTarget::truck,truckStart,truckEnd);
    test(FlightTarget::truck,truckGlassStart,truckGlassEnd);
    test(FlightTarget::boat,boatStart,boatEnd);
    // The stand and lamp precede the vehicles; the hall and propeller
    // follow them. Use the actual meshes so open doors remain clickable through.
    test(FlightTarget::hangar,0,boatStart);
    test(FlightTarget::hangar,hangarStart,meshVertexCount);
    // Test the same captured geometry even when only the card is drawn.
    for(int card=hangarCard;card<=boatCard;++card) if(!batches[card].empty()) {
        const auto& item=batches[card].front();
        const auto p=item.positionAngle;
        const auto back=MatrixRotateZ(-p.w);
        const auto& src=captures[card-hangarCard];
        if(!src) continue;
        const auto hit=pickSurface(Vector3Transform(Vector3Subtract(eye,{p.x,p.y,p.z}),back),
                                   Vector3Transform(direction,back),src->mesh);
        if(hit && (!closest || *hit<closest->distance))
            closest=FlightHit{card==hangarCard ? FlightTarget::hangar : card==truckCard ? FlightTarget::truck :
                              FlightTarget::boat,*hit};
    }
    return closest;
}

void EngineScene::takeControl(FlightTarget target) {
    // A click is not a request to recover either vehicle to its home berth.
    if(truck.driving && target!=FlightTarget::truck) truck.parkInPlace();
    if(boat.aboard && target!=FlightTarget::boat) {
        boat.moor();
        fishing.stow();
    }
    if(target==FlightTarget::boat && !boat.aboard) boat.board();
    if(target==FlightTarget::truck) truck.driving=true;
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

void EngineScene::buildFishingBoat(Mesh& mesh) {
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
    constexpr std::array<float,3> top{.12f,0,1.61f},bottom{.12f,0,1.44f};
    rod(mesh,top,bottom,.083f,amber);
    for(float z:{1.44f,1.61f})rod(mesh,{.12f,0,z},{.12f,0,z+.022f},.092f,dark);

    // Beyond the lantern's reach the engine is a few pixels across.
    // Keep the hull, rigging and motor silhouette, not the internal fittings.
    if(captures[boatCard-hangarCard] && Vector3Distance(observer,boatPosition())>125*unitsPerMeter) {
        block(mesh,{-2.03f,0,.65f},{.16f,.14f,.16f},dark);
        place(first,boat.rotation(),boatPosition());
        return;
    }

    // Gimbal and long-tail drive. The XML casting, fins, intake and expansion
    // chamber use exactly the same mesh path as the bench engine.
    block(mesh,{-2.03f,0,.51f},{.07f,.13f,.065f},dark);
    const auto motorStart=mesh.size();
    shellParts(mesh,*boat.layout);
    Mesh glass;
    auto pipes=boat.layout->pipes;
    auto fuel=fuelSupplyRoutes(*boat.layout);
    pipe_mesh::seatAll(pipes,fuel,boat.rotor);
    // The expansion chamber feeds a hose, not an open rim on the motor.
    exteriorParts(mesh,glass,boat.rotor,{},Groups{},false,pipes);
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
    // Carry the tiller on the casting, clear of the expansion chamber.
    constexpr std::array<float,3> tillerMount{.026f,-.125f,.045f};
    rod(mesh,{.026f,-.034f,.045f},tillerMount,.011f,dark);
    rod(mesh,tillerMount,{-.76f,-.22f,.045f},.018f,steel);
    rod(mesh,{-.60f,-.20f,.045f},{-.80f,-.225f,.045f},.026f,dark);
    rod(mesh,{.085f,0,0},{boat.shaft-.018f,0,0},.013f,steel);
    for(float x:{.11f,.5f*boat.shaft,boat.shaft-.075f})
        rod(mesh,{x,0,0},{x+.042f,0,0},.022f,dark);
    const auto screw=mesh.size();
    buildPropeller(boat.rotor,mesh);
    place(screw,MatrixRotateX(boat.spin),{});
    const auto motor=boat.motorRotation();
    const auto pivot=boat.motorPosition();
    place(motorStart,motor,Vector3Scale(pivot,unitsPerMeter));

    // Bridge the moving engine and the fixed stern fitting in hull space.
    // Start tangent to the XML stub, then bend down below the tiller.
    const auto outlets=exhaustOutlets(boat.rotor);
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

    if(!captures[boatCard-hangarCard]) capture(boatCard,std::span(mesh).subspan(first));
    fishingGear(mesh,fishing,boat);
    const auto pose=boat.rotation();
    const auto origin=boatPosition();
    place(first,pose,origin);

    // Keep the source on the rocking launch, but the cube axes fixed in
    // world space. A small overlap leaves room for filtered taps at seams.
    const auto centre=Vector3Add(origin,Vector3Transform(Vector3Lerp(toScene(top),toScene(bottom),.5f),pose));
    const float distance=Vector3Distance(observer,centre)/unitsPerMeter;
    if(distance<120) {
        const float fade=std::min(1.f,(120-distance)/24);
        const auto color=Vector3Scale({1.f,.55f,.19f},1.7f*fade);
        constexpr Vector3 axes[]={{1,0,0},{-1,0,0},{0,1,0},{0,-1,0},{0,0,1},{0,0,-1}};
        auto& faces=lighting.lantern.emplace();
        for(size_t i=0;i<faces.size();++i) {
            const Vector3 up=i<4 ? Vector3{0,0,1} : Vector3{0,1,0};
            // Start beyond the luminous glass and its end fittings so the
            // lantern cannot occlude its own light, even when heeled.
            faces[i]={centre,axes[i],up,color,8*unitsPerMeter,46*DEG2RAD,false,
                      {256.f*i,1536,256,0},.15f};
        }
    }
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
            const auto* cell=&terrainMesh[6*(int(y)*terrainCells+int(x))];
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
            p.z=(nativeTerrain ? nativeTerrain->surface(p.x,p.y).value_or(ground) : ground)
                +unitsPerMeter*(wake.z+fade*swell);
            const EngineSceneVertex point{p,uv,{wake.x,wake.y,foam[j*n+i],-5}};
            if (i && j)
                mesh.insert(mesh.end(),{previous,row[i],point,previous,point,row[i-1]});
            previous=row[i];
            row[i]=point;
        }
    }
}
