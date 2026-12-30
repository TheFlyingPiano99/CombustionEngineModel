void launchParts(Parts& parts) {
    Mesh mesh;
    constexpr Vector4 jade{.065f,.29f,.30f,-.35f}, blue{.042f,.15f,.21f,0},
        ivory{.89f,.78f,.56f,0}, red{.73f,.13f,.065f,0}, honey{.62f,.34f,.13f,0},
        teak{.34f,.17f,.083f,0}, amber{1,.59f,.16f,.6f};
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
    mesh.swap(parts["Hull"]);
    for(float side : {-1.f,1.f}) {
        const auto pin=workshop::Rowing::lock(side);
        const auto post=Vector3Scale(pin,unitsPerMeter);
        tube(mesh,Vector3Subtract(post,meters(0,0,.098f)),Vector3Subtract(post,meters(0,0,.026f)),
             .018f*unitsPerMeter,.014f*unitsPerMeter,brass);
        for(float ear:{-1.f,1.f})
            tube(mesh,Vector3Add(post,meters(ear*.029f,0,-.04f)),Vector3Add(post,meters(ear*.049f,0,.043f)),
                 .012f*unitsPerMeter,.009f*unitsPerMeter,brass);
        // Striped sun awning over the forward bench, hardwood stanchions.
        for(float x:Hull::posts) {
            const bool onBench=x>1;
            const float y=Hull::postY(x,side);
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
    rod(mesh,{.12f,0,1.87f},{.12f,0,1.61f},.009f,dark);
    mesh.swap(parts["Deck"]);
    const auto pennant=meters(1, 0,2.29f);
    tri(mesh,meters(1.65f,0,2.45f),meters(1.65f,0,2.12f),pennant,red);
    tri(mesh,pennant,meters(1.65f,0,2.12f),meters(1.65f,0,2.45f),red);
    for(auto& v:mesh) if(v.position.x==pennant.x) v.part=1;
    mesh.swap(parts["Pennant"]);
    constexpr std::array<float,3> top{.12f,0,1.61f},bottom{.12f,0,1.44f};
    rod(parts["Lantern"],top,bottom,.083f,{.42f,.25f,.095f,0});
    rod(parts["LanternLit"],top,bottom,.083f,amber);
    for(float z:{1.44f,1.61f})rod(mesh,{.12f,0,z},{.12f,0,z+.022f},.092f,dark);

    // Brass fairleads and a geared winch on a transom shelf.
    using Rig=workshop::BoatRig;
    for(auto eye:Rig::eyes) {
        rod(mesh,{eye.x,eye.y,eye.z-.18f},{eye.x,eye.y,eye.z},.031f,brass);
        rod(mesh,{eye.x-.065f,eye.y,eye.z},{eye.x+.065f,eye.y,eye.z},.024f,brass);
    }
    block(mesh,{-1.96f,.44f,.53f},{.18f,.255f,.044f},teak);
    mesh.swap(parts["Fairleads"]);
    block(parts["DistantMotor"],{-2.03f,0,.65f},{.16f,.14f,.16f},dark);
    block(parts["Gimbal"],{-2.03f,0,.51f},{.07f,.13f,.065f},dark);
    constexpr auto tank=Hull::tank;
    castBox(mesh,meters(tank.centre.x,tank.centre.y,tank.centre.z),
            meters(.5f*tank.size.x,.5f*tank.size.y,.5f*tank.size.z),red);
    rod(mesh,{-.13f,0,.10f},{-.13f,0,.13f},.028f,brass);
    rod(mesh,{-.13f,0,0},{0,0,0},.023f,dark);
    mesh.swap(parts["Tank"]);
    // Carry the tiller on the casting, clear of the expansion chamber.
    rod(mesh,{.026f,-.034f,.045f},Hull::tillerMount,.011f,dark);
    rod(mesh,Hull::tillerMount,Hull::tillerEnd,.018f,steel);
    rod(mesh,{-.60f,-.20f,.045f},{-.80f,-.225f,.045f},.026f,dark);
    mesh.swap(parts["Tiller"]);
    tube(parts["Shaft"],{},{0,0,1},.013f*unitsPerMeter,.013f*unitsPerMeter,steel);
    rod(parts["Collar"],{},{.042f,0,0},.022f,dark);
    for(float side:{-1.f,1.f}) {
        using Row=workshop::Rowing;
        const Row::Oar oar{{},{1,0,0},{0,1,0},{0,0,side}};
        const auto point=[&](float s,float edge=0,float offset=0) {
            return Vector3Scale(oar.point(s,edge,offset),unitsPerMeter);
        };
        const auto turn=[&](float a,float b,float r,float t,Vector4 paint) {
            tube(mesh,point(a),point(b),r*unitsPerMeter,t*unitsPerMeter,paint);
        };
        turn(Row::grip,-.63f,.019f,.017f,teak);
        turn(-.63f,0,.019f,.026f,honey);
        turn(0,Row::shoulder+.05f,.026f,.018f,honey);
        turn(-.13f,.12f,.029f,.029f,teak);
        turn(-.092f,-.062f,.042f,.042f,brass);
        // Loft the spoon through lenticular sections, with a curved face,
        // reinforced spine and painted tip. Both faces are solid geometry.
        struct Section { float s,width,thick,cup; };
        constexpr Section blade[]={{Row::shoulder,.019f,.018f,0},{1.50f,.063f,.016f,.007f},
            {1.70f,.084f,.011f,.019f},{1.85f,.092f,.009f,.016f},{1.89f,.092f,.008f,.013f},
            {1.96f,.089f,.007f,.005f},{Row::tip,.066f,.006f,0}};
        const auto edge=[&](Section p,int i) {
            const float a=(i%12)*tau/12;
            return point(p.s,p.width*std::cos(a),p.cup+p.thick*std::sin(a));
        };
        for(size_t j=1;j<std::size(blade);++j) {
            const auto a=blade[j-1],b=blade[j];
            const auto inside=Vector3Lerp(point(a.s,0,a.cup),point(b.s,0,b.cup),.5f);
            for(int i=0;i<12;++i) {
                const auto color=j==4 ? ivory : j>4 ? jade : i%6==2 ? teak : honey;
                outwardQuad(mesh,edge(a,i),edge(a,i+1),edge(b,i+1),edge(b,i),inside,color);
            }
        }
        for(auto end:{blade[0],blade[std::size(blade)-1]}) for(int i=0;i<12;++i) {
            const bool outer=end.s==Row::tip;
            auto a=edge(end,i),b=edge(end,i+1);
            if(outer!=(side>0)) std::swap(a,b);
            tri(mesh,point(end.s),a,b,outer ? jade : honey);
        }
        mesh.swap(parts[side>0 ? "OarLeft" : "OarRight"]);
    }
}

void fishingParts(Parts& parts) {
    constexpr Vector4 jade{.065f,.29f,.30f,-.35f},ivory{.89f,.78f,.56f,0},
                      red{.73f,.13f,.065f,0},teak{.34f,.17f,.083f,0};
    for(int i=1;i<=12;++i) {
        const float t=i/12.f;
        tube(parts["Rod"+std::to_string(i)],{},{0,0,1},(.021f-.014f*t)*unitsPerMeter,
             (.020f-.014f*t)*unitsPerMeter,i<4?teak:dark);
    }
    sphere(parts["Reel"],{},.068f*unitsPerMeter,brass,10,6);
    tube(parts["Line"],{},{0,0,1},.003f*unitsPerMeter,.003f*unitsPerMeter,ivory);
    sphere(parts["Float"],{},.067f*unitsPerMeter,red,12,8);
    tube(parts["Float"],{},meters(0,0,.13f),.018f*unitsPerMeter,.012f*unitsPerMeter,ivory);
    tube(parts["Leader"],{},{0,0,1},.004f*unitsPerMeter,.004f*unitsPerMeter,ivory);
    tube(parts["FishHead"],{},{0,0,1},.02f*unitsPerMeter,.09f*unitsPerMeter,jade);
    tube(parts["FishBody"],{},{0,0,1},.09f*unitsPerMeter,.025f*unitsPerMeter,steel);
    tube(parts["Tail"],{},meters(0,0,-.10f),.018f*unitsPerMeter,.084f*unitsPerMeter,red,true,4);
    for(float s:{-1.f,1.f}) sphere(parts["Eyes"],meters(.051f*s,0,-.085f),.013f*unitsPerMeter,dark,8,6);
}
