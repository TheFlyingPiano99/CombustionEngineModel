static Vector3 lensTint(Car::Lamp kind) {
    if(kind==Car::Lamp::head) return {1,.81f,.49f};
    if(kind==Car::Lamp::reverse) return {1,.90f,.71f};
    return {1,.023f,.009f};
}

// Roll each exhaust down ahead of the front crossmember, then turn
// out under the rail. The two collectors share one side of the engine.
void truckDownpipe(Mesh& mesh,unsigned bank,Vector3 joint) {
    const auto port=collectorSeats[bank];
    const Vector3 upper=bank?Vector3{1.425f,-.246f,1.018f}:Vector3{1.277f,-.171f,.992f};
    const Vector3 lower=bank?Vector3{1.344f,.193f,.524f}:Vector3{1.277f,-.161f,.524f};
    const auto socket=exhaustSocket(joint);
    // Sweep from the socket towards the engine. Start with the same
    // polygon phase as the straight exhaust to avoid a split seam.
    constexpr int sides=12;
    std::array<EngineSceneVertex,sides> previous;
    Vector3 radial{0,0,-1},last{1,0,0};
    bool first=true;
    auto ring=[&](Vector3 centre,Vector3 tangent) {
        radial=Vector3RotateByQuaternion(radial,QuaternionFromVector3ToVector3(last,tangent));
        last=tangent;
        auto across=Vector3CrossProduct(tangent,radial);
        std::array<EngineSceneVertex,sides> next;
        for(int i=0;i<sides;++i) {
            float a=tau*i/sides;
            auto n=Vector3Add(Vector3Scale(radial,std::cos(a)),Vector3Scale(across,std::sin(a)));
            next[i]={Vector3Add(centre,Vector3Scale(n,tailpipeRadius)),n,steel,bank};
        }
        if(!first) for(int i=0;i<sides;++i) {
            int j=(i+1)%sides;
            smoothQuad(mesh,previous[i],previous[j],next[j],next[i]);
        }
        previous=next;
        first=false;
    };
    auto bend=[&](Vector3 entry,Vector3 corner,Vector3 exit,int steps) {
        for(int step=0;step<=steps;++step) {
            float t=float(step)/steps;
            auto a=Vector3Lerp(entry,corner,t),b=Vector3Lerp(corner,exit,t);
            ring(Vector3Lerp(a,b,t),Vector3Normalize(Vector3Subtract(b,a)));
        }
    };
    auto towards=[](Vector3 p,Vector3 q,float distance) {
        return Vector3Add(p,Vector3Scale(Vector3Normalize(Vector3Subtract(q,p)),distance));
    };
    bend(socket,joint,towards(joint,lower,.10f),5);
    // Cross under the sump and above the propeller shaft on the far bank.
    const Vector3 middle=bank?Vector3{1.415f,-.172f,.752f}:Vector3Lerp(lower,upper,.55f);
    bend(towards(lower,joint,.145f),lower,towards(lower,middle,.145f),8);
    if(bank) bend(towards(middle,lower,.088f),middle,towards(middle,upper,.088f),5);
    else ring(middle,Vector3Normalize(Vector3Subtract(upper,lower)));
    bend(towards(upper,middle,.085f),upper,towards(upper,port,.085f),7);
    ring(port,Vector3Normalize(Vector3Subtract(port,upper)));
}

void vehicleParts(Parts& parts,const Car& t) {
    constexpr auto paint=Coachwork::green,fastener=Coachwork::fastener,iron=Coachwork::iron;
    const auto& coach=[&]() -> const Coachwork& {
        if(t.hasWinch()) { static const Coachwork truckBody; return truckBody; }
        return Passenger::stock(t.livery.model);
    }();
    auto& body=parts["Body"];
    body=coach.body;
    parts["Glass"]=coach.panes;
    for(auto& v:body) {
        const auto m=v.material;
        if(m.w==paint.w && m.x==paint.x && m.y==paint.y) v.part=bodyPaint;
        const auto d=Coachwork::dark;
        if(m.w==d.w && m.x==d.x && m.y==d.y) v.part=wingPaint;
    }
    if(t.hasWinch()) {
        Coachwork::controls(parts);
        parts["Bed"]=coach.bed;
        auto& p=parts["Pintle"];
        box(p,{-3.22f,0,.46f},{.13f,.106f,.043f},iron);
        tube(p,{-3.38f,0,.414f},{-3.38f,0,.55f},.037f,.031f,fastener);
        tube(p,{-3.38f,0,.415f},{-3.25f,0,.415f},.046f,.046f,iron);
        box(parts["PintleLatch"],{-.065f,0,0},{.097f,.037f,.018f},iron);
        tube(parts["PintleLatch"],{0,-.055f,0},{0,.055f,0},.023f,.023f,fastener);
    }
    else {
        Passenger::paint(body,0,t);
        Passenger::controls(parts["Instruments"],t,false,&parts);
    }
    auto& mesh=parts["Lights"];
    auto bar=[&](Vector3 a,Vector3 d,float r,Vector4 color,int sides=8) {
        tube(mesh,a,d,r,r,color,true,sides);
    };
    for(size_t i=0;i<t.bulbs.size();++i) {
        const auto& bulb=t.bulbs[i];
        const bool front=bulb.kind==Car::Lamp::head;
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
        const auto start=mesh.size();
        bar(socket,face,t.hasWinch() ? (front?.123f:.059f) : (front?.086f:.032f),{tint.x,tint.y,tint.z,0},16);
        for(auto j=start;j<mesh.size();++j) mesh[j].part=uint32_t(i+1);
    }
    const auto link=[&](const char* name,float r,Vector4 color) {
        tube(parts[name],{},{0,0,1},r,r,color,true,8);
    };
    if(!t.hasWinch()) link("Downpipe",.016f,steel);
    auto& exhaust=parts["Exhaust"];
    for(int i=0;i<2;++i) {
        const auto rim=tailpipeRim(t.hasWinch(),t.exhaustX(),i);
        const auto joint=exhaustJoint(t.hasWinch(),rim);
        if(t.hasWinch()) {
            truckDownpipe(parts["Downpipe"],i,joint);
            tube(exhaust,exhaustSocket(joint),rim,tailpipeRadius,tailpipeRadius,steel,false,12);
            tube(exhaust,Vector3Add(rim,{.012f,0,0}),rim,tailpipeRadius+.002f,tailpipeRadius+.002f,
                 steel,false,12,.004f);
            tube(exhaust,Vector3Add(rim,{.042f,0,0}),Vector3Add(rim,{.038f,0,0}),
                 tailpipeRadius,tailpipeRadius,Coachwork::black,true,12);
            tube(exhaust,{-.47f,rim.y,rim.z},{-1.23f,rim.y,rim.z},.093f,.093f,iron,true,8);
        } else {
            tube(exhaust,joint,rim,.016f,.016f,steel,true,8);
            if(i==0)
                tube(exhaust,{-.3f,.20f,.24f},{-.77f,.20f,.24f},.062f,.062f,iron,true,8);
        }
    }
    link("Axle",t.hasWinch()?.064f:.035f,iron);
    link("Differential",t.hasWinch()?.161f:.095f,iron);
    link("DriveShaft",t.hasWinch()?.046f:.026f,steel);
    if(t.hasWinch()) {
        link("Arm",.034f,steel);
        link("Eye",.048f,iron);
        link("ShockBody",.047f,iron);
        link("ShockShaft",.023f,steel);
    } else link("LeafSpring",.012f,iron);
    for(float side:{1.f,-1.f}) {
        auto& wheel=parts[side>0 ? "WheelLeft" : "WheelRight"];
        constexpr Vector4 tread{.056f,.053f,.049f,0};
        if(!t.hasWinch()) {
            Passenger::wheel(wheel,t,t.axles[0].wheels[0],side,tread,false,&parts);
            for(auto& v:wheel) {
                if(v.material.x==tread.x && v.material.y==tread.y) v.part|=rubberTread;
                if(v.material.w==-.48f) v.part|=wingPaint;
            }
        } else {
            constexpr float width=.11f;
            tube(wheel,{0,-width,0},{0,width,0},.454f,.454f,tread,true,24);
            for(auto& v:wheel) v.part=contact|rubberTread|widen;
            for(int j=0;j<20;++j) {
                const auto first=wheel.size();
                float angle=tau*j/20;
                box(wheel,{.461f*std::sin(angle),0,.461f*std::cos(angle)},
                    {.045f,width+.009f,.019f},tread,MatrixRotateY(angle));
                for(auto i=first;i<wheel.size();++i)
                    wheel[i].part=contact|rubberTread|spin|widen|(j%3 ? 0u : mudLug);
            }
            const auto hub=wheel.size();
            tube(wheel,{0,0,0},{0,side*(width+.012f),0},.261f,.261f,iron,true,18);
            tube(wheel,{0,side*width,0},{0,side*(width+.035f),0},.212f,.212f,paint,true,18);
            tube(wheel,{0,side*width,0},{0,side*(width+.095f),0},.095f,.095f,steel,true,8);
            const auto bolts=wheel.size();
            for(int j=0;j<6;++j) {
                const float angle=tau*j/6;
                box(wheel,{.152f*std::cos(angle),side*(width+.041f),-.152f*std::sin(angle)},
                    {.017f,.012f,.017f},fastener,MatrixRotateY(angle));
            }
            for(auto i=hub;i<wheel.size();++i) {
                if(wheel[i].position.y!=0) wheel[i].part=widen;
                if(i>=bolts) wheel[i].part|=spin;
            }
        }
    }
}

void trafficParts(Parts& parts,Car* jig,bool light) {
    const auto& c=jig->spec();
    EngineScene::TrafficModel out;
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
    const std::string prefix=light ? "Road" : "Traffic";
    parts[prefix+"Body"]=std::move(out.body);
    parts[prefix+"Glass"]=std::move(out.panes);
    parts[prefix+"Wheel"]=std::move(out.wheel);
}
