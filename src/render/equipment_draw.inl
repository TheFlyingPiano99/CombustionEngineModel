namespace {
Vector3 rigPoint(rig::Vec3 p) {return {p.x,p.y,p.z};}

void drawCrane(Mesh& mesh,const Car& t,Matrix attitude) {
    auto& c=t.crane;
    const auto& m=fbx::asset("truck-crane");
    const auto turn=MatrixRotateZ(PI+c.slew);
    const auto arm=MatrixMultiply(MatrixRotateY(-c.elevation),turn);
    const auto base=rigPoint(rig::spindle);
    const auto heel=rigPoint(rig::spindle+rig::heel);
    auto table=[&](Vector3 p){return Vector3Add(base,Vector3Transform(p,turn));};
    auto along=[&](Vector3 p){return Vector3Add(heel,Vector3Transform(p,arm));};
    const auto tip=rigPoint(c.jibEnd());
    auto roll=[](float angle,Matrix frame){return MatrixMultiply(MatrixRotateY(angle),frame);};
    m.append(mesh,"Base",base);
    m.append(mesh,"Turntable",base,turn);
    m.append(mesh,"SlewPinion",table({0,.61f,.195f}),
        MatrixMultiply(MatrixRotateX(PI/2),MatrixRotateZ(PI+c.slew*6.66f)));
    m.append(mesh,"Boom",heel,arm);
    m.append(mesh,"ElevationGear",table({0,.332f,.86f}),roll(4*c.elevation,turn));
    m.append(mesh,"ExtensionPinion",along({2.25f,.189f,-.08f}),roll(-.5f*c.extension/.073f,arm));
    m.append(mesh,"Extension",along({rig::nested+.5f*c.extension,0,0}),arm);
    m.append(mesh,"Extension",tip,MatrixMultiply(Matrix{1,0,0,0, 0,.75f,0,0, 0,0,.74f,0, 0,0,0,1},arm));
    const auto drum=table(rigPoint(rig::drum));
    const float spin=c.payout/rig::drumRadius;
    m.append(mesh,"Drum",drum,roll(spin,turn));
    m.append(mesh,"BrakeLever",table({-.38f,-.33f,.51f}),roll(c.drive[3]?-.48f:0.f,turn));
    const float turns=(15-c.payout)/(tau*rig::drumRadius);
    auto winding=[](float n){return -.16f+.018f*n;};
    for(int i=0;i<int(turns);++i)
        m.append(mesh,"Wrap",table({rig::drum.x,winding(i),rig::drum.z}),roll(spin,turn));
    const auto guide=along({0,0,rig::guideHeight});
    const auto top=along({rig::nested+c.extension,0,rig::guideHeight});
    m.append(mesh,"GuideSheave",guide,roll(c.payout/rig::sheave,arm));
    m.append(mesh,"TipSheave",top,roll(c.freeLength()/rig::sheave,arm));
    auto wire=[&](Vector3 a,Vector3 b){stretch(mesh,m.require("Cable"),a,b);};
    // Outer common tangent in the turntable plane. Follow the groove
    // around each wheel before joining the simulated free span.
    const auto radial=[&](Vector3 centre,float radius,float angle) {
        return Vector3Add(centre,Vector3Transform({-radius*std::sin(angle),0,radius*std::cos(angle)},turn));
    };
    const auto arc=[&](Vector3 centre,float start,float end) {
        auto p=radial(centre,rig::sheave,start);
        const int steps=std::max(1,int(std::ceil(std::abs(end-start)*4)));
        for(int i=1;i<=steps;++i) {
            auto q=radial(centre,rig::sheave,std::lerp(start,end,float(i)/steps));
            wire(p,q);
            p=q;
        }
    };
    const float dx=-rig::guideHeight*std::sin(c.elevation)-rig::drum.x;
    const float dz=rig::heel.z+rig::guideHeight*std::cos(c.elevation)-rig::drum.z;
    const float lead=std::atan2(dz,dx)+std::asin((rig::sheave-rig::drumRadius)/std::hypot(dx,dz));
    const auto feed=table({rig::drum.x,winding(turns),rig::drum.z});
    wire(radial(feed,rig::drumRadius,lead),radial(guide,rig::sheave,lead));
    arc(guide,lead,c.elevation);
    wire(radial(guide,rig::sheave,c.elevation),radial(top,rig::sheave,c.elevation));
    arc(top,c.elevation,-PI/2);
    if(c.broken) return;
    auto inverse=MatrixTranspose(attitude);
    auto local=[&](rig::Vec3 p) {
        return Vector3Transform(rigPoint(p-rig::Vec3{t.x,t.y,t.body.z}),inverse);
    };
    auto throat=c.secured?Vector3Subtract(rigPoint(c.tip()),{0,0,c.freeLength()+rig::block}):local(c.hook.position);
    auto down=c.secured?Vector3{0,0,rig::block}:Vector3Transform({0,0,rig::block},inverse);
    auto block=Vector3Add(throat,down);
    Vector3 p=rigPoint(c.tip());
    if(!c.secured) for(int i=1;i<Winch::links;++i) {
        auto q=local(c.rope.origin+c.rope.nodes[i]);
        wire(p,q);
        p=q;
    }
    wire(p,block);
    auto swivel=c.secured?turn:MatrixMultiply(MatrixRotateZ(c.swivel),inverse);
    m.append(mesh,"HookBlock",block,swivel);
    m.append(mesh,"Hook",throat,swivel);
    m.append(mesh,"Latch",Vector3Add(throat,Vector3Transform({0,0,.116f},swivel)),
        roll(c.attached()?0.f:-.9f,swivel));
}

void drawFlatbed(Mesh& mesh,const Flatbed& bed) {
    auto& m=fbx::asset("flatbed-trailer");
    const auto start=mesh.size();
    auto turn=MatrixRotateZ(bed.heading);
    auto pose=MatrixMultiply(MatrixMultiply(MatrixRotateX(bed.roll),MatrixRotateY(-bed.pitch)),turn);
    auto origin=rigPoint(bed.frame().p);
    auto world=[&](rig::Vec3 p){return Vector3Add(origin,Vector3Transform(rigPoint(p),pose));};
    for(auto part:{"Deck","Frame"}) m.append(mesh,part,origin,pose);
    m.append(mesh,"Ring",world(rig::eye),pose);
    m.append(mesh,"Leg",world(rig::leg),MatrixMultiply(MatrixRotateY(bed.fold*1.52f),pose));
    auto axle=world({rig::axle,0,0});
    axle.z=.5f*(bed.wheels[0].height+bed.wheels[1].height);
    auto beam=MatrixMultiply(MatrixRotateX(std::atan2(bed.wheels[0].height-bed.wheels[1].height,2*rig::track)),turn);
    m.append(mesh,"Axle",axle,beam);
    for(int i=0;i<2;++i) {
        float s=i?-1.f:1.f;
        auto at=[&](float y){return Vector3Add(axle,Vector3Transform({0,y*s,0},beam));};
        m.append(mesh,"Wheel",at(rig::track),MatrixMultiply(MatrixRotateY(bed.wheels[i].spin),beam));
        m.append(mesh,"Spring",at(.49f),beam);
        m.append(mesh,"Damper",at(.59f),beam);
        m.append(mesh,"Rod",world({rig::axle,.59f*s,.65f}),pose);
    }
    for(size_t j=start;j<mesh.size();++j) mesh[j].position=Vector3Scale(mesh[j].position,test_stand::unitsPerMeter);
}
}
