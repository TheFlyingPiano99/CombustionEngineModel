namespace equipment {
constexpr auto enamel=Coachwork::green,edge=Coachwork::dark,iron=Coachwork::iron,rubber=Coachwork::black;
constexpr auto fastener=Coachwork::fastener;
constexpr Vector4 red{.54f,.105f,.042f,-.35f},cream{.87f,.67f,.36f,-.29f};
void shaft(Mesh& m,float x,float z,float r,float width,Vector4 paint,float y=0) {
    tube(m,{x,y-width,z},{x,y+width,z},r,r,paint,true,24);
}
void wheel(Mesh& m,float r,bool gear) {
    shaft(m,0,0,r,.028f,gear?iron:brass);
    shaft(m,0,0,r*.78f,.033f,edge);
    shaft(m,0,0,r*.34f,.048f,steel);
    for(int i=0;i<16;++i) {
        float a=tau*i/16;
        if(gear) box(m,{r*std::cos(a),0,r*std::sin(a)},{.014f,.026f,.009f},brass,MatrixRotateY(-a));
        if(i%2==0) shaft(m,r*.57f*std::cos(a),r*.57f*std::sin(a),.009f,.039f,fastener);
    }
}
Parts crane() {
    Parts parts;
    auto& base=parts["Base"];
    auto& turn=parts["Turntable"];
    for(float side:{-1.f,1.f}) {
        box(base,{0,side*.37f,.06f},{1.17f,.08f,.06f},edge);
        for(int i=-4;i<=4;++i)
            tube(base,{i*.26f,side*.37f,.12f},{i*.26f,side*.37f,.143f},.023f,.023f,fastener,true,6);
        box(turn,{-.07f,.226f*side,.61f},{.16f,.034f,.32f},enamel,MatrixRotateY(.21f));
        tube(turn,{-.51f,.22f*side,.32f},{0,.22f*side,.86f},.044f,.058f,edge);
        shaft(turn,0,.86f,.095f,.04f,brass,.237f*side);
        shaft(turn,0,.86f,.053f,.045f,iron,.237f*side);
    }
    for(int i=0;i<3;i++) {
        float z=.12f+i*.052f;
        tube(base,{0,0,z},{0,0,z+.052f},.51f,.51f,i==1?brass:iron,true,36);
    }
    for(int i=0;i<48;++i) {
        float a=tau*i/48;
        box(base,{.515f*std::cos(a),.515f*std::sin(a),.19f},{.022f,.016f,.033f},steel,MatrixRotateZ(a));
    }
    tube(turn,{0,0,.276f},{0,0,.368f},.51f,.48f,enamel,true,36);
    box(turn,{-.55f,0,.323f},{.31f,.43f,.056f},edge);
    for(int i=0;i<5;i++) box(turn,{-.721f,0,.422f+.072f*i},{.115f,.395f,.033f},i==3?cream:enamel);
    for(float s:{-1.f,1.f}) {
        tube(turn,{-.72f,.30f*s,.38f},{-.72f,.30f*s,.786f},.024f,.024f,fastener,true,6);
        box(turn,{-.38f,.272f*s,.446f},{.074f,.029f,.11f},iron);
        shaft(turn,-.38f,.51f,.064f,.04f,brass,.28f*s);
    }
    // Bearing pedestals, sheave cheeks and motor housings.
    box(turn,{0,.548f,.336f},{.16f,.137f,.04f},edge);
    tube(turn,{0,.61f,.21f},{0,.61f,.53f},.047f,.047f,steel);
    tube(turn,{0,.61f,.383f},{0,.61f,.597f},.104f,.104f,enamel);
    tube(turn,{0,.61f,.597f},{0,.61f,.614f},.102f,.087f,brass);
    shaft(turn,0,.86f,.04f,.36f,steel);
    for(float side:{-1.f,1.f}) {
        for(int i=0;i<5;i++)
            box(turn,{-.738f,side*.399f,.431f+.07f*i},{.078f,.007f,.009f},iron);
        box(turn,{-.49f,side*.241f,.533f},{.07f,.033f,.11f},edge);
    }
    wheel(parts["SlewPinion"],.09f,true);
    wheel(parts["ElevationGear"],.124f,true);
    auto& boom=parts["Boom"];
    for(float s:{-1.f,1.f}) {
        for(float h:{-.112f,.112f})
            box(boom,{1.195f,s*.135f,h},{1.20f,.019f,.019f},enamel);
        for(int i=0;i<10;++i) {
            float x=.24f*i;
            float z=i%2?.11f:-.11f;
            tube(boom,{x,.135f*s,z},{x+.24f,.135f*s,-z},.018f,.018f,edge);
            shaft(boom,x,z,.024f,.025f,fastener,.143f*s);
        }
    }
    for(float x:{0.f,.14f,1.94f,2.24f,2.37f})
        box(boom,{x,0,0},{.042f,.16f,.143f},x>2?red:enamel);
    shaft(boom,0,.156f,.026f,.111f,fastener);
    shaft(boom,2.25f,-.08f,.021f,.235f,fastener);
    for(float side:{-1.f,1.f}) box(boom,{0,.075f*side,.123f},{.062f,.017f,.096f},red);
    auto& ext=parts["Extension"];
    box(ext,{-1.18f,0,0},{1.18f,.094f,.081f},steel);
    for(float s:{-1.f,1.f}) {
        box(ext,{-1.18f,s*.096f,0},{1.15f,.005f,.053f},edge);
        for(int j=0;j<12;++j) shaft(ext,-.18f*j-.09f,0,.015f,.005f,fastener,s*.104f);
        box(ext,{-.053f,s*.065f,0},{.119f,.018f,.076f},red);
    }
    for(int j=0;j<44;++j) box(ext,{-.05f*j,0,-.085f},{.016f,.032f,.012f},brass);
    for(float side:{-1.f,1.f}) box(ext,{0,.085f*side,.1f},{.063f,.015f,.132f},red);
    shaft(ext,0,.156f,.024f,.115f,fastener);
    wheel(parts["ExtensionPinion"],.073f,true);
    auto& drum=parts["Drum"];
    shaft(drum,0,0,.116f,.20f,iron);
    for(float y:{-.193f,.193f}) {
        shaft(drum,0,0,.17f,.014f,red,y);
        for(int i=0;i<6;++i) shaft(drum,.141f*std::cos(tau*i/6),.141f*std::sin(tau*i/6),.014f,.019f,fastener,y);
    }
    auto& brake=parts["BrakeLever"];
    tube(brake,{},{.14f,0,.20f},.022f,.017f,steel);
    sphere(brake,{.14f,0,.20f},.041f,red,12,8);
    shaft(parts["Wrap"],0,0,rig::drumRadius,.008f,steel);
    for(auto part:{"GuideSheave","TipSheave"}) wheel(parts[part],rig::sheave,false);
    tube(parts["Cable"],{},{0,0,1},.009f,.009f,iron,false,8);
    auto& block=parts["HookBlock"];
    tube(block,{0,0,-.15f},{},.05f,.034f,brass);
    for(int i=0;i<3;++i) box(block,{0,0,-.1f+.026f*i},{.056f,.044f,.013f},i==1?cream:red);
    auto& hook=parts["Hook"];
    Vector3 prev{0,0,.12f};
    for(int i=0;i<=12;++i) {
        float angle=2.45f+i*.37f;
        Vector3 p{.059f*std::cos(angle),0,.017f+.061f*std::sin(angle)};
        tube(hook,prev,p,.018f,.018f,steel,false,12);
        sphere(hook,p,.018f,steel,12,8);
        prev=p;
    }
    tube(parts["Latch"],{},{.048f,0,-.064f},.009f,.009f,brass);
    return parts;
}
Parts trailer() {
    Parts parts;
    auto& frame=parts["Frame"];
    auto& deck=parts["Deck"];
    for(int i=-5;i<=5;++i)
        box(deck,{0,i*.177f,rig::floor-.038f},{1.5f,.087f,.038f},i%2?Coachwork::oak:Coachwork::piping);
    for(float x:{-1.42f,-.87f,-.26f,.48f,1.42f})
        box(frame,{x,0,.766f},{.052f,.97f,.038f},edge);
    box(deck,{1.465f,0,.975f},{.035f,.97f,.095f},Coachwork::oak);
    for(float s:{-1.f,1.f}) {
        box(frame,{0,s*.49f,.671f},{1.49f,.066f,.064f},enamel);
        box(frame,{0,s*.977f,.808f},{1.5f,.022f,.05f},edge);
        tube(frame,{1.14f,.49f*s,.68f},{2.63f,0,.49f},.065f,.048f,enamel,true,8);
        for(int i=-4;i<=4;++i) shaft(frame,.34f*i,.81f,.018f,.01f,fastener,.999f*s);
        for(float x:{-.79f,.27f}) box(frame,{x,s*.49f,.565f},{.048f,.055f,.062f},iron);
        box(frame,{-1.5f,.74f*s,.735f},{.03f,.12f,.064f},iron);
        tube(frame,{-1.53f,.74f*s,.735f},{-1.551f,.74f*s,.735f},.046f,.041f,red);
        for(float x:{-1.25f,1.25f}) {
            for(float dx:{-.065f,.065f}) tube(frame,{x+dx,.962f*s,.814f},{x+dx,1.046f*s,.814f},.016f,.016f,iron);
            tube(frame,{x-.065f,1.046f*s,.814f},{x+.065f,1.046f*s,.814f},.018f,.018f,brass);
        }
    }
    for(int j=0;j<24;++j) {
        auto point=[](float a){return Vector3{.085f*std::cos(a),.085f*std::sin(a),0};};
        tube(parts["Ring"],point(tau*j/24),point(tau*(j+1)/24),.023f,.023f,steel);
    }
    shaft(frame,rig::leg.x,.49f,.055f,.26f,fastener);
    for(float s:{-1.f,1.f}) {
        tube(frame,{rig::leg.x,s*.22f,.49f},{2.08f,s*.18f,.57f},.025f,.025f,iron);
        for(float end:{-1.f,1.f}) {
            float x=rig::axle+.528f*end;
            shaft(frame,x,.507f,.044f,.058f,edge,s*.49f);
            shaft(frame,x,.507f,.021f,.066f,fastener,s*.49f);
        }
    }
    tube(parts["Leg"],{},{0,0,-.46f},.04f,.035f,iron);
    box(parts["Leg"],{0,0,-.475f},{.105f,.105f,.015f},edge);
    shaft(parts["Axle"],0,0,.055f,.844f,iron);
    auto& rim=parts["Wheel"];
    shaft(rim,0,0,.345f,.103f,rubber);
    for(float s:{-1.f,1.f}) {
        shaft(rim,0,0,.244f,.018f,cream,s*.097f);
        shaft(rim,0,0,.214f,.022f,enamel,s*.097f);
        shaft(rim,0,0,.088f,.04f,iron,s*.1f);
        for(int i=0;i<8;i++) {
            float a=tau*i/8;
            shaft(rim,.144f*std::cos(a),.144f*std::sin(a),.036f,.023f,edge,s*.10f);
            shaft(rim,.065f*std::cos(a),.065f*std::sin(a),.016f,.041f,fastener,s*.104f);
        }
    }
    for(int i=0;i<40;i++) {
        float a=tau*i/40;
        box(rim,{.345f*std::cos(a),0,.345f*std::sin(a)},{.01f,.098f,.018f},rubber,MatrixRotateY(-a));
    }
    for(int i=0;i<5;i++) box(parts["Spring"],{0,0,.07f+i*.016f},{.31f+i*.056f,.041f,.008f},iron);
    tube(parts["Damper"],{},{0,0,.17f},.031f,.031f,red);
    tube(parts["Rod"],{},{0,0,-.215f},.018f,.018f,steel);
    return parts;
}
}
