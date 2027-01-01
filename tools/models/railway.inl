// Rail head datum, metres, +X towards the smokebox. See docs/railway.md.
namespace rail_art {
constexpr Vector4 iron{.036f,.042f,.048f,0},red{.47f,.046f,.024f,-.21f},
    pine{.044f,.137f,.088f,-.32f},cream{.92f,.755f,.45f,.12f},wood{.33f,.115f,.054f,0},
    glass{.065f,.145f,.17f,-.83f},slate{.105f,.122f,.137f,-.15f},oak{.46f,.198f,.071f,0},
    claret{.24f,.071f,.043f,-.2f},linen{.53f,.52f,.46f,0},lining{.66f,.45f,.17f,-.2f};

void beam(Mesh& m,Vector3 a,Vector3 b,float r,Vector4 paint) {
    tube(m,a,b,r,r,paint,true,6);
}

// Extrude a convex elevation through the indicated transverse interval.
void sheet(Mesh& m,float y,float half,std::initializer_list<Vector2> section,Vector4 paint) {
    auto point=[&](size_t i,int face) {
        auto q=section.begin()[i%section.size()];
        return Vector3{q.x,y+half*face,q.y};
    };
    for(size_t i=0;i<section.size();++i) {
        quad(m,point(i,-1),point(i,1),point(i+1,1),point(i+1,-1),paint);
        if(i>0 && i+1<section.size()) {
            tri(m,point(0,-1),point(i,-1),point(i+1,-1),paint);
            tri(m,point(0,1),point(i+1,1),point(i,1),paint);
        }
    }
}

void roof(Mesh& m,float x,float z,float half,float width,float rise,Vector4 paint) {
    for(int i=-6;i<6;++i) {
        float a=i/6.f,b=(i+1)/6.f;
        float slope=rise*(a*a-b*b),span=width/6;
        box(m,{x,width*(a+b)/2,z-.03f-rise*(a*a+b*b)/2},
            {half,std::hypot(slope,span)/2+.002f,.03f},paint,MatrixRotateX(std::atan2(slope,span)));
    }
}

void wheel(Mesh& m,float r,bool driven,bool pony=false) {
    auto paint=driven||pony?red:iron;
    // Rolled steel tyre, inner flange and painted cast centre. Local +Y is outboard.
    tube(m,{0,-.076f,0},{0,-.057f,0},r+.028f,r+.026f,slate,false,40,.068f);
    tube(m,{0,-.058f,0},{0,.06f,0},r,r-.004f,steel,false,40,.043f);
    tube(m,{0,-.053f,0},{0,.056f,0},r-.04f,r-.04f,paint,false,40,.045f);
    tube(m,{0,-.04f,0},{0,.085f,0},.156f,.128f,paint,true,16);
    tube(m,{0,.085f,0},{0,.099f,0},.096f,.085f,steel);
    int n=driven?16:pony?10:9;
    for(int i=0;i<n;++i) {
        auto rot=MatrixRotateY(tau*i/n);
        box(m,Vector3Transform({r*.51f,0,0},rot),{r*.39f,.033f,.021f},paint,rot);
    }
    if(!driven) return;
    for(int i=-5;i<5;++i) {
        float a=.14f*i,b=a+.14f;
        sheet(m,0,.048f,{{-.6f*std::cos(a),-.6f*std::sin(a)},
                          {-.6f*std::cos(b),-.6f*std::sin(b)},
                          {-.405f,-.6f*std::sin(b)},{-.405f,-.6f*std::sin(a)}},red);
    }
    box(m,{.201f,0,0},{.129f,.068f,.089f},red);
    constexpr float pin=trains::t93::crank;
    tube(m,{pin,0,0},{pin,.195f,0},.071f,.066f,steel);
    tube(m,{pin,.191f,0},{pin,.205f,0},.093f,.083f,iron);
}

void chassis(Parts& p,trains::Type type) {
    using trains::Type;
    const auto& d=trains::spec(type);
    const bool engine=type==Type::tank;
    float h=float(d.length/2-.65);
    auto& m=p["Body"];
    for(float side:{-1.f,1.f}) {
        if(!engine) {
            box(m,{0,side*.389f,.987f},{h,.038f,.074f},iron);
            box(m,{0,side*1.058f,1.143f},{h,.064f,.021f},slate);
            for(float q:{side*.76f,side*.21f})
                box(m,{q*h,0,1.11f},{.048f,1.315f,.065f},iron);
            tube(m,{-.896f,side*.57f,.712f},{.896f,side*.57f,.712f},.163f,.163f,slate,true,12);
            beam(m,{-h,side*.711f,.884f},{h,side*.711f,.884f},.022f,steel);
        }
        box(m,{0,side*(engine?.568f:.997f),engine?1.13f:1.074f},
            {h,.062f,engine?.27f:.112f},engine?red:iron);
        box(m,{side*(h-.05f),0,1.05f},{.05f,1.402f,.147f},engine?red:iron);
        for(float y:{-.875f,.875f}) {
            float end=side*h;
            box(m,{end,y,1.05f},{.023f,.164f,.139f},slate);
            tube(m,{end,y,1.05f},{end+side*.366f,y,1.05f},.12f,.096f,iron);
            tube(m,{end+side*.364f,y,1.05f},{end+side*.61f,y,1.05f},.076f,.076f,steel);
            tube(m,{end+side*.605f,y,1.05f},{end+side*.65f,y,1.05f},.185f,.174f,iron,true,20);
        }
        box(m,{side*(h+.12f),0,1.04f},{.16f,.059f,.075f},iron);
        beam(m,{side*(h+.24f),0,1.05f},{side*(h+.5f),0,.973f},.036f,steel);
        if(engine) continue;
        for(int i=0;i<d.count;++i) {
            float x=float(d.axle[i]),y=side*1.013f;
            for(float q:{-1.f,1.f}) {
                float u=x+q*.196f;
                box(m,{x+q*.555f,side*.785f,.546f},{.047f,.051f,.127f},iron);
                beam(m,{x+q*.555f,side*.785f,.446f},{x+q*.685f,side*.785f,.976f},.025f,slate);
                box(m,{u,y,.72f},{.041f,.052f,.314f},iron);
                beam(m,{u,y,.433f},{x+q*.45f,y,.97f},.043f,slate);
                for(int j=0;j<4;++j)
                    box(m,{x+q*(.20f+j*.025f),y,.72f+.039f*j},{.21f+.026f*j,.069f,.016f},
                        iron,MatrixRotateY(-q*.19f));
                beam(m,{x+q*.55f,y,.887f},{x+q*.613f,y,1.05f},.037f,steel);
            }
            box(m,{x,y,.426f},{.219f,.043f,.036f},iron);
            box(m,{x,y,.568f},{.158f,.097f,.122f},slate);
            tube(m,{x,y,.55f},{x,y+side*.122f,.55f},.116f,.091f,iron,true,8);
        }
    }
    wheel(p["Wheel"],float(d.radius),engine);
    tube(p["Axle"],{0,-.80f,0},{0,.80f,0},.083f,.083f,iron);
    for(float y:{-.04f,.04f}) box(p["Link"],{.5f,y,0},{.5f,.014f,.025f},steel);
    box(p["Link"],{.5f,0,0},{.1f,.056f,.039f},iron);
    auto& lamp=p["Lamp"];
    tube(lamp,{-.265f,0,0},{-.04f,0,0},.122f,.159f,iron,true,16);
    tube(lamp,{-.04f,0,0},{0,0,0},.164f,.161f,brass,false,16,.026f);
    tube(lamp,{-.038f,0,0},{-.009f,0,0},.141f,.139f,cream,true,16);
    tube(lamp,{-.14f,0,.12f},{-.14f,0,.228f},.058f,.044f,iron);
    box(lamp,{-.14f,0,-.183f},{.08f,.062f,.069f},iron);
}

// Halle 7081. Short smokebox, waist-high tanks and a separate rear coal bunker.
void locomotive(Parts& p) {
    auto& m=p["Body"];
    wheel(p["Pony"],float(trains::spec(trains::Type::tank).wheelRadius(3)),false,true);
    auto boiler=[&](float x,float end,float r,float r1,Vector4 paint) {
        tube(m,{x,0,2.50f},{end,0,2.50f},r,r1,paint,true,32);
    };
    boiler(-2,2.93f,.728f,.728f,pine);
    for(float x:{-1.6f,-.707f,.565f,1.79f,2.92f}) {
        boiler(x,x+.046f,.746f,.746f,iron);
        boiler(x+.016f,x+.03f,.749f,.749f,lining);
    }
    boiler(2.93f,3.98f,.749f,.749f,iron);
    boiler(3.98f,4.019f,.736f,.732f,slate);
    boiler(4.019f,4.107f,.683f,.427f,iron);
    boiler(4.107f,4.15f,.427f,.073f,iron);
    boiler(4.15f,4.26f,.068f,.068f,brass);
    box(m,{4.244f,0,2.39f},{.021f,.02f,.135f},steel);
    for(float z:{2.2f,2.8f}) box(m,{4.096f,-.475f,z},{.045f,.22f,.038f},slate);
    for(int i=0;i<12;++i) {
        float a=tau*i/12;
        box(m,{4.043f,.677f*std::cos(a),2.5f+.677f*std::sin(a)},
            {.032f,.053f,.021f},steel,MatrixRotateX(a));
    }
    constexpr float stack=trains::t93::stackX;
    tube(m,{stack,0,3.18f},{stack,0,3.27f},.346f,.253f,iron,true,24);
    tube(m,{stack,0,3.27f},{stack,0,3.51f},.253f,.194f,iron,false,24);
    tube(m,{stack,0,3.51f},{stack,0,4.155f},.194f,.211f,iron,false,24);
    tube(m,{stack,0,4.155f},{stack,0,trains::t93::stackZ},.236f,.232f,slate,false,24,.055f);
    tube(m,{stack,0,4.18f},{stack,0,3.31f},.176f,.163f,iron,true,20);
    // Sand box, safety valves, steam dome and whistle.
    tube(m,{-.96f,0,3.13f},{-.96f,0,3.60f},.327f,.327f,pine,true,20);
    tube(m,{-.96f,0,3.60f},{-.96f,0,3.645f},.358f,.164f,iron,true,20);
    tube(m,{.55f,0,3.07f},{.55f,0,3.762f},.426f,.426f,pine,true,24);
    for(int i=0;i<5;++i) {
        float a=tau*i/20,b=a+tau/20;
        tube(m,{.55f,0,3.762f+.209f*std::sin(a)},{.55f,0,3.762f+.209f*std::sin(b)},
            .218f+.208f*std::cos(a),.218f+.208f*std::cos(b),pine,i==4,24);
    }
    tube(m,{.66f,0,3.97f},{.66f,0,4.146f},.039f,.028f,brass);
    for(float x:{-1.69f,-1.54f}) {
        tube(m,{x,0,3.2f},{x,0,3.66f},.071f,.058f,brass);
        tube(m,{x,0,3.61f},{x,0,3.727f},.062f,.081f,iron);
    }
    box(m,{3.472f,0,1.718f},{.488f,.513f,.19f},iron);
    box(m,{-1.538f,0,1.716f},{.527f,.553f,.363f},iron);
    box(m,{3.42f,0,1.51f},{1.025f,1.185f,.048f},iron);
    // Backhead, regulator and gauges visible through the open cab.
    tube(m,{-2.721f,0,2.50f},{-1.855f,0,2.50f},.707f,.707f,iron,true,20);
    box(m,{-2.443f,0,1.861f},{.297f,.688f,.379f},iron);
    for(float y:{-.324f,0.f,.324f}) {
        tube(m,{-2.812f,y,2.936f},{-2.702f,y,2.936f},.113f,.113f,brass);
        tube(m,{-2.816f,y,2.936f},{-2.813f,y,2.936f},.093f,.093f,cream);
        beam(m,{-2.818f,y,2.936f},{-2.818f,y+.046f,2.983f},.008f,iron);
        beam(m,{-2.776f,y,2.828f},{-2.776f,y,1.54f},.023f,brass);
    }
    beam(m,{-2.758f,0,2.44f},{-2.961f,.531f,2.696f},.039f,red);
    box(m,{-3.295f,0,1.457f},{1.412f,1.432f,.054f},iron);
    sheet(m,0,1.397f,{{-4.697f,1.51f},{-3.68f,1.51f},{-3.68f,2.735f},{-4.91f,2.735f}},pine);
    for(int i=0;i<36;++i)
        box(m,{-4.71f+.143f*(i%6),((i/6)-2.5f)*.422f,2.747f+.041f*std::sin(i*2.f)},
            {.104f,.22f,.087f},i%3?iron:dark,MatrixRotateY(.41f*i));
    // Open cab entrance and paired spectacle windows.
    for(float x:{-4.116f,-1.903f}) {
        box(m,{x,0,3.008f},{.037f,1.405f,.696f},pine);
        for(int j=-7;j<=7;++j) {
            float y=j*.186f;
            float top=3.944f-.234f*y*y/(1.539f*1.539f);
            box(m,{x,y,(3.689f+top)/2},{.037f,.093f,(top-3.689f)/2},pine);
        }
        for(float y:{-.91f,.91f}) {
            tube(m,{x-.05f,y,3.176f},{x+.05f,y,3.176f},.347f,.347f,lining,true,24);
            tube(m,{x-.056f,y,3.176f},{x+.056f,y,3.176f},.317f,.317f,glass,true,24);
        }
    }
    roof(m,-3.02f,3.998f,1.201f,1.539f,.234f,iron);
    box(m,{-2.938f,0,3.997f},{.41f,.556f,.106f},slate);
    roof(m,-2.938f,4.178f,.462f,.60f,.036f,iron);
    for(float s:{-1.f,1.f}) {
        float y=1.397f*s;
        beam(m,{-4.763f,y,2.841f},{-3.719f,y,2.841f},.019f,iron);
        for(float x:{-4.763f,-4.032f}) {
            beam(m,{x,y,2.741f},{x,y,2.841f},.019f,iron);
        }
        for(float z:{1.584f,2.683f}) box(m,{-2.478f,s*1.438f,z},{.501f,.008f,.009f},lining);
        for(float x:{-2.979f,-1.977f}) box(m,{x,s*1.438f,2.131f},{.009f,.008f,.544f},lining);
        box(m,{-2.476f,y,2.621f},{.567f,.036f,1.123f},pine);
        box(m,{-3.89f,y,3.247f},{.226f,.036f,.511f},pine);
        box(m,{-3.01f,y,3.715f},{1.12f,.044f,.058f},pine);
        for(float x:{-2.835f,-2.31f}) {
            box(m,{x,y+s*.042f,3.33f},{.18f,.015f,.277f},iron);
            box(m,{x,y+s*.06f,3.33f},{.151f,.009f,.25f},glass);
        }
        for(float x:{-3.636f,-3.097f}) {
            beam(m,{x,s*1.478f,1.51f},{x,s*1.478f,2.903f},.018f,brass);
            beam(m,{x,s*1.43f,.473f},{x,s*1.43f,1.51f},.026f,iron);
        }
        for(float z:{.471f,.808f,1.139f}) box(m,{-3.36f,y,z},{.315f,.109f,.021f},slate);
        for(float x:{-4.63f,-4.279f}) box(m,{x,y+s*.058f,2.14f-(x+4.63f)},{.137f,.083f,.019f},iron);
        tube(m,{-2.487f,y,2.116f},{-2.487f,y+s*.061f,2.116f},.127f,.127f,brass,true,16);
        box(m,{-2.487f,y+s*.04f,1.856f},{.101f,.017f,.069f},iron);
        // Kink at the front of the side tank follows the works elevation.
        sheet(m,s*.997f,.342f,{{-1.91f,1.924f},{2.04f,1.924f},{2.04f,2.57f},
                               {1.076f,2.746f},{-1.91f,2.746f}},pine);
        box(m,{.379f,s*1.016f,1.877f},{2.28f,.418f,.045f},iron);
        for(float z:{1.981f,2.697f}) {
            box(m,{-.40f,s*1.346f,z},{1.46f,.008f,.009f},lining);
            for(int j=0;j<20;++j) box(m,{j*.15f-1.84f,s*1.344f,z+.023f},
                {.009f,.009f,.009f},slate);
        }
        beam(m,{1.06f,s*1.346f,2.697f},{1.984f,s*1.346f,2.529f},.009f,lining);
        box(m,{1.515f,s*1.346f,1.981f},{.456f,.008f,.009f},lining);
        box(m,{1.971f,s*1.346f,2.254f},{.009f,.008f,.278f},lining);
        tube(m,{.553f,s*.999f,2.726f},{.553f,s*.999f,2.781f},.254f,.273f,iron,true,16);
        box(m,{.55f,s*1.356f,2.486f},{.258f,.019f,.119f},lining);
        box(m,{.55f,s*1.38f,2.486f},{.248f,.007f,.109f},iron);
        // Four raised numerals, read 7081 from either side.
        int i=0;
        for(int mask:{7,63,127,6}) {
            float x=.55f+s*(1.5f-i++)*.111f;
            for(int j=0;j<7;++j) if(mask&(1<<j)) {
                bool h=j==0||j==3||j==6;
                box(m,{x+(h?0:j<3?-s:s)*.034f,s*1.394f,2.486f+(j==6?0:j==0?2:j==3?-2:j==1||j==5?1:-1)*.036f},
                    {h?.04f:.007f,.006f,h?.007f:.035f},cream);
            }
        }
        beam(m,{-1.947f,s*.652f,2.98f},{3.92f,s*.652f,2.98f},.017f,brass);
        for(float x:{-1.51f,-.45f,.68f,1.66f,2.32f,3.746f})
            beam(m,{x,s*.49f,2.98f},{x,s*.663f,2.98f},.022f,iron);
        // Outside cylinders, valve chest, slide bars and steam pipe.
        float c=1.077f*s;
        tube(m,{1.645f,c,.675f},{2.445f,c,.675f},.317f,.317f,iron,true,24);
        for(float x:{1.596f,2.444f}) {
            tube(m,{x,c,.675f},{x+.059f,c,.675f},.328f,.328f,slate,true,24);
            tube(m,{x-.024f,c,.675f},{x+.083f,c,.675f},.256f,.256f,iron,true,24);
        }
        box(m,{2.029f,c,1.122f},{.333f,.257f,.249f},iron);
        box(m,{2.029f,c,1.38f},{.345f,.268f,.021f},slate);
        for(float z:{.539f,.81f}) box(m,{1.012f,c,z},{.585f,.061f,.019f},steel);
        beam(m,{1.98f,c,1.39f},{1.98f,c,1.666f},.082f,slate);
        beam(m,{1.98f,c,1.666f},{2.839f,s*.779f,2.115f},.082f,slate);
        beam(m,{2.839f,s*.779f,2.115f},{3.195f,s*.492f,2.115f},.082f,slate);
        box(m,{.045f,s*.953f,1.50f},{.059f,.083f,.347f},red);
        for(float x:{-2.75f,-1.10f,.55f})
            for(int j=-4;j<=4;++j)
                box(m,{x+.736f*std::sin(.265f*j),s*.802f,.675f+.736f*std::cos(.265f*j)},
                    {.102f,.136f,.019f},iron,MatrixRotateY(.265f*j));
        box(m,{4.117f,s*.605f,.481f},{.063f,.113f,.297f},iron,MatrixRotateY(.108f));
        beam(m,{4.105f,s*.602f,.688f},{4.376f,s*.676f,1.489f},.037f,iron);
        box(m,{4.531f,s*.754f,1.266f},{.172f,.139f,.037f},iron);
        box(m,{3.436f,s*.963f,1.73f},{.431f,.158f,.17f},pine);
        box(m,{3.436f,s*.963f,1.908f},{.444f,.166f,.018f},iron);
        beam(m,{2.432f,s*.777f,2.067f},{2.432f,s*.777f,2.509f},.029f,brass);
        beam(m,{2.432f,s*.777f,2.509f},{2.015f,s*.868f,2.495f},.029f,brass);
    }
    for(auto tag:{"Rod","Valve","Piston"}) {
        const float size=std::string_view(tag)=="Rod"?.049f:.021f;
        box(p[tag],{.5f,0,0},{.5f,.023f,size},steel);
        if(size>.04f) for(float s:{1.f,-1.f})
            box(p[tag],{.5f,s*.024f,0},{.404f,.003f,.019f},red);
    }
    box(p["Crosshead"],{},{.128f,.063f,.104f},slate);
    tube(p["Crosshead"],{0,-.076f,0},{0,.076f,0},.072f,.072f,brass);
}

void brakeHouse(Mesh& m,float x) {
    // DWV raised brake cabin. Access stairs on both sides of the end platform.
    for(float q:{-.31f,.31f}) for(float s:{-.504f,.504f}) {
        box(m,{x+q,s,1.715f},{.041f,.043f,.547f},iron);
        box(m,{x+q,s,1.145f},{.081f,.281f,.056f},slate);
        beam(m,{x+q,s,2.252f},{x+.604f,s,1.168f},.037f,iron);
    }
    box(m,{x,0,2.284f},{.409f,.622f,.063f},iron);
    box(m,{x,0,3.187f},{.373f,.598f,.847f},wood);
    for(float s:{-1.f,1.f}) {
        for(int j=0;j<5;++j)
            box(m,{x-.29f+.146f*j,.607f*s,3.164f},{.069f,.012f,.789f},j%2?wood:claret);
        for(float a:{-.302f,.302f}) {
            box(m,{x+a,.623f*s,3.164f},{.025f,.019f,.81f},iron);
            beam(m,{x+a,.666f*s,2.92f},{x+a,1.395f*s,1.673f},.018f,iron);
            beam(m,{x+a,1.395f*s,1.673f},{x+a,1.395f*s,1.02f},.018f,iron);
        }
        box(m,{x,.63f*s,3.603f},{.232f,.026f,.317f},iron);
        box(m,{x,.665f*s,3.603f},{.199f,.012f,.279f},glass);
        box(m,{x-.38f,.169f*s,3.617f},{.016f,.153f,.286f},iron);
        box(m,{x-.398f,.169f*s,3.617f},{.009f,.129f,.262f},glass);
        for(int j=0;j<5;++j)
            box(m,{x,s*(.694f+.176f*j),2.103f-.298f*j},{.298f,.113f,.021f},slate);
        box(m,{x,s*.352f,4.128f},{.468f,.378f,.03f},iron,MatrixRotateX(-s*.291f));
        beam(m,{x-.302f,s*.554f,2.294f},{x-.302f,s*.962f,1.08f},.033f,iron);
    }
}

void compartment(Mesh& m) {
    constexpr float h=5.43f;
    box(m,{0,0,2.397f},{h,1.36f,1.167f},claret);
    box(m,{0,0,3.605f},{h,1.36f,.044f},claret);
    box(m,{0,0,3.688f},{h,.776f,.076f},claret);
    roof(m,0,3.827f,5.55f,1.469f,.194f,linen);
    box(m,{.326f,0,3.9f},{5.065f,.746f,.102f},iron);
    roof(m,.326f,4.086f,5.144f,.857f,.078f,linen);
    for(float s:{-1.f,1.f}) {
        float y=s*1.36f;
        box(m,{0,y,3.538f},{h,.047f,.052f},iron);
        box(m,{0,y,1.267f},{h,.055f,.036f},iron);
        box(m,{0,s*1.434f,.771f},{h,.126f,.033f},wood);
        for(int i=0;i<14;++i) {
            float x=.326f+.715f*(i-6.5f);
            box(m,{x,.756f*s,3.916f},{.259f,.018f,.081f},glass);
            box(m,{x-.331f,.76f*s,3.916f},{.04f,.022f,.119f},linen);
        }
        for(int i=0;i<6;++i) {
            float x=-4.721f+1.861f*i;
            box(m,{x,y+s*.021f,2.33f},{.432f,.024f,1.072f},iron);
            box(m,{x,y+s*.048f,2.324f},{.402f,.015f,1.056f},claret);
            box(m,{x,y+s*.068f,2.803f},{.362f,.019f,.467f},iron);
            box(m,{x,y+s*.088f,2.808f},{.319f,.007f,.418f},glass);
            box(m,{x,y+s*.075f,2.322f},{.377f,.026f,.021f},lining);
            for(float q:{-1.f,1.f}) {
                float u=x+q*.635f;
                if(i==0 && q<0) continue;
                box(m,{u,y+s*.026f,2.806f},{.167f,.034f,.436f},iron);
                box(m,{u,y+s*.067f,2.806f},{.148f,.009f,.409f},glass);
                float a=u+q*.14f,b=u-q*.097f;
                sheet(m,y+s*.086f,.006f,{{a,2.449f},{std::max(a,b),3.209f},{std::min(a,b),3.209f}},oak);
            }
            float handle=x-.51f;
            beam(m,{handle,y+s*.134f,1.628f},{handle,y+s*.134f,2.249f},.017f,iron);
            for(float z:{1.628f,2.249f}) beam(m,{handle,y,z},{handle,y+s*.134f,z},.019f,iron);
            box(m,{x-.329f,y+s*.105f,2.116f},{.102f,.035f,.015f},brass);
            for(int j=-1;j<=1;++j)
                box(m,{x+j*.046f,y+s*.071f,2.081f},{.012f,.012f,.078f},cream);
            beam(m,{x,s*1.022f,1.05f},{x,s*1.422f,.744f},.029f,iron);
        }
        box(m,{-3.767f,y+s*.023f,2.799f},{.217f,.031f,.427f},linen);
        if(s>0) box(m,{-5.062f,0,3.978f},{.328f,.613f,.243f},claret);
        box(m,{-5.062f,s*.626f,3.957f},{.178f,.018f,.168f},glass);
        for(float v:{-.28f,.28f})
            beam(m,{s*5.603f,v,.941f},{s*5.603f,v,3.66f},.021f,iron);
        for(int j=0;j<10;++j)
            beam(m,{s*5.603f,-.28f,1.032f+.273f*j},{s*5.603f,.28f,1.032f+.273f*j},.014f,iron);
    }
    roof(m,-5.062f,4.28f,.403f,.699f,.043f,linen);
    for(int i=0;i<6;++i) {
        float x=-4.217f+1.758f*i;
        tube(m,{x,0,4.054f},{x,0,4.219f},.083f,.073f,slate);
        tube(m,{x,0,4.213f},{x,0,4.243f},.12f,.098f,linen);
    }
}

void freight(Mesh& m,trains::Type type) {
    const bool covered=type==trains::Type::covered,stake=type==trains::Type::stake;
    const float h=covered?4.f:stake?5.106f:3.405f;
    const float w=covered?1.38f:stake?1.36f:1.393f;
    float centre=stake?.29f:covered?.16f:0;
    int rows=covered?15:stake?3:7;
    const float top=covered?3.371f:stake?1.668f:2.23f;
    float pitch=(top-1.23f)/rows;
    for(int i=0;i<38;++i)
        box(m,{centre+h*(2*i-37)/38,0,1.197f},{h/38-.003f,w,.033f},i%3?oak:wood);
    for(float s:{-1.f,1.f}) {
        float y=s*w, end=centre+s*h;
        for(int i=0;i<rows;++i) {
            float z=1.23f+(i+.5f)*pitch;
            box(m,{centre,y,z},{h,.026f,pitch*.481f},i%3?wood:claret);
            box(m,{end,0,z},{.026f,w,pitch*.481f},i%3?wood:claret);
        }
        box(m,{centre,y,top},{h,.047f,.023f},iron);
        box(m,{end,0,top},{.046f,w,.023f},iron);
        for(float q:{-1.f,1.f}) {
            box(m,{end+.05f*s,q*.83f,(1.144f+top)/2},{.039f,.046f,(top-1.144f)/2},iron);
            if(stake) {
                box(m,{end+.066f*s,q*.83f,2.153f},{.047f,.042f,1.026f},oak);
                continue;
            }
            for(float u:{.8f,1.55f,2.845f,h}) {
                float x=centre+q*u;
                box(m,{x,y+.05f*s,(1.107f+top)/2},{.039f,.033f,(top-1.107f)/2},iron);
                for(float z:{1.271f,top-.074f})
                    box(m,{x,y+.089f*s,z},{.017f,.013f,.017f},steel);
            }
        }
        if(stake) {
            // Seven sockets per side and two on each end. Pointed truss under the deck.
            for(int i=-3;i<=3;++i) {
                float x=centre+1.536f*i;
                box(m,{x,y+s*.07f,2.153f},{.054f,.045f,1.026f},oak);
                for(float z:{1.203f,1.571f})
                    box(m,{x,y+s*.07f,z},{.079f,.061f,.063f},iron);
            }
            for(float q:{-1.f,1.f})
                beam(m,{0,s*.947f,.456f},{q*3.013f,s*.947f,1.078f},.032f,iron);
            box(m,{0,s*.947f,.786f},{.038f,.04f,.339f},iron);
            continue;
        }
        // Sliding door on A2, a pair of outward opening leaves on A1.
        for(int i=0;i<rows;++i)
            box(m,{centre,y+s*.084f,1.23f+(i+.5f)*pitch},{.755f,.027f,.48f*pitch},wood);
        for(float q:{-.756f,0.f,.756f})
            box(m,{centre+q,y+s*.126f,(1.194f+top)/2},{.037f,.024f,(top-1.194f)/2},iron);
        for(float z:{1.26f,top-.041f})
            box(m,{centre,y+s*.126f,z},{.812f,.026f,.043f},iron);
        box(m,{centre-.297f,y+s*.129f,1.776f},{.315f,.019f,.029f},iron);
        box(m,{centre-.324f,y+s*.138f,1.632f},{.016f,.029f,.161f},steel);
        if(covered) {
            box(m,{centre+.72f,y+s*.118f,3.425f},{1.645f,.042f,.039f},iron);
            box(m,{centre,s*1.341f,.61f},{.89f,.118f,.032f},wood);
            for(float q:{-1.f,1.f}) {
                float x=centre+3.379f*q;
                box(m,{x,y+s*.051f,2.887f},{.468f,.029f,.253f},iron);
                for(int i=0;i<5;++i)
                    box(m,{x,y+s*.092f,2.707f+.09f*i},{.406f,.019f,.022f},
                        q*s<0?slate:wood,MatrixRotateX(-s*.368f));
                beam(m,{centre+.724f*q,y,1.184f},{centre+.724f*q,s*1.338f,.617f},.025f,iron);
            }
        } else for(float q:{-1.f,1.f})
            for(float z:{1.397f,2.074f})
                box(m,{centre+.631f*q,y+s*.131f,z},{.173f,.019f,.033f},iron);
    }
    if(covered) {
        box(m,{centre,0,3.361f},{h,w,.036f},wood);
        roof(m,centre,3.495f,4.101f,1.526f,.097f,slate);
    }
    if(covered||stake) brakeHouse(m,float(-trains::spec(type).length*.5+.641));
}

Parts vehicle(trains::Type type) {
    Parts p;
    chassis(p,type);
    if(type==trains::Type::tank) locomotive(p);
    else if(type==trains::Type::coach) compartment(p["Body"]);
    else freight(p["Body"],type);
    return p;
}

#include "rail_station.inl"

Parts scenery() {
    Parts p;
    depot::building(p["Station"]);
    auto& lamp=p["PlatformLamp"];
    tube(lamp,{},{0,0,.42f},.15f,.085f,pine);
    tube(lamp,{0,0,.41f},{0,0,2.64f},.067f,.044f,pine);
    for(float z:{.44f,2.37f,2.58f})
        tube(lamp,{0,0,z},{0,0,z+.062f},.094f,.098f,brass);
    tube(lamp,{0,0,2.64f},{0,0,2.74f},.087f,.174f,iron,true,6);
    tube(lamp,{0,0,2.74f},{0,0,3.16f},.163f,.225f,cream,true,6);
    tube(lamp,{0,0,3.16f},{0,0,3.33f},.271f,.052f,pine,true,6);
    tube(lamp,{0,0,3.32f},{0,0,3.45f},.048f,.029f,brass);
    for(int i=0;i<6;++i) {
        float a=i*PI/3;
        beam(lamp,{.17f*std::cos(a),.17f*std::sin(a),2.74f},
                  {.23f*std::cos(a),.23f*std::sin(a),3.16f},.014f,iron);
    }
    depot::shelters(p);
    // The formation is below rail height. The platform skirt penetrates
    // the ballast, with a pale coping strip facing the track.
    box(p["Platform"],{0,0,-.045f},{.5f,2,.525f},depot::granite);
    box(p["Platform"],{0,.17f,.5f},{.5f,1.83f,.04f},Vector4{.595f,.513f,.413f,0});
    box(p["Platform"],{0,-1.83f,.5f},{.5f,.17f,.04f},depot::limestone);
    box(p["Sign"],{0,0,2.34f},{2,.07f,.4f},pine);
    for(float z:{1.981f,2.699f})
        box(p["Sign"],{0,-.073f,z},{1.854f,.011f,.013f},depot::limestone);
    for(float x:{-1.91f,1.91f}) {
        box(p["Sign"],{x,0,1.42f},{.055f,.095f,1.42f},depot::enamel);
        box(p["Sign"],{x,0,.217f},{.093f,.122f,.217f},iron);
        tube(p["Sign"],{x,0,2.808f},{x,0,2.963f},.106f,.021f,brass,true,8);
    }
    tube(p["Post"],{},{0,0,.85f},.09f,.055f,iron);
    box(p["Lever"],{0,0,.39f},{.028f,.03f,.39f},steel);
    tube(p["Lever"],{-.07f,0,.61f},{.07f,0,.61f},.133f,.133f,red);
    box(p["Target"],{0,0,0},{.18f,.077f,.18f},iron);
    for(float side:{1.f,-1.f}) {
        box(p["Target"],{0,side*.08f,0},{.146f,.012f,.04f},cream);
        box(p["Target"],{side*.185f,0,0},{.012f,.045f,.141f},cream);
    }
    box(p["TieBar"],{},{.035f,1.38f,.022f},iron);
    box(p["Sleeper"],{0,0,-.0375f},{.12f,1.29f,.0375f},wood);
    for(float y:{-.88f,-.625f,.625f,.88f})
        box(p["Clip"],{0,y,.014f},{.041f,.052f,.016f},steel);
    return p;
}
}
