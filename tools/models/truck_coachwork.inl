// Interwar pressed-steel cab and timber stake bed, in chassis metres.
// Cache the coachwork in local space; only controls and running gear move.
namespace {
struct Coachwork {
    Mesh body,panes,bed;
    static constexpr Vector4 green{.115f,.285f,.23f,-.41f}, dark{.047f,.136f,.115f,-.48f},
        brass{.77f,.58f,.29f,-.65f}, black{.045f,.043f,.041f,0}, iron{.12f,.135f,.14f,-.6f},
        fastener{.32f,.345f,.365f,-.67f},
        oak{.45f,.235f,.10f,0}, leather{.34f,.134f,.058f,-.19f}, piping{.57f,.285f,.111f,-.27f};
    // Rounded rectangular sections. Local Z is the extrusion axis; turn
    // it forward for the radiator and bonnet. Tangents join each flat to
    // its circular shoulders without a crease in the lighting.
    struct Section { float z,x,y,r; };
    static constexpr Matrix forward{0,0,1,0, 1,0,0,0, 0,1,0,0, 0,0,0,1};
    void press(Vector3 origin,Vector4 color,std::initializer_list<Section> sections,
               Matrix turn=MatrixIdentity(),float undersideGap=0) {
        constexpr int count=20;
        const auto point=[&](Vector3 p){return Vector3Add(origin,Vector3Transform(p,turn));};
        std::array<EngineSceneVertex,count> lower{},upper{};
        for(auto it=sections.begin();it!=sections.end();++it) {
            const auto& a=it==sections.begin() ? *it : it[-1];
            const auto& b=it+1==sections.end() ? *it : it[1];
            for(int j=0;j<count;++j) {
                const float angle=(j/5+.25f*(j%5))*tau/4;
                const float c=std::cos(angle),s=std::sin(angle);
                auto pos=[&](Section p) {
                    return Vector3{(j<5 || j>=15 ? 1.f:-1.f)*(p.x-p.r)+c*p.r,
                                   (j<10 ? 1.f:-1.f)*(p.y-p.r)+s*p.r,p.z};
                };
                auto tangent=Vector3Subtract(pos(b),pos(a));
                auto normal=Vector3Normalize(Vector3CrossProduct({-s,c,0},tangent));
                upper[j]={point(pos(*it)),Vector3Transform(normal,turn),color};
            }
            for(int j=0;j<count;++j) {
                const int k=(j+1)%count;
                // Leave the engine bay open between the folded lower
                // bonnet lips so the downpipes can exit below the engine.
                if(it!=sections.begin() && undersideGap>0 && k==3*count/4) {
                    const auto lip=[&](EngineSceneVertex v) {
                        v.position.y=origin.y+std::copysign(undersideGap,v.position.y-origin.y);
                        return v;
                    };
                    smoothQuad(body,lower[j],lip(lower[j]),lip(upper[j]),upper[j]);
                    smoothQuad(body,lip(lower[k]),lower[k],upper[k],lip(upper[k]));
                } else if(it!=sections.begin()) smoothQuad(body,lower[j],lower[k],upper[k],upper[j]);
                if(it==sections.begin()) tri(body,point({0,0,it->z}),upper[k].position,upper[j].position,color);
                if(it+1==sections.end()) tri(body,point({0,0,it->z}),upper[j].position,upper[k].position,color);
            }
            lower=upper;
        }
    }

    void window(Vector3 a,Vector3 b,Vector3 c,Vector3 d) {
        // The glass pipeline culls back faces. Each view sees just one
        // face per sheet, including when looking out through the far door.
        constexpr Vector4 glass{.45f,.68f,.71f,-.11f};
        quad(panes,a,b,c,d,glass);
        quad(panes,d,c,b,a,glass);
    }

    void runningBoard(float side) {
        press({.205f,side*.907f,0},iron,{{.649f,.826f,.183f,.099f},{.727f,.826f,.183f,.099f}});
        for(int j=0;j<4;++j) {
            const float y=side*(.903f+.045f*j);
            tube(body,{-.53f,y,.73f},{.938f,y,.73f},.009f,.009f,steel,true,6);
        }

        // Brackets stay on the chassis. The channel bears against the
        // underside of the step and drops clear of the rail's lower lip.
        for(float x:{-.36f,.25f,.86f}) {
            auto at=[&](float dx,float y,float z){return Vector3{x+dx,side*y,z};};
            box(body,at(0,.442f,.729f),{.063f,.008f,.111f},iron);
            box(body,at(0,.743f,.644f),{.046f,.295f,.006f},dark);
            for(float sign:{-1.f,1.f}) {
                box(body,at(sign*.04f,.742f,.626f),{.005f,.294f,.014f},dark);
                for(float h:{.733f,.814f})
                    tube(body,at(sign*.039f,.449f,h),at(sign*.039f,.465f,h),.014f,.014f,fastener,true,6);
            }
            // Triangular web from the mounting plate to the channel.
            const auto inside=at(0,.521f,.701f);
            for(float dx:{-.006f,.006f})
                outwardTri(body,at(dx,.449f,.648f),at(dx,.449f,.834f),at(dx,.711f,.648f),inside,dark);
            outwardQuad(body,at(-.006f,.449f,.834f),at(.006f,.449f,.834f),
                        at(.006f,.711f,.648f),at(-.006f,.711f,.648f),inside,dark);
            // Bolt heads recessed between the channel flanges.
            for(float y:{.781f,.992f}) {
                tube(body,at(0,y,.633f),at(0,y,.64f),.021f,.021f,iron,true,12);
                tube(body,at(0,y,.619f),at(0,y,.634f),.015f,.015f,fastener,true,6);
            }
        }
    }

    void mudguard(float side) {
        // Each station sweeps the turned-under hem, rolled outer edge
        // and crown together, including the underside over the tire.
        struct Fold { float y,r; };
        constexpr Fold folds[]={{-.21f,.585f},{-.21f,.63f},{-.155f,.661f},
            {.11f,.661f},{.18f,.646f},{.215f,.608f},{.215f,.57f},
            {.186f,.57f},{.16f,.604f},{.09f,.622f},{-.155f,.622f}};
        constexpr int n=int(std::size(folds));
        std::array<EngineSceneVertex,n> prev{},ring{};
        for(int i=0;i<=24;++i) {
            const float a=-1.24f+i*2.39f/24;
            const float c=std::cos(a),s=std::sin(a);
            for(int j=0;j<n;++j) {
                const auto p=folds[j],l=folds[(j+n-1)%n],r=folds[(j+1)%n];
                const auto normal=Vector3Normalize({s*(r.y-l.y),side*(l.r-r.r),c*(r.y-l.y)});
                ring[j]={{1.68f+s*p.r,side*(.856f+p.y),.475f+c*p.r},normal,j<7 ? green : dark};
            }
            for(int j=0;j<n;++j) {
                const int k=(j+1)%n;
                if(i) {
                    if(side>0) smoothQuad(body,prev[j],ring[j],ring[k],prev[k]);
                    else smoothQuad(body,prev[k],ring[k],ring[j],prev[j]);
                }
                if(i==0 || i==24) {
                    const Vector3 inside{1.68f,.856f*side,1};
                    outwardTri(body,{1.68f+.626f*s,.856f*side,.475f+.626f*c},
                               ring[j].position,ring[k].position,inside,dark);
                }
            }
            prev=ring;
        }
    }

    explicit Coachwork(bool truck=true) {
        if(!truck) return;
        auto bar=[&](Vector3 a,Vector3 b,float r,Vector4 color,int sides=8) {
            tube(body,a,b,r,r,color,true,sides);
        };
        // Riveted chassis, tapered bonnet, centre hinge and radiator shell.
        truck_structure::members([&](auto c,auto half,float,truck_structure::Finish finish) {
            using Finish=truck_structure::Finish;
            const auto color=finish==Finish::iron?iron:finish==Finish::oak?oak:
                             finish==Finish::light?piping:Vector4{.392f,.189f,.081f,0};
            box(c.z>.93f?bed:body,{c.x,c.y,c.z},{half.x,half.y,half.z},color);
        });
        press({0,0,1.25f},green,{{.96f,.655f,.36f,.18f},{1.17f,.626f,.34f,.17f},
              {2.28f,.51f,.257f,.136f},{2.38f,.51f,.25f,.13f}},forward,.28f);
        bar({1,0,1.612f},{2.35f,0,1.504f},.014f,brass);
        press({0,0,1.103f},dark,{{2.30f,.526f,.424f,.132f},{2.43f,.555f,.44f,.14f},
              {2.50f,.53f,.419f,.125f}},forward);
        press({0,0,1.11f},brass,{{2.49f,.501f,.391f,.12f},{2.528f,.488f,.378f,.113f}},forward);
        press({0,0,1.11f},black,{{2.525f,.457f,.349f,.098f},{2.54f,.457f,.349f,.098f}},forward);
        for(int j=-10;j<=10;++j) {
            const float h=.348f-.01f*std::pow(float(std::max(0,std::abs(j)-8)),2.f);
            bar({2.54f,.043f*j,1.11f-h},{2.54f,.043f*j,1.11f+h},j==0?.014f:.007f,brass,6);
        }
        bar({2.54f,0,1.366f},{2.573f,0,1.366f},.071f,brass,16);
        bar({2.573f,0,1.366f},{2.58f,0,1.366f},.052f,dark,16);
        bar({2.395f,0,1.526f},{2.395f,0,1.595f},.055f,iron,14);
        bar({2.395f,0,1.595f},{2.395f,0,1.618f},.076f,brass,14);
        press({2.65f,0,0},iron,{{.536f,.089f,1.078f,.08f},{.69f,.089f,1.078f,.08f}});
        box(body,{2.743f,0,.613f},{.007f,1,.012f},steel);

        // A real footwell, firewall and back panel with an rear window opening.
        press({.33f,0,0},dark,{{.849f,.665f,.865f,.126f},{.956f,.685f,.89f,.14f}});
        box(body,{.954f,0,1.286f},{.056f,.848f,.337f},green);
        box(body,{-.309f,0,1.367f},{.045f,.855f,.431f},green);
        box(body,{-.309f,0,2.223f},{.045f,.86f,.065f},green);
        for(float sign:{-1.f,1.f})
            box(body,{-.309f,sign*.67f,1.978f},{.045f,.19f,.181f},green);
        window({-.31f,-.49f,1.79f},{-.31f,.49f,1.79f},{-.31f,.49f,2.17f},{-.31f,-.49f,2.17f});
        for(float z:{1.80f,2.156f})
            bar({-.347f,-.49f,z},{-.347f,.49f,z},.015f,black);
        // Rolled rain gutter, domed cap and cloth headlining.
        press({.293f,0,0},dark,{{2.255f,.705f,.922f,.13f},{2.291f,.719f,.934f,.14f}});
        press({.293f,0,0},green,{{2.282f,.704f,.92f,.135f},{2.335f,.685f,.9f,.143f},
              {2.392f,.614f,.826f,.164f},{2.424f,.475f,.667f,.22f},{2.437f,.28f,.43f,.21f}});
        box(body,{.31f,0,2.252f},{.575f,.82f,.007f},{.58f,.456f,.302f,0});
        castBox(body,{1.048f,0,2.247f},{.145f,.861f,.019f},dark,MatrixRotateY(.15f));
        const auto rake=MatrixRotateY(-.14f);
        box(body,{.959f,0,1.94f},{.024f,.018f,.328f},brass,rake);
        for(float s:{-1.f,1.f}) {
            window({1.004f,0,1.616f},{1.004f,s*.851f,1.616f},{.914f,s*.851f,2.268f},{.914f,0,2.268f});
            box(body,{.959f,s*.841f,1.94f},{.046f,.052f,.34f},green,rake);
            bar({1.02f,.012f*s,1.623f},{1.02f,.84f*s,1.623f},.018f,black);
            bar({.939f,.012f*s,2.243f},{.939f,.84f*s,2.243f},.018f,black);
            bar({.969f,.399f*s,2.243f},{1.012f,.51f*s,1.946f},.009f,iron);
            bar({1.038f,.347f*s,1.805f},{.996f,.672f*s,2.082f},.013f,black);
            // Door leaves with ventilator panes, hinges and belt mouldings.
            box(body,{.31f,s*.856f,1.283f},{.616f,.043f,.339f},green);
            box(body,{-.269f,s*.852f,1.934f},{.055f,.046f,.342f},green);
            window({-.271f,s*.855f,1.613f},{1.003f,s*.855f,1.613f},
                   {.913f,s*.855f,2.26f},{-.271f,s*.855f,2.26f});
            for(float x:{-.207f,.674f})
                box(body,{x,s*.863f,1.94f},{.014f,.02f,.328f},iron);
            for(float z:{1.621f,2.24f})
                bar({-.249f,s*.872f,z},{z<2 ? .99f:.93f,s*.872f,z},.017f,black);
            castBox(body,{.318f,s*.9f,1.271f},{.515f,.02f,.265f},dark);
            castBox(body,{.318f,s*.917f,1.271f},{.497f,.009f,.245f},green);
            bar({-.302f,s*.902f,1.575f},{.96f,s*.902f,1.575f},.014f,brass);
            for(float z:{1.071f,1.477f})
                bar({.861f,.913f*s,z-.053f},{.861f,.913f*s,z+.053f},.022f,iron);
            bar({-.13f,s*.92f,1.472f},{-.13f,s*.96f,1.472f},.027f,brass);
            bar({-.13f,s*.96f,1.472f},{.016f,s*.96f,1.472f},.018f,brass);
            bar({.776f,s*.877f,1.9f},{.998f,s*1.17f,2.07f},.015f,iron);
            castBox(body,{1.009f,s*1.17f,2.07f},{.027f,.08f,.123f},iron);
            box(body,{.978f,s*1.17f,2.07f},{.006f,.069f,.111f},steel);

            runningBoard(s);
            mudguard(s);
            bar({2.27f,s*.5f,1.079f},{2.27f,s*.803f,1.162f},.041f,iron);
            bar({2.346f,s*.797f,1.2f},{2.376f,s*.797f,1.2f},.154f,brass,24);
            box(body,{2.64f,.69f*s,.663f},{.115f,.047f,.166f},steel);
            for(int j=0;j<10;++j) {
                const float x=1.27f+.087f*j;
                const float y=.627f-.105f*(x-1.17f);
                box(body,{x,s*y,1.196f},{.022f,.018f,.153f},black,MatrixRotateY(-.21f));
                box(body,{x-.016f,s*(y+.017f),1.201f},{.014f,.012f,.156f},green,MatrixRotateY(-.21f));
            }
            // Door cards, pull straps and hand winders.
            box(body,{.316f,s*.81f,1.298f},{.55f,.015f,.289f},leather);
            bar({.097f,s*.772f,1.43f},{.361f,s*.772f,1.43f},.023f,piping);
            for(float x:{.097f,.361f}) bar({x,s*.772f,1.43f},{x,s*.8f,1.43f},.021f,fastener);
            bar({.573f,s*.779f,1.47f},{.504f,s*.775f,1.392f},.012f,steel);
            sphere(body,{.504f,s*.758f,1.392f},.026f,black,8,5);
        }
        // Bench with a sprung plinth, rolled welts and vertical leather pleats.
        box(body,{.067f,0,1.066f},{.288f,.733f,.11f},dark);
        press({.075f,0,0},leather,{{1.148f,.292f,.715f,.067f},{1.201f,.323f,.762f,.082f},
              {1.286f,.319f,.758f,.094f},{1.325f,.28f,.703f,.105f}});
        bar({.396f,-.684f,1.244f},{.396f,.684f,1.244f},.01f,piping);
        castBox(body,{-.156f,0,1.562f},{.078f,.756f,.33f},leather,MatrixRotateY(-.127f));
        for(int i=-7;i<=7;++i)
            bar({-.044f,.097f*i,1.31f},{-.113f,.097f*i,1.858f},.05f,leather,10);
        bar({-.151f,-.741f,1.873f},{-.151f,.741f,1.873f},.031f,piping);
        // Walnut fascia, instrument bezels, glovebox, switches and toe boards.
        castBox(body,{.808f,0,1.503f},{.102f,.823f,.141f},oak);
        press({.705f,.238f,1.505f},iron,{{-.023f,.404f,.12f,.077f},{.008f,.404f,.12f,.077f}},forward);
        for(float y:{.474f,.25f,.052f,-.073f}) {
            const float r=y>.1f?.09f:.052f;
            bar({.677f,y,1.511f},{.687f,y,1.511f},r,brass,20);
            bar({.672f,y,1.511f},{.678f,y,1.511f},r*.87f,{.88f,.786f,.58f,0},20);
            for(int j=-4;j<=4;++j) {
                float a=.553f*j;
                auto tick=[&](float f){return Vector3{.671f,y+f*r*std::sin(a),1.511f+f*r*std::cos(a)};};
                bar(tick(.644f),tick(.814f),.0025f,black,4);
            }
        }
        box(body,{.702f,-.485f,1.5f},{.009f,.231f,.088f},dark);
        box(body,{.69f,-.485f,1.5f},{.006f,.217f,.076f},oak);
        bar({.666f,-.485f,1.54f},{.69f,-.485f,1.54f},.016f,brass);
        for(float y:{-.121f,-.044f,.033f,.11f})
            bar({.65f,y,1.419f},{.692f,y,1.419f},.017f,black);
        for(float y:{.257f,.453f,.609f}) {
            bar({.871f,y,1.191f},{.67f,y,1.076f},.012f,iron);
            box(body,{.664f,y,1.077f},{.052f,.041f,.013f},black,MatrixRotateY(-.48f));
        }
        bar({.775f,.431f,1.26f},{.425f,.431f,1.661f},.036f,iron);
        bar({.46f,0,.953f},{.46f,0,1.048f},.077f,black);
        bar({.497f,-.142f,.95f},{.454f,-.142f,1.27f},.017f,iron);
        sphere(body,{.454f,-.142f,1.27f},.036f,oak,10,6);

        // Recovery shackles. Pin centres are also the physical tow points.
        for(const auto& eye:Winch::eyes) {
            const Vector3 p{eye.x,eye.y,eye.z};
            const bool bumper=std::abs(eye.x)>2.7f;
            const auto out=bumper ? Vector3{std::copysign(1.f,p.x),0,0} :
                           p.y ? Vector3{0,std::copysign(1.f,p.y),0} : Vector3{0,0,-1};
            const auto axis=bumper ? Vector3{0,.041f,0} : Vector3{.041f,0,0};
            const auto base=Vector3Subtract(p,Vector3Scale(out,.078f));
            if(!bumper && !p.y) bar(base,{p.x,0,.78f},.036f,dark);
            if(p.x<0 && p.y) bar(base,{p.x,.63f*out.y,.986f},.037f,dark);
            for(float side:{-1.f,1.f}) {
                const auto offset=Vector3Scale(axis,side);
                bar(Vector3Add(base,offset),Vector3Add(p,offset),.021f,iron);
            }
            bar(Vector3Subtract(p,axis),Vector3Add(p,axis),.017f,fastener);
        }
        // Rear light stays and transverse channels stay with the chassis.
        for(float x:{-2.67f,-1.7f,-.79f}) {
            box(body,{x,0,.885f},{.058f,.71f,.032f},iron);
            for(float s:{-1.f,1.f}) bar({x,s*.61f,.91f},{x,s*.61f,.934f},.023f,fastener,6);
        }
        for(float s:{-1.f,1.f}) {
            bar({-2.84f,s*.38f,.76f},{-3.08f,s*.84f,.963f},.038f,iron);
            bar({-2.67f,s*.63f,.885f},{-2.67f,s*.63f,.986f},.04f,iron);
            bar({-2.67f,s*.63f,.885f},{-3.08f,s*.84f,.963f},.032f,iron);
            box(body,{-3.01f,s*.37f,.643f},{.104f,.053f,.143f},iron);
            bar({-3.09f,s*.37f,.58f},{-3.09f,s*.84f,.9f},.028f,iron);
            for(float z:{.575f,.7f})
                bar({-3.01f,s*.417f,z},{-3.01f,s*.435f,z},.019f,fastener,6);
            box(body,{-3.104f,s*.847f,.956f},{.04f,.22f,.078f},iron);
        }
        // Steel bindings and tailgate hardware.
        auto hardware=[&](Vector3 a,Vector3 b,float r,Vector4 color,int sides=8) {
            tube(bed,a,b,r,r,color,true,sides);
        };
        for(float s:{-1.f,1.f}) {
            for(float x:{-.49f,-1.34f,-2.16f,-3.02f}) {
                box(bed,{x,s*1.088f,1.37f},{.047f,.035f,.405f},dark);
                for(float z:{1.195f,1.652f}) hardware({x,s*1.12f,z},{x,s*1.137f,z},.02f,fastener,6);
            }
            box(bed,{-3.11f,.703f*s,1.32f},{.018f,.046f,.213f},iron);
            hardware({-3.113f,.565f*s,1.119f},{-3.113f,.839f*s,1.119f},.035f,steel);
            hardware({-3.115f,.703f*s,1.45f},{-3.14f,.703f*s,1.45f},.023f,fastener);
            hardware({-3.07f,1.039f*s,1.744f},{-.445f,1.039f*s,1.744f},.032f,dark);
        }
    }

    static void controls(Parts& parts) {
        auto& mesh=parts["Instruments"];
        const Vector3 hub{.425f,.431f,1.661f};
        const Vector3 axis=Vector3Normalize({-.35f,0,.401f});
        const Vector3 up{axis.z,0,-axis.x};
        const auto rim=[&](float angle) {
            return Vector3Add(hub,Vector3Scale(Vector3Add(Vector3Scale(up,std::cos(angle)),
                              {0,std::sin(angle),0}),.228f));
        };
        for(int j=0;j<32;++j)
            tube(mesh,rim(j*tau/32),rim((j+1)*tau/32),.017f,.017f,oak,false,8);
        tube(mesh,hub,Vector3Add(hub,Vector3Scale(axis,.038f)),.054f,.045f,brass,true,14);
        tube(parts["Spoke"],{},{0,0,1},.014f,.009f,steel,true,8);
        tube(parts["GearLever"],{},{0,0,1},.017f,.012f,steel,true,8);
        sphere(parts["GearKnob"],{},.041f,black,10,6);
        tube(parts["Needle"],{},{0,0,1},.005f,.002f,{.64f,.075f,.036f,0},true,5);
    }
};
}
