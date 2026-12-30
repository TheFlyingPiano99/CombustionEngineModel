// Pressed steel, separate wings and coachbuilt timber cabins. Geometry is
// local to the axle midpoint; the same gauges and suspension move when driven.
namespace {
struct Passenger : Coachwork {
    bool streamlined;
    static const Passenger& stock(garage::Model model) {
        static const Passenger seven(garage::catalogue[1]),spider(garage::catalogue[2]),saloon(garage::catalogue[3]);
        return model==garage::Model::seven ? seven : model==garage::Model::balilla ? spider : saloon;
    }
    static constexpr Vector4 nickel{.67f,.69f,.65f,-.78f},rubber{.039f,.036f,.033f,0},
        seam{.018f,.022f,.023f,0},cream{.87f,.78f,.56f,0},hide{.27f,.10f,.048f,-.16f};
    static Vector4 enamel(int index,float shine) {
        const auto& c=garage::paints[index];
        return {c.r,c.g,c.b,shine};
    }
    static void paint(Mesh& mesh,size_t first,const Car& car) {
        const auto primary=enamel(car.livery.body,green.w);
        const auto secondary=enamel(car.livery.wings,dark.w);
        for(size_t j=first;j<mesh.size();++j) {
            auto& m=mesh[j].material;
            if(m.w==green.w && m.x==green.x && m.y==green.y) m=primary;
            else if(m.w==dark.w && m.x==dark.x && m.y==dark.y) m=secondary;
        }
    }
    void rod(Vector3 a,Vector3 b,float r,Vector4 c,int n=8) {
        tube(body,a,b,r,r,c,!streamlined,streamlined ? 5 : n);
    }
    // Sweep each wing around its tire with a crowned top, rolled edge
    // and turned-in skirt. Longer tails flow down to the running boards.
    void wing(float x,float side,const garage::Specification& car) {
        const float h=car.radius-.018f,w=.5f*car.tread+.046f;
        const float y=.5f*car.track;
        const bool front=x>0;
        const bool flowing=car.model==garage::Model::saloon;
        const int count=streamlined ? 10 : 24;
        std::array<Vector3,7> prev{};
        for(int i=0;i<=count;++i) {
            const float a=std::lerp(front ? -1.79f : -1.31f,front ? 1.28f : 1.78f,float(i)/count);
            const float tail=std::max(0.f,(front ? -a : a)-.43f);
            const float r=car.radius+.096f+(flowing ? .12f : .042f)*tail*tail;
            const auto at=[&](float u,float v) {
                return Vector3{x+(r+v)*std::sin(a),side*(y+u*w),h+(r+v)*std::cos(a)};
            };
            const std::array ring{at(-1,-.064f),at(-1,0),at(-.68f,.018f),at(.40f,.026f),
                                  at(.89f,.011f),at(1,-.012f),at(1,flowing ? -.09f : -.044f)};
            if(i) {
                for(int j=0;j<6;) {
                    const int next=streamlined && j==1 ? 5 : j+1;
                    const auto color=j==0 ? rubber : dark;
                    quad(body,prev[j],ring[j],ring[next],prev[next],color);
                    quad(body,prev[next],ring[next],ring[j],prev[j],color);
                    j=next;
                }
                if(!streamlined) rod(prev[5],ring[5],.006f,flowing ? nickel : dark,6);
            }
            prev=ring;
        }
    }
    explicit Passenger(const garage::Specification& c,bool light=false) : Coachwork(false),streamlined(light) {
        const bool seven=c.model==garage::Model::seven,spider=c.model==garage::Model::balilla;
        const float axle=c.wheelbase*.5f,front=c.centre+.5f*c.length,rear=front-c.length;
        const float sill=seven ? .325f : .34f,belt=spider ? .83f : seven ? 1.00f : .97f;
        const float w=.5f*c.width-.118f,hood=seven ? .294f : .352f;
        const float dash=spider ? .145f : seven ? .36f : .49f;
        const float back=spider ? -.68f : seven ? -1.15f : -1.37f;
        const float rad=front-.19f,top=c.height-.09f,screen=dash-(seven ? .036f : spider ? .15f : .21f);
        const float rearRoof=back+(seven ? .035f : .205f);
        // Chassis rails, cross members, side steps, kick plates.
        for(float s:{-1.f,1.f}) {
            box(body,{c.centre,s*.29f,.285f},{.48f*c.length,.034f,.064f},iron);
            const float step=axle-c.radius-.045f;
            box(body,{0,s*(w+.014f),sill-.055f},{step,.116f,.025f},dark);
            if(!light) for(int j=0;j<4;++j) box(body,{0,s*(w-.045f+.04f*j),sill-.026f},{step,.008f,.005f},rubber);
            rod({-step,s*(w+.13f),sill-.052f},{step,s*(w+.13f),sill-.052f},.011f,nickel);
            for(float x:{axle,-axle}) wing(x,s,c);
        }
        for(float x:{front-.045f,rear+.047f}) {
            const float sign=x>0 ? 1.f : -1.f;
            box(body,{x,0,.32f},{.024f,.45f*c.width,.034f},nickel);
            for(float s:{-1.f,1.f}) {
                rod({x,s*.31f,.32f},{x-.17f*sign,s*.31f,.285f},.025f,iron);
                box(body,{x+.021f*sign,s*.35f,.34f},{.018f,.024f,.08f},nickel,MatrixRotateY(.11f*sign));
            }
            box(body,{x+.026f*sign,0,.362f},{.006f,.169f,.048f},seam);
            if(!light) for(int j=0;j<6;++j) {
                const float y=(j-2.5f)*.046f;
                box(body,{x+.033f*sign,y,.362f},{.002f,.004f,.026f},cream);
                box(body,{x+.033f*sign,y+.011f,.387f},{.002f,.013f,.004f},cream);
                if(j%2) box(body,{x+.033f*sign,y+.011f,.361f},{.002f,.013f,.004f},cream);
            }
        }
        // Tapered bonnet, centre hinge, bonnet catches, pressed louvres.
        const float z=belt-.244f,run=rad-dash;
        press({0,0,z},green,{{dash-.04f,w-.045f,.254f,.077f},{dash+.09f,w-.078f,.252f,.098f},
            {rad-.08f,hood,.222f,.082f},{rad,hood-.012f,.211f,.075f}},forward);
        rod({dash,0,belt+.012f},{rad,0,z+.219f},.009f,nickel);
        for(float s:{-1.f,1.f}) {
            if(!light) for(int i=0;i<(seven ? 9 : 17);++i) {
                const float f=.29f+.52f*i/(seven ? 8 : 16);
                const float x=dash+f*run,y=s*std::lerp(w-.078f,hood,(f*run-.09f)/(run-.17f));
                box(body,{x,y,z+.016f},{.009f,.009f,.108f},iron,MatrixRotateY(-.1f));
                rod({x-.012f,y+.009f*s,z+.12f},{x+.009f,y+.009f*s,z-.089f},.005f,green,5);
            }
            rod({dash+.03f,s*(w-.056f),z-.17f},{rad,s*hood,z-.17f},.009f,nickel);
        }
        const float face=rad+.044f;
        press({0,0,z},nickel,{{rad-.018f,hood,.243f,.084f},{face,hood-.006f,.237f,.08f}},forward);
        press({0,0,z},seam,{{face,hood-.027f,.215f,.065f},{face+.008f,hood-.03f,.213f,.064f}},forward);
        for(int k=-13;k<=13;k+=light ? 4 : 1) {
            const float y=k*(hood-.04f)/13,h=std::abs(k)>11 ? .177f : .207f;
            rod({face+.01f,y,z-h},{face+.01f,y,z+h},k ? .004f : .009f,k ? iron : nickel,6);
        }
        rod({face-.027f,0,z+.23f},{face-.027f,0,z+.272f},.026f,nickel,12);
        if(!light && c.model==garage::Model::saloon) {
            // Upright three-spoke radiator mascot and chromed grille rails.
            const auto star=[&](float a) {
                return Vector3{face-.027f,.051f*std::sin(a),z+.322f+.051f*std::cos(a)};
            };
            for(int i=0;i<24;++i) {
                rod(star(tau*i/24),star(tau*(i+1)/24),.003f,nickel,5);
                if(i%8==0) rod({face-.027f,0,z+.322f},star(tau*i/24),.004f,nickel,5);
            }
            for(int i=-3;i<=3;++i)
                rod({face+.018f,-hood+.042f,z+i*.05f},{face+.018f,hood-.042f,z+i*.05f},.004f,nickel,5);
        }
        rod({face+.01f,0,z+.158f},{face+.019f,0,z+.158f},.032f,spider ? brass : green,12);
        rod({rad-.06f,-.36f*c.width,c.radius*2.35f},{rad-.06f,.36f*c.width,c.radius*2.35f},.017f,nickel);
        // Open tub: never fill the cockpit with a single solid box.
        const float mid=.5f*(back+dash),half=.5f*(dash-back);
        box(body,{mid,0,sill+.04f},{half,w,.072f},green);
        box(body,{mid,0,sill+.12f},{half,w-.04f,.014f},rubber);
        for(float x:{dash,back}) box(body,{x,0,(sill+belt)*.5f},{.04f,w,(belt-sill)*.5f},green);
        box(body,{dash-.05f,0,belt-.104f},{.026f,w-.04f,.102f},oak);
        if(spider) {
            press({0,0,.57f},green,{{rear+.115f,.126f,.098f,.08f},{rear+.27f,.32f,.157f,.11f},
                  {back-.26f,w-.095f,.24f,.15f},{back,w,.278f,.125f}},forward);
            for(int j=0;j<4;++j) rod({back-.07f*j,-w+.071f,belt+.015f-.013f*j},
                {back-.07f*j,w-.071f,belt+.015f-.013f*j},.046f,hide,12);
        } else {
            press({0,0,.69f},green,{{rear+.14f,w*.66f,.175f,.112f},{rear+.245f,w*.83f,.234f,.114f},
                {back+.055f,w,.298f,.113f}},forward);
            const float a=.5f*(screen-rearRoof);
            press({.5f*(rearRoof+screen),0,0},green,{{top-.025f,a+.071f,w+.018f,.078f},
                {top+.027f,a+.06f,w+.016f,.105f},{top+.073f,a-.017f,w-.047f,.144f},
                {c.height,a-.115f,w-.14f,.155f}});
            if(seven) box(body,{mid,0,c.height+.001f},{a-.136f,w-.143f,.006f},rubber);
            const float inset=.19f;
            window({back,-w+inset,belt},{rearRoof,-w+inset,top},{rearRoof,w-inset,top},{back,w-inset,belt});
            for(float s:{-1.f,1.f}) {
                const float y=s*(w-inset/2);
                box(body,{(back+rearRoof)/2,y,(belt+top)/2},{.041f,inset/2,(top-belt)*.54f},green,
                    MatrixRotateY(std::atan2(rearRoof-back,top-belt)));
            }
        }
        window({dash,-w,belt},{dash,w,belt},{screen,w,top},{screen,-w,top});
        for(float s:{-1.f,1.f}) {
            const float y=s*w;
            box(body,{mid,y-s*.02f,.5f*(sill+belt)},{half,.023f,.5f*(belt-sill)},green);
            rod({back,y,belt},{dash,y,belt},.021f,spider ? hide : nickel);
            rod({dash,y,belt},{screen,y,top},spider ? .016f : .036f,spider ? nickel : green);
            if(!spider) {
                window({back,y,belt},{dash,y,belt},{screen,y,top},{rearRoof,y,top});
                rod({back,y,belt},{rearRoof,y,top},.044f,green);
                const float post=seven ? -.51f : -.415f;
                box(body,{post,y,.5f*(belt+top)},{.032f,.026f,.5f*(top-belt)},green);
                rod({rearRoof,y,top-.038f},{screen,y,top-.038f},.008f,nickel);
            }
            if(!light) for(int i=0;i<(seven || spider ? 1 : 2);++i) {
                const float x=i ? back+.12f : spider ? back+.07f : seven ? -.51f : -.415f;
                const float stop=i ? -.415f : dash-.075f;
                const float faceY=y+.006f*s;
                for(float a:{x,stop}) rod({a,faceY,sill+.075f},{a,faceY,belt},.005f,seam,5);
                rod({x,faceY,sill+.075f},{stop,faceY,sill+.075f},.005f,seam,5);
                rod({x+.066f,y+s*.031f,belt-.094f},{x+.171f,y+s*.031f,belt-.094f},.012f,nickel);
                rod({x+.07f,y,belt-.094f},{x+.07f,y+s*.037f,belt-.094f},.022f,nickel);
                for(float h:{sill+.13f,belt-.145f}) rod({stop,faceY,h},{stop,faceY,h+.049f},.01f,nickel);
            }
            for(int row=0;row<(spider ? 1 : 2);++row) {
                const float x=row ? back+.28f : -.13f*c.wheelbase;
                const float ySeat=s*.46f*w,seat=sill+.21f;
                box(body,{x,ySeat,seat},{.205f,w*.395f,.057f},hide);
                box(body,{x-.19f,ySeat,seat+.205f},{.052f,w*.401f,.215f},leather,MatrixRotateY(-.13f));
                if(!light) for(int j=-3;j<=3;++j) {
                    const float u=ySeat+j*w*.097f;
                    rod({x-.166f,u,seat+.078f},{x-.20f,u,seat+.385f},.021f,hide,8);
                    rod({x-.1f,u,seat+.05f},{x+.17f,u,seat+.05f},.014f,leather,7);
                }
            }
        }
        rod({screen,-w,top},{screen,w,top},.016f,nickel);
        rod({dash,0,belt},{screen,0,top},.012f,nickel);
        rod({screen,0,top-.015f},{screen-.055f,0,top-.064f},.008f,nickel);
        box(body,{screen-.056f,0,top-.064f},{.011f,.085f,.033f},nickel);
        for(float s:{-.45f,.45f}) {
            const auto a=Vector3{dash+.013f,s*w,belt+.01f};
            rod(a,{std::lerp(dash,screen,.48f)+.013f,s*w+.17f,std::lerp(belt,top,.48f)},.006f,iron);
        }
        if(seven) {
            const float x=rear+.086f;
            tube(body,{x-.06f,0,.808f},{x+.05f,0,.808f},.323f,.323f,rubber,true,light ? 14 : 28);
            tube(body,{x-.065f,0,.808f},{x,0,.808f},.225f,.225f,dark,true,light ? 14 : 28);
            if(!light) for(int i=0;i<28;++i) {
                const float a=tau*i/28,b=a+(i%2 ? .4f : -.4f);
                const auto edge=[&](float angle) {return Vector3{x-.069f,.225f*std::sin(angle),.808f+.225f*std::cos(angle)};};
                rod({x-.075f,.058f*std::sin(b),.808f+.058f*std::cos(b)},edge(a),.003f,nickel,5);
                rod(edge(a),edge(a+tau/28),.008f,nickel,6);
            }
            rod({x-.078f,0,.808f},{x,0,.808f},.07f,nickel,14);
        }
    }

    static void controls(Mesh& m,const Car& t,bool light=false,Parts* rig=nullptr) {
        const auto& c=t.spec();
        const bool seven=c.model==garage::Model::seven,spider=c.model==garage::Model::balilla;
        const float dash=spider ? .145f : seven ? .36f : .49f,belt=spider ? .83f : seven ? 1.f : .97f;
        const float y=t.body.seat.y;
        const Vector3 hub{t.body.seat.x+.32f,y,belt-.047f};
        const Vector3 up{.55f,0,.835f};
        const auto rim=[&](float a) {
            return Vector3Add(hub,Vector3Scale(Vector3Add(Vector3Scale(up,std::cos(a)),{0,std::sin(a),0}),.176f));
        };
        if(light) {
            const float x=t.body.seat.x,z=spider ? .966f : 1.06f;
            tube(m,{x,y,.67f},{x-.025f,y,z},.135f,.16f,{.14f,.155f,.13f,0},true,7);
            sphere(m,{x+.01f,y,z+.165f},.106f,{.64f,.39f,.245f,0},7,4);
            tube(m,{x,y,z+.208f},{x-.018f,y,z+.288f},.119f,.079f,hide,true,7);
            return;
        }
        tube(m,{dash,y,.57f},hub,.022f,.018f,iron,true,10);
        for(int i=0;i<32;++i) tube(m,rim(tau*i/32),rim(tau*(i+1)/32),.013f,.013f,oak,false,7);
        if(!rig)
            for(int i=0;i<3;++i) tube(m,hub,rim(tau*i/3+13*t.axles[0].steeringAngle_rad),.014f,.007f,nickel,true,7);
        sphere(m,hub,.035f,seam,12,6);
        if(t.driving || !t.engine) {
            const auto first=m.size();
            // Seated driver in a wool motoring coat, goggles and peaked cap.
            // The unpowered traffic drawing also supplies the distant portrait.
            constexpr Vector4 coat{.14f,.155f,.13f,0},skin{.64f,.39f,.245f,0},cap{.23f,.16f,.108f,0};
            const float x=t.body.seat.x,shoulder=spider ? .966f : 1.06f;
            tube(m,{x,y,.67f},{x-.025f,y,shoulder},.135f,.16f,coat,true,12);
            tube(m,{x,y,shoulder},{x,y,shoulder+.1f},.085f,.061f,hide,true,10);
            sphere(m,{x+.01f,y,shoulder+.165f},.106f,skin,14,9);
            tube(m,{x+.005f,y,shoulder+.208f},{x-.018f,y,shoulder+.288f},.119f,.079f,cap,true,14);
            box(m,{x+.114f,y,shoulder+.215f},{.048f,.088f,.008f},cap,MatrixRotateY(.11f));
            for(float s:{-1.f,1.f}) {
                const Vector3 elbow{x+.095f,y+s*.19f,shoulder-.19f};
                const auto hand=rim(s*1.25f);
                tube(m,{x-.02f,y+s*.11f,shoulder-.02f},elbow,.073f,.054f,coat,true,9);
                tube(m,elbow,hand,.055f,.034f,coat,true,9);
                sphere(m,hand,.04f,hide,9,6);
                tube(m,{x+.092f,y+s*.044f,shoulder+.174f},{x+.116f,y+s*.044f,shoulder+.174f},
                     .035f,.032f,iron,true,10);
                tube(m,{x,y+s*.075f,.66f},{x+.253f,y+s*.085f,.64f},.075f,.063f,coat,true,9);
            }
            if(rig) {
                (*rig)["Driver"].assign(m.begin()+first,m.end());
                m.resize(first);
            }
        }
        for(int j=0;j<4;++j) {
            const float a=dash-.081f,b=(j-1.5f)*.136f,z=belt-.089f,r=j==1 ? .058f : .043f;
            tube(m,{a,b,z},{a+.01f,b,z},r,r,nickel,true,16);
            tube(m,{a-.002f,b,z},{a,b,z},r-.006f,r-.006f,cream,true,16);
            for(int k=-4;k<=4;++k) {
                const float f=k*.55f;
                box(m,{a-.004f,b+.74f*r*std::sin(f),z+.74f*r*std::cos(f)},{.002f,.002f,.004f},seam,MatrixRotateX(-f));
            }
            if(rig) continue;
            const float fraction=j==0 ? t.volts/8 : j==1 ? t.speed*.036f : j==2 ? t.rpm/5000 :
                                 t.fuel/std::max(.01f,t.body.tankCapacity_kg);
            const float f=4.4f*(std::clamp(fraction,0.f,1.f)-.5f);
            tube(m,{a-.006f,b,z},{a-.006f,b+.72f*r*std::sin(f),z+.72f*r*std::cos(f)},.003f,.001f,seam,true,5);
        }
        if(rig) {
            tube((*rig)["Spoke"],{},{0,0,1},.014f,.007f,nickel,true,7);
            tube((*rig)["GearLever"],{},{0,0,1},.012f,.008f,nickel,true,7);
            sphere((*rig)["GearKnob"],{},.028f,seam,10,6);
            tube((*rig)["Needle"],{},{0,0,1},.003f,.001f,seam,true,5);
            return;
        }
        const int gear=t.gearbox.currentGear;
        const Vector3 knob{.034f+(gear==0 ? 0.f : gear%2 ? .06f : -.06f),gear<=0 ? 0.f : gear>2 ? -.04f : .04f,.73f};
        tube(m,{.067f,0,.43f},knob,.012f,.008f,nickel,true,7);
        sphere(m,knob,.028f,seam,10,6);
    }

    static void wheel(Mesh& m,const Car& t,const Wheel& w,float side,Vector4 tread,bool light=false,Parts* rig=nullptr) {
        const float r=w.tire.outer,b=.5f*w.tire.width,lip=r-.86f*w.tire.width;
        const auto finish=enamel(t.livery.wings,-.48f);
        const auto at=[&](float a,float radius,float y) {
            return Vector3{radius*std::sin(a),y,radius*std::cos(a)};
        };
        if(light) {
            tube(m,{0,-b,0},{0,b,0},r,r,tread,true,16);
            tube(m,{0,b,0},{0,b+.006f,0},lip,lip,finish,true,14);
            tube(m,{0,b+.006f,0},{0,b+.02f,0},.072f,.058f,nickel,true,8);
            for(int i=0;i<8;++i) {
                const float a=tau*i/8;
                tube(m,at(a,.06f,b+.01f),at(a,lip,b+.008f),.009f,.007f,nickel,false,3);
            }
            return;
        }
        const auto start=m.size();
        // Rounded sidewalls, two circumferential tread grooves and bead.
        constexpr int facets=32;
        for(int i=0;i<facets;++i) {
            const float a=w.spin+tau*i/facets,c=w.spin+tau*(i+1)/facets;
            for(float s:{-1.f,1.f}) {
                auto p=at(a,lip,s*b*.61f),q=at(c,lip,s*b*.61f);
                for(auto section:{Vector2{lip+.022f,1},Vector2{r-.024f,1},Vector2{r-.004f,.71f},
                                  Vector2{r,.39f},Vector2{r-.004f,.32f},Vector2{r,.25f},Vector2{r,0}}) {
                    const auto u=at(a,section.x,s*b*section.y),v=at(c,section.x,s*b*section.y);
                    if(s>0) quad(m,p,u,v,q,tread); else quad(m,p,q,v,u,tread);
                    p=u; q=v;
                }
                tube(m,at(a,lip,s*b*.68f),at(c,lip,s*b*.68f),.009f,.009f,nickel,false,6);
            }
        }
        for(size_t i=start;i<m.size();++i) {
            if(rig) m[i].part=contact|spin;
            else m[i].position.z=std::max(-w.tire.radius(),m[i].position.z);
        }
        tube(m,{0,-.55f*b,0},{0,.55f*b,0},lip,lip,iron,true,28);
        // The circular hub, cap and trim retain their original fixed
        // tessellation. Only the vents, spokes, studs and tread spin.
        const bool saloon=t.livery.model==garage::Model::saloon;
        if(saloon) tube(m,{0,0,0},{0,side*b*.88f,0},lip,lip*.875f,finish,true,28);
        // A wheel fitting follows the spinning attachment points. Its
        // cross-section is oriented in the hub frame by the original solver.
        const auto link=[&](Vector3 from,Vector3 to,float r0,float r1,Vector4 paint,int sides) {
            if(!rig) return tube(m,from,to,r0,r1,paint,true,sides);
            auto& shape=(*rig)["RimLink"];
            if(shape.empty()) tube(shape,{},{0,0,1},r0,r1,paint,true,sides);
            auto& pins=(*rig)[side>0 ? "RimPinsLeft" : "RimPinsRight"];
            tri(pins,from,to,Vector3Add(from,{0,0,.002f}),paint);
        };
        if(saloon) {
            for(int j=0;j<10;++j) {
                const auto p=at(w.spin+tau*j/10,.74f*lip,side*b*.89f);
                link(p,Vector3Add(p,{0,side*.003f,0}),.019f,.019f,rubber,8);
            }
        } else for(int j=0;j<28;++j) {
            const float a=w.spin+tau*j/28;
            link(at(a,.044f,side*b*1.08f),at(a+(j%2 ? .38f : -.38f),lip,side*b*.66f),
                 .004f,.003f,nickel,5);
        }
        tube(m,{0,0,0},{0,side*(b+.011f),0},.081f,.064f,finish,true,16);
        tube(m,{0,side*b,0},{0,side*(b+.021f),0},.046f,.041f,nickel,true,16);
        for(int k=0;k<5;++k) {
            const auto p=at(w.spin+tau*k/5,.054f,side*(b+.012f));
            if(!rig) sphere(m,p,.007f,nickel,6,4);
            else {
                auto& stud=(*rig)["Stud"];
                if(stud.empty()) sphere(stud,{},.007f,nickel,6,4);
                auto& pins=(*rig)[side>0 ? "StudPinsLeft" : "StudPinsRight"];
                tri(pins,p,Vector3Add(p,{.002f,0,0}),Vector3Add(p,{0,0,.002f}),nickel);
            }
        }
    }
};
}
