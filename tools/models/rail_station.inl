// A small continental junction station. Metres relative to platform level.
// Front faces point towards the railway (-Y). The two lower roofs terminate
// inside the central masonry, below its cornice.
namespace depot {
constexpr Vector4 stucco{.85f,.57f,.30f,0},limestone{.96f,.837f,.607f,0},
    sandstone{.716f,.445f,.243f,0},brick{.44f,.13f,.069f,0},tile{.49f,.112f,.055f,-.11f},
    clay{.65f,.208f,.092f,0},shadow{.128f,.051f,.031f,0},timber{.25f,.081f,.04f,0},
    enamel{.026f,.153f,.142f,-.26f},trim{.09f,.294f,.237f,-.32f},
    window{.097f,.214f,.245f,-.77f},reflection{.177f,.338f,.36f,-.78f},
    granite{.28f,.265f,.236f,0},lead{.115f,.135f,.14f,-.41f};

struct Wall {
    Mesh& mesh;
    Vector3 centre;
    float angle;
    Vector3 point(float x,float z,float out) const {
        return Vector3Add(centre,Vector3Transform({x,-out,z},MatrixRotateZ(angle)));
    }
    void block(float x,float z,float out,float w,float h,float depth,Vector4 paint) const {
        box(mesh,point(x,z,out),{w*.5f,depth*.5f,h*.5f},paint,MatrixRotateZ(angle));
    }
    void panel(float x,float z,float out,float w,float h,Vector4 paint) const {
        float a=x-w*.5f,b=x+w*.5f,c=z-h*.5f,d=z+h*.5f;
        quad(mesh,point(a,c,out),point(b,c,out),point(b,d,out),point(a,d,out),paint);
    }
    // Raised archivolt and deep reveal. The fanlight and each voussoir
    // use exactly the same stations, including the two springing points.
    void opening(float x,float sill,float spring,float r,bool door=false) const {
        float h=spring-sill,mid=sill+.5f*h;
        block(x,mid,.036f,2*r,h,.096f,enamel);
        panel(x,mid,.091f,2*r-.155f,h-.145f,window);
        for(float side:{-1.f,1.f}) {
            float jamb=x+side*(r+.09f);
            block(jamb,mid,.075f,.18f,h,.17f,limestone);
            block(jamb,spring-.06f,.109f,.27f,.125f,.227f,sandstone);
            if(door) {
                float leaf=x+side*r*.5f;
                panel(leaf,.49f,.109f,r-.063f,.935f,enamel);
                panel(leaf,.48f,.119f,r-.201f,.67f,trim);
                panel(leaf,.48f,.13f,r-.28f,.58f,pine);
                block(x+side*.11f,1.08f,.16f,.043f,.27f,.068f,brass);
            }
        }
        panel(x,mid,.142f,.064f,h,trim);
        panel(x,spring-.035f,.138f,2*r,.07f,enamel);
        panel(x,spring-.602f,.108f,2*r-.09f,.047f,trim);
        if(!door) {
            panel(x,sill+.54f,.108f,2*r-.09f,.045f,trim);
            block(x,sill-.067f,.108f,2*r+.52f,.135f,.27f,limestone);
            block(x,sill-.164f,.062f,2*r+.21f,.069f,.15f,sandstone);
        } else block(x,.038f,.178f,2*r+.35f,.078f,.44f,granite);
        auto arc=[&](int i,float radius,float depth) {
            float a=PI*i/10;
            return point(x+radius*std::cos(a),spring+radius*std::sin(a),depth);
        };
        for(int i=0;i<10;++i) {
            auto a=arc(i,r,.16f),b=arc(i+1,r,.16f);
            auto c=arc(i,r+.18f,.16f),d=arc(i+1,r+.18f,.16f);
            tri(mesh,point(x,spring,.087f),arc(i,r,.087f),arc(i+1,r,.087f),reflection);
            quad(mesh,a,c,d,b,i%2?sandstone:limestone);
            quad(mesh,c,arc(i,r+.18f,0),arc(i+1,r+.18f,0),d,sandstone);
            quad(mesh,a,b,arc(i+1,r,.083f),arc(i,r,.083f),shadow);
        }
        for(int i:{2,5,8}) {
            float u=.019f*std::sin(PI*i/10),v=-.019f*std::cos(PI*i/10);
            float dx=r*std::cos(PI*i/10),dz=r*std::sin(PI*i/10);
            quad(mesh,point(x+u,spring,.116f),point(x+dx+u,spring+dz,.116f),
                 point(x+dx-u,spring+dz,.116f),point(x-u,spring,.116f),enamel);
        }
        block(x,spring+r+.085f,.18f,.186f,.279f,.092f,limestone);
    }
    void upper(float x,bool shutters) const {
        block(x,5.30f,.061f,1.22f,1.88f,.16f,limestone);
        panel(x,5.3f,.149f,1.035f,1.74f,enamel);
        for(float side:{-1.f,1.f}) {
            panel(x+side*.236f,5.09f,.155f,.401f,1.15f,window);
            panel(x+side*.236f,5.91f,.155f,.401f,.36f,reflection);
            if(!shutters) continue;
            float centre=x+side*.806f;
            block(centre,5.3f,.057f,.36f,1.76f,.127f,enamel);
            for(int i=0;i<9;++i) panel(centre,4.59f+i*.177f,.13f,.274f,.13f,trim);
            for(float z:{4.67f,5.92f}) panel(centre,z,.135f,.355f,.041f,iron);
        }
        block(x,4.32f,.11f,1.49f,.145f,.252f,sandstone);
        block(x,6.27f,.11f,1.46f,.13f,.239f,limestone);
        block(x,6.365f,.123f,1.6f,.069f,.268f,brick);
    }
    void quoins(float x,int rows) const {
        for(int i=0;i<rows;++i)
            block(x,.695f+i*.395f,.033f,i%2?.32f:.48f,.368f,.095f,limestone);
    }
    void clock() const {
        auto disc=[&](float r,float d,Vector4 colour) {
            tube(mesh,point(0,7.77f,d),point(0,7.77f,d+.069f),r,r,colour,true,32);
        };
        disc(.764f,.018f,timber);
        disc(.692f,.08f,brass);
        disc(.636f,.143f,limestone);
        for(int i=0;i<12;++i) {
            float a=tau*i/12;
            auto p=[&](float r,float u) {
                return point(std::sin(a)*r+std::cos(a)*u,7.77f+std::cos(a)*r-std::sin(a)*u,.218f);
            };
            float r=i%3?.49f:.439f;
            quad(mesh,p(r,-.019f),p(r,.019f),p(.58f,.019f),p(.58f,-.019f),iron);
        }
        disc(.064f,.267f,brass);
    }
};

// One closed, pitched shell. Row boundaries share vertices. There is no
// overlap between adjacent tile courses, even in an orthographic view.
void roof(Mesh& m,float x,float angle,float span,float depth,float wall,float rise,bool wing) {
    Wall local{m,{x,0,0},angle};
    float peak=wall+rise,outer=span+.418f,end=depth+.40f;
    float slope=rise/span;
    for(float side:{-1.f,1.f}) {
        auto eave=local.point(0,0,side*depth);
        Wall gable{m,eave,angle+(side<0?PI:0)};
        tri(m,gable.point(-span,wall,0),gable.point(span,wall,0),gable.point(0,peak,0),stucco);
        if(!wing || side*(x>0?1:-1)>0) {
            gable.block(0,wall-.025f,.075f,2*span+.11f,.144f,.165f,timber);
            if(wing) {
                gable.block(0,wall+.545f,.045f,1.15f,.621f,.105f,timber);
                for(int i=0;i<5;++i) gable.panel(0,wall+.329f+i*.107f,.108f,.97f,.072f,enamel);
            } else {
                gable.clock();
                for(float a:{-2.34f,-1.47f,1.47f,2.34f}) {
                    float height=rise-slope*std::abs(a);
                    gable.block(a,wall+height*.5f,.054f,.117f,height,.12f,timber);
                }
            }
        }
        auto rp=[&](float u,float v,float z=0.f) {
            return local.point(u*side,peak-u*slope+z,v*side);
        };
        int rows=wing?12:16;
        for(int i=0;i<rows;++i) {
            float a=outer*i/rows,b=outer*(i+1)/rows;
            for(int j=0;j<2;++j) {
                float t=j?b:b-.021f;
                quad(m,rp(a,end,.146f),rp(t,end,.146f),rp(t,-end,.146f),rp(a,-end,.146f),
                     j?brick:(i%4==0?Vector4{.54f,.134f,.067f,0}:tile));
                a=t;
            }
        }
        quad(m,rp(0,-end),rp(outer,-end),rp(outer,end),rp(0,end),shadow);
        quad(m,rp(outer,end),rp(outer,-end),rp(outer,-end,.146f),rp(outer,end,.146f),timber);
        for(float g:{-end,end}) {
            auto a=rp(0,g),b=rp(outer,g);
            if(g<0) quad(m,b,a,rp(0,g,.146f),rp(outer,g,.146f),timber);
            else quad(m,a,b,rp(outer,g,.146f),rp(0,g,.146f),timber);
            beam(m,rp(0,g,.131f),rp(outer,g,.131f),.057f,clay);
        }
        tube(m,rp(outer+.042f,end,.014f),rp(outer+.042f,-end,.014f),.071f,.071f,lead,true,8);
    }
    tube(m,local.point(0,peak+.156f,end+.045f),local.point(0,peak+.156f,-end-.045f),.112f,.112f,clay,true,10);
}

void building(Mesh& m) {
    // Foundation extends below the rail bed to seat the building on grades.
    box(m,{0,0,-.55f},{3.71f,3.407f,.55f},granite);
    box(m,{0,0,3.52f},{3.60f,3.3f,3.52f},stucco);
    roof(m,0,0,3.6f,3.3f,7.04f,2.32f,false);
    for(float side:{-1.f,1.f}) {
        float x=6.9f*side;
        box(m,{x,0,-.55f},{3.302f,2.83f,.55f},granite);
        box(m,{x,0,1.92f},{3.3f,2.75f,1.92f},stucco);
        roof(m,x,PI/2,2.75f,3.3f,3.84f,1.59f,true);
        Wall front{m,{0,-side*3.3f,0},side>0?0:PI};
        for(float pos:{-2.15f,0.f,2.15f}) {
            front.opening(pos,pos==0?0:.89f,2.43f,pos==0?.827f:.589f,pos==0);
            front.upper(pos,true);
        }
        for(float dir:{-1.f,1.f}) {
            front.block(dir*2.35f,.23f,.049f,2.5f,.46f,.115f,granite);
            front.quoins(dir*3.389f,16);
            Wall lower{m,{dir*6.9f,-side*2.75f,0},side>0?0:PI};
            lower.block(0,.222f,.05f,6.60f,.444f,.124f,granite);
            lower.block(0,3.43f,.064f,6.61f,.138f,.152f,limestone);
            lower.block(0,3.594f,.077f,6.61f,.14f,.181f,timber);
            for(float bay:{-1.42f,1.42f}) lower.opening(bay,.81f,2.45f,.68f);
            lower.quoins(dir*side*3.06f,7);
            float near=dir*9.975f;
            tube(m,{near,side*3.19f,-.69f},{near,side*3.19f,3.608f},.069f,.069f,lead,true,8);
            for(float z:{.35f,2.91f}) box(m,{near,side*2.982f,z},{.083f,.195f,.046f},lead);
        }
        front.block(0,3.794f,.07f,7.37f,.224f,.187f,limestone);
        front.block(0,3.946f,.086f,7.42f,.085f,.21f,brick);
        front.block(0,6.74f,.065f,7.28f,.129f,.16f,limestone);
        Wall flank{m,{10.2f*side,0,0},side*PI/2};
        flank.block(0,.218f,.042f,5.56f,.436f,.108f,granite);
        flank.block(0,3.43f,.062f,5.54f,.14f,.146f,limestone);
        for(float dir:{-1.f,1.f}) {
            flank.opening(dir*1.08f,.82f,2.42f,.633f);
            flank.quoins(dir*2.51f,7);
        }
        // The wing ridge meets a taller wall. Two short attic lights
        // sit outside its slope, under the central eave.
        Wall upperEnd{m,{side*3.6f,0,0},side*PI/2};
        upperEnd.block(0,6.51f,.055f,6.62f,.126f,.136f,timber);
        for(float end:{-1.f,1.f}) {
            float u=end*1.88f;
            upperEnd.block(u,5.595f,.055f,1.14f,1.411f,.124f,limestone);
            upperEnd.panel(u,5.595f,.124f,.975f,1.276f,enamel);
            for(float q:{-.214f,.214f}) {
                upperEnd.panel(u+q,5.43f,.134f,.367f,.79f,window);
                upperEnd.panel(u+q,6.02f,.134f,.367f,.258f,reflection);
            }
            upperEnd.block(u,4.876f,.091f,1.27f,.119f,.211f,sandstone);
            upperEnd.block(u,6.32f,.11f,1.28f,.075f,.25f,brick);
            upperEnd.block(end*3.135f,5.24f,.05f,.185f,2.52f,.12f,timber);
        }
        // Paired terracotta flues on a corbelled brick stack.
        box(m,{side*7.9f,.53f,5.298f},{.408f,.318f,.99f},brick);
        for(float z:{5.94f,6.29f}) box(m,{side*7.9f,.53f,z},{.473f,.382f,.077f},sandstone);
        for(float dir:{-1.f,1.f}) {
            Vector3 foot{side*7.9f+.188f*dir,.53f,6.36f};
            Vector3 top{foot.x,foot.y,6.88f};
            tube(m,foot,top,.143f,.111f,clay,true,10);
            tube(m,{top.x,top.y,6.81f},top,.144f,.144f,timber,false,10,.041f);
        }
    }
    // Street entrance, three stone steps. The platform side is flush.
    for(int i=0;i<3;++i) {
        float h=.55f-i*.154f;
        box(m,{0,3.54f+i*.322f,-.575f+h*.5f},{1.57f,.164f,h*.5f},granite);
        box(m,{0,3.55f+i*.322f,-.582f+h},{1.61f,.174f,.026f},sandstone);
    }
    // Flashed entrance hood, with glazed panels and wrought iron brackets.
    for(float side:{-1.f,1.f}) {
        Wall entrance{m,{0,-side*3.3f,0},side>0?0:PI};
        for(float dir:{-1.f,1.f}) {
            float pos=1.243f*dir;
            entrance.block(pos,2.839f,.148f,.074f,1.28f,.081f,enamel);
            beam(m,entrance.point(pos,2.36f,.15f),entrance.point(pos,3.42f,1.34f),.038f,enamel);
            beam(m,entrance.point(pos,2.85f,.15f),entrance.point(pos,3.44f,.83f),.029f,trim);
            beam(m,entrance.point(pos,3.53f,.12f),entrance.point(pos,3.41f,1.52f),.048f,enamel);
        }
        entrance.block(0,3.419f,1.499f,3.81f,.145f,.117f,enamel);
        entrance.block(0,3.374f,1.572f,3.86f,.038f,.04f,brass);
        box(m,entrance.point(0,3.546f,.79f),{1.87f,.754f,.035f},reflection,MatrixRotateX(.088f*side));
        for(int i=-4;i<=4;++i)
            beam(m,entrance.point(i*.46f,3.654f,.025f),entrance.point(i*.46f,3.516f,1.54f),.031f,lead);
    }
}

void shelters(Parts& p) {
    auto& m=p["Canopy"];
    box(m,{0,0,3.378f},{2.5f,.081f,.094f},enamel);
    for(float side:{-1.f,1.f}) {
        float y=side*1.314f;
        tube(m,{0,y,0},{0,y,.434f},.116f,.096f,enamel,true,8);
        tube(m,{0,y,.42f},{0,y,3.063f},.071f,.054f,trim,true,8);
        for(float z:{.11f,.436f,2.52f,2.995f})
            tube(m,{0,y,z},{0,y,z+.064f},.096f,.104f,sandstone,true,8);
        for(float end:{-1.f,1.f}) {
            beam(m,{0,y,2.468f},{end*.934f,y,3.056f},.041f,enamel);
            beam(m,{0,y,2.69f},{end*.434f,y,3.055f},.024f,trim);
        }
        beam(m,{0,y,2.495f},{0,0,3.378f},.043f,enamel);
        box(m,{0,y,3.086f},{2.5f,.074f,.09f},enamel);
        box(m,{0,side*.9f,3.374f},{2.5f,.933f,.051f},lead,MatrixRotateX(-side*.256f));
        box(m,{0,side*1.8f,3.079f},{2.5f,.062f,.096f},enamel);
        box(m,{0,side*1.852f,3.11f},{2.5f,.02f,.021f},limestone);
        for(int i=-2;i<=2;++i) beam(m,{float(i),0,3.655f},{float(i),side*1.8f,3.191f},.023f,trim);
    }
    // The full width of this one-metre section is fitted to the local
    // gap between the curved platform and the straight entrance wall.
    box(p["Apron"],{0,.5f,-.555f},{.5f,.5f,.555f},granite);
    for(auto tag:{"ClockHour","ClockMinute"}) {
        float length=std::string_view(tag)=="ClockHour"?.357f:.536f;
        auto& hand=p[tag];
        box(hand,{0,0,length*.4f},{.024f,.008f,length*.58f},iron);
        box(hand,{0,0,.78f*length},{.037f,.009f,.037f},iron,MatrixRotateY(.785398f));
    }
}
}
