namespace {
// Layer wound right/left on a geared steel drum. Everything up to the
// roller mouth is decorative; only the paid-out line is a constraint chain.
void windDrum(Mesh& mesh,const Winch& w) {
    constexpr auto dark=Coachwork::iron,trim=Coachwork::brass,paint=Coachwork::green;
    constexpr Vector4 wire{.34f,.32f,.27f,0},rim{.45f,.48f,.46f,-.5f};
    constexpr auto d=Winch::drum,f=Winch::fairlead;
    const auto shaft=[&](float a,float b,float r,Vector4 color) {
        tube(mesh,{d.x,a,d.z},{d.x,b,d.z},r,r,color,true,16);
    };
    box(mesh,{-3.08f,0,.51f},{.09f,.975f,.055f},dark);
    for(float side:{-1.f,1.f}) {
        box(mesh,{-2.95f,.37f*side,.61f},{.19f,.044f,.054f},dark);
        box(mesh,{d.x,.265f*side,.67f},{.102f,.022f,.107f},paint);
        shaft(.212f*side,.239f*side,.126f,dark);
        shaft(.293f*side,.31f*side,.079f,trim);
    }
    shaft(-.289f,.29f,.066f,dark);
    shaft(.31f,.52f,.093f,paint);
    shaft(.51f,.54f,.086f,dark);
    shaft(-.394f,-.3f,.103f,paint);
    for(int i=0;i<5;++i) shaft(.33f+.026f*i,.341f+.026f*i,.097f,dark);

    constexpr int turns=34;
    float remaining=Winch::limit-w.paid;
    float y=-.204f,r=.066f,angle=0;
    for(int layer=0;layer<2 && remaining>0;++layer) {
        r=.074f+.013f*layer;
        const float count=std::min(float(turns),remaining/(tau*r));
        const float pitch=layer ? -.012f : .012f;
        const float start=layer ? .204f : -.204f;
        const auto coil=[&](float turn) {
            const float a=(turn-count)*tau;
            return Vector3{d.x+r*std::sin(a),start+pitch*turn,d.z+r*std::cos(a)};
        };
        // Only draw the exposed wraps on the first layer.
        const float exposed=layer ? count : std::min(count,turns+1-
            std::max(0.f,remaining-count*tau*r)/(tau*.087f));
        Vector3 p=coil(0);
        for(int i=1;i<=int(std::ceil(exposed*12));++i) {
            const auto q=coil(std::min(exposed,i/12.f));
            tube(mesh,p,q,.0066f,.0066f,wire,false,5);
            p=q;
        }
        remaining-=count*tau*r;
        angle-=count*tau;
        y=start+pitch*count;
    }
    // A rotating brass flange spoke and the moving last wrap make the
    // direction readable even at low speed.
    for(float side:{-1.f,1.f}) {
        const Vector3 centre{d.x,.243f*side,d.z};
        for(int i=0;i<3;++i) {
            const float a=angle+i*tau/3;
            tube(mesh,centre,{d.x+.113f*std::sin(a),centre.y,d.z+.113f*std::cos(a)},.009f,.009f,trim,true,6);
        }
    }
    // Exposed drive dog on the reduction case, visible end-on.
    shaft(-.407f,-.395f,.068f,trim);
    for(float side:{-1.f,1.f}) {
        const float x=d.x+side*.046f*std::sin(angle),z=d.z+side*.046f*std::cos(angle);
        tube(mesh,{x,-.406f,z},{x,-.418f,z},.011f,.011f,dark,true,6);
    }
    tube(mesh,{d.x,y,d.z+r},{f.x,0,f.z},.007f,.007f,wire,false,6);
    for(float side:{-1.f,1.f}) {
        box(mesh,{f.x+.062f,side*.091f,.643f},{.069f,.016f,.085f},dark);
        tube(mesh,{f.x,-.094f,f.z+.048f*side},{f.x,.094f,f.z+.048f*side},.029f,.029f,rim,true,10);
        tube(mesh,{f.x-.012f,.056f*side,f.z-.052f},{f.x-.012f,.056f*side,f.z+.052f},.018f,.018f,trim,true,8);
    }
    if(!w.connected()) {
        tube(mesh,{f.x,0,f.z},{f.x-.065f,0,f.z},.019f,.019f,rim,true,8);
        tube(mesh,{f.x-.065f,0,f.z},{f.x-.065f,0,.604f},.025f,.016f,trim,true,8);
        tube(mesh,{f.x-.065f,0,.604f},{f.x-.02f,0,.625f},.016f,.009f,trim,true,8);
    }
}

void buildDrum(Mesh& mesh,const Winch& w) {
    // The stowed assembly is identical on every vehicle, even while driving.
    if(w.connected()) return windDrum(mesh,w);
    static const Mesh stowed=[] {
        Mesh model;
        windDrum(model,{});
        return model;
    }();
    mesh.insert(mesh.end(),stowed.begin(),stowed.end());
}
}
