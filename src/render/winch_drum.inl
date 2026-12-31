namespace {
// Layer wound right/left on a geared steel drum. Everything up to the
// roller mouth is decorative; only the paid-out line is a constraint chain.
void windDrum(Mesh& mesh,const Winch& w) {
    constexpr auto d=Winch::drum,f=Winch::fairlead;
    static const auto& model=fbx::asset("winch");
    model.append(mesh,"Housing");
    const auto& wrap=model.require("Wrap");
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
            stretch(mesh,wrap,p,q);
            p=q;
        }
        remaining-=count*tau*r;
        angle-=count*tau;
        y=start+pitch*count;
    }
    model.append(mesh,"Drum",{d.x,0,d.z},MatrixRotateY(angle));
    stretch(mesh,model.require("Lead"),{d.x,y,d.z+r},{f.x,0,f.z});
    model.append(mesh,"Fairlead");
    if(!w.connected()) model.append(mesh,"Hook");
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
