namespace {
// Coordinates are in crown radii (XY) and tree heights (Z). Every fork,
// terminal shoot and textured fan is shared by all instances of a form.
constexpr float leafTag=-4.25f,woodTag=-4.125f;
Vector3 sprig(float angle,float radius,float height) {
    return {std::cos(angle)*radius,std::sin(angle)*radius,height};
}

void growTree(Mesh& mesh,int asset) {
    using namespace foliage;
    const auto species=speciesOf(asset);
    const bool alternate=asset>=count,white=species==birch;
    const bool bush=shrub(species),thick=species==baobab;
    const bool palmTree=species==palm || species==datePalm || species==banana;
    const bool redwood=species==dawnRedwood || species==coastRedwood;
    const float aspect=forms[species].width;
    const auto noise=[&](unsigned i) {
        return float(world::mixBits(i+173u*unsigned(asset))&1023u)/1023.f;
    };
    const Vector4 bark=white ? Vector4{.67f,.60f,.47f,woodTag} :
                       redwood ? Vector4{.32f,.11f,.058f,woodTag} : Vector4{.24f,.122f,.064f,woodTag};
    const auto limb=[&](Vector3 a,Vector3 b,float base,float tip,int sides=5) {
        tube(mesh,a,b,base,tip,bark,false,sides);
    };
    // Two-sided, stem-anchored cutouts. Tilt each spray around its axis
    // instead of stacking three planes on the same centre.
    const auto fan=[&](Vector3 root,Vector3 tip,float angle,float width,float twist,float tint,int sheet) {
        const auto across=sprig(angle+.25f*tau,width*std::cos(twist),aspect*width*std::sin(twist));
        auto n=Vector3Normalize(Vector3CrossProduct(across,Vector3Subtract(tip,root)));
        if(Vector3LengthSqr(n)<.9f) return;
        const auto vertex=[&](Vector3 p,float x,float y) {
            p=Vector3Add(p,Vector3Scale(across,2*x-1));
            const float scale=1.085f/std::max(1.085f,std::hypot(p.x,p.y));
            p={p.x*scale,p.y*scale,std::clamp(p.z,.012f,1.04f)};
            return EngineSceneVertex{p,n,{sheet*2.f+tint,x,y,leafTag}};
        };
        smoothQuad(mesh,vertex(root,0,0),vertex(root,1,0),vertex(tip,1,1),vertex(tip,0,1));
    };
    const float radius=thick?.215f:bush?.048f:redwood?.102f:white?.049f:palmTree?.062f:.074f;
    const Vector3 foot{0,0,.052f};
    limb({0,0,-.045f},foot,1.64f*radius,radius,9);
    for(int i=0;i<7;++i) {
        const float a=i*2.399963f,r=radius*(1.9f+noise(i));
        const auto knee=sprig(a,r,.013f);
        const bool prop=species==mangrove;
        limb({0,0,prop?.32f:species==kapok?.29f:thick?.14f:.068f},knee,.61f*radius,.22f*radius,5);
        limb(knee,sprig(a+.16f,prop?.55f:r*1.52f,-.021f),.23f*radius,0,4);
    }

    if(palmTree) {
        const bool broad=species==banana;
        const Vector3 bend{alternate?.14f:-.098f,0,.32f},top{.03f,0,broad?.48f:.72f};
        limb(foot,bend,radius,.052f,8);
        limb(bend,top,.053f,.037f,8);
        const int leaves=alternate?18:15;
        for(int i=0;i<leaves;++i) {
            const float angle=i*2.399963f+.25f*noise(i),r=.89f-.46f*i/leaves;
            const auto path=[&](float t) {
                return Vector3Add(top,sprig(angle,r*t,((broad?.68f:.34f)+.41f*i/leaves)*t-(broad?.73f:.47f)*t*t));
            };
            for(int j=0;j<7;++j) {
                const float t=j/7.f;
                const auto a=path(t),b=path(t+1/7.f);
                limb(a,b,.013f-.01f*t,.012f-.01f*t,3);
                const float width=(broad?.24f:.19f)*std::sin((t+.071f)*tau*.5f);
                for(float sign:{-1.f,1.f}) {
                    const float heading=angle+sign*(broad?1.46f:1.04f);
                    const auto edge=sprig(heading,width,-.035f-.04f*noise(i*10+j));
                    fan(a,Vector3Add(b,edge),heading,.11f,.35f*sign,.74f+.017f*i+.05f*sign,broad?0:1);
                }
            }
        }
        return;
    }
    if(needles(species) && !bush && species!=stonePine) {
        const bool column=species==cypress,flat=species==cedar || species==scotsPine;
        const int tiers=(flat?6:8)+int(alternate);
        limb(foot,{0,0,.986f},radius,.007f,9);
        for(int j=0;j<tiers;++j) {
            const float t=j/float(tiers);
            const float base=std::lerp(flat?.42f:species==spruce?.13f:redwood?.28f:.19f,.96f,t);
            const float spread=column ? .87f*std::pow(1-t*t,.65f) :
                               flat ? .88f-.56f*t*t : .90f-.78f*t;
            for(int i=0;i<5;++i) {
                const int k=j*5+i;
                const float angle=i*tau/5+j*2.4f+.32f*noise(k);
                const float z=base+.042f*noise(k+1);
                const float r=spread*(.79f+.20f*noise(k+2));
                const float slope=(column?.052f:flat?.015f:species==fir?.002f:-.038f)*(1-t);
                const auto joint=sprig(angle,.46f*r,z+slope);
                const auto tip=sprig(angle,r,z+2*slope+.032f);
                limb({0,0,z},joint,.021f,.012f,4);
                limb(joint,tip,.013f,.003f,3);
                for(int h=0;h<4;++h) {
                    const float side=h%2 ? 1.f:-1.f;
                    const auto a=Vector3Lerp({0,0,z},joint,h<2?.37f:1.f);
                    const float heading=angle+side*(h<2?.95f:.59f);
                    const auto twig=Vector3Add(a,sprig(heading,r*.45f,slope-.026f*(1-t)));
                    limb(a,twig,.009f,0,3);
                    fan(a,twig,heading,.30f*r+.06f,side*.5f,.78f+.36f*t,1);
                    fan(twig,Vector3Add(twig,sprig(heading,.19f*r,(column?.116f:.066f)*(1-.62f*t))),
                        heading,.22f*r+.05f,side*.91f,.86f+.30f*t,2);
                }
                fan(joint,tip,angle,.21f*r+.048f,.31f,1.f,1);
                fan(joint,Vector3Add(tip,{0,0,-.066f}),angle,.24f*r+.04f,1.13f,.87f,2);
            }
        }
        for(int i=0;i<5;++i) fan({0,0,.89f},sprig(i*2.4f,.12f,1.01f),i*2.4f,.14f,0,1.12f,1);
        return;
    }

    const bool umbrella=species==stonePine || species==acacia;
    const bool weeping=species==willow;
    const float fork=bush?.073f:species==olive?.24f:species==kapok?.55f:
                     species==acacia?.38f:umbrella?.54f:thick?.52f:white?.31f:.23f;
    const Vector3 joint{alternate?-.074f:.025f,0,fork},leader{alternate?.11f:-.05f,.046f,.80f};
    const auto bend=Vector3Add(Vector3Lerp(foot,joint,.52f),{.027f,-.018f,0});
    limb(foot,bend,radius,radius*(thick?1.11f:.86f),9);
    limb(bend,joint,radius*(thick?1.12f:.88f),radius*.69f,9);
    limb(joint,leader,radius*.7f,.011f,7);
    const int arms=(bush?9:thick?10:13)+int(alternate);
    for(int i=0;i<arms;++i) {
        const float t=i/float(arms-1),angle=2.399963f*i+.47f*noise(i);
        const float spread=bush?.76f:umbrella?.74f:white?.59f:.68f;
        const float r=spread*(1-.79f*t*t)*(.86f+.14f*noise(31+i));
        const float z=species==acacia?.77f+.10f*t:umbrella?.78f+.13f*t:weeping?.65f+.19f*t:
                      bush?.29f+.51f*t:std::lerp(fork+.19f,.85f,t);
        const auto start=bush ? foot : Vector3Lerp(joint,leader,t*.86f);
        const auto elbow=sprig(angle-.18f,r*(thick?.74f:.52f),std::lerp(start.z,z,.51f));
        limb(start,elbow,(thick?.066f:.036f)*(1-.5f*t),.017f);
        for(int k=-1;k<=1;++k) {
            const int seed=3*i+k+1;
            const float a=angle+k*.46f;
            const float reach=r*(1-.13f*noise(3*seed));
            const auto twig=sprig(a,reach,z-.072f*noise(3*seed+1)*std::abs(k));
            const auto crook=Vector3Add(Vector3Lerp(elbow,twig,.59f),{0,.023f,white?.078f:.017f});
            limb(elbow,crook,.018f,.011f,4);
            limb(crook,twig,.012f,.004f,3);
            // Fork again into fine perennial spurs. Foliage alone thins
            // in winter; the winter silhouette still has terminal twigs.
            for(int j=0;j<4;++j) {
                const int id=seed*4+j;
                const float a2=a+j*1.61f+.35f*noise(5*id);
                const float dz=(umbrella?.069f:.132f)*(.31f+noise(id+71));
                const auto origin=j<2 ? twig : Vector3Lerp(crook,twig,.47f);
                const auto spur=Vector3Add(origin,sprig(a2,.118f,(j==2?-.46f:.54f)*dz));
                limb(origin,spur,.0065f,0,3);
                for(int m=0;m<3;++m) {
                    const float dir=a2+1.23f*(m-1);
                    const float rise=weeping && m!=1 ? -.32f*noise(id+57)-.11f : (m==0?-.79f:.85f)*dz;
                    auto end=Vector3Add(spur,sprig(dir,weeping?.097f:.22f,rise));
                    const float light=(.69f+.32f*t)+.18f*noise(id*3+m);
                    fan(spur,end,dir,weeping?.108f:.165f,(m-1)*.92f,light,1+(id+m)%2);
                }
            }
        }
    }
}
// Sample the same petioles for nearby individual leaf instances and
// emission. Keep the immutable meshes shared across atlas refresh jobs.
struct TreeAsset {
    Mesh mesh;
    std::vector<Vector3> buds;
};
const TreeAsset& treeAsset(int id) {
    static const auto assets=[] {
        std::array<TreeAsset,foliage::assets> result;
        for(int i=0;i<foliage::assets;++i) {
            auto& tree=result[i];
            growTree(tree.mesh,i);
            for(size_t j=0;j<tree.mesh.size();) {
                const auto* v=tree.mesh.data()+j;
                if(v->material.w!=leafTag) { j+=3; continue; }
                tree.buds.push_back(Vector3Lerp(v[0].position,v[2].position,.5f));
                j+=6;
            }
        }
        return result;
    }();
    return assets[id];
}
} // namespace
