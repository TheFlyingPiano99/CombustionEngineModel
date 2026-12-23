namespace {
// Unit trees grow along +Z. Leaves store lightness, not a particular
// season's RGB. The same material split is rasterized into the atlas.
constexpr float leafTag=-4.25f,woodTag=-4.125f;
Vector4 leafShade(float light) { return {light,0,0,leafTag}; }
Vector3 sprig(float angle,float radius,float height) {
    return {std::cos(angle)*radius,std::sin(angle)*radius,height};
}

void growTree(Mesh& mesh,foliage::Species species) {
    using namespace foliage;
    const bool white=species==birch;
    const Vector4 bark=white ? Vector4{.67f,.60f,.47f,woodTag} : Vector4{.24f,.122f,.064f,woodTag};
    const auto limb=[&](Vector3 a,Vector3 b,float base,float tip,int sides=5) {
        tube(mesh,a,b,base,tip,bark,false,sides);
    };
    const auto noise=[&](unsigned i) {
        return float(world::mixBits(i+173u*unsigned(species))&1023u)/1023.f;
    };
    // Small double-sided folds give the perimeter holes and points without
    // paying for individual leaves over the opaque interior of a crown.
    const auto spray=[&](Vector3 a,Vector3 tip,float angle,float width,float light) {
        const auto mid=Vector3Lerp(a,tip,.45f);
        const auto leaf=leafShade(light);
        for(float side:{-1.f,1.f}) {
            const auto edge=Vector3Add(mid,sprig(angle+side*tau*.25f,width,-.38f*width));
            tri(mesh,a,edge,tip,leaf);
            tri(mesh,tip,edge,a,leaf);
        }
    };
    // Irregular ellipsoids oriented along the twigs. Two staggered rings
    // share normals across facets; shaded low leaves give the canopy depth.
    const auto cluster=[&](Vector3 center,float angle,float rx,float ry,float rz,
                           float slope,int seed,float light) {
        constexpr int sides=7;
        const auto point=[&](float x,float y,float z) {
            return Vector3Add(center,Vector3Add(sprig(angle,rx*x,rz*z+slope*x),
                                                 sprig(angle+tau*.25f,ry*y,0)));
        };
        const auto vertex=[&](float a,float z,float r,float tint) {
            const float x=r*std::cos(a),y=r*std::sin(a);
            auto n=Vector3Add(sprig(angle,(x-slope*z/rz)/rx,z/rz),sprig(angle+tau*.25f,y/ry,0));
            return EngineSceneVertex{point(x,y,z),Vector3Normalize(n),leafShade(light*tint)};
        };
        const auto top=vertex(0,1,.08f,1.14f),bottom=vertex(0,-.8f,.05f,.52f);
        std::array<EngineSceneVertex,sides> upper,lower;
        for(int i=0;i<sides;++i) {
            const auto k=31*seed+4*i;
            const float a=tau*i/sides+.34f*seed;
            upper[i]=vertex(a,.28f+.24f*noise(k),.68f+.31f*noise(k+1),.87f+.18f*noise(k+2));
            lower[i]=vertex(a+.38f,-.15f-.27f*noise(k+2),.73f+.27f*noise(k+3),.64f+.16f*noise(k));
        }
        for(int i=0;i<sides;++i) {
            const int j=(i+1)%sides;
            mesh.insert(mesh.end(),{upper[i],upper[j],top,lower[j],lower[i],bottom});
            smoothQuad(mesh,lower[i],lower[j],upper[j],upper[i]);
        }
        for(int i=0;i<5;++i) {
            const float a=.34f*seed+tau*i/5;
            const float x=std::cos(a),y=std::sin(a);
            const float z=noise(37*seed+i)-.45f;
            spray(point(.56f*x,.56f*y,.22f*z),point(1.22f*x,1.22f*y,z),angle+a,
                  .19f*ry,light*(.91f+.19f*z));
        }
    };

    const bool thick=species==baobab,low=species==juniper || species==olive;
    const bool column=species==cypress,flat=species==cedar;
    const bool conifer=column || flat || species==spruce || species==fir || species==larch;
    const bool tropical=species==palm || species==banana;
    const float radius=thick?.215f:low || column?.098f:white?.049f:tropical?.062f:.071f;
    // Flared foot with uneven tapered surface roots and kapok buttresses.
    const Vector3 foot{0,0,.052f};
    limb({0,0,-.045f},foot,1.64f*radius,radius,9);
    for(int i=0;i<7;++i) {
        const float a=i*2.399963f,r=radius*(1.9f+noise(i));
        const auto knee=sprig(a,r,.013f);
        limb({0,0,species==kapok?.29f:thick?.14f:.068f},knee,.61f*radius,.22f*radius,5);
        limb(knee,sprig(a+.16f,r*1.52f,-.021f),.23f*radius,0,4);
    }

    if(tropical) {
        const bool fan=species==banana;
        const Vector3 bend{-.098f,0,.32f},top{.03f,0,fan?.48f:.72f};
        limb(foot,bend,radius,.052f,8);
        limb(bend,top,.053f,.037f,8);
        for(int i=0;i<15;++i) {
            const float angle=i*2.399963f,r=.91f-.029f*i;
            const auto path=[&](float t) {
                return Vector3Add(top,sprig(angle,r*t,((fan?.68f:.34f)+.029f*i)*t-(fan?.73f:.47f)*t*t));
            };
            for(int j=0;j<10;++j) {
                const float t=j*.1f;
                const auto a=path(t),b=path(t+.1f);
                limb(a,b,.012f-.01f*t,.011f-.01f*t,3);
                const float width=(fan?.183f:.157f)*std::sin((t+.05f)*tau*.5f);
                for(float sign:{-1.f,1.f}) {
                    const auto edge=sprig(angle+sign*(fan?1.44f:1.04f),width,-.04f-.05f*noise(i*10+j));
                    auto l=Vector3Add(a,edge),h=Vector3Add(b,edge);
                    if(!fan || j%4==0) h=Vector3Lerp(l,h,.59f);
                    const auto leaf=leafShade(.76f+.022f*i+.065f*sign);
                    quad(mesh,a,b,h,l,leaf);
                    quad(mesh,l,h,b,a,leaf);
                }
            }
        }
        return;
    }
    if(conifer) {
        const int tiers=flat?6:8;
        limb(foot,{0,0,.982f},radius,.009f,8);
        for(int j=0;j<tiers;++j) {
            const float t=j/float(tiers);
            const float base=std::lerp(flat?.37f:species==spruce?.16f:.21f,.95f,t);
            const float spread=column ? .87f*std::pow(1-t*t,.65f) :
                               flat ? .88f-.56f*t*t : .91f-.78f*t;
            for(int i=0;i<5;++i) {
                const int k=j*5+i;
                const float angle=i*tau/5+j*2.4f+.32f*noise(k);
                const float z=base+.046f*noise(k+1);
                const float r=spread*(.79f+.20f*noise(k+2));
                const float slope=(column?.052f:flat?.015f:species==fir?.002f:-.038f)*(1-t);
                const auto joint=sprig(angle,.46f*r,z+slope);
                const auto tip=sprig(angle,r,z+2*slope+.032f);
                limb({0,0,z},joint,.021f,.012f,4);
                limb(joint,tip,.013f,.003f,3);
                cluster(joint,angle,.51f*r,.37f*r,flat?.052f:species==larch?.067f:.102f,
                        slope,k,.81f+.38f*t);
                // Drooping secondary boughs either side of the upturned tip.
                for(float side:{-1.f,1.f})
                    spray(joint,sprig(angle+.41f*side,.94f*r,tip.z-.068f),angle+.7f*side,
                          .114f*r,.73f+.28f*t);
            }
        }
        cluster({0,0,.91f},0,column?.36f:.16f,column?.36f:.16f,.1f,0,87,1.14f);
        return;
    }

    const bool umbrella=species==stonePine || species==acacia;
    const float fork=species==juniper?.09f:species==olive?.24f:species==kapok?.55f:
                     species==acacia?.38f:umbrella?.54f:thick?.52f:white?.31f:species==oak?.22f:.34f;
    const Vector3 joint{low?-.11f:.025f,0,fork},leader{-.05f,.046f,.80f};
    const auto bend=Vector3Add(Vector3Lerp(foot,joint,.52f),{.027f,-.018f,0});
    limb(foot,bend,radius,radius*(thick?1.11f:.86f),9);
    limb(bend,joint,radius*(thick?1.12f:.88f),radius*.69f,9);
    limb(joint,leader,radius*.7f,.011f,7);
    const int arms=species==juniper?8:low?10:thick?9:13;
    for(int i=0;i<arms;++i) {
        const float t=i/float(arms-1),angle=2.399963f*i+.36f*noise(i);
        const float spread=species==juniper?.72f:low?.61f:umbrella?.74f:white?.59f:.68f;
        const float r=spread*(1-.79f*t*t)*(.86f+.14f*noise(31+i));
        const float z=species==acacia?.79f+.10f*t:umbrella?.78f+.13f*t:
                      species==juniper?.32f+.48f*t:std::lerp(fork+.19f,.85f,t);
        const auto start=Vector3Lerp(joint,leader,t*.86f);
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
            const float width=(umbrella?.231f:thick?.18f:white?.259f:.30f)*(.77f+.23f*noise(3*seed+2));
            const float dz=species==acacia?.069f:umbrella?.092f:thick?.114f:low?.146f:.167f;
            cluster(twig,a,width,.86f*width,dz,white?-.057f:.019f,seed,.86f+.29f*t);
            if(white)
                spray(twig,Vector3Add(twig,sprig(a,.14f,-.236f)),a,.064f,.81f+.19f*t);
        }
    }
}
} // namespace
