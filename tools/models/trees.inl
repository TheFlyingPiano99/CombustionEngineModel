namespace {
// Wood is expressed in crown radii (XY) and tree heights (Z).
// The scenery material stores unwrapped U (turns), V (axial distance
// in bark tiles) and relief strength. Flat ends have no directional grain.
constexpr float woodTag=-4.125f;
constexpr Vector4 endWood{0,0,0,woodTag};
float barkLength(Vector3 d,float aspect) {
    return Vector3Length({d.x*aspect,d.y*aspect,d.z});
}
Vector3 sprig(float angle,float radius,float height) {
    return {std::cos(angle)*radius,std::sin(angle)*radius,height};
}

// Horizontal sections reuse the exact same rim on both sides of every
// trunk joint, even where the centreline bends or the taper changes.
struct TrunkRing { Vector3 centre; float radius; };
void trunk(Mesh& mesh,float aspect,float pitch,float phase,std::initializer_list<TrunkRing> sections) {
    constexpr int sides=10;
    std::array<EngineSceneVertex,sides+1> previous;
    float v=phase;
    for(auto it=sections.begin();it!=sections.end();++it) {
        const auto& a=it==sections.begin()?*it:it[-1];
        const auto& b=it+1==sections.end()?*it:it[1];
        const auto axis=Vector3Subtract(b.centre,a.centre);
        v+=barkLength(Vector3Subtract(it->centre,a.centre),aspect)/pitch;
        std::array<EngineSceneVertex,sides+1> rim;
        for(int j=0;j<sides;++j) {
            const auto spoke=sprig(tau*j/sides,1,0);
            auto normal=spoke;
            normal.z=(a.radius-b.radius-Vector3DotProduct(axis,spoke))/axis.z;
            rim[j]={Vector3Add(it->centre,Vector3Scale(spoke,it->radius)),Vector3Normalize(normal),
                    {phase+float(j)/sides,v,1,woodTag}};
        }
        // Split only the UV at the seam. Both positions and normals must
        // match exactly, including after wind deformation.
        rim[sides]=rim[0];
        rim[sides].material.x+=1;
        for(int j=0;j<sides;++j) {
            const int k=j+1;
            if(it==sections.begin()) tri(mesh,it->centre,rim[k].position,rim[j].position,endWood);
            else smoothQuad(mesh,previous[j],previous[k],rim[k],rim[j]);
            if(it+1==sections.end()) tri(mesh,it->centre,rim[j].position,rim[k].position,endWood);
        }
        previous=rim;
    }
}

struct TreeAsset {
    Mesh mesh;
    std::vector<EngineScene::Leaf> leaves;
};
void growTree(TreeAsset& tree,int asset) {
    auto& mesh=tree.mesh;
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
    // Continue the angular seam and longitudinal phase through an elbow.
    // A branch fork starts a new chart; a change in direction alone does not.
    struct Frame {
        Vector3 axis{},seam{};
        float u=0,v=0;
    };
    unsigned branch=0;
    const auto limb=[&](Vector3 a,Vector3 b,float base,float tip,int sides=5,Frame frame={}) {
        const auto delta=Vector3Subtract(b,a);
        const float length=Vector3Length(delta);
        if(length<1.e-7f) return frame;
        const auto d=Vector3Scale(delta,1/length);
        const float bend=1+Vector3DotProduct(frame.axis,d);
        if(Vector3LengthSqr(frame.seam)==0 || bend<.0001f) {
            frame.seam=Vector3Normalize(Vector3Perpendicular(d));
            frame.u=noise(4217+2*branch);
            frame.v=noise(4218+2*branch++);
        } else {
            // Shortest rotation between the two axes (parallel transport).
            const auto bisector=Vector3Add(frame.axis,d);
            const auto rotated=Vector3Subtract(frame.seam,Vector3Scale(bisector,Vector3DotProduct(frame.seam,d)/bend));
            frame.seam=Vector3Normalize(Vector3Subtract(rotated,Vector3Scale(d,Vector3DotProduct(rotated,d))));
        }
        frame.axis=d;
        const auto tangent=Vector3CrossProduct(d,frame.seam);
        // Keep the original overlap at the socket but don't count the
        // buried part twice when continuing the grain along the next limb.
        const float inset=.52f*base;
        const auto start=Vector3Subtract(a,Vector3Scale(d,inset));
        const float pitch=std::clamp(tau*base*std::sqrt(aspect),.045f,.24f);
        const float rate=barkLength(d,aspect)/pitch;
        const float v0=frame.v-inset*rate;
        frame.v+=length*rate;
        const auto edge=[&](int i) {
            const float angle=tau*i/sides;
            const auto spoke=i==0 || i==sides ? frame.seam :
                Vector3Add(Vector3Scale(frame.seam,std::cos(angle)),Vector3Scale(tangent,std::sin(angle)));
            const auto n=Vector3Normalize(Vector3Add(Vector3Scale(spoke,length+inset),Vector3Scale(d,base-tip)));
            const float u=frame.u+float(i)/sides;
            return std::array<EngineSceneVertex,2>{{
                {Vector3Add(start,Vector3Scale(spoke,base)),n,{u,v0,std::min(1.f,base*70),woodTag}},
                {Vector3Add(b,Vector3Scale(spoke,tip)),n,{u,frame.v,std::min(1.f,tip*70),woodTag}}}};
        };
        auto prev=edge(0);
        for(int i=1;i<=sides;++i) {
            const auto next=edge(i);
            if(tip>0) {
                smoothQuad(mesh,prev[0],next[0],next[1],prev[1]);
                tri(mesh,start,next[0].position,prev[0].position,endWood);
                tri(mesh,b,prev[1].position,next[1].position,endWood);
            } else {
                prev[1].material.x+=.5f/sides;
                mesh.insert(mesh.end(),{prev[0],next[0],prev[1]});
            }
            prev=next;
        }
        return frame;
    };
    // Each shoot carries separate blades, not an alpha card of a whole
    // branch. Keep the transforms immutable and in physical aspect ratio.
    unsigned sequence=0;
    const auto blade=[&](Vector3 stem,Vector3 heading,Vector3 across,float tint,unsigned key) {
        const auto size=leafRanges[species].metres(noise(key+5),noise(key+7));
        const auto axis=Vector3Scale(Vector3Normalize(heading),size.x/inkLength);
        const auto wide=Vector3Scale(Vector3Normalize(Vector3CrossProduct(axis,Vector3CrossProduct(across,axis))),
                                     .5f*size.y/inkWidth);
        EngineScene::Leaf leaf{stem,axis,{wide.x,wide.y,wide.z,tint*(.85f+.30f*noise(key+6))}};
        const auto fits=[&] {
            for(float x:{-1.f,1.f}) for(float y:{0.f,1.f}) {
                const auto p=leaf.corner(x,y,captureHeight_m(species));
                if(p.z<-.25f || p.z>1.05f || std::hypot(p.x,p.y)>1.1f*aspect) return false;
            }
            return true;
        };
        // At the outermost twig, turn an overhanging blade back into
        // the crown instead of shrinking or clipping its physical size.
        if(!fits()) {
            leaf.axis=Vector3Negate(axis);
            if(!fits()) return;
        }
        tree.leaves.push_back(leaf);
    };
    const auto shoot=[&](Vector3 start,Vector3 end,float width,float twist,float tint,int row,bool hasStem=false) {
        const float clampRadius=1.04f/std::max(1.04f,std::hypot(end.x,end.y));
        end={end.x*clampRadius,end.y*clampRadius,std::clamp(end.z,.02f,1.02f)};
        const auto metric=[&](Vector3 p){return Vector3{aspect*p.x,aspect*p.y,p.z};};
        const auto root=metric(start),axis=Vector3Subtract(metric(end),root);
        const float length=Vector3Length(axis);
        if(length<.0001f) return;
        const auto forward=Vector3Scale(axis,1/length);
        const auto across=Vector3Normalize(Vector3CrossProduct(forward,std::abs(forward.z)>.999f ? Vector3{1,0,0} : Vector3{0,0,1}));
        const auto up=Vector3CrossProduct(across,forward);
        const bool fine=needles(species),slim=species==willow || species==olive || species==eucalyptus || species==maquis;
        const int blades=palmTree || fine ? 26 : slim ? 22 : row==1 ? 16 : 18;
        // An actual woody midrib supports the individual attachment sites.
        if(!hasStem) limb(start,end,.0029f,0,3);
        const float reach=aspect*width;
        for(int j=0;j<blades;++j) {
            const unsigned key=10000+(sequence++)*7;
            const float t=(j+.2f+.58f*noise(key))/blades;
            const auto stem=Vector3Add(root,Vector3Scale(axis,t));
            const float spin=twist+(j%2 ? .5f*tau:0.f)+
                (fine && species!=dawnRedwood ? 2.4f*j : (noise(key+1)-.5f)*1.76f);
            const auto radial=Vector3Add(Vector3Scale(across,std::cos(spin)),Vector3Scale(up,std::sin(spin)));
            const float lateral=reach*(.78f+.52f*noise(key+2))*(1-.46f*t);
            const float ahead=std::min(length*(1.12f-t),(.19f+.23f*noise(key+3))*length+.23f*reach);
            auto along=Vector3Add(Vector3Scale(radial,lateral),Vector3Scale(forward,ahead));
            if(species==willow) along.z-=.026f;
            // Tilt about each blade independently. A stem stays attached
            // when the fan twists or the shader flutters the tip.
            const auto direction=Vector3Normalize(along);
            const auto binormal=Vector3Normalize(Vector3CrossProduct(forward,radial));
            const auto side=Vector3CrossProduct(binormal,direction);
            const float roll=1.96f*(noise(key+4)-.5f);
            const auto acrossBlade=Vector3Add(Vector3Scale(side,std::cos(roll)),Vector3Scale(binormal,std::sin(roll)));
            blade(stem,direction,acrossBlade,tint,key);
        }
    };
    const float radius=thick?.215f:bush?.048f:redwood?.102f:white?.049f:palmTree?.062f:.074f;
    const Vector3 foot{0,0,.052f};
    const TrunkRing toe{{0,0,-.24f},.80f*radius},flare{{0,0,.002f},1.64f*radius},collar{foot,radius};
    const auto rootedTrunk=[&](std::initializer_list<TrunkRing> rings) {
        // Thin birches need a longer repeat so the large lenticels
        // don't recur in rows on the exposed stem below the crown.
        const float pitch=white ? .33f : std::clamp(tau*radius*aspect,redwood ? .17f:.12f,.28f);
        trunk(mesh,aspect,pitch,noise(4081),rings);
        // Start on the actual trunk centreline, even on bent stems and
        // high prop roots. Each buttress runs outwards and then dives.
        const bool prop=species==mangrove;
        const float h=prop?.32f:species==kapok?.29f:thick?.14f:.068f;
        auto upper=rings.begin()+1;
        while(upper+1!=rings.end() && upper->centre.z<h) ++upper;
        const auto lo=upper[-1].centre,hi=upper->centre;
        const auto start=Vector3Lerp(lo,hi,std::clamp((h-lo.z)/(hi.z-lo.z),0.f,1.f));
        for(int i=0;i<8;++i) {
            const float a=i*2.399963f,r=std::min(.41f,radius*(1.9f+noise(i)));
            const auto knee=sprig(a,r,.013f);
            const auto heel=sprig(a+.16f,prop?.55f:r+.13f+.09f*noise(i+17),-.038f);
            const auto end=sprig(a+.21f,prop?.66f:r+.31f,-.175f-.06f*noise(i+43));
            auto root=limb(start,knee,.61f*radius,.29f*radius);
            root=limb(knee,heel,.32f*radius,.21f*radius,5,root);
            limb(heel,end,.23f*radius,0,4,root);
        }
    };

    if(palmTree) {
        const bool broad=species==banana;
        const Vector3 bend{alternate?.14f:-.098f,0,.32f},top{.03f,0,broad?.48f:.72f};
        rootedTrunk({toe,flare,collar,{bend,.052f},{top,.037f}});
        const int leaves=alternate?18:15;
        for(int i=0;i<leaves;++i) {
            const float angle=i*2.399963f+.25f*noise(i);
            if(broad) {
                // A banana has a single continuous blade, not hundreds of
                // palm-sized pinnae attached to the two sides of a frond.
                const float pitch=-.24f+.98f*i/leaves;
                blade({top.x*aspect,0,top.z},sprig(angle,std::cos(pitch),std::sin(pitch)),
                      sprig(angle+.25f*tau,1,0),.82f+.016f*i,20000+i*8);
                continue;
            }
            const float r=.83f-.40f*i/leaves;
            const auto path=[&](float t) {
                return Vector3Add(top,sprig(angle,r*t,(.34f+.41f*i/leaves)*t-.47f*t*t));
            };
            Frame frond;
            for(int j=0;j<7;++j) {
                const float t=j/7.f;
                const auto a=path(t),b=path(t+1/7.f);
                frond=limb(a,b,.013f-.01f*t,.012f-.01f*t,3,frond);
                shoot(a,b,.19f,0,.74f+.017f*i,1,true);
            }
        }
        return;
    }
    if(needles(species) && !bush && species!=stonePine) {
        const bool column=species==cypress,flat=species==cedar || species==scotsPine;
        const int tiers=(flat?6:8)+int(alternate);
        rootedTrunk({toe,flare,collar,{{0,0,.986f},.007f}});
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
                const auto arm=limb({0,0,z},joint,.021f,.012f,4);
                limb(joint,tip,.013f,.003f,3,arm);
                for(int h=0;h<4;++h) {
                    const float side=h%2 ? 1.f:-1.f;
                    const auto a=Vector3Lerp({0,0,z},joint,h<2?.37f:1.f);
                    const float heading=angle+side*(h<2?.95f:.59f);
                    const auto twig=Vector3Add(a,sprig(heading,r*.45f,slope-.026f*(1-t)));
                    limb(a,twig,.009f,0,3);
                    shoot(a,twig,.30f*r+.06f,side*.5f,.78f+.36f*t,1,true);
                    shoot(twig,Vector3Add(twig,sprig(heading,.19f*r,(column?.116f:.066f)*(1-.62f*t))),
                        .22f*r+.05f,side*.91f,.86f+.30f*t,2);
                }
                shoot(joint,tip,.21f*r+.048f,.31f,1.f,1,true);
                shoot(joint,Vector3Add(tip,{0,0,-.066f}),.24f*r+.04f,1.13f,.87f,2);
            }
        }
        for(int i=0;i<5;++i) shoot({0,0,.89f},sprig(i*2.4f,.12f,1.01f),.14f,0,1.12f,1);
        return;
    }

    const bool umbrella=species==stonePine || species==acacia;
    const bool weeping=species==willow;
    const float fork=bush?.073f:species==olive?.24f:species==kapok?.55f:
                     species==acacia?.38f:umbrella?.54f:thick?.52f:white?.31f:.23f;
    const Vector3 joint{alternate?-.074f:.025f,0,fork},leader{alternate?.11f:-.05f,.046f,.80f};
    const auto bend=Vector3Add(Vector3Lerp(foot,joint,.52f),{.027f,-.018f,0});
    rootedTrunk({toe,flare,collar,{bend,radius*(thick?1.11f:.86f)},{joint,.69f*radius},{leader,.011f}});
    const int arms=(bush?9:thick?10:13)+int(alternate);
    for(int i=0;i<arms;++i) {
        const float t=i/float(arms-1),angle=2.399963f*i+.47f*noise(i);
        const float spread=bush?.76f:umbrella?.74f:white?.59f:.68f;
        const float r=spread*(1-.79f*t*t)*(.86f+.14f*noise(31+i));
        const float z=species==acacia?.77f+.10f*t:umbrella?.78f+.13f*t:weeping?.65f+.19f*t:
                      bush?.29f+.51f*t:std::lerp(fork+.19f,.85f,t);
        const auto start=bush ? foot : Vector3Lerp(joint,leader,t*.86f);
        const auto elbow=sprig(angle-.18f,r*(thick?.74f:.52f),std::lerp(start.z,z,.51f));
        const auto arm=limb(start,elbow,(thick?.066f:.036f)*(1-.5f*t),.017f);
        for(int k=-1;k<=1;++k) {
            const int seed=3*i+k+1;
            const float a=angle+k*.46f;
            const float reach=r*(1-.13f*noise(3*seed));
            const auto twig=sprig(a,reach,z-.072f*noise(3*seed+1)*std::abs(k));
            const auto crook=Vector3Add(Vector3Lerp(elbow,twig,.59f),{0,.023f,white?.078f:.017f});
            const auto forkFrame=limb(elbow,crook,.018f,.011f,4,k==0 ? arm : Frame{});
            limb(crook,twig,.012f,.004f,3,forkFrame);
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
                    shoot(spur,end,weeping?.108f:.165f,(m-1)*.92f,light,1+(id+m)%2);
                }
            }
        }
    }
}
const TreeAsset& treeAsset(int id) {
    static const auto assets=[] {
        std::array<TreeAsset,foliage::assets> result;
        for(int i=0;i<foliage::assets;++i) {
            auto& tree=result[i];
            growTree(tree,i);
            // Stable random order lets a season retain a prefix of whole
            // blades rather than stripping branches in construction order.
            for(size_t n=tree.leaves.size();n>1;--n)
                std::swap(tree.leaves[n-1],tree.leaves[world::mixBits(unsigned(n)+271u*i)%n]);
            // Trim only after shuffling so every branch has the same
            // chance of keeping its leaves. Seasonal thinning follows.
            if(foliage::speciesOf(i)!=foliage::banana) tree.leaves.resize(tree.leaves.size()*3/4);
            tree.leaves.shrink_to_fit();
        }
        return result;
    }();
    return assets[id];
}
} // namespace

Parts speciesPalette() {
    constexpr std::array<Vector3,foliage::count> summer{{
        {.16f,.39f,.075f},{.31f,.52f,.12f},{.20f,.44f,.083f},{.062f,.233f,.132f},
        {.08f,.28f,.153f},{.25f,.46f,.11f},{.105f,.30f,.19f},{.17f,.31f,.21f},
        {.093f,.236f,.11f},{.16f,.34f,.13f},{.32f,.423f,.236f},{.112f,.384f,.136f},
        {.21f,.54f,.112f},{.32f,.425f,.105f},{.25f,.385f,.097f},{.075f,.328f,.142f},
        {.145f,.352f,.06f},{.281f,.47f,.17f},{.11f,.30f,.172f},{.185f,.41f,.112f},
        {.05f,.249f,.135f},{.18f,.36f,.25f},{.088f,.342f,.097f},{.24f,.47f,.088f},
        {.21f,.405f,.18f},{.14f,.39f,.104f},{.21f,.43f,.079f},{.18f,.38f,.06f},
        {.27f,.34f,.14f},{.215f,.32f,.108f},{.31f,.39f,.127f},{.13f,.425f,.123f}
    }};
    constexpr std::array<Vector3,foliage::count> bark{{
        {.217f, .128f, .077f},
        {.69f, .64f, .53f},
        {.235f, .161f, .112f},
        {.17f, .098f, .064f},
        {.218f, .168f, .132f},
        {.227f, .112f, .063f},
        {.27f, .118f, .059f},
        {.29f, .145f, .087f},
        {.167f, .112f, .08f},
        {.289f, .137f, .076f},
        {.252f, .205f, .135f},
        {.37f, .242f, .127f},
        {.329f, .355f, .125f},
        {.174f, .092f, .047f},
        {.295f, .223f, .171f},
        {.25f, .234f, .148f},
        {.304f, .268f, .227f},
        {.194f, .135f, .087f},
        {.365f, .175f, .087f},
        {.338f, .14f, .08f},
        {.308f, .096f, .047f},
        {.524f, .427f, .309f},
        {.173f, .109f, .081f},
        {.281f, .178f, .1f},
        {.31f, .18f, .079f},
        {.185f, .126f, .093f},
        {.284f, .184f, .117f},
        {.211f, .125f, .082f},
        {.183f, .082f, .043f},
        {.308f, .154f, .082f},
        {.214f, .112f, .066f},
        {.269f, .192f, .11f}
    }};
    Parts parts;
    for(int i=0;i<foliage::count;++i) {
        const auto swatch=[&](const char* tag,int row,Vector3 c) {
            const float x=float(i),y=float(row);
            tri(parts[tag],{x,y,0},{x+.9f,y,0},{x,y+.9f,0},paint(c));
        };
        swatch("Summer",0,summer[i]);
        swatch("Autumn",1,i==foliage::maple ? Vector3{.77f,.106f,.038f} :
                          i==foliage::oak ? Vector3{.61f,.225f,.042f} : Vector3{.87f,.53f,.075f});
        swatch("Bark",2,bark[i]);
    }
    return parts;
}
