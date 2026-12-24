// Vector stamps in petiole-to-tip coordinates, rasterized on the atlas
// worker. Each sheet has a single leaf, a fan of shoots and a lateral spray.
// Red: value, green: warm/cool variation, blue: shedding order, alpha: mask.
namespace leaf_art {
using namespace foliage;
constexpr int side=Atlas::side,row=side*Atlas::planes;
float outline(Species s,float t) {
    const float arc=std::sqrt(std::max(0.f,4*t*(1-t)));
    const float tooth=std::abs(std::remainder(15*t,1.f));
    switch(s) {
        case oak: return arc*(.51f+.38f*t+.16f*std::cos(10*tau*t*.5f));
        case maple: return 1; // re-entrant lobes use the polygon below
        case hawthorn: return arc*(.54f+.35f*t+.18f*std::sin(3*tau*t));
        case birch: return std::min(4.5f*t,1.22f*(1-t))*(1-.19f*tooth);
        case willow: return .24f*arc*(1.15f-.4f*t)*(1-.14f*tooth);
        case eucalyptus: return .30f*arc*(1.16f-.46f*t);
        case olive: case maquis: return .39f*arc;
        case hazel: return arc*(1.15f-.44f*t)*(1-.16f*tooth);
        case alder: return arc*(.69f+.52f*t)*(1-.13f*tooth);
        case hibiscus: return arc*(1.04f-.48f*t-.19f*tooth);
        case beech: return arc*(.61f+.17f*t-.055f*tooth);
        case banana: return .61f*std::sqrt(arc)*(tooth<.05f?.68f:1.f);
        case palm: case datePalm: return .15f*arc;
        case acacia: case thorn: case baobab: case kapok: return .46f*arc;
        case mangrove: return .65f*arc;
        case teak: return .82f*arc;
        case cypress: case juniper: return .17f*arc*(1.24f-.7f*t);
        case fir: return .112f*std::sqrt(arc);
        case dawnRedwood: return .117f*arc;
        case scotsPine: case stonePine: return .085f*arc;
        default: return .10f*arc;
    }
}

bool mapleLobes(float t,float w) {
    // Even/odd fill on one half of a five-lobed outline. Keeping the
    // inward folds matters: a single width at each t fills the notches.
    constexpr Vector2 points[]={{0,0},{.17f,.78f},{.26f,.51f},{.38f,1},{.45f,.86f},
        {.62f,.91f},{.54f,.34f},{.78f,.48f},{.74f,.25f},{1,0}};
    bool inside=false;
    for(size_t i=1;i<std::size(points);++i) {
        const auto a=points[i-1],b=points[i];
        if((a.x>t)!=(b.x>t) && w<std::lerp(a.y,b.y,(t-a.x)/(b.x-a.x))) inside=!inside;
    }
    return inside;
}

void sheet(Texel* dst,Species species,int mode) {
    // Stamp narrow blades individually on a rachis for pinnate leaves
    // and conifer sprays. Broad leaves use radial or alternate phyllotaxy.
    const bool needle=needles(species);
    const bool feather=needle || species==acacia || species==thorn ||
                       species==palm || species==datePalm;
    const bool palmate=species==kapok || species==baobab;
    const auto blade=[&](Vector2 root,Vector2 tip,float radius,int id,bool stem=false) {
        const auto axis=Vector2Subtract(tip,root);
        const float len=Vector2Length(axis);
        const float light=.76f+.22f*float(world::mixBits(id+71)&255)/255.f;
        const int seed=int(world::mixBits(997u*id+species)&255);
        const auto limit=[](float x){ return std::clamp(int(x*side),0,side-1); };
        const int left=limit(std::min(root.x,tip.x)-radius),right=limit(std::max(root.x,tip.x)+radius);
        const int top=limit(std::min(root.y,tip.y)-radius),bottom=limit(std::max(root.y,tip.y)+radius);
        for(int y=top;y<=bottom;++y) for(int x=left;x<=right;++x) {
            const float dx=(x+.5f)/side-root.x,dy=(y+.5f)/side-root.y;
            const float t=(dx*axis.x+dy*axis.y)/(len*len);
            if(t<0 || t>1) continue;
            const float bend=species==eucalyptus && !stem ? .21f*std::sin(t*tau) : 0.f;
            const float signedWidth=(dx*axis.y-dy*axis.x)/(len*radius)-bend;
            const float w=std::abs(signedWidth);
            if(stem ? w>1.f : species==maple ? !mapleLobes(t,w) : w>outline(species,t)) continue;
            const bool vein=w<.035f || (!feather && std::abs(std::remainder(t*7-1.6f*w,1.f))<.035f);
            const float v=stem ? .49f : light*(.72f+.19f*t+.075f*signedWidth+(vein?.15f:0.f));
            dst[y*row+x]={static_cast<unsigned char>(std::min(255.f,255*v)),
                static_cast<unsigned char>((seed*37)&255),static_cast<unsigned char>(seed),255};
        }
    };
    const auto shoot=[&](Vector2 root,Vector2 end,int seed) {
        const auto d=Vector2Subtract(end,root);
        const auto at=[&](float t,float x){return Vector2Add(root,{t*d.x+x*d.y,t*d.y-x*d.x});};
        const float len=Vector2Length(d);
        blade(root,end,.011f*len,seed,true);
        if(species==larch) {
            // Needles radiate in rosettes from short shoots.
            for(int j=0;j<6;++j) for(int k=-4;k<=4;++k) {
                const float f=.055f+.14f*j,a=k*.43f,r=.31f-.15f*f;
                blade(at(f,0),at(f+r*std::cos(a),r*std::sin(a)),.11f*len,seed+j*9+k);
            }
        } else if(feather) {
            const bool pine=species==scotsPine || species==stonePine;
            const int pairs=species==dawnRedwood ? 15 : species==datePalm ? 13 :
                            pine ? 8 : species==heather ? 6 : needle ? 11 : 9;
            for(int j=0;j<pairs;++j) for(int sign:{-1,1}) {
                const float f=j/float(pairs);
                const float reach=(species==cypress?.18f:species==fir?.37f:.44f)*(1-.70f*f);
                const float lean=species==dawnRedwood?.085f:species==spruce?.26f:
                                 pine?.36f:species==coastRedwood?.12f:.19f;
                blade(at(.055f+.81f*f,0),at(.055f+.81f*f+lean*(1-.57f*f),sign*reach),
                      len*(needle?.176f:species==acacia || species==thorn?.058f:.12f),seed+2*j+sign);
            }
        } else if(palmate) {
            for(int k=-3;k<=3;++k) blade(at(.16f,0),at(.96f-.059f*k*k,.155f*k),.234f*len,seed+k);
        } else blade(at(.085f,0),end,.49f*len,seed);
    };
    if(!mode) { shoot({.5f,.01f},{.5f,.99f},19); return; }
    blade({.5f,0},{.5f,.86f},.009f,0,true);
    const int pairs=feather?3:mode==1?4:6;
    for(int i=0;i<pairs;++i) for(int sign:{-1,1}) {
        const float t=(i+(sign>0?.29f:0.f))/pairs;
        const float spread=(mode==1?.36f:.43f)*(1-.42f*t);
        const float z=.05f+.64f*t;
        shoot({.5f,z},{.5f+sign*spread,z+(mode==1?.30f:.18f)},103*i+sign*29);
    }
    shoot({.5f,.63f},{.5f,.99f},97);
}
} // namespace leaf_art
