// Vector stamps in petiole-to-tip coordinates, rasterized on the atlas
// worker. Three variations per species, each with exactly one blade.
// The actual aspect ratio and orientation come from the leaf instance.
namespace leaf_art {
using namespace foliage;
constexpr int side=Atlas::leafSide,row=Atlas::side*Atlas::planes;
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
    // Normalize the silhouette to use most of the sheet, even for
    // needles. Otherwise their last few mip levels become transparent.
    float radius=0;
    for(int i=0;i<=side;++i) radius=std::max(radius,outline(species,float(i)/side));
    const bool feather=needles(species) || species==palm || species==datePalm;
    const float warmth=.27f+.22f*mode;
    for(int y=0;y<side;++y) for(int x=0;x<side;++x) {
        const float t=((y+.5f)/side-.065f)/inkLength;
        const float lateral=(2.f*(x+.5f)/side-1.f);
        const float curve=(species==eucalyptus?.17f:.048f*(mode-1))*std::sin(t*tau);
        const float signedWidth=(lateral-curve)*radius/inkWidth;
        const float w=std::abs(signedWidth);
        const bool stem=t<0;
        if(stem ? std::abs(lateral)>.055f : t>1 ||
           (species==maple ? !mapleLobes(t,w) : w>outline(species,t))) continue;
        const float transverse=w/radius;
        const bool vein=transverse<.036f ||
            (!feather && std::abs(std::remainder(t*7-1.6f*transverse,1.f))<.035f);
        const float value=stem ? .49f : .68f+.17f*t+.055f*lateral+(vein?.13f:0.f);
        dst[y*row+x]={static_cast<unsigned char>(255*std::min(value,1.f)),
                      static_cast<unsigned char>(255*warmth),0,255};
    }
}
} // namespace leaf_art
