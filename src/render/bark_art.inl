// Tileable bark in cylindrical coordinates. U travels around the stem,
// V along its growth. Store tone and both relief slopes in the unused
// blue channels of the three leaf stamps; leaf ink uses only R, G and A.
namespace bark_art {
using namespace foliage;
constexpr int border=8, period=Atlas::side-2*border;
struct Pixel { unsigned char tone,du,dv,filtered; };
using Tile=std::array<Pixel,period*period>;

enum class Grain { fissures, plates, fibres, paper, smooth, peel, rings, diamonds };
struct Profile { Grain grain; int across,along; float relief; };
constexpr Profile profile(Species s) {
    using enum Grain;
    switch(s) {
        case oak:          return {fissures,13,4,1.f};
        case birch:        return {paper,6,47,.42f};
        case maple:        return {plates,12,5,.65f};
        case spruce:       return {plates,13,10,.78f};
        case fir:          return {plates,10,6,.60f};
        case larch:        return {fissures,10,4,.93f};
        case cedar:        return {fibres,12,4,.88f};
        case juniper:      return {fibres,8,2,.75f};
        case cypress:      return {fibres,15,3,.80f};
        case stonePine:    return {plates,9,4,1.f};
        case olive:        return {fissures,9,3,1.f};
        case palm:         return {rings,10,8,.6f};
        case banana:       return {peel,5,2,.28f};
        case acacia:       return {fissures,12,6,.85f};
        case baobab:       return {smooth,10,6,.3f};
        case kapok:        return {smooth,14,9,.35f};
        case beech:        return {smooth,8,4,.23f};
        case willow:       return {fissures,14,3,1.f};
        case scotsPine:    return {plates,12,6,.95f};
        case dawnRedwood:  return {fibres,9,3,.9f};
        case coastRedwood: return {fibres,11,2,1.f};
        case eucalyptus:   return {peel,6,3,.42f};
        case mangrove:     return {fissures,9,5,.65f};
        case teak:         return {fissures,11,3,.7f};
        case datePalm:     return {diamonds,7,5,.98f};
        case alder:        return {plates,12,9,.7f};
        case hazel:        return {paper,9,24,.26f};
        case hawthorn:     return {plates,11,5,.72f};
        case heather:      return {fibres,7,2,.6f};
        case maquis:       return {peel,8,4,.54f};
        case thorn:        return {fissures,9,4,.74f};
        case hibiscus:     return {smooth,8,7,.32f};
        default:           return {smooth,8,6,.3f};
    }
}

// Wrap lattice indices, not interpolated values, for matching derivatives
// at the angular seam and the ends of each longitudinal repeat.
float randomCell(int x,int y,int nx,int ny,unsigned seed) {
    const int key=(x%nx+nx)%nx+256*((y%ny+ny)%ny);
    return float(world::mixBits(seed+key)>>8)/16777216.f;
}
float noise(float u,float v,int nx,int ny,unsigned seed) {
    u*=nx; v*=ny;
    const int x=int(std::floor(u)),y=int(std::floor(v));
    const auto row=[&](int j) {
        return std::lerp(randomCell(x,j,nx,ny,seed),randomCell(x+1,j,nx,ny,seed),ramp(0,1,u-x));
    };
    return std::lerp(row(y),row(y+1),ramp(0,1,v-y))-.5f;
}

struct Relief { float light,height; };
Relief relief(Species species,float u,float v) {
    using enum Grain;
    const auto [kind,nx,ny,depth]=profile(species);
    const unsigned seed=world::mixBits(751+species);
    const float wash=noise(u,v,5,4,seed);
    const float grain=noise(u,v,47,19,seed+101);
    const float fibre=noise(u,v,37,5,seed+303);
    const float warp=noise(u,v,13,11,seed+811);
    const float curl=species==olive ? .17f : kind==fibres ? .046f : .082f;
    const float x=u+curl*wash+.023f*warp+.012f*grain;
    const float y=v+.043f*noise(u,v,7,5,seed+990)+.012f*warp+.005f*grain;
    float light=.25f*wash+.14f*grain+.12f*fibre;
    float h=0;
    if(kind==paper || kind==smooth) {
        // Horizontal lenticels break up the silver paper of birches.
        const float slit=noise(u,y,nx,ny,seed+11)+.13f*grain;
        const float spot=noise(x,y,9,species==birch ? 24:10,seed+21)+.2f*warp;
        const float mark=ramp(.23f,.36f,slit)+.59f*ramp(.28f,.42f,noise(u,y,11,45,seed+587));
        if(kind==paper) {
            h=-mark-.28f*ramp(.36f,.51f,spot);
            light+=(species==birch ? .93f:.42f)*h+.10f*slit;
        } else {
            h=.42f*spot-.23f*mark;
            light+=.24f*spot-.11f*mark;
        }
    } else if(kind==rings || kind==diamonds) {
        // Old frond attachment scars encircle a palm at right angles to V.
        const float band=(v+.039f*wash+.012f*warp+.005f*grain)*ny;
        const float dist=kind==rings ? std::abs(std::remainder(band,1.f)) :
            std::min(std::abs(std::remainder(band+x*nx,1.f)),std::abs(std::remainder(band-x*nx,1.f)));
        h=ramp(.015f,.16f,dist)-.74f;
        light+=.57f*h+.23f*fibre+.17f*std::sin(tau*band);
    } else if(kind==fibres) {
        // Long, stringy strips rather than closed polygonal cracks.
        const float flute=nx*(u+.045f*wash+.012f*warp)+.52f*noise(u,v,nx,ny,seed+21);
        const float groove=1-ramp(0,.27f,std::abs(std::remainder(flute,1.f)));
        const float strand=noise(x,v,2*nx,ny,seed+49);
        h=.64f*strand+.36f*fibre-.77f*groove+.2f;
        light+=.82f*h+.11f*grain;
    } else {
        // Uneven plate boundaries. Elongated cells make deep splitting
        // ridges, short cells form flaking scales on the pines.
        const float chip=kind==plates ? noise(u,v,26,22,seed+151) : 0;
        const float a=nx*x+.38f*chip,b=ny*y+.66f*chip;
        const int col=int(std::floor(a)),row=int(std::floor(b));
        float first=10,second=10,patch=0,firstX=0,secondX=0;
        for(int j=row-1;j<=row+1;++j) for(int i=col-1;i<=col+1;++i) {
            const float dx=a-i-.14f-.72f*randomCell(i,j,nx,ny,seed+49);
            const float dy=b-j-.14f-.72f*randomCell(i,j,nx,ny,seed+79);
            const float d=dx*dx+dy*dy;
            if(d<first) {
                second=first; secondX=firstX;
                first=d; firstX=dx;
                patch=randomCell(i,j,nx,ny,seed+201)-.5f;
            } else if(d<second) {
                second=d; secondX=dx;
            }
        }
        const float edge=std::sqrt(second)-std::sqrt(first);
        // A lengthwise split is much stronger than a cross fracture.
        // Break up plate edges to avoid a regular stone mosaic.
        const float longitudinal=ramp(.12f,.83f,std::abs(firstX-secondX));
        const float splitWeight=kind==fissures ? .19f+.81f*longitudinal : .4f+.6f*longitudinal;
        const float cleft=splitWeight*(1-ramp(.01f,.17f,edge+.065f*grain))*(.91f+.56f*warp);
        const float ridge=ramp(.05f,.26f,edge)-ramp(.26f,.52f,edge);
        const float split=noise(x,y,2*nx,ny,seed+409);
        if(kind==peel) {
            h=.5f*patch-.34f*cleft+.14f*ridge;
            light+=.7f*patch-.16f*cleft+.09f*ridge;
        } else {
            h=.24f*patch-.88f*cleft+.16f*ridge*splitWeight+.27f*split;
            if(kind==fissures) h+=.44f*fibre-.37f*ramp(.22f,.46f,split);
            else h+=.24f*chip+.29f*fibre;
            light+=.73f*h+.15f*patch;
        }
    }
    return {light,depth*(h+.13f*grain+.12f*fibre)};
}

Tile makeTile(Species species) {
    std::array<Relief,period*period> field;
    float mean=0;
    for(int y=0;y<period;++y) for(int x=0;x<period;++x) {
        auto& p=field[y*period+x];
        p=relief(species,(x+.5f)/period,(y+.5f)/period);
        mean+=p.light;
    }
    // Unit reflectance is byte 170. Center the pattern so the averaged
    // bark at a distance agrees with the species' base colour.
    mean/=field.size();
    Tile tile;
    const auto index=[](int x,int y){return (y+period)%period*period+(x+period)%period;};
    const auto byte=[](float f){return static_cast<unsigned char>(std::clamp(f+.5f,0.f,255.f));};
    for(int y=0;y<period;++y) for(int x=0;x<period;++x) {
        const float du=field[index(x-1,y)].height-field[index(x+1,y)].height;
        const float dv=field[index(x,y-1)].height-field[index(x,y+1)].height;
        auto& p=tile[index(x,y)];
        p.tone=byte(170*(1+field[index(x,y)].light-mean));
        p.du=byte(128+104*du);
        p.dv=byte(128+104*dv);
    }
    // Low-pass the marks before sampling them into the 64px tree views.
    for(int y=0;y<period;++y) for(int x=0;x<period;++x) {
        int sum=0;
        for(int j=-2;j<=2;++j) for(int i=-2;i<=2;++i) sum+=tile[index(x+i,y+j)].tone;
        tile[index(x,y)].filtered=static_cast<unsigned char>((sum+12)/25);
    }
    return tile;
}

const Tile& tile(Species species) {
    static const auto tiles=[] {
        std::vector<Tile> result(count);
        for(int i=0;i<count;++i) result[i]=makeTile(Species(i));
        return result;
    }();
    return tiles[species];
}
void write(Texel* dst,Species species) {
    const auto& src=tile(species);
    for(int y=0;y<Atlas::side;++y) for(int x=0;x<Atlas::side;++x) {
        const auto& p=src[((y+period-border)%period)*period+(x+period-border)%period];
        auto* out=dst+y*Atlas::side*Atlas::planes+x;
        out[0].b=p.tone;
        out[Atlas::side].b=p.du;
        out[2*Atlas::side].b=p.dv;
    }
}
} // namespace bark_art
