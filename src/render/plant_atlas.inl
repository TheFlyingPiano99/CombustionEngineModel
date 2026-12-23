// CPU orthographic G-buffer baker. Camera and light bearings start at -Y.
// The two rings look down by 0 and 45 degrees; the pole looks straight
// down with model +Y up, independent of the camera's compass bearing.
namespace {
using Atlas=EngineScene::PlantAtlas;
using Texel=EngineScene::CardPixel;
static_assert(sizeof(Texel)==4 && (1<<(Atlas::levels-1))==Atlas::side);

struct PlantVertex {
    Vector3 position,normal;
    float pigment,woodOrSeed,tint,blue=0;
};

std::vector<PlantVertex> plantGeometry(const Mesh& mesh,int asset,float span) {
    std::vector<PlantVertex> out;
    out.reserve(mesh.size());
    if(asset<foliage::count) {
        const float radius=foliage::forms[asset].width;
        for(const auto& v:mesh) {
            const bool leaf=v.material.w==leafTag;
            const auto p=v.position,n=v.normal;
            out.push_back({{p.x*radius,p.y*radius,p.z-.5f},Vector3Normalize({n.x,n.y,n.z*radius}),
                           leaf ? v.material.x/1.5f : 0.f,leaf ? 0.f : 1.f,1.f});
        }
    } else {
        // Cover the actual footprint of each LOD at the original root
        // density. The widest card spans four 5 m ribbon meshes.
        const int patches=span>5 ? 2 : 1;
        out.reserve(mesh.size()*patches*patches);
        for(int j=0;j<patches;++j) for(int i=0;i<patches;++i) for(const auto& v:mesh) {
            const float x=5*(i+v.position.x),y=5*(j+v.position.y);
            if(x>=span || y>=span) continue;
            const float t=v.position.z,seed=std::fmod(v.normal.z+.31f*i+.57f*j,1.f);
            const float h=.19f+.26f*seed,yaw=tau*13.71f*seed;
            const float lean=.28f*h*t*t;
            const float edge=.5f*v.normal.y*(.72f+.56f*std::fmod(17*seed,1.f))*v.normal.x;
            const float c=std::cos(yaw),s=std::sin(yaw);
            out.push_back({{x-.5f*span+lean*c-edge*s,y-.5f*span+lean*s+edge*c,h*t*(1-.04f*t)-.25f},
                           Vector3Normalize({.088f*c,.088f*s,1}),t,seed,(.77f+.38f*std::fmod(7*seed,1.f))/1.2f});
        }
    }
    return out;
}

// Bake the shared roof and tower meshes in a unit box. Store a roof
// mask rather than paint so the per-instance palette and lamps stay live.
std::vector<PlantVertex> skylineGeometry(const Mesh& mesh,int form) {
    std::vector<PlantVertex> out;
    out.reserve(mesh.size());
    const bool tower=form==architecture::roofCount;
    const float skirt=tower?.04f:.2f;
    const float rise=form==architecture::terrace?.06f:.26f;
    for(const auto& v:mesh) {
        auto p=v.position;
        if(!tower) p.z=p.z<=1 ? p.z*(1-rise) : 1+(p.z-2)*rise;
        p.z=2*(p.z+skirt)/(1+skirt)-1;
        const bool roof=tower ? v.material.w==-11 : v.material.w==-5 && v.material.y!=1;
        out.push_back({p,{},float(roof),0,1});
        if(out.size()%3==0) {
            auto* t=out.data()+out.size()-3;
            const auto ab=Vector3Subtract(t[1].position,t[0].position);
            const auto ac=Vector3Subtract(t[2].position,t[0].position);
            t[0].normal=t[1].normal=t[2].normal=Vector3Normalize(Vector3CrossProduct(ab,ac));
        }
    }
    return out;
}

void rasterPlant(std::span<const PlantVertex> mesh,Texel* dst,float angle,float radius,float halfHeight,
                 bool grass,bool shadow,float pitch,int n,bool colour=false) {
    const float s=std::sin(angle),c=std::cos(angle);
    const float horizontal=std::sqrt(std::max(0.f,1-pitch*pitch));
    const auto project=[&](Vector3 p) {
        const float toward=s*p.x-c*p.y;
        const float v=(horizontal*p.z-pitch*toward)/(halfHeight*horizontal+radius*pitch);
        const float depth=(horizontal*toward+pitch*p.z)/(radius*horizontal+halfHeight*pitch);
        return Vector3{.5f*n*(1+(c*p.x+s*p.y)/radius),.5f*n*(1-v),.5f+.5f*depth};
    };
    const auto byte=[](float x){return static_cast<unsigned char>(255*std::clamp(x,0.f,1.f)+.5f);};
    std::array<float,Atlas::side*Atlas::side> zBuffer{};
    for(size_t i=0;i+2<mesh.size();i+=3) {
        const auto& v=mesh[i];
        const auto& w=mesh[i+1];
        const auto& q=mesh[i+2];
        const auto a=project(v.position),b=project(w.position),d=project(q.position);
        const auto ab=Vector3Subtract(b,a),ad=Vector3Subtract(d,a);
        const float det=ab.x*ad.y-ab.y*ad.x;
        if(std::abs(det)<1.e-6f || (!shadow && !grass && det>0)) continue;
        const int right=std::min(n-1,int(std::max({a.x,b.x,d.x})));
        const int bottom=std::min(n-1,int(std::max({a.y,b.y,d.y})));
        for(int y=std::max(0,int(std::min({a.y,b.y,d.y})));y<=bottom;++y)
            for(int x=std::max(0,int(std::min({a.x,b.x,d.x})));x<=right;++x) {
                const float dx=x+.5f-a.x,dy=y+.5f-a.y;
                const float u=(dx*ad.y-dy*ad.x)/det,t=(dy*ab.x-dx*ab.y)/det;
                if(u<0 || t<0 || u+t>1) continue;
                const float depth=a.z+u*ab.z+t*ad.z;
                auto& z=zBuffer[y*n+x];
                if(depth<=z) continue;
                z=depth;
                auto* p=dst+y*Atlas::side*Atlas::planes+x;
                if(shadow) {
                    p[2*Atlas::side]={byte(depth),0,0,255};
                    continue;
                }
                const float pigment=(1-u-t)*v.pigment+u*w.pigment+t*q.pigment;
                const auto normal=Vector3Normalize(Vector3Add(Vector3Scale(v.normal,1-u-t),
                    Vector3Add(Vector3Scale(w.normal,u),Vector3Scale(q.normal,t))));
                p[0]={byte(pigment),byte(v.woodOrSeed),byte(colour ? v.blue : depth),255};
                p[Atlas::side]={byte(.5f+.5f*normal.x),byte(.5f+.5f*normal.y),byte(.5f+.5f*normal.z),byte(v.tint)};
            }
    }
}

// Coverage-premultiplied attributes, downsampled independently for each
// view and each plane. Even the final 1x1 mip cannot leak another species.
void plantMips(Texel* src,bool packed) {
    // The packed layers end at 2x2 (one texel per capture).
    for(int n=Atlas::side;n>(packed ? 2 : 1);n/=2) {
        constexpr int planes=Atlas::planes;
        auto* dst=src+n*n*planes;
        for(int y=0;y<n/2;++y) for(int x=0;x<n/2*planes;++x) {
            const auto* p=src+2*(y*n*planes+x);
            const auto avg=[&](unsigned char Texel::*channel) {
                return static_cast<unsigned char>((p[0].*channel+p[1].*channel+
                    p[n*planes].*channel+p[n*planes+1].*channel+2)/4);
            };
            dst[y*n/2*planes+x]={avg(&Texel::r),avg(&Texel::g),avg(&Texel::b),avg(&Texel::a)};
        }
        src=dst;
    }
}
} // namespace

EngineScene::PlantAtlas EngineScene::foliageAtlas(const std::array<Mesh,lodCount>& models,float lightUp) {
    PlantAtlas result;
    result.lightUp=std::clamp(lightUp,0.f,1.f);
    result.pixels.resize(Atlas::layers*Atlas::layerPixels);
    for(int i=0;i<Atlas::assets+Atlas::buildings;++i) {
        const bool building=i>=Atlas::assets,grass=!building && i>=foliage::count;
        const int form=i-Atlas::assets;
        const float span=grass ? models[grassTuft+i-foliage::count].front().normal.y : 0.f;
        const float halfHeight=building ? 1.f : grass ? .25f : .55f;
        const auto mesh=building ? skylineGeometry(models[form==architecture::roofCount ?
                                      int(steppedTower) : roofHouse+form],form)
                                 : plantGeometry(models[grass ? int(grassClose) : solidTree+i],i,span);
        for(int view=0;view<Atlas::views;++view) {
            const int frame=Atlas::frame(i,view);
            const bool packed=frame>=Atlas::fullLayers;
            auto* p=result.pixels.data()+Atlas::layer(frame)*Atlas::layerPixels+Atlas::offset(frame);
            const float angle=tau*(view%Atlas::bearings)/Atlas::bearings;
            const float pitch=view<Atlas::bearings ? 0.f : view==Atlas::views-1 ? 1.f : .70710678f;
            const float radius=building ? std::abs(std::cos(angle))+std::abs(std::sin(angle)) :
                               grass ? .74f*span+.12f : 1.1f*foliage::forms[i].width;
            rasterPlant(mesh,p,angle,radius,halfHeight,grass,false,pitch,packed ? Atlas::side/2 : Atlas::side);
            // A camera elevation never needs its own light-space map.
            if(!packed) rasterPlant(mesh,p,angle,radius,halfHeight,grass,true,result.lightUp,Atlas::side);
        }
    }
    // Keep the pivoting arm out of the bake. Its ribbon follows the
    // live gate angle without needing an atlas for each stage of travel.
    std::vector<PlantVertex> post;
    for(const auto& v:models[crossingGate]) if(v.material.w!=-17)
        // Reuse the normal plane's tint channel for the lens mask. Never
        // illuminate the red paint on the crossbuck or the brass bell.
        post.push_back({Vector3Subtract(v.position,{0,0,1.92f}),v.normal,
                        v.material.x,v.material.y,float(v.material.w==-18),v.material.z});
    for(int view=0;view<Atlas::views;++view) {
        const int frame=Atlas::crossingStart+view;
        auto* p=result.pixels.data()+Atlas::layer(frame)*Atlas::layerPixels+Atlas::offset(frame);
        const float angle=tau*(view%Atlas::bearings)/Atlas::bearings;
        const float pitch=view<Atlas::bearings ? 0.f : view==Atlas::views-1 ? 1.f : .70710678f;
        rasterPlant(post,p,angle,1.f,2.1f,false,false,pitch,Atlas::side/2,true);
    }
    for(int layer=0;layer<Atlas::layers;++layer)
        plantMips(result.pixels.data()+layer*Atlas::layerPixels,layer>=Atlas::fullLayers);
    return result;
}
