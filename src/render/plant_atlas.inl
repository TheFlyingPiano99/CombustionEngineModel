// CPU orthographic G-buffer baker. Camera and light bearings start at -Y.
// The two rings look down by 0 and 45 degrees; the pole looks straight
// down with model +Y up, independent of the camera's compass bearing.
namespace {
using Atlas=EngineScene::PlantAtlas;
using Texel=EngineScene::CardPixel;
static_assert(sizeof(Texel)==4 && (1<<(Atlas::levels-1))==Atlas::side);

#include "leaf_art.inl"
#include "bark_art.inl"

struct PlantVertex {
    Vector3 position,normal;
    float pigment,woodOrSeed,tint,blue=0;
    int sheet=-1;
    unsigned char survival=0;
};

std::vector<PlantVertex> plantGeometry(const Mesh& mesh,int asset,float span) {
    std::vector<PlantVertex> out;
    if(asset<foliage::assets) {
        const float radius=foliage::forms[foliage::speciesOf(asset)].width;
        const auto blades=EngineScene::leafLayout(asset);
        const float height=foliage::captureHeight_m(foliage::speciesOf(asset));
        out.reserve(mesh.size()+3*blades.size());
        for(const auto& v:mesh) {
            const auto p=v.position,n=v.normal;
            // Retain the stem's UVs and relief weight for the card rasterizer.
            out.push_back({{p.x*radius,p.y*radius,p.z-.40f},Vector3Normalize({n.x,n.y,n.z*radius}),
                           v.material.x,v.material.y,v.material.z});
        }
        // Expand precisely the same stem, tip and half-width vectors as
        // the Vulkan instance shader, in the resting pose. No leaf LOD.
        for(size_t j=0;j<blades.size();++j) {
            const auto& leaf=blades[j];
            const auto w=leaf.acrossTint;
            const auto n=Vector3Normalize(Vector3CrossProduct({w.x,w.y,w.z},leaf.axis));
            const auto corner=[&](float x,float y) {
                auto p=leaf.corner(2*x-1,y,height);
                p.z-=.40f;
                const auto key=static_cast<unsigned char>(255-(j*255)/blades.size());
                return PlantVertex{p,n,w.w/1.5f,0,1,0,int(j%3),key};
            };
            // An orthographic projection preserves parallelograms. Three
            // corners give the full two-triangle leaf and its UV basis.
            out.insert(out.end(),{corner(0,0),corner(1,0),corner(0,1)});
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
    const float rise=form==architecture::terrace?.06f:.26f;
    for(const auto& v:mesh) {
        auto p=v.position;
        if(!tower) p.z=p.z<=1 ? p.z*(1-rise) : 1+(p.z-2)*rise;
        p.z=2*p.z-1; // z=0 is the threshold, never the bottom of a basement
        const bool roof=tower ? v.material.w==-11 : v.material.w==-5 && v.material.y!=1;
        out.push_back({p,{},float(roof),0,1});
        if(out.size()%3==0) {
            auto* t=out.data()+out.size()-3;
            const auto ab=Vector3Subtract(t[1].position,t[0].position);
            const auto ac=Vector3Subtract(t[2].position,t[0].position);
            const auto normal=Vector3Normalize(Vector3CrossProduct(ab,ac));
            // The shader knows the exact wall plane. Only store roof
            // slopes here: a vertical wall, trim or chimney side mixed
            // into a roof mip would make it appear almost edge-on.
            t[0].normal=t[1].normal=t[2].normal=roof && normal.z>0 ? normal : Vector3{0,0,1};
        }
    }
    return out;
}

void rasterPlant(std::span<const PlantVertex> mesh,Texel* dst,float angle,float radius,float halfHeight,
                 bool grass,bool shadow,float pitch,int n,bool colour=false,const Texel* sheet=nullptr,
                 const bark_art::Tile* bark=nullptr) {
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
        auto a=project(v.position),b=project(w.position),d=project(q.position);
        const bool blade=v.sheet>=0;
        // A needle and its entire blade can fall between texel centres.
        // Deposit one sample at its midpoint before the 2x2 box filter.
        // Never change a resolved blade, its physical size or its depth.
        if(blade && std::abs(b.x-a.x)+std::abs(d.x-a.x)<1.f &&
                    std::abs(b.y-a.y)+std::abs(d.y-a.y)<1.f) {
            const auto center=Vector3Lerp(b,d,.5f);
            a={std::floor(center.x),std::floor(center.y),center.z};
            b={a.x+1,a.y,a.z};
            d={a.x,a.y+1,a.z};
        }
        const auto ab=Vector3Subtract(b,a),ad=Vector3Subtract(d,a);
        const float det=ab.x*ad.y-ab.y*ad.x;
        if(std::abs(det)<1.e-6f || (!shadow && !grass && det>0 && !blade)) continue;
        const float inv=1.f/det;
        const auto fourth=blade ? Vector3Add(b,ad) : a;
        const int right=std::min(n-1,int(std::max({a.x,b.x,d.x,fourth.x})+.5f)-1);
        const int bottom=std::min(n-1,int(std::max({a.y,b.y,d.y,fourth.y})+.5f)-1);
        const int left=std::max(0,int(std::min({a.x,b.x,d.x,fourth.x})));
        const int top=std::max(0,int(std::min({a.y,b.y,d.y,fourth.y})));
        for(int y=top;y<=bottom;++y)
            for(int x=left;x<=right;++x) {
                const float dx=x+.5f-a.x,dy=y+.5f-a.y;
                const float u=(dx*ad.y-dy*ad.x)*inv,t=(dy*ab.x-dx*ab.y)*inv;
                // Include shared edges even when both triangles round
                // their barycentric coordinate slightly outside the edge.
                if(u< -1.e-6f || t< -1.e-6f || (blade ? std::max(u,t) : u+t)>1.000001f) continue;
                const float depth=a.z+u*ab.z+t*ad.z;
                auto& z=zBuffer[y*n+x];
                auto* p=dst+y*Atlas::side*Atlas::planes+x;
                // Retain bark coverage even behind a nearer leaf. Winter
                // can then reveal wood without a second atlas or rebake.
                if(sheet && v.sheet<0) {
                    if(shadow) p[2*Atlas::side].g=255;
                    else p[Atlas::side].a=255;
                }
                // Earlier leaves in the shuffled stream survive longer.
                // Keep their union even when hidden behind a summer leaf.
                auto& persistence=p[2*Atlas::side].b;
                if(depth<=z && (shadow || v.survival<=persistence)) continue;
                float value=1;
                if(blade) {
                    const auto texel=[](float a){return std::clamp(int(Atlas::leafSide*a),0,Atlas::leafSide-1);};
                    const auto sample=sheet[v.sheet*Atlas::side+texel(u)+texel(t)*leaf_art::row];
                    if(!sample.a) continue;
                    if(!shadow) persistence=std::max(persistence,v.survival);
                    if(depth<=z) continue;
                    value=sample.r/204.f;
                }
                z=depth;
                if(shadow) {
                    p[2*Atlas::side]={byte(depth),p[2*Atlas::side].g,persistence,255};
                    continue;
                }
                float pigment=(1-u-t)*v.pigment+u*w.pigment+t*q.pigment;
                float wood=v.woodOrSeed;
                if(bark && !blade) {
                    const auto wrap=[](float x) {
                        return std::min(int((x-std::floor(x))*bark_art::period),bark_art::period-1);
                    };
                    const float along=(1-u-t)*v.woodOrSeed+u*w.woodOrSeed+t*q.woodOrSeed;
                    const float strength=(1-u-t)*v.tint+u*w.tint+t*q.tint;
                    const auto texel=(*bark)[wrap(along)*bark_art::period+wrap(pigment)];
                    wood=std::lerp(170.f,float(texel.filtered),strength)/255.f;
                    pigment=0;
                }
                const auto normal=blade ? v.normal : Vector3Normalize(Vector3Add(Vector3Scale(v.normal,1-u-t),
                    Vector3Add(Vector3Scale(w.normal,u),Vector3Scale(q.normal,t))));
                p[0]={byte(pigment*value),byte(wood),byte(colour ? v.blue : depth),255};
                const float sign=v.sheet>=0 && det>0 ? -1.f : 1.f;
                p[Atlas::side]={byte(.5f+.5f*sign*normal.x),byte(.5f+.5f*sign*normal.y),
                                byte(.5f+.5f*sign*normal.z),sheet ? p[Atlas::side].a : byte(v.tint)};
            }
    }
}

Texel boxFilter(const Texel* p,int stride) {
    const auto avg=[&](unsigned char Texel::*channel) {
        return static_cast<unsigned char>((p[0].*channel+p[1].*channel+
            p[stride].*channel+p[stride+1].*channel+2)/4);
    };
    return {avg(&Texel::r),avg(&Texel::g),avg(&Texel::b),avg(&Texel::a)};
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
            dst[y*n/2*planes+x]=boxFilter(p,n*planes);
        }
        src=dst;
    }
}
} // namespace

// A small orthographic render target per z13 tile, never a second set of
// instances. Reuse the pole-view projection and detailed source geometry
// from the live atlas; leave incident light to the terrain shader.
world::RoofData EngineScene::bakeRoofs(const world::SkylineTile& tile) {
    const auto parent=tile.key();
    if(!parent) return {};
    constexpr int n=Atlas::side/2,stride=Atlas::side*Atlas::planes;
    static const auto views=[] {
        const auto models=sceneryModels();
        std::array<std::vector<CardPixel>,Atlas::buildings> result;
        for(int form=0;form<Atlas::buildings;++form) {
            const auto& mesh=models[form==architecture::roofCount ? int(detailedTower) : detailedHouse+form];
            result[form].resize(n*stride);
            rasterPlant(skylineGeometry(mesh,form),result[form].data(),0,1,1,false,false,1,n);
        }
        return result;
    }();
    const auto key=*parent;
    const auto site=world::tileCenter(key);
    const auto climate=foliage::climateAt(site);
    const auto region=architecture::regionAt(site);
    const float width=float(40075016.686*std::cos(site.latitude_deg*std::numbers::pi/180.)/world::tileSide(key.zoom));
    const unsigned seed=world::mixBits(unsigned(key.y*8192+key.x));
    constexpr int side=512,step=side/world::RoofTile::side;
    std::vector<CardPixel> image;
    std::vector<float> depth;
    architecture::forBuildings(key,{},[&](const auto& b) {
        if(b.width<=0 || b.length<=0) return;
        if(image.empty()) {
            image.resize(side*side);
            depth.resize(side*side);
        }
        const unsigned id=world::mixBits(seed+int(b.u*4096)+4096*int(b.v*4096));
        const auto style=architecture::design(region,climate,0,{},b,width,id);
        const auto& view=views[style.tower ? architecture::roofCount : int(style.roof)];
        const float cx=b.u*side,cy=b.v*side;
        const float angle=b.angle+(b.width>b.length ? .25f*tau : 0);
        const float c=std::cos(angle),s=std::sin(angle);
        const float a=.5f*side*std::max(b.length,b.width),d=.5f*side*std::min(b.length,b.width);
        const float r=a+d;
        const bool slate=style.tower || style.roof==architecture::terrace || (id&3)==0;
        for(int y=std::max(0,int(cy-r));y<side && y<cy+r;++y)
            for(int x=std::max(0,int(cx-r));x<side && x<cx+r;++x) {
                const int i=y*side+x;
                if(depth[i]>=style.height) continue;
                const float dx=x+.5f-cx,dy=cy-y-.5f;
                const int u=int(std::floor(.5f*n*(1+(dx*c+dy*s)/a)));
                const int v=int(std::floor(.5f*n*(1+(dx*s-dy*c)/d)));
                if(u<0 || v<0 || u>=n || v>=n) continue;
                const auto* p=&view[v*stride+u];
                if(!p->a) continue;
                depth[i]=style.height;
                const auto normal=p[Atlas::side];
                const float shade=.68f+.22f*normal.b/255.f+.14f*normal.g/255.f+.12f*(id%31)/30.f;
                const auto channel=[&](int value){return static_cast<unsigned char>(value*shade);};
                image[i]={channel(slate ? 100 : 154),channel(slate ? 108 : 83),channel(slate ? 115 : 56),255};
            }
    },tile,tile.parent.get());
    if(image.empty()) return {};
    auto result=std::make_shared<world::RoofTile>();
    result->key=key;
    for(int y=0;y<side;y+=step) for(int x=0;x<side;x+=step) {
        unsigned r=0,g=0,b=0,a=0;
        for(int j=y;j<y+step;++j) for(int i=x;i<x+step;++i) {
            const auto p=image[j*side+i];
            r+=p.r; g+=p.g; b+=p.b; a+=p.a;
        }
        const auto avg=[](unsigned sum){return (sum+step*step/2)/(step*step);};
        result->texels[y/step*world::RoofTile::side+x/step]=avg(r)|(avg(g)<<8)|(avg(b)<<16)|(avg(a)<<24);
    }
    return result;
}

EngineScene::PlantAtlas EngineScene::foliageAtlas(const std::array<Mesh,lodCount>& models,float lightUp,const CardSources& objects) {
    PlantAtlas result;
    result.lightUp=std::clamp(lightUp,0.f,1.f);
    result.pixels.resize(Atlas::layers*Atlas::layerPixels);
    const auto leaves=[&](int species) {
        return result.pixels.data()+species*Atlas::layerPixels+3*Atlas::side;
    };
    for(int s=0;s<foliage::count;++s) {
        for(int mode=0;mode<3;++mode)
            leaf_art::sheet(leaves(s)+mode*Atlas::side,foliage::Species(s),mode);
        bark_art::write(leaves(s),foliage::Species(s));
    }
    // Supersample the foliage before packing it. A single 64px point
    // sample often misses small leaves and fine winter branches altogether.
    constexpr int stride=Atlas::side*Atlas::planes;
    const auto bake=[&](int i,std::vector<Texel>& scratch) {
        const bool building=i>=Atlas::assets,grass=!building && i>=foliage::assets;
        const auto species=foliage::speciesOf(i);
        const auto* sheet=i<foliage::assets ? leaves(species) : nullptr;
        const auto* bark=sheet ? &bark_art::tile(species) : nullptr;
        const int form=i-Atlas::assets;
        const float span=grass ? models[grassTuft+i-foliage::assets].front().normal.y : 0.f;
        const float halfHeight=building ? 1.f : grass ? .25f : .65f;
        const auto mesh=building ? skylineGeometry(models[form==architecture::roofCount ?
                                      int(detailedTower) : detailedHouse+form],form)
                                 : plantGeometry(models[grass ? int(grassClose) : solidTree+i],i,span);
        for(int view=0;view<Atlas::views;++view) {
            const int frame=Atlas::frame(i,view);
            const bool packed=frame>=Atlas::fullLayers;
            auto* p=result.pixels.data()+Atlas::layer(frame)*Atlas::layerPixels+Atlas::offset(frame);
            const float angle=tau*(view%Atlas::bearings)/Atlas::bearings;
            const float pitch=view<Atlas::bearings ? 0.f : view==Atlas::views-1 ? 1.f : .70710678f;
            const float radius=building ? std::abs(std::cos(angle))+std::abs(std::sin(angle)) :
                               grass ? .74f*span+.12f : 1.1f*foliage::forms[species].width;
            const int size=sheet || !packed ? Atlas::side : Atlas::side/2;
            auto* target=sheet ? scratch.data() : p;
            if(sheet) std::fill(scratch.begin(),scratch.end(),Texel{});
            rasterPlant(mesh,target,angle,radius,halfHeight,grass,false,pitch,size,false,sheet,bark);
            if(!building && view<Atlas::bearings)
                rasterPlant(mesh,target,angle,radius,halfHeight,grass,true,result.lightUp,size,false,sheet);
            if(sheet) {
                for(int plane=0;plane<3;++plane) for(int y=0;y<size/2;++y) for(int x=0;x<size/2;++x) {
                    const auto* src=target+plane*size+2*(y*stride+x);
                    p[plane*size+y*stride+x]=boxFilter(src,stride);
                }
            }
        }
    };
    // Each asset writes separate tiles; all read the completed blade
    // sheets. Limit CPU contention with the terrain streamer. Join before
    // generating any mips, which span multiple tiles on the same layer.
    const int workers=int(std::clamp(std::thread::hardware_concurrency()/3,1u,3u));
    const auto lane=[&](int first) {
        std::vector<Texel> scratch(Atlas::side*stride);
        for(int i=first;i<Atlas::assets+Atlas::buildings;i+=workers) bake(i,scratch);
    };
    std::vector<std::future<void>> tasks;
    for(int i=1;i<workers;++i) tasks.emplace_back(std::async(std::launch::async,lane,i));
    lane(0);
    for(auto& task:tasks) task.get();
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
    // The real dock and vehicles are not variations of a skyline roof.
    // Preserve albedo and local normals, then light them at draw time.
    for(size_t i=0;i<objects.size();++i) if(const auto& src=objects[i]) {
        std::vector<PlantVertex> mesh;
        mesh.reserve(src->mesh.size());
        for(const auto& v:src->mesh)
            mesh.push_back({v.position,v.normal,v.material.x,v.material.y,float(i!=0 && v.material.w==-18),v.material.z});
        const int car=int(i)-(sevenCard-hangarCard);
        const int train=car-trafficDesigns;
        const int first=train>=0 ? Atlas::trainStart+train*Atlas::trainViews :
            car<0 ? Atlas::objectStart+int(i)*Atlas::views : Atlas::trafficStart+car*Atlas::trafficViews;
        const int bearings=train>=0 ? Atlas::trainBearings : car<0 ? Atlas::bearings : Atlas::trafficBearings;
        const int views=train>=0 ? Atlas::trainViews : car<0 ? Atlas::views : Atlas::trafficViews;
        for(int view=0;view<views;++view) {
            const int frame=first+view;
            auto* p=result.pixels.data()+Atlas::layer(frame)*Atlas::layerPixels+Atlas::offset(frame);
            const float angle=tau*(view%bearings)/bearings;
            const float pitch=view==views-1 ? 1.f : std::sin((view/bearings)*tau/(car<0 ? 8 : 12));
            rasterPlant(mesh,p,angle,src->radius,src->halfHeight,false,false,pitch,Atlas::side/2,true);
        }
    }
    for(int layer=0;layer<Atlas::layers;++layer)
        plantMips(result.pixels.data()+layer*Atlas::layerPixels,layer>=Atlas::fullLayers);
    return result;
}
