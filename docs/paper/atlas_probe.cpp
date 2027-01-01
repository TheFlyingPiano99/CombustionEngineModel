// Standalone paper experiment. Link to the project's existing Release scene library.
// From docs/paper, pass the path to a temporary output file for the raw RGBA8 planes.
#include "render/scene.hpp"
#include "car/frame_pacing.hpp"
#include <cstdlib>
#include <cmath>
#include <fstream>
#include <iostream>

int main(int argc,char** argv) {
    using namespace SimulatorSandbox;
    if(argc!=2) return 2;
    using A=Scene::PlantAtlas;
    static_assert(A::side==128 && A::views==17 && foliage::assets==64);
    const auto models=Scene::sceneryModels();
    const auto atlas=Scene::foliageAtlas(models,.36f);
    std::ofstream out(argv[1],std::ios::binary);
    out.write(reinterpret_cast<const char*>(atlas.pixels.data()),
              atlas.pixels.size()*sizeof(Scene::CardPixel));
    std::ofstream file("data/canopy.csv");
    file<<"asset,view,side,alpha,bark,full_fixed,full_adaptive,wood_fixed,wood_adaptive\n";
    for(int id=0;id<foliage::assets;++id) for(int v=0;v<A::views;++v) {
        const int frame=A::frame(id,v);
        auto layer=atlas.pixels.data()+A::layer(frame)*A::layerPixels;
        for(int mip=0;mip<7;++mip) {
            const int width=A::side>>mip;
            const auto* tile=layer+A::offset(frame,width);
            const float cutoff=std::lerp(.30f,.075f,foliage::ramp(3,6,float(mip+1)));
            int sum=0,bark=0,fc=0,fa=0,bc=0,ba=0;
            for(int y=0;y<width/2;++y) for(int x=0;x<width/2;++x) {
                const auto* p=tile+y*width*A::planes+x;
                const int a=p->a,b=p[width].a;
                sum+=a; bark+=b;
                fc+=a>=.30f*255; fa+=a>=cutoff*255;
                bc+=std::min(a,b)>=.30f*255; ba+=std::min(a,b)>=cutoff*255;
            }
            file<<id<<','<<v<<','<<width/2<<','<<sum<<','<<bark<<','<<fc<<','<<fa<<','<<bc<<','<<ba<<'\n';
            layer+=width*width*A::planes;
        }
    }
    using namespace std::chrono;
    std::ofstream seasons("data/phenology.csv");
    seasons<<"day,maple,high_maple,south_maple,dawn,coast,fall,wind\n";
    for(int i=0;i<366;++i){
        double t=duration<double>((sys_days{2024y/January/1}+days{i}).time_since_epoch()).count();
        const auto n=foliage::palette(foliage::climateAt({47.5,19,0}),t);
        const auto s=foliage::palette(foliage::climateAt({-47,169,0}),t);
        const float f=n[foliage::woodland].w,d=n[foliage::maple].w;
        seasons<<i<<','<<d<<','<<n[foliage::stride+foliage::maple].w<<','<<s[foliage::maple].w
               <<','<<n[foliage::dawnRedwood].w<<','<<n[foliage::coastRedwood].w
               <<','<<f<<','<<.48*64/119*d*(1+15*f)<<'\n';
    }
    std::cout<<A::frames<<" logical frames, "<<A::layers<<" layers, "<<4*atlas.pixels.size()<<" bytes\n";
    // Deterministic inputs, not recorded frame times. Exercise the production policy.
    std::ofstream timing("data/pacing.csv");
    timing<<"frame,elapsed,issued,debt,stepIssued,stepDebt,periodicIssued,periodicDebt\n";
    truck_view::FramePacing single,step,periodic;
    auto run=[](auto& state,float dt) {
        const float input=std::min(dt,.065f)+state.deferred;
        const float issued=state.advance(dt);
        if(issued<0 || issued>.065f || state.deferred<0 ||
           std::abs(input-issued-state.deferred)>1.e-6f) std::abort();
        return 1000*issued;
    };
    for(int i=-60;i<=60;++i){
        const float dt=i==0 ? .120f : 1.f/60;
        const auto a=run(single,dt);
        const auto b=run(step,i<0 ? 1.f/60 : 1.f/30);
        const auto c=run(periodic,i>=0 && i%12==0 ? .065f : 1.f/60);
        timing<<i<<','<<1000*dt<<','<<a<<','<<1000*single.deferred<<','<<b<<','
              <<1000*step.deferred<<','<<c<<','<<1000*periodic.deferred<<'\n';
    }
    return out && file && seasons && timing ? 0 : 1;
}
