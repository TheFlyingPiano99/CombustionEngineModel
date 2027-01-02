#include "frame.hpp"
#include <stdexcept>
#include <string>

namespace SimulatorSandbox::render {
namespace {
template<class... Values>
void read(std::istream& in,Values&... values) {
    if(!(in >> ... >> values)) throw std::runtime_error("Truncated render capture");
}
void expect(std::istream& in,const char* token) {
    std::string name;
    read(in,name);
    if(name!=token) throw std::runtime_error(std::string("Expected ")+token+" in render capture");
}
}
Snapshot readFrame(std::istream& in) {
    in>>std::ws;
    if(in.eof()) return {};
    expect(in,"frame-v1");
    RenderFrame f{};
    uint32_t draws,lights;
    read(in,f.id,f.device,f.origin,f.width,f.height,f.seconds,draws,lights);
    if(!f.device || !f.width || !f.height || f.width>65536 || f.height>65536 ||
       draws>65536 || lights>65536 || !std::isfinite(f.seconds))
        throw std::runtime_error("Invalid render capture header");
    using namespace forward_plus;
    f.camera.clusters={Grid(f.width,f.height,lights),{0,0,0,Grid::tile},{1,0,0,float(f.width)/f.height},
              {0,1,0,1},{0,0,1,Grid::slices},{1.f/f.width,1.f/f.height},1,0};
    f.draws.resize(draws);
    for(auto& d:f.draws) {
        expect(in,"draw");
        d.mesh.version={f.device,f.origin,0};
        d.material.version={f.device,f.origin,0};
        auto& b=d.bounds;
        read(in,d.mesh.id.slot,d.mesh.id.generation,d.mesh.version.revision,
             d.material.id.slot,d.material.id.generation,d.material.version.revision,
             d.first,d.count,b.x,b.y,b.z,b.w);
        if(!d.mesh.id.generation || !d.material.id.generation || d.count>UINT32_MAX-d.first ||
           !std::isfinite(b.x+b.y+b.z+b.w) || b.w<0)
            throw std::runtime_error("Invalid render capture draw");
        d.transform=MatrixTranslate(b.x,b.y,b.z);
    }
    f.lights.resize(lights);
    uint64_t ordinal=0;
    for(auto& source:f.lights) {
        expect(in,"flame");
        source.source=Light::flame;
        source.profile=Profile::flame;
        source.id={ordinal++,0,0};
        auto& p=source.sphere;
        auto& c=source.color;
        read(in,p.x,p.y,p.z,p.w,c.x,c.y,c.z);
        source.position={p.x,p.y,p.z};
        source.range=p.w/5;
        if(!(p.w>0) || !std::isfinite(p.x+p.y+p.z+p.w+c.x+c.y+c.z))
            throw std::runtime_error("Invalid render capture light");
    }
    return submitFrame(std::move(f));
}
}
