#pragma once
#include "world/route_plan.hpp"
#include "ui/workshop_ui.hpp"
#include <cstdio>

namespace SimulatorSandbox {

namespace route_inspection {
using namespace world::routes;
inline constexpr Color road{47,224,242,230},rail{190,145,255,235},hit{255,142,36,255};
struct Camera {
    Vec eye,right,up,forward; // local metres
    double focalPixels,width,height;
    Vec view(Vec p) const {
        const auto d=p-eye;
        return {dot(d,right),dot(d,up),dot(d,forward)};
    }
    Vector2 screen(Vec p) const {
        return {float(.5*width+focalPixels*p.x/p.z),float(.5*height-focalPixels*p.y/p.z)};
    }
    void edge(Vec a,Vec b,Color colour,float stroke=1.f) const {
        auto p=view(a),q=view(b);
        constexpr double nearPlane=.1;
        if(p.z<nearPlane && q.z<nearPlane) return;
        if(p.z<nearPlane) p=p+(q-p)*((nearPlane-p.z)/(q.z-p.z));
        if(q.z<nearPlane) q=q+(p-q)*((nearPlane-q.z)/(p.z-q.z));
        const auto first=screen(p),last=screen(q);
        if(std::max(first.x,last.x)<-stroke || std::min(first.x,last.x)>width+stroke ||
           std::max(first.y,last.y)<-stroke || std::min(first.y,last.y)>height+stroke) return;
        workshop_ui::line(first,last,stroke,colour);
    }
    void diamond(Vec at,bool self,bool fold=false) const {
        const auto p=view(at);
        if(p.z<.1) return;
        const auto xy=screen(p);
        if(xy.x< -6 || xy.x>width+6 || xy.y< -6 || xy.y>height+6) return;
        workshop_ui::polygon(xy,4,6,0,{17,28,37,240});
        workshop_ui::polygon(xy,4,4,0,hit);
        if(fold) workshop_ui::polygon(xy,4,2.7f,0,{17,28,37,255});
        else if(self) workshop_ui::rectangle({xy.x-1,xy.y-1,2,2},{17,28,37,255});
    }
};

// Supply the tested snapshot, never the post-fit sections. Geometry
// lives in world space so the same capture can be viewed from any pose.
inline void testedVolumes(const Sweep& sweep,std::span<const Group> groups,std::span<const Mode> modes,
                          const Camera& camera,std::span<const std::uint8_t> buried={}) {
    using namespace workshop_ui;
    std::vector<bool> touched(sweep.sections.size());
    for(const auto& record:sweep.hits) touched[record.a]=touched[record.b]=true;
    for(size_t i=0;i<sweep.sections.size();++i) {
        const auto& s=sweep.sections[i];
        if(s.curve>=modes.size()) continue;
        const auto base=modes[s.curve]==Mode::road ? road : rail;
        const auto& p=s.corners;
        const auto mask=i<buried.size()?buried[i]:0;
        auto wire=[&](int a,int b,Color colour) {
            if((mask&(1<<a)) && (mask&(1<<b))) colour.a=55;
            camera.edge(p[a],p[b],colour);
        };
        for(int j=0;j<4;++j) {
            wire(j,j+4,base);
            constexpr int next[]={1,3,0,2};
            for(int k:{0,4}) wire(j+k,next[j]+k,base);
            if(touched[i]) {
                // Inset orange segments leave the actual type colour visible.
                const auto a=p[j]+(s.first.position-p[j])*.075;
                const auto b=p[j+4]+(s.last.position-p[j+4])*.075;
                camera.edge(a,b,hit,1.3f);
            }
        }
    }
    // Keep every raw fold visible even though no junction is fitted there.
    for(const auto& h:sweep.hits) if(h.fold) {
        camera.edge(h.onA.position,h.onB.position,hit);
        camera.diamond(h.onA.position,true,true);
        if(length(h.onA.position-h.onB.position)>1e-6) camera.diamond(h.onB.position,true,true);
    }
    for(const auto& g:groups) {
        if(sweep.hits[g.closest].fold) continue;
        if(g.shared) for(auto id:g.hits) {
            const auto& h=sweep.hits[id];
            for(auto k:{h.a,h.b}) camera.edge(sweep.sections[k].first.position,
                                                sweep.sections[k].last.position,hit,2.f);
        }
        const auto& h=sweep.hits[g.closest];
        const Vec a=h.onA.position,b=h.onB.position;
        camera.edge(a,b,hit,1.5f);
        camera.diamond(a,g.a==g.b);
        if(length(a-b)>1e-6) camera.diamond(b,g.a==g.b);
    }
}
enum class View { normal, curves, volumes, sharp, rounded, fill, geometry, uploads };
constexpr bool statusOnly(View view) {return view==View::geometry || view==View::uploads;}
#if ENGINE_ROUTE_LEAN_CACHE
inline constexpr bool leanCache=true;
#else
inline constexpr bool leanCache=false;
#endif
constexpr bool enabled(View view) {
    return !leanCache || (view!=View::volumes && view!=View::sharp && view!=View::fill);
}
inline void drawCurves(const Sweep& input,std::span<const Mode> modes,const Camera& camera) {
    // The tested sweep retains the original elevated station pairs.
    // Do not consult hit records or the post-intersection alignments.
    for(const auto& section:input.sections) if(section.curve<modes.size())
        camera.edge(section.first.position,section.last.position,
                    modes[section.curve]==Mode::road?road:rail,2.f);
}
struct Stroke { Vec a,b; bool hole; };
using Lines=std::vector<Stroke>;
// Capture once per revision. Both stages use the same display-only
// reference field at a given XY, independent of the interior solve.
inline std::optional<Lines> capture(std::span<const pavement::Sheet> sheets,const Sweep& sweep,View view) {
    if(view!=View::sharp && view!=View::rounded) return {};
    Lines lines;
    for(const auto& sheet:sheets) {
        const auto& outline=view==View::sharp?sheet.sharp:sheet.rounded;
        auto reference=pavement::heights(sheet,sweep,outline.loops);
        if(!reference) return {};
        for(size_t k=0;k<reference->size();++k) {
            const auto& r=(*reference)[k];
            const bool hole=pavement::area(outline.loops[k])<0;
            for(size_t i=0;i<r.size();++i) if(!outline.edges[k][i].join)
                lines.push_back({r[i],r[(i+1)%r.size()],hole});
        }
    }
    return lines;
}
inline constexpr Color outside{60,234,248,255},inside{255,201,65,255};
inline void drawOutline(std::span<const Stroke> lines,const Camera& camera) {
    for(auto& line:lines) camera.edge(line.a,line.b,line.hole?inside:outside,2);
}
inline constexpr Color fillTint{35,156,191,110},wireTint{170,246,255,225};
inline void drawFaces(const auto& visit,const Camera& camera) {
    using namespace workshop_ui;
    constexpr double nearPlane=.1;
    visit([&](const Facet& face){
        std::array<Vec,4> visible;
        int n=0;
        for(int i=0;i<3;++i) {
            Vec a=camera.view(face[i]),b=camera.view(face[(i+1)%3]);
            if(a.z>=nearPlane) visible[n++]=a;
            if((a.z>=nearPlane)!=(b.z>=nearPlane))
                visible[n++]=a+(b-a)*((nearPlane-a.z)/(b.z-a.z));
        }
        for(int i=2;i<n;++i)
            triangle(camera.screen(visible[0]),camera.screen(visible[i-1]),camera.screen(visible[i]),fillTint);
    });
    visit([&](const Facet& face){
        for(int j=0;j<3;++j) camera.edge(face[j],face[(j+1)%3],wireTint);
    });
}
inline void drawFill(const auto& drawing,const Camera& camera) {
    drawFaces([&](auto emit){
        for(size_t offset=0;offset<drawing.indices.size();offset+=3) emit(drawing.triangle(offset));
    },camera);
}
}

} // namespace SimulatorSandbox
