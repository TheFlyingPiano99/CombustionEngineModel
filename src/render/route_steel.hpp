#pragma once
#include "world/route_points.hpp"

namespace SimulatorSandbox::route_draw {
using namespace world::routes;
constexpr double gauge=trackGauge,headWidth=railHeadWidth,pitch=.65,sleeperHeight=.075;
enum class Kind { timber,clip,web,steel,foundation,girder,pier,guard };
struct Detail {
    Kind kind;
    size_t route;
    std::array<Vec,4> top,bottom;
    bool raised=false;
    bool castsShadow() const {
        return kind==Kind::guard || kind==Kind::pier || kind==Kind::girder ||
               (raised && (kind==Kind::steel || kind==Kind::web));
    }
};
struct Details {
    std::vector<Detail> parts;
    void prism(Kind kind,size_t route,Vec a,Vec b,Vec c,Vec d,double depth) {
        Vec down{0,0,-depth};
        parts.push_back({kind,route,{a,b,c,d},{a+down,b+down,c+down,d+down}});
    }
    void beam(Kind kind,size_t route,Vec a,Vec b,double width,double depth) {
        const auto side=unit(cross({0,0,1},b-a),{1,0,0})*(.5*width);
        prism(kind,route,a-side,b-side,b+side,a+side,depth);
    }
};
struct RailRing {
    std::array<Vec,2> inner,outer;
    Vec middle;
    bool raised=false;
};
inline RailRing ringAt(const Station& p) {
    auto side=cross(p.up,p.tangent);
    RailRing result;
    result.middle=p.position;
    result.raised=p.role!=Role::ground;
    for(int k=0;k<2;++k) {
        const double sign=k?1:-1;
        result.inner[k]=p.position+side*(sign*.5*gauge);
        result.outer[k]=p.position+side*(sign*(.5*gauge+headWidth));
    }
    return result;
}

inline void frog(RailRing& ring,const SwitchLeg& leg,double distance) {
    double after=leg.run(distance)-leg.nose;
    if(after< -1e-8 || after>=leg.taper || leg.taper<=0) return;
    auto k=leg.face();
    ring.outer[k]=ring.inner[k]+(ring.outer[k]-ring.inner[k])*std::max(0.,after/leg.taper);
}

// Keep one through pair. The terminating branch already has the
// through tangent, bank and position from fitTurnouts.
inline void steel(Details& out,size_t route,const RailRing& a,const RailRing& b,int mask=3) {
    for(int k=0;k<2;++k) {
        if(!(mask&(1<<k))) continue;
        auto i=a.inner[k],j=b.inner[k],p=a.outer[k],q=b.outer[k];
        if(!k) {std::swap(i,p); std::swap(j,q);}
        out.prism(Kind::steel,route,i,j,q,p,.034);
        out.parts.back().raised=a.raised || b.raised;
        const Vec drop{0,0,.034};
        out.beam(Kind::web,route,(i+p)*.5-drop,(j+q)*.5-drop,.018,
                 headAboveBed-.034-sleeperHeight);
        out.parts.back().raised=a.raised || b.raised;
    }
}
// At high curvature the outside and inside chords have different errors.
// Test both gauge faces, including quarter points for reverse bends.
template<class Emit>
void railSpans(const Curve& curve,double from,double to,Emit emit) {
    auto split=[&](auto&& self,double lo,double hi,const RailRing& a,const RailRing& b,int depth)->void {
        const double mid=(lo+hi)*.5;
        auto half=ringAt(curve.at(mid));
        auto error=[&](const RailRing& p,double u) {
            for(int k=0;k<2;++k) {
                const auto deviation=p.inner[k]-a.inner[k]-(b.inner[k]-a.inner[k])*u;
                if(dot(deviation,deviation)>.00035*.00035) return true;
            }
            return false;
        };
        if(depth<14 && hi-lo>1e-5 && (hi-lo>pitch || error(half,.5) ||
           error(ringAt(curve.at((lo+mid)*.5)),.25) || error(ringAt(curve.at((mid+hi)*.5)),.75))) {
            self(self,lo,mid,a,half,depth+1);
            self(self,mid,hi,half,b,depth+1);
        } else emit(lo,hi,a,b);
    };
    split(split,from,to,ringAt(curve.at(from)),ringAt(curve.at(to)),0);
}

// Sweep a short length on the same station grid as its companion stock rail.
template<class Emit>
void switchSpans(const Curve& curve,const SwitchLeg& leg,double start,double finish,Emit emit) {
    double a=leg.distance(start),b=leg.distance(finish);
    if(a>b) std::swap(a,b);
    auto next=std::ranges::upper_bound(curve.stations,a,{},&Station::distance);
    while(a<b-1e-8) {
        double end=next==curve.stations.end()?b:std::min(b,(next++)->distance);
        railSpans(curve,a,end,emit);
        a=end;
    }
}
inline void blades(Details& out,std::span<const Curve> curves,const SwitchLayout& layout,double fraction) {
    if(!layout.fitted) return;
    for(int i=0;i<2;++i) {
        auto& leg=layout.legs[i];
        double opening=SwitchLayout::throwMetres*(i?1-fraction:fraction);
        int k=leg.face();
        auto taper=[&](RailRing section,double distance) {
            double u=std::clamp(leg.run(distance)/leg.heel,0.,1.);
            auto outward=unit(section.outer[k]-section.inner[k]);
            section.inner[k]=section.inner[k]-outward*(opening*(1-u));
            section.outer[k]=section.inner[k]+outward*std::lerp(.004,headWidth,u);
            return section;
        };
        switchSpans(curves[leg.route],leg,0,leg.heel,[&](double a,double b,RailRing p,RailRing q) {
            steel(out,leg.route,taper(p,a),taper(q,b),1<<k);
        });
    }
}
inline void checkRail(Details& out,const Curve& curve,const SwitchLeg& leg) {
    const double limit=leg.dir>0?curve.length()-leg.tip:leg.tip;
    const double from=std::max(0.,leg.wing-1),to=std::min(limit,leg.nose+1.25);
    int k=1-leg.face();
    auto inset=[&](RailRing section,double distance) {
        auto outward=unit(section.outer[k]-section.inner[k]);
        double run=leg.run(distance);
        double flare=std::max(0.,.32-std::min(run-from,to-run))*.21;
        section.outer[k]=section.inner[k]-outward*(SwitchLayout::flangeway+flare);
        section.inner[k]=section.outer[k]-outward*.052;
        return section;
    };
    switchSpans(curve,leg,from,to,[&](double a,double b,RailRing p,RailRing q) {
        steel(out,leg.route,inset(p,a),inset(q,b),1<<k);
    });
}
}
