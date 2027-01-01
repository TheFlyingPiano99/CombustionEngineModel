#pragma once
#include "render/route_draw.hpp"

namespace SimulatorSandbox {

namespace route_draw {
constexpr double gauge=trackGauge,headWidth=railHeadWidth,pitch=.65,sleeperHeight=.075;
enum class Kind { timber,web,steel,foundation,girder,pier,guard };
struct Detail {
    Kind kind;
    size_t route;
    std::array<Vec,4> top,bottom;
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
};
inline RailRing ringAt(const Station& p) {
    auto side=cross(p.up,p.tangent);
    RailRing result;
    result.middle=p.position;
    for(int k=0;k<2;++k) {
        const double sign=k?1:-1;
        result.inner[k]=p.position+side*(sign*.5*gauge);
        result.outer[k]=p.position+side*(sign*(.5*gauge+headWidth));
    }
    return result;
}

// Keep one through pair. The terminating branch already has the
// through tangent, bank and position from fitTurnouts.
inline void steel(Details& out,size_t route,const RailRing& a,const RailRing& b) {
    for(int k=0;k<2;++k) {
        auto i=a.inner[k],j=b.inner[k],p=a.outer[k],q=b.outer[k];
        if(!k) {std::swap(i,p); std::swap(j,q);}
        out.prism(Kind::steel,route,i,j,q,p,.034);
        const Vec drop{0,0,.034};
        out.beam(Kind::web,route,(i+p)*.5-drop,(j+q)*.5-drop,.018,
                 headAboveBed-.034-sleeperHeight);
    }
}
template<class Vertex>
std::optional<Details> trackDetails(const Drawing<Vertex>& drawing,const Resolution& network,
                                    std::span<const pavement::Sheet> sheets={}) {
    Details out;
    // At a stacked crossing the owning formation is known. A height
    // tolerance on the sleeper end would reject valid sloping ballast
    // and could still select a different deck.
    const auto& sections=network.resolved.sections;
    std::vector<size_t> owner(sections.size(),sheets.size());
    for(size_t i=0;i<sheets.size();++i)
        for(auto id:sheets[i].sections) owner[id]=i;
    for(size_t id=0;id<network.curves.size();++id) {
        auto& curve=network.curves[id];
        if(curve.source.mode!=Mode::rail) continue;
        std::vector<double> knots;
        for(auto& station:curve.stations) knots.push_back(station.distance);
        for(auto& t:network.turnouts) if(t.through==id) knots.push_back(t.throughDistance);
        std::ranges::sort(knots);
        for(size_t i=1;i<knots.size();++i) {
            double from=knots[i-1],to=knots[i];
            if(to-from<1e-8) continue;
            auto a=curve.at(from),b=curve.at(to);
            const double angle=std::acos(std::clamp(dot(cross(a.up,a.tangent),cross(b.up,b.tangent)),-1.,1.));
            const int n=std::max(1,int(std::ceil(std::max((to-from)/pitch,angle/.035))));
            auto prev=ringAt(a);
            for(int j=1;j<=n;++j) {
                auto next=ringAt(curve.at(std::lerp(from,to,double(j)/n)));
                steel(out,id,prev,next);
                prev=next;
            }
        }
        // Split the timber across its width to seat it on the actual
        // banked mesh at both rail seats and at the ends. Embedded bays
        // hide the sleeper and web below the common wearing surface.
        // Keep the 65 cm grid anchored to the source when a window moves.
        const auto firstTie=std::ceil((curve.sourceOffset+.12)/pitch-.5);
        for(double tie=firstTie;;++tie) {
            const double s=(tie+.5)*pitch-curve.sourceOffset;
            if(s+.12>=curve.length()) break;
            auto at=curve.at(s);
            bool common=false;
            for(auto& t:network.turnouts) if(t.branch==id) {
                const auto& host=network.curves[t.through];
                const auto tie=host.at(t.throughDistance);
                const double run=t.atStart?s:curve.length()-s;
                if(run>8) continue;
                auto delta=at.position-tie.position;
                auto near=host.at(t.throughDistance+dot(delta,tie.tangent));
                if(length(at.position-near.position)<2.58) common=true;
            }
            if(common) continue;
            double extent=std::min(1.29,at.halfWidth-.02);
            constexpr double axis=(gauge+headWidth)*.5;
            if(extent<=axis) return {};
            const double offsets[]{-extent,-axis,0.,axis,extent};
            Vec seats[2][5];
            bool embedded=false;
            for(int r=0;r<2;++r) {
                const double distance=s+(r?.12:-.12);
                auto station=curve.at(distance);
                std::optional<size_t> sheet;
                if(!sheets.empty()) {
                    auto it=std::lower_bound(sections.begin(),sections.end(),std::pair{id,distance},
                        [](const auto& section,auto target) {
                            return std::pair{section.curve,section.last.distance}<target;
                        });
                    if(it==sections.end() || it->curve!=id) return {};
                    sheet=owner[size_t(it-sections.begin())];
                    // An independent geometry tile can omit whole sheets
                    // belonging to neighbouring track.
                    if(*sheet==sheets.size()) {embedded=true;break;}
                }
                for(int k=0;k<5;++k) {
                    auto p=station.edge(offsets[k]/station.halfWidth);
                    auto contact=drawing.contact(p.xy(),{std::numeric_limits<double>::infinity(),p.z-headAboveBed},sheet);
                    if(!contact) {
                        if(std::getenv("ENGINE_TEST_ROUTE_TRACE")) std::fprintf(stderr,
                            "Missing track %zu sleeper %.6f width %.6f at %.9f %.9f head %.9f\n",
                            id,s,offsets[k],p.x,p.y,p.z);
                        return {};
                    }
                    // Small ballast variations are normal on a bank. Omit
                    // only bays where the timber would intersect the rail head.
                    embedded|=contact->height+sleeperHeight>p.z-.034;
                    seats[r][k]={p.x,p.y,contact->height+sleeperHeight};
                }
            }
            if(embedded) continue;
            for(int k=0;k<4;++k) out.prism(Kind::timber,id,seats[0][k],seats[1][k],
                                         seats[1][k+1],seats[0][k+1],sleeperHeight);
        }
    }
    return out;
}
}

} // namespace SimulatorSandbox
