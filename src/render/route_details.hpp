#pragma once
#include "render/route_draw.hpp"
#include "render/fbx_model.hpp"
#include "render/route_steel.hpp"

namespace SimulatorSandbox {

namespace route_draw {
// The route renderer uses compact prisms. Read each box from its FBX
// rest shape once, then seat the timber in four sections on the pavement.
struct TieProfile {
    struct Box {
        Vec lo,hi;
        Vector4 colour;
        Box(const fbx::Triangles& vertices,size_t first) {
            const auto v=vertices.at(first);
            lo=hi={v.position.x,v.position.y,v.position.z};
            colour=v.material;
            for(size_t i=first;i<first+36;++i) {
                auto p=vertices.at(i).position;
                lo={std::min(lo.x,double(p.x)),std::min(lo.y,double(p.y)),std::min(lo.z,double(p.z))};
                hi={std::max(hi.x,double(p.x)),std::max(hi.y,double(p.y)),std::max(hi.z,double(p.z))};
            }
        }
    };
    Box tie;
    std::vector<Box> clips;
    explicit TieProfile(const fbx::Model& model):tie(model.require("Sleeper"),0) {
        const auto& parts=model.require("Clip");
        for(size_t i=0;i<parts.size();i+=36) clips.emplace_back(parts,i);
    }
};
inline const TieProfile& tieProfile() {
    static const TieProfile definition(fbx::asset("rail-station"));
    return definition;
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
    std::vector<std::vector<SwitchLeg>> switches(network.curves.size());
    for(const auto& turnout:network.turnouts) {
        SwitchLayout layout(turnout,network.curves);
        if(!layout.fitted) continue;
        for(auto& leg:layout.legs) {
            switches[leg.route].push_back(leg);
            checkRail(out,network.curves[leg.route],leg);
        }
#if !ENGINE_RAILWAY
        blades(out,network.curves,layout,0);
#endif
    }
    for(size_t id=0;id<network.curves.size();++id) {
        auto& curve=network.curves[id];
        if(curve.source.mode!=Mode::rail) continue;
        std::vector<double> knots;
        for(auto& station:curve.stations) knots.push_back(station.distance);
        for(auto& t:network.turnouts) if(t.through==id) knots.push_back(t.throughDistance);
        for(auto& leg:switches[id]) for(double run:{leg.heel,leg.wing,leg.nose,leg.nose+leg.taper})
            knots.push_back(std::clamp(leg.distance(run),0.,curve.length()));
        std::ranges::sort(knots);
        for(size_t i=1;i<knots.size();++i) {
            double from=knots[i-1],to=knots[i];
            if(to-from<1e-8) continue;
            int mask=3;
            for(auto& leg:switches[id]) {
                double mid=(from+to)*.5;
                if(leg.blade(mid) || leg.slot(mid)) mask&=~(1<<leg.face());
            }
            railSpans(curve,from,to,[&](double lo,double hi,RailRing a,RailRing b) {
                for(auto& leg:switches[id]) {
                    frog(a,leg,lo);
                    frog(b,leg,hi);
                }
                steel(out,id,a,b,mask);
            });
        }
        // Split the timber across its width to seat it on the actual
        // banked mesh at both rail seats and at the ends. Embedded bays
        // hide the sleeper and web below the common wearing surface.
        // Keep the 65 cm grid anchored to the source when a window moves.
        const auto& profile=tieProfile();
        const auto& shape=profile.tie;
        const double depth=shape.hi.z-shape.lo.z;
        const auto firstTie=std::ceil((curve.sourceOffset-shape.lo.x)/pitch-.5);
        for(double tie=firstTie;;++tie) {
            const double s=(tie+.5)*pitch-curve.sourceOffset;
            if(s+shape.hi.x>=curve.length()) break;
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
            double extent=std::min(shape.hi.y,at.halfWidth-.02);
            // Continue the host timber under both paths while the branch
            // has no separate tie. The widened formation limits its span.
            for(auto& leg:switches[id]) if(leg.run(s)>=0 && leg.run(s)<leg.nose+1)
                extent=std::min(at.halfWidth-.02,shape.hi.y+.49);
            constexpr double axis=(gauge+headWidth)*.5;
            if(extent<=axis) return {};
            const double offsets[]{-extent,-axis,0.,axis,extent};
            Vec seats[2][5];
            bool embedded=false;
            for(int r=0;r<2;++r) {
                const double distance=s+(r?shape.hi.x:shape.lo.x);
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
                    embedded|=contact->height+depth>p.z-.034;
                    seats[r][k]={p.x,p.y,contact->height+depth};
                }
            }
            if(embedded) continue;
            for(int k=0;k<4;++k) out.prism(Kind::timber,id,seats[0][k],seats[1][k],
                                         seats[1][k+1],seats[0][k+1],depth);
            for(const auto& clip:profile.clips) {
                auto corner=[&](double x,double y) {
                    const int k=y<0?1:3;
                    Vec seat=seats[0][k]+(seats[1][k]-seats[0][k])*((x-shape.lo.x)/(shape.hi.x-shape.lo.x));
                    return seat+cross(at.up,at.tangent)*(y-offsets[k])+Vec{0,0,clip.hi.z};
                };
                out.prism(Kind::clip,id,corner(clip.lo.x,clip.lo.y),corner(clip.hi.x,clip.lo.y),
                    corner(clip.hi.x,clip.hi.y),corner(clip.lo.x,clip.hi.y),clip.hi.z-clip.lo.z);
            }
        }
    }
    return out;
}
}

} // namespace SimulatorSandbox
