#include "world/route_contacts.hpp"
#include "world/route_spatial.hpp"
#include "world/route_spans.hpp"
#include <bit>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <unordered_map>

namespace SimulatorSandbox {

namespace world::routes {
namespace {
Section section(size_t route,size_t index,const Station& first,const Station& last,double height) {
    Section result{route,index,first,last,{},first.position,first.position};
    size_t i=0;
    for(const auto& frame:{first,last}) for(double up:{-height,height}) for(double side:{-1.,1.}) {
        const auto p=frame.edge(side)+frame.up*up;
        result.corners[i++]=p;
        result.low={std::min(result.low.x,p.x),std::min(result.low.y,p.y),std::min(result.low.z,p.z)};
        result.high={std::max(result.high.x,p.x),std::max(result.high.y,p.y),std::max(result.high.z,p.z)};
    }
    return result;
}

template<size_t N>
bool separates(const std::array<Vec,N>& a,const std::array<Vec,N>& b,Vec axis) {
    if(dot(axis,axis)==0) return false;
    double lo=0,hi=0;
    for(size_t i=1;i<N;++i) {
        const double t=dot(a[i]-a[0],axis);
        lo=std::min(lo,t);
        hi=std::max(hi,t);
    }
    bool below=true,above=true;
    for(auto p:b) {
        const double t=dot(p-a[0],axis);
        below&=t<lo;
        above&=t>hi;
        if(!below && !above) return false;
    }
    return true;
}

using Tet=std::array<Vec,4>;
bool overlap(const Tet& a,const Tet& b) {
    // All face normals and all pairs of edge directions.
    for(int i=0;i<4;++i) {
        const int j=(i+1)%4,k=(i+2)%4;
        if(separates(a,b,cross(a[j]-a[i],a[k]-a[i])) ||
           separates(a,b,cross(b[j]-b[i],b[k]-b[i]))) return false;
    }
    for(int i=0;i<4;++i) for(int j=0;j<i;++j)
        for(int k=0;k<4;++k) for(int l=0;l<k;++l)
            if(separates(a,b,cross(a[i]-a[j],b[k]-b[l]))) return false;
    return true;
}

bool contact(const Section& a,const Section& b) {
    if(a.low.x>b.high.x || a.low.y>b.high.y || a.low.z>b.high.z ||
       b.low.x>a.high.x || b.low.y>a.high.y || b.low.z>a.high.z) return false;
    for(auto p:{&a.first,&a.last,&b.first,&b.last})
        if(separates(a.corners,b.corners,p->up) || separates(a.corners,b.corners,p->tangent) ||
           separates(a.corners,b.corners,cross(p->up,p->tangent))) return false;
    // Use a consistent diagonal on each shared rectangular end. Twisted
    // side faces are piecewise linear, never inflated to an axis-aligned box.
    constexpr int ring[]={1,3,2,6,4,5,1};
    for(int i=0;i<6;++i) {
        const Tet u{a.corners[0],a.corners[ring[i]],a.corners[ring[i+1]],a.corners[7]};
        for(int j=0;j<6;++j) {
            const Tet v{b.corners[0],b.corners[ring[j]],b.corners[ring[j+1]],b.corners[7]};
            if(overlap(u,v)) return true;
        }
    }
    return false;
}

std::pair<double,double> closest(const Section& a,const Section& b) {
    const Vec u=a.last.position-a.first.position,v=b.last.position-b.first.position;
    const Vec w=a.first.position-b.first.position;
    const double uu=dot(u,u),uv=dot(u,v),vv=dot(v,v),uw=dot(u,w),vw=dot(v,w);
    // The squared cross product avoids subtracting two almost equal
    // products for shallow crossings. Only parallel lines lack a unique
    // closest pair on their infinite extensions.
    const auto normal=cross(u,v);
    const double det=dot(normal,normal);
    const auto clamp=[](double t){return std::clamp(t,0.,1.);};
    double x=det>0 ? clamp(dot(cross(v,w),normal)/det) : .5;
    const double y=vv>0 ? clamp((vw+uv*x)/vv) : 0.;
    x=uu>0 ? clamp((uv*y-uw)/uu) : 0.;
    return {std::lerp(a.first.distance,a.last.distance,x),std::lerp(b.first.distance,b.last.distance,y)};
}

// Wide ribbons can fold over their own inside edge. Prove that this is a
// single forward traversal by checking the whole intervening centreline.
// Comparing only endpoint tangents would discard a returning loop.
bool forwardBend(std::span<const Section> sections,const Contact& hit,bool closed) {
    size_t a=hit.a,b=hit.b;
    const auto first=a-sections[a].index;
    const auto end=sections.size();
    if(closed && hit.onB.distance-hit.onA.distance>sections.back().last.distance*.5)
        std::swap(a,b);
    auto axis=sections[b].last.position-sections[a].first.position;
    axis.z=0;
    for(size_t i=a;;i=i+1==end?first:i+1) {
        const auto& s=sections[i];
        if(dot(axis,s.last.position-s.first.position)<=0 ||
           dot(axis,s.first.tangent)<=0 || dot(axis,s.last.tangent)<=0) return false;
        if(i==b) return true;
    }
}

// A tightly spaced pair of cross-sections can reverse the inside edge
// when the curve turns faster than its width allows. Spread that heading
// change over the width of the ribbon. The source curve stays untouched.
std::vector<Station> sweepFrames(const Curve& c) {
    auto frames=c.stations;
    std::vector<double> weight(frames.size());
    const auto count=frames.size();
    if(count<2) return frames;
    const auto length=c.length();
    for(size_t j=1;j<count;++j) {
        const auto& a=c.stations[j-1];
        const auto& b=c.stations[j];
        const auto dir=b.position-a.position;
        if(dot(b.edge(1)-a.edge(1),dir)>0 && dot(b.edge(-1)-a.edge(-1),dir)>0) continue;
        const double reach=2*std::max(a.halfWidth,b.halfWidth);
        const auto mark=[&](double start,double end) {
            auto it=std::ranges::lower_bound(frames,start-reach,{},&Station::distance);
            for(;it!=frames.end() && it->distance<end+reach;++it) {
                const double d=std::max({0.,start-it->distance,it->distance-end});
                auto& w=weight[it-frames.begin()];
                w=std::max(w,1-d/reach);
            }
        };
        mark(a.distance,b.distance);
        if(c.closed && a.distance<reach) mark(a.distance+length,b.distance+length);
        if(c.closed && b.distance+reach>length) mark(a.distance-length,b.distance-length);
    }
    const auto centre=[&](double s) {
        if(c.closed && length>0) {
            s=std::fmod(s,length);
            if(s<0) s+=length;
        }
        auto it=std::ranges::lower_bound(c.stations,s,{},&Station::distance);
        if(it==c.stations.begin()) return it->position;
        if(it==c.stations.end()) return c.stations.back().position;
        const auto& a=it[-1];
        return a.position+(it->position-a.position)*((s-a.distance)/(it->distance-a.distance));
    };
    for(size_t i=0;i<count;++i) if(weight[i]>0) {
        auto& p=frames[i];
        const double reach=c.closed?std::min(length*.25,2*p.halfWidth):2*p.halfWidth;
        const auto chord=centre(p.distance+reach)-centre(p.distance-reach);
        const auto along=unit(chord-p.up*dot(chord,p.up),p.tangent);
        // A returning leg is a separate traversal. Do not swivel a
        // cross-section backwards across it.
        if(dot(along,p.tangent)>std::cos(.2))
            p.tangent=unit(p.tangent*(1-weight[i])+along*weight[i],p.tangent);
    }
    return frames;
}
}

std::vector<Section> extrude(std::span<const Curve> curves,double halfHeight) {
    std::vector<Section> sections;
    if(!(halfHeight>0 && std::isfinite(halfHeight))) return {};
    for(size_t k=0;k<curves.size();++k) {
        const auto& c=curves[k];
        const size_t first=sections.size();
        const auto frames=sweepFrames(c);
        constexpr double maxLength=4., maxError=.01;
        // Bound deviations on both edges and at all four corners, without
        // subdividing a short interval merely because its heading changes.
        auto fits=[&](size_t start,size_t end) {
            const auto& a=frames[start];
            const auto& b=frames[end];
            const auto span=b.distance-a.distance;
            if(span<=0 || span>maxLength || b.role!=a.role || b.halfWidth!=a.halfWidth) return false;
            for(size_t j=start+1;j<end;++j) {
                const auto& p=frames[j];
                if(p.role!=a.role || p.halfWidth!=a.halfWidth) return false;
                const auto t=(p.distance-a.distance)/span;
                for(double side:{-1.,1.}) for(double up:{-halfHeight,halfHeight}) {
                    const auto from=a.edge(side)+a.up*up,to=b.edge(side)+b.up*up;
                    const auto d=p.edge(side)+p.up*up-(from+(to-from)*t);
                    if(dot(d,d)>maxError*maxError) return false;
                }
            }
            return true;
        };
        for(size_t i=1;i<frames.size();++i) {
            const auto start=i-1;
            const auto& a=frames[start];
            while(i+1<frames.size() && i-start<32 && fits(start,i+1)) ++i;
            const auto& b=frames[i];
            const auto pieces=std::clamp(std::ceil((b.distance-a.distance)/maxLength),1.,256.);
            const int count=int(std::bit_ceil(unsigned(pieces)));
            auto from=a;
            for(int j=1;j<=count;++j) {
                const auto to=j==count?b:c.at(std::lerp(a.distance,b.distance,double(j)/count));
                sections.push_back(section(k,sections.size()-first,from,to,halfHeight));
                from=to;
            }
        }
    }
    return sections;
}

std::vector<Contact> intersections(std::span<const Curve> curves,std::span<const Section> sections) {
    // Keep only indices while discovering contacts. Each full hit contains
    // two frames, so allocate their storage once the exact count is known.
    std::vector<std::pair<size_t,size_t>> pairs;
    // Visit cells in the original row order and sections in input order.
    // Only the first shared cell owns a pair, even for wide banked ribbons.
    struct Entry {size_t id; int left,bottom;};
    std::unordered_map<std::uint64_t,std::vector<Entry>> bins;
    bins.reserve(sections.size()/4);
    const auto bin=[](double value){return int(std::floor(value/12));};
    for(size_t first=0,end=0;first<sections.size();first=end) {
        const auto k=sections[first].curve;
        const auto& c=curves[k];
        while(end<sections.size() && sections[end].curve==k) ++end;
        for(size_t j=first;j<end;++j) {
            const auto& b=sections[j];
            const int x0=bin(b.low.x),y0=bin(b.low.y),x1=bin(b.high.x),y1=bin(b.high.y);
            for(int y=y0;y<=y1;++y) for(int x=x0;x<=x1;++x) {
                auto& cell=bins[routeCellKey(x,y)];
                for(const auto& [i,left,bottom]:cell) {
                    if(x!=std::max(x0,left) || y!=std::max(y0,bottom)) continue;
                    const auto& a=sections[i];
                    if(a.curve==k && (i+1==j || (c.closed && i==first && j+1==end))) continue;
                    if(contact(a,b)) pairs.emplace_back(i,j);
                }
                cell.push_back({j,x0,y0});
            }
        }
    }
    std::vector<Contact> result;
    result.reserve(pairs.size());
    for(const auto& [i,j]:pairs) {
        const auto& a=sections[i];
        const auto& b=sections[j];
        const auto [s,t]=closest(a,b);
        auto& hit=result.emplace_back(i,j,curves[a.curve].at(s),curves[b.curve].at(t));
        hit.fold=a.curve==b.curve && forwardBend(sections,hit,curves[b.curve].closed);
    }
    return result;
}

Sweep detect(std::span<const Curve> curves,double halfHeight) {
    Sweep result{halfHeight,extrude(curves,halfHeight),{}};
    result.hits=intersections(curves,result.sections);
    return result;
}

std::vector<Group> group(const Sweep& sweep,bool includeFolds) {
    // A connected patch in the two traversals' section indices is one
    // contact event. Keep disjoint returns of a loop in separate patches.
    const auto& hits=sweep.hits;
    std::map<std::pair<size_t,size_t>,size_t> at;
    for(size_t i=0;i<hits.size();++i) at.emplace(std::pair{hits[i].a,hits[i].b},i);
    std::vector<Group> groups;
    std::vector<bool> used(hits.size());
    for(size_t seed=0;seed<hits.size();++seed) {
        if(used[seed] || (hits[seed].fold && !includeFolds)) continue;
        used[seed]=true;
        auto& g=groups.emplace_back();
        g.a=sweep.sections[hits[seed].a].curve;
        g.b=sweep.sections[hits[seed].b].curve;
        g.hits.push_back(seed);
        double best=std::numeric_limits<double>::infinity();
        double begin=best,end=-best,b0=0,b1=0;
        bool crossing=false;
        for(size_t it=0;it<g.hits.size();++it) {
            const auto& hit=hits[g.hits[it]];
            const auto& a=sweep.sections[hit.a];
            const auto& b=sweep.sections[hit.b];
            for(int i=-1;i<=1;++i) for(int j=-1;j<=1;++j) {
                auto k=at.find({hit.a+i,hit.b+j});
                if(k==at.end() || used[k->second] || hits[k->second].fold!=hit.fold ||
                   sweep.sections[k->first.first].curve!=g.a ||
                   sweep.sections[k->first.second].curve!=g.b) continue;
                g.hits.push_back(k->second);
                used[k->second]=true;
            }
            const auto delta=hit.onB.position-hit.onA.position;
            if(length(delta)<best) {
                best=length(delta);
                g.closest=g.hits[it];
            }
            // A transversal meeting has one crossing position, even
            // when the swept widths produce many pairs of section hits.
            // This distinguishes a crossing from consecutive side-by-side
            // contacts without imposing an angle or lateral tolerance.
            auto u=a.last.position-a.first.position;
            auto v=b.last.position-b.first.position;
            u.z=v.z=0;
            if(cross(u,v).z!=0) {
                auto straddles=[](const Section& x,const Section& y) {
                    const auto from=x.first.position.xy(),to=x.last.position.xy();
                    const auto s=orient(from,to,y.first.position.xy());
                    const auto t=orient(from,to,y.last.position.xy());
                    return std::min(s,t)<=0 && std::max(s,t)>=0;
                };
                if(straddles(a,b) && straddles(b,a)) crossing=true;
            }
            // Project both sections onto their common direction in plan.
            // Swapping the two ways or reversing either input must describe
            // the same interval. Keep the actual 3D stations on each way.
            const double direction=dot(u,v);
            if(direction==0) continue;
            const auto axis=u*(1/length(u))+v*(std::copysign(1.,direction)/length(v));
            const auto w=b.first.position-a.first.position;
            const double du=dot(u,axis),dv=dot(v,axis),offset=dot(w,axis);
            const double lo=std::max(0.,std::min(offset,offset+dv));
            const double hi=std::min(du,std::max(offset,offset+dv));
            if(lo>=hi) continue;
            const auto aAt=[&](double x){return std::lerp(a.first.distance,a.last.distance,x/du);};
            const auto bAt=[&](double x){return std::lerp(b.first.distance,b.last.distance,(x-offset)/dv);};
            if(aAt(lo)<begin) {begin=aAt(lo); b0=bAt(lo);}
            if(aAt(hi)>end) {end=aAt(hi); b1=bAt(hi);}
        }
        const auto& nearest=hits[g.closest];
        g.shared=!crossing && begin<end && b0!=b1;
        if(g.shared) { g.fromA=begin; g.toA=end; g.fromB=b0; g.toB=b1; }
        else {
            g.fromA=g.toA=nearest.onA.distance;
            g.fromB=g.toB=nearest.onB.distance;
        }
    }
    return groups;
}

namespace {
// Preserve the traversal and source parameters. A steep height blend can
// project the normal below the horizon, and sub-ulp moves can leave two
// stations at the same accumulated distance. Neither invalidates a way.
void repairFrames(Curve& curve,const char* stage) {
    auto& stations=curve.stations;
    bool remeasure=false;
    for(size_t i=0;i<stations.size();++i) {
        auto& p=stations[i];
        const bool position=!std::isfinite(length(p.position));
        const bool width=!(p.halfWidth>0 && std::isfinite(p.halfWidth));
        const bool distance=!std::isfinite(p.distance) ||
            (i?p.distance<=stations[i-1].distance:p.distance!=0);
        const bool frame=!(std::abs(length(p.tangent)-1)<1e-6 && std::abs(length(p.up)-1)<1e-6 &&
                           std::abs(dot(p.tangent,p.up))<1e-6 && p.up.z>1e-5);
        if((position || width || distance || frame) && std::getenv("ENGINE_TEST_ROUTE_TRACE"))
            std::fprintf(stderr,"[route-repair] %s source=%llu station=%zu distance=%d frame=%d width=%d position=%d upZ=%.9g\n",
                         stage,static_cast<unsigned long long>(curve.source.id.value_or(0)),i,
                         int(distance),int(frame),int(width),int(position),p.up.z);
        if(position) {
            // Recover only missing coordinates, keeping the plan position
            // when the elevation calculation alone lost precision.
            size_t left=i,right=i;
            while(left && !std::isfinite(length(stations[left].position))) --left;
            while(right+1<stations.size() && !std::isfinite(length(stations[right].position))) ++right;
            const auto a=stations[left].position,b=stations[right].position;
            const auto recover=[&](double x,double a,double b) {
                if(std::isfinite(x)) return x;
                if(std::isfinite(a) && std::isfinite(b)) return std::lerp(a,b,double(i-left)/(right-left));
                return std::isfinite(a)?a:std::isfinite(b)?b:0.;
            };
            p.position={recover(p.position.x,a.x,b.x),recover(p.position.y,a.y,b.y),recover(p.position.z,a.z,b.z)};
        }
        if(width) p.halfWidth=Settings{}.profile(curve.source).width*.5;
        remeasure|=distance || position;
        if(remeasure) {
            if(!i) p.distance=0;
            else {
                const auto& prev=stations[i-1];
                p.distance=prev.distance+length(p.position-prev.position);
                if(!(p.distance>prev.distance))
                    p.distance=std::nextafter(prev.distance,std::numeric_limits<double>::infinity());
            }
        }
        if(!frame && !position) continue;
        const auto before=i?i-1:curve.closed?stations.size()-2:0;
        const auto after=i+1<stations.size()?i+1:curve.closed?1:i;
        auto tangent=unit(p.tangent);
        if(!(std::hypot(tangent.x,tangent.y)>1e-5)) {
            tangent=unit(stations[after].position-stations[before].position);
            if(!(std::hypot(tangent.x,tangent.y)>1e-5))
                tangent=unit({stations[before].tangent.x,stations[before].tangent.y,0},{1,0,0});
        }
        const Vec side=unit(cross({0,0,1},tangent));
        const Vec level=cross(tangent,side);
        const Vec up=unit(cross(tangent,cross(p.up,tangent)),level);
        p.tangent=tangent;
        p.up=up.z>1e-5?up:level;
    }
}

struct Tie {
    size_t route;
    double distance;
    Station frame;
    size_t parent;
    bool shared=false,runEnd=false;
};
struct LiftNode {
    size_t component=SIZE_MAX;
    bool locked=false;
    double lift=0;
};
void applyTargets(Curve& curve,std::span<const Target> constraints,double reach,double roadGrade,
                  const std::vector<Run>& runs,std::vector<LiftNode>& nodes) {
    if(constraints.empty()) return;
    const auto total=curve.length();
    auto interior=[&](double s) {
        return std::ranges::any_of(runs,[&](auto r){return s>r.first+1e-8 && s<r.second-1e-8;});
    };
    struct Blend : Target { double before,after; };
    std::vector<Blend> targets;
    targets.reserve(constraints.size());
    std::vector<double> knots;
    for(const auto& p:curve.stations) knots.push_back(p.distance);
    double search=reach;
    for(const auto& t:constraints) {
        Blend blend{t,reach,reach};
        // Only the ground road needs a new ramp. Size each side from
        // the final shared plane, keeping the configured reach as a minimum.
        if(t.bridgeApproach && !interior(t.s)) {
            const auto pos=curve.at(t.s).position;
            const double rise=(t.offset-dot(t.normal,pos))/t.normal.z;
            if(rise>1e-8) {
                if(curve.closed) {
                    // Limit extra reach to half a lap across the seam.
                    blend.before=blend.after=std::max(reach,std::min(total*.5,1.5*rise/roadGrade));
                } else {
                    blend.before=std::max(reach,t.s-approachFoot(curve,t.s,-1,pos.z+rise,reach,roadGrade));
                    blend.after=std::max(reach,approachFoot(curve,t.s,1,pos.z+rise,reach,roadGrade)-t.s);
                }
                search=std::max({search,blend.before,blend.after});
            }
        }
        targets.push_back(blend);
        if(curve.closed) {
            if(t.s<=blend.before) {auto copy=blend; copy.s+=total; targets.push_back(copy);}
            if(t.s>=total-blend.after) {auto copy=blend; copy.s-=total; targets.push_back(copy);}
        }
    }
    std::ranges::sort(targets,{},&Target::s);
    for(const auto& t:targets) {
        if(t.s>=0 && t.s<=total) knots.push_back(t.s);
        if(interior(t.s)) continue;
        for(double run:{-t.before,t.after}) {
            // Keep short ramps visible even between existing stations.
            const int steps=t.bridgeApproach ? 4 : 1;
            for(int i=1;i<=steps;++i) {
                const double s=t.s+run*i/steps;
                if(s>=0 && s<=total && !interior(s)) knots.push_back(s);
            }
        }
    }
    std::ranges::sort(knots);
    std::vector<Station> fitted;
    std::vector<double> original;
    for(auto s:knots) {
        if(!original.empty() && s-original.back()<1e-8) continue;
        original.push_back(s);
        auto p=curve.at(s);
        auto& node=nodes.emplace_back();
        const auto source=p;
        const auto first=std::ranges::lower_bound(targets,s-search,{},&Target::s);
        // An inverse-square partition with a compact cubic kernel keeps
        // all neighbouring constraints while interpolating each exactly.
        double weights=1,z=source.position.z,dz=source.tangent.z,dWeight=0;
        bool fixed=false;
        Vec n=source.up;
        for(auto hit=first;hit!=targets.end() && hit->s<=s+search;++hit) {
            const double radius=s<hit->s ? hit->before : hit->after;
            const double t=std::abs(hit->s-s)/radius;
            if(t>=1) continue;
            if(t>=1e-9 && interior(hit->s)) continue;
            const auto up=hit->normal;
            const double planeZ=(hit->offset-up.x*p.position.x-up.y*p.position.y)/up.z;
            if(t<1e-9) {
                n=up;
                z=planeZ;
                weights=1;
                fixed=true;
                node.component=hit->component;
                node.locked=hit->locked;
                break;
            }
            const double alpha=(1-t)*(1-t)*(1+2*t);
            const double weight=alpha/(t*t*(3-2*t));
            const double derivative=(s<hit->s ? 1 : -1)*6*t*(1-t)*(1+weight)*(1+weight)/radius;
            const double grade=-(up.x*source.tangent.x+up.y*source.tangent.y)/up.z;
            dz+=weight*grade+derivative*planeZ;
            dWeight+=derivative;
            n=n+up*weight;
            weights+=weight;
            z+=weight*planeZ;
        }
        if(fixed || weights!=1) {
            p.position.z=z/weights;
            p.up=unit(n);
            const Vec d{source.tangent.x,source.tangent.y,0};
            const double grade=fixed ? -dot(p.up,d)/p.up.z : (dz-p.position.z*dWeight)/weights;
            p.tangent=unit({d.x,d.y,grade});
            p.up=unit(p.up-p.tangent*dot(p.up,p.tangent));
        }
        p.distance=fitted.empty()?0:fitted.back().distance+length(p.position-fitted.back().position);
        fitted.push_back(p);
    }
    curve.stations=std::move(fitted);
    repairFrames(curve,"transition");
}
}

JunctionFrames junctionFrames(std::span<const Curve> curves,std::span<const Group> groups) {
    struct Link {size_t other; double from,to,start,end;};
    std::vector<std::vector<Link>> links(curves.size());
    std::vector<Tie> ties;
    std::vector<std::vector<Run>> runs(curves.size());
    std::map<std::pair<size_t,long long>,size_t> indices;
    auto knot=[&](size_t k,double distance) {
        const auto& c=curves[k];
        if(c.closed && std::abs(distance-c.length())<1e-7) distance=0;
        const auto key=std::pair{k,std::llround(distance*1e7)};
        auto [it,inserted]=indices.try_emplace(key,ties.size());
        if(inserted) ties.push_back({k,distance,c.at(distance),ties.size()});
        return it->second;
    };
    const auto root=[&](size_t i) {
        while(ties[i].parent!=i) i=ties[i].parent;
        return i;
    };
    for(const auto& g:groups) {
        const auto add=[&](double t) {
            const auto i=knot(g.a,std::lerp(g.fromA,g.toA,t));
            const auto j=knot(g.b,std::lerp(g.fromB,g.toB,t));
            ties[root(i)].parent=root(j);
            if(g.shared) {
                ties[i].shared=ties[j].shared=true;
                if(t==0 || t==1) ties[i].runEnd=ties[j].runEnd=true;
            }
        };
        add(0);
        if(!g.shared) continue;
        links[g.a].push_back({g.b,g.fromA,g.toA,g.fromB,g.toB});
        links[g.b].push_back({g.a,g.fromB,g.toB,g.fromA,g.toA});
        // Only a second rail can constrain a rail. A road continuing
        // alongside it must not suppress the rail's transition at the end.
        const bool railA=curves[g.a].source.mode==Mode::rail;
        const bool railB=curves[g.b].source.mode==Mode::rail;
        if(!railA || railB) runs[g.a].push_back(std::minmax(g.fromA,g.toA));
        if(!railB || railA) runs[g.b].push_back(std::minmax(g.fromB,g.toB));
        add(1);
        // Bind every original station on either traversal to the other.
        // A Hermite crest can sit between two equal-height stations.
        // Sample it on both lanes when the midpoint departs from the
        // linear grade by at least 1 mm. Straight grades need no new knots.
        const auto sample=[&](size_t curve,double from,double to) {
            const auto& list=curves[curve].stations;
            const auto [lo,hi]=std::minmax(from,to);
            auto i=std::ranges::upper_bound(list,lo,{},&Station::distance);
            for(;i!=list.end() && i[-1].distance<hi;++i) {
                const auto& prev=i[-1];
                const double ds=i->distance-prev.distance;
                if(std::abs(prev.tangent.z-i->tangent.z)*ds/8>=.001) {
                    const double mid=.5*(std::max(lo,prev.distance)+std::min(hi,i->distance));
                    add((mid-from)/(to-from));
                }
                if(i->distance<hi) add((i->distance-from)/(to-from));
            }
        };
        sample(g.a,g.fromA,g.toA);
        sample(g.b,g.fromB,g.toB);
    }
    std::map<size_t,std::vector<size_t>> components;
    for(size_t i=0;i<ties.size();++i) components[root(i)].push_back(i);
    JunctionFrames result{{},std::move(runs)};
    std::vector<size_t> seen(curves.size(),SIZE_MAX);
    const auto original=ties.size();
    for(auto& [key,items]:components) {
        // A station introduced by one pair may lie between the other
        // pair's samples. Follow confirmed overlaps at this station,
        // visiting each lane once even if the overlap graph has cycles.
        const auto rail=[&](size_t i){return curves[ties[i].route].source.mode==Mode::rail;};
        // A sample reached through a road cannot move a through rail.
        const auto railCount=std::ranges::count_if(items,rail);
        for(auto id:items) seen[ties[id].route]=key;
        for(size_t j=0;j<items.size();++j) {
            const auto id=items[j];
            if(!ties[id].shared) continue;
            const double s=ties[id].distance;
            for(const auto& link:links[ties[id].route]) {
                if(seen[link.other]==key || s<std::min(link.from,link.to) ||
                   s>std::max(link.from,link.to) || link.to==link.from) continue;
                const double t=(s-link.from)/(link.to-link.from);
                const double d=std::lerp(link.start,link.end,t);
                seen[link.other]=key;
                items.push_back(ties.size());
                ties.push_back({link.other,d,curves[link.other].at(d),key,true});
            }
        }
        const bool priority=std::ranges::any_of(items,rail);
        const bool elevated=std::ranges::any_of(items,[&](size_t i){
            return ties[i].frame.role!=Role::ground;
        });
        Vec sum{};
        for(auto i:items) if(!priority || rail(i)) sum=sum+ties[i].frame.up;
        // Interpolated contact stations can land on a vertical tangent.
        // Keep the tie and use a level plane when its slope is undefined.
        const auto averaged=unit(sum);
        const auto n=averaged.z>1e-5?averaged:Vec{0,0,1};
        for(auto i:items) {
            const auto& t=ties[i];
            // Extra samples vote on the plane without inserting a
            // duplicate knot or authorizing another route connection.
            const bool fixed=i>=original || (rail(i) && railCount==1);
            result.frames.push_back({t.route,key,t.distance,t.frame.position,n,priority,rail(i),fixed,
                                     t.shared,t.runEnd,elevated && !rail(i) && t.frame.role==Role::ground});
        }
        ties.resize(original);
    }
    return result;
}

Targets junctionHeights(const JunctionFrames& junction) {
    std::vector<double> offsets(junction.frames.size(),-std::numeric_limits<double>::infinity());
    for(const auto& t:junction.frames) if(!t.priority || t.rail)
        offsets[t.component]=std::max(offsets[t.component],dot(t.normal,t.position));
    Targets targets(junction.runs.size());
    for(const auto& t:junction.frames) if(!t.fixed)
        targets[t.route].push_back({t.distance,t.normal,offsets[t.component],t.component,t.priority,t.bridgeApproach});
    return targets;
}

// A continuing pair still has exact constraints just beyond the end of
// a third lane. Carry the ending plane into those samples over the same
// cubic transition as an isolated approach. Shift each plane as a unit.
static void easeSharedEnds(const JunctionFrames& junction,Targets& targets,double reach) {
    struct Plane {
        const Target* target=nullptr;
        unsigned rails=0,roads=0;
        double distance=std::numeric_limits<double>::infinity(),shift=0;
    };
    std::vector<Plane> planes(junction.frames.size());
    for(const auto& row:targets) for(const auto& t:row) planes[t.component].target=&t;
    std::vector<std::vector<const FrameConstraint*>> ends(targets.size());
    for(const auto& f:junction.frames) {
        auto& p=planes[f.component];
        if(f.rail) ++p.rails;
        else ++p.roads;
        if(f.runEnd && !f.fixed) ends[f.route].push_back(&f);
    }
    for(const auto& f:junction.frames) {
        if(!f.shared) continue;
        auto& p=planes[f.component];
        if(!p.target) continue;
        for(const auto* end:ends[f.route]) {
            const auto& q=planes[end->component];
            // A rail plane takes priority. Among road-only samples,
            // ease back from the wider overlap without lowering a lane.
            const bool moreRoads=!p.rails && !q.rails && q.roads>p.roads;
            if(!q.target || (q.rails<=p.rails && !moreRoads)) continue;
            const double d=std::abs(f.distance-end->distance);
            if(d>=reach || d>p.distance) continue;
            const auto lift=[&](const Target& t){
                return (t.offset-dot(t.normal,f.position))/t.normal.z;
            };
            const double delta=lift(*q.target)-lift(*p.target);
            if(!q.rails && delta<=0) continue;
            const double u=d/reach;
            const double shift=delta*f.normal.z*(1-u)*(1-u)*(1+2*u);
            if(d==p.distance && shift<p.shift) continue;
            p.shift=shift;
            p.distance=d;
        }
    }
    for(auto& row:targets) for(auto& t:row) t.offset+=planes[t.component].shift;
}

static void fitPlanes(std::span<Curve> curves,const JunctionFrames& junction,Targets constraints,
                      double reach,const Ground* ground,double roadGrade) {
    const auto& runs=junction.runs;
    easeSharedEnds(junction,constraints,reach);
    // Record the actual fitted knot for each shared plane. Its distance
    // can differ from the source station once a grade has changed.
    std::vector<std::vector<LiftNode>> nodes(curves.size());
    std::vector<double> common(junction.frames.size());
    const auto spread=[&](const Curve& curve,size_t k,double rise,auto apply) {
        const auto& stations=curve.stations;
        const double s=stations[k].distance;
        const auto visit=[&](double centre) {
            const Penetration correction{centre,rise,{}};
            auto j=std::ranges::lower_bound(stations,centre-reach,{},&Station::distance);
            for(;j!=stations.end() && j->distance<centre+reach;++j)
                apply(size_t(j-stations.begin()),correction.liftAt(j->distance,reach));
        };
        visit(s);
        if(curve.closed) {
            if(s<reach) visit(s+curve.length());
            if(s>curve.length()-reach) visit(s-curve.length());
        }
    };
    for(size_t i=0;i<curves.size();++i) {
        auto& curve=curves[i];
        auto& row=nodes[i];
        applyTargets(curve,constraints[i],reach,roadGrade,runs[i],row);
        if(!ground) continue;
        const auto check=inspect(curve,*ground);
        if(check.clips.empty()) continue;
        const auto& stations=curve.stations;
        // A turnout or an isolated approach can have no plane targets.
        // Its stations are still free to take the measured lift.
        if(row.empty()) row.resize(stations.size());
        // A clipped facet at fraction t gains (1-t)*dz0 + t*dz1.
        // Project each deficit directly onto its movable cross sections.
        // With two free ends the squared weights sum to at least 1/2.
        for(auto& hit:check.clips) {
            auto next=std::ranges::lower_bound(stations,hit.station,{},&Station::distance);
            const size_t b=std::clamp<size_t>(next-stations.begin(),1,row.size()-1),a=b-1;
            const double t=std::clamp((hit.station-stations[a].distance)/
                (stations[b].distance-stations[a].distance),0.,1.);
            const double x=1-t,y=t;
            const double deficit=hit.depth+1e-8;
            // Near a fixed railway contact the free endpoint has almost
            // no influence. Dividing by that weight turns millimetres
            // into kilometres. Lift the free guide by the measured depth
            // and let the pavement clear the exposed margin at the pin.
            if(row[a].locked || row[b].locked) {
                if(!row[a].locked && x>0) row[a].lift=std::max(row[a].lift,deficit);
                if(!row[b].locked && y>0) row[b].lift=std::max(row[b].lift,deficit);
                continue;
            }
            const double scale=deficit/(x*x+y*y);
            row[a].lift=std::max(row[a].lift,x*scale);
            row[b].lift=std::max(row[b].lift,y*scale);
        }
        // Carry the correction across a road junction as one plane.
        // Rail-priority ties retain their prescribed height.
        for(size_t k=0;k<row.size();++k) if(row[k].lift>0)
            spread(curve,k,row[k].lift,[&](size_t j,double lift) {
                const auto& node=row[j];
                if(node.component!=SIZE_MAX && !node.locked)
                    common[node.component]=std::max(common[node.component],lift);
            });
    }
    if(!ground) return;
    for(size_t i=0;i<curves.size();++i) {
        auto& curve=curves[i];
        auto& row=nodes[i];
        if(row.empty()) continue;
        std::vector<double> dz(row.size());
        for(size_t k=0;k<row.size();++k) {
            const auto& node=row[k];
            const double rise=node.component==SIZE_MAX?node.lift:common[node.component];
            if(!(rise>0)) continue;
            if(node.component!=SIZE_MAX) dz[k]=rise;
            spread(curve,k,rise,[&](size_t j,double lift) {
                if(row[j].component==SIZE_MAX) dz[j]=std::max(dz[j],lift);
            });
        }
        if(curve.closed) dz.front()=dz.back()=std::max(dz.front(),dz.back());
        std::vector<unsigned char> fixed(row.size());
        for(size_t k=0;k<row.size();++k) fixed[k]=row[k].component!=SIZE_MAX;
        raiseStations(curve,dz,fixed);
        repairFrames(curve,"lift");
    }
}

bool reconcile(std::span<Curve> curves,std::span<const Group> groups,double reach) {
    if(!(reach>0 && std::isfinite(reach))) return false;
    auto frames=junctionFrames(curves,groups);
    fitPlanes(curves,frames,junctionHeights(frames),reach,nullptr,Parameters{}.roadSlope/100);
    return true;
}

namespace {
void fitBranchEnd(Curve& curve,bool start,const Station& target,double run) {
    const double foot=start ? run : curve.length()-run;
    const Station a=start ? target : curve.at(foot);
    const Station b=start ? curve.at(foot) : target;
    const auto delta=b.position-a.position;
    const double scale=length(delta);
    const auto u=a.tangent*scale,v=b.tangent*scale;
    for(auto& p:curve.stations) {
        const double t=start ? p.distance/run : (p.distance-foot)/run;
        if(t<0 || t>1+1e-9) continue;
        const double w=std::clamp(t,0.,1.);
        p.position=a.position+delta*(w*w*(3-2*w))+u*(w*(1-w)*(1-w))-v*(w*w*(1-w));
        p.tangent=unit(delta*(6*w*(1-w))+u*((1-w)*(1-3*w))+v*(w*(3*w-2)),p.tangent);
        const Vec n=a.up*(1-w)+b.up*w;
        p.up=unit(n-p.tangent*dot(n,p.tangent));
    }
    auto& tip=start ? curve.stations.front() : curve.stations.back();
    tip.position=target.position;
    tip.tangent=target.tangent;
    tip.up=target.up;
    for(size_t j=1;j<curve.stations.size();++j) {
        auto& p=curve.stations[j];
        const auto& prev=curve.stations[j-1];
        p.distance=prev.distance+length(p.position-prev.position);
    }
    repairFrames(curve,"turnout");
}
}

std::vector<Turnout> fitTurnouts(std::span<Curve> curves,const Sweep& tested,std::span<const Group> groups,
                                 double reach) {
    std::vector<Turnout> result;
    if(!(reach>0)) return result;
    struct Candidate { Turnout turnout; Station target; double gap; };
    std::map<std::pair<size_t,bool>,Candidate> best;
    for(const auto& g:groups) {
        if(g.a==g.b || curves[g.a].source.mode!=Mode::rail ||
           curves[g.b].source.mode!=Mode::rail) continue;
        const auto& hit=tested.hits[g.closest];
        const auto consider=[&](size_t k,size_t host,const Station& branch,const Station& through) {
            const auto& c=curves[k];
            const bool start=branch.distance==0;
            const auto& end=start ? c.stations.front() : c.stations.back();
            if(c.closed || branch.distance!=end.distance ||
               (!curves[host].closed && (through.distance==0 ||
                through.distance==curves[host].length()))) return;
            if(g.shared && cross(end.tangent,through.tangent).z==0) return;
            // A nearby endpoint only qualifies when its own final swept
            // section is in this connected patch of confirmed hits.
            if(!std::ranges::any_of(g.hits,[&](size_t id) {
                const auto& pair=tested.hits[id];
                const auto& sec=tested.sections[k==g.a ? pair.a : pair.b];
                return start ? sec.index==0 : sec.last.distance==c.length();
            })) return;
            auto target=through;
            if(dot(target.tangent,end.tangent)<0) target.tangent=target.tangent*(-1);
            const double gap=length(end.position-target.position);
            const auto key=std::pair{k,start};
            const auto existing=best.find(key);
            if(existing==best.end() || existing->second.gap>gap)
                best[key]={{k,host,start,through.distance},target,gap};
        };
        consider(g.a,g.b,hit.onA,hit.onB);
        consider(g.b,g.a,hit.onB,hit.onA);
    }
    for(const auto& [key,match]:best) {
        const auto [k,start]=key;
        auto& curve=curves[k];
        // A short, oblique entry can fold the inside edge back across
        // itself. At the tangent-matched end the cubic's curvature is
        // approximately 4 sin(angle) / run. Leave room for the full
        // banked half-width, keeping the height blend reach independent.
        const auto& original=start?curve.stations.front():curve.stations.back();
        const double bend=length(cross(original.tangent,match.target.tangent));
        const double entry=6*original.halfWidth*bend+2*match.gap;
        const double run=std::min(std::max(reach,entry),curve.length()*(best.contains({k,!start}) ? .5 : 1.));
        if(run<1e-6) continue;
        fitBranchEnd(curve,start,match.target,run);
        result.push_back(match.turnout);
    }
    return result;
}

namespace {
std::optional<Failure> checkGround(const Curve& curve,const Ground& ground) {
    const auto clearance=inspect(curve,ground);
    if(!clearance.covered)
        return Failure{curve.source.id,curve.stations.front().position,"missing ground coverage"};
    // A guide is not the finished pavement. Retain the location for
    // tracing without turning any magnitude of deficit into a veto.
    if(!clearance.clips.empty() && std::getenv("ENGINE_TEST_ROUTE_TRACE")) {
        const auto& worst=*std::ranges::max_element(clearance.clips,{},&Penetration::depth);
        std::fprintf(stderr,"Approach clearance at %.6f %.6f depth %.9g m\n",
                     worst.witness.x,worst.witness.y,worst.depth);
    }
    return {};
}

bool corresponds(const Group& old,const Sweep& before,const Group& now,const Sweep& after) {
    if(old.a!=now.a || old.b!=now.b) return false;
    const auto extent=[](const Group& group,const Sweep& sweep,bool second) {
        double lo=std::numeric_limits<double>::infinity(),hi=-lo;
        for(auto id:group.hits) {
            const auto& hit=sweep.hits[id];
            const auto& section=sweep.sections[second ? hit.b : hit.a];
            lo=std::min(lo,section.first.sourceParameter);
            hi=std::max(hi,section.last.sourceParameter);
        }
        return std::pair{lo,hi};
    };
    for(bool second:{false,true}) {
        const auto [a,b]=extent(old,before,second);
        const auto [x,y]=extent(now,after,second);
        if(b<x || y<a) return false;
    }
    return true;
}

// Fitting changes arc lengths, banks and section boundaries. One patch
// can split, merge with a neighbour, cross the shared-run threshold or
// disappear altogether. Match by the two source intervals, without
// requiring a bijection. Only the original sweep can authorize a join.
std::vector<Group> fittedGroups(const Sweep& tested,std::span<const Group> original,Sweep& fitted) {
    auto events=group(fitted);
    std::vector<bool> remove;
    std::erase_if(events,[&](const Group& event) {
        if(std::ranges::any_of(original,[&](const Group& g) {
            return corresponds(g,tested,event,fitted);
        })) return false;
        // A newly grazing overpass must not become a junction. Filtering
        // graph events alone would still let the outline union join it.
        if(remove.empty()) remove.resize(fitted.hits.size());
        for(auto id:event.hits) remove[id]=true;
        return true;
    });
    if(remove.empty()) return events;
    // Fitting can bring two more strips into contact inside the same
    // junction. They already belong to one local patch via other hits.
    // Retain their physical overlap for the outline without creating a
    // new route event. Never follow a curve to a distant junction here.
    std::vector<size_t> parent(fitted.sections.size());
    for(size_t i=0;i<parent.size();++i) parent[i]=i;
    const auto root=[&](size_t i) {
        while(parent[i]!=i) i=parent[i]=parent[parent[i]];
        return i;
    };
    for(size_t i=0;i<remove.size();++i) if(!remove[i]) {
        const auto& h=fitted.hits[i];
        parent[root(h.a)]=root(h.b);
    }
    for(size_t i=0;i<remove.size();++i) if(remove[i]) {
        const auto& h=fitted.hits[i];
        if(root(h.a)==root(h.b)) remove[i]=false;
    }
    // Keep local folds for pavement coverage. Remap all indices into
    // the compacted sweep, leaving the F8 diagnostic sweep untouched.
    std::vector<size_t> index(remove.size());
    size_t dst=0;
    for(size_t src=0;src<remove.size();++src) if(!remove[src]) {
        index[src]=dst;
        if(dst!=src) fitted.hits[dst]=fitted.hits[src];
        ++dst;
    }
    fitted.hits.resize(dst);
    for(auto& g:events) {
        g.closest=index[g.closest];
        for(auto& id:g.hits) id=index[id];
    }
    return events;
}
}

Resolution resolve(std::span<const Curve> input,const Ground& ground,double halfHeight,double reach,StageCounts* counts) {
    return transitions(prepareContacts(input,ground,halfHeight),ground,reach,counts);
}

ContactPlan prepareContacts(std::span<const Curve> input,const Ground& ground,double halfHeight,
                            const ContactPlan* prior,Stage first) {
    ContactPlan out;
    if(!prior || prior->failure || prior->tested.halfHeight!=halfHeight) first=Stage::extrusion;
    // Repair the private working copy before the first sweep. The cached
    // alignment and the recorded pre-contact sweep stay immutable.
    if(first<=Stage::turnouts) {
        out.branches.assign(input.begin(),input.end());
        for(auto& c:out.branches) if(c.stations.size()>=2) repairFrames(c,"input");
        input=out.branches;
    }
    if(first==Stage::extrusion) for(const auto& c:input) {
        if(c.stations.size()<2) {
            out.failure=Failure{c.source.id,{},"empty alignment"};
            return out;
        }
        if(auto error=checkGround(c,ground)) {out.failure=error; return out;}
    }
    if(!(halfHeight>0 && std::isfinite(halfHeight))) {
        out.failure=Failure{{},{},"invalid collision height"};
        return out;
    }
    out.tested.halfHeight=halfHeight;
    out.tested.sections=first>Stage::extrusion ? prior->tested.sections : extrude(input,halfHeight);
    out.tested.hits=first>Stage::hits ? prior->tested.hits : intersections(input,out.tested.sections);
    out.original=first>Stage::groups ? prior->original : group(out.tested);
    if(first>Stage::turnouts) {
        out.branches=prior->branches;
        out.turnouts=prior->turnouts;
        out.branchTest=prior->branchTest;
        out.refitted=prior->refitted;
    } else {
        out.turnouts=fitTurnouts(out.branches,out.tested,out.original);
        // Distances on a fitted branch belong to its own sweep.
        if(!out.turnouts.empty()) {
            out.branchTest=detect(out.branches,halfHeight);
            out.refitted=fittedGroups(out.tested,out.original,out.branchTest);
        }
    }
    if(first>Stage::frames) out.frames=prior->frames;
    else {
        const auto& groups=out.turnouts.empty()?out.original:out.refitted;
        out.frames=junctionFrames(out.branches,groups);
    }
    out.heights=junctionHeights(out.frames);
    return out;
}

Resolution transitions(const ContactPlan& plan,const Ground& ground,double reach,StageCounts* counts,double roadGrade) {
    Resolution out;
    out.tested=plan.tested;
    if(plan.failure) {out.failure=plan.failure;return out;}
    if(!(reach>0 && std::isfinite(reach) && roadGrade>0 && std::isfinite(roadGrade))) {
        out.failure=Failure{{},{},"invalid transition length or road grade"};
        return out;
    }
    const double halfHeight=plan.tested.halfHeight;
    const auto& original=plan.original;
    const auto& input=plan.branches;
    auto candidate=input;
    auto turnouts=plan.turnouts;
    if(counts) ++counts->contactFits;
    fitPlanes(candidate,plan.frames,plan.heights,reach,&ground,roadGrade);
    // Plane fitting can remeasure both curves. Recover the contact by
    // source parameter and seat the tip on the final through-track frame.
    for(auto& t:turnouts) {
        const auto& host=candidate[t.through];
        auto& branch=candidate[t.branch];
        const auto before=input[t.through].at(t.throughDistance);
        if(host.stations.back().sourceParameter>host.stations.front().sourceParameter)
            t.throughDistance=host.distanceAtSource(before.sourceParameter).value_or(t.throughDistance);
        auto p=host.at(t.throughDistance);
        auto& tip=t.atStart?branch.stations.front():branch.stations.back();
        if(dot(tip.tangent,p.tangent)<0) p.tangent=p.tangent*(-1);
        // The through alignment may itself be a fitted branch. Translating
        // just one knot then leaves a kink whose rail seats fall outside
        // the swept formation. Refit the approach to the final host pose.
        const auto shift=p.position-tip.position;
        const double lateral=std::hypot(shift.x,shift.y);
        // Preserve the fitted approach for sub-millimetre rounding drift.
        if(lateral>.001) {
            const double bend=length(cross(tip.tangent,p.tangent));
            const double entry=6*tip.halfWidth*bend+2*lateral;
            const double run=std::min(std::max(reach,entry),branch.length()*.5);
            if(std::getenv("ENGINE_TEST_ROUTE_TRACE"))
                std::fprintf(stderr,"[turnout-refit] branch=%zu shift=%.4f at %.3f,%.3f run=%.4f\n",
                             t.branch,lateral,p.position.x,p.position.y,run);
            if(run>1e-6) {
                fitBranchEnd(branch,t.atStart,p,run);
                continue;
            }
        }
        tip.position=p.position;
        tip.tangent=p.tangent;
        tip.up=p.up;
        for(size_t i=1;i<branch.stations.size();++i) {
            const auto& prev=branch.stations[i-1];
            auto& at=branch.stations[i];
            at.distance=prev.distance+length(at.position-prev.position);
        }
        repairFrames(branch,"seated turnout");
    }
    for(const auto& c:candidate) if(auto error=checkGround(c,ground)) {
        out.failure=error;
        return out;
    }
    auto final=detect(candidate,halfHeight);
    auto events=fittedGroups(out.tested,original,final);
    std::erase_if(turnouts,[&](const Turnout& turnout) {
        return !std::ranges::any_of(events,[&](const Group& g) {
            if(std::minmax(g.a,g.b)!=std::minmax(turnout.branch,turnout.through)) return false;
            return std::ranges::any_of(g.hits,[&](size_t id) {
                const auto& hit=final.hits[id];
                const auto& tip=final.sections[turnout.branch==g.a?hit.a:hit.b];
                return turnout.atStart ? tip.index==0 : tip.last.distance==candidate[turnout.branch].length();
            });
        });
    });
    out.curves=std::move(candidate);
    out.contacts=std::move(events);
    out.turnouts=std::move(turnouts);
    out.resolved=std::move(final);
    return out;
}
}

} // namespace SimulatorSandbox
