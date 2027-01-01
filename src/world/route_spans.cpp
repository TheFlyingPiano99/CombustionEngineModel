#include "world/route_spans.hpp"

namespace SimulatorSandbox {

namespace world::routes {
namespace {
template<class Visit>
void edges(const WaterBody& water,Visit visit) {
    for(const auto& ring:water.rings) {
        if(ring.size()<3) continue;
        auto a=ring.back();
        for(auto b:ring) {
            if(a!=b) visit(a,b);
            a=b;
        }
    }
}

bool inside(XY p,const WaterBody& water) {
    bool odd=false;
    edges(water,[&](XY a,XY b) {
        if((a.y>p.y)!=(b.y>p.y) && (orient(a,b,p)>0)==(b.y>a.y)) odd=!odd;
    });
    return odd;
}

void wetIntervals(const Curve& curve,const WaterBody& water,std::vector<Span>& intervals) {
    // Split at exact polygon crossings so short crossings and fragments
    // ending in water survive even when no interior knot falls in water.
    std::vector<double> cuts;
    for(size_t i=1;i<curve.stations.size();++i) {
        const auto& a=curve.stations[i-1];
        const auto& b=curve.stations[i];
        for(double side:{-1.,0.,1.}) {
            const XY p=a.edge(side).xy(),q=b.edge(side).xy();
            cuts={0,1};
            edges(water,[&](XY x,XY y) {
                const double u=orient(p,q,x),v=orient(p,q,y);
                if((u<0 && v<0) || (u>0 && v>0) || u==v) return;
                const double t=orient(x,y,p)/(v-u);
                if(t>0 && t<1) cuts.push_back(t);
            });
            std::ranges::sort(cuts);
            for(size_t j=1;j<cuts.size();++j) {
                const double lo=cuts[j-1],hi=cuts[j],mid=.5*(lo+hi);
                if(hi<=lo || !inside({std::lerp(p.x,q.x,mid),std::lerp(p.y,q.y,mid)},water)) continue;
                intervals.push_back({std::lerp(a.distance,b.distance,lo),std::lerp(a.distance,b.distance,hi),
                                     wet,water.level});
            }
        }
    }
}

double horizontalDistance(const Curve& curve,double station) {
    double sum=0;
    for(size_t i=1;i<curve.stations.size();++i) {
        const auto& a=curve.stations[i-1];
        const auto& b=curve.stations[i];
        auto d=b.position-a.position;
        sum+=std::hypot(d.x,d.y)*std::min(1.,(station-a.distance)/(b.distance-a.distance));
        if(station<=b.distance) break;
    }
    return sum;
}

void dips(const Curve& curve,BridgeSettings cfg,std::vector<Span>& intervals) {
    const auto& p=curve.stations;
    // A dip needs two shoulders. Follow the descent and rise to their
    // first crests. Measure the drop from the lower bank, in metres.
    for(size_t i=1;i+1<p.size();++i) {
        if(p[i-1].position.z<=p[i].position.z || p[i+1].position.z<p[i].position.z) continue;
        size_t a=i,b=i;
        while(a && p[a-1].position.z>p[a].position.z) --a;
        while(b+1<p.size() && p[b+1].position.z==p[i].position.z) ++b;
        while(b+1<p.size() && p[b+1].position.z>p[b].position.z) ++b;
        const double depth=std::min(p[a].position.z,p[b].position.z)-p[i].position.z;
        if(depth>=cfg.valleyDepth &&
           horizontalDistance(curve,p[b].distance)-horizontalDistance(curve,p[a].distance)<=cfg.valleyWidth)
            intervals.push_back({p[a].distance,p[b].distance,valley});
        i=b-1;
    }
}
}

std::vector<Span> spans(const Curve& c,std::span<const WaterBody> water,std::span<const Span> evidence,
                        BridgeSettings cfg) {
    if(c.stations.size()<2) return {};
    std::vector<Span> candidates(evidence.begin(),evidence.end());
    if(c.source.bridge) candidates.push_back({0,c.length(),tagged});
    if(c.source.layer>0 && !c.source.tunnel) candidates.push_back({0,c.length(),ordered});
    for(const auto& w:water) wetIntervals(c,w,candidates);
    dips(c,cfg,candidates);
    std::ranges::sort(candidates,{},&Span::from);
    std::vector<Span> result;
    for(auto s:candidates) {
        s.from=std::max(s.from,0.);
        s.to=std::min(s.to,c.length());
        if(s.from>=s.to) continue;
        if(result.empty() || s.from>result.back().to+1e-7) result.push_back(s);
        else {
            auto& prev=result.back();
            prev.to=std::max(prev.to,s.to);
            prev.reasons|=s.reasons;
            prev.obstacle=std::max(prev.obstacle,s.obstacle);
        }
    }
    for(auto& s:result) {
        const double width=horizontalDistance(c,s.to)-horizontalDistance(c,s.from);
        s.arched=!(s.reasons&valley) && width<cfg.shortSpan-1e-8;
    }
    return result;
}

// The curve is parameterised by 3D distance. Size ramps in horizontal
// metres, walking outwards once from the elevated contact.
double approachFoot(const Curve& c,double s,int direction,double height,double minimum,double limit) {
    auto a=c.at(s);
    auto it=std::ranges::lower_bound(c.stations,s,{},&Station::distance);
    if(direction>0 && it!=c.stations.end() && it->distance==s) ++it;
    double run=0,required=minimum;
    while(direction>0 ? it!=c.stations.end() : it!=c.stations.begin()) {
        const auto& b=direction>0 ? *it++ : *--it;
        const Vec delta=b.position-a.position;
        const double dx=std::hypot(delta.x,delta.y);
        if(dx>0) {
            // z = (1-w) ground + w deck. The maximum derivative
            // of w(t)=3t^2-2t^3 is 1.5. Reserve grade for rising ground.
            const auto grade=[&](const Station& p) {
                const double horizontal=std::hypot(p.tangent.x,p.tangent.y);
                return horizontal>0 ? -direction*p.tangent.z/horizontal : limit;
            };
            const double rise=height-std::min(a.position.z,b.position.z);
            const double margin=limit-std::max({0.,grade(a),grade(b),-delta.z/dx});
            if(rise>0 && margin<=0) return direction>0 ? c.length() : 0.;
            if(rise>0) required=std::max(required,1.5*rise/margin);
            if(run+dx>=required) return std::lerp(a.distance,b.distance,(required-run)/dx);
            run+=dx;
        }
        a=b;
    }
    return direction>0 ? c.length() : 0.;
}

namespace {
void sizeApproaches(Deck& d,const Curve& c,const BridgeSettings& cfg) {
    const double minimum=d.span.arched ? cfg.shortApproach : cfg.approach;
    const double slope=c.source.mode==Mode::rail ? cfg.railApproachSlope.value_or(cfg.maxApproachSlope) : cfg.maxApproachSlope;
    d.start=approachFoot(c,d.span.from,-1,d.height,minimum,slope);
    d.end=approachFoot(c,d.span.to,1,d.height,minimum,slope);
}
}

Crossing plan(Curve curve,std::span<const Span> intervals,BridgeSettings cfg) {
    Crossing result{std::move(curve),{}};
    const auto& c=result.curve;
    for(const auto& s:intervals) {
        double height=std::max(c.at(s.from).position.z,c.at(s.to).position.z);
        for(const auto& p:c.stations) if(p.distance>=s.from && p.distance<=s.to)
            height=std::max({height,p.edge(-1).z,p.edge(1).z});
        if(s.reasons!=valley) {
            const double clearance=(s.arched ? cfg.shortClearance : cfg.clearance)+cfg.girder;
            // Keep the same datum on dry land and at matching shorelines.
            // A higher obstacle can only raise this lower bound once.
            height=std::max(height,s.obstacle+bedDepth(c.source.mode))+clearance;
        }
        const double crown=s.arched ? std::min(cfg.crown,.025*(s.to-s.from)) : 0.;
        auto& deck=result.decks.emplace_back(s,0.,0.,height,crown);
        sizeApproaches(deck,c,cfg);
    }
    return result;
}

namespace {
void tieDecks(std::span<Crossing> crossings,BridgeSettings cfg) {
    // An exact source endpoint on the other span is structural evidence.
    // XY crossings between through ways are not attachments.
    struct Link { Crossing* crossing; Deck* deck; size_t parent; };
    std::vector<Link> links;
    for(auto& c:crossings) for(auto& d:c.decks) links.push_back({&c,&d,links.size()});
    const auto root=[&](size_t k) {
        while(links[k].parent!=k) k=links[k].parent;
        return k;
    };
    const auto reaches=[](const Link& a,const Link& b) {
        const auto& c=a.crossing->curve;
        const auto& span=a.deck->span;
        for(double s:{0.,c.length()}) {
            if(s<span.from || s>span.to) continue;
            const auto xy=c.at(s).position.xy();
            for(const auto& p:b.crossing->curve.stations)
                if(p.distance>=b.deck->span.from && p.distance<=b.deck->span.to &&
                   p.position.xy()==xy && p.sourceParameter==std::floor(p.sourceParameter)) return true;
        }
        return false;
    };
    for(size_t i=0;i<links.size();++i) for(size_t j=0;j<i;++j) {
        const auto& a=links[i];
        const auto& b=links[j];
        const auto& u=a.crossing->curve.source;
        const auto& v=b.crossing->curve.source;
        if(a.crossing==b.crossing || u.mode!=v.mode || u.tunnel!=v.tunnel ||
           (u.layer!=v.layer && u.layer && v.layer)) continue;
        if(reaches(a,b) || reaches(b,a)) links[root(i)].parent=root(j);
    }
    for(size_t i=0;i<links.size();++i) {
        auto& common=*links[root(i)].deck;
        common.height=std::max(common.height,links[i].deck->height);
        common.span.arched&=links[i].deck->span.arched;
        if(root(i)!=i) common.crown=0; // a deck junction needs one common plane
    }
    for(size_t i=0;i<links.size();++i) {
        const auto& common=*links[root(i)].deck;
        auto& d=*links[i].deck;
        d.height=common.height;
        if(!common.crown) d.crown=0;
        d.span.arched=common.span.arched;
        sizeApproaches(d,links[i].crossing->curve,cfg);
    }
}

// A bridge tag often ends precisely at the first dry approach way.
// Carry its endpoint constraint onto the adjoining original curve.
void extendApproaches(std::span<Crossing> crossings,BridgeSettings cfg) {
    struct End { XY xy; Mode mode; int layer; double height; bool arched; };
    std::vector<End> ends;
    for(const auto& [curve,decks,intervals]:crossings) for(const auto& d:decks) {
        for(double s:{0.,curve.length()}) if(s>=d.span.from && s<=d.span.to)
            ends.push_back({curve.at(s).position.xy(),curve.source.mode,curve.source.layer,d.height,d.span.arched});
    }
    for(auto& [curve,decks,intervals]:crossings) {
        if(curve.closed || curve.source.tunnel) continue;
        for(double s:{0.,curve.length()}) {
            if(std::ranges::any_of(decks,[&](const Deck& d){return d.span.from<=s && s<=d.span.to;})) continue;
            const auto xy=curve.at(s).position.xy();
            for(const auto& end:ends) {
                if(end.xy!=xy || curve.source.mode!=end.mode ||
                   (curve.source.layer && end.layer && curve.source.layer!=end.layer)) continue;
                Span span{s,s,0};
                span.arched=end.arched;
                auto& ramp=decks.emplace_back(span,0.,0.,end.height,0.);
                sizeApproaches(ramp,curve,cfg);
                break;
            }
        }
    }
}

bool raise(Crossing& crossing,const Ground& ground,BridgeSettings cfg) {
    const auto& c=crossing.curve;
    std::vector<double> knots;
    for(const auto& p:c.stations) knots.push_back(p.distance);
    for(const auto& d:crossing.decks) {
        knots.insert(knots.end(),{d.start,d.span.from,.5*(d.span.from+d.span.to),d.span.to,d.end});
        // Each side of even the shortest arch needs interior degrees of freedom.
        if(d.crown>0) for(int i=1;i<8;++i) knots.push_back(std::lerp(d.span.from,d.span.to,i/8.));
    }
    std::ranges::sort(knots);
    // Use the same horizontal measure in the blend as in the length
    // calculation. A varying terrain grade changes the 3D arc length.
    std::vector<double> axis;
    if(!crossing.decks.empty()) {
        axis.resize(c.stations.size());
        for(size_t i=1;i<axis.size();++i) {
            const auto v=c.stations[i].position-c.stations[i-1].position;
            axis[i]=axis[i-1]+std::hypot(v.x,v.y);
        }
    }
    const auto horizontal=[&](double s) {
        const auto it=std::ranges::lower_bound(c.stations,s,{},&Station::distance);
        if(it==c.stations.begin()) return 0.;
        if(it==c.stations.end()) return axis.back();
        const auto i=it-c.stations.begin();
        return std::lerp(axis[i-1],axis[i],(s-it[-1].distance)/(it->distance-it[-1].distance));
    };
    Curve solved{c.source,{},c.closed,c.bankLimit,c.sourceOffset};
    for(double s:knots) {
        if(!solved.stations.empty() && s-solved.stations.back().distance<1e-8) continue;
        auto station=c.at(s);
        const auto base=station;
        for(const auto& d:crossing.decks) {
            if(s<d.start || s>d.end) continue;
            const auto& span=d.span;
            double height=d.height,slope=0,weight=1;
            Role role=d.crown>0 ? Role::arch : Role::deck;
            if(s<span.from || s>span.to) {
                const bool entering=s<span.from;
                const double origin=horizontal(entering ? d.start : d.end);
                const double run=horizontal(entering ? span.from : span.to)-origin;
                if(run==0) continue;
                const double t=std::clamp((horizontal(s)-origin)/run,0.,1.);
                weight=t*t*(3-2*t);
                const double speed=std::hypot(base.tangent.x,base.tangent.y);
                slope=base.tangent.z*(1-weight)+speed*6*t*(1-t)*(height-base.position.z)/run;
                height=std::lerp(base.position.z,height,weight);
                role=Role::approach;
            } else if(d.crown>0) {
                const double width=span.to-span.from,t=(s-span.from)/width;
                height+=16*d.crown*t*t*(1-t)*(1-t);
                slope=32*d.crown*t*(1-t)*(1-2*t)/width;
            }
            if(height<station.position.z) continue;
            station.position.z=height;
            station.role=role;
            station.tangent=unit({base.tangent.x,base.tangent.y,slope});
            const Vec normal=base.up*(1-weight)+Vec{0,0,weight};
            station.up=unit(normal-station.tangent*dot(station.tangent,normal));
        }
        solved.stations.push_back(station);
    }
    // Rotating the bank and inserting ramp knots can expose new ground
    // along the edges. Include it before recording final arc lengths.
    const auto clearance=inspect(solved,ground);
    if(!clearance.covered) return false;
    if(!clearance.clips.empty()) clearRibbon(solved,clearance.clips);
    double distance=0;
    auto& intervals=crossing.intervals;
    intervals.clear();
    for(size_t i=0;i<solved.stations.size();++i) {
        auto& p=solved.stations[i];
        if(i) {
            const auto& prev=solved.stations[i-1];
            const double start=distance;
            distance+=length(p.position-prev.position);
            auto kind=Structure::ground;
            if(p.role==Role::deck && prev.role==Role::deck) kind=Structure::level;
            else if(p.role==Role::arch && prev.role==Role::arch) kind=Structure::arch;
            else if(p.role!=Role::ground && prev.role!=Role::ground) kind=Structure::ramp;
            else for(double side:{-1.,1.}) {
                for(Vec point:{p.edge(side),prev.edge(side)}) {
                    auto bed=ground.sample(point.xy());
                    if(!bed) return false;
                    if(point.z-bedDepth(c.source.mode)>bed->point.z+1e-6) kind=Structure::foundation;
                }
            }
            if(intervals.empty() || intervals.back().structure!=kind)
                intervals.push_back({start,distance,kind});
            else intervals.back().to=distance;
        }
        p.distance=distance;
    }
    for(const auto& d:crossing.decks) if(std::isfinite(d.span.obstacle)) {
        const double underside=d.height-bedDepth(c.source.mode)-cfg.girder;
        if(underside<d.span.obstacle+(d.span.arched ? cfg.shortClearance : cfg.clearance)-1e-7) return false;
    }
    crossing.curve=std::move(solved);
    return true;
}
}

bool elevate(std::span<Crossing> crossings,const Ground& ground,BridgeSettings cfg) {
    std::vector<Crossing> candidate(crossings.begin(),crossings.end());
    tieDecks(candidate,cfg);
    extendApproaches(candidate,cfg);
    for(auto& c:candidate) if(!raise(c,ground,cfg)) return false;
    std::ranges::move(candidate,crossings.begin());
    return true;
}
}

} // namespace SimulatorSandbox
