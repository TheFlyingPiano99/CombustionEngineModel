#include "world/route_curve.hpp"

namespace SimulatorSandbox {

namespace world::routes {
namespace {
Vec flat(XY p) { return {p.x,p.y,0}; }
Vec hermite(Vec a,Vec b,Vec da,Vec db,double t) {
    return a+(b-a)*(t*t*(3-2*t))+da*(t*(1-t)*(1-t))-db*(t*t*(1-t));
}
Vec banked(Vec tangent,Vec normal,Vec prior,double limit) {
    const Vec left=unit(cross({0,0,1},tangent),{0,1,0});
    const Vec level=cross(tangent,left);
    Vec projected=normal-tangent*dot(tangent,normal);
    if(length(projected)<1e-10) projected=prior-tangent*dot(tangent,prior);
    if(length(projected)<1e-10) return level;
    const double angle=std::atan2(dot(projected,left),dot(projected,level));
    const double capped=std::clamp(angle,-std::atan(limit),std::atan(limit));
    return level*std::cos(capped)+left*std::sin(capped);
}
}

Profile Settings::profile(const Attributes& source) const {
    Profile p=source.mode==Mode::rail ? rail : road;
    if(source.width>0 && std::isfinite(source.width)) p.width=source.width;
    else if(source.mode==Mode::road) {
        const auto& k=source.kind;
        const auto& s=source.surface;
        const bool dirt=s=="unpaved" || s=="gravel" || s=="dirt" || s=="ground" || s=="grass" ||
                        s=="sand" || (s.empty() && k=="track");
        if(k=="motorway" || k=="trunk") p.width=14;
        else if(k=="primary" || k=="secondary") p.width=11;
        else if(k=="tertiary" || k=="busway") p.width=10;
        else if(k=="service" || k=="track") p.width=dirt ? 4 : 7;
        else if(dirt) p.width=6;
    }
    return p;
}

XY localPoint(XY mercator,const LocalFrame& frame) {
    // Make the same WGS-84 projection as the terrain. Keep the subsequent
    // local curve, overlap and surface operations in double precision.
    const int x=int(std::floor(mercator.x)),y=int(std::floor(mercator.y));
    const auto p=frame.toLocal(tileCoordinate({elevationZoom,x,y},mercator.x-x,mercator.y-y));
    return {p.east_m,p.north_m};
}

void updateFrames(Curve& curve,std::span<const Vec> normals) {
    auto& s=curve.stations;
    Vec prior{0,0,1};
    for(size_t i=0;i<s.size();++i) {
        s[i].distance=i ? s[i-1].distance+length(s[i].position-s[i-1].position) : 0;
        const auto prev=i ? i-1 : curve.closed ? s.size()-2 : i;
        const auto next=i+1<s.size() ? i+1 : curve.closed ? 1 : i;
        const Vec a=s[i].position-s[prev].position,b=s[next].position-s[i].position;
        // Uneven samples around a rail knot need the derivative of the
        // nonuniform interpolant. An unweighted average biases short spans.
        if(curve.source.mode==Mode::rail && length(a)>1e-8 && length(b)>1e-8)
            s[i].tangent=unit(unit(a)*length(b)+unit(b)*length(a),unit(b));
        else s[i].tangent=unit(unit(a,{})+unit(b,{}),unit(b,unit(a)));
        s[i].up=banked(s[i].tangent,normals[i],prior,curve.bankLimit);
        prior=s[i].up;
    }
}

Station Curve::at(double distance) const {
    auto it=std::ranges::lower_bound(stations,distance,{},&Station::distance);
    if(it==stations.end()) return stations.back();
    if(it==stations.begin() || it->distance==distance) return *it;
    const auto& a=it[-1];
    const auto& b=*it;
    const double ds=b.distance-a.distance,t=(distance-a.distance)/ds;
    const Vec da=a.tangent*ds,db=b.tangent*ds;
    Station p=a;
    if(source.mode==Mode::rail) {
        // Quintic Hermite in distance. Both incident spans use the same
        // normal acceleration at a knot, including across a closed seam.
        const auto curvature=[&](size_t k) {
            const size_t last=stations.size()-1;
            if(!closed && (!k || k==last)) return Vec{};
            const auto& left=stations[k?k-1:last-1];
            const auto& right=stations[k==last?1:k+1];
            const auto tangent=stations[k].tangent;
            double width=right.distance-left.distance;
            if(k==last || !k) width+=length();
            auto d=right.tangent-left.tangent;
            // Keep compact terrain lifts compact at the boundary with
            // level track. Both incident spans must agree on zero grade rate.
            if(tangent.z==0 && (left.tangent.z==0 || right.tangent.z==0)) d.z=0;
            return (d-tangent*dot(d,tangent))*(ds*ds/std::max(width,1e-8));
        };
        const auto i=size_t(it-stations.begin());
        const Vec u=curvature(i-1)*.5,v=curvature(i)*.5;
        const Vec delta=b.position-a.position;
        const Vec c3=delta*10-da*6-db*4-u*3+v;
        const Vec c4=da*8+db*7-delta*15+u*3-v*2;
        const Vec c5=delta*6-(da+db)*3-u+v;
        p.position=a.position+(da+(u+(c3+(c4+c5*t)*t)*t)*t)*t;
        p.tangent=unit(da+(u*2+(c3*3+(c4*4+c5*(5*t))*t)*t)*t,a.tangent);
    } else {
        p.position=hermite(a.position,b.position,da,db,t);
        p.tangent=unit((b.position-a.position)*(6*t*(1-t))+da*((1-t)*(1-3*t))+db*(t*(3*t-2)),a.tangent);
    }
    p.up=banked(p.tangent,a.up*(1-t)+b.up*t,a.up,bankLimit);
    p.distance=distance;
    p.sourceParameter=std::lerp(a.sourceParameter,b.sourceParameter,t);
    p.halfWidth=std::lerp(a.halfWidth,b.halfWidth,t);
    return p;
}

std::optional<Curve> fit(const Way& way,const LocalFrame& frame,const Ground& ground,Settings settings) {
    std::vector<XY> metres;
    for(auto p:way.points) metres.push_back(localPoint(p,frame));
    return fit(way.attributes,metres,ground,settings);
}

std::optional<Curve> fit(const Attributes& src,std::span<const XY> points,const Ground& ground,Settings cfg) {
    const double limit=cfg.profile(src).bank;
    if(!(limit>=0)) return {};
    auto trace=traceCurve(src,points,ground,cfg);
    if(!trace) return {};
    return limitBank(*trace,limit);
}

Curve limitBank(const Curve& trace,double maxSlope) {
    Curve result=trace;
    result.bankLimit=maxSlope;
    Vec prior{0,0,1};
    for(auto& station:result.stations) {
        station.up=banked(station.tangent,station.up,prior,maxSlope);
        prior=station.up;
    }
    return result;
}

static std::vector<Vec> handles(std::span<const XY> points,bool closed,double departure,bool railway) {
    std::vector<Vec> directions;
    directions.reserve(points.size());
    const size_t last=points.size()-1;
    for(size_t i=0;i<=last;++i) {
        const auto p=flat(points[i]);
        const Vec a=p-flat(points[i ? i-1 : closed ? last-1 : 0]);
        const Vec b=flat(points[i<last ? i+1 : closed ? 1 : last])-p;
        if(i && length(a)<1e-9) return {};
        const Vec d=unit(unit(a,{})+unit(b,{}),unit(b,unit(a)));
        // A cubic lies inside the hull of its control points. Limit each
        // control handle to the allowed lateral departure and local chord.
        const double shortest=(!i || i==last) && !closed ? length(a+b) : std::min(length(a),length(b));
        // A long rail chord needs enough tangent length to ease into a
        // bend. Limit the lateral displacement of the control polygon.
        const double turn=std::max(length(cross(unit(a,d),d)),length(cross(unit(b,d),d)));
        const double limit=railway ? 3*departure/std::max(.001,turn) : 3*departure;
        directions.push_back(d*std::min(shortest,limit));
    }
    return directions;
}

HorizontalPlan horizontalPlan(const Way& way,const LocalFrame& frame) {
    HorizontalPlan plan;
    auto& [points,directions,samples]=plan;
    points.reserve(way.points.size());
    for(auto p:way.points) points.push_back(localPoint(p,frame));
    if(points.size()<2) return {};
    directions=handles(points,points.front()==points.back(),Settings{}.departure,way.attributes.mode==Mode::rail);
    for(size_t i=0;i<points.size();++i) {
        samples.push_back({points[i],way.points[i],double(i)});
        if(i+1==points.size() || directions.empty()) continue;
        const Vec a=flat(points[i]),b=flat(points[i+1]),d=b-a;
        const auto u=directions[i],v=directions[i+1];
        // Bound lateral error by the two Bezier handles. Use a single
        // segment below texture precision. Preserve knots for junctions.
        const double bend=std::max(length(cross(d,u)),length(cross(d,v)))/(3*length(d));
        if(bend<.04) continue;
        const auto p=way.points[i],q=way.points[i+1];
        for(double t:{.25,.5,.75}) {
            const auto offset=hermite(a,b,u,v,t)-a;
            const double along=dot(offset,d)/dot(d,d),left=cross(d,offset).z/dot(d,d);
            // Mercator Y increases southwards. Project in the source
            // chord's frame so both endpoints remain exact at tile seams.
            samples.push_back({(a+offset).xy(),{p.x+along*(q.x-p.x)+left*(q.y-p.y),
                p.y+along*(q.y-p.y)-left*(q.x-p.x)},i+t});
        }
    }
    return plan;
}

std::vector<PlanSample> planCurve(const Way& way,const LocalFrame& frame) {
    return horizontalPlan(way,frame).samples;
}

static std::optional<Curve> samplePlan(const Attributes& src,std::span<const XY> points,
                                       std::span<const Vec> directions,const Ground& ground,Settings cfg) {
    const auto profile=cfg.profile(src);
    if(points.size()<2 || !(cfg.maxSpacing>0 && cfg.departure>0 && cfg.chordError>0 &&
                           profile.width>0)) return {};
    Curve curve{src,{},points.size()>2 && points.front()==points.back(),std::numeric_limits<double>::infinity()};
    if(directions.size()!=points.size()) return {};
    std::vector<Vec> normal;
    const size_t last=points.size()-1;
    const auto first=ground.sample(points.front());
    if(!first) return {};
    auto emit=[&](Sample sample,double parameter) {
        if(cfg.counts) ++cfg.counts->emittedStations;
        curve.stations.push_back({sample.point,{},{},0,profile.width*.5,parameter});
        normal.push_back(sample.normal);
    };
    emit(*first,0);
    for(size_t i=0;i<last;++i) {
        const auto start=flat(points[i]),end=flat(points[i+1]);
        const auto atEnd=ground.sample(points[i+1]);
        if(!atEnd) return {};
        // Plan the sampling budget before touching the interior. For a cubic
        // the second derivative is linear, and chord error is bounded by
        // max |P''| / (8 n^2). A straight span can use uniform metres.
        const auto delta=end-start, u=directions[i],v=directions[i+1];
        const bool straight=length(cross(delta,u))==0 && length(cross(delta,v))==0 &&
                            dot(delta,u)>0 && dot(delta,v)>0;
        const double speed=straight?length(delta):std::max(length(u),length(v))+
                           1.5*length(delta-(u+v)*.5);
        const double acceleration=straight?0.:std::max(length(delta*6-u*4-v*2),length(v*4+u*2-delta*6));
        const double grade=length(atEnd->point-curve.stations.back().position)/length(delta);
        const double steps=std::ceil(std::max({1.,speed*grade/cfg.maxSpacing,
                                               std::sqrt(acceleration/(8*cfg.chordError))}));
        if(!std::isfinite(steps) || steps>=double(curve.stations.max_size()-curve.stations.size())) return {};
        const size_t n=size_t(steps);
        if(cfg.counts) ++cfg.counts->sampledSpans;
        for(size_t j=1;j<n;++j) {
            const double t=double(j)/n;
            const auto xy=straight?(start+delta*t).xy():hermite(start,end,u,v,t).xy();
            const auto sample=ground.sample(xy);
            if(!sample) return {};
            emit(*sample,i+t);
        }
        emit(*atEnd,double(i+1));
    }
    updateFrames(curve,normal);
    for(auto& p:curve.stations) p.position.z+=bedDepth(src.mode);
    return curve;
}

std::optional<Curve> tracePlan(const Attributes& src,const HorizontalPlan& plan,const Ground& ground) {
    return samplePlan(src,plan.points,plan.directions,ground,{});
}

std::optional<Curve> traceCurve(const Attributes& src,std::span<const XY> points,const Ground& ground,Settings cfg) {
    if(points.size()<2) return {};
    return samplePlan(src,points,handles(points,points.front()==points.back(),cfg.departure,src.mode==Mode::rail),ground,cfg);
}

double Penetration::liftAt(double distance,double reach) const {
    const double t=std::abs(distance-station)/reach;
    return t>=1 ? 0 : depth*(1-t)*(1-t)*(1+2*t);
}

Clearance inspect(const Curve& curve,const Ground& ground) {
    Clearance result;
    for(size_t i=1;i<curve.stations.size();++i) {
        const auto& a=curve.stations[i-1];
        const auto& b=curve.stations[i];
        // The first edge of each facet belongs to the same station.
        const auto test=[&](Facet f,double s0,double s1) {
            for(auto& p:f) p.z-=bedDepth(curve.source.mode);
            const double area=orient(f[0].xy(),f[1].xy(),f[2].xy());
            if(std::abs(area)<1e-12) { result.covered=false; return; }
            double covered=0;
            ground.overlaps(f,[&](const Ground::Cut& cut) {
                for(int j=2;j<cut.count;++j)
                    covered+=std::abs(orient(cut.vertices[0].point.xy(),cut.vertices[j-1].point.xy(),
                                             cut.vertices[j].point.xy()));
                const auto station=[&](Vec p) {
                    const double u=orient(f[0].xy(),f[1].xy(),p.xy())/area;
                    return std::lerp(s0,s1,std::clamp(u,0.,1.));
                };
                for(int j=0;j<cut.count;++j) {
                    const auto& hit=cut.vertices[j];
                    if(hit.deficit>1e-7) result.clips.push_back({station(hit.point),hit.deficit,hit.point});
                }
            });
            if(std::abs(covered-std::abs(area))>1e-7*std::max(1.,std::abs(area))) result.covered=false;
        };
        test({a.edge(-1),a.edge(1),b.edge(1)},a.distance,b.distance);
        test({b.edge(1),b.edge(-1),a.edge(-1)},b.distance,a.distance);
    }
    std::ranges::sort(result.clips,[](const auto& a,const auto& b) {
        return a.station==b.station ? a.depth>b.depth : a.station<b.station;
    });
    const auto duplicate=std::ranges::unique(result.clips,{},&Penetration::station);
    result.clips.erase(duplicate.begin(),duplicate.end());
    return result;
}

void raiseStations(Curve& curve,std::span<const double> rise,std::span<const unsigned char> fixedFrames) {
    auto& stations=curve.stations;
    for(size_t k=0;k<stations.size();++k) {
        if(rise[k]==0) continue;
        auto& p=stations[k];
        p.position.z+=rise[k];
        if(!fixedFrames.empty() && fixedFrames[k]) continue;
        const size_t a=k?k-1:curve.closed?stations.size()-2:k;
        const size_t b=k+1<stations.size()?k+1:curve.closed?1:k;
        double ds=stations[b].distance-stations[a].distance;
        if(curve.closed && (k==0 || k+1==stations.size())) ds+=curve.length();
        if(ds<=0) continue;
        const Vec lateral=cross(p.up,p.tangent);
        const Vec tangent=p.tangent+Vec{0,0,(rise[b]-rise[a])/ds};
        p.up=unit(cross(tangent,lateral),p.up);
        p.tangent=unit(cross(lateral,p.up),p.tangent);
    }
    for(size_t k=1;k<stations.size();++k)
        stations[k].distance=stations[k-1].distance+length(stations[k].position-stations[k-1].position);
}

bool lift(Curve& curve,const Ground& ground,std::vector<Penetration>& record,double reach,StageCounts* counts) {
    if(!(reach>0) || curve.stations.size()<2) return false;
    if(counts) ++counts->clearancePasses;
    auto check=inspect(curve,ground);
    auto lifted=smoothLift(curve,ground,check,reach);
    record=std::move(check.clips);
    if(!lifted) return false;
    curve=std::move(*lifted);
    return true;
}

std::optional<Curve> smoothLift(const Curve& curve,const Ground& ground,const Clearance& measurement,double reach) {
    if(!measurement.covered || !(reach>0) || curve.stations.size()<2) return {};
    const auto& record=measurement.clips;
    if(record.empty()) return curve;
    Clearance check;
    const double total=curve.length();
    auto clips=record;
    if(curve.closed) {
        for(auto p:record) {
            if(p.station<reach) clips.push_back({p.station+total,p.depth,p.witness});
            if(p.station>total-reach) clips.push_back({p.station-total,p.depth,p.witness});
        }
        std::ranges::sort(clips,{},&Penetration::station);
    }
    // Place the two zero-height ends of each connected lift region
    // directly. Do not feed any verification result back into sampling.
    std::vector<double> knots;
    for(size_t i=0;i<clips.size();++i) {
        const double s=clips[i].station;
        if(s>reach && s-reach<total && (!i || clips[i-1].station<=s-2*reach)) knots.push_back(s-reach);
        if(s+reach>0 && s+reach<total && (i+1==clips.size() || clips[i+1].station>=s+2*reach))
            knots.push_back(s+reach);
    }
    Curve candidate=curve;
    auto& stations=candidate.stations;
    if(!knots.empty()) {
        for(const auto& p:stations) knots.push_back(p.distance);
        std::ranges::sort(knots);
        stations.clear();
        for(double s:knots) if(stations.empty() || stations.back().distance!=s)
            stations.push_back(curve.at(s));
    }
    std::vector<double> rise(stations.size());
    for(const auto& hit:clips) {
        auto p=std::ranges::lower_bound(stations,hit.station-reach,{},&Station::distance);
        for(;p!=stations.end() && p->distance<hit.station+reach;++p) {
            auto& dz=rise[p-stations.begin()];
            dz=std::max(dz,hit.liftAt(p->distance,reach));
        }
    }
    // A clipped triangle is affine in the two cross-section lifts.
    // Include all witnesses on the final footprint before moving it.
    // Raising the smaller endpoint to the witness depth always suffices
    // when the other already clears it. Neither exceeds the local peak.
    if(stations.size()!=curve.stations.size()) {
        check=inspect(candidate,ground);
        if(!check.covered) return {};
    }
    clearRibbon(candidate,stations.size()==curve.stations.size()?record:check.clips,std::move(rise));
    return candidate;
}

void clearRibbon(Curve& curve,std::span<const Penetration> limits,std::vector<double> rise) {
    const auto& stations=curve.stations;
    if(rise.empty()) rise.resize(stations.size());
    for(const auto& hit:limits) {
        auto p=std::ranges::lower_bound(stations,hit.station,{},&Station::distance);
        const size_t b=std::clamp<size_t>(p-stations.begin(),1,stations.size()-1),a=b-1;
        const double t=(hit.station-stations[a].distance)/(stations[b].distance-stations[a].distance);
        if(std::lerp(rise[a],rise[b],t)>=hit.depth) continue;
        if(t<1) rise[a]=std::max(rise[a],hit.depth);
        if(t>0) rise[b]=std::max(rise[b],hit.depth);
    }
    if(curve.closed) rise.front()=rise.back()=std::max(rise.front(),rise.back());
    raiseStations(curve,rise);
}
}

} // namespace SimulatorSandbox
