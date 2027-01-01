#include "world/route_plan.hpp"
#include <clipper2/clipper.h>
#include <clipper2/clipper.triangulation.h>
#include <map>
#include <numeric>
#include <set>

namespace SimulatorSandbox {

namespace world::routes::pavement {
double area(const Ring& loop) {
    double sum=0;
    for(size_t i=2;i<loop.size();++i) sum+=orient(loop.front(),loop[i-1],loop[i]);
    return sum*.5;
}
double area(const Shape& shape) {
    double sum=0;
    for(const auto& ring:shape) sum+=area(ring);
    return sum;
}

namespace {
namespace cl=Clipper2Lib;
bool convert(const Shape& in,cl::Paths64& out) {
    for(const auto& ring:in) {
        auto& path=out.emplace_back();
        path.reserve(ring.size());
        for(auto p:ring) {
            if(!(std::abs(p.x)<=1e6 && std::abs(p.y)<=1e6)) return false;
            cl::Point64 q(std::llround(p.x/grid),std::llround(p.y/grid));
            if(path.empty() || q!=path.back()) path.push_back(q);
        }
        if(path.size()>1 && path.front()==path.back()) path.pop_back();
        // A short strip can collapse to a line on the integer grid.
        // Clipper handles zero-area paths within the union. The curve
        // and its contacts stay in the sweep for the adjoining strips.
    }
    return true;
}
XY metres(cl::Point64 p) { return {grid*p.x,grid*p.y}; }
}
std::optional<Shape> combine(const Shape& in,Op op,const Shape& clip) {
    cl::Paths64 a,b,out;
    if(!convert(in,a) || !convert(clip,b)) return {};
    cl::Clipper64 engine;
    engine.PreserveCollinear(true);
    engine.AddSubject(a);
    engine.AddClip(b);
    auto type=op==Op::unite?cl::ClipType::Union:
              op==Op::subtract?cl::ClipType::Difference:cl::ClipType::Intersection;
    if(!engine.Execute(type,cl::FillRule::NonZero,out)) return {};
    Shape result;
    for(const auto& path:out) {
        auto& r=result.emplace_back();
        r.reserve(path.size());
        for(auto p:path) r.push_back(metres(p));
    }
    return result;
}
std::optional<std::vector<Triangle>> triangulate(const Shape& in) {
    cl::Paths64 paths,out;
    if(!convert(in,paths) || cl::Triangulate(paths,out)!=cl::TriangulateResult::success) return {};
    std::vector<Triangle> triangles;
    triangles.reserve(out.size());
    double sum=0;
    for(const auto& t:out) {
        if(t.size()!=3) return {};
        auto& v=triangles.emplace_back(Triangle{metres(t[0]),metres(t[1]),metres(t[2])});
        double twice=orient(v[0],v[1],v[2]);
        if(std::abs(twice)<grid*grid*.5) return {};
        if(twice<0) std::swap(v[1],v[2]);
        sum+=.5*std::abs(twice);
    }
    if(std::abs(sum-area(in))>1e-8*std::max(1.,sum)) return {};
    return triangles;
}
namespace {
XY along(XY a,XY b,double t) { return {std::lerp(a.x,b.x,t),std::lerp(a.y,b.y,t)}; }
double dist(XY a,XY b) { return std::hypot(a.x-b.x,a.y-b.y); }
double parameter(XY p,XY a,XY b) {
    double x=b.x-a.x,y=b.y-a.y,d=x*x+y*y;
    return d>1e-18?std::clamp(((p.x-a.x)*x+(p.y-a.y)*y)/d,0.,1.):0.;
}
double distanceTo(XY p,XY a,XY b) { return dist(p,along(a,b,parameter(p,a,b))); }
Ring strip(const Section& s) {
    Ring q{s.first.edge(-1).xy(),s.last.edge(-1).xy(),s.last.edge(1).xy(),s.first.edge(1).xy()};
    if(area(q)<0) std::swap(q[1],q[3]);
    return q;
}
// The inside edge can reverse at a tight bend. Use the same two positive
// ribbon facets as the clearance pass there. A signed bow-tie would cancel
// neighbouring pavement, and its two lobes touch at just one point.
bool folded(const Ring& q) {
    return orient(q[0],q[1],q[2])<0 || orient(q[0],q[2],q[3])<0;
}
void appendStrip(Shape& shape,const Section& s) {
    auto q=strip(s);
    if(!folded(q)) {shape.push_back(std::move(q)); return;}
    for(int j:{1,2}) {
        Ring face{q[0],q[j],q[j+1]};
        if(area(face)<0) std::swap(face[1],face[2]);
        shape.push_back(std::move(face));
    }
}
struct Index {
    using Key=std::pair<int,int>;
    std::map<Key,std::vector<size_t>> bins;
    static int cell(double x) { return int(std::floor(x/12)); }
    template<class F> static void visit(XY lo,XY hi,F f) {
        for(int y=cell(lo.y);y<=cell(hi.y);++y)
            for(int x=cell(lo.x);x<=cell(hi.x);++x) f(Key{x,y});
    }
    void add(const Sweep& sweep,size_t i) {
        const auto& s=sweep.sections[i];
        visit(s.low.xy(),s.high.xy(),[&](Key k){bins[k].push_back(i);});
    }
    std::vector<size_t> nearPoint(XY p,double reach) const {
        std::vector<size_t> result;
        visit({p.x-reach,p.y-reach},{p.x+reach,p.y+reach},[&](Key k) {
            auto it=bins.find(k);
            if(it!=bins.end()) result.insert(result.end(),it->second.begin(),it->second.end());
        });
        std::ranges::sort(result);
        result.erase(std::unique(result.begin(),result.end()),result.end());
        return result;
    }
};
}
Outline trace(Shape loops,const Sheet& sheet,const Sweep& sweep,double reach) {
    Index index;
    for(auto i:sheet.sections) index.add(sweep,i);
    Outline o{std::move(loops)};
    for(auto& ring:o.loops) {
        auto& edges=o.edges.emplace_back();
        for(size_t i=0;i<ring.size();++i) {
            const XY p=along(ring[i],ring[(i+1)%ring.size()],.5);
            auto& e=edges.emplace_back();
            for(auto [a,b]:sheet.joins) if(distanceTo(p,a,b)<3*grid) e.join=true;
            double best=std::numeric_limits<double>::infinity();
            const auto consider=[&](size_t id) {
                const auto q=strip(sweep.sections[id]);
                double d=1e30;
                for(size_t j=0;j<4;++j) d=std::min(d,distanceTo(p,q[j],q[(j+1)%4]));
                if(folded(q)) d=std::min(d,distanceTo(p,q[0],q[2]));
                if(d>best+3*grid) return;
                if(d<best-3*grid) e.sections.clear();
                e.sections.push_back(id);
                best=std::min(d,best);
            };
            const double search=reach+3*grid;
            for(auto id:index.nearPoint(p,search)) consider(id);
            // A union may replace several source segments by one edge.
            // A spatial bin bounds lookup cost, never edge validity.
            if(best>search) {
                e.sections.clear();
                best=std::numeric_limits<double>::infinity();
                for(auto id:sheet.sections) consider(id);
            }
        }
    }
    return o;
}

namespace {
// A local ribbon contact component is indivisible. Separate projected
// overpasses before joining these components along ordinary approaches.
struct Partition {
    std::vector<size_t> parent,count;
    std::vector<std::set<size_t>> apart;
    explicit Partition(size_t n):parent(n),count(n,1),apart(n) {std::iota(parent.begin(),parent.end(),0);}
    size_t root(size_t i) {
        while(i!=parent[i]) i=parent[i]=parent[parent[i]];
        return i;
    }
    bool merge(size_t a,size_t b) {
        a=root(a); b=root(b);
        if(a==b) return true;
        if(apart[a].contains(b)) return false;
        if(count[a]<count[b]) std::swap(a,b);
        for(auto c:apart[b]) {
            apart[c].erase(b); apart[c].insert(a);
            apart[a].insert(c);
        }
        apart[b].clear();
        count[a]+=count[b]; parent[b]=a;
        return true;
    }
};
bool separated(const Ring& a,const Ring& b) {
    for(size_t j=0;j<4;++j) {
        auto p=a[j],q=a[(j+1)%4];
        if(std::ranges::all_of(b,[&](XY v){return orient(p,q,v)<0;})) return true;
    }
    return false;
}
}
std::optional<std::vector<Sheet>> outlines(const Sweep& sweep) {
    const auto& s=sweep.sections;
    Partition parts(s.size());
    Index index;
    using Pair=std::pair<size_t,size_t>;
    std::set<Pair> permitted;
    std::vector<Pair> neighbours;
    for(auto& h:sweep.hits) parts.merge(h.a,h.b);
    size_t start=0;
    for(size_t i=0;i<s.size();++i) {
        if(!i || s[i].curve!=s[i-1].curve) start=i;
        else neighbours.emplace_back(i-1,i);
        if(i>start+1 && (i+1==s.size() || s[i].curve!=s[i+1].curve) &&
           length(s[start].first.position-s[i].last.position)<1e-9 &&
           length(s[start].first.edge(1)-s[i].last.edge(1))<1e-9)
            neighbours.emplace_back(start,i);
        index.add(sweep,i);
    }
    for(auto p:neighbours) permitted.insert(p);
    for(const auto& [cell,ids]:index.bins) for(auto a:ids) for(auto b:ids) {
        if(b>=a) break;
        const auto& u=s[a]; const auto& v=s[b];
        if(cell.first!=Index::cell(std::max(u.low.x,v.low.x)) ||
           cell.second!=Index::cell(std::max(u.low.y,v.low.y)) ||
           u.low.x>v.high.x || v.low.x>u.high.x || u.low.y>v.high.y || v.low.y>u.high.y ||
           permitted.contains({b,a}) || parts.root(a)==parts.root(b)) continue;
        const auto qa=strip(u),qb=strip(v);
        if(separated(qa,qb) || separated(qb,qa)) continue;
        // Inside edges can fold back on a tight bend. The side tests
        // above only separate convex quads. Verify the actual footprints
        // before requiring separate sheets for a projected overlap.
        if(u.low.z<=v.high.z && v.low.z<=u.high.z) {
            Shape x,y;
            appendStrip(x,u);
            appendStrip(y,v);
            auto overlap=combine(x,Op::intersect,y);
            if(!overlap) return {};
            if(overlap->empty()) continue;
        }
        const auto first=parts.root(a),second=parts.root(b);
        parts.apart[first].insert(second);
        parts.apart[second].insert(first);
    }
    // Grow charts from contacts and stacked locations towards free
    // approaches. Cut only on a full cross-section away from junctions.
    std::vector<double> priority(s.size(),1e30);
    for(auto& h:sweep.hits) priority[h.a]=priority[h.b]=0;
    for(size_t i=0;i<s.size();++i) if(!parts.apart[parts.root(i)].empty()) priority[i]=0;
    for(size_t i=1;i<s.size();++i) if(s[i].curve==s[i-1].curve)
        priority[i]=std::min(priority[i],priority[i-1]+s[i].first.distance-s[i-1].first.distance);
    for(size_t i=s.size();i>1;--i) if(s[i-1].curve==s[i-2].curve)
        priority[i-2]=std::min(priority[i-2],priority[i-1]+s[i-1].last.distance-s[i-2].last.distance);
    std::stable_sort(neighbours.begin(),neighbours.end(),[&](Pair a,Pair b) {
        return priority[a.first]+priority[a.second]<priority[b.first]+priority[b.second];
    });
    std::vector<Pair> cuts;
    for(auto [a,b]:neighbours) if(!parts.merge(a,b)) cuts.emplace_back(a,b);
    std::map<size_t,Sheet> byRoot;
    for(size_t i=0;i<s.size();++i) byRoot[parts.root(i)].sections.push_back(i);
    for(auto [a,b]:cuts) {
        const auto& p=(a+1==b?s[a].last:s[a].first);
        for(auto i:{a,b}) byRoot[parts.root(i)].joins.emplace_back(p.edge(-1).xy(),p.edge(1).xy());
    }
    std::vector<Sheet> result;
    for(auto& [key,sheet]:byRoot) {
        Shape strips;
        for(auto id:sheet.sections) appendStrip(strips,s[id]);
        auto shape=combine(strips);
        if(!shape || shape->empty()) return {};
        // Intersections are rounded to the integer grid. Re-union the
        // rounded paths before tracing so a coincident sliver cannot
        // become a separate component on the next Boolean operation.
        if(shape->size()>1) {
            shape=combine(*shape);
            if(!shape || shape->empty()) return {};
        }
        sheet.sharp=trace(std::move(*shape),sheet,sweep,0);
        result.push_back(std::move(sheet));
    }
    return result;
}
std::optional<Growth> growCorners(std::span<const Sheet> sheets,double radius,double maxReach) {
    if(!(radius>=0 && radius<=20 && maxReach>0 && maxReach<=200)) return {};
    const double reach=std::min(maxReach,4*radius);
    struct Segment { XY a,b; bool join; const Sheet* owner; };
    std::vector<Segment> lines;
    Index index;
    std::vector<std::vector<std::pair<size_t,size_t>>> ranges;
    for(const auto& sheet:sheets) {
        auto& span=ranges.emplace_back();
        for(size_t k=0;k<sheet.sharp.loops.size();++k) {
            const auto& ring=sheet.sharp.loops[k];
            span.emplace_back(lines.size(),ring.size());
            for(size_t j=0;j<ring.size();++j) {
                XY a=ring[j],b=ring[(j+1)%ring.size()];
                Index::visit({std::min(a.x,b.x),std::min(a.y,b.y)},
                             {std::max(a.x,b.x),std::max(a.y,b.y)},
                             [&](auto key){index.bins[key].push_back(lines.size());});
                lines.push_back({a,b,sheet.sharp.edges[k][j].join,&sheet});
            }
        }
    }
    Growth growth{radius,reach,{}};
    for(size_t i=0;i<sheets.size();++i) {
        const auto& sheet=sheets[i];
        auto& patches=growth.patches.emplace_back();
        if(!radius) continue;
        for(auto [first,n]:ranges[i]) for(size_t j=0;j<n;++j) {
            const auto& in=lines[first+(j+n-1)%n];
            const auto& out=lines[first+j];
            const auto a=in.a,p=out.a,b=out.b;
            const double u=dist(p,a),v=dist(p,b);
            if(in.join || out.join || orient(a,p,b)>=-.01*u*v) continue;
            const double cosine=std::clamp(((p.x-a.x)*(b.x-p.x)+(p.y-a.y)*(b.y-p.y))/(u*v),-1.,1.);
            const double weight=std::sqrt((1+cosine)*.5);
            // Tangent distance of a circular fillet, in metres along the
            // two approaches. A sample boundary does not limit the radius.
            double r=std::min(reach,radius*std::sqrt((1-cosine)*.5)/std::max(1e-8,weight));
            if(r<.002) continue;
            struct Step { size_t id; XY q; double distance; };
            const double bend=std::min(.34,.4*std::acos(std::abs(cosine)));
            const double straight=std::cos(bend);
            auto walk=[&](bool reverse,XY direction,double d) {
                std::vector<Step> path;
                XY from=p;
                double length=0;
                for(size_t k=0;k<n && length<2.3*r;++k) {
                    const size_t id=first+(reverse?(j+n-1-k)%n:(j+k)%n);
                    const auto& side=lines[id];
                    XY to=reverse?side.a:side.b;
                    const double step=dist(from,to);
                    if(side.join || (to.x-from.x)*(direction.x-p.x)+(to.y-from.y)*(direction.y-p.y)
                                     <straight*d*step) break;
                    length+=step;
                    path.push_back({id,to,length});
                    from=to;
                }
                r=std::min(r,.44*length);
                return path;
            };
            auto back=walk(true,a,u),front=walk(false,b,v);
            if(r<.002) continue;
            // Only edges in front of the corner can obstruct the added
            // patch. Expand the sector by the allowed bend on each side.
            auto incident=[&](size_t id) {
                return std::ranges::any_of(back,[&](auto& s){return s.id==id;}) ||
                       std::ranges::any_of(front,[&](auto& s){return s.id==id;});
            };
            auto outside=[&](XY q,XY ray,double sign) {
                const double cross=sign*orient(p,ray,q);
                const double dot=(q.x-p.x)*(ray.x-p.x)+(q.y-p.y)*(ray.y-p.y);
                return straight*cross+std::sin(bend)*dot < -grid*dist(ray,p);
            };
            for(auto k:index.nearPoint(p,2.28*r)) {
                if(incident(k)) continue;
                auto [x,y,join,owner]=lines[k];
                // Reserve disjoint growth disks on opposite sides of a
                // gap between independent sheets, even at grazing angles.
                if(owner==&sheet && !join &&
                   ((outside(x,a,1) && outside(y,a,1)) || (outside(x,b,-1) && outside(y,b,-1)))) continue;
                r=std::min(r,.44*distanceTo(p,x,y));
            }
            if(r<.002) continue;
            if(cosine<.8 && std::getenv("ENGINE_TEST_ROUTE_TRACE"))
                std::fprintf(stderr,"Fillet %.3f %.3f turn %.1f deg radius %.3f m tangent %.3f m\n",
                    p.x,p.y,std::acos(cosine)*180/3.141592653589793,r*weight/std::sqrt((1-cosine)*.5),r);
            auto sample=[&](const auto& path,double distance) {
                auto it=std::ranges::lower_bound(path,distance,{},&Step::distance);
                double prev=it==path.begin()?0:std::prev(it)->distance;
                return along(it==path.begin()?p:std::prev(it)->q,it->q,(distance-prev)/(it->distance-prev));
            };
            // Replace the complete run between the tangencies. Close the
            // patch along the sampled contour so no short chord cuts across
            // a bend. Preserve the unmodified contour for the sharp view.
            auto chain=[&](const auto& path) {
                Ring points;
                for(auto& step:path) {
                    points.push_back(step.q);
                    if(step.distance>=r) break;
                }
                return points;
            };
            CornerPatch patch{p,r,chain(back)};
            auto& add=patch.ring;
            // Rational quadratic. On straight arms this is a circle. On
            // curved arms sample by arc length to match the local tangents.
            const int count=std::clamp(int(std::ceil(std::sqrt(r/.03))),4,30);
            // Retain the short first and last chords at the tangencies.
            const double step=1./std::clamp(int(std::ceil(std::sqrt(r/.015))),6,40);
            for(int k=0;k<=count;++k) {
                const double t=k==0?0.:k==count?1.:std::lerp(step,1-step,double(k-1)/(count-2));
                const double s=1-t,w=s*s+2*s*t*weight+t*t;
                XY x=sample(back,r*s*s/w),y=sample(front,r*t*t/w);
                XY q{x.x+y.x-p.x,x.y+y.y-p.y};
                if(k==0 || k==count) {
                    const auto& path=k==0?back:front;
                    auto last=std::ranges::lower_bound(path,r,{},&Step::distance);
                    const auto& side=lines[last->id];
                    const double d=dist(side.a,side.b);
                    if(side.a.x!=side.b.x && side.a.y!=side.b.y) {
                        patch.ends[k==0?0:1]={add.size(),{(side.b.y-side.a.y)/d,(side.a.x-side.b.x)/d}};
                    }
                }
                add.push_back(q);
            }
            auto tail=chain(front);
            add.insert(add.end(),tail.rbegin(),tail.rend());
            add.push_back(p);
            patches.push_back(std::move(patch));
        }
    }
    return growth;
}

std::vector<Sheet> mergeGrowth(std::span<const Sheet> sharpSheets,const Sweep& sweep,const Growth& growth) {
    std::vector<Sheet> sheets(sharpSheets.begin(),sharpSheets.end());
    const auto radius=growth.radius,reach=growth.reach;
    auto merge=[&](size_t i,const Shape& patches,Shape& blocked) {
        auto& sheet=sheets[i];
        if(!radius) {sheet.rounded=sheet.sharp; return true;}
        const auto& sharp=sheet.sharp.loops;
        auto components=[](const Shape& shape) {
            return std::ranges::count_if(shape,[](auto& ring){return area(ring)>0;});
        };
        const auto count=components(sharp);
        auto grown=combine(sharp,Op::unite,patches);
        if(!grown || components(*grown)!=count) return false;
        // Close only bounded voids of this connected sheet. Width and
        // area are sufficient rejection tests for fitting a radius-R disk.
        // If neither rules out a fit, leave the remaining island intact.
        Shape additions;
        for(const auto& ring:*grown) {
            const double size=-area(ring);
            if(size<=0 || count!=1) continue;
            auto [west,east]=std::ranges::minmax_element(ring,{},&XY::x);
            auto [south,north]=std::ranges::minmax_element(ring,{},&XY::y);
            if(std::min(east->x-west->x,north->y-south->y)>=2*radius &&
               size>=3.141592653589793*radius*radius) continue;
            Ring fill(ring.rbegin(),ring.rend());
            // A disconnected way can lie wholly inside a void. Never
            // cover it, even when it projects there from another level.
            bool occupied=false;
            for(const auto& other:sheets) if(&other!=&sheet) {
                auto overlap=combine({fill},Op::intersect,other.sharp.loops);
                if(!overlap) return false;
                if(!overlap->empty()) {occupied=true;break;}
            }
            if(!occupied) additions.push_back(std::move(fill));
        }
        // Second Boolean merge is local to the original contact partition.
        // Recompute loop topology, retaining all original pavement and
        // checking connected components independently of the hole count.
        grown->insert(grown->end(),additions.begin(),additions.end());
        auto result=combine(sharp,Op::unite,*grown);
        if(!result || components(*result)!=count) return false;
        auto loss=combine(sharp,Op::subtract,*result);
        if(!loss || !loss->empty()) {
            if(loss) blocked.insert(blocked.end(),loss->begin(),loss->end());
            if(std::getenv("ENGINE_TEST_ROUTE_TRACE")) std::fprintf(stderr,"Rounded loss %.12g\n",loss?area(*loss):-1.);
            return false;
        }
        sheet.rounded=trace(std::move(*result),sheet,sweep,reach);
        return true;
    };
    for(size_t i=0;i<sheets.size();++i) {
        // Retain the original boundary at any conflicted corners while
        // increasing the outward grid bias at the other tangencies.
        Shape blocked;
        sheets[i].rounded=sheets[i].sharp;
        for(double bias:{4.,16.,64.}) {
            Shape patches;
            for(const auto& patch:growth.patches.at(i)) {
                if(std::ranges::any_of(blocked,[&](const Ring& ring) {
                    return std::ranges::any_of(ring,[&](XY q){return dist(patch.corner,q)<=patch.reach+grid;});
                })) continue;
                auto& add=patches.emplace_back(patch.ring);
                for(const auto& end:patch.ends) {
                    const double pad=std::min(bias*grid,.01*patch.reach);
                    add[end.point].x+=end.outward.x*pad;
                    add[end.point].y+=end.outward.y*pad;
                }
                if(area(add)<0) std::ranges::reverse(add);
            }
            if(merge(i,patches,blocked)) break;
        }
    }
    return sheets;
}

bool roundCorners(std::span<Sheet> sheets,const Sweep& sweep,double radius,double maxReach) {
    auto growth=growCorners(sheets,radius,maxReach);
    if(!growth) return false;
    auto merged=mergeGrowth(sheets,sweep,*growth);
    for(size_t i=0;i<sheets.size();++i) sheets[i].rounded=std::move(merged[i].rounded);
    return true;
}
namespace {
struct Contribution { double d,z; bool rail; double edgeZ; };
Contribution nearest(XY p,const Section& s,bool rail,bool start,bool end) {
    Contribution best{std::numeric_limits<double>::infinity(),0,rail,0};
    auto consider=[&](Vec a,Vec b,Vec na,Vec nb) {
        const double t=parameter(p,a.xy(),b.xy());
        Vec q=a+(b-a)*t,n=na+(nb-na)*t;
        const double d=dist(q.xy(),p);
        if(d>best.d) return;
        // Transport the edge sample in its local plane. A plane shared
        // by all incident arms is then exact even on a grown corner.
        // A vertical local plane has no unique height at an offset.
        // The edge itself still provides one at the projected station.
        double z=q.z;
        if(n.z>1e-8) z+=((q.x-p.x)*n.x+(q.y-p.y)*n.y)/n.z;
        if(d<best.d || z<best.z) best={d,z,rail,q.z};
    };
    for(int k:{-1,1}) consider(s.first.edge(k),s.last.edge(k),s.first.up,s.last.up);
    auto cap=[&](const Station& v){consider(v.edge(-1),v.edge(1),v.up,v.up);};
    if(start) cap(s.first);
    if(end) cap(s.last);
    return best;
}
}
std::optional<Contours> heights(const Sheet& sheet,const Sweep& sweep,const Shape& samples,
                                std::span<const Mode> modes,double reach) {
    if(!std::isfinite(reach) || reach<0) reach=0;
    Index index;
    for(auto id:sheet.sections) index.add(sweep,id);
    auto& sections=sweep.sections;
    std::set<size_t> incident;
    for(auto& hit:sweep.hits) if(!hit.fold) {incident.insert(hit.a);incident.insert(hit.b);}
    const auto adjacent=[&](size_t a,size_t b) {
        return a<sections.size() && b<sections.size() && sections[a].curve==sections[b].curve &&
               std::ranges::binary_search(sheet.sections,b);
    };
    Contours result;
    for(auto& ring:samples) {
        auto& dst=result.emplace_back();
        for(auto p:ring) {
            std::vector<Contribution> votes;
            double low=0,high=0;
            size_t previous=sections.size();
            bool fixedRail=false;
            std::optional<double> fixed;
            // For a large neighbourhood visiting the sheet directly is
            // cheaper than enumerating empty spatial bins.
            const auto nearby=reach>100 ? sheet.sections : index.nearPoint(p,reach);
            for(auto id:nearby) {
                const auto& s=sections[id];
                bool start=!adjacent(id,id-1),end=!adjacent(id,id+1);
                const auto vote=nearest(p,s,s.curve<modes.size() && modes[s.curve]==Mode::rail,start,end);
                if(vote.d>=reach) continue;
                if((start || end) && vote.d<=3*grid) {
                    // A free approach end is a prescribed cross-section.
                    // A nearby branch may blend along the side, but must
                    // not warp this end away from the centreline pin.
                    if(!incident.contains(id)) {
                        auto cap=[&](const Station& v) {
                            Vec a=v.edge(-1),b=v.edge(1);
                            if(distanceTo(p,a.xy(),b.xy())<=3*grid)
                                fixed=std::lerp(a.z,b.z,parameter(p,a.xy(),b.xy()));
                        };
                        if(start) cap(s.first);
                        if(end) cap(s.last);
                    }
                    for(auto [a,b]:sheet.joins) {
                        auto match=[&](const Station& st) {
                            if(distanceTo(p,a,b)>3*grid || dist(st.edge(-1).xy(),a)>3*grid ||
                               dist(st.edge(1).xy(),b)>3*grid) return;
                            fixed=std::lerp(st.edge(-1).z,st.edge(1).z,parameter(p,a,b));
                        };
                        if(start) match(s.first);
                        if(end) match(s.last);
                    }
                }
                fixedRail|=vote.rail && vote.d<=3*grid;
                // Interpolate within the height range of this traversal.
                // A very short tilted section can otherwise extrapolate
                // its tangent plane far below the entire ribbon.
                if(previous+1!=id || sections[previous].curve!=s.curve) {
                    if(!votes.empty()) votes.back().z=std::clamp(votes.back().z,low,high);
                    votes.push_back(vote);
                    low=high=s.first.position.z;
                } else if(std::tie(vote.d,vote.z)<std::tie(votes.back().d,votes.back().z)) votes.back()=vote;
                for(double side:{-1.,1.}) {
                    const double a=s.first.edge(side).z,b=s.last.edge(side).z;
                    low=std::min({low,a,b});
                    high=std::max({high,a,b});
                }
                previous=id;
            }
            if(!votes.empty()) votes.back().z=std::clamp(votes.back().z,low,high);
            double sum=0,weight=0;
            for(auto v:votes) {
                if(fixedRail && (!v.rail || v.d>3*grid)) continue;
                const double t=v.d/reach,w=(1-t)*(1-t)*(1+2*t);
                sum+=v.z*w;
                weight+=w;
            }
            if(!fixed && (!(weight>0) || !std::isfinite(sum))) {
                // A grown edge may be outside the blending neighbourhood.
                // Project onto this sheet's own ribbon, never another
                // level. Use the actual edge height, without extending
                // a tangent plane across the unsupported distance.
                double best=std::numeric_limits<double>::infinity();
                for(auto id:sheet.sections) {
                    const auto& s=sections[id];
                    const auto v=nearest(p,s,s.curve<modes.size() && modes[s.curve]==Mode::rail,
                                         !adjacent(id,id-1),!adjacent(id,id+1));
                    if(v.d<best || (v.d==best && fixed && v.edgeZ<*fixed)) {
                        best=v.d;
                        fixed=v.edgeZ;
                    }
                }
                if(!fixed) return {};
            }
            dst.push_back({p.x,p.y,fixed?*fixed:sum/weight});
        }
    }
    return result;
}
}

} // namespace SimulatorSandbox
