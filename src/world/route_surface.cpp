#include "world/route_surface.hpp"
#include "world/route_spatial.hpp"
#include "world/route_timing.hpp"
#include "world/route_parallel.hpp"
#include <map>
#include <numeric>
#include <set>
#include <unordered_map>

namespace SimulatorSandbox {

namespace world::routes::pavement {
namespace {
using Edge=std::pair<Id,Id>;
constexpr Id none=~Id(0);
// Use the same point-on-edge predicate when inserting and flipping.
constexpr double onEdge=1e-9;
Edge edge(Id a,Id b) { return std::minmax(a,b); }
double distance(XY a,XY b) { return std::hypot(a.x-b.x,a.y-b.y); }
struct Incident { Id a=none,b=none; };

// An edge subdivision replaces both incident faces in one operation.
// Fixed edges carry their heights through every subsequent split.
struct Builder {
    Mesh m;
    struct EdgeHash {
        size_t operator()(Edge e) const {return size_t(e.first)*2654435761u+e.second;}
    };
    std::unordered_map<Edge,Incident,EdgeHash> adjacent;
    std::map<XY,Id> ids;
    std::set<Edge> locked;
    std::set<Edge> guides;
    Refinement cfg;
    XY xy(Id i) const {return m.vertices[i].xy();}
    // Only perimeter edges can snap a pin. During chord recovery any
    // edge can cross the chord. Rebuild the index between these phases
    // and discard it before filling the interior.
    using Cell=std::pair<int,int>;
    std::map<Cell,std::vector<Edge>> bins;
    // Used only while inserting the interior lattice. Face IDs survive
    // splits and flips. Index their new bounds and recheck live vertices
    // at lookup so old entries can only add harmless candidates.
    using FaceBins=std::unordered_map<std::uint64_t,std::vector<Id>>;
    std::optional<FaceBins> faceBins;
    bool recovering=false;
    static int bin(double x) {return int(std::floor(x/4));}
    template<class Visit>
    static void cells(XY a,XY b,Visit visit) {
        for(int y=bin(std::min(a.y,b.y)-grid);y<=bin(std::max(a.y,b.y)+grid);++y)
            for(int x=bin(std::min(a.x,b.x)-grid);x<=bin(std::max(a.x,b.x)+grid);++x)
                visit(Cell{x,y});
    }
    void indexEdge(Edge e) {
        cells(xy(e.first),xy(e.second),[&](Cell cell){bins[cell].push_back(e);});
    }
    void indexFace(Id i) {
        const auto [a,b,c]=m.faces[i];
        const XY low{std::min({xy(a).x,xy(b).x,xy(c).x}),std::min({xy(a).y,xy(b).y,xy(c).y})};
        const XY high{std::max({xy(a).x,xy(b).x,xy(c).x}),std::max({xy(a).y,xy(b).y,xy(c).y})};
        cells(low,high,[&](Cell cell){(*faceBins)[routeCellKey(cell.first,cell.second)].push_back(i);});
    }
    std::span<const Id> localFaces(XY p) {
        if(!faceBins) return {};
        auto it=faceBins->find(routeCellKey(bin(p.x),bin(p.y)));
        if(it==faceBins->end()) return {};
        // A point on a shared edge must see the same first face as
        // the exhaustive scan, irrespective of hash or insertion order.
        auto& ids=it->second;
        std::ranges::sort(ids);
        ids.erase(std::unique(ids.begin(),ids.end()),ids.end());
        return ids;
    }
    std::vector<Edge> candidates(XY a,XY b) const {
        std::vector<Edge> result;
        cells(a,b,[&](Cell cell) {
            auto it=bins.find(cell);
            if(it!=bins.end()) result.insert(result.end(),it->second.begin(),it->second.end());
        });
        // Preserve the original ordered traversal, including ties. Edges
        // removed by splits and flips are filtered against live topology.
        std::ranges::sort(result);
        result.erase(std::unique(result.begin(),result.end()),result.end());
        return result;
    }
    Id vertex(Vec p,bool fixed,bool boundary=false) {
        if(!std::isfinite(p.z)) return none;
        Id id=Id(m.vertices.size());
        auto [it,created]=ids.emplace(p.xy(),id);
        if(!created) {
            id=it->second;
            if(fixed && !m.fixed[id]) {
                m.vertices[id]=p;
                m.fixed[id]=1;
            }
            if(boundary) m.boundary[id]=1;
            return id;
        }
        if(id==none) return none;
        m.vertices.push_back(p);
        m.fixed.push_back(fixed);
        m.boundary.push_back(boundary);
        return id;
    }
    bool face(Id a,Id b,Id c,Id i=none) {
        if(a==none || b==none || c==none) return false;
        const double det=orient(xy(a),xy(b),xy(c));
        if(det==0) {
            if(std::getenv("ENGINE_TEST_ROUTE_TRACE")) std::fprintf(stderr,"Face det %.14g\n",det);
            return false;
        }
        if(det<0) std::swap(a,b);
        if(i==none) {
            if(m.faces.size()>=none) return false;
            i=Id(m.faces.size());
            m.faces.emplace_back();
        }
        m.faces[i]={a,b,c};
        if(faceBins) indexFace(i);
        for(auto e:{edge(a,b),edge(b,c),edge(c,a)}) {
            auto& inc=adjacent[e];
            if(inc.a==none) {
                inc.a=i;
                if(recovering) indexEdge(e);
            }
            else if(inc.b==none) inc.b=i;
            else return false;
        }
        return true;
    }
    void detach(Id i) {
        const auto [a,b,c]=m.faces[i];
        for(auto e:{edge(a,b),edge(b,c),edge(c,a)}) {
            auto it=adjacent.find(e);
            auto& inc=it->second;
            if(inc.a==i) inc.a=inc.b;
            inc.b=none;
            if(inc.a==none) adjacent.erase(it);
        }
    }
    Id opposite(Edge e,Id i) const {
        for(auto v:m.faces[i]) if(v!=e.first && v!=e.second) return v;
        return none;
    }
    bool split(Edge e,Id id) {
        const auto [a,b]=e;
        if(id==a || id==b) return true;
        if(id==none) return false;
        const auto inc=adjacent.at(e);
        if(locked.erase(e)) for(auto part:{edge(a,id),edge(id,b)}) {
            locked.insert(part);
            if(!recovering && !bins.empty()) indexEdge(part);
        }
        if(guides.erase(e)) {guides.insert(edge(a,id));guides.insert(edge(id,b));}
        for(auto i:{inc.a,inc.b}) if(i!=none) {
            auto c=opposite(e,i);
            detach(i);
            if(!face(a,id,c,i) || !face(id,b,c)) {
                if(std::getenv("ENGINE_TEST_ROUTE_TRACE")) for(auto v:{a,id,b,c})
                    std::fprintf(stderr,"Split vertex %u %.14f %.14f %.10f\n",v,xy(v).x,xy(v).y,m.vertices[v].z);
                return false;
            }
        }
        return true;
    }
    bool replaceDiagonal(Id pivot,Id other,Edge e) const {
        const auto [a,b]=e;
        const auto from=xy(pivot),to=xy(other);
        const double da=orient(from,to,xy(a)),db=orient(from,to,xy(b));
        if((da<0)==(db<0) || std::min(std::abs(da),std::abs(db))<=onEdge*distance(from,to)) return false;
        auto cot=[&](Id k) {
            const auto u=xy(a),v=xy(b),p=xy(k);
            return ((u.x-p.x)*(v.x-p.x)+(u.y-p.y)*(v.y-p.y))/std::abs(orient(u,v,p));
        };
        return cot(pivot)+cot(other)<-1e-8;
    }
    // Bowyer-Watson insertion. Find the cavity first, then connect its
    // rim to the site once. Never construct the intermediate diagonals.
    std::vector<Id> cavity;
    std::vector<Edge> rim;
    bool fan(Id start,Id site) {
        cavity.assign(1,start);
        rim.clear();
        for(size_t n=0;n<cavity.size();++n) {
            const Id i=cavity[n];
            const auto [a,b,c]=m.faces[i];
            for(auto e:{edge(a,b),edge(b,c),edge(c,a)}) {
                const auto inc=adjacent.at(e);
                const Id j=inc.a==i?inc.b:inc.a;
                if(j!=none && std::ranges::find(cavity,j)!=cavity.end()) continue;
                if(j!=none && !locked.contains(e) && replaceDiagonal(site,opposite(e,j),e)) {
                    cavity.push_back(j);
                } else rim.push_back(e);
            }
        }
        // A constrained pocket can wrap around a pin. In that case
        // keep the pin and split only the containing triangle first.
        if(rim.size()!=cavity.size()+2) {
            auto [a,b,c]=m.faces[start];
            detach(start);
            return face(a,b,site,start) && face(b,c,site) && face(c,a,site) &&
                legalize(site,{edge(a,b),edge(b,c),edge(c,a)});
        }
        for(auto i:cavity) detach(i);
        for(size_t n=0;n<rim.size();++n) {
            auto [a,b]=rim[n];
            if(!face(a,b,site,n<cavity.size()?cavity[n]:none)) return false;
        }
        return true;
    }
    // Local repairs after splitting an existing edge or crossing.
    bool legalize(Id site,std::vector<Edge> pending) {
        while(!pending.empty()) {
            auto e=pending.back();
            pending.pop_back();
            auto it=adjacent.find(e);
            if(it==adjacent.end() || locked.contains(e)) continue;
            auto [i,j]=it->second;
            if(j==none) continue;
            Id pivot=site==none?opposite(e,i):site;
            if(opposite(e,i)!=pivot) std::swap(i,j);
            if(opposite(e,i)!=pivot) continue;
            Id other=opposite(e,j);
            auto [a,b]=e;
            // A rounded projection of a rim pin can be a few ulps off
            // the line. Never replace two good faces with a diagonal
            // that runs through an existing pin. Both pins stay in place.
            if(!replaceDiagonal(pivot,other,e) || adjacent.contains(edge(pivot,other))) continue;
            detach(i); detach(j);
            if(!face(pivot,other,a,i) || !face(pivot,other,b,j)) return false;
            pending.push_back(edge(a,other));
            pending.push_back(edge(b,other));
            if(site==none) {
                pending.push_back(edge(a,pivot));
                pending.push_back(edge(b,pivot));
            }
        }
        return true;
    }
    bool bisect(Edge e,Id id) {
        std::vector<Edge> pending;
        auto [i,j]=adjacent.at(e);
        for(Id f:{i,j}) if(f!=none) {
            Id k=opposite(e,f);
            pending.push_back(edge(k,e.first));
            pending.push_back(edge(k,e.second));
        }
        return split(e,id) && legalize(id,std::move(pending));
    }
    Id hint=0;
    Id insert(Vec p,bool boundary=false,bool fixed=true) {
        if(!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) return none;
        if(ids.contains(p.xy())) return vertex(p,fixed,boundary);
        // Contour vertices use the integer grid. Evaluate a constraint
        // ending on that same cross-section on the quantized edge, too.
        // Keep the source alignment and its end stations untouched.
        if(fixed && !boundary) for(auto e:candidates(p.xy(),p.xy())) {
            if(!locked.contains(e)) continue;
            Vec a=m.vertices[e.first],b=m.vertices[e.second];
            if(p.x<std::min(a.x,b.x)-grid || p.x>std::max(a.x,b.x)+grid ||
               p.y<std::min(a.y,b.y)-grid || p.y>std::max(a.y,b.y)+grid) continue;
            Vec d=b-a;
            const double t=std::clamp(((p.x-a.x)*d.x+(p.y-a.y)*d.y)/(d.x*d.x+d.y*d.y),0.,1.);
            auto q=a+d*t;
            if(distance(q.xy(),p.xy())>grid) continue;
            // The cleared common rim already owns the height at this
            // endpoint, including any terrain correction at a window cut.
            p=q;
            break;
        }
        // Consecutive sites in a scanline usually share a face. A walk
        // may meet a hole. Try local faces before the exhaustive fallback.
        Id i=hint;
        std::span<const Id> nearby;
        for(size_t attempt=0;attempt<32+nearby.size()+m.faces.size();++attempt) {
            if(attempt>=32) {
                if(attempt==32) nearby=localFaces(p.xy());
                const auto n=attempt-32;
                i=n<nearby.size()?nearby[n]:Id(n-nearby.size());
                const auto [a,b,c]=m.faces[i];
                if((xy(a).x<p.x-grid && xy(b).x<p.x-grid && xy(c).x<p.x-grid) ||
                   (xy(a).x>p.x+grid && xy(b).x>p.x+grid && xy(c).x>p.x+grid) ||
                   (xy(a).y<p.y-grid && xy(b).y<p.y-grid && xy(c).y<p.y-grid) ||
                   (xy(a).y>p.y+grid && xy(b).y>p.y+grid && xy(c).y>p.y+grid)) continue;
            }
            auto f=m.faces[i];
            std::optional<Edge> side;
            bool outside=false;
            for(int j=0;j<3;++j) {
                Id a=f[j],b=f[(j+1)%3];
                double d=orient(xy(a),xy(b),p.xy());
                // A conservative bound avoids a hypot for points far
                // from the edge. Keep the exact predicate near the line.
                double bound=(std::abs(xy(a).x-xy(b).x)+std::abs(xy(a).y-xy(b).y))*onEdge*2;
                double eps=std::abs(d)>bound?0:distance(xy(a),xy(b))*onEdge;
                if(d < -eps) {
                    if(attempt<32) {
                        auto inc=adjacent.at(edge(a,b));
                        Id next=inc.a==i?inc.b:inc.a;
                        if(next==none) attempt=31;
                        else i=next;
                    }
                    outside=true; break;
                }
                if(std::abs(d)<=eps) side=edge(a,b);
            }
            if(outside) continue;
            hint=i;
            // A previous cut can land on the endpoint to roundoff.
            // All controls sharing a site are combined before recovery.
            for(Id k:f) if(distance(xy(k),p.xy())<=onEdge) {
                if(boundary && !m.boundary[k]) return none;
                return vertex({xy(k).x,xy(k).y,p.z},fixed,boundary);
            }
            if(side) {
                const auto [a,b]=*side;
                bool rim=adjacent.at(*side).b==none;
                if(boundary && !rim) return none;
                if(locked.contains(*side) && !boundary) {
                    const double t=distance(p.xy(),xy(a))/distance(xy(a),xy(b));
                    p.z=std::lerp(m.vertices[a].z,m.vertices[b].z,t);
                }
                Id id=vertex(p,fixed,rim);
                return bisect(*side,id)?id:none;
            }
            if(boundary) return none;
            Id id=vertex(p,fixed);
            return fan(i,id)?id:none;
        }
        if(std::getenv("ENGINE_TEST_ROUTE_TRACE")) std::fprintf(stderr,"Outside %.13f %.13f\n",p.x,p.y);
        return none;
    }
    // Replace the triangles traversed by an unconstrained chord using
    // their existing sites. Cutting each diagonal at the chord creates
    // arbitrarily close pairs on the inside of a tight bend.
    bool recover(Id first,Id last,const std::vector<std::pair<Edge,double>>& cuts,bool guide) {
        std::set<Id> cavity;
        std::array<std::vector<Id>,2> sides{{{first},{first}}};
        for(auto [e,t]:cuts) {
            const auto inc=adjacent.at(e);
            if(inc.b==none) return false;
            cavity.insert(inc.a); cavity.insert(inc.b);
            for(Id i:{e.first,e.second}) {
                auto& chain=sides[orient(xy(first),xy(last),xy(i))>0];
                if(chain.back()!=i) chain.push_back(i);
            }
        }
        if(cavity.size()!=cuts.size()+1) return false;
        std::vector<FaceIds> replacement;
        for(size_t side=0;side<sides.size();++side) {
            auto& chain=sides[side];
            chain.push_back(last);
            // Choose the empty-circle apex of each subpolygon. The
            // two chains are monotone in the order of the crossed edges.
            std::vector<std::pair<size_t,size_t>> todo{{0,chain.size()-1}};
            while(!todo.empty()) {
                auto [lo,hi]=todo.back();
                todo.pop_back();
                const auto a=xy(chain[lo]),b=xy(chain[hi]);
                double best=std::numeric_limits<double>::infinity();
                size_t apex=lo;
                for(size_t j=lo+1;j<hi;++j) {
                    const auto p=xy(chain[j]);
                    const double area=orient(a,b,p)*(side?1.:-1.);
                    if(!(area>0)) continue;
                    const double cot=((a.x-p.x)*(b.x-p.x)+(a.y-p.y)*(b.y-p.y))/area;
                    if(cot<best) {apex=j;best=cot;}
                }
                if(apex==lo) return false;
                replacement.push_back({chain[lo],chain[hi],chain[apex]});
                if(apex>lo+1) todo.emplace_back(lo,apex);
                if(hi>apex+1) todo.emplace_back(apex,hi);
            }
        }
        if(replacement.size()!=cavity.size()) return false;
        for(auto i:cavity) detach(i);
        auto next=cavity.begin();
        for(auto f:replacement) if(!face(f[0],f[1],f[2],*next++)) return false;
        locked.insert(edge(first,last));
        if(guide) guides.insert(edge(first,last));
        return true;
    }
    // Test a gap between consecutive boundary crossings. The line can
    // leave a concave sheet and enter it again, including across a hole.
    bool outsideSheet(Id first,Id last) const {
        if(!m.boundary[first] || !m.boundary[last]) return false;
        const auto p=(m.vertices[first]+m.vertices[last])*.5;
        bool inside=false;
        for(const auto& [e,inc]:adjacent) {
            if(inc.b!=none) continue;
            const auto u=xy(e.first),v=xy(e.second);
            if((u.y>p.y)==(v.y>p.y)) continue;
            if(std::lerp(u.x,v.x,(p.y-u.y)/(v.y-u.y))>p.x) inside=!inside;
        }
        return !inside;
    }
    bool constrain(Id first,Id last,bool guide,bool piece=false) {
        // A collapsed control is already represented by its single pin.
        if(first==last) return true;
        const Vec a=m.vertices[first],b=m.vertices[last];
        const auto failed=[](const char* stage) {
            if(std::getenv("ENGINE_TEST_ROUTE_TRACE")) std::fprintf(stderr,"Edge recovery at %s\n",stage);
            return false;
        };
        const double len=distance(a.xy(),b.xy());
        if(!(len>0)) return failed("length");
        if(adjacent.contains(edge(first,last))) {
            if(guide && !locked.contains(edge(first,last))) guides.insert(edge(first,last));
            locked.insert(edge(first,last));
            return true;
        }
        std::map<double,Id> path{{0,first},{1,last}};
        // Splitting the crossed sides of a triangle in sequence creates
        // the required edge inside it, even at existing constraints.
        std::vector<std::pair<Edge,double>> cuts;
        if(!recovering) {
            for(auto& [e,inc]:adjacent) indexEdge(e);
            recovering=true;
        }
        // A missing subsegment already has snapped endpoints. Resolve
        // its true crossings instead of snapping to a nearby parallel pin.
        const double tolerance=piece?onEdge:grid;
        for(auto e:candidates(a.xy(),b.xy())) {
            if(!adjacent.contains(e)) continue;
            auto [i,j]=e;
            double u=orient(a.xy(),b.xy(),xy(i)),v=orient(a.xy(),b.xy(),xy(j));
            // The contour and guide endpoints share the micrometre grid.
            // Reuse a knot at that precision on every incident edge to
            // avoid splitting the same crossing twice a few nm apart.
            if(std::abs(u)<=tolerance*len || std::abs(v)<=tolerance*len) {
                for(auto k:{i,j}) {
                    if(std::abs(orient(a.xy(),b.xy(),xy(k)))>tolerance*len) continue;
                    double t=((xy(k).x-a.x)*(b.x-a.x)+(xy(k).y-a.y)*(b.y-a.y))/(len*len);
                    if(t<=0 || t>=1 || k==first || k==last) continue;
                    // This chord passes through an existing control
                    // point. Use it as an interpolation knot on both
                    // sides instead of requesting a second height.
                    if(!m.fixed[k]) {
                        m.vertices[k].z=std::lerp(a.z,b.z,t);
                        m.fixed[k]=1;
                    }
                    path[t]=k;
                }
            } else if((u<0)!=(v<0)) {
                double d=orient(xy(i),xy(j),a.xy()),f=orient(xy(i),xy(j),b.xy());
                if(d*f<0 && i!=first && i!=last && j!=first && j!=last)
                    cuts.emplace_back(e,d/(d-f));
            }
        }
        std::ranges::sort(cuts,{},&std::pair<Edge,double>::second);
        if(path.size()==2 && !cuts.empty() &&
           std::ranges::none_of(cuts,[&](auto& cut){return locked.contains(cut.first);}))
            return recover(first,last,cuts,guide) || failed("cavity");
        std::vector<Edge> affected;
        const auto knots=path;
        for(auto [e,t]:cuts) {
            auto p=a+(b-a)*t;
            auto right=knots.upper_bound(t);
            if(right!=knots.end() && right!=knots.begin()) {
                auto left=std::prev(right);
                p.z=std::lerp(m.vertices[left->second].z,m.vertices[right->second].z,
                             (t-left->first)/(right->first-left->first));
            }
            if(locked.contains(e)) {
                auto [i,j]=e;
                const double k=distance(p.xy(),xy(i))/distance(xy(i),xy(j));
                const double z=std::lerp(m.vertices[i].z,m.vertices[j].z,k);
                // Cross-slope samples overlap on the inside of a bend.
                // Give their shared site one height. The perimeter and
                // rail heads take precedence over a road guide.
                // Track centre offsets on two different traversals
                // describe the same bed at a diamond. Interpolate both
                // contributions at the actual crossing, just as on the
                // outline. Neither running curve is shortened or moved.
                const bool rim=adjacent.at(e).b==none;
                if(rim || (guide && !guides.contains(e))) p.z=z;
                else p.z=std::midpoint(p.z,z);
            }
            auto id=vertex(p,true,adjacent.at(e).b==none);
            auto [i,j]=adjacent.at(e);
            for(Id f:{i,j}) if(f!=none) {
                Id c=opposite(e,f);
                affected.push_back(edge(c,e.first));
                affected.push_back(edge(c,e.second));
                affected.push_back(edge(c,id));
            }
            if(!split(e,id)) return failed("split");
            path[t]=id;
        }
        Id prev=first;
        for(auto [t,i]:path) if(i!=prev) {
            auto e=edge(prev,i);
            if(!adjacent.contains(e)) {
                if(outsideSheet(prev,i)) {
                    // The cut sites on both rims stay pinned. There is
                    // no triangle between them to carry a constraint.
                    if(std::getenv("ENGINE_TEST_ROUTE_TRACE"))
                        std::fprintf(stderr,"Constraint gap outside sheet %.9g m\n",distance(xy(prev),xy(i)));
                    prev=i;
                    continue;
                }
                // A knot within tolerance of a long chord can change the
                // actual edge walk. Recover only the missing subsegment.
                if(!piece && path.size()>2 && constrain(prev,i,guide,true)) {
                    prev=i;
                    continue;
                }
                if(std::getenv("ENGINE_TEST_ROUTE_TRACE"))
                    std::fprintf(stderr,"Missing chain %u %u rims %d %d cuts %zu path %zu guide %d %.14f %.14f to %.14f %.14f\n",
                        prev,i,int(m.boundary[prev]),int(m.boundary[i]),cuts.size(),path.size(),int(guide),
                        xy(prev).x,xy(prev).y,xy(i).x,xy(i).y);
                return failed("chain");
            }
            if(guide && !locked.contains(e)) guides.insert(e);
            locked.insert(e);
            prev=i;
        }
        // All pieces of the constraint must be locked before changing
        // the adjacent diagonals of its cut triangles.
        return legalize(none,std::move(affected)) || failed("legalize");
    }
    bool fill(const Ground* terrain) {
        const double h=cfg.maxEdge, pitch=.75*h,dy=pitch*std::sqrt(.75);
        // Emit each fixed edge's sites once, in canonical order so that
        // neighbouring charts get identical stations on the common cut.
        const std::vector<Edge> segments(locked.begin(),locked.end());
        for(auto [a,b]:segments) {
            if(xy(b)<xy(a)) std::swap(a,b);
            Vec from=m.vertices[a],to=m.vertices[b];
            const double length=distance(from.xy(),to.xy());
            const auto count=size_t(std::ceil(length/pitch));
            Id prev=a;
            for(size_t k=1;k<count;++k) {
                auto e=edge(prev,b);
                const double t=double(k)/count;
                auto id=vertex(from+(to-from)*t,true,adjacent.at(e).b==none);
                if(id==prev || id==b || id==none || !bisect(e,id)) return false;
                prev=id;
            }
        }
        // A short scan is cheaper than building an index on small sheets.
        if(m.faces.size()>4096) {
            faceBins.emplace();
            for(Id i=0;i<m.faces.size();++i) indexFace(i);
        }
        // Scan only occupied rows. Crossing pairs handle islands and
        // separate components. Reserve space around the fixed samples.
        std::map<int64_t,std::vector<double>> spans;
        std::map<int64_t,std::vector<Edge>> nearby;
        for(auto e:locked) {
            XY a=xy(e.first),b=xy(e.second);
            if(a.y>b.y) std::swap(a,b);
            auto first=int64_t(std::ceil(a.y/dy)),last=int64_t(std::ceil(b.y/dy));
            if(adjacent.at(e).b==none) for(auto row=first;row<last;++row)
                spans[row].push_back(std::lerp(a.x,b.x,(double(row)*dy-a.y)/(b.y-a.y)));
            for(auto row=first-1;row<=last;++row) nearby[row].push_back(e);
        }
        for(auto& [row,xs]:spans) {
            std::ranges::sort(xs);
            if(xs.size()%2) return false;
            const double y=double(row)*dy,offset=(row%2!=0)?.5:0;
            const auto& sides=nearby.at(row);
            for(size_t j=0;j<xs.size();j+=2) {
                double start=std::ceil(xs[j]/pitch-offset)+offset;
                for(double col=start;col*pitch<xs[j+1];++col) {
                    const double x=col*pitch;
                    auto close=[&](Edge e) {
                        auto a=xy(e.first),b=xy(e.second);
                        if(x<std::min(a.x,b.x)-.22*h || x>std::max(a.x,b.x)+.22*h) return false;
                        const double dx=b.x-a.x,dy=b.y-a.y;
                        const double t=std::clamp(((x-a.x)*dx+(y-a.y)*dy)/(dx*dx+dy*dy),0.,1.);
                        return std::hypot(x-a.x-t*dx,y-a.y-t*dy)<.22*h;
                    };
                    if(std::ranges::any_of(sides,close)) continue;
                    if(insert({x,y,0},false,false)==none) return false;
                }
            }
        }
        faceBins.reset();
        // A clipped row or narrow channel can leave an overlong diagonal.
        // Cut these exceptions once without propagating midpoint chains.
        std::vector<std::pair<double,Edge>> gaps;
        for(auto [e,inc]:adjacent) {
            const double d=distance(xy(e.first),xy(e.second));
            if(d>h+1e-8) gaps.emplace_back(-d,e);
        }
        std::ranges::sort(gaps);
        for(auto [d,e]:gaps) if(adjacent.contains(e)) {
            auto mid=(m.vertices[e.first]+m.vertices[e.second])*.5;
            // Split longest first. Flipping across an adjacent gap here
            // can replace it with another long edge outside this list.
            if(!split(e,vertex(mid,false))) return false;
        }
        // A diagonal between two different constraints has no free
        // degree of freedom. If it crosses a ridge, put a free site at
        // the worst witness before the single solve. Leave prescribed
        // seams, rails and outlines untouched.
        if(terrain) {
            std::vector<std::pair<Edge,Vec>> sites;
            for(auto [e,inc]:adjacent) {
                if(!m.fixed[e.first] || !m.fixed[e.second] || locked.contains(e)) continue;
                const Vec a=m.vertices[e.first],b=m.vertices[e.second];
                Ground::Overlap worst{a,0};
                terrain->overlaps({a,b,a},[&](const Ground::Cut& cut) {
                    for(int i=0;i<cut.count;++i)
                        if(cut.vertices[i].deficit>worst.deficit) worst=cut.vertices[i];
                });
                if(worst.deficit>1e-6) sites.emplace_back(e,worst.point);
            }
            // A peak may be wholly inside a triangle with three pins.
            // Plan the interior site on the original triangulation too.
            // A face receiving an edge site already has a free vertex.
            std::ranges::sort(sites,{},&std::pair<Edge,Vec>::first);
            const auto planned=[&](Edge e) {
                return std::ranges::binary_search(sites,e,{},&std::pair<Edge,Vec>::first);
            };
            const Id original=Id(m.faces.size());
            for(Id i=0;i<original;++i) {
                const auto [a,b,c]=m.faces[i];
                if(!m.fixed[a] || !m.fixed[b] || !m.fixed[c] ||
                   planned(edge(a,b)) || planned(edge(b,c)) || planned(edge(c,a))) continue;
                Ground::Overlap worst{};
                terrain->overlaps(m.facet(m.faces[i]),[&](const Ground::Cut& cut) {
                    for(int j=0;j<cut.count;++j) {
                        const auto& hit=cut.vertices[j];
                        const XY p=hit.point.xy();
                        if(hit.deficit>worst.deficit && orient(xy(a),xy(b),p)>1e-13 &&
                           orient(xy(b),xy(c),p)>1e-13 && orient(xy(c),xy(a),p)>1e-13) worst=hit;
                    }
                });
                if(worst.deficit<=1e-6) continue;
                const Id id=vertex(worst.point,false);
                detach(i);
                if(!face(a,b,id,i) || !face(b,c,id) || !face(c,a,id)) return false;
            }
            for(auto [e,p]:sites) if(!split(e,vertex(p,false))) return false;
        }
        for(auto [e,inc]:adjacent)
            if(distance(xy(e.first),xy(e.second))>h+1e-8) {
                if(std::getenv("ENGINE_TEST_ROUTE_TRACE")) std::fprintf(stderr,
                    "Long diagonal %.6g %.6g to %.6g %.6g, %zu gaps\n",
                    xy(e.first).x,xy(e.first).y,xy(e.second).x,xy(e.second).y,gaps.size());
                return false;
            }
        return true;
    }
};
}

std::optional<Mesh> refine(const Contours& loops,std::span<const Constraint> lines,Refinement cfg,const Ground* terrain) {
    Builder b;
    b.cfg=cfg;
    if(!(cfg.maxEdge>=grid && std::isfinite(cfg.maxEdge))) return {};
    Shape shape;
    std::map<XY,Vec> prescribed;
    for(auto& loop:loops) {
        auto& ring=shape.emplace_back();
        for(auto p:loop) {
            if(!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) return {};
            p.x=std::round(p.x/grid)*grid; p.y=std::round(p.y/grid)*grid;
            ring.push_back(p.xy());
            auto [it,added]=prescribed.emplace(p.xy(),p);
            // Quantized rims share one site. Preserve clearance on both.
            if(!added) it->second.z=std::max(it->second.z,p.z);
        }
    }
    auto base=triangulate(shape);
    if(!base) return {};
    for(auto& t:*base) {
        FaceIds ids;
        for(int i=0;i<3;++i) {
            auto it=prescribed.find(t[i]);
            if(it==prescribed.end()) return {};
            ids[i]=b.vertex(it->second,true,true);
        }
        if(!b.face(ids[0],ids[1],ids[2])) return {};
    }
    // A triangulator may elide collinear boundary samples with distinct
    // heights. Recover every one before pinning the perimeter.
    for(auto& [p,v]:prescribed) if(!b.ids.contains(p) && b.insert(v,true)==none) return {};
    for(auto& [e,inc]:b.adjacent) if(inc.b==none) {
        b.locked.insert(e);
        b.indexEdge(e);
    }
    // Recover the Delaunay neighbourhood around the control points first.
    // Otherwise intersecting the long diagonals of the initial contour
    // creates dense chains of nearly coincident cuts along each rail.
    auto reject=[&](const char* reason)->std::optional<Mesh> {
        if(std::getenv("ENGINE_TEST_ROUTE_TRACE")) std::fprintf(stderr,"Mesh rejected at %s with %zu vertices\n",reason,b.m.vertices.size());
        return {};
    };
    std::vector<std::pair<Id,Id>> endpoints;
    endpoints.reserve(lines.size());
    // Consolidate coincident endpoints on this sheet once. The cleared
    // rim owns its elevation. A rail pin takes priority over road guides,
    // and peers interpolate equally, independent of insertion order.
    struct Control { double sum=0; size_t count=0; bool guide=true; };
    std::map<Id,Control> controls;
    const auto contribute=[&](Id id,double z,bool guide) {
        if(b.m.boundary[id]) return;
        auto& control=controls[id];
        if(guide && !control.guide) return;
        if(!guide && control.guide) control={0,0,false};
        control.sum+=z;
        ++control.count;
    };
    // A rail pin or approach guide may overhang the rounded rim at a tight
    // bend. Terminate it at the first rim crossing from its inside end.
    auto clipGuide=[&](Vec from,Vec to) {
        double nearest=2;
        Vec cut{};
        for(auto [i,j]:b.locked) {
            const auto a=b.m.vertices[i],c=b.m.vertices[j];
            const double u=orient(from.xy(),to.xy(),a.xy()),v=orient(from.xy(),to.xy(),c.xy());
            const double x=orient(a.xy(),c.xy(),from.xy()),y=orient(a.xy(),c.xy(),to.xy());
            if(u==v || x==y || u*v>0 || x*y>0) continue;
            const double t=x/(x-y);
            if(t<=1e-10 || t>=nearest) continue;
            nearest=t;
            cut=a+(c-a)*(u/(u-v));
        }
        return nearest<=1?b.insert(cut):none;
    };
    for(auto line:lines) {
        auto first=b.insert(line.a),last=b.insert(line.b);
        if(first!=none && last==none) last=clipGuide(line.a,line.b);
        if(first==none && last!=none) first=clipGuide(line.b,line.a);
        if(first!=none && last!=none) {
            contribute(first,line.a.z,line.guide);
            contribute(last,line.b.z,line.guide);
            endpoints.emplace_back(first,last);
            continue;
        }
        if(std::getenv("ENGINE_TEST_ROUTE_TRACE")) std::fprintf(stderr,
            "Anchor %.10f %.10f %.10f to %.10f %.10f %.10f\n",
            line.a.x,line.a.y,line.a.z,line.b.x,line.b.y,line.b.z);
        return reject("anchor");
    }
    b.bins.clear();
    for(auto& [id,c]:controls) b.m.vertices[id].z=c.sum/double(c.count);
    for(size_t i=0;i<endpoints.size();++i) {
        const auto [first,last]=endpoints[i];
        if(b.constrain(first,last,lines[i].guide)) continue;
        auto line=Constraint{b.m.vertices[first],b.m.vertices[last]};
        if(std::getenv("ENGINE_TEST_ROUTE_TRACE")) std::fprintf(stderr,
            "Constraint %.12f %.12f %.12f to %.12f %.12f %.12f\n",
            line.a.x,line.a.y,line.a.z,line.b.x,line.b.y,line.b.z);
        return reject("constraint");
    }
    b.recovering=false;
    b.bins.clear();
    if(!b.fill(terrain)) return reject("fill");
    double sum=0;
    for(auto& f:b.m.faces) sum+=.5*orient(b.xy(f[0]),b.xy(f[1]),b.xy(f[2]));
    if(std::abs(sum-area(shape))>std::max(1.,sum)*1e-8) return {};
    return std::move(b.m);
}
std::vector<Constraint> anchors(const Sheet& sheet,const Sweep& sweep,
                                std::span<const Mode> modes,double gauge) {
    std::vector<Constraint> lines;
    std::set<size_t> junction,embedded;
    for(auto& h:sweep.hits) {
        if(h.fold) continue;
        junction.insert(h.a); junction.insert(h.b);
        auto a=modes[sweep.sections[h.a].curve],b=modes[sweep.sections[h.b].curve];
        if(a!=b) embedded.insert(a==Mode::rail?h.a:h.b);
    }
    auto crossSection=[&](Station p) {
        lines.push_back({p.position,p.edge(-.92),true});
        lines.push_back({p.position,p.edge(.92),true});
    };
    for(auto id:sheet.sections) {
        const auto& s=sweep.sections[id];
        if(modes[s.curve]==Mode::rail) {
            for(double offset:{-.5*gauge,.5*gauge})
                lines.push_back({s.first.edge(offset/s.first.halfWidth),s.last.edge(offset/s.last.halfWidth)});
            if(embedded.contains(id)) {
                // Constrain the full steel width and the panel between
                // the running faces. A single pinned edge lets the road
                // tilt through the neighbouring side of a banked head.
                for(double sign:{-1.,1.}) {
                    double offset=sign*(.5*gauge+railHeadWidth);
                    lines.push_back({s.first.edge(offset/s.first.halfWidth),s.last.edge(offset/s.last.halfWidth)});
                }
                for(auto& p:{s.first,s.last})
                    lines.push_back({p.edge(-.5*gauge/p.halfWidth),p.edge(.5*gauge/p.halfWidth)});
            }
            continue;
        }
        // Keep the junction interior free. Constrain the approach across
        // its width, with a second row to retain the incoming derivative.
        if(junction.contains(id)) continue;
        auto atEnd=[&](size_t neighbour,const Station& end,const Station& inside) {
            const bool cut=!std::ranges::binary_search(sheet.sections,neighbour) ||
                           sweep.sections[neighbour].curve!=s.curve;
            if(!cut && !junction.contains(neighbour)) return;
            if(!cut) crossSection(end);
            crossSection(inside);
        };
        atEnd(id-1,s.first,s.last);
        atEnd(id+1,s.last,s.first);
        if(s.first.role!=Role::ground || s.last.role!=Role::ground ||
           std::floor(s.first.distance/5)!=std::floor(s.last.distance/5))
            lines.push_back({s.first.position,s.last.position,true});
    }
    std::stable_partition(lines.begin(),lines.end(),[](auto& line){return !line.guide;});
    return lines;
}
namespace {
void normals(Mesh& m) {
    m.normals.assign(m.vertices.size(),{});
    for(auto f:m.faces) {
        auto [a,b,c]=m.facet(f);
        const auto n=cross(b-a,c-a);
        for(auto i:f) m.normals[i]=m.normals[i]+n;
    }
    for(auto& n:m.normals) n=unit(n);
}
}
Solve membrane(Mesh& m,double tolerance,std::pmr::memory_resource* scratch) {
    // Direct sparse LDL^T. Eliminate free vertices in minimum-degree order
    // and store one row per pivot for back substitution. The weights and
    // residual are those of the original piecewise-linear membrane.
    const size_t n=m.vertices.size();
    if(!n || m.fixed.size()!=n || !(tolerance>0)) return {};
    struct Term { Id a,b; double weight; };
    std::pmr::vector<Term> terms(scratch);
    terms.reserve(3*m.faces.size());
    std::pmr::vector<double> diag(n,scratch),rhs(n,scratch),x(n,scratch);
    std::pmr::vector<std::pmr::map<Id,double>> rows(n,scratch);
    const double origin=m.vertices.front().z;
    for(Id i=0;i<n;++i) {
        if(!std::isfinite(m.vertices[i].z)) return {};
        if(m.fixed[i]) x[i]=m.vertices[i].z-origin;
    }
    for(auto f:m.faces) {
        for(auto i:f) if(i>=n) return {};
        auto [a,b,c]=m.facet(f);
        const double det=orient(a.xy(),b.xy(),c.xy());
        if(!(det>0)) return {};
        for(int k=0;k<3;++k) {
            Id i=f[k],j=f[(k+1)%3],h=f[(k+2)%3];
            Vec u=m.vertices[i]-m.vertices[h],v=m.vertices[j]-m.vertices[h];
            double w=.5*(u.x*v.x+u.y*v.y)/det;
            terms.push_back({i,j,w});
            diag[i]+=w; diag[j]+=w;
            if(m.fixed[i]) rhs[j]+=w*x[i];
            else if(m.fixed[j]) rhs[i]+=w*x[j];
            else {rows[i][j]+=w; rows[j][i]+=w;}
        }
    }
    std::pmr::set<std::pair<size_t,Id>> active(scratch);
    for(Id i=0;i<n;++i) if(!m.fixed[i]) active.emplace(rows[i].size(),i);
    std::pmr::vector<Id> order(scratch);
    // Eliminated rows are read once in reverse. Store only their packed
    // coefficients and release the map nodes as the factor is built.
    std::pmr::vector<std::pmr::vector<std::pair<Id,double>>> factor(scratch);
    factor.reserve(active.size());
    while(!active.empty()) {
        auto i=active.begin()->second;
        active.erase(active.begin());
        if(!(diag[i]>0)) return {};
        order.push_back(i);
        for(auto [j,w]:rows[i]) active.erase({rows[j].size(),j});
        for(auto it=rows[i].begin();it!=rows[i].end();++it) {
            auto [j,w]=*it;
            rows[j].erase(i);
            const double scale=w/diag[i];
            rhs[j]+=scale*rhs[i];
            diag[j]-=scale*w;
            for(auto next=std::next(it);next!=rows[i].end();++next) {
                auto [k,v]=*next;
                rows[k][j]+=scale*v;
                rows[j][k]+=scale*v;
            }
        }
        for(auto [j,w]:rows[i]) active.emplace(rows[j].size(),j);
        factor.emplace_back(rows[i].begin(),rows[i].end());
        rows[i].clear();
    }
    for(auto it=order.rbegin();it!=order.rend();++it) {
        Id i=*it;
        double value=rhs[i];
        for(auto [j,w]:factor.back()) value+=w*x[j];
        factor.pop_back();
        x[i]=value/diag[i];
        if(!std::isfinite(x[i])) return {};
    }
    // Scale each equation by its own coefficient norm. Very thin
    // triangles near rail pins can have cotangents above 1e14, where
    // the unscaled force residual exceeds tolerance even at one ulp.
    std::ranges::fill(rhs,0.);
    std::ranges::fill(diag,0.);
    for(auto [i,j,w]:terms) {
        diag[i]+=std::abs(w);
        diag[j]+=std::abs(w);
        const double d=w*(x[i]-x[j]);
        rhs[i]+=d; rhs[j]-=d;
    }
    Solve result{1,0,false};
    for(auto i:order) {
        if(!std::isfinite(rhs[i])) return {};
        result.residual=std::max(result.residual,std::abs(rhs[i])/std::max(1.,diag[i]));
    }
    if(result.residual>tolerance) return result;
    for(auto i:order) m.vertices[i].z=x[i]+origin;
    normals(m);
    result.converged=true;
    return result;
}
namespace {
struct Limit {
    FaceIds ids;
    std::array<double,3> weights;
    Vec point;
    double deficit;
};
Check obstacles(const Mesh& mesh,const Ground& terrain,std::pmr::vector<Limit>& limits) {
    Check result{Status::clear};
    bool hasGround=false;
    for(auto f:mesh.faces) {
        const auto triangle=mesh.facet(f);
        const auto [a,b,c]=triangle;
        const double det=orient(a.xy(),b.xy(),c.xy());
        terrain.overlaps(triangle,[&](const Ground::Cut& cut) {
            hasGround|=cut.count>=3;
            for(int i=0;i<cut.count;++i) {
                auto [p,d]=cut.vertices[i];
                if(d<=1e-6 || result.status==Status::failed) continue;
                double u=orient(b.xy(),c.xy(),p.xy())/det,v=orient(c.xy(),a.xy(),p.xy())/det;
                std::array<double,3> w{u,v,1-u-v};
                limits.push_back({f,w,p,d});
            }
        });
    }
    // A connected sheet can bridge gaps in the native terrain mesh.
    // Keep its solved elevation there and enforce every actual overlap.
    // With no underlying faces at all, wait for the ground data.
    if(!hasGround) return {Status::missingGround,mesh.vertices.front()};
    return result;
}
}
Check clearTerrain(Mesh& mesh,const Ground& terrain,SolveMemory* budget) {
    if(mesh.faces.empty()) return {Status::failed};
    SolveMemory local;
    auto& pool=budget?*budget:local;
    pool.beginSheet();
    const SolveMemory::Reservation copy(pool,mesh.vertices.size()*sizeof(Vec)*2+
        mesh.faces.size()*sizeof(FaceIds)+mesh.fixed.size()+mesh.boundary.size());
    Mesh candidate=mesh;
    const auto solve=membrane(candidate,1e-8,&pool);
    if(std::getenv("ENGINE_TEST_ROUTE_TRACE")) std::fprintf(stderr,"Mesh %zu vertices direct residual %.9g converged %d\n",
        candidate.vertices.size(),solve.residual,int(solve.converged));
    if(!solve.converged) return {Status::failed,candidate.vertices.front()};
    std::pmr::vector<Limit> limits(&pool);
    auto check=obstacles(candidate,terrain,limits);
    if(std::getenv("ENGINE_TEST_ROUTE_TRACE")) std::fprintf(stderr,"Check %d limits %zu at %.4f %.4f deficit %.9g\n",int(check.status),limits.size(),check.point.x,check.point.y,check.depth);
    if(check.status!=Status::clear) return check;
    if(limits.empty()) {
        mesh=std::move(candidate);
        return check;
    }
    // Each witness imposes sum(w_i * dz_i) >= deficit. Project onto
    // the free vertices with minimum squared displacement, then take
    // the maximum requested lift at each vertex across all witnesses.
    std::pmr::vector<double> dz(candidate.vertices.size(),&pool);
    for(auto& limit:limits) {
        double norm=0;
        for(int k=0;k<3;++k) if(!candidate.fixed[limit.ids[k]])
            norm+=std::pow(std::max(0.,limit.weights[k]),2);
        // A pin fixes the membrane solve. A witness on a pinned edge
        // has no useful free weight, so correct the shared edge directly.
        // Preserve the topology and apply each vertex's maximum only once.
        const bool pinned=norm<1e-14;
        if(pinned) {
            norm=0;
            for(double weight:limit.weights) norm+=std::pow(std::max(0.,weight),2);
        }
        for(int k=0;k<3;++k) {
            auto i=limit.ids[k];
            if(pinned || !candidate.fixed[i])
                dz[i]=std::max(dz[i],limit.weights[k]*(limit.deficit+1e-6)/norm);
        }
    }
    for(size_t i=0;i<dz.size();++i) candidate.vertices[i].z+=dz[i];
    limits.clear();
    check=obstacles(candidate,terrain,limits);
    if(check.status!=Status::clear) return check;
    if(!limits.empty()) {
        // On very thin faces XY roundoff can distort barycentric weights.
        // A uniform lift of the three sites covers any remaining witness
        // independently of those weights. Shared sites only move upwards.
        std::ranges::fill(dz,0.);
        for(const auto& limit:limits) for(auto i:limit.ids)
            dz[i]=std::max(dz[i],limit.deficit+1e-6);
        for(size_t i=0;i<dz.size();++i) candidate.vertices[i].z+=dz[i];
        limits.clear();
        check=obstacles(candidate,terrain,limits);
        if(check.status!=Status::clear) return check;
        if(!limits.empty()) return {Status::failed,limits.front().point};
    }
    normals(candidate);
    mesh=std::move(candidate);
    return check;
}

namespace {
// The rail head retains the curve height. Only the supporting surface
// rises to meet it. Bound the transition by distance along the track,
// including both ends of a closed route.
Sweep formation(const Resolution& network,double reach) {
    auto bed=network.resolved;
    std::vector<std::vector<double>> contacts(network.curves.size());
    const auto& curves=network.curves;
    std::vector<bool> embedded(bed.sections.size());
    const auto flush=[&](size_t id) {
        const auto& rail=bed.sections[id];
        auto& list=contacts[rail.curve];
        list.push_back(rail.first.distance);
        list.push_back(rail.last.distance);
    };
    for(const auto& hit:bed.hits) {
        const auto& a=bed.sections[hit.a];
        const auto& b=bed.sections[hit.b];
        if(curves[a.curve].source.mode==curves[b.curve].source.mode) continue;
        const auto id=curves[a.curve].source.mode==Mode::rail?hit.a:hit.b;
        if(!embedded[id]) flush(id);
        embedded[id]=true;
    }
    // At a turnout through a paved crossing, the other track must
    // share the flush running plane wherever the two ribbons touch.
    for(const auto& hit:bed.hits) {
        if(embedded[hit.a]==embedded[hit.b]) continue;
        const auto id=embedded[hit.a]?hit.b:hit.a;
        if(curves[bed.sections[id].curve].source.mode==Mode::rail) flush(id);
    }
    for(size_t i=0;i<contacts.size();++i) {
        auto& list=contacts[i];
        if(list.empty()) continue;
        std::ranges::sort(list);
        if(curves[i].closed) {
            double last=list.back(),first=list.front();
            list.insert(list.begin(),last-curves[i].length());
            list.push_back(first+curves[i].length());
        }
    }
    for(auto& s:bed.sections) if(curves[s.curve].source.mode==Mode::rail) {
        auto& list=contacts[s.curve];
        for(auto p:{&s.first,&s.last}) {
            auto it=std::ranges::lower_bound(list,p->distance);
            double d=reach;
            if(it!=list.end()) d=std::min(d,*it-p->distance);
            if(it!=list.begin()) d=std::min(d,p->distance-*std::prev(it));
            const double t=d/reach;
            p->position.z-=headAboveBed*t*t*(3-2*t);
        }
    }
    return bed;
}
}
namespace {
// Work on the continuous outline curves before their heights become
// Dirichlet constraints. A grown corner can cross terrain which neither
// source ribbon touched. Keep the resolved contacts and rails fixed.
bool clearOutline(Contours& loops,const Ground& terrain,double reach) {
    std::map<XY,double> lifts;
    for(const auto& ring:loops) for(size_t j=0;j<ring.size();++j) {
        const Vec a=ring[j],b=ring[(j+1)%ring.size()];
        // Each chord's deficit is affine between terrain-edge crossings.
        // Its largest value bounds the required lift at both endpoints.
        double dz=0;
        terrain.overlaps({a,b,a},[&](const Ground::Cut& cut) {
            for(int k=0;k<cut.count;++k) dz=std::max(dz,cut.vertices[k].deficit);
        });
        // Include sub-micrometre deficits from a rail-priority
        // approach before the road rim becomes a fixed constraint.
        if(dz<=0) continue;
        for(auto p:{a,b}) {
            auto& lift=lifts[p.xy()];
            lift=std::max(lift,dz);
        }
    }
    if(lifts.empty()) return false;
    for(auto& ring:loops) for(auto& p:ring) {
        double dz=0;
        auto it=lifts.lower_bound({p.x-reach,-std::numeric_limits<double>::infinity()});
        for(;it!=lifts.end() && it->first.x<=p.x+reach;++it) {
            const double d=distance(it->first,p.xy());
            dz=std::max(dz,Penetration{0,it->second,{}}.liftAt(d,reach));
        }
        p.z+=dz;
    }
    return true;
}
}

Surface build(std::span<const Curve> input,const Ground& terrain,Refinement cfg,double reach) {
    std::vector<Curve> curves(input.begin(),input.end());
    StageCounts stages;
    for(auto& c:curves) {
        std::vector<Penetration> record;
        if(!lift(c,terrain,record,Parameters{}.lift,&stages)) {
            Surface out;
            out.stages=stages;
            out.network.failure=Failure{c.source.id,c.stations.empty()?Vec{}:c.stations.front().position,
                                        "ribbon clearance"};
            return out;
        }
    }
    auto out=buildPrepared(curves,terrain,cfg,reach);
    out.stages.clearancePasses=stages.clearancePasses;
    return out;
}

Surface buildPrepared(std::span<const Curve> curves,const Ground& terrain,Refinement cfg,double reach,
                      std::stop_token cancel) {
    Parameters p;
    p.transition=reach;
    p.corner=cfg.cornerRadius;
    SurfaceStages stages;
    Versions versions{};
    StageRecords records{};
    return buildStages(std::make_shared<const Alignments>(curves.begin(),curves.end()),terrain,cfg,p,
                       {},stages,{versions,versions,records},cancel);
}

// Compare the exact input to detect(). This also validates every contact
// and section of the resulting sweep without retaining its work buffers.
static bool sameOutlineInputs(const Alignments& a,const Alignments& b) {
    const auto same=[](Vec p,Vec q){return p.x==q.x && p.y==q.y && p.z==q.z;};
    const auto station=[&](const Station& p,const Station& q) {
        return p.distance==q.distance && p.halfWidth==q.halfWidth && same(p.position,q.position) &&
               same(p.tangent,q.tangent) && same(p.up,q.up) &&
               p.sourceParameter==q.sourceParameter && p.role==q.role;
    };
    return std::ranges::equal(a,b,[&](const Curve& p,const Curve& q) {
        return p.closed==q.closed && p.bankLimit==q.bankLimit && p.source==q.source &&
               std::ranges::equal(p.stations,q.stations,station);
    });
}

Surface buildStages(std::shared_ptr<const Alignments> elevated,const Ground& terrain,Refinement cfg,
                    const Parameters& p,const SurfaceStages& old,SurfaceStages& next,
                    const StageChanges& changes,std::stop_token cancel,SolveMemory* budget,
                    const std::function<void(Stage)>& publish,bool outlinesOnly) {
    Surface out;
    const auto& curves=*elevated;
    if(curves.empty() || cancel.stop_requested()) return out;
    next.parameters=p;
    RouteTimer timer;
    next.elevated=elevated;
    auto fail=[&](size_t route,Vec p,std::string reason) {
        out.network.failure=Failure{curves[route].source.id,p,std::move(reason)};
        out.meshes.clear();
        return std::move(out);
    };
    const auto& prior=old.parameters;
    Stage first=Stage::extrusion;
    if(old.elevated==elevated && old.contacts && !old.contacts->failure && prior.height==p.height) {
        while(first!=Stage::transition && !changes.changed(first,first))
            first=Stage(index(first)+1);
    }
    for(unsigned i=index(Stage::extrusion);i<index(Stage::transition);++i)
        changes.record(Stage(i),i<index(first));
    if(first==Stage::transition) next.contacts=old.contacts;
    else next.contacts=std::make_shared<const ContactPlan>(
        prepareContacts(curves,terrain,p.height*.5,old.contacts.get(),first));
    timer.lap("contacts");
    if(cancel.stop_requested()) return {};
    if(publish) publish(Stage::groups);
    if(next.contacts==old.contacts && p.sameTransitions(prior) &&
       !changes.changed(Stage::transition,Stage::transition)) next.resolved=old.resolved;
    changes.record(Stage::transition,bool(next.resolved));
    if(!next.resolved)
        next.resolved=std::make_shared<const Resolution>(transitions(*next.contacts,terrain,p.transition,&out.stages,p.roadSlope/100));
    out.network=*next.resolved;
    timer.lap("transitions");
    if(cancel.stop_requested()) return {};
    if(out.network.failure) return out;
    const auto& sweep=out.network.resolved;
    // A lean preload carries only the merged contours. Reuse those
    // directly when the resolved frames and rounding inputs still match.
    if(old.rounded && !old.sharp && !old.rounded->empty() && old.rounded->front().sharp.loops.empty() &&
       old.sharpCurves && prior.height==p.height && prior.corner==p.corner &&
       !changes.changed(Stage::sharp,Stage::merge) && sameOutlineInputs(out.network.curves,*old.sharpCurves)) {
        next.rounded=old.rounded;
        changes.record(Stage::sharp,Stage::merge,true);
        if(publish) publish(Stage::merge);
        if(outlinesOnly) return out;
        return finishStages(std::move(out),terrain,cfg,old,next,changes,cancel,budget);
    }
    // Diagnostic preloads may carry the original sharp contour.
    const auto& priorSharp=old.sharp?old.sharp:old.rounded;
    if(priorSharp && !priorSharp->empty() && !priorSharp->front().sharp.loops.empty() &&
       !changes.changed(Stage::sharp,Stage::sharp)) {
        const auto* prepared=old.sharpCurves?old.sharpCurves.get():
                             old.resolved && !old.growth?&old.resolved->curves:nullptr;
        if(next.resolved==old.resolved || (prepared && prior.height==p.height &&
           sameOutlineInputs(out.network.curves,*prepared))) next.sharp=priorSharp;
    }
    changes.record(Stage::sharp,bool(next.sharp));
    if(!next.sharp) {
        ++out.stages.outlineBuilds;
        auto charts=outlines(sweep);
        if(!charts) return fail(0,curves[0].stations.front().position,"invalid planar outline");
        next.sharp=std::make_shared<const Sheets>(std::move(*charts));
    }
    if(cancel.stop_requested()) return {};
    timer.lap("outlines");
    if(publish) publish(Stage::sharp);
    if(cancel.stop_requested()) return {};
    const bool sameGrowth=next.sharp==priorSharp && prior.corner==p.corner &&
                          !changes.changed(Stage::growth,Stage::growth);
    if(sameGrowth) {
        next.growth=old.growth;
        if(!changes.changed(Stage::merge,Stage::merge)) next.rounded=old.rounded;
    }
    changes.record(Stage::growth,bool(next.growth || next.rounded));
    changes.record(Stage::merge,bool(next.rounded));
    if(!next.rounded) {
        if(!next.growth) {
            auto growth=growCorners(*next.sharp,p.corner);
            if(!growth) return fail(0,curves[0].stations.front().position,"invalid rounded outline");
            next.growth=std::make_shared<const Growth>(std::move(*growth));
        }
        next.rounded=std::make_shared<const Sheets>(mergeGrowth(*next.sharp,sweep,*next.growth));
    }
    if(cancel.stop_requested()) return {};
    if(publish) publish(Stage::merge);
    timer.lap("rounding");
    if(outlinesOnly) return out;
    return finishStages(std::move(out),terrain,cfg,old,next,changes,cancel,budget);
}

bool SheetCache::read(const BoundaryData& input,Mesh& topology,Mesh& solved) {
    std::unique_lock lock(mutex);
    for(const auto& item:entries) if(item->input==input) {
        auto hit=item;
        lock.unlock();
        topology=hit->topology;
        solved=hit->solved;
        return true;
    }
    return false;
}

void SheetCache::publish(const BoundaryData& input,const Mesh& topology,const Mesh& solved) {
    auto item=std::make_shared<Entry>(Entry{input,topology,solved});
    size_t n=sizeof(Entry)+input.pins.size()*sizeof(Constraint)+input.elevations.size()*sizeof(Ring);
    for(const auto& ring:input.elevations) n+=ring.size()*sizeof(Vec);
    for(const auto* mesh:{&topology,&solved})
        n+=mesh->vertices.size()*(sizeof(Vec)*2+2)+mesh->faces.size()*sizeof(FaceIds);
    std::lock_guard lock(mutex);
    if(bytes+n>64u*1024*1024) return;
    for(const auto& prior:entries) if(prior->input==input) return;
    entries.push_back(std::move(item));
    bytes+=n;
}

Surface finishStages(Surface out,const Ground& terrain,Refinement cfg,const SurfaceStages& old,
                     SurfaceStages& next,const StageChanges& changes,std::stop_token cancel,
                     SolveMemory* budget,RouteFocus* focus,SheetCache* sheets,bool cell) {
    if(cancel.stop_requested() || out.network.failure || !next.rounded) return out;
    const auto& curves=*next.elevated;
    const auto& sweep=out.network.resolved;
    const auto& prior=old.parameters;
    const auto& p=next.parameters;
    RouteTimer timer;
    auto fail=[&](size_t route,Vec point,std::string reason) {
        out.network.failure=Failure{curves[route].source.id,point,std::move(reason)};
        out.meshes.clear();
        return std::move(out);
    };
    out.sheets=*next.rounded;
    if(next.rounded==old.rounded && prior.boundary==p.boundary &&
       !changes.changed(Stage::boundary,Stage::boundary)) next.boundaries=old.boundaries;
    changes.record(Stage::boundary,bool(next.boundaries));
    if(!next.boundaries) {
        std::vector<Mode> modes;
        for(const auto& c:curves) modes.push_back(c.source.mode);
        std::optional<Sweep> bed;
        if(std::ranges::find(modes,Mode::rail)!=modes.end()) bed=formation(out.network,5);
        const Sweep& support=bed?*bed:sweep;
        Boundaries boundaries;
        for(const auto& sheet:out.sheets) {
            if(cancel.stop_requested()) return {};
            const auto& start=sweep.sections[sheet.sections.front()];
            auto boundary=heights(sheet,support,sheet.rounded.loops,modes,p.boundary);
            if(!boundary) return fail(start.curve,start.first.position,"unassigned boundary height");
            if(clearOutline(*boundary,terrain,p.boundary)) ++out.stages.boundaryCorrections;
            boundaries.push_back({std::move(*boundary),anchors(sheet,support,modes)});
        }
        next.boundaries=std::make_shared<const Boundaries>(std::move(boundaries));
    }
    next.maxEdge=cfg.maxEdge;
    timer.lap("boundaries");
    if(next.boundaries==old.boundaries && cfg.maxEdge==old.maxEdge &&
       !changes.changed(Stage::mesh,Stage::mesh)) next.topology=old.topology;
    changes.record(Stage::mesh,bool(next.topology));
    Meshes reused(sheets?next.boundaries->size():0);
    if(!next.topology) {
        auto topology=std::make_shared<Meshes>(next.boundaries->size());
        auto& meshes=*topology;
        std::vector<unsigned char> complete(meshes.size());
        auto distance=[&](size_t i,XY eye) {
            double best=std::numeric_limits<double>::max();
            for(const auto& ring:(*next.boundaries)[i].elevations) for(auto p:ring) {
                const double x=p.x-eye.x,y=p.y-eye.y;
                best=std::min(best,x*x+y*y);
            }
            return best;
        };
        auto process=[&](size_t i) {
            if(cancel.stop_requested()) return;
            const auto& boundary=(*next.boundaries)[i];
            if(sheets && sheets->read(boundary,meshes[i],reused[i])) {
                complete[i]=2;
                return;
            }
            if(auto mesh=refine(boundary.elevations,boundary.pins,cfg,&terrain)) {
                meshes[i]=std::move(*mesh);
                complete[i]=1;
            }
        };
        if(cell) for(size_t i=0;i<meshes.size();++i) process(i);
        else parallelRoutes(meshes.size(),distance,process,{cfg.eye,focus,cancel,{}, {},[&](size_t i) {
            std::set<XY> cells;
            for(const auto& ring:(*next.boundaries)[i].elevations) for(auto p:ring)
                cells.insert(geometryTileCentre(p.xy()));
            return std::vector<XY>(cells.begin(),cells.end());
        }});
        if(cancel.stop_requested()) return {};
        out.stages.triangulations+=std::count(complete.begin(),complete.end(),1);
        for(size_t i=0;i<meshes.size();++i) if(!complete[i]) {
            const auto& start=sweep.sections[out.sheets[i].sections.front()];
            return fail(start.curve,start.first.position,"incompatible surface constraints");
        }
        next.topology=std::move(topology);
    }
    timer.lap("triangulation");
    if(next.topology==old.topology && !changes.changed(Stage::solve,Stage::solve)) next.solved=old.solved;
    changes.record(Stage::solve,bool(next.solved));
    if(next.solved) {
        out.meshes=*next.solved;
        return out;
    }
    out.meshes=*next.topology;
    for(size_t i=0;i<out.meshes.size();++i) {
        if(cancel.stop_requested()) return {};
        const auto& start=sweep.sections[out.sheets[i].sections.front()];
        if(sheets && !reused[i].vertices.empty()) {
            out.meshes[i]=std::move(reused[i]);
            continue;
        }
        auto check=clearTerrain(out.meshes[i],terrain,budget);
        if(check.status!=Status::clear) {
            const char* why=check.status==Status::missingGround?"incomplete ground coverage":"surface solve failed";
            return fail(start.curve,check.point,why);
        }
        if(sheets) sheets->publish((*next.boundaries)[i],(*next.topology)[i],out.meshes[i]);
    }
    next.solved=std::make_shared<const Meshes>(out.meshes);
    timer.lap("solve-clearance");
    return out;
}

size_t SurfaceStages::retainedBytes() const {
    size_t n=sizeof(*this);
    auto add=[&](const auto& v){n+=v.capacity()*sizeof(*v.data());};
    auto nested=[&](const auto& rows){add(rows);for(const auto& row:rows) add(row);};
    auto paths=[&](const auto& ways) {
        add(ways);
        for(const auto& way:ways) {
            add(way.stations);
            const auto& a=way.source;
            n+=a.kind.capacity()+a.subclass.capacity()+a.surface.capacity()+a.access.capacity()+a.service.capacity();
        }
    };
    auto sweep=[&](const Sweep& s){add(s.sections);add(s.hits);};
    auto groups=[&](const auto& list){add(list);for(const auto& g:list) add(g.hits);};
    if(elevated) paths(*elevated);
    if(sharpCurves) paths(*sharpCurves);
    if(contacts) {
        n+=sizeof(*contacts);
        paths(contacts->branches);
        sweep(contacts->tested);
        sweep(contacts->branchTest);
        groups(contacts->original);
        groups(contacts->refitted);
        add(contacts->turnouts);
        add(contacts->frames.frames);
        nested(contacts->frames.runs);
        nested(contacts->heights);
    }
    if(resolved) {
        n+=sizeof(*resolved);
        paths(resolved->curves);
        sweep(resolved->tested);
        sweep(resolved->resolved);
        groups(resolved->contacts);
        add(resolved->turnouts);
    }
    if(boundaries) {
        add(*boundaries);
        for(const auto& b:*boundaries) {nested(b.elevations);add(b.pins);}
    }
    for(const auto& meshes:{topology,solved}) if(meshes) {
        add(*meshes);
        for(const auto& m:*meshes) {
            add(m.vertices);add(m.faces);add(m.fixed);add(m.boundary);add(m.normals);
        }
    }
    if(growth) {
        n+=sizeof(*growth);
        nested(growth->patches);
        for(const auto& row:growth->patches) for(const auto& patch:row) add(patch.ring);
    }
    for(const auto& sheets:{sharp==rounded?nullptr:sharp,rounded}) if(sheets) {
        add(*sheets);
        for(const auto& sheet:*sheets) {
            add(sheet.sections);
            add(sheet.joins);
            for(const auto* contour:{&sheet.sharp,&sheet.rounded}) {
                nested(contour->loops);
                nested(contour->edges);
                for(const auto& ring:contour->edges) for(const auto& edge:ring) add(edge.sections);
            }
        }
    }
    return n;
}
}

} // namespace SimulatorSandbox
