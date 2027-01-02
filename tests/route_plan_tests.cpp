#include "world/route_surface.hpp"
#include "render/route_structures.hpp"
#include <map>
#include <stdexcept>
#include <set>

using namespace SimulatorSandbox;

namespace {
using namespace world::routes;
using namespace world::routes::pavement;
void check(bool ok,const char* why) { if(!ok) throw std::runtime_error(why); }
Ring box(double x,double y,double w,double h) {
    return {{x,y},{x+w,y},{x+w,y+h},{x,y+h}};
}
void polygons() {
    auto frame=combine({box(0,0,10,2),box(8,1.99998,2,8.00002),
                        box(0,8,8.00001,2),box(0,2,2,6.00001)}).value();
    check(frame.size()==2 && std::abs(area(frame)-64)<1e-8,"island union");
    auto faces=triangulate(frame).value();
    for(auto& t:faces) {
        check(orient(t[0],t[1],t[2])>0,"triangle winding");
        auto inside=combine({Ring(t.begin(),t.end())},Op::intersect,{box(2,2,6,6)});
        check(inside && inside->empty(),"island filled");
    }
    const Ring narrow{{0,0},{16,0},{16,8},{15.999,8},{15.999,.004},{0,.004}};
    auto turn=combine({narrow}).value();
    check(triangulate(turn).value().size()==4,"narrow bend lost");
    // Repeated samples on the integer grid must not consume a shared
    // vertex allowance and erase a second, independent outline.
    Shape dense{box(0,0,4,2),box(8,0,4,2)};
    dense.front().insert(dense.front().begin(),262145,XY{0,0});
    auto components=combine(dense);
    check(components && components->size()==2 && area(*components)==16,
          "large contour erased a connected component");
    check(!combine({{{0,0},{1,0},{0,NAN}}}),"invalid coordinate");
    Shape strips;
    for(int i=0;i<2048;++i) strips.push_back(box(i,0,1.00001,4));
    auto longRoad=combine(strips).value();
    check(longRoad.size()==1 && std::abs(area(longRoad)-8192.00004)<.000001 &&
          triangulate(longRoad).has_value(),"long strip union");
}
Curve line(Vec a,Vec b,double half=1,int n=1) {
    Curve c{};
    const auto t=unit(b-a),up=unit(cross(t,cross({0,0,1},t)));
    for(int i=0;i<=n;++i)
        c.stations.push_back({a+(b-a)*(double(i)/n),t,up,length(b-a)*i/n,half});
    return c;
}
std::vector<Curve> island() {
    return {line({0,1,0},{10,1,0}),line({9,0,0},{9,10,0}),
            line({10,9,0},{0,9,0}),line({1,10,0},{1,0,0})};
}
void layers() {
    // At a sloped junction the outer two ribbons can be more than one
    // extrusion apart while both touch the middle one. The two real
    // contacts must survive, without inventing a third direct contact.
    const auto joined=detect(std::array{line({0,0,0},{1,0,0}),
        line({0,0,2},{1,0,2}),line({0,0,4},{1,0,4})});
    const auto connected=outlines(joined);
    check(joined.hits.size()==2 && connected && connected->size()==1 &&
          connected->front().sections.size()==3,"transitive ribbon contacts split a junction");
    auto loop=island();
    const auto first=outlines(detect(loop)).value();
    check(first.size()==1 && first[0].sharp.loops.size()==2 &&
          std::abs(area(first[0].sharp.loops)-64)<1e-6,"island lost");
    // Contact at each remote end of the ramp connects the upper return
    // to the lower T. At (0,0) they still occupy two independent levels.
    std::array roads{line({-12,0,0},{30,0,0}),line({0,-15,.1},{0,0,.1}),
                     line({30,0,0},{30,30,4}),line({30,30,4},{0,30,8}),
                     line({0,30,8},{0,-10,8})};
    auto sweep=detect(roads);
    auto sheets=outlines(sweep).value();
    size_t levels=0,joins=0;
    for(const auto& sheet:sheets) {
        auto middle=combine(sheet.sharp.loops,Op::intersect,{box(-.5,-.5,1,1)}).value();
        joins+=sheet.joins.size();
        if(area(middle)>.99) {
            ++levels;
            std::set<size_t> seen;
            for(const auto& edges:sheet.sharp.edges) for(const auto& e:edges) {
                check(!e.sections.empty(),"boundary lost provenance");
                for(auto id:e.sections) {
                    // A remote part of this same curve can be on the
                    // other chart beyond the free approach cross-section.
                    const auto& section=sweep.sections.at(id);
                    auto p=section.first.position;
                    if(std::hypot(p.x,p.y)<6) seen.insert(section.curve);
                }
            }
            check(seen.contains(0)==seen.contains(1) && seen.contains(0)!=seen.contains(4),
                  "wrong traversal in stacked junction");
        }
    }
    check(levels==2 && joins==2,"return fused or disconnected");
}
void returns() {
    // Sample spacing must not act as the tangent distance of a fillet.
    for(int count:{1,120}) {
        auto cross=detect(std::array{line({-15,0,0},{15,0,0},2,count),line({0,0,0},{0,15,0},2,count)});
        auto corners=outlines(cross).value();
        const auto original=corners[0].sharp.loops;
        for(double radius:{0.,2.5,4.}) {
            const auto saved=corners;
            const auto growth=growCorners(saved,radius).value();
            const auto replay=mergeGrowth(saved,cross,growth);
            check(roundCorners(corners,cross,radius),"sampled T rounding");
            check(saved[0].sharp.loops==original && replay[0].rounded.loops==corners[0].rounded.loops,
                  "corner replay changed the sharp input or merged result");
            auto& shape=corners[0].rounded.loops;
            check(corners[0].sharp.loops==original && combine(original,Op::subtract,shape).value().empty(),
                  "sampled T corner lost pavement");
            if(!radius) {check(shape==original,"disabled corner");continue;}
            int interior=0;
            for(auto p:shape.front()) if(p.x>=2 && p.y>=2 && p.x<2+radius && p.y<2+radius) {
                check(std::abs(std::hypot(p.x-2-radius,p.y-2-radius)-radius)<2e-6,
                      "arc kept old vertices or lost radius");
                ++interior;
            }
            check(interior>=5,"missing full-radius arc");
        }
    }
    auto roads=island();
    {
        auto test=detect(roads);
        auto charts=outlines(test).value();
        check(roundCorners(charts,test) && charts[0].rounded.loops.size()==2,
              "6 m island must fit a 2.5 m disk");
        check(roundCorners(charts,test,3.5) && charts[0].sharp.loops.size()==2 &&
              charts[0].rounded.loops.size()==1 && std::abs(area(charts[0].rounded.loops)-100)<1e-6,
              "post-round union did not close the connected pocket");
        auto loops=heights(charts[0],test,charts[0].rounded.loops).value();
        check(refine(loops).has_value(),"closed pocket left an invalid mesh");
        // A separate way inside that same pocket must retain a gap on
        // every side even at another height or with reversed input.
        for(double z:{0.,6.}) {
            auto nested=roads;
            nested.push_back(line({4,5,z},{6,5,z},.25));
            std::ranges::reverse(nested);
            auto sweep=detect(nested);
            auto parts=outlines(sweep).value();
            check(parts.size()==2 && roundCorners(parts,sweep,3.5),"nested road merged");
            auto& outside=parts[parts[0].sharp.loops.size()==2?0:1];
            check(outside.rounded.loops.size()==2 &&
                  combine(outside.rounded.loops,Op::intersect,{box(3.9,4.65,2.2,.7)}).value().empty(),
                  "post-round union bridged disconnected roads");
        }
    }
    roads.push_back(line({3,2.1,0},{6,2.1,0},.06));
    auto sweep=detect(roads);
    auto sheets=outlines(sweep).value();
    check(sheets.size()==2 && roundCorners(sheets,sweep),"round island");
    for(auto& sheet:sheets) {
        auto& sharp=sheet.sharp.loops;
        auto& rounded=sheet.rounded.loops;
        check(combine(sharp,Op::subtract,rounded).value().empty(),"rounding stole width");
        if(sharp.size()==2) {
            check(area(rounded)>area(sharp) && rounded.size()==2,"missing island return");
            check(combine(rounded,Op::intersect,{box(3,2.01,3,.18)}).value().empty(),"nearby opening closed");
        }
    }
    sweep=detect(std::array{line({-24,0,0},{24,0,0},3),line({0,0,0},{14,14,0},1.5)});
    sheets=outlines(sweep).value();
    check(sheets.size()==1 && roundCorners(sheets,sweep),"acute turn union");
    auto& sheet=sheets.front();
    auto& r=sheet.rounded.loops.at(0);
    check(area(r)>area(sheet.sharp.loops)+.02 &&
          combine(sheet.sharp.loops,Op::subtract,{r}).value().empty(),"acute turn containment");
    auto arm=combine({r},Op::intersect,{box(-20,-8,2,16)}).value();
    check(std::abs(area(arm)-12)<.00001,"approach widened");
    int tangencies=0;
    for(size_t i=0;i<r.size();++i) {
        XY a=r[(i+r.size()-1)%r.size()],p=r[i],b=r[(i+1)%r.size()];
        if(std::abs(p.y-3)>1e-6 || (a.y==3)==(b.y==3)) continue;
        const auto q=a.y==3?b:a;
        if(std::abs(q.y-p.y)>.2) continue;
        check(std::abs(q.y-p.y)<.06*std::abs(q.x-p.x),"non-tangent return");
        ++tangencies;
    }
    check(tangencies==2,"missing smooth returns");
}
void outlineContinuity() {
    // Both ends of the narrow middle station round to the same grid
    // coordinate. The neighbouring strips still cover the entire road.
    auto shortStep=line({0,0,2},{8,0,2},1,2);
    auto extra=shortStep.stations[1];
    extra.position.x+=grid*.1;
    extra.distance+=grid*.1;
    shortStep.stations.insert(shortStep.stations.begin()+2,extra);
    const auto source=detect(std::array{shortStep,line({4,-5,2},{4,5,2}),
                                       line({0,0,11},{8,0,11})});
    const auto hits=source.hits.size();
    auto sheets=outlines(source);
    check(hits && sheets && sheets->size()==2,"short strip cancelled the outline");
    auto& lower=sheets->front();
    check(std::abs(area(lower.sharp.loops)-32)<1e-6,"lost sharp footprint");
    // Simulate a Boolean result with no exact source match, then a
    // grown return outside a deliberately small blending radius.
    for(double offset:{.00025,.25}) {
        const Shape loops{box(-offset,-1-offset,8+2*offset,2+2*offset)};
        const auto boundary=trace(loops,lower,source,offset<.001?0:.01);
        check(boundary.loops==loops,"attribution changed a boundary");
        for(const auto& edge:boundary.edges.front()) {
            check(!edge.sections.empty(),"unattributed edge");
            for(auto id:edge.sections)
                check(source.sections[id].curve!=2,"attribution crossed levels");
        }
        const auto samples=heights(lower,source,loops,{},offset<.001?0:offset*.1);
        check(samples && samples->front().size()==4,"zero blend lost an outline");
        for(auto p:samples->front()) check(p.z==2,"height borrowed from another level");
        const auto mesh=refine(*samples);
        check(mesh && !mesh->faces.empty(),"recovered outline lost its fill");
    }
    check(roundCorners(*sheets,source,2.5),"missing rounded outline");
    auto rounded=heights(lower,source,lower.rounded.loops,{},.001);
    check(rounded && refine(*rounded) && area(lower.rounded.loops)>=32 &&
          source.hits.size()==hits,"lost rounded pavement or contacts");
}
void boundaryValues() {
    // Transporting a tiny steep facet's tangent plane to a nearby
    // outline point must not amplify a 10 cm change into a 100 m dip.
    const auto steep=detect(std::array{line({0,0,1},{.001,0,1.1})});
    const auto patch=outlines(steep).value();
    const auto bounded=heights(patch.front(),steep,{{{-1,1},{1,1}}}).value();
    for(auto p:bounded.front()) check(p.z>=1 && p.z<=1.1,"extrapolated beyond the local ribbon");
    auto roads=island();
    auto sweep=detect(roads);
    auto sheets=outlines(sweep).value();
    check(roundCorners(sheets,sweep),"missing island round");
    auto values=heights(sheets[0],sweep,sheets[0].rounded.loops).value();
    check(values.size()==2,"missing inner contour");
    for(auto& ring:values) for(auto p:ring) check(p.z==0,"flat hole offset");
    auto junctions=[](int n,bool reverse) {
        std::vector<Curve> ways{line({-15,0,0},{15,0,0}),
              line({-3,0,.4},{-3,12,.4},1,n),line({3,0,1.2},{3,12,1.2}),
              line({0,-15,12},{0,15,12})};
        if(reverse) std::ranges::reverse(ways);
        auto sweep=detect(ways);
        auto sheets=outlines(sweep).value();
        check(sheets.size()==2 && roundCorners(sheets,sweep,1),"two nearby junctions");
        const auto& lower=sheets[sheets[0].sections.size()>sheets[1].sections.size()?0:1];
        auto loops=heights(lower,sweep,lower.rounded.loops).value();
        bool grown=false;
        for(auto& ring:loops) for(auto p:ring) {
            check(p.z>=0 && p.z<=1.200001,"overhead influence");
            if(p.x>-2 && p.x<2 && p.y>1.001 && p.y<2 && p.z>0) grown=true;
        }
        check(grown,"unassigned return height");
        const Shape samples{{{0,1},{-9,1},{-8.999,1},{-8.99,1}}};
        auto at=heights(lower,sweep,samples).value()[0];
        const double w=.6*.6*1.8;
        check(std::abs(at[0].z-1.6*w/(1+2*w))<1e-8,"missing neighbouring arm");
        check(at[1].z==0 && at[2].z>0 && at[2].z<.02*at[3].z,"abrupt radial cutoff");
        check(heights(lower,sweep,samples,{},1.9).value()[0][0].z==0,"radius ignored");
        return at[0].z;
    };
    check(std::abs(junctions(1,false)-junctions(39,true))<1e-9,"spacing biased blend");
    sweep=detect(std::array{line({-10,0,0},{10,0,0}),line({0,-10,.6},{0,10,.6})});
    sheets=outlines(sweep).value();
    auto z=heights(sheets[0],sweep,{{{1,1}}},std::array{Mode::road,Mode::rail});
    check(z && std::abs((*z)[0][0].z-.6)<1e-8,"rail height lost");
}
void audit(const Mesh& mesh,const Shape& shape,double limit) {
    double sum=0;
    Shape triangles;
    std::set<FaceIds> seen;
    std::map<std::pair<Id,Id>,int> counts;
    for(auto f:mesh.faces) {
        auto [a,b,c]=mesh.facet(f);
        const double twice=orient(a.xy(),b.xy(),c.xy());
        check(twice>1e-13,"degenerate or reversed");
        sum+=twice*.5;
        triangles.push_back({a.xy(),b.xy(),c.xy()});
        for(int i=0;i<3;++i) {
            Id j=f[i],k=f[(i+1)%3];
            check(++counts[std::minmax(j,k)]<=2,"nonmanifold");
            auto d=mesh.vertices[j]-mesh.vertices[k];
            check(std::hypot(d.x,d.y)<=limit+1e-7,"long edge");
        }
        std::ranges::sort(f);
        check(seen.insert(f).second,"duplicate face");
    }
    for(auto [e,count]:counts) if(count==1)
        check(mesh.boundary[e.first] && mesh.boundary[e.second],"cracked interior");
    auto footprint=combine(triangles).value();
    check(std::abs(sum-area(shape))<1e-6 && std::abs(sum-area(footprint))<1e-5 &&
          std::abs(area(combine(shape,Op::subtract,footprint).value()))<1e-5 &&
          std::abs(area(combine(footprint,Op::subtract,shape).value()))<1e-5,"coverage or duplicate fill");
}
void meshing() {
    // Each scanline jumps between disconnected faces. Enough fixed sites
    // force the large-sheet lookup while insertions keep changing faces.
    Contours islands;
    std::vector<Constraint> pins;
    for(double x:{-64.,4.}) {
        islands.push_back({{x,-20,0},{x+52,-20,0},{x+52,20,0},{x,20,0}});
        for(int y=-19;y<=19;++y) for(int i=1;i<=49;i+=2)
            pins.push_back({{x+i,double(y),0},{x+i+1,double(y),0}});
    }
    auto dense=refine(islands,pins,{1}).value();
    double covered=0;
    for(const auto& face:dense.faces) {
        const auto [a,b,c]=dense.facet(face);
        check((a.x<0)==(b.x<0) && (b.x<0)==(c.x<0),"spatial lookup crossed an open gap");
        covered+=.5*orient(a.xy(),b.xy(),c.xy());
    }
    check(std::abs(covered-4160)<1e-6 && dense.faces.size()>4096,"large disconnected fill lost area");
    // Sampled edges must not send dense fans into an open pavement.
    Contours slab(1);
    for(int i=0;i<200;++i) slab[0].push_back({i*.1,0,0});
    slab[0].push_back({20,0,0});
    slab[0].push_back({20,12,0});
    slab[0].push_back({0,12,0});
    auto regular=refine(slab,{}, {1}).value();
    int interior=0;
    for(auto f:regular.faces) {
        auto [a,b,c]=regular.facet(f);
        auto p=(a+b+c)*(1./3);
        if(p.x<2 || p.x>18 || p.y<2 || p.y>10) continue;
        ++interior;
        for(double d:{length(a-b),length(b-c),length(c-a)})
            check(std::abs(d-.75)<1e-8,"uneven interior lattice");
    }
    check(interior>400,"missing interior lattice");
    auto sweep=detect(island());
    auto sheets=outlines(sweep).value();
    auto& sheet=sheets[0];
    auto loops=heights(sheet,sweep,sheet.sharp.loops).value();
    std::array ties{Constraint{{1,0,0},{1,10,0}},Constraint{{0,1.3,0},{10,1.3,0}}};
    auto mesh=refine(loops,ties,{1}).value();
    audit(mesh,sheet.sharp.loops,1);
    check(std::ranges::count(mesh.fixed,0)>10,"no interior freedom");
    for(size_t i=0;i<mesh.vertices.size();++i) {
        auto p=mesh.vertices[i];
        if(std::abs(p.x-1)<1e-8 || std::abs(p.y-1.3)<1e-8) check(mesh.fixed[i],"constraint lost");
    }
    Contours left{{{0,0,0},{5,0,0},{5,8,2},{0,8,0}}};
    Contours right{{{5,0,0},{10,0,4},{10,8,6},{5,8,2}}};
    auto seam=[](const Contours& input) {
        auto mesh=refine(input).value();
        std::map<double,double> samples;
        for(auto p:mesh.vertices) if(p.x==5) samples[p.y]=p.z;
        return samples;
    };
    check(seam(left).size()==9 && seam(left)==seam(right),"inconsistent shared edge");
    const Contours square{{{0,0,0},{8,0,0},{8,8,0},{0,8,0}}};
    const Contours notch{{{0,0,0},{8,0,0},{8,8,0},{5,8,0},{5,3,0},{3,3,0},{3,8,0},{0,8,0}}};
    for(bool guide:{false,true}) {
        std::array chord{Constraint{{1,5,0},{7,5,0},guide}};
        auto clipped=refine(notch,chord);
        check(clipped && membrane(*clipped).converged,"crossing a concave edge lost the mesh");
        double area=0;
        for(auto f:clipped->faces) {
            const auto [a,b,c]=clipped->facet(f);
            area+=.5*orient(a.xy(),b.xy(),c.xy());
        }
        check(std::abs(area-54)<1e-7,"constraint filled the concave gap");
        for(double x:{1.,3.,5.,7.})
            check(std::ranges::any_of(clipped->vertices,[&](Vec p){return length(p-Vec{x,5,0})<1e-8;}),
                  "lost a clipped constraint endpoint");
    }
    // Two control endpoints project onto the same quantized rim pin.
    // The following short guide still needs both of its distinct ends.
    std::array endPins{Constraint{{4,0,.03},{4,.0000002,.04},true},
                       Constraint{{4,0,.03},{4,.0000204,.03},true}};
    auto shortGuide=refine(square,endPins);
    check(shortGuide && membrane(*shortGuide).converged &&
          std::ranges::count_if(shortGuide->vertices,[](Vec p){return p.x==4 && p.y==0 && p.z==0;})==1 &&
          std::ranges::any_of(shortGuide->vertices,[](Vec p){return length(p-Vec{4,.0000204,.03})<1e-10;}),
          "rim pin lost a short guide or changed the outline height");
    // A guide crossing within the contour's quantization error of a
    // control must share its knot instead of creating a sliver.
    std::array closeCuts{Constraint{{1,4,0},{7,4,0},true},
                         Constraint{{4,1,0},{4,7,0},true},
                         Constraint{{4,4+1e-8,0},{5,5,0},true}};
    auto knot=refine(square,closeCuts);
    check(knot && std::ranges::count_if(knot->vertices,[](Vec p) {
        return std::hypot(p.x-4,p.y-4)<=grid;
    })==1,"guide produced duplicate sub-grid crossings");
    for(bool reverse:{false,true}) {
        std::array shared{Constraint{{4,4,.02},{1,4,0},true},
                          Constraint{{4,4,.08},{4,7,0},true},
                          Constraint{{4,4,.02},{7,4,0},true}};
        if(reverse) std::ranges::reverse(shared);
        auto junction=refine(square,shared);
        check(junction && std::ranges::any_of(junction->vertices,[](Vec p){
            return length(p-Vec{4,4,.04})<1e-10;
        }),"shared endpoint height depends on guide order");
        shared[1].guide=false;
        auto crossing=refine(square,shared);
        check(crossing && std::ranges::any_of(crossing->vertices,[](Vec p){
            return length(p-Vec{4,4,.08})<1e-10;
        }),"road guide displaced a coincident rail pin");
        std::array bend{Constraint{{1,4,0},{7,4,0},true},
                        Constraint{{4,1,.04},{4,7,.04},true}};
        if(reverse) std::ranges::reverse(bend);
        auto turn=refine(square,bend);
        check(turn && std::ranges::any_of(turn->vertices,[](Vec p) {
            return length(p-Vec{4,4,.02})<1e-8;
        }),"overlapping road guides did not share a height");
    }
    sweep=detect(std::array{line({-10,0,0},{10,0,0}),line({0,-10,5},{0,10,5})});
    sheets=outlines(sweep).value();
    for(auto& level:sheets) {
        auto contours=heights(level,sweep,level.sharp.loops).value();
        audit(refine(contours).value(),level.sharp.loops,1.5);
    }
}
void solve() {
    auto field=[](double x,double y){return 9+.075*x-.03*y;};
    auto point=[&](double x,double y){return Vec{x,y,field(x,y)};};
    const Contours loop{{point(-6,-4),point(6,-4),point(6,4),point(-6,4)}};
    const std::array ties{Constraint{point(-5,-3),point(-5,3)},
                          Constraint{point(-4,-3),point(-4,3)},
                          Constraint{point(-6,.7),point(6,.7)}};
    for(double h:{2.,1.,.5}) {
        auto mesh=refine(loop,ties,{h}).value();
        auto original=mesh.vertices;
        for(size_t i=0;i<original.size();++i) if(!mesh.fixed[i]) mesh.vertices[i].z=-1;
        auto info=membrane(mesh);
        check(info.converged && info.iterations==1 && info.residual<=1e-8,"direct membrane residual");
        for(size_t i=0;i<mesh.vertices.size();++i) {
            Vec p=mesh.vertices[i];
            if(mesh.fixed[i]) check(p.z==original[i].z,"fixed data moved");
            check(std::abs(p.z-field(p.x,p.y))<1e-6 &&
                  dot(mesh.normals[i],unit({-.075,.03,1}))>.999999,"planar reproduction");
        }
    }
    // A non-affine harmonic polynomial with piecewise sampled edges.
    double previous=1e30;
    for(int n:{4,8,16}) {
        Contours loop(1);
        auto ring=box(-2,-2,4,4);
        for(int i=0;i<4;++i) for(int j=0;j<n;++j) {
            auto a=ring[i],b=ring[(i+1)%4];
            double x=std::lerp(a.x,b.x,double(j)/n),y=std::lerp(a.y,b.y,double(j)/n);
            loop[0].push_back({x,y,x*x-y*y});
        }
        auto mesh=refine(loop,{}, {5./n}).value();
        for(size_t i=0;i<mesh.vertices.size();++i) if(!mesh.fixed[i]) mesh.vertices[i].z=0;
        check(membrane(mesh).converged,"harmonic solve");
        double err=0;
        for(auto f:mesh.faces) {
            auto [a,b,c]=mesh.facet(f);
            auto v=(a+b+c)*(1./3);
            err=std::max(err,std::abs(v.z-v.x*v.x+v.y*v.y));
        }
        check(err<previous,"no convergence under refinement");
        previous=err;
    }
    const auto sweep=detect(std::array{line({-12,0,0},{12,0,0},2),line({0,-10,0},{0,10,0},2)});
    auto sheet=outlines(sweep).value().front();
    auto pins=anchors(sheet,sweep,std::array{Mode::road,Mode::rail});
    auto surface=refine(heights(sheet,sweep,sheet.sharp.loops).value(),pins).value();
    check(membrane(surface).converged && pins.size()>10,"generated constraint solve");
}
Ground peak(double x,double y,double z) {
    Ground ground;
    auto sample=[&](double u,double v) {
        return Sample{{u,v,u==x && v==y?z:0},{0,0,1}};
    };
    double xs[]{-25,x-.12,x,x+.12,25},ys[]{-25,y-.12,y,y+.12,25};
    for(size_t i=1;i<5;++i) for(size_t j=1;j<5;++j) {
        auto a=sample(xs[i-1],ys[j-1]),b=sample(xs[i],ys[j-1]);
        auto c=sample(xs[i],ys[j]),d=sample(xs[i-1],ys[j]);
        ground.add({a,b,c});
        ground.add({a,c,d});
    }
    return ground;
}
void bridgeJunctionCache() {
    const auto flat=peak(0,0,0);
    auto deck=line({-10,0,.8},{10,0,.8},1,20);
    for(auto& p:deck.stations) p.role=Role::deck;
    auto curves=std::make_shared<const Alignments>(Alignments{deck,line({0,-22,0},{0,0,0},1,22)});
    Versions versions{};
    StageRecords records{};
    const StageChanges changes{versions,versions,records};
    Parameters settings;
    SurfaceStages first,edited;
    buildStages(curves,flat,{},settings,{},first,changes,{},nullptr,{},true);
    settings.roadSlope=6;
    buildStages(curves,flat,{},settings,first,edited,changes,{},nullptr,{},true);
    check(first.contacts==edited.contacts && first.resolved && edited.resolved &&
          !first.resolved->failure && !edited.resolved->failure,"bridge junction cache reuse");
    const auto height=[](const SurfaceStages& stages) {
        const auto& road=stages.resolved->curves.at(1);
        return std::ranges::min_element(road.stations,{},[](const auto& p){
            return std::abs(p.position.y+10);
        })->position.z;
    };
    check(std::abs(height(first))<1e-7 && std::abs(height(edited)-.4)<1e-7,
          "cached junction ignored road slope change");
}
void fittedContacts() {
    const auto terrain=peak(21,21,.1);
    // The same shared interval must survive levelling two opposite grades,
    // even when its 3D length drops below the combined half widths.
    auto a=line({0,0,1},{3.99,0,1.4},2);
    auto b=line({0,3,1.4},{3.99,3,1},2);
    for(auto c:{&a,&b}) c->stations.back().sourceParameter=1;
    for(bool reverse:{false,true}) {
        if(reverse) std::swap(a,b);
        auto result=build(std::array{a,b},terrain);
        auto before=group(result.network.tested);
        check(before.size()==1 && before.front().shared,"missing initial shared run");
        if(result.network.failure) throw std::runtime_error("levelled contact: "+result.network.failure->reason);
        check(result.network.contacts.size()==1 && result.network.contacts.front().shared &&
              result.meshes.size()==1 && !result.meshes.front().faces.empty(),
              "changed contact did not reach triangulation");
        for(size_t i=0;i<2;++i) {
            const auto& input=i?b:a;
            const auto& fitted=result.network.curves.at(i);
            check(input.length()>4 && std::abs(fitted.length()-3.99)<1e-8 &&
                  input.stations.front().position.xy()==fitted.stations.front().position.xy() &&
                  input.stations.back().position.xy()==fitted.stations.back().position.xy(),
                  "levelling moved an approach endpoint in plan");
        }
    }
    // Only the upper corners of the original banked collision boxes
    // touch. The actual road edges stay apart once the banks are aligned.
    auto low=line({-8,0,1},{8,0,1},2,16);
    auto high=line({-8,4.04,1},{8,4.04,1},2,16);
    for(auto& p:low.stations) p.up=unit({0,.09,1});
    for(auto& p:high.stations) p.up=unit({0,-.09,1});
    auto apart=build(std::array{low,high},terrain);
    check(!apart.network.tested.hits.empty(),"missing grazing contact");
    if(apart.network.failure) throw std::runtime_error("grazing contact: "+apart.network.failure->reason);
    check(apart.network.contacts.empty() && apart.network.resolved.hits.empty() &&
          apart.sheets.size()==2 && apart.meshes.size()==2,"lost contact created a phantom connection");

    // Lifting the approach to a real at-grade crossing can put its test
    // volume within 3 m of an unrelated upper road. Put that road first
    // so the retained crossing's hit indices also have to be remapped.
    auto upper=line({3,-9,4.2},{3,9,4.2},.8,18);
    auto main=line({-10,0,1},{10,0,1},1,20);
    auto arm=line({0,-9,2.2},{0,9,2.2},.8,18);
    auto stacked=build(std::array{upper,main,arm},terrain);
    if(stacked.network.failure) throw std::runtime_error("changed approach: "+stacked.network.failure->reason);
    const auto& net=stacked.network;
    check(group(net.tested).size()==1 && group(detect(net.curves)).size()==2 &&
          net.contacts.size()==1 && stacked.meshes.size()==2,"new near miss joined another level");
    const auto& g=net.contacts.front();
    check(g.a==1 && g.b==2 && g.closest<net.resolved.hits.size(),"lost original junction");
    for(auto id:g.hits) {
        const auto& h=net.resolved.hits.at(id);
        check(net.resolved.sections.at(h.a).curve==1 && net.resolved.sections.at(h.b).curve==2,
              "stale resolved hit indices");
    }
}
void clearance() {
    const Contours triangle{{{0,0,0},{.75,0,0},{0,.75,0}}};
    auto innerPeak=peak(.24,.24,.02);
    auto interior=refine(triangle,{}, {},&innerPeak).value();
    check(std::ranges::count(interior.fixed,0)==1 &&
          clearTerrain(interior,innerPeak).status==Status::clear,
          "terrain peak inside three fixed edges");
    auto ground=peak(.23,.41,.13);
    const Contours loop{{{-4,-4,0},{4,-4,0},{4,4,0},{-4,4,0}}};
    auto mesh=refine(loop).value();
    for(auto p:mesh.vertices) check(ground.sample(p.xy())->point.z==0,"peak fixture hit vertex");
    check(clearTerrain(mesh,ground).status==Status::clear,"missed interior peak");
    bool lifted=false;
    for(auto f:mesh.faces) ground.overlaps(mesh.facet(f),[&](const Ground::Cut& cut) {
        for(int i=0;i<cut.count;++i) {
            check(cut.vertices[i].deficit<1.01e-6,"terrain through solved facet");
            lifted|=cut.vertices[i].point.z>.12;
        }
    });
    check(lifted && std::abs(ground.sample({.23,.41})->point.z-.13)<1e-8,"terrain changed");
    mesh=refine(loop).value();
    std::ranges::fill(mesh.fixed,1);
    const auto faces=mesh.faces;
    check(clearTerrain(mesh,ground).status==Status::clear && mesh.faces==faces,"pinned sheet rejected");
    for(auto f:mesh.faces) ground.overlaps(mesh.facet(f),[&](const Ground::Cut& cut) {
        for(int i=0;i<cut.count;++i)
            check(cut.vertices[i].deficit<1.01e-6,"terrain penetrates pinned sheet");
    });
    check(clearTerrain(mesh,Ground{}).status==Status::missingGround,"missing terrain accepted");
    auto cross=std::array{line({-12,0,0},{12,0,0},1,24),line({0,-12,0},{0,12,0},1,24)};
    auto sweep=detect(cross);
    auto sheets=outlines(sweep).value();
    check(roundCorners(sheets,sweep),"corner fixture");
    XY witness{1,1};
    for(auto p:sheets[0].rounded.loops[0]) if(p.x>1 && p.y>1 &&
       std::min(p.x,p.y)>std::min(witness.x,witness.y)) witness=p;
    check(witness.x>1.12 && witness.y>1.12,"peak must miss both source ribbons");
    auto corner=peak(witness.x,witness.y,.035);
    auto result=build(cross,corner);
    if(result.network.failure) {
        const auto& f=*result.network.failure;
        throw std::runtime_error("corner clearance: "+f.reason+" at "+
            std::to_string(f.position.x)+","+std::to_string(f.position.y));
    }
    check(result.meshes.size()==1 && result.stages.boundaryCorrections==1 &&
          result.stages.clearancePasses==cross.size() && result.stages.contactFits==1 &&
          result.stages.outlineBuilds==1 && result.stages.triangulations==1,"repeated corner solve");
    for(auto& c:result.network.curves) check(inspect(c,corner).clips.empty(),"resolved ribbon clips");
    for(const auto& face:result.meshes[0].faces) {
        corner.overlaps(result.meshes[0].facet(face),[](const Ground::Cut& cut) {
            for(int i=0;i<cut.count;++i) check(cut.vertices[i].deficit<=1e-6,"grown corner clips");
        });
    }
}
void runningPlane() {
    auto ground=peak(20,20,.1);
    // The railway clears the ground, but extending its bank to the
    // outside of a wider road puts that edge below the terrain.
    for(double depth:{.0000004,.00005,.14}) {
        const auto up=unit({-.09,0,1});
        const double z=-5*up.x-depth;
        auto road=line({0,-15,.05},{0,15,.05},5,30);
        auto rail=line({0,-20,z},{0,20,z},1,40);
        rail.source.mode=Mode::rail;
        for(auto& p:rail.stations) p.up=up;
        check(inspect(rail,ground).clips.empty(),"shared track bed must start clear");
        auto result=buildPrepared(std::array{road,rail},ground,{},12);
        if(result.network.failure) throw std::runtime_error("shared approach: "+result.network.failure->reason);
        check(result.network.curves.size()==2 && result.network.contacts.size()==1 &&
              !result.network.tested.hits.empty() && result.network.contacts.front().shared &&
              result.stages.contactFits==1 && !result.sheets.empty() && !result.meshes.empty(),
              "shared approach lost the contact or its surface");
        for(const auto& p:result.network.curves[1].stations)
            check(std::abs(p.position.z-z)<1e-10 && dot(p.up,up)>1-1e-10,"road moved fixed track");
        for(const auto& mesh:result.meshes) {
            check(!mesh.faces.empty(),"missing filled approach");
            for(auto f:mesh.faces) ground.overlaps(mesh.facet(f),[](const Ground::Cut& cut) {
                for(int i=0;i<cut.count;++i)
                    check(cut.vertices[i].deficit<=1e-7,"shared outer margin still buried");
            });
        }
    }
    Attributes track{};
    track.mode=Mode::rail;
    auto c=fit(track,std::array{XY{0,-12},XY{0,12}},ground).value();
    check(std::abs(c.at(5).position.z-.21)<1e-10,"running plane offset");
    // Contact classification switches on opposite sides of the head
    // and bed. The tested sweep must use only the former.
    for(double z:{3.1,3.25}) {
        auto road=line({-10,0,z},{10,0,z});
        auto sweep=detect(std::array{road,c});
        check(sweep.hits.empty()==(z>3.21),"tested bed instead of rail head");
    }
    auto road=line({-12,-6,0},{12,6,0},2,32);
    auto surface=build(std::array{road,c},ground);
    if(surface.network.failure) throw std::runtime_error("railway build "+surface.network.failure->reason);
    auto malformed=road;
    malformed.stations[5].distance=malformed.stations[4].distance;
    malformed.stations[7].up=malformed.stations[7].tangent;
    malformed.stations[16].up={0,0,-1};
    const auto restored=buildPrepared(std::array{malformed,c},ground);
    check(!restored.network.failure && restored.network.curves.size()==2 &&
          restored.network.contacts.size()==surface.network.contacts.size() &&
          !restored.network.tested.hits.empty() && restored.sheets.size()==1 &&
          !restored.sheets.front().sharp.loops.empty() && !restored.sheets.front().rounded.loops.empty() &&
          restored.meshes.size()==1 && !restored.meshes.front().faces.empty(),
          "frame repair lost a route, contact, outline or filled crossing");
    check(surface.meshes.size()==1,"railway crossing split");
    for(auto& s:surface.network.tested.sections) if(s.curve==1)
        check(std::abs(s.first.position.z-.21)<1e-8,"tested head moved");
    for(auto& p:surface.network.curves[1].stations)
        check(std::abs(p.position.z-.21)<1e-8,"running profile moved");
    int open=0,flush=0;
    for(auto p:surface.meshes.front().vertices) if(std::abs(std::abs(p.x)-.7175)<1e-6) {
        if(std::abs(p.y)>10 && std::abs(p.z)<1e-7) ++open;
        if(std::abs(p.y)<1.5 && std::abs(p.z-.21)<1e-7) ++flush;
    }
    check(open>=4 && flush>=4,"open formation or flush panel missing");
}
void structuralChecks() {
    using namespace route_draw;
    auto ground=peak(21,21,.1);
    auto road=line({-18,0,.8},{18,0,.8},2,36);
    auto fork=line({0,0,.8},{0,16,.8},2,16);
    auto surface=build(std::array{road,fork},ground);
    if(surface.network.failure) throw std::runtime_error("exposed T "+surface.network.failure->reason);
    auto body=structures(surface,ground).value();
    check(!body.perimeter.empty() && body.skin.size()==2*body.perimeter.size(),"missing foundation sides");
    for(auto& side:body.skin) {
        auto [a,b,c]=side.face;
        check(side.kind==Kind::foundation && std::abs(orient(a.xy(),b.xy(),c.xy()))<1e-8 &&
              std::min({a.z,b.z,c.z})<1e-6 && std::max({a.z,b.z,c.z})>.79,"floating or capped foundation");
    }
    const std::array water{WaterBody{{box(-3,-25,6,50)},0}};
    for(auto* c:{&road,&fork}) for(auto& p:c->stations) {p.position.z=9;p.role=Role::deck;}
    auto under=line({-8,-15,0},{-8,16,0},2,31);
    surface=build(std::array{road,fork,under},ground);
    if(surface.network.failure) throw std::runtime_error("river fork "+surface.network.failure->reason);
    body=structures(surface,ground,water).value();
    check(surface.meshes.size()==2 && !body.members.parts.empty(),"missing bridge members");
    for(auto& pier:body.members.parts) {
        for(auto p:pier.top) check(std::abs(p.x)>3 && std::abs(p.x+8)>2 &&
                 std::abs(p.z-8.25)<1e-6,"pier obstruction or gap");
        for(auto p:pier.bottom) check(p.z<=0,"suspended pier");
    }
    check(!pierSite({-8,0,8.25},water,surface.network.resolved) &&
          !pierSite({3.5,0,8.25},water,surface.network.resolved),"unsafe pier site");
    double underside=0;
    for(auto& skin:body.skin) {
        auto [a,b,c]=skin.face;
        double det=orient(a.xy(),b.xy(),c.xy());
        check(det<1e-9 && skin.kind==Kind::girder && std::min({a.z,b.z,c.z})>8.249,"duplicate bridge top or blocked underpass");
        underside-=.5*det;
    }
    check(std::abs(underside-area(surface.sheets[0].rounded.loops))<1e-5,"soffit coverage");
}
void guardSpacing() {
    using namespace route_draw;
    const auto posts=[](std::vector<Rim> edges,std::span<const Vec> expected) {
        Structures body;
        body.perimeter=std::move(edges);
        railings(body,std::array{line({-20,0,1},{20,0,1}),line({-20,2,1},{20,2,1})});
        std::vector<Vec> actual;
        for(const auto& part:body.members.parts) if(length(part.top[0]-part.bottom[0])>1)
            actual.push_back((part.bottom[0]+part.bottom[2])*.5);
        check(actual.size()==expected.size(),"railing posts followed mesh subdivisions");
        for(auto p:expected) check(std::ranges::any_of(actual,[&](Vec q){return length(p-q)<1e-8;}),
                                   "uneven railing spacing");
    };
    // Two ways meet on a sloped bend. The 10.6 m run needs five
    // equal bays even with reversed, unordered terrain subdivisions.
    const Vec a{0,0,1},b{3,0,5},c{3,5.6,5},cut{.3,0,1.4};
    const std::array expected{a,Vec{1.272,0,2.696},Vec{2.544,0,4.392},
                              Vec{3,1.36,5},Vec{3,3.48,5},c};
    posts({{a,b,0,0,0,false,true},{b,c,0,0,1,false,true}},expected);
    posts({{c,b,0,0,1,false,true},{a,cut,0,0,0,false,true},{b,cut,0,0,0,false,true}},expected);
    const Vec d{3,0,1},e{3,2,1},f{0,2,1};
    posts({{d,a,0,0,0,false,true},{a,f,0,0,0,false,true},
           {e,f,0,0,0,false,true},{d,e,0,0,0,false,true}},
          std::array{a,Vec{2,0,1},Vec{3,1,1},Vec{2,2,1},f});
}
void guardChecks() {
    using namespace route_draw;
    auto ground=peak(21,21,.1);
    for(double z:{.49,.50,.51}) {
        auto deck=line({-9,0,z},{9,0,z},2,18);
        auto surface=build(std::array{deck},ground);
        auto body=structures(surface,ground).value();
        railings(body,surface.network.curves);
        double total=0;
        for(auto& part:body.members.parts) if(part.kind==Kind::guard) {
            auto a=(part.top[0]+part.top[3])*.5,b=(part.top[1]+part.top[2])*.5;
            if(std::abs(a.y)<1.99 || std::abs(b.y)<1.99) throw std::runtime_error("guard across road");
            if(length(part.top[0]-part.bottom[0])<.1) total+=length(b-a);
        }
        check(std::abs(total-(z<.5?0:72))<1e-5,"wrong guard threshold");
    }
    auto ramp=line({-10,0,.2},{10,0,1.2},2,20);
    auto exit=line({4,0,.9},{4,14,.9},2,14);
    for(auto& p:ramp.stations) p.role=Role::approach;
    auto surface=build(std::array{ramp,exit},ground);
    if(surface.network.failure) throw std::runtime_error("branched ramp "+surface.network.failure->reason);
    auto body=structures(surface,ground).value();
    railings(body,surface.network.curves);
    bool split=false,branch=false;
    for(auto& part:body.members.parts) if(part.kind==Kind::guard) {
        auto a=(part.top[0]+part.top[3])*.5,b=(part.top[1]+part.top[2])*.5;
        auto p=(a+b)*.5;
        if(std::abs(p.x-4)<1.9 && std::abs(p.y-2)<.1) throw std::runtime_error("branch mouth fenced");
        branch|=p.y>6;
        if(length(part.top[0]-part.bottom[0])>1) {
            check(p.z-1.05>=.5-1e-7,"low guard post");
            split|=std::abs(p.z-1.55)<1e-6;
        }
    }
    check(split && branch,"missed interpolated threshold or branch");
}
}
void routePlanTests() {
    polygons();
    layers();
    returns();
    outlineContinuity();
    boundaryValues();
    meshing();
    solve();
    bridgeJunctionCache();
    fittedContacts();
    clearance();
    runningPlane();
    structuralChecks();
    guardChecks();
    guardSpacing();
}
