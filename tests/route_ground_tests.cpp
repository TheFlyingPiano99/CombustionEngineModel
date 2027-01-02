#include "common/image.hpp"
#include "ui/primitives.hpp"
#include "render/scene.hpp"
#include "world/route_curve.hpp"
#include "world/route_spans.hpp"
#include "world/route_window.hpp"
#include "world/route_district.hpp"
#include "car/route_traffic.hpp"
#include "render/route_inspection.hpp"
#include "render/route_draw.hpp"
#include "render/route_details.hpp"
#include "render/route_capture.hpp"
#include "render/route_preload_worker.hpp"
#include "render/route_controls.hpp"
#include "render/route_product.hpp"
#include "render/route_paint.hpp"
#include "render/route_publication.hpp"
#include "render/route_upload.hpp"
#include "render/geometry_adapter.hpp"
#include "render/pipeline/upload.hpp"
#include "render/scenery_upload.hpp"
#include "route_fixture.hpp"
#include <chrono>
#include <new>
#include <thread>
#include <set>
#include <fstream>
#include <iostream>

using namespace SimulatorSandbox;

namespace {
using namespace world::routes;
constexpr double units=test_stand::unitsPerMeter;
void sceneryUpload() {
    SceneryUpload<unsigned,2> stream;
    std::vector<unsigned> buffer(stream.layout({300,3}));
    std::vector<unsigned> a(300,42),b{7,8,9};
    const auto offset=stream.first(1);
    if(stream.write(0,a,buffer.data())!=300 || stream.write(1,b,buffer.data())!=3 ||
       stream.write(0,a,buffer.data())!=0) throw std::runtime_error("unchanged scenery upload");
    a[144]=17;
    if(stream.write(0,a,buffer.data())!=128 || buffer[144]!=17)
        throw std::runtime_error("dirty scenery block");
    a.resize(250);
    stream.layout({250,3});
    if(stream.first(1)!=offset || stream.write(0,a,buffer.data()) || stream.write(1,b,buffer.data()))
        throw std::runtime_error("shorter scenery draw moved a neighbour");
    a.resize(600,2);
    buffer.assign(stream.layout({600,3}),0);
    if(stream.write(0,a,buffer.data())!=600 || stream.write(1,b,buffer.data())!=3 ||
       !std::equal(a.begin(),a.end(),buffer.begin()) || !std::equal(b.begin(),b.end(),buffer.begin()+stream.first(1)))
        throw std::runtime_error("scenery buffer growth lost a model");
}
void driving(const Ground&);
void verify(const Scene& scene,bool indexed) {
    const auto& coarse=scene.terrainVertices();
    const auto fine=scene.nativeVertices();
    const auto indices=scene.terrainIndices();
    if(indexed==indices.empty() || coarse.empty()) throw std::runtime_error("missing terrain representation");
    TriangleView<SceneVertex> view(coarse,fine,indices,units);
    Ground strip;
    std::array<unsigned,3> checked{};
    const auto revision=scene.terrainRevision();
    for(size_t i=0;i<view.count();++i) {
        const auto a=view.vertex(i*3).position,b=view.vertex(i*3+1).position,c=view.vertex(i*3+2).position;
        if(std::min({a.x,b.x,c.x})<160*units && std::max({a.x,b.x,c.x})> -160*units &&
           std::min({a.y,b.y,c.y})<6*units && std::max({a.y,b.y,c.y})> -6*units) strip.add(view.face(i));
        int nativeCount=0;
        for(int j=0;j<3;++j) if(indexed && indices[3*i+j]>=coarse.size()) ++nativeCount;
        int kind=nativeCount==0 ? 0 : nativeCount==3 ? 1 : 2;
        if(checked[kind]>=32) continue;
        const auto face=view.face(i);
        Vec centre{};
        Facet query;
        for(int j=0;j<3;++j) {
            const size_t k=indexed ? indices[3*i+j] : 3*i+j;
            const auto& v=k<coarse.size()?coarse[k]:fine[k-coarse.size()];
            const Vec expected{v.position.x/units,v.position.y/units,v.solidHeight()/units};
            if(length(face[j].point-expected)>1e-10) throw std::runtime_error("wrong draw vertex");
            centre=centre+expected*(1./3);
            query[j]=expected-Vec{0,0,.25};
        }
        if(std::abs(orient(query[0].xy(),query[1].xy(),query[2].xy()))<1e-8) continue;
        Ground ground;
        ground.add(face);
        auto hit=ground.sample(centre.xy());
        if(!hit || length(hit->point-centre)>1e-6 || std::abs(length(hit->normal)-1)>1e-8)
            throw std::runtime_error("terrain interpolation mismatch");
        unsigned count=0;
        ground.overlaps(query,[&](const Ground::Cut& cut) {
            ++count;
            for(int j=0;j<cut.count;++j) if(std::abs(cut.vertices[j].deficit-.25)>1e-6)
                throw std::runtime_error("wrong terrain penetration");
        });
        if(count!=1) throw std::runtime_error("missing or duplicate terrain facet");
        const auto start=centre+(face[0].point-centre)*.2,end=centre+(face[2].point-centre)*.2;
        const std::array line{start.xy(),end.xy()};
        Settings settings;
        settings.maxSpacing=length(end-start)/4;
        const auto refined=fit({},line,ground,settings);
        if(!refined || refined->stations.size()<5 || scene.terrainIndices().data()!=indices.data())
            throw std::runtime_error("route refinement changed terrain storage");
        const auto unchanged=view.face(i);
        for(int j=0;j<3;++j) if(length(unchanged[j].point-face[j].point)>0)
            throw std::runtime_error("route refinement changed a ground vertex");
        ++checked[kind];
    }
    if(!checked[0] || (indexed && (!checked[1] || !checked[2])) || revision!=scene.terrainRevision())
        throw std::runtime_error("missing stitched, native or coarse coverage");
    std::cout<<"checked coarse "<<checked[0]<<" native "<<checked[1]<<" stitched "<<checked[2]<<'\n';
    driving(strip);
    for(auto mode:{Mode::road,Mode::rail}) {
        Attributes src{};
        src.mode=mode;
        std::array path{XY{-155,0},XY{155,0}};
        auto curve=fit(src,path,strip);
        std::vector<Penetration> clips;
        if(!curve) throw std::runtime_error("centreline outside terrain strip");
        if(!lift(*curve,strip,clips)) throw std::runtime_error("full-width terrain correction failed");
        const std::array evidence{Span{115.,195.,tagged}};
        std::array bridge{plan(*curve,spans(*curve,{},evidence))};
        if(!elevate(bridge,strip)) throw std::runtime_error("real terrain span clearance failed");
        const auto& c=bridge[0].curve;
        const auto result=inspect(c,strip);
        if(!result.covered || !result.clips.empty()) throw std::runtime_error("ramp left terrain coverage");
        for(double s=0;s<c.length();s+=.05) {
            const auto station=c.at(s);
            for(double offset:{-station.halfWidth,-.7175,.7175,station.halfWidth}) {
                const auto p=station.edge(offset/station.halfWidth);
                auto surface=strip.sample(p.xy());
                if(!surface || p.z-bedDepth(mode)<surface->point.z-1e-5) throw std::runtime_error("descent below drawn ground");
            }
        }
    }
}
void driving(const Ground& terrain) {
    Attributes src{};
    src.direction=1;
    src.id=99;
    src.width=4;
    const std::array bend{XY{-100,0},XY{-10,3},XY{10,3},XY{100,0}};
    Resolution network;
    network.curves.push_back(fit(src,bend,terrain).value());
    const auto links=graph(network);
    auto roads=traffic::fromCurves(links,network.curves,false);
    std::mt19937 random(17);
    auto trip=roads.plan(0,random,0);
    if(links.edges.size()!=1 || trip.points.empty() || std::abs(trip.at(trip.length()/2).p.y-3)>.02)
        throw std::runtime_error("traffic missed bend");
}
using Packed=route_draw::Drawing<SceneVertex>;
void packingPrecision() {
    // Narrow face at the workshop bend. Casting absolute positions to
    // float alone makes the first and third corners coincide or reverse.
    pavement::Mesh mesh;
    mesh.vertices={{-243.803902250,79.089850250,-2.5},{-245.130173000,79.452606000,-2.5},
                   {-243.803902750,79.089848250,-2.5}};
    mesh.normals.assign(3,Vec{0,0,1});
    mesh.faces.push_back({0,1,2});
    auto draw=Packed::pack(std::span(&mesh,1),units);
    if(!draw) throw std::runtime_error("narrow face lost during packing");
    for(size_t i=0;i<3;++i)
        if(length(draw->point(i)-mesh.vertices[i])>1e-10) throw std::runtime_error("packed face shifted");
    auto [a,b,c]=draw->triangle(0);
    auto support=draw->contact(((a+b+c)*(1./3)).xy(),{0,{}});
    if(!support || std::abs(support->height+2.5)>1e-9) throw std::runtime_error("packed face lost support");
    std::swap(mesh.faces[0][0],mesh.faces[0][1]);
    if(Packed::pack(std::span(&mesh,1),units)) throw std::runtime_error("inverted input face accepted");
}
void sharedRailClearance() {
    namespace ri=route_inspection;
    Ground terrain;
    const auto sample=[](double x,double y){return Sample{{x,y,0},{0,0,1}};};
    const auto a=sample(-40,-40),b=sample(40,-40),c=sample(40,40),d=sample(-40,40);
    terrain.add({a,b,c});
    terrain.add({a,c,d});
    Attributes rail{},road{};
    rail.mode=Mode::rail;
    rail.width=2;
    road.width=10;
    auto wide=fit(road,std::array{XY{0,-15},XY{0,15}},terrain).value();
    auto track=fit(rail,std::array{XY{0,-20},XY{0,20}},terrain).value();
    const auto normal=unit({-.09,0,1});
    for(double depth:{.0000004,.00005,.14}) {
        for(auto& p:track.stations) {p.up=normal;p.position.z=-5*normal.x-depth;}
        auto surface=pavement::buildPrepared(std::array{wide,track},terrain);
        auto& net=surface.network;
        if(net.failure) throw std::runtime_error(net.failure->reason);
        auto candidate=std::make_shared<ri::Snapshot>();
        candidate->tested=net.tested;
        candidate->sharp=ri::capture(surface.sheets,net.resolved,ri::View::sharp).value();
        candidate->rounded=ri::capture(surface.sheets,net.resolved,ri::View::rounded).value();
        candidate->drawing=Packed::pack(surface.meshes,units).value();
        candidate->product=route_draw::prepare(candidate->drawing,surface,terrain,{}, {},
            world::LocalFrame{}, {},{},candidate->productFailure);
        for(auto v:{ri::View::curves,ri::View::volumes,ri::View::sharp,ri::View::rounded,ri::View::fill})
            if(ri::captureState(v,candidate.get())!=ri::CaptureState::ready)
                throw std::runtime_error("missing F8 stage at shared approach");
        route_draw::Publication live;
        if(live.present(candidate,candidate,{})!=route_draw::Publication::Result::installed)
            throw std::runtime_error("shared approach failed publication "+candidate->productFailure);
        const auto margin=live.current()->drawing.contact({-4.9,0},{1,{}});
        if(!margin || margin->height< -1e-7) throw std::runtime_error("lost outer road at shared track");
    }
}
void trackChecks() {
    using namespace route_draw;
    Ground terrain;
    auto corner=[](double x,double y){return Sample{{x,y,.04*x},unit({-.04,0,1})};};
    auto a=corner(-50,-50),b=corner(50,-50),c=corner(50,50),d=corner(-50,50);
    terrain.add({a,b,c});
    terrain.add({c,d,a});
    Attributes rail{},road{};
    rail.mode=Mode::rail;
    road.width=5;
    auto bend=fit(rail,std::array{XY{-40,0},XY{-22,0},XY{-9,3},XY{9,-3},XY{22,0},XY{40,0}},terrain).value();
    for(size_t i=1;i<bend.stations.size();++i)
        railSpans(bend,bend.stations[i-1].distance,bend.stations[i].distance,
            [&](double a,double b,const RailRing& start,const RailRing& end) {
                Details actual;
                steel(actual,0,start,end);
                for(double u:{0.,.125,.25,.5,.75,.875,1.}) {
                    auto p=bend.at(std::lerp(a,b,u));
                    // Intersect the actual inner edge of each top triangle with
                    // a plane normal to travel. The two parameters can differ.
                    auto face=[&](size_t part,int j,int k) {
                        auto& top=actual.parts.at(part).top;
                        auto v=top[k]-top[j];
                        double f=dot(p.position-top[j],p.tangent)/dot(v,p.tangent);
                        if(!(f>=-1e-6 && f<=1.000001)) throw std::runtime_error("folded rail");
                        return top[j]+v*f;
                    };
                    auto left=face(0,3,2),right=face(2,0,1);
                    if(!(std::abs(length(left-right)-1.435)<=.001 && length((left+right)*.5-p.position)<.001))
                        throw std::runtime_error("intermediate rail gauge");
                }
            });
    auto track=fit(rail,std::array{XY{0,-18},XY{0,18}},terrain).value();
    auto arm=fit(road,std::array{XY{-14,-7},XY{14,7}},terrain).value();
    auto source=pavement::build(std::array{track,arm},terrain);
    if(source.network.failure) throw std::runtime_error("banked crossing "+source.network.failure->reason);
    auto draw=Packed::pack(source.meshes,units).value();
    auto details=trackDetails(draw,source.network).value();
    if(std::ranges::any_of(details.parts,&Detail::castsShadow))
        throw std::runtime_error("At-grade rails or sleepers entered a shadow pass");
    auto raised=source.network;
    for(auto& curve:raised.curves) for(auto& p:curve.stations) p.role=Role::deck;
    auto deckParts=trackDetails(draw,raised).value();
    for(const auto& part:deckParts.parts)
        if(part.castsShadow()!=(part.kind==Kind::steel || part.kind==Kind::web))
            throw std::runtime_error("Elevated track must keep rail shadows and omit sleepers");
    size_t sleepers=0,rails=0;
    Vec last[2]{};
    double previousTie=0;
    for(auto& part:details.parts) {
        if(part.kind==Kind::timber) {
            if(sleepers%4==0) {
                const double centre=.5*(part.top[0].y+part.top[1].y);
                if(sleepers && std::abs(std::remainder(centre-previousTie,route_draw::pitch))>1e-5)
                    throw std::runtime_error("sleeper spacing changed at crossing");
                previousTie=centre;
            }
            ++sleepers;
            if(std::abs(part.top[0].z-part.bottom[0].z-.075)>1e-8)
                throw std::runtime_error("sleeper dimension");
            for(auto p:part.bottom) {
                auto contact=draw.contact(p.xy(),{2,p.z});
                if(!contact || std::abs(contact->height-p.z)>1e-6 || p.z<.04*p.x-.0001)
                    throw std::runtime_error("floating sleeper at "+std::to_string(p.x)+","+
                        std::to_string(p.y)+" bed "+std::to_string(p.z)+" mesh "+
                        (contact?std::to_string(contact->height):"missing"));
            }
        }
        if(part.kind!=Kind::steel) continue;
        if(std::abs(length(part.top[3]-part.top[0])-.070)>1e-8)
            throw std::runtime_error("head dimension");
        size_t k=rails%2;
        Vec start=part.top[k?0:3],end=part.top[k?1:2];
        if(rails>=2 && length(last[k]-start)>1e-7) throw std::runtime_error("rail seam");
        last[k]=end;
        if(k && std::abs(length(last[1]-last[0])-1.435)>.000001) throw std::runtime_error("track gauge");
        if(std::abs(end.z-.04*end.x-.21)>1e-6) throw std::runtime_error("rail dips");
        ++rails;
    }
    if(sleepers<8 || rails<80) throw std::runtime_error("missing track details");
    for(auto sign:{-1.,1.}) for(int i=-20;i<=20;++i) {
        const double x=sign*.7175/std::sqrt(1+.04*.04)+i*.001;
        auto support=draw.contact({x,.5*x},{2,.21});
        if(!support || std::abs(support->height-.04*x-.21)>.0002)
            throw std::runtime_error("wheel step at "+std::to_string(x)+" error "+
                (support?std::to_string(support->height-.04*x-.21):"missing"));
    }
    for(auto& paint:markings(draw,source.network.resolved,source.sheets,source.network.curves))
        for(auto p:paint.triangle) if(std::abs(p.x)<.8) throw std::runtime_error("paint hides rail");
    auto branch=fit(rail,std::array{XY{-13,-17},XY{0,-7}},terrain).value();
    auto junction=pavement::build(std::array{track,branch},terrain);
    if(junction.network.failure) throw std::runtime_error("turnout "+junction.network.failure->reason);
    if(junction.network.turnouts.size()!=1) throw std::runtime_error("missing branch");
    const auto& turnout=junction.network.turnouts[0];
    auto end=ringAt(junction.network.curves[1].stations.back());
    auto host=ringAt(junction.network.curves[0].at(turnout.throughDistance));
    for(int k=0;k<2;++k) if(length(end.inner[k]-host.inner[k])>1e-5)
        throw std::runtime_error("turnout head gap");
    auto branchDraw=Packed::pack(junction.meshes,units).value();
    auto joins=trackDetails(branchDraw,junction.network).value();
    size_t heads=0;
    for(auto& part:joins.parts) if(part.kind==Kind::steel &&
        part.top[0].y<0 && part.top[1].y>=0) ++heads;
    if(heads!=2) throw std::runtime_error("duplicate through rails");

    // A neighbouring switch moves the through track after the initial
    // branch fit. The final join must spread that shift across the entry.
    auto plan=prepareContacts(std::array{track,branch},terrain,1.5);
    for(auto& station:plan.branches.at(0).stations) station.position.x+=3.4;
    auto moved=transitions(plan,terrain,8.);
    if(moved.failure || moved.turnouts.size()!=1) throw std::runtime_error("lost chained turnout");
    const auto& sw=moved.turnouts.front();
    const auto& approach=moved.curves.at(sw.branch).stations;
    const auto& tip=sw.atStart?approach.front():approach.back();
    const auto& adjacent=sw.atStart?approach[1]:approach[approach.size()-2];
    const auto seat=moved.curves.at(sw.through).at(sw.throughDistance);
    if(length(tip.position-seat.position)>1e-6 || length(tip.position-adjacent.position)>2. ||
       std::abs(dot(tip.tangent,unit(tip.position-adjacent.position)))<.9)
        throw std::runtime_error("turnout shift concentrated at the final station");
}
void paintChecks() {
    std::array<Curve,2> lanes{};
    for(size_t i=0;i<2;++i) {
        auto& lane=lanes[i];
        lane.source.id=200+i;
        const double y=i?1:-1;
        for(int x=-12;x<=12;++x)
            lane.stations.push_back({{double(x),y,0},{1,0,0},{0,0,1},double(x+12),2});
    }
    auto sweep=detect(lanes);
    auto charts=pavement::outlines(sweep).value();
    if(charts.size()!=1) throw std::runtime_error("parallel lane union");
    auto loops=pavement::heights(charts[0],sweep,charts[0].sharp.loops).value();
    for(auto& ring:loops) for(auto& p:ring) p.z=.04*p.x+.02*p.y;
    auto mesh=pavement::refine(loops).value();
    if(!pavement::membrane(mesh).converged) throw std::runtime_error("paint surface solve");
    auto draw=Packed::pack(std::span(&mesh,1),units).value();
    const auto count=draw.indices.size();
    auto decals=route_draw::markings(draw,sweep,charts,lanes);
    double coverage[2]{};
    for(auto& stripe:decals) {
        auto [a,b,c]=stripe.triangle;
        coverage[stripe.route]+=.5*orient(a.xy(),b.xy(),c.xy());
        for(auto p:stripe.triangle) {
            if(std::abs(p.y-(stripe.route?1:-1))>.08001 || std::abs(p.z-.04*p.x-.02*p.y)>1e-6)
                throw std::runtime_error("marking projection lost lane");
        }
        auto p=(a+b+c)*(1./3);
        auto hit=draw.contact(p.xy(),{2,{}});
        if(!hit || std::abs(hit->height-p.z)>1e-7 || hit->face!=stripe.face)
            throw std::runtime_error("marking left host face");
    }
    for(auto a:coverage) if(std::abs(a-12*.16)>.00001) throw std::runtime_error("lane paint coverage");
    if(draw.indices.size()!=count) throw std::runtime_error("paint entered support");
}
Packed wheelChecks() {
    namespace pv=world::routes::pavement;
    const pv::Shape fork{{{-16,-2},{16,-2},{16,2},{6,2},{14,8},{11,10},{.5,2},{-16,2}}};
    const pv::Shape upper{{{-2,-12},{2,-12},{2,12},{-2,12}}};
    auto elevation=[](XY p,bool high){return high?11+.03*p.y:3-.09*p.x+.02*p.y;};
    std::vector<pv::Mesh> meshes;
    for(bool high:{false,true}) {
        pv::Contours contours(1);
        for(auto p:(high?upper:fork)[0]) contours[0].push_back({p.x,p.y,elevation(p,high)});
        auto& m=meshes.emplace_back(pv::refine(contours).value());
        if(!pv::membrane(m).converged) throw std::runtime_error("wheel mesh solve");
    }
    static_assert(Packed::tileBins==4);
    for(int x=-200;x<=200;x+=25) {
        if(Packed::bin(x)!=x/25 || Packed::bin(x-.01)!=x/25-1 ||
           Packed::collisionTile(Packed::bin(x))!=int(std::floor(x/100.)))
            throw std::runtime_error("25 m bucket ownership across signed 100 m boundaries");
        pv::Mesh seam;
        seam.vertices={{x-2.,-1,4},{x+2.,-1,4},{double(x),2,4}};
        seam.normals.assign(3,Vec{0,0,1});
        seam.faces={{0,1,2}};
        const auto boundary=Packed::pack(std::span(&seam,1),units).value();
        for(double dx:{-.01,0.,.01}) for(double y:{-.01,.01})
            if(!boundary.contact({x+dx,y},{6,4}))
                throw std::runtime_error("crossing collision face missing at a 25 m bucket edge");
    }
    auto pack=Packed::pack(meshes,units).value();
    for(const auto& [key,offsets]:pack.cells)
        if(!std::ranges::is_sorted(offsets) || std::adjacent_find(offsets.begin(),offsets.end())!=offsets.end())
            throw std::runtime_error("parallel support tiles lost drawing order");
    for(int layer=0;layer<2;++layer) {
        pv::Shape faces;
        const auto& mesh=meshes[layer];
        double sum=0;
        std::set<pv::FaceIds> seen;
        for(size_t j=0;j<mesh.faces.size();++j) {
            size_t offset=pack.first[layer]+j*3;
            auto [a,b,c]=pack.triangle(offset);
            faces.push_back({a.xy(),b.xy(),c.xy()});
            sum+=.5*orient(a.xy(),b.xy(),c.xy());
            auto ids=mesh.faces[j];
            for(int i=0;i<3;++i) if(length(mesh.vertices[ids[i]]-pack.point(offset+i))>3e-6)
                throw std::runtime_error("different submitted pavement");
            std::ranges::sort(ids);
            if(!seen.insert(ids).second) throw std::runtime_error("duplicate wearing face");
            for(auto p:{(a+b+c)*(1./3),a*.499999+b*.499999+c*.000002}) {
                auto contact=pack.contact(p.xy(),{20,p.z});
                if(!contact || contact->sheet!=layer || std::abs(contact->height-p.z)>1e-6)
                    throw std::runtime_error("missing support at triangle edge");
            }
        }
        auto occupied=pv::combine(faces).value();
        const auto& expected=layer?upper:fork;
        if(std::abs(pv::area(occupied)-sum)>.0002 ||
           pv::area(pv::combine(expected,pv::Op::subtract,occupied).value())>.0002 ||
           pv::area(pv::combine(occupied,pv::Op::subtract,expected).value())>.0002)
            throw std::runtime_error("drawing contains gaps or overlaps");
    }
    for(int i=0;i<=200;++i) for(double side:{-.72,.72}) {
        double t=double(i)/200;
        for(XY p:{XY{std::lerp(-15.,15.,t),side},XY{3+9*t+side,8*t}}) {
            auto contact=pack.contact(p,{6,{}});
            if(!contact || std::abs(contact->height-elevation(p,false))>2e-6)
                throw std::runtime_error("tyre missed downhill fork");
        }
        XY p{side,std::lerp(-11.,11.,t)};
        auto wheel=pack.contact(p,{12,11});
        if(!wheel || std::abs(wheel->height-elevation(p,true))>2e-6)
            throw std::runtime_error("upper bridge discontinuity");
    }
    // A tyre on either side of a signed bin boundary must keep the
    // selected deck and the normal from the submitted triangles.
    for(int x=-12;x<=12;x+=2) for(double dx:{-1e-8,0.,1e-8}) {
        const XY p{x+dx,0};
        auto tyre=pack.contact(p,{12,3});
        if(!tyre || tyre->sheet!=0 || std::abs(tyre->height-elevation(p,false))>2e-6 ||
           tyre->normal.z<.99 || !pack.contact(p,{12,{}},0))
            throw std::runtime_error("tyre lost lower road at a spatial hash boundary");
    }
    if(pack.contact({0,0},{12,3}).value().sheet!=0 || pack.contact({7,8},{12,{}}))
        throw std::runtime_error("wrong level or false support");
    return pack;
}
void fillInspection(const Packed& pack,const char* path) {
    using namespace route_inspection;
    workshop_ui::Canvas canvas;
    workshop_ui::Input input;
    workshop_ui::Frame frame(canvas,input);
    {
        auto recent=std::make_shared<Snapshot>(),older=std::make_shared<Snapshot>();
        recent->drawing=older->drawing=pack;
        recent->geometryTiles[{0,0}]={0};
        older->geometryTiles[{0,0}]={0};
        older->geometryTiles[{200,0}]={3};
        Inspection combined;
        combined.include(recent);
        combined.include(older);
        canvas.start(1280,800);
        display(View::fill,combined,{{0,0,45},{1,0,0},{0,1,0},{0,0,-1},860,1280,800});
        size_t tinted=0;
        for(auto& v:canvas.vertices) if(v.color.r==fillTint.r && v.color.a==fillTint.a) ++tinted;
        if(tinted!=(leanCache?0:6) || combined.fill.size()!=2 || combined.fill.at({0,0}).snapshot!=recent.get())
            throw std::runtime_error("cached triangle omitted or overlap drawn twice");
    }
    int view=0;
    for(auto camera:std::array{
        route_inspection::Camera{{0,0,45},{1,0,0},{0,1,0},{0,0,-1},860,1280,800},
        route_inspection::Camera{{0,-36,16},{1,0,0},unit({0,11,36}),unit({0,36,-11}),960,1280,800}}) {
        canvas.start(1280,800);
        drawFill(pack,camera);
        auto compare=[&](size_t i,size_t j,Vec expected,Color c) {
            const auto& a=canvas.vertices.at(i);
            const auto& b=canvas.vertices.at(j);
            auto v=camera.screen(camera.view(expected));
            if(a.color.r!=c.r || a.color.a!=c.a ||
               std::hypot(.5*(a.position.x+b.position.x)-v.x,.5*(a.position.y+b.position.y)-v.y)>.001)
                throw std::runtime_error("diagnostic fill differs from submitted mesh");
        };
        for(size_t i=0;i<pack.indices.size();++i) {
            compare(i,i,pack.point(i),fillTint);
            size_t base=pack.indices.size()+6*i;
            compare(base,base+5,pack.point(i),wireTint);
            compare(base+1,base+2,pack.point(i%3==2?i-2:i+1),wireTint);
        }
        if(path) {
            std::ofstream out(std::string(path)+(view?"-side.bin":"-top.bin"),std::ios::binary);
            for(auto& v:canvas.vertices) {
                out.write(reinterpret_cast<const char*>(&v.position.x),sizeof(float));
                out.write(reinterpret_cast<const char*>(&v.position.y),sizeof(float));
                out.write(reinterpret_cast<const char*>(&v.color),4);
            }
            if(!out) throw std::runtime_error("diagnostic capture");
        }
        ++view;
    }
}
void inspection() {
    using namespace route_inspection;
    Curve a{},b{};
    a.bankLimit=b.bankLimit=.1;
    for(int i=-5;i<=5;++i) {
        a.stations.push_back({{double(i),0,0},{1,0,0},unit({0,.05,1}),double(i+5),1.5});
        b.stations.push_back({{0,double(i),.5},{0,1,0},unit({.06,0,1}),double(i+5),1.2});
    }
    b.source.mode=Mode::rail;
    const route_inspection::Camera camera{{0,-14,12},{1,0,0},unit({0,12,14}),unit({0,14,-12}),730,1280,800};
    const std::array modes{Mode::road,Mode::rail};
    workshop_ui::Canvas canvas;
    workshop_ui::Input input;
    workshop_ui::Frame frame(canvas,input);
    auto draw=[&](auto& first,auto& second,bool expect) {
        canvas.start(1280,800);
        const auto tested=detect(std::array{first,second});
        auto groups=group(tested);
        testedVolumes(tested,groups,modes,camera);
        auto visible=[&](Color color) {
            return std::ranges::any_of(canvas.vertices,[&](const auto& v){
                return v.position.x<camera.width-310 && v.color.r==color.r && v.color.g==color.g && v.color.b==color.b;
            });
        };
        if(!visible(road) || !visible(rail) || visible(hit)!=expect)
            throw std::runtime_error("incorrect tested-volume colours");
        const auto volumeCount=canvas.vertices.size();
        canvas.start(1280,800);
        drawCurves(tested,modes,camera);
        if(!visible(road) || !visible(rail) || visible(hit) || canvas.vertices.size()>=volumeCount)
            throw std::runtime_error("curves view contains contacts or missing centrelines");
        canvas.start(1280,800);
        testedVolumes(tested,groups,modes,camera);
        for(const auto& g:groups) {
            const auto& record=tested.hits[g.closest];
            for(auto p:{record.onA.position,record.onB.position}) {
                const auto xy=camera.screen(camera.view(p));
                if(!std::ranges::any_of(canvas.vertices,[&](auto& v){
                    return v.color.r==hit.r && std::hypot(v.position.x-xy.x,v.position.y-xy.y)<5;
                })) throw std::runtime_error("marker missed original contact");
            }
        }
        for(const auto& s:tested.sections) {
            const auto expected=s.first.edge(-1)-s.first.up*tested.halfHeight;
            if(length(expected-s.corners[0])>1e-8) throw std::runtime_error("debug section changed");
        }
    };
    draw(a,b,true);
    for(auto& p:b.stations) p.position.z=3.5;
    draw(a,b,false);
    b=a;
    for(auto& p:b.stations) p.position.y+=2;
    draw(a,b,true);
    Curve loop{};
    for(auto v:std::array{Vec{-4,-4,0},Vec{4,4,0},Vec{-4,4,0},Vec{4,-4,0}}) {
        Station p{v};
        p.halfWidth=.4;
        loop.stations.push_back(p);
    }
    updateFrames(loop,std::vector<Vec>(4,{0,0,1}));
    for(auto& p:b.stations) p.position.z=4;
    draw(loop,b,true);
    auto lineCurve=[](Vec a,Vec b) {
        Curve c{};
        Vec t=unit(b-a);
        c.stations={{a,t,{0,0,1},0,.65},{b,t,{0,0,1},length(b-a),.65}};
        return c;
    };
    auto sweep=detect(std::array{
        lineCurve({-7,-3,0},{6,-3,0}),lineCurve({-3,-3,0},{1,0,0}),
        lineCurve({-6,1,0},{5,1,0}),lineCurve({-6,5,0},{5,5,0}),
        lineCurve({-5.5,.5,0},{-5.5,5.5,0}),lineCurve({4.5,.5,0},{4.5,5.5,0}),
        lineCurve({0,-6,4},{0,6,4})});
    auto sheets=pavement::outlines(sweep).value();
    if(!pavement::roundCorners(sheets,sweep)) throw std::runtime_error("diagnostic return");
    const route_inspection::Camera overhead{{0,0,25},{1,0,0},{0,1,0},{0,0,-1},800,1280,800};
    size_t sizes[2]{};
    for(auto view:{View::sharp,View::rounded}) {
        bool sharp=view==View::sharp;
        auto lines=capture(sheets,sweep,view).value();
        sizes[sharp]=lines.size();
        canvas.start(1280,800);
        drawOutline(lines,overhead);
        size_t count=0;
        bool hole=false,upper=false;
        for(auto& sheet:sheets) {
            const auto& outline=sharp?sheet.sharp:sheet.rounded;
            for(auto& ring:outline.loops) for(size_t j=0;j<ring.size();++j) {
                auto& l=lines.at(count);
                hole|=l.hole;
                upper|=l.a.z==4;
                if(l.a.xy()!=ring[j] || l.b.xy()!=ring[(j+1)%ring.size()] ||
                   l.hole!=(pavement::area(ring)<0) || std::min(std::abs(l.a.z),std::abs(l.a.z-4))>1e-8)
                    throw std::runtime_error("wrong outline stage or height");
                auto p=overhead.screen(overhead.view(l.a));
                const auto& u=canvas.vertices.at(6*count);
                const auto& v=canvas.vertices.at(6*count+5);
                if(u.color.r!=(l.hole?inside:outside).r ||
                   std::hypot(p.x-(u.position.x+v.position.x)/2,p.y-(u.position.y+v.position.y)/2)>.001)
                    throw std::runtime_error("outline projection changed");
                ++count;
            }
        }
        if(!hole || !upper || count!=lines.size()) throw std::runtime_error("seam or missing contour");
    }
    if(sizes[0]<=sizes[1]) throw std::runtime_error("missing rounded view");
}
// Optional replay of the exact native, cached workshop tiles. The normal
// CTest invocation stays independent of network and user cache state.
void workshopInspection(const std::filesystem::path& directory,bool v12,
                        std::optional<world::Geodetic> camera={}) {
    auto scene=std::make_unique<Scene>();
    constexpr float u=float(units);
    const auto location=scene->terrainFrame().toLocal(camera.value_or(scene->getGlobalLocation()));
    scene->setObserver({camera?float(location.east_m)*u:-203.48f*u,
                        camera?float(location.north_m)*u:-13.88f*u,110.f*u},true);
    std::vector<world::TileKey> keys{camera?world::tileFor(*camera,15):world::TileKey{15,18117,11467}};
    world::MapWindow maps{},detail{};
    for(auto& entry:std::filesystem::directory_iterator(directory)) {
        world::TileKey key{};
        if(std::sscanf(entry.path().filename().string().c_str(),"%d-%d-%d.bin",&key.zoom,&key.x,&key.y)!=3) continue;
        std::ifstream file(entry.path(),std::ios::binary);
        auto bytes=std::make_shared<const std::string>(std::istreambuf_iterator<char>(file),std::istreambuf_iterator<char>());
        if(key.zoom==15) {
            if(key!=keys[0]) keys.push_back(key);
            auto image = media::decodeImage({reinterpret_cast<const unsigned char*>(bytes->data()),bytes->size()});
            if(!image.pixels || image.width!=256 || image.height!=256) throw std::runtime_error("invalid workshop DEM");
            std::vector<float> z;
            for(int i=0;i<256*256;++i) {
                const auto* p=image.pixels.get()+4*i;
                z.push_back(world::terrariumElevation(p[0],p[1],p[2],p[3]));
            }
            scene->setTerrainTile({key,256,std::move(z)});
        } else if(key.zoom==13 || key.zoom==14) {
            auto map=world::decodeMap(key,*bytes,key.zoom==14,nullptr,false,bytes,{14,14});
            if(!map) throw std::runtime_error("invalid workshop map");
            (key.zoom==13?maps:detail)[world::MapTile::slot(key)]=map;
        }
    }
    scene->evictTerrainTiles(keys);
    scene->setMapWindow(maps,detail);
    scene->setTerrainLod(0);
    SceneState<float> state{};
    if(v12) {
        state.model=SceneModel::v12;
        state.propellerDiameter_m=3.3f;
    }
    scene->build(state);
    scene->enableTerrainWorker();
    const bool direct=std::getenv("ENGINE_TEST_ROUTE_DIRECT")!=nullptr;
    if(direct) scene->enableRouteStreaming({}, {}, true);
    scene->inspectRoutes(true);
    auto deadline=std::chrono::steady_clock::now()+std::chrono::seconds(direct?120:30);
    size_t installed=0;
    while(!(direct?scene->routeCandidate().get():scene->routeSnapshot()) && std::chrono::steady_clock::now()<deadline) {
        if(direct) scene->stageRouteUpload({});
        scene->build(state);
        if(direct && !scene->routeCandidate()) if(auto cell=scene->nextRouteCell(world::routes::uploadRadius)) {
            if(cell->radius!=50 || geometryTileCentre(cell->centre)!=cell->centre ||
               cell->drawing.cells.size()>16 || cell->drawing.cells.empty())
                throw std::runtime_error("expected a 100 m rendered tile with a 4 by 4 wheel grid");
            namespace ri=route_inspection;
            const auto frame=scene->routeInspection(ri::leanCache?ri::View::geometry:ri::View::fill);
            if(!frame.ready || !cell->product || (ri::leanCache?
                (!cell->geometryTiles.contains(cell->centre) || !cell->geometryTiles.at(cell->centre).empty()):
                !frame.fill.contains(cell->centre)))
                throw std::runtime_error("completed geometry unavailable for early display");
            route_draw::Upload upload{cell};
            upload.select({float(cell->centre.x)*u,float(cell->centre.y)*u},u);
            std::vector<std::byte> bytes(upload.size());
            upload.advance(bytes);
            scene->installRouteCell(upload.ready());
            if(scene->residentRoutes().empty() || scene->residentRoutes().back()!=cell)
                throw std::runtime_error("early geometry upload did not install");
            ++installed;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    if(direct) {
        std::cerr<<"Cells published before combined geometry "<<installed<<'\n';
        if(!installed) throw std::runtime_error("no early cell publications");
    }
    const auto* data=direct?scene->routeCandidate().get():scene->routeSnapshot();
    if(!data) throw std::runtime_error("workshop capture timed out");
    std::cerr<<"Workshop ways "<<data->modes.size()<<" sections "<<data->tested.sections.size()
             <<" contacts "<<data->groups.size()<<" faces "<<data->drawing.indices.size()/3<<'\n';
    if(!data->reason.empty()) throw std::runtime_error(data->reason);
    if((!route_inspection::leanCache && data->sharp.empty()) || data->rounded.empty() || data->drawing.indices.empty())
        throw std::runtime_error("missing workshop outline or triangulation");
    if(!data->product) throw std::runtime_error("incomplete district "+data->productFailure);
    auto stats=scene->routeStatistics();
    std::cerr<<"District lanes "<<data->product->traffic->lanes.size()<<" marks "<<data->product->markings.size()
             <<" structure faces "<<data->product->structures.skin.size()<<" track parts "<<data->product->track.parts.size()
             <<" retained bytes "<<stats.cacheBytes<<'\n';
    if(direct) {
        const auto sleepers=std::ranges::count_if(data->prisms,[](const auto& p){return p.material.w==0;});
        std::cerr<<"Instances "<<data->prisms.size()<<" sleeper sections "<<sleepers
                 <<" instance bytes "<<data->prisms.size()*sizeof(route_inspection::Prism)
                 <<" expanded bytes "<<data->prisms.size()*36*sizeof(SceneVertex)<<'\n';
        if(!data->compactDetails || !data->details.empty() || !data->product->track.parts.empty() ||
           !data->product->structures.members.parts.empty()) throw std::runtime_error("duplicated compact geometry");
        if(data->radius!=geometryRadius) throw std::runtime_error("direct replay missed full geometry");
        return;
    }
    if(std::getenv("ENGINE_TEST_ROUTE_TIMINGS")) {
        // Keep the synthetic truck outside the upload area. Occupied
        // handoffs are exercised separately in liveInspection.
        scene->truck.x=10000;
        const auto first=scene->routeCandidate();
        scene->stageRouteUpload(first);
        scene->build(state);
        const auto limit=std::chrono::steady_clock::now()+std::chrono::seconds(180);
        while(scene->routeCandidate()==first && std::chrono::steady_clock::now()<limit) {
            scene->stageRouteUpload({});
            scene->build(state);
            std::this_thread::sleep_for(std::chrono::milliseconds(25));
        }
        const auto wide=scene->routeCandidate();
        if(!wide || wide->radius!=world::routes::geometryRadius || !wide->product)
            throw std::runtime_error(wide?"preload failed "+wide->reason+" "+wide->productFailure:"missing preload");
        scene->stageRouteUpload(wide);
        scene->build(state);
        if(scene->publishedRoutes()!=wide.get()) throw std::runtime_error("preload not published");
        std::cerr<<"Preload ways "<<wide->modes.size()<<" sections "<<wide->tested.sections.size()
                 <<" contacts "<<wide->groups.size()<<" vertices "<<wide->drawing.vertices.size()<<" faces "<<wide->drawing.indices.size()/3
                 <<" bytes "<<scene->routeStatistics().cacheBytes<<'\n';
    }
}
void paintCoverage() {
    using namespace bridge_layout;
    using Routes=world::mvt::Routes;
    const world::TileKey key{13,4530,2865};
    auto tile=std::make_shared<world::MapTile>();
    tile->key=key;
    Routes routes(key);
    int budget=100000;
    const world::mvt::Path path{{230,256},{282,256}};
    routes.add(*tile,path,9,false,false,budget);
    routes.add(*tile,path,9,false,true,budget,0,{},2);
    routes.add(*tile,path,4,true,false,budget);
    routes.finish(*tile);
    world::MapWindow maps{};
    const auto slot=world::MapTile::slot(key);
    maps[slot]=tile;
    const auto centre=world::tileCenter(key);
    RampCuts cuts;
    bool complete=false;
    cuts.add(maps,centre,{10,0},false,2);
    auto bridge=cuts.finish(maps,&complete)[slot];
    if(!complete || !bridge || bridge->flags.size()!=1 ||
       bridge->flags.front().first!=Routes::header+5 || bridge->tail.size()!=2)
        throw std::runtime_error("partial bridge coverage erased adjacent level or rail");
    const auto range=bridge->tail.front();
    if(!(range&65535u) || range>>16==65535) throw std::runtime_error("partial paint erased whole way");
    cuts.add(maps,centre,{10,0},true,0);
    auto both=cuts.finish(maps,&complete)[slot];
    if(!complete || !both || both->flags.size()!=2 || both->flags.back().first!=Routes::header+8 ||
       bridge->flags.size()!=1) throw std::runtime_error("rail arrival mutated old coverage");
    // Two different, coincident ways on the same level. Exercise the
    // real decoder and slot edits, including restoration after eviction.
    const auto parallel=route_fixture::layer(71,"primary",{{1840,2048},{2048,2048},{2256,2048}})+
                        route_fixture::layer(72,"primary",{{1840,2048},{2256,2048}});
    world::MapWindow overlap{};
    const auto adjacent=world::decodeMap(key,parallel);
    if(!adjacent || adjacent->strokeSource(Routes::header)!=71 ||
       adjacent->strokeSource(Routes::header+3)!=71 || adjacent->strokeSource(Routes::header+6)!=72 ||
       adjacent->strokeSource(Routes::header+9)) throw std::runtime_error("stroke identity lost at decode");
    overlap[slot]=adjacent;
    RampCuts independent;
    independent.add(overlap,centre,{10,0},false,0,71);
    auto patch=independent.finish(overlap,&complete)[slot];
    if(!complete || !patch || patch->flags.size()!=2) throw std::runtime_error("wrong source coverage");
    auto words=std::make_unique<std::array<unsigned,RoadPaint::capacity>>();
    std::ranges::copy(adjacent->transport,words->begin());
    patch->apply(*words);
    if(!((*words)[Routes::header+2]&RoadPaint::clipped) ||
       !((*words)[Routes::header+5]&RoadPaint::clipped) ||
       (*words)[Routes::header+8]!=adjacent->transport[Routes::header+8])
        throw std::runtime_error("unrelated road paint suppressed");
    patch->restore(*words);
    if(!std::ranges::equal(adjacent->transport,std::span(*words).first(adjacent->transport.size())))
        throw std::runtime_error("road paint did not return after eviction");
    tile->transport.resize(RoadPaint::capacity);
    if(cuts.finish(maps,&complete)[slot] || complete)
        throw std::runtime_error("partial coverage published when paint slot was full");
}

void curveTiles() {
    using Routes=world::mvt::Routes;
    static_assert(curveTileSide*2==(1<<(elevationZoom-generalZoom)));
    const world::TileKey key{13,4530,2865};
    Network input;
    std::vector<std::vector<PlanSample>> plans;
    Routes reference(key);
    world::MapTile tile{};
    tile.key=key;
    int budget=8000000;
    for(auto mode:{Mode::road,Mode::rail}) {
        for(int y=0;y<4;++y) for(int x=0;x<4;++x)
            input.coverage.push_back({{15,4*key.x+x,4*key.y+y},key,mode,1,{}});
        Attributes a{};
        a.mode=mode;
        a.kind=mode==Mode::rail?"rail":"primary";
        a.layer=mode==Mode::rail?9:0;
        input.ways.push_back({a,{}});
        auto& way=plans.emplace_back();
        // Both alignments cross each child seam and return to the first child.
        for(XY p:std::array<XY,6>{{{.5,.5},{2,.5},{3.5,1.5},{3,3},{1,3},{.5,.5}}})
            way.push_back({{},{4*key.x+p.x,4*key.y+p.y},double(way.size())});
        reference.add(tile,tilePath(key,way),int(std::round(Settings{}.profile(a).width)),
                      mode==Mode::rail,false,budget,0,{},a.layer);
    }
    RouteFocus focus;
    focus.projected={4.*key.x+3,4.*key.y+3};
    auto result=route_draw::routePaint({},input,{},plans,{},&focus);
    const auto jobs=focus.preview(true);
    for(int y:{1,3}) for(int x:{1,3})
        if(jobs.size()!=4 || jobs.at({4.*key.x+x,4.*key.y+y})!=TileState::finished)
            throw std::runtime_error("expected four completed half-side curve jobs");
    const auto& paint=result.uncut[world::MapTile::slot(key)];
    if(!paint || result.segments.size()!=2 || result.segments[0].size()!=5 || result.segments[1].size()!=5)
        throw std::runtime_error("lost a curve interval at a child seam");
    const auto& data=paint->source->transport;
    if(!std::equal(reference.segments.begin(),reference.segments.end(),data.begin()+Routes::header))
        throw std::runtime_error("split paint changed geometry, phase, layer or order");
    for(size_t i=0;i<reference.index.size();++i) {
        const auto& bin=reference.index[i];
        if((data[i]&255)!=bin.size() || !std::equal(bin.begin(),bin.end(),data.begin()+(data[i]>>8)))
            throw std::runtime_error("split paint duplicated or lost a bin");
    }
}
void sourcePaintCoverage() {
    using namespace bridge_layout;
    using Routes=world::mvt::Routes;
    const world::TileKey key{13,4530,2865},area{15,4*key.x+1,4*key.y+1};
    const size_t slot=world::MapTile::slot(key);
    world::MapWindow maps{};
    // A lower zoom can merge mapped streets under a different feature ID.
    maps[slot]=world::decodeMap(key,route_fixture::layer(71,"primary",{{1200,1536},{1860,1536}}));
    if(!maps[slot]) throw std::runtime_error("missing general paint");
    Network input;
    for(auto mode:{Mode::road,Mode::rail}) input.coverage.push_back({area,{14,9060,5730},mode,1,{}});
    const auto add=[&](unsigned id,Mode mode,int layer) {
        Attributes a{};
        a.id=id;
        a.mode=mode;
        a.kind=mode==Mode::rail?"rail":"primary";
        a.layer=layer;
        a.bridge=layer!=0;
        input.ways.push_back({a,{{area.x+.15,area.y+.5},{area.x+.85,area.y+.5}}});
    };
    add(85,Mode::road,2);
    add(86,Mode::road,0);
    add(87,Mode::rail,0);
    add(88,Mode::road,0);
    const std::array<route_draw::PaintInterval,3> runs{{{0,.25,.75},{2,0,1},{1,0,1}}};
    auto words=std::make_unique<std::array<unsigned,RoadPaint::capacity>>();
    std::vector<std::vector<PlanSample>> curves;
    const world::LocalFrame frame(world::tileCenter(key));
    for(auto& way:input.ways) curves.push_back(planCurve(way,frame));
    const auto plan=route_draw::routePaint(maps,input,{},curves);
    for(size_t count=1;count<=runs.size();++count) {
        auto patch=plan.cover(std::span(runs).first(count))[slot];
        if(!patch || patch->flags.size()!=count) throw std::runtime_error("source paint missing");
        const auto& original=patch->source->transport;
        std::ranges::copy(original,words->begin());
        const auto bin=(*words)[Routes::binAt({192,192})];
        if((bin&255)!=4) throw std::runtime_error("parent stroke survived native detail");
        const auto flags=[&](unsigned i){return (*words)[(*words)[(bin>>8)+i]+2];};
        for(int frame=0;frame<4;++frame) {
            if(frame%2) patch->apply(*words);
            else patch->restore(*words);
            const auto clipped=[&](unsigned i){return bool(flags(i)&RoadPaint::clipped);};
            if(clipped(0)!=bool(frame%2) || clipped(1)!=(frame%2 && count==3) ||
               clipped(2)!=(frame%2 && count>=2) || clipped(3))
                throw std::runtime_error("paint leaked across modes, levels or coincident sources");
            if(frame%2) {
                const auto cut=(*words)[RoadPaint::capacity-(flags(0)>>16)-1];
                if((cut&65535)!=16383 || (cut>>16)!=49152)
                    throw std::runtime_error("partial road coverage changed at a source cut");
            } else if(!std::ranges::equal(original,std::span(*words).first(original.size())))
                throw std::runtime_error("paint failed to return on eviction");
        }
    }
}
void placementDefaults() {
    constexpr std::array names{"ENGINE_ROUTE_CORNER_RADIUS_M","ENGINE_ROUTE_SHORT_BRIDGE_APPROACH_M",
                               "ENGINE_ROUTE_BRIDGE_APPROACH_M","ENGINE_ROUTE_BRIDGE_MAX_SLOPE_PERCENT"};
    constexpr std::array values{"3.5","28","103","9"};
    const auto set=[](const char* name,const char* value) {
#ifdef _WIN32
        _putenv_s(name,value?value:"");
#else
        if(value) setenv(name,value,1);
        else unsetenv(name);
#endif
    };
    std::array<std::optional<std::string>,names.size()> saved;
    for(size_t i=0;i<names.size();++i) {
        if(auto v=std::getenv(names[i])) saved[i]=v;
        set(names[i],nullptr);
    }
    const Parameters defaults{9.8,10,5,32,125,12,12,3,8,2.5,5};
    auto session=std::make_unique<Scene>();
    if(session->routeParameters()!=defaults) throw std::runtime_error("incorrect placement defaults");
    for(size_t i=0;i<names.size();++i) set(names[i],values[i]);
    session->setRouteCacheBudget(0);
    for(size_t i=0;i<names.size();++i) set(names[i],saved[i]?saved[i]->c_str():nullptr);
    session->inspectRoutes(true);
    if(session->routeParameters()!=Parameters{9.8,10,5,28,103,9,9,3,8,3.5,5})
        throw std::runtime_error("startup overrides lost");
    for(const auto& control:controls) {
        auto wrong=defaults;
        wrong.*control.field=std::numeric_limits<double>::infinity();
        if(session->setRouteParameters(wrong)) throw std::runtime_error("infinite setting accepted");
    }
}
void districtCurves() {
    if(Parameters{}.clearance!=5 || Parameters{}.shortClearance!=1 ||
       Parameters{}.clearance!=BridgeSettings{}.clearance)
        throw std::runtime_error("bridge height defaults");
    {
        route_inspection::Snapshot tile;
        tile.cell=true;
        tile.radius=50;
        tile.centre={800,0};
        tile.bottom=2;
        tile.top=5;
        if(!route_draw::inRenderRange(tile,{},{1,0,0},750,1) ||
           route_draw::inRenderRange(tile,{},{1,0,0},749,1) ||
           route_draw::inRenderRange(tile,{-1,0,0},{1,0,0},1000,1) ||
           !route_draw::inRenderRange(tile,{0,0,10},{0,0,-1},5,1) ||
           route_draw::inRenderRange(tile,{0,0,10},{0,0,-1},4,1))
            throw std::runtime_error("GPU radius or far-plane tile retirement");
    }
    if(geometryRadius!=750 || sharpRadius!=1000 || uploadRadius!=750 ||
       !Window{{1200,0},200}.intersectsDisk({},sharpRadius) ||
       Window{{1201,0},200}.intersectsDisk({},sharpRadius) ||
       Window{{1400,1400},200}.intersectsDisk({},sharpRadius))
        throw std::runtime_error("sharp radius must use nearest cell edge, including diagonal distance");
    Curve diagonal{};
    diagonal.stations={Station{{600,600,0}},Station{{620,620,0}}};
    const Window square{{},geometryRadius};
    if(!square.runs(diagonal,square).empty() || square.runs(diagonal,Window{{},sharpRadius}).empty())
        throw std::runtime_error("diagonal section should be sharp only");
    // At the equator this tile is over 9 km from the camera tile.
    const world::TileKey tile{13,4098,4096};
    const world::LocalFrame frame(world::tileCenter({13,4096,4096}));
    const auto bytes=std::make_shared<const std::string>(
        route_fixture::layer(71,"primary",{{1060,1100},{1160,1100},{1160,1300}})+
        route_fixture::layer(72,"rail",{{1200,1100},{1300,1100},{1300,1300}}));
    const std::array<Input,1> inputs{{{tile,bytes,1}}};
    const auto outer=collect(outerCells({},inputs),{},inputs);
    District district;
    std::vector<std::vector<PlanSample>> plans;
    HorizontalPlans shared;
    {
        // Hold one curve producer. Only the junction consumes that input.
        HorizontalPlans fits;
        const auto& west=outer.ways.at(0);
        const auto& east=outer.ways.at(1);
        std::promise<void> release,joined;
        auto wait=release.get_future().share();
        auto junction=joined.get_future();
        route_inspection::PreloadWorker left,right;
        route_inspection::ReadyGeometry<int> outlines;
        outlines.update([](int cell){return RoutePriority{double(cell*cell)};});
        std::promise<pavement::Sheets> publication;
        auto result=publication.get_future();
        auto held=left.submit([&]{
            wait.wait();
            fits.get(west,frame);
            if(fits.ready(east)) outlines.publish(0,[&]{joined.set_value();});
        });
        auto local=right.submit([&]{
            fits.get(east,frame);
            outlines.publish(1,[&]{
                const auto& path=fits.get(east,frame);
                const auto p=path.samples.front().metres;
                const auto point=[&](double x,double y){return Sample{{p.x+x,p.y+y,0},{0,0,1}};};
                Ground ground;
                const auto a=point(-400,-400),b=point(400,-400),c=point(400,400),d=point(-400,400);
                ground.add({a,b,c});
                ground.add({a,c,d});
                auto curve=tracePlan(east.attributes,path,ground);
                if(!curve) return;
                const auto sweep=detect(std::array{*curve},1.5);
                auto sheets=pavement::outlines(sweep);
                if(!sheets) return;
                auto growth=pavement::growCorners(*sheets);
                if(growth) publication.set_value(pavement::mergeGrowth(*sheets,sweep,*growth));
            });
        });
        const bool independent=result.wait_for(std::chrono::seconds(5))==std::future_status::ready &&
            !result.get().empty() && fits.ready(east) && !fits.ready(west) &&
            junction.wait_for(std::chrono::seconds(0))!=std::future_status::ready;
        release.set_value();
        held.get();
        local.get();
        if(!independent || junction.wait_for(std::chrono::seconds(3))!=std::future_status::ready)
            throw std::runtime_error("western curve delayed eastern outlines or junction failed to resume");
    }
    {
        // Fill all three uploader lanes. Replace the unclaimed set while
        // all are busy, then release one lane without ticking a frame.
        using namespace std::chrono_literals;
        std::promise<void> release,one;
        auto gate=release.get_future().share(),first=one.get_future().share();
        std::atomic<int> busy=0,stale=0,duplicate=0,claims=0;
        std::promise<int> published;
        auto result=published.get_future();
        route_inspection::ReadyGeometry<int> pool;
        std::map<int,std::function<void()>> jobs;
        for(int i=1;i<=5;++i) jobs[i]=[&,i]{
            if(i>3) {++stale;return;}
            ++busy;
            (i==1?first:gate).wait();
        };
        pool.replace([](int i){return RoutePriority{double(i)};},std::move(jobs));
        auto deadline=std::chrono::steady_clock::now()+5s;
        while(busy.load()!=3 && std::chrono::steady_clock::now()<deadline) std::this_thread::sleep_for(1ms);
        std::map<int,std::function<void()>> moved;
        for(int i:{1,2,3}) moved[i]=[&]{++duplicate;};
        for(int i:{6,7,8}) moved[i]=[&,i]{
            if(++claims==1) published.set_value(i);
            gate.wait();
        };
        pool.replace([](int i){return RoutePriority{std::abs(8.-i)};},std::move(moved));
        one.set_value();
        bool correct=busy==3 && result.wait_for(5s)==std::future_status::ready && result.get()==8;
        release.set_value();
        deadline=std::chrono::steady_clock::now()+5s;
        while(claims.load()<3 && std::chrono::steady_clock::now()<deadline) std::this_thread::sleep_for(1ms);
        if(!correct || duplicate || stale || claims!=3)
            throw std::runtime_error("upload lane nearest claim, exclusion or cancellation");
    }
    {
        RouteFocus camera;
        camera.forward={1,0};
        camera.cosine=.8;
        const std::array<XY,5> centres{{{-70,0},{95,0},{-180,0},{225,0},{235,0}}};
        RouteScheduler tiles(centres.size(),{{},&camera,{},false,[&](size_t i){return centres[i];}});
        const auto rank=[&](size_t i,XY eye) {
            return RoutePriority{tileDistance(eye.x,eye.y,centres[i].x-50,-50,100)};
        };
        if(tiles.claim(rank)!=0 || tiles.claim(rank)!=1 || tiles.claim(rank)!=3)
            throw std::runtime_error("nearby area first, then visible within a distance band");
        if(!(RoutePriority{199.*199}.inView(false)<RoutePriority{200.*200}.inView(true)))
            throw std::runtime_error("visibility skipped a closer band");
        camera.forward={-1,0};
        if(tiles.claim(rank)!=2 || tiles.claim(rank)!=4 || tiles.claim(rank))
            throw std::runtime_error("unclaimed work did not follow turn or lost an offscreen tile");
        camera.projectedMetres=100;
        camera.forward={0,1};
        const auto projected=camera.view(true);
        if(!projected.visible({0,-2},.1) || projected.visible({0,2},.1) ||
           !(RoutePriority{1.8*1.8}.inView(true,projected.metresPerUnit)<
             RoutePriority{1.2*1.2}.inView(false,projected.metresPerUnit)))
            throw std::runtime_error("projected camera direction or distance units");
    }
    // One dispatch policy, independent footprints and cancellation.
    RouteFocus moving;
    std::stop_source obsolete;
    RouteScheduler jobs(5,{{},&moving,obsolete.get_token()});
    auto rank=[](size_t i,XY eye)->std::optional<RoutePriority> {
        const double distance=std::abs(eye.x-100*i);
        if(distance>310) return {};
        return RoutePriority{distance};
    };
    if(jobs.claim(rank)!=0) throw std::runtime_error("initial route priority");
    moving.local={420,0};
    if(jobs.claim(rank)!=4) throw std::runtime_error("stale route priority");
    moving.local={100,0};
    if(jobs.claim(rank)!=1)
        throw std::runtime_error("returning camera missed a newly eligible route");
    RouteBatch batch;
    const auto now=RouteBatch::Clock::now();
    if(!batch.due(false,now) || batch.due(false,now+std::chrono::milliseconds(99)) ||
       !batch.due(false,now+std::chrono::milliseconds(100)) || !batch.due(true,now+std::chrono::milliseconds(101)))
        throw std::runtime_error("route batch deadline or immediate invalidation failed");
    RouteScheduler independent(5,{{},&moving,{}});
    RouteScheduler cancelled(5,{{},&moving,obsolete.get_token()});
    obsolete.request_stop();
    if(cancelled.claim(rank) || independent.claim(rank)!=1)
        throw std::runtime_error("route queues shared cancellation or eligibility");
    RouteScheduler labelled(3,{{},&moving,{},false,[](size_t i){return XY{100.*i,0};}});
    if(labelled.claim(rank)!=1) throw std::runtime_error("initial F8 job");
    auto labels=moving.geometry.load();
    if(!labels || labels->preview().at({100,0})!=TileState::processing ||
       labels->preview().at({200,0})!=TileState::waiting)
        throw std::runtime_error("F8 pending and active tiles disagree with dispatcher");
    labelled.finish(1);
    moving.local={190,0};
    if(labelled.claim(rank)!=2 || labels->preview().at({100,0})!=TileState::finished ||
       labels->preview().at({200,0})!=TileState::processing)
        throw std::runtime_error("F8 tile state did not follow camera");
    moving.publish(false,std::make_shared<PendingTiles>(0));
    if(moving.preview(false).at({100,0})!=TileState::finished)
        throw std::runtime_error("finished tile vanished between geometry batches");
    if(moving.preview(false).at({0,0})!=TileState::waiting)
        throw std::runtime_error("waiting footprint vanished during an empty handoff");
    for(bool curves:{false,true}) {
        RouteFocus focus;
        auto ready=std::make_shared<PendingTiles>(1);
        ready->tiles[0]={{0,0}};
        ready->state[0]=TileState::finished;
        focus.publish(curves,ready);
        std::stop_source stopped;
        auto refresh=std::make_shared<PendingTiles>(2);
        refresh->tiles[0]={{0,0}};
        refresh->tiles[1]={{10,0}};
        refresh->cancel=stopped.get_token();
        focus.publish(curves,refresh);
        for(int step=0;step<3;++step) {
            if(step==1) stopped.request_stop();
            if(step==2) focus.publish(curves,std::make_shared<PendingTiles>(0));
            auto cells=focus.preview(curves);
            if(cells.at({0,0})!=TileState::finished || cells.at({10,0})!=TileState::waiting)
                throw std::runtime_error("refresh replaced cached green or blanked pending cells");
        }
    }
    std::array<std::atomic_int,300> visits{};
    parallelRoutes(visits.size(),[](size_t i,XY){return double(i%7);},
                   [&](size_t i){++visits[i];});
    for(auto& calls:visits) if(calls.load()!=1)
        throw std::runtime_error("route job was skipped or claimed twice");
    // Block the nearest job until the second job has written its own
    // slot. Later jobs must be able to publish without a prefix barrier.
    if(routeLanes()>1) {
        std::promise<void> farther;
        auto ready=farther.get_future();
        std::array<int,2> cache{};
        parallelRoutes(2,[](size_t i,XY){return tileDistance(0,0,i?0:64,0,64);},[&](size_t i) {
            if(i==1 && ready.wait_for(std::chrono::seconds(3))!=std::future_status::ready)
                throw std::runtime_error("parallel cache publication blocked");
            cache[i]=int(i+1);
            if(!i) farther.set_value();
        });
        if(cache!=std::array{1,2}) throw std::runtime_error("tile output misplaced");
    }
    {
        // Simulate the missing western curve and a junction needing both
        // sides. The east may publish before either is released.
        pavement::SheetCache cache;
        pavement::BoundaryData east;
        east.elevations={{{200,0,1},{205,0,1},{205,5,1},{200,5,1}}};
        std::promise<void> release,finished,junction;
        auto wait=release.get_future().share();
        auto built=finished.get_future();
        auto joined=junction.get_future();
        route_inspection::ReadyGeometry<int> ready;
        ready.update([](int cell){return RoutePriority{double(cell*cell)};});
        route_inspection::PreloadWorker westWorker,eastWorker;
        auto west=westWorker.submit([&]{
            wait.wait();
            ready.publish(0,[&]{junction.set_value();});
        });
        auto local=eastWorker.submit([&]{
            ready.publish(1,[&]{
                auto mesh=pavement::refine(east.elevations);
                if(mesh) cache.publish(east,*mesh,*mesh);
                finished.set_value();
            });
        });
        pavement::Mesh topology,solved;
        const bool independent=built.wait_for(std::chrono::seconds(3))==std::future_status::ready &&
            cache.read(east,topology,solved) && !solved.faces.empty() &&
            joined.wait_for(std::chrono::seconds(0))!=std::future_status::ready;
        release.set_value();
        west.get();
        local.get();
        if(!independent || joined.wait_for(std::chrono::seconds(3))!=std::future_status::ready)
            throw std::runtime_error("unrelated input blocked geometry or dependent work failed to resume");
        east.elevations.front().front().z+=0.01;
        if(cache.read(east,topology,solved)) throw std::runtime_error("changed sheet reused stale geometry");
    }
    {
        render::FrameGeometry geometry;
        route_draw::Upload upload;
        upload.slice=std::make_shared<route_draw::Upload::Slice>();
        upload.slice->vertexCount=21;
        upload.slice->trim.groups.push_back({{0,0,.5f},{.1f,.1f,.1f},3});
        upload.slice->structures.groups={{{5,0,.5f},{.1f,.1f,.1f},4},{{0,0,.5f},{.1f,.1f,.1f},7}};
        const route_draw::RouteFrustum frustum(MatrixToFloatV(MatrixIdentity()),{0,0,0,1});
        frame_adapter::routes(geometry.routes,{2,9},2,upload,frustum);
        if(!(geometry.routes.size()==2 && geometry.routes[0].vertices.first==21 &&
                geometry.routes[1].mesh==render::MeshId{2,9} && geometry.routes[1].vertices.first==108 &&
                geometry.routes[1].vertices.count==36 && geometry.routes[1].instances.first==4 &&
                geometry.routes[1].instances.count==3 && geometry.routes[0].binding==2 &&
                geometry.routes[1].binding==2 && geometry.routes[1].kind==render::RouteDraw::Kind::prism))
            throw std::runtime_error("Cull hidden prisms and preserve the route layer and instance base");

        upload.slice->pavement.groups.push_back({{0,0,.5f},{.1f,.1f,.1f},6});
        geometry.routes.clear();
        frame_adapter::routes(geometry.routes,{2,9},2,upload,frustum,true);
        if(!geometry.routes.empty()) throw std::runtime_error("Ground-only tile submitted shadow draws");

        const auto identity=MatrixToFloatV(MatrixIdentity());
        const route_draw::RouteFrustum camera(identity,{10,0,0,0}),beam(identity,{10,0,0,-1}),
                                       sun(identity,{10,0,0,1});
        if(!camera.intersects({10,0,.5f},{}) || !beam.intersects({10,0,.5f},{}) ||
           sun.intersects({10,0,.5f},{}) || !sun.intersects({0,0,.5f},{}) ||
           camera.intersects({10,0,-.1f},{}) || camera.intersects({10,0,1.1f},{}) ||
           !camera.intersects({10,0,-1.e-8f},{}) || beam.intersects({10,0,-1.e-8f},{}) ||
           !camera.intersects({10,2,.5f},{0,1,0}))
            throw std::runtime_error("route culling disagrees with pass origin or clip depth");
        auto reversed=identity;
        reversed.v[10]=-.5f;
        reversed.v[14]=1.5f;
        const route_draw::RouteFrustum depth(reversed,{});
        if(depth.intersects({0,0,0},{}) || !depth.intersects({0,0,2},{}) ||
           depth.intersects({0,0,4},{}) || !depth.intersects({0,0,4},{0,0,1}))
            throw std::runtime_error("route group clipped at reversed depth split");
        route_draw::DrawRanges ranges;
        const float xs[]={0,0,10,10,8,12,20,20,10};
        ranges.build(std::size(xs),2,[&](size_t i,auto add) {add(Vector3{xs[i],0,.5f});});
        std::vector<std::pair<uint32_t,uint32_t>> spans;
        ranges.visible(camera,[&](auto first,auto count){spans.emplace_back(first,count);});
        if(spans!=decltype(spans){{2,4},{8,1}})
            throw std::runtime_error("route draw spans lost a crossing group, gap or partial tail");
        spans.clear();
        ranges.visible(camera,[&](auto first,auto count){spans.emplace_back(first,count);},3,5);
        if(spans!=decltype(spans){{3,2}}) throw std::runtime_error("terrain span exceeded shadow rows");
        ranges.addCaster(1,2);
        ranges.addCaster(4,5);
        spans.clear();
        ranges.routeVisible(camera,true,[&](auto first,auto count){spans.emplace_back(first,count);});
        if(spans!=decltype(spans){{2,1},{4,2},{8,1}})
            throw std::runtime_error("Intersect route caster spans with each visible group");
        ranges.build(3,3,[&](size_t,auto add) {add(Vector3{10,0,-1});add(Vector3{10,0,2});});
        spans.clear();
        ranges.visible(camera,[&](auto first,auto count){spans.emplace_back(first,count);});
        if(spans!=decltype(spans){{0,3}}) throw std::runtime_error("stale terrain ranges or clipped water");
    }
    {
        auto compact=std::make_shared<route_inspection::Snapshot>();
        auto product=std::make_shared<route_draw::Product>();
        product->markings.resize(40);
        for(size_t i=0;i<product->markings.size();++i) {
            const double x=i<32 ? 0. : 10000.;
            product->markings[i].triangle={{{x,0,0},{x+1,0,0},{x,1,0}}};
        }
        compact->product=product;
        compact->compactDetails=true;
        route_draw::Upload disk{compact};
        if(disk.size()!=0 || disk.sourceBytes()!=120*sizeof(SceneVertex))
            throw std::runtime_error("Compact detail expansion missing from refresh allowance");
        route_draw::Upload::Slice previous;
        previous.detailCount=96;
        disk.select({},1,&previous);
        if(disk.detailCount()!=96 || disk.slice->details.capacity()<108 || disk.size()!=96*sizeof(SceneVertex))
            throw std::runtime_error("Compact district has no detail reserve");
    }
    {
        auto source=std::make_shared<route_inspection::Snapshot>();
        for(float x:{0.f,749.f,800.f}) for(auto p:{Vector3{x,0,0},Vector3{x+5,0,0},Vector3{x,5,0}}) {
            source->drawing.indices.push_back(uint32_t(source->drawing.vertices.size()));
            source->drawing.vertices.push_back({p});
            source->details.push_back({p});
        }
        for(float x:{0.f,749.f,800.f}) {
            route_inspection::Prism prism{};
            for(unsigned k=0;k<8;++k)
                prism.corners[k]={x+float(k&1)*5,float(k&2),float(k>>2)+.01f*k};
            prism.material={.28f,.19f,.12f,0};
            source->prisms.push_back(prism);
        }
        source->raisedFaces={0,1,0};
        source->detailCasters={0,1,0};
        source->prismCasters={0,1,0};
        route_draw::Upload local{source};
        if(local.sourceBytes()!=local.size()) throw std::runtime_error("Incorrect packed upload size");
        local.select({},1);
        const auto checkRoute=[&](uint32_t first,float x) {
            const route_draw::RouteFrustum view(MatrixToFloatV(MatrixIdentity()),{x,0,0,-1});
            std::vector<render::RouteDraw> colour,depth;
            frame_adapter::routes(colour,{3,2},1,local,view);
            frame_adapter::routes(depth,{3,2},1,local,view,true);
            if(colour.size()!=3 || colour[0].vertices.count!=6 || colour[1].vertices.count!=6 ||
               colour[2].instances.count!=2 || depth.size()!=3 ||
               depth[0].vertices.first!=first*3 || depth[0].vertices.count!=3 ||
               depth[1].vertices.first!=6+first*3 || depth[1].vertices.count!=3 ||
               depth[2].instances.first!=first || depth[2].instances.count!=1 ||
               depth[2].vertices.first!=colour[2].vertices.first || depth[2].vertices.count!=36)
                throw std::runtime_error("Mixed route tile lost its elevated caster or rendered ground shadows");
        };
        checkRoute(1,749);
        if(local.indexCount()!=6 || local.vertexCount()!=6 || local.detailCount()!=6 || local.prismCount()!=2)
            throw std::runtime_error("750 m upload lost crossing triangles or kept remote details");
        local.select({1500,0},1);
        checkRoute(0,749);
        if(local.indexCount()!=6 || local.slice->indices.front()!=0 || source->drawing.indices.size()!=9)
            throw std::runtime_error("GPU slice damaged cached F8 geometry");
        std::vector<std::byte> packed(local.size());
        local.advance(std::span(packed).first(local.prismOffset()+7));
        if(local.ready()) throw std::runtime_error("incomplete instance upload");
        route_inspection::Inspection gpu;
        source->geometryTiles.try_emplace(XY{850,50});
        route_draw::markUploaded(gpu,local);
        if(!gpu.uploads.empty()) throw std::runtime_error("unfinished GPU buffer marked uploaded");
        route_draw::markTransfer(gpu,*source,false);
        if(gpu.uploads.at({850,50})!=TileState::waiting) throw std::runtime_error("missing available upload");
        route_draw::markTransfer(gpu,*source,true);
        if(gpu.uploads.at({850,50})!=TileState::processing) throw std::runtime_error("missing claimed upload");
        local.advance(std::span(packed).subspan(local.written));
        checkRoute(0,749);
        gpu.uploads.clear();
        route_draw::markUploaded(gpu,local);
        if(gpu.uploads.size()!=2 || gpu.uploads.at({850,50})!=TileState::finished || gpu.uploads.contains({50,50}))
            throw std::runtime_error("GPU tile map reported CPU-only coverage");
        route_draw::markTransfer(gpu,*source,false);
        if(gpu.uploads.at({850,50})!=TileState::waiting)
            throw std::runtime_error("old GPU tile masked a replacement");
        if(local.prismCount()!=2 || local.slice->prisms.capacity() ||
           !std::ranges::equal(std::span(packed).subspan(local.prismOffset()),
                               std::as_bytes(std::span(source->prisms).subspan(1))))
            throw std::runtime_error("instance corners, material or coverage changed during upload");
        if(!local.ready() || local.size()!=packed.size() || local.indexCount()!=6 ||
           local.slice->indices.capacity() || local.slice->vertices.capacity() || local.slice->details.capacity())
            throw std::runtime_error("upload retained staging buffers or lost draw counts");
        const route_draw::RouteFrustum edge(MatrixToFloatV(MatrixIdentity()),{805,0,0,-1});
        for(const auto* ranges:{&local.slice->pavement,&local.slice->trim,&local.slice->structures}) {
            uint32_t drawn=0;
            ranges->visible(edge,[&](auto,auto count){drawn+=count;});
            if(drawn!=(ranges==&local.slice->structures ? 2u : 6u))
                throw std::runtime_error("uploaded route lost visible bounds after releasing staging data");
        }
        const auto previous=local.slice;
        local.select({2000,0},1,previous.get());
        if(local.size()!=0 || !local.ready()) throw std::runtime_error("empty GPU slice stalled publication");
        if(previous->indexCount!=6 || previous->pavement.groups.empty())
            throw std::runtime_error("refresh modified the live draw ranges");
    }
    route_inspection::PreloadWorker worker;
    std::promise<void> started,resume;
    auto held=worker.submit([&,gate=resume.get_future()]{
        started.set_value();
        gate.wait();
        return std::this_thread::get_id();
    });
    started.get_future().wait();
    int sequence=0;
    auto sharp=worker.submit([&]{return ++sequence;});
    auto curves=worker.submit([&]{
        district.build({},outer,frame,TriangleView<SceneVertex>({},{},{},1),{},&plans,&shared);
        return ++sequence;
    },true);
    route_inspection::PreloadWorker outlines,geometry(false);
    resume.set_value();
    const auto creator=held.get();
    if(creator==std::this_thread::get_id() || curves.get()!=1 || sharp.get()!=2)
        throw std::runtime_error("district worker priority");
    const auto [reader,local]=outlines.submit([&]{
        return std::pair{std::this_thread::get_id(),&shared.get(outer.ways.at(0),frame)};
    }).get();
    const auto consumer=geometry.submit([]{return std::this_thread::get_id();}).get();
    if(creator==reader || reader==consumer || consumer==creator ||
       &shared.get(outer.ways.front(),frame)!=local || plans.at(0).size()!=local->samples.size())
        throw std::runtime_error("district worker priority or shared horizontal fit");
    if(plans.size()!=2 || district.roads.size()!=2) throw std::runtime_error("district preload coverage");
    const auto joined=district.splice({},{});
    auto pub=traffic::fromCurves(graph(joined),joined.curves,false,true);
    if(!pub.rail || pub.rail->curves.size()!=1 || pub.rail->edges.size()!=2 || pub.lanes.size()!=2)
        throw std::runtime_error("mixed district lane partition");
    const auto first=world::decodeMap(tile,*bytes,false,nullptr,false,bytes,{},projectTileCurve);
    if(!first || first->routeBytes!=bytes || first->roads<=2 || first->rails<=2)
        throw std::runtime_error("first terrain paint used straight source strokes");
    const auto paint=route_draw::routePaint({},{},outer,plans);
    const auto& patch=paint.uncut[world::MapTile::slot(tile)];
    if(!patch || !patch->flags.empty()) throw std::runtime_error("distant curves need no pavement");
    const auto& words=patch->source->transport;
    unsigned offset=world::mvt::Routes::header;
    for(size_t w=0;w<plans.size();++w) {
        const auto& path=plans[w];
        const bool rail=outer.ways[w].attributes.mode==Mode::rail;
        if(path.size()<=3 || path[1].mercator.y==path.front().mercator.y)
            throw std::runtime_error("straight fallback at district bend");
        for(size_t i=1;i<path.size();++i,offset+=3) {
            const auto p=path[i].mercator;
            const auto packed=world::mvt::Routes::pack({float((p.x/4-tile.x)*world::MapTile::side),
                                                       float((p.y/4-tile.y)*world::MapTile::side)});
            if(words.at(offset+1)!=packed || bool(words.at(offset+2)&256)!=rail)
                throw std::runtime_error("terrain stroke missed curve");
            const auto& strokes=first->transport;
            bool matched=false;
            for(unsigned k=world::mvt::Routes::header;k<world::mvt::Routes::header+3*(first->roads+first->rails);k+=3)
                if(strokes.at(k)==words.at(offset) && strokes.at(k+1)==packed &&
                   bool(strokes.at(k+2)&256)==rail) matched=true;
            if(!matched) throw std::runtime_error("first terrain paint differs from district curve");
            if(district.roads.at(w).stations.at(i).position.xy()!=path[i].metres)
                throw std::runtime_error("traffic curve differs from terrain paint");
        }
    }
}
void districtTrips() {
    const world::TileKey tile{13,4096,4096};
    auto bytes=std::make_shared<const std::string>(
        route_fixture::layer(90,"primary",{{0,1536},{1536,1536},{4096,1536}})+
        route_fixture::layer(10,"primary",{{1536,0},{1536,1536},{1536,4096}}));
    const std::array<Input,1> inputs{{{tile,bytes,1}}};
    std::vector<Area> areas;
    for(int y=0;y<3;++y) for(int x=0;x<3;++x) areas.push_back({{15,16384+x,16384+y},{}});
    const world::LocalFrame frame(world::tileCenter(areas[4].key));
    auto inner=collect(areas,{},inputs);
    auto outer=collect(outerCells(areas,inputs),{},inputs);
    District district;
    district.build(inner,outer,frame,TriangleView<SceneVertex>({},{},{},1),{});
    const auto at=std::ranges::find_if(inner.ways,[](const Way& way){return way.attributes.id==90;});
    if(at==inner.ways.end() || outer.ways.empty()) throw std::runtime_error("district source coverage");
    const std::array<size_t,1> ways{size_t(at-inner.ways.begin())};
    Resolution detail;
    Curve run{at->attributes};
    for(int x=-90;x<=90;++x)
        run.stations.push_back({{double(x),0,7},{1,0,0},{0,0,1},double(x+90),4,1+x/1834.});
    detail.curves.push_back(run);
    auto network=district.splice(detail,ways);
    auto roads=traffic::fromCurves(graph(network),network.curves,false,true);
    std::mt19937 random(17);
    bool reached=false;
    for(size_t i=0;i<roads.lanes.size();++i) {
        const auto& lane=roads.lanes[i];
        if(lane.samples.front().p.x>=-1000 || lane.samples.back().p.x<1000) continue;
        const Vector2 spawn{0,0};
        const auto trip=roads.plan(int(i),random,-1,spawn);
        if(trip.destination<0 || Vector2Distance(spawn,trip.points.back().p)<2000 ||
           !std::ranges::any_of(trip.points,[](auto p){return p.z==7 && std::abs(p.p.x)<1;}))
            throw std::runtime_error("district trip lost local pose or 2 km goal");
        reached=true;
    }
    if(!reached || network.contacts.size()!=2) throw std::runtime_error("district seam or overpass");

    RouteView view{{},{1,0},.65};
    if(!(view.eviction({-400,0},90)>view.eviction({1000,0},90) &&
         view.eviction({1000,0},90)>view.eviction({500,0},90) &&
         view.eviction({500,0},90)>view.eviction({-175,0},90)))
        throw std::runtime_error("route reclamation order");
}

void liveInspection() {
    placementDefaults();
    paintCoverage();
    curveTiles();
    sourcePaintCoverage();
    using namespace route_inspection;
    using namespace std::chrono_literals;
    const world::routes::Window box{{0,0},20};
    Curve longWay{};
    for(int x=-200;x<=200;++x)
        longWay.stations.push_back({{double(x),0,1},{1,0,0},{0,0,1},200.+x,3,200.+x});
    const auto runs=box.runs(longWay);
    if(runs.size()!=1 || runs.front().length()!=48 || runs.front().stations.front().sourceParameter!=176 ||
       runs.front().stations.back().sourceParameter!=224) throw std::runtime_error("inspection window");
    const world::TileKey key{15,32767,16384},parent{14,16383,8192};
    auto scene=std::make_unique<Scene>();
    scene->setFlightOrigin(world::tileCenter(key));
    scene->setObserver({},true);
    scene->evictTerrainTiles({key});
    scene->setTerrainTile({key,256,std::vector<float>(256*256,100)});
    auto bytes=std::make_shared<const std::string>(
        route_fixture::layer(21,"primary",{{3000,1024},{3144,1024}})+
        route_fixture::layer(22,"rail",{{3072,970},{3072,1078}}));
    world::MapWindow detail{};
    auto map=world::decodeMap(parent,*bytes,true,nullptr,false,bytes,{14,14});
    if(!map) throw std::runtime_error("inspection map");
    detail[world::MapTile::slot(parent)]=map;
    {
        // The real observer never leaves the home workshop during generation.
        // Build a road and a railway across the globe in the landing frame.
        auto live=std::make_unique<Scene>();
        const auto target=world::tileCenter(key);
        const auto home=live->getGlobalLocation();
        auto arrival=live->createArrival(target);
        arrival->evictTerrainTiles({key});
        arrival->setTerrainTile({key,256,std::vector<float>(256*256,100)});
        arrival->setMapWindow({},detail);
        const auto until=std::chrono::steady_clock::now()+15s;
        do {
            arrival->prepareArrival(.016f);
            if(arrival->routeCandidate()) break;
            std::this_thread::sleep_for(2ms);
        } while(std::chrono::steady_clock::now()<until);
        const auto finished=arrival->routeCandidate();
        const auto vertices=arrival->terrainVertices().data();
        if(!finished || !finished->product || finished->drawing.indices.empty() ||
           finished->rounded.empty() || !finished->available(View::curves) || arrival->publishedRoutes() ||
           live->routeCandidate() || !live->terrainVertices().empty() ||
           world::bearingTo(live->locationAt({}),home).distance_m>1 ||
           world::bearingTo(arrival->locationAt({}),target).distance_m>1)
            throw std::runtime_error("arrival CPU work depended on the real observer or a GPU upload");
        live->adoptArrival(*arrival);
        const auto eye=live->flightPosition(target);
        live->setObserver(eye,true);
        if(live->terrainVertices().data()!=vertices || live->routeCandidate()!=finished ||
           live->publishedRoutes() || world::bearingTo(live->locationAt(eye),target).distance_m>1)
            throw std::runtime_error("arrival discarded prepared terrain or route geometry");
        auto stand=live->createArrival(world::workshopLocation(6).coordinate,6);
        if(stand->getWorkshopLocationIndex()!=6 || stand->remoteFlight() ||
           live->getWorkshopLocationIndex()==6)
            throw std::runtime_error("preparing a workshop changed the active stand");
    }
    scene->setMapWindow({},detail);
    scene->setTerrainLod(0);
    scene->build({});
    const auto support=scene->truckSurface(0,0);
    const auto revision=scene->terrainRevision();
    const auto indices=scene->terrainIndices().size();
    scene->enableTerrainWorker();
    scene->inspectRoutes(true);
    auto deadline=std::chrono::steady_clock::now()+8s;
    while(!scene->routeSnapshot() && std::chrono::steady_clock::now()<deadline) {
        scene->build({});
        std::this_thread::sleep_for(5ms);
    }
    const auto* data=scene->routeSnapshot();
    if(!data) throw std::runtime_error("inspection timeout");
    if(!data->reason.empty()) throw std::runtime_error("inspection failed "+data->reason);
    if constexpr(leanCache) {
        if(!data->tested.sections.empty() || !data->tested.hits.empty() || !data->groups.empty() ||
           !data->buried.empty() || !data->sharp.empty() || !data->curves || data->geometryTiles.empty() ||
           std::ranges::any_of(data->geometryTiles,[](const auto& entry){return !entry.second.empty();}))
            throw std::runtime_error("lean cache retained diagnostics or lost layer output");
        for(auto mode:{View::volumes,View::sharp,View::fill})
            if(scene->routeInspection(mode).ready) throw std::runtime_error("disabled F8 stage exposed");
    }
    if((!leanCache && data->groups.empty()) || data->modes.size()!=2) throw std::runtime_error("missing crossing");
    if(!data->product || data->product->traffic->lanes.empty() || data->product->track.parts.empty() ||
       data->product->connections->edges.empty() || data->product->markings.empty() ||
       !data->drawing.contact({0,0},{1,{}})) throw std::runtime_error("missing district product "+data->productFailure);
    workshop_ui::Canvas canvas;
    workshop_ui::Input input;
    workshop_ui::Frame frame(canvas,input);
    route_inspection::Camera camera{{0,0,85},{1,0,0},{0,1,0},{0,0,-1},800,1280,800};
    constexpr auto outlineView=leanCache?View::rounded:View::sharp;
    constexpr auto inspectionViews=[] {
        if constexpr(leanCache) return std::array{View::curves,View::rounded};
        else return std::array{View::curves,View::volumes,View::sharp,View::rounded,View::fill};
    }();
    PlacementPanel panel;
    auto view=View::normal;
    for(auto expected:{View::curves,View::volumes,View::sharp,View::rounded,View::fill,View::geometry,View::uploads,View::normal}) {
        if(leanCache && (expected==View::volumes || expected==View::sharp || expected==View::fill)) continue;
        view=next(view);
        if(view!=expected) throw std::runtime_error("F8 cycle");
        scene->inspectRoutes(view!=View::normal);
        canvas.start(1280,800);
        display(view,scene->routeSnapshot(),camera);
        if(view==View::normal) {
            panel.draw(*scene,{},view,{});
            if(scene->routeSnapshot() || !canvas.vertices.empty()) throw std::runtime_error("inspection retained");
        } else if(statusOnly(view)) {
            if(!canvas.vertices.empty() || !data->available(view)) throw std::runtime_error("geometry view overdraw");
            panel.draw(*scene,scene->routeInspection(view),view,{25,75});
            if(canvas.vertices.empty() || !panel.document.action().empty() || panel.document.box("tile-map").width<=0)
                throw std::runtime_error("missing tile status or active editor on status view");
        } else {
            if(!data->available(view) || canvas.vertices.empty()) throw std::runtime_error("empty inspection");
            auto shifted=camera;
            shifted.eye.x+=2;
            auto first=canvas.vertices.front().position;
            canvas.start(1280,800);
            display(view,data,shifted);
            if(canvas.vertices.empty() || first.x==canvas.vertices.front().position.x)
                throw std::runtime_error("frozen camera");
        }
        auto current=scene->truckSurface(0,0);
        if(current.height!=support.height || current.paved!=support.paved ||
           scene->terrainRevision()!=revision || scene->terrainIndices().size()!=indices)
            throw std::runtime_error("inspection changed support or geometry");
    }
    // The disabled view owns no visible draw. Reopening on the same
    // terrain must reuse its completed calculation immediately.
    scene->inspectRoutes(true);
    auto stats=scene->routeStatistics();
    if(scene->routeSnapshot()!=data || stats.submitted!=1 || stats.completed!=1 ||
       !stats.reused || stats.curveBuilds!=2 || !stats.cacheBytes || stats.cacheBytes>32u*1024*1024)
        throw std::runtime_error("cold inspection cache on F8 toggle");
    const auto move=[&](float x) {
        scene->setObserver({x*float(units),0,0},true);
        scene->build({});
    };
    const auto awaitResult=[&] {
        const auto limit=std::chrono::steady_clock::now()+8s;
        while(!scene->routeCandidate() && std::chrono::steady_clock::now()<limit) {
            scene->build({});
            std::this_thread::sleep_for(2ms);
        }
        auto current=scene->routeCandidate();
        if(!current || !current->reason.empty()) throw std::runtime_error("route worker refresh failed");
        return scene->routeStatistics();
    };
    move(2);
    if(scene->routeSnapshot()!=data || scene->routeStatistics().submitted!=1)
        throw std::runtime_error("camera inside coverage triggered placement");
    // Keep the actual eye inside the cached area. Only the preload target
    // crosses the scheduling boundary, then the observer catches up.
    const auto landing=scene->locationAt({34*float(units),0,0});
    scene->setObserver({2*float(units),0,0},true,landing);
    scene->build({});
    if(scene->routeSnapshot() || !scene->routeStatistics().pending)
        throw std::runtime_error("new window was not submitted asynchronously");
    stats=awaitResult();
    const auto landingMesh=scene->routeCandidate();
    if(std::abs(landingMesh->centre.x-34)>.1 || scene->observerPosition().x!=2*float(units))
        throw std::runtime_error("route generation followed the observer instead of the preload target");
    move(34);
    if(scene->routeCandidate()!=landingMesh) throw std::runtime_error("arrival discarded preloaded geometry");
    if(stats.submitted!=2 || stats.completed!=2 || !stats.sourceHits || !stats.groundHits ||
       stats.curveHits!=2 || stats.curveBuilds!=2 || stats.districtBuilds!=1 || stats.districtHits!=1)
        throw std::runtime_error("worker discarded unchanged network or curves");
    const auto* nextWindow=scene->routeSnapshot();
    move(0);
    if(scene->routeSnapshot()!=data || scene->routeStatistics().submitted!=2)
        throw std::runtime_error("previous window rebuilt on return");
    move(34);
    if(scene->routeSnapshot()!=nextWindow || scene->routeStatistics().windowHits!=2)
        throw std::runtime_error("cached window lost on second return");
    // Change only one source way. The railway remains reusable.
    const auto profiles=stats.stages[index(Stage::profile)];
    auto changed=std::make_shared<const std::string>(
        route_fixture::layer(21,"primary",{{3000,1025},{3144,1025}})+
        route_fixture::layer(22,"rail",{{3072,970},{3072,1078}}));
    detail[world::MapTile::slot(parent)]=world::decodeMap(parent,*changed,true,nullptr,false,changed,{14,14});
    scene->setMapWindow({},detail);
    if(scene->routeSnapshot()) throw std::runtime_error("stale vector snapshot");
    stats=awaitResult();
    if(stats.stages[index(Stage::profile)].hits!=profiles.hits+1 ||
       stats.stages[index(Stage::profile)].builds!=profiles.builds+1)
        throw std::runtime_error("independent rail profile rebuilt after road edit");
    if(stats.curveHits!=3 || stats.curveBuilds!=3) throw std::runtime_error("changed way invalidated unrelated rail");
    // Supersede a job between submission and the next foreground poll,
    // even if the worker has already finished computing the old window.
    move(-35);
    if(!scene->routeStatistics().pending) throw std::runtime_error("missing pending route generation");
    move(0);
    stats=awaitResult();
    if(stats.cancelled!=1 || stats.completed!=4 || stats.submitted!=5)
        throw std::runtime_error("stale route job published or duplicate request scheduled");
    // Exercise the real F8 panel and worker without moving the observer.
    for(const auto& control:controls) {
        if(!panel.laterView(control,View::curves,true) ||
           bool(panel.laterView(control,View::rounded,false))!=(control.field==&Parameters::boundary) ||
           panel.laterView(control,View::fill,false))
            throw std::runtime_error("wrong F8 view for "+std::string(control.label));
    }
    panel.draw(*scene,scene->routeInspection(View::rounded),View::rounded,{});
    const auto centre=[&](const std::string& id) {
        const auto box=panel.document.box(id);
        if(box.width<=0 || box.height<=0) throw std::runtime_error("empty placement target "+id);
        return Vector2{box.x+box.width/2,box.y+box.height/2};
    };
    auto clickAt=[&](Vector2 point) {
        workshop_ui::Input click;
        click.clicked[0]=true;
        return panel.input(*scene,click,point,1280,800);
    };
    auto press=[&](size_t row,const std::string& field) {
        const auto id=field+std::to_string(row);
        if(!clickAt(centre(id))) throw std::runtime_error("unhandled placement control "+id);
    };
    auto type=[&](std::string value) {
        workshop_ui::Input edit;
        edit.characters.assign(value.begin(),value.end());
        edit.pressed[GLFW_KEY_ENTER]=true;
        panel.input(*scene,edit,{},1280,800);
    };
    const auto initial=scene->routeParameters();
    const auto heading=centre("heading"),plus=centre("plus9");
    if(!clickAt(heading) || !panel.collapsed || clickAt(plus) || !clickAt(heading) || panel.collapsed)
        throw std::runtime_error("collapsed placement controls captured input");
    panel.layout(true,1280,800,{});
    press(9,"requested");
    workshop_ui::Input escape;
    escape.pressed[GLFW_KEY_ESCAPE]=true;
    if(panel.editing!=9 || !panel.input(*scene,escape,{},1280,800) || panel.editing!=-1 ||
       scene->routeParameters()!=initial) throw std::runtime_error("failed to cancel placement edit");
    for(const char* invalid:{"","nan","-1","1e999","21","3x","3.","0000000000004"}) {
        press(9,"requested");
        type(invalid);
        if(!panel.invalid || scene->routeParameters()!=initial) throw std::runtime_error("invalid radius accepted");
    }
    press(9,"requested");
    type(PlacementPanel::number(initial.corner));
    scene->build({});
    if(scene->routeStatistics().submitted!=stats.submitted) throw std::runtime_error("unchanged value ran worker");
    auto sameLines=[](const Lines& a,const Lines& b) {
        return std::ranges::equal(a,b,[](const Stroke& x,const Stroke& y) {
            return x.hole==y.hole && length(x.a-y.a)==0 && length(x.b-y.b)==0;
        });
    };
    auto compareClean=[&](const std::shared_ptr<const Snapshot>& edited) {
        scene->setRouteCacheBudget(0);
        scene->inspectRoutes(false);
        scene->setRouteCacheBudget(32u*1024*1024);
        scene->inspectRoutes(true);
        awaitResult();
        const auto clean=scene->routeCandidate();
        const auto sameVertices=[](const auto& a,const auto& b) {
            return std::ranges::equal(std::as_bytes(std::span(a)),std::as_bytes(std::span(b)));
        };
        if(!clean || !clean->product || clean->parameters!=edited->parameters ||
           clean->tested.hits.size()!=edited->tested.hits.size() ||
           clean->tested.sections.size()!=edited->tested.sections.size() ||
           !sameLines(clean->sharp,edited->sharp) || !sameLines(clean->rounded,edited->rounded) ||
           clean->drawing.indices!=edited->drawing.indices ||
           !sameVertices(clean->drawing.vertices,edited->drawing.vertices) ||
           !sameVertices(clean->details,edited->details))
            throw std::runtime_error("incremental geometry differs from clean build");
    };
    constexpr Stage firstStage[]{Stage::bank,Stage::bank,Stage::lift,Stage::profile,Stage::profile,
        Stage::profile,Stage::profile,Stage::extrusion,Stage::transition,Stage::growth,Stage::boundary,
        Stage::profile,Stage::profile};
    for(size_t i:{9,10,8,7,2,0,1,3,4,5,6,11,12,13}) {
        const auto prior=scene->routeCandidate();
        const auto before=scene->routeStatistics();
        auto expected=prior->parameters;
        const bool version=i==controls.size();
        if(version) scene->invalidateRouteStage(Stage::boundary);
        else {
            expected.*controls[i].field+=controls[i].step;
            if(i==9) {
                press(i,"requested");
                type(PlacementPanel::number(expected.corner));
            } else press(i,"plus");
        }
        if(scene->routeCandidate() || scene->routeSnapshot()!=prior.get() || scene->routeParameters()!=expected)
            throw std::runtime_error("requested and visible values mixed for step "+std::to_string(i));
        const auto after=awaitResult();
        auto edited=scene->routeCandidate();
        if(!edited->product || edited->parameters!=expected) throw std::runtime_error("wrong settings published");
        const auto start=version?Stage::boundary:firstStage[i];
        for(unsigned j=0;j<index(start);++j) {
            const auto& a=before.stages[j];
            const auto& b=after.stages[j];
            // The lean build regenerates transient contact and solve data.
            if(leanCache && j>=index(Stage::extrusion) && j!=index(Stage::routing) && j!=index(Stage::merge)) continue;
            if(a.builds!=b.builds || a.identity!=b.identity || b.hits<=a.hits)
                throw std::runtime_error("upstream rebuild at "+std::to_string(j)+" for control "+std::to_string(i));
        }
        if(start!=Stage::profile && after.stages[index(start)].builds==before.stages[index(start)].builds)
            throw std::runtime_error("unchanged dependent stage");
        if(start==Stage::bank && after.stages[index(start)].builds!=before.stages[index(start)].builds+1)
            throw std::runtime_error("bank limit changed both modes");
        if(start>=Stage::growth && (edited->product->traffic!=prior->product->traffic ||
           edited->product->connections!=prior->product->connections || !sameLines(edited->sharp,prior->sharp)))
            throw std::runtime_error("outline edit replaced routing or sharp union");
        if(start==Stage::boundary && !sameLines(edited->rounded,prior->rounded))
            throw std::runtime_error("boundary height edit changed final union");
        if(!leanCache && start==Stage::extrusion && edited->tested.halfHeight!=expected.height/2)
            throw std::runtime_error("total collider height used as half height");
        for(auto mode:inspectionViews) {
            canvas.start(1280,800);
            display(mode,edited.get(),camera);
            const auto size=canvas.vertices.size();
            panel.draw(*scene,Inspection{edited.get()},mode,{});
            if(!size || canvas.vertices.size()<=size) throw std::runtime_error("F8 panel or geometry missing");
        }
        compareClean(edited);
    }
    for(auto stage:{Stage::hits,Stage::groups,Stage::turnouts,Stage::frames,Stage::elevations,
                    Stage::routing,Stage::merge,Stage::mesh,Stage::solve,Stage::details}) {
        const auto before=scene->routeStatistics();
        scene->invalidateRouteStage(stage);
        const auto after=awaitResult();
        for(unsigned j=0;j<index(Stage::count);++j) {
            const bool affected=stage==Stage::routing ? j==index(stage) :
                j>=index(stage) && !(j==index(Stage::routing) && stage>Stage::transition);
            // A version bump in this fixture leaves every input frame
            // identical. Reuse the rounded sheet unless its merge changed.
            const bool leanBuild=(j>=index(Stage::extrusion) && j<=index(Stage::transition)) ||
                (j==index(Stage::routing) && stage<=Stage::routing) ||
                (j>=index(Stage::sharp) && j<=index(Stage::merge) && stage==Stage::merge) ||
                j>=index(Stage::boundary);
            if((after.stages[j].builds>before.stages[j].builds)!=(leanCache?leanBuild:affected))
                throw std::runtime_error("unexpected dependency for calculation "+std::to_string(index(stage))+
                                         " at "+std::to_string(j));
        }
    }
    // Supersede an edit, even if the previous job finished between frames.
    const auto priorEdit=scene->routeCandidate();
    const auto cancelled=scene->routeStatistics().cancelled;
    press(9,"plus");
    scene->build({});
    press(9,"plus");
    scene->build({});
    if(scene->routeSnapshot()!=priorEdit.get()) throw std::runtime_error("stale edit visible");
    stats=awaitResult();
    if(stats.cancelled!=cancelled+1 || scene->routeCandidate()->parameters.corner!=priorEdit->parameters.corner+1)
        throw std::runtime_error("rapid tuning published a stale value");
    scene->setRouteCacheBudget(0);
    const auto heldGeometry=scene->routeCandidate();
    press(9,"minus");
    scene->build({});
    if(!scene->routeStatistics().deferred || scene->routeSnapshot()!=heldGeometry.get())
        throw std::runtime_error("memory deferral lost the last revision");
    scene->setRouteCacheBudget(32u*1024*1024);
    scene->setRouteParameters(initial);
    awaitResult();
    scene->setRouteCacheBudget(0);
    if(!scene->routeSnapshot() || scene->routeStatistics().cacheBytes)
        throw std::runtime_error("budget failed to preserve live geometry while clearing cache");
    scene->inspectRoutes(false);
    if(scene->routeCandidate() || !scene->routeStatistics().evictions)
        throw std::runtime_error("inactive route result retained under pressure");
    scene->setRouteCacheBudget(32u*1024*1024);
    // Hold the real placement thread before it touches the terrain. The
    // frame loop must still run and schedule exactly one production job.
    std::promise<std::thread::id> entered;
    auto started=entered.get_future();
    std::promise<void> release;
    auto gate=release.get_future().share();
    scene->enableRouteStreaming([&entered,gate](std::stop_token stop) {
        entered.set_value(std::this_thread::get_id());
        const auto limit=std::chrono::steady_clock::now()+5s;
        while(!stop.stop_requested() && gate.wait_for(1ms)!=std::future_status::ready)
            if(std::chrono::steady_clock::now()>limit) throw std::runtime_error("foreground waited on placement");
    });
    scene->build({});
    if(started.wait_for(3s)!=std::future_status::ready || started.get()==std::this_thread::get_id())
        throw std::runtime_error("placement did not enter separate thread");
    const auto held=scene->routeStatistics();
    for(int i=0;i<8;++i) {
        scene->advanceUncontrolled(1.f/60);
        move(float(i));
        if(!scene->routeStatistics().pending || scene->routeStatistics().submitted!=held.submitted ||
           scene->routeCandidate() || scene->terrainRevision()!=revision ||
           scene->truckSurface(0,0).height!=support.height)
            throw std::runtime_error("blocked or duplicate frame while worker pending");
    }
    release.set_value();
    scene->enableRouteStreaming();
    const auto limit=std::chrono::steady_clock::now()+8s;
    while(!scene->routeCandidate() && std::chrono::steady_clock::now()<limit) {
        scene->build({});
        std::this_thread::sleep_for(2ms);
    }
    auto ready=scene->routeCandidate();
    if(!ready || !ready->product || scene->routeSnapshot() ||
       scene->routeStatistics().completed!=held.completed+1)
        throw std::runtime_error("streaming depended on debug view");
    scene->inspectRoutes(true);
    // Exercise the same sliced copy, scene build and traffic inputs as
    // the Vulkan replay. Split inside vertices and the final index.
    render::UploadIssuer issuer(17);
    auto upload=[&](const route_draw::Upload::Revision& candidate) {
        const auto origin=scene->routeOriginRevision();
        const auto ticket=issuer.request(origin);
        route_draw::Upload transfer{candidate};
        std::vector<std::byte> bytes(transfer.size());
        const auto* active=scene->publishedRoutes();
        for(size_t end:{size_t(37),transfer.indexOffset()-1,transfer.size()-1,transfer.size()}) {
            transfer.advance(std::span(bytes).subspan(transfer.written,end-transfer.written));
            if(end==transfer.size()) break;
            if(ticket.canPublish(17,origin,{},true,bool(transfer.ready())))
                throw std::runtime_error("ticket accepted an incomplete write");
            scene->stageRouteUpload(transfer.ready());
            scene->build({});
            if(transfer.ready() || scene->publishedRoutes()!=active || scene->routeSnapshot()!=active)
                throw std::runtime_error("partial route buffer visible");
            for(auto view:inspectionViews) {
                const auto inspected=scene->routeInspection(view);
                if(!inspected.ready) throw std::runtime_error("missing cached F8 result during upload");
                if(view==View::curves) {
                    if(!inspected.curvePaint || inspected.coverage!=inspected.curvePaint.get() ||
                       *inspected.coverage!=candidate->districtPaint || inspected.wide)
                        throw std::runtime_error("F8 curves did not use uncut worker paint");
                    continue;
                }
                if(view==View::sharp || view==View::rounded) {
                    const auto& expected=view==View::sharp?candidate->sharp:candidate->rounded;
                    if(!inspected.outlines || inspected.outlines->size()!=expected.size())
                        throw std::runtime_error("F8 missed the sharp worker cache during upload");
                    continue;
                }
                if(inspected.data!=candidate.get())
                    throw std::runtime_error("completed F8 stage waited for GPU publication");
            }
        }
        auto matches=[&](const auto& items,size_t offset) {
            auto source=std::as_bytes(std::span(items));
            return std::ranges::equal(source,std::span(bytes).subspan(offset,source.size()));
        };
        if(!transfer.ready() || candidate->details.empty() ||
           !matches(candidate->drawing.vertices,0) ||
           !matches(candidate->details,candidate->drawing.vertices.size()*sizeof(SceneVertex)) ||
           !matches(candidate->drawing.indices,transfer.indexOffset()))
            throw std::runtime_error("route buffer differs from wheel or detail data");
        if(!ticket.canPublish(17,origin,{},true,bool(transfer.ready())) ||
           ticket.canPublish(18,origin,{},true,true) || ticket.canPublish(17,origin+1,{},true,true) ||
           ticket.canPublish(17,origin,{},false,true))
            throw std::runtime_error("route ticket ignored device, origin or displayed camera");
        return transfer.ready();
    };
    unsigned frameCheck=0;
    auto checkFrame=[&](const auto& expected) {
        ++frameCheck;
        for(auto mode:inspectionViews)
            if(captureState(mode,scene->routeSnapshot())!=CaptureState::ready)
                throw std::runtime_error("incomplete inspection during replacement");
        if(scene->publishedRoutes()!=expected.get() || scene->routeSnapshot()!=expected.get() ||
           scene->trafficNetwork()!=expected->product->traffic ||
           &scene->roadPaint()!=&expected->product->coverage)
            throw std::runtime_error("scene mixed route revisions at check "+std::to_string(frameCheck));
    };
    scene->stageRouteUpload(upload(ready));
    scene->build({});
    checkFrame(ready);
    if(!scene->routeStatistics().peakSolveBytes) throw std::runtime_error("unmetered solve");
    // Let the worker start, then deny its private solve copy. Keep the
    // accepted drawing, routing, paint and all four F8 views together.
    scene->enableRouteStreaming({},[]{return size_t(1);});
    scene->invalidateRouteStage(Stage::solve);
    const auto deadlineForPressure=std::chrono::steady_clock::now()+5s;
    do {
        scene->build({});
        checkFrame(ready);
        std::this_thread::sleep_for(2ms);
    } while(!scene->routeStatistics().deferred && std::chrono::steady_clock::now()<deadlineForPressure);
    if(!scene->routeStatistics().deferred || scene->routeCandidate())
        throw std::runtime_error("process pressure published a partial solve");
    const auto accepted=scene->routeParameters();
    press(9,"plus");
    if(scene->routeParameters()==accepted) throw std::runtime_error("process pressure blocked input");
    scene->setRouteParameters(accepted);
    scene->enableRouteStreaming();
    awaitResult();
    checkFrame(ready);
    // An upload is charged for its complete allocation, even before
    // the first slice is written. Independently deny each budget.
    const auto replacement=scene->routeCandidate();
    if(route_draw::refreshCapacity(800,1200)!=900 || route_draw::refreshCapacity(800,825)!=825 ||
       route_draw::refreshCapacity(SIZE_MAX-1,SIZE_MAX)!=SIZE_MAX || route_draw::refreshCapacity(0,100)!=0)
        throw std::runtime_error("District refresh reserve exceeds source or arithmetic bounds");
    const size_t padded=route_draw::Upload{replacement}.size()+256;
    if(route_draw::canUpload(padded,padded-1,2048,padded+2048) ||
       route_draw::canUpload(padded,padded,2048,padded+2047) ||
       !route_draw::canUpload(padded,padded,2048,padded+2048))
        throw std::runtime_error("wrong host/device upload admission");
    scene->stageRouteUpload({});
    scene->build({});
    scene->routeUploadStatus(0,true);
    if(!scene->routeStatistics().deferred || scene->routeStatistics().pendingUploadBytes)
        throw std::runtime_error("device pressure not reported");
    checkFrame(ready);
    // A settings edit supersedes an already uploaded revision. The
    // displayed settings follow the installed buffer even after F8 closes.
    press(9,"plus");
    if(scene->routeParameters()==accepted) throw std::runtime_error("device pressure blocked input");
    awaitResult();
    const auto staleUpload=upload(scene->routeCandidate());
    press(9,"plus");
    scene->stageRouteUpload(staleUpload);
    scene->build({});
    checkFrame(ready);
    awaitResult();
    const auto latest=scene->routeCandidate();
    scene->stageRouteUpload(staleUpload);
    scene->build({});
    checkFrame(ready);
    const auto uploadedEdit=upload(latest);
    // Find a real discrepancy between the two solved surfaces and place
    // a wheel on it. A completed edit must publish immediately.
    auto& parked=scene->truck;
    parked.body.z=1;
    const auto probe=route_draw::Publication::probes(parked).front();
    bool occupied=false;
    for(int y=-100;y<=100 && !occupied;++y) for(int x=-100;x<=100;++x) {
        const XY q{x*.1,y*.1};
        const auto a=ready->drawing.contact(q,probe.wheel);
        const auto b=latest->drawing.contact(q,probe.wheel);
        if(bool(a)==bool(b) && (!a || float(a->height)==float(b->height))) continue;
        parked.x+=float(q.x-probe.position.x);
        parked.y+=float(q.y-probe.position.y);
        occupied=true;
        break;
    }
    if(!occupied) throw std::runtime_error("corner edit did not change junction geometry");
    scene->stageRouteUpload(uploadedEdit);
    scene->build({});
    checkFrame(latest);
    parked.x=parked.y=50;
    scene->stageRouteUpload(uploadedEdit);
    scene->build({});
    checkFrame(latest);
    scene->inspectRoutes(false);
    scene->build({});
    if(scene->routeSnapshot() || scene->publishedRoutes()!=latest.get() ||
       scene->routeParameters()!=latest->parameters || scene->trafficNetwork()!=latest->product->traffic)
        throw std::runtime_error("F8 exit discarded the accepted settings");
    scene->inspectRoutes(true);
    ready=latest;
    checkFrame(ready);
    // Both bridge ends lie more than 400 m outside the view. Moving the
    // worker window must preserve height and support on the shared deck.
    auto span=std::make_shared<const std::string>(
        route_fixture::layer(10,"primary",{{2300,1024},{3844,1024}}));
    detail[world::MapTile::slot(parent)]=world::decodeMap(parent,*span,true,nullptr,false,span,{14,14});
    scene->setMapWindow({},detail);
    awaitResult();
    const auto deck=scene->routeCandidate();
    const auto first=deck->drawing.contact({20,0},{500,{}});
    if(!first || !deck->product || deck->modes.size()!=1 ||
       deck->tested.sections.size()>240 || deck->product->structures.skin.empty())
        throw std::runtime_error("unbounded or missing bridge");
    if(deck->raisedFaces.size()*3!=deck->drawing.indices.size() ||
       !std::ranges::any_of(deck->raisedFaces,[](auto elevated){return elevated!=0;}))
        throw std::runtime_error("Bridge deck missing from shadow selection");
    scene->stageRouteUpload(ready);
    scene->build({});
    checkFrame(ready);
    auto uploadedDeck=upload(deck);
    auto& truck=scene->truck;
    truck.install(std::filesystem::path(__FILE__).parent_path().parent_path()/"engines"/Car::stockDrawing,
                  {},Car::Timing::fixed);
    truck.x=4;
    truck.heading=truck.y=0;
    truck.settle(scene->truckSurface(truck.x,truck.y).height);
    truck.board();
    truck.parking=false;
    truck.speed=6;
    const auto surface=[&](float x,float y){return scene->truckSurface(x,y);};
    for(int tick=0;tick<10;++tick) {
        const auto priorVelocity=truck.body.vz;
        scene->stageRouteUpload(uploadedDeck);
        scene->build({},nullptr,1.f/60);
        if(truck.body.vz!=priorVelocity) throw std::runtime_error("upload changed vertical velocity");
        checkFrame(deck);
        const auto start=truck.x;
        truck.advance(1.f/60,{},surface);
        if(!(truck.x>start) || !std::isfinite(truck.body.vz))
            throw std::runtime_error("truck stalled or became unstable after the road dropped");
        for(auto probe:route_draw::Publication::probes(truck)) {
            const auto actual=scene->truckSurface(float(probe.position.x),float(probe.position.y));
            if(actual.height>=float(first->height))
                throw std::runtime_error("overhead deck captured a moving truck");
        }
    }
    truck.parkInPlace();
    scene->truck.y=50;
    scene->stageRouteUpload(uploadedDeck);
    scene->build({});
    checkFrame(deck);
    scene->truck.body.z=float(first->height)+1;
    if(scene->truckSurface(20,0).height!=float(first->height))
        throw std::runtime_error("uploaded bridge missing from driving surface");
    scene->truck.body.z=1;
    if(scene->truckSurface(20,0).height>=float(first->height))
        throw std::runtime_error("truck below bridge jumped onto overhead deck");
    move(45);
    awaitResult();
    const auto second=scene->routeCandidate()->drawing.contact({20,0},{500,{}});
    if(!second || std::abs(first->height-second->height)>1e-5)
        throw std::runtime_error("deck stepped at worker boundary");
    // Losing the centre DEM and switching to a coarser LOD must not
    // replace a complete fine result with an empty or lower-quality one.
    const auto fine=scene->routeCandidate();
    const auto finePaint=scene->routeInspection(View::curves).curvePaint;
    const auto fineSharp=scene->routeInspection(outlineView).outlines;
    const auto before=scene->routeStatistics();
    detail[world::MapTile::slot(parent)]=map;
    scene->setMapWindow({},detail);
    scene->build({});
    if(!scene->routeStatistics().pending) throw std::runtime_error("missing network upgrade");
    scene->evictTerrainTiles({});
    scene->evictTerrainTiles({key});
    scene->setTerrainLod(1);
    const auto evicted=std::chrono::steady_clock::now()+12s;
    do {
        scene->build({});
        checkFrame(deck);
        if(scene->routeCandidate()!=fine ||
           scene->routeInspection(View::curves).curvePaint!=finePaint ||
           scene->routeInspection(outlineView).outlines!=fineSharp)
            throw std::runtime_error("DEM loss discarded fine route stages");
        std::this_thread::sleep_for(2ms);
    } while(scene->routeStatistics().pending && std::chrono::steady_clock::now()<evicted);
    if(scene->routeStatistics().cancelled<=before.cancelled ||
       scene->routeStatistics().submitted!=before.submitted+1)
        throw std::runtime_error("coarse terrain replaced fine route work");
    scene->setTerrainLod(0);
    scene->build({});
    checkFrame(deck);
    if(scene->routeCandidate()!=fine) throw std::runtime_error("missing DEM invalidated fine cache");
    scene->setTerrainTile({key,256,std::vector<float>(256*256,100)});
    awaitResult();
    const auto restored=scene->routeCandidate();
    checkFrame(deck);
    if(!restored->product || restored->modes.size()!=2 || !restored->drawing.contact({0,0},{1,{}}))
        throw std::runtime_error("stationary network did not recover after DEM reload");
    // Simulate renderer completions independently of the placement job.
    // Crossing, elevated deck and reloaded crossing have different graphs.
    const auto empty=std::make_shared<Snapshot>();
    route_draw::Publication publication;
    using State=route_draw::Publication::Result;
    if(publication.present(ready,ready,{})!=State::installed ||
       publication.present(deck,{},{})!=State::pending ||
       publication.present(deck,ready,{})!=State::stale ||
       publication.present(empty,empty,{})!=State::unavailable || publication.current()!=ready)
        throw std::runtime_error("partial route publication");
    scene->truck.x=0;
    scene->truck.y=0;
    scene->truck.body.z=1;
    scene->truck.settle(float(first->height)-.1f);
    const auto beforeRise=scene->truck.body.z;
    if(publication.present(deck,deck,&scene->truck)!=State::installed ||
       publication.current()!=deck || scene->truck.body.z<=beforeRise)
        throw std::runtime_error("incoming road failed to raise truck");
    const auto raised=scene->truck.body.z;
    if(publication.present(deck,deck,&scene->truck)!=State::unchanged || scene->truck.body.z!=raised)
        throw std::runtime_error("unchanged road lifted truck again");

    // More than 4,500 metres of straight roads in one window. Keep all 25 roads
    // through the outlines, fill and wheel support, even with no cache.
    scene->setRouteCacheBudget(0);
    std::string district;
    for(int row=-12;row<=12;++row) {
        int y=1024+row*12;
        district+=route_fixture::layer(100+row,"service",{{2892,y},{3252,y}});
    }
    auto roads=std::make_shared<const std::string>(std::move(district));
    detail[world::MapTile::slot(parent)]=world::decodeMap(parent,*roads,true,nullptr,false,roads,{14,14});
    scene->setMapWindow({},detail);
    move(0);
    awaitResult();
    const auto dense=scene->routeCandidate();
    if(!dense->product || dense->modes.size()!=25 || dense->tested.sections.size()>=4500 ||
       (!leanCache && dense->sharp.empty()) || dense->rounded.empty() || scene->routeStatistics().cacheBytes)
        throw std::runtime_error("dense district incomplete or colliders not simplified");
    std::array<double,25> ends{};
    for(const auto& part:dense->tested.sections) {
        auto& end=ends.at(part.curve);
        if(part.first.distance!=end || part.last.distance<=end || part.last.distance-end>4.000001)
            throw std::runtime_error("discontinuous or oversized district collider");
        end=part.last.distance;
    }
    if(!leanCache && std::ranges::any_of(ends,[](double length){return length<179.;}))
        throw std::runtime_error("simplification shortened a district road");
    for(int row=-12;row<=12;++row)
        if(!dense->drawing.contact({0,row*7.166},{1,{}}))
            throw std::runtime_error("dense district lost a road");

    // Fail one worker allocation. A later camera request must recover
    // without an F8 toggle, a stale result or an allocation per frame.
    const auto prior=scene->routeStatistics();
    scene->setRouteCacheBudget(32u*1024*1024);
    scene->enableRouteStreaming([](std::stop_token){throw std::bad_alloc{};});
    detail[world::MapTile::slot(parent)]=map;
    scene->setMapWindow({},detail);
    move(0);
    scene->enableRouteStreaming();
    const auto timeout=std::chrono::steady_clock::now()+3s;
    while(scene->routeStatistics().pending && std::chrono::steady_clock::now()<timeout) {
        scene->build({});
        std::this_thread::sleep_for(2ms);
    }
    move(34);
    if(scene->routeCandidate() || scene->routeStatistics().submitted!=prior.submitted+1)
        throw std::runtime_error("allocation failure cached or immediately resubmitted");
    const auto recovered=awaitResult();
    if(recovered.submitted!=prior.submitted+2 || recovered.completed!=prior.completed+1 ||
       !scene->routeCandidate()->product || scene->routeCandidate()->modes.size()!=2)
        throw std::runtime_error("route worker did not recover after allocation failure");

    scene->setRouteCacheBudget(256u*1024*1024);
    scene->setTrafficView({1,0,0},.65f);
    const auto visit=[&](float x) {
        move(x);
        const auto limit=std::chrono::steady_clock::now()+8s;
        while(!scene->routeCandidate() && std::chrono::steady_clock::now()<limit) {
            scene->build({});
            std::this_thread::sleep_for(2ms);
        }
        auto candidate=scene->routeCandidate();
        if(!candidate) throw std::runtime_error("window visit timeout");
        return candidate;
    };
    auto nearby=visit(0);
    const auto behind=visit(-400);
    const auto ahead=visit(800);
    if(!behind->emptyWindow || !behind->districtOnly || !ahead->emptyWindow ||
       !ahead->districtOnly || ahead->product || !ahead->drawing.indices.empty())
        throw std::runtime_error("district traffic required remote pavement");
    if(visit(0)!=nearby) throw std::runtime_error("local window expired without pressure");
    const auto full=scene->routeStatistics();
    scene->setRouteCacheBudget(full.cacheBytes-1);
    if(scene->routeStatistics().evictions!=full.evictions+1 || visit(800)!=ahead ||
       visit(0)!=nearby || visit(-400)==behind)
        throw std::runtime_error("pressure did not reclaim only the distant offscreen window");
    scene->setRouteCacheBudget(256u*1024*1024);
    visit(0);
    const auto warm=scene->routeStatistics();
    detail[world::MapTile::slot(parent)]=world::decodeMap(parent,*bytes,true,nullptr,false,bytes,{14,14});
    scene->setMapWindow({},detail);
    visit(0);
    const auto refreshed=scene->routeStatistics();
    if(refreshed.curveBuilds!=warm.curveBuilds || refreshed.districtBuilds!=warm.districtBuilds ||
       refreshed.stages[index(Stage::mesh)].builds!=warm.stages[index(Stage::mesh)].builds)
        throw std::runtime_error("identical restored input rebuilt cached stages");

    // Leave all wheels on the original crossing. A completely separate
    // road must still get the GPU slot and all five inspection views.
    auto travel=std::make_shared<const std::string>(*bytes+
        route_fixture::layer(94,"primary",{{2120,1024},{2190,1024}})+
        route_fixture::layer(95,"rail",{{2160,976},{2160,1070}})+
        route_fixture::layer(92,"primary",{{2340,1024},{2460,1024}})+
        route_fixture::layer(93,"rail",{{2400,962},{2400,1086}})+
        route_fixture::layer(88,"primary",{{3670,1024},{3810,1024}})+
        route_fixture::layer(89,"rail",{{3410,980},{3410,1070}})+
        route_fixture::layer(91,"primary",{{3380,1040},{3470,1040}}));
    detail[world::MapTile::slot(parent)]=world::decodeMap(parent,*travel,true,nullptr,false,travel,{14,14});
    scene->setMapWindow({},detail);
    scene->enableRouteStreaming({}, {}, true);
    auto home=visit(0);
    if(home->radius!=geometryRadius) throw std::runtime_error("interactive preload waited for a starter upload");
    scene->stageRouteUpload(home);
    scene->build({});
    scene->inspectRoutes(true);
    checkFrame(home);
    truck.x=truck.y=truck.heading=0;
    truck.body.z=1;
    const auto wheel=route_draw::Publication::probes(truck).front();
    const auto tyre=[&] {return scene->truckSurface(float(wheel.position.x),float(wheel.position.y));};
    const auto beforeFlight=tyre();
    if(!home->drawing.contact(wheel.position,wheel.wheel) || !beforeFlight.paved)
        throw std::runtime_error("free flight fixture has no wheel support");
    move(400);
    if(scene->publishedRoutes()!=home.get() || tyre().height!=beforeFlight.height)
        throw std::runtime_error("nearby road disappeared before the replacement arrived");
    const auto away=visit(400);
    if(!away->product || !away->drawing.contact({400,0},{2,{}}))
        throw std::runtime_error("missing destination road");
    scene->stageRouteUpload(home);
    scene->build({});
    if(scene->publishedRoutes()!=home.get() || scene->routeCandidate()!=away)
        throw std::runtime_error("late home upload displaced the new candidate");
    // A vehicle-mounted camera must also be able to leave a supported
    // truck behind (for example when switching to the boat).
    scene->setObserver({400*float(units),0,0},false);
    scene->stageRouteUpload(away);
    scene->build({});
    checkFrame(away);
    if(!tyre().paved || tyre().height!=beforeFlight.height)
        throw std::runtime_error("remote publication changed parked truck support");
    scene->inspectRoutes(false);
    scene->build({});
    if(scene->publishedRoutes()!=away.get() || scene->routeSnapshot())
        throw std::runtime_error("free camera lost geometry on F8 exit");
    auto back=visit(0);
    scene->stageRouteUpload(back);
    scene->build({});
    if(scene->publishedRoutes()!=back.get() || tyre().height!=beforeFlight.height)
        throw std::runtime_error("free camera could not return to occupied crossing");

    // Continue polling exactly as the renderer does, with F8 off.
    const auto small=scene->routeStatistics();
    const auto expiry=std::chrono::steady_clock::now()+12s;
    while(back->radius<world::routes::geometryRadius && scene->routeCandidate()==back && std::chrono::steady_clock::now()<expiry) {
        scene->stageRouteUpload({});
        scene->build({});
        if(scene->publishedRoutes()!=back.get()) throw std::runtime_error("lost starter during preload");
        std::this_thread::sleep_for(5ms);
    }
    const auto wide=scene->routeCandidate();
    const auto afterPreload=scene->routeStatistics();
    const bool reusedWide=back->radius==world::routes::geometryRadius && wide==back && afterPreload.submitted==small.submitted;
    const bool expanded=back->radius<world::routes::geometryRadius && afterPreload.districtHits>small.districtHits &&
                        afterPreload.curveHits>small.curveHits;
    if(!wide || wide->radius!=world::routes::geometryRadius || !wide->product || wide->modes.size()!=9 ||
       std::ranges::count(wide->modes,Mode::rail)!=4 || (!reusedWide && !expanded))
        throw std::runtime_error("750 m road and railway preload or cache reuse failed");
    scene->stageRouteUpload(wide);
    scene->build({});
    if(scene->publishedRoutes()!=wide.get() || tyre().height!=beforeFlight.height)
        throw std::runtime_error("750 m normal publication or wheel support failed");
    scene->inspectRoutes(true);
    checkFrame(wide);
    {
        const auto shown=scene->routeInspection(View::rounded);
        const auto settings=scene->routeParameters();
        if(!shown.outlines || !shown.shownParameters() || *shown.shownParameters()!=settings)
            throw std::runtime_error("streamed outline lost its placement settings");
        press(9,"plus");
        const auto pending=scene->routeInspection(View::rounded);
        if(scene->routeParameters()==settings || pending.outlines!=shown.outlines ||
           !pending.shownParameters() || *pending.shownParameters()!=settings)
            throw std::runtime_error("pending corner edit relabelled the cached outline");
        scene->setRouteParameters(settings);
    }
#ifdef ENGINE_ROUTE_PREVIEW
    // Both remote cells must reach sharp while the camera remains still
    // and inspection is disabled. Neither may publish a mesh or traffic.
    scene->inspectRoutes(false);
    const auto start=scene->routeStatistics();
    const auto until=std::chrono::steady_clock::now()+15s;
    while((scene->routeStatistics().sharpTotal<5 || scene->routeStatistics().sharpAreas<scene->routeStatistics().sharpTotal) && std::chrono::steady_clock::now()<until) {
        scene->stageRouteUpload({},true);
        scene->build({});
        std::this_thread::sleep_for(5ms);
    }
    const auto loaded=scene->routeStatistics();
    if(loaded.sharpAreas!=loaded.sharpTotal || loaded.sharpTotal<5 || !loaded.sharpBytes ||
       loaded.submitted!=start.submitted || scene->publishedRoutes()!=wide.get() ||
       scene->trafficNetwork()!=wide->product->traffic)
        throw std::runtime_error("district sharp preload "+std::to_string(loaded.sharpAreas)+"/"+
                                 std::to_string(loaded.sharpTotal));
    scene->inspectRoutes(true);
    for(auto view:inspectionViews) {
        auto prepared=scene->routeInspection(view);
        if(!prepared.ready || bool(prepared.wide)!=(view==View::volumes || view==View::sharp || view==View::rounded) ||
           (view==View::curves && (!prepared.curvePaint || *prepared.coverage!=wide->districtPaint)) ||
           ((view==View::sharp || view==View::rounded) && (!prepared.outlines || prepared.outlineRadius!=world::routes::geometryRadius)))
            throw std::runtime_error("incorrect wide inspection stage "+std::to_string(int(view))+
                " ready="+std::to_string(prepared.ready)+" cells="+std::to_string(bool(prepared.wide))+
                " curve cache="+std::to_string(bool(prepared.curvePaint))+
                " outlines="+std::to_string(bool(prepared.outlines))+" radius="+std::to_string(prepared.outlineRadius));
        canvas.start(1280,800);
        display(view,prepared,camera);
        const auto beforeTiles=canvas.vertices.size();
        panel.draw(*scene,prepared,view,{});
        if(canvas.vertices.size()<=beforeTiles) throw std::runtime_error("missing F8 layer status");
        if(canvas.vertices.empty()) throw std::runtime_error("no preload display");
    }
    const auto checkResidentTiles=[&] {
        canvas.start(1280,800);
        panel.draw(*scene,scene->routeInspection(View::geometry),View::geometry,{});
        size_t green=0,hollow=0;
        for(const auto& vertex:canvas.vertices) {
            const auto c=vertex.color;
            if(c.r==85 && c.g==222 && c.b==151) ++green;
            if(c.r==61 && c.g==84 && c.b==108) ++hollow;
        }
        if(wide->geometryTiles.empty() || !green || !hollow)
            throw std::runtime_error("F8 lost resident geometry or camera grid at a batch handoff");
    };
    checkResidentTiles();
    // Check parameter invalidation before travel changes the native terrain.
    const auto oldCurves=scene->routeInspection(View::curves).curvePaint;
    const auto oldSharp=scene->routeInspection(outlineView).outlines;
    const auto oldRounded=scene->routeInspection(View::rounded).outlines;
    const auto preLod=scene->routeStatistics();
    scene->setTerrainLod(1);
    for(int i=0;i<8;++i) {
        scene->stageRouteUpload({});
        scene->build({});
        checkFrame(wide);
        checkResidentTiles();
        if(scene->routeCandidate()!=wide || scene->routeInspection(View::curves).curvePaint!=oldCurves ||
           scene->routeInspection(outlineView).outlines!=oldSharp || scene->routeStatistics().submitted!=preLod.submitted)
            throw std::runtime_error("lower terrain LOD invalidated fine caches");
    }
    scene->setTerrainLod(0);
    scene->build({});
    checkFrame(wide);
    if(scene->routeInspection(View::curves).curvePaint!=oldCurves ||
       scene->routeInspection(outlineView).outlines!=oldSharp)
        throw std::runtime_error("fine terrain refresh erased prior stages");
    awaitResult();
    const auto original=scene->routeParameters();
    auto options=scene->routeParameters();
    options.corner+=.5;
    scene->setRouteParameters(options);
    if(!scene->routeInspection(outlineView).wide || scene->routeInspection(View::rounded).outlines!=oldRounded)
        throw std::runtime_error("corner edit discarded cached outlines");
    options.height+=.5;
    scene->setRouteParameters(options);
    if(!scene->routeInspection(outlineView).outlines) throw std::runtime_error("pending collider edit hid cached sharp");
    scene->setRouteParameters(original);
    scene->inspectRoutes(false);
    // A non-centred approach crosses into the western cell. Continue into full
    // geometry without refitting them or publishing over the old upload.
    // Continue travelling past the 64 m trigger while an advancing
    // window is in flight. It must still be offered for upload.
    move(-100);
    const auto approachLimit=std::chrono::steady_clock::now()+12s;
    do {
        scene->stageRouteUpload({});
        // Stay inside the same 240 m terrain patch so this isolates
        // travel from a terrain-generation change at x=-120.
        scene->setObserver({-100*float(units),80*float(units),0},true);
        scene->build({});
        if(scene->routeCandidate()) break;
        std::this_thread::sleep_for(2ms);
    } while(std::chrono::steady_clock::now()<approachLimit);
    const auto approach=scene->routeCandidate();
    if(!approach || std::abs(approach->centre.x+100)>.1 || std::abs(approach->centre.y)>.1)
        throw std::runtime_error("travel restarted an advancing geometry window");
    const auto reused=scene->routeStatistics();
    if(!approach->product || approach->radius!=world::routes::geometryRadius || approach->modes.size()<6 ||
       !approach->drawing.contact({-545,0},{2,{}}) || scene->publishedRoutes()!=wide.get() ||
       reused.curveBuilds!=loaded.curveBuilds || reused.curveHits<loaded.curveHits+2)
        throw std::runtime_error("off-centre approach missed preloaded ways: "+
            std::to_string(reused.curveBuilds-loaded.curveBuilds)+" builds, "+
            std::to_string(reused.curveHits-loaded.curveHits)+" hits");
    const auto promoted=visit(-400);
    const auto arrived=scene->routeStatistics();
    if(!promoted->product || promoted->radius!=world::routes::geometryRadius || arrived.sharpPromotions<=loaded.sharpPromotions ||
       promoted->rounded.empty() || promoted->drawing.indices.empty())
        throw std::runtime_error("sharp worker failed to supply geometry worker");
    // Exercise normal publication, not just a successful inspection.
    if(scene->publishedRoutes()!=wide.get()) throw std::runtime_error("lost overlap before upload");
    scene->stageRouteUpload(promoted);
    scene->build({});
    if(scene->publishedRoutes()!=promoted.get() || !tyre().paved)
        throw std::runtime_error("prepared geometry not published or parked tyre lost");
    move(-460);
    if(scene->publishedRoutes()!=promoted.get())
        throw std::runtime_error("small camera movement removed nearby geometry");
    auto shifted=visit(-470);
    if(shifted->radius!=world::routes::geometryRadius || !shifted->product || scene->publishedRoutes()!=promoted.get())
        throw std::runtime_error("nearby full window replaced by a starter");
    scene->inspectRoutes(true);
    for(auto view:inspectionViews)
        if(!scene->routeInspection(view).ready) throw std::runtime_error("F8 lost nearby detail during upload");
    scene->stageRouteUpload(shifted);
    scene->build({});
    const auto resident=[&](const auto& item) {
        const auto& windows=scene->residentRoutes();
        return std::ranges::find(windows,item)!=windows.end();
    };
    if(!resident(wide) || !resident(promoted) || !resident(shifted) || scene->residentRoutes().front()!=shifted)
        throw std::runtime_error("upload retired an uncovered part of a previous mesh");
    const auto& combined=scene->residentRoutePaint();
    if(std::ranges::none_of(combined,[](const auto& slot){return slot && !slot->flags.empty();}))
        throw std::runtime_error("resident mesh lost its paint cuts");
    if(scene->publishedRoutes()!=shifted.get() || !shifted->drawing.contact({-400,0},{2,{}}))
        throw std::runtime_error("nearby crossing missing after handoff");
    scene->setRouteCacheBudget(1);
    move(-471);
    if(!resident(wide) || !resident(promoted) || !resident(shifted))
        throw std::runtime_error("workspace pressure unloaded nearby GPU geometry");
    if(scene->publishedRoutes()!=shifted.get() || !scene->routeInspection(outlineView).wide)
        throw std::runtime_error("pressure removed nearby placement");
    // Force the large solve workspaces out, then finish the same crossing
    // using the compact normal-placement data with inspection off.
    const auto compact=scene->routeStatistics();
    scene->inspectRoutes(false);
    scene->setRouteCacheBudget(256u*1024*1024);
    const auto rebuilt=visit(-400);
    const auto resumed=scene->routeStatistics();
    if(!rebuilt->product || rebuilt->drawing.indices!=promoted->drawing.indices ||
       (rebuilt!=promoted && resumed.stages[index(Stage::merge)].hits<=compact.stages[index(Stage::merge)].hits))
        throw std::runtime_error("pressure recovery "+rebuilt->reason+" indices "+
            std::to_string(rebuilt->drawing.indices.size())+"/"+std::to_string(promoted->drawing.indices.size())+
            " merge hits "+std::to_string(resumed.stages[index(Stage::merge)].hits-compact.stages[index(Stage::merge)].hits));
    // The camera is just beyond the old window but its edge remains near.
    move(-990);
    if(scene->publishedRoutes()!=shifted.get()) throw std::runtime_error("outgoing edge dropped during travel");
    move(-2600);
    if(!resident(wide) || !resident(promoted) || !resident(shifted))
        throw std::runtime_error("travel alone unloaded resident geometry");
    const auto count=scene->residentRoutes().size();
    if(!scene->reclaimRouteGeometry() || scene->residentRoutes().size()+1!=count)
        throw std::runtime_error("one allocation did not reclaim exactly one unpinned window");
#endif
}
}
int main(int argc,char** argv) try {
    if(argc==5 && std::string_view(argv[1])=="--workshop") {
        workshopInspection(argv[2],true,world::Geodetic{std::stod(argv[3]),std::stod(argv[4]),0});
        return 0;
    }
    if(argc==3 && std::string_view(argv[1])=="--workshop") {workshopInspection(argv[2],true);return 0;}
    if(argc==3 && std::string_view(argv[1])=="--workshop-default") {workshopInspection(argv[2],false);return 0;}
    sceneryUpload();
    districtCurves();
    districtTrips();
    liveInspection();
    packingPrecision();
    sharedRailClearance();
    trackChecks();
    paintChecks();
    fillInspection(wheelChecks(),argc==2?argv[1]:nullptr);
    inspection();
    auto scene=std::make_unique<Scene>();
    const world::TileKey key{15,32767,16384};
    scene->setFlightOrigin(world::tileCenter(key));
    scene->setObserver({});
    scene->evictTerrainTiles({key});
    std::vector<float> z(256*256);
    for(int y=0;y<256;++y) for(int x=0;x<256;++x) z[y*256+x]=100+.02f*x-.01f*y;
    scene->setTerrainTile({key,256,std::move(z)});
    for(int lod:{0,1}) {
        scene->setTerrainLod(lod);
        scene->build({});
        verify(*scene,lod==0);
    }
    return 0;
} catch(const std::exception& e) {
    std::cerr<<e.what()<<'\n';
    return 1;
}
