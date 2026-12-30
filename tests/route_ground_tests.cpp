#include <raylib.h>
#include "render/engine_scene.hpp"
#include "world/route_curve.hpp"
#include "world/route_spans.hpp"
#include "world/route_window.hpp"
#include "car/route_traffic.hpp"
#include "render/route_inspection.hpp"
#include "render/route_draw.hpp"
#include "render/route_details.hpp"
#include "render/route_capture.hpp"
#include "render/route_product.hpp"
#include "render/route_publication.hpp"
#include "route_fixture.hpp"
#include <chrono>
#include <new>
#include <thread>
#include <set>
#include <fstream>
#include <iostream>

namespace {
using namespace world::routes;
constexpr double units=test_stand::unitsPerMeter;
void driving(const Ground&);
void verify(const EngineScene& scene,bool indexed) {
    const auto& coarse=scene.terrainVertices();
    const auto fine=scene.nativeVertices();
    const auto indices=scene.terrainIndices();
    if(indexed==indices.empty() || coarse.empty()) throw std::runtime_error("missing terrain representation");
    TriangleView<EngineSceneVertex> view(coarse,fine,indices,units);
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
using Packed=route_draw::Drawing<EngineSceneVertex>;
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
    auto track=fit(rail,std::array{XY{0,-18},XY{0,18}},terrain).value();
    auto arm=fit(road,std::array{XY{-14,-7},XY{14,7}},terrain).value();
    auto source=pavement::build(std::array{track,arm},terrain);
    if(source.network.failure) throw std::runtime_error("banked crossing "+source.network.failure->reason);
    auto draw=Packed::pack(source.meshes,units).value();
    auto details=trackDetails(draw,source.network).value();
    size_t sleepers=0,rails=0;
    Vec last[2]{};
    for(auto& part:details.parts) {
        if(part.kind==Kind::timber) {
            ++sleepers;
            if(std::abs(part.top[0].z-part.bottom[0].z-.075)>1e-8)
                throw std::runtime_error("sleeper dimension");
            for(auto p:part.bottom) {
                auto contact=draw.contact(p.xy(),{2,p.z});
                if(!contact || std::abs(contact->height-p.z)>1e-6 || std::abs(.04*p.x-p.z)>.0001)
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
    auto pack=Packed::pack(meshes,units).value();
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
    if(pack.contact({0,0},{12,3}).value().sheet!=0 || pack.contact({7,8},{12,{}}))
        throw std::runtime_error("wrong level or false support");
    return pack;
}
void fillInspection(const Packed& pack,const char* path) {
    using namespace route_inspection;
    workshop_ui::Canvas canvas;
    workshop_ui::Input input;
    workshop_ui::Frame frame(canvas,input);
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
    for(auto& p:b.stations) p.position.z=3;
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
        drawOutline(lines,view,overhead);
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
    auto scene=std::make_unique<EngineScene>();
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
            auto image=LoadImageFromMemory(".png",reinterpret_cast<const unsigned char*>(bytes->data()),int(bytes->size()));
            if(!image.data || image.width!=256 || image.height!=256) throw std::runtime_error("invalid workshop DEM");
            auto pixels=LoadImageColors(image);
            std::vector<float> z;
            for(int i=0;i<256*256;++i) {
                const auto p=pixels[i];
                z.push_back(world::terrariumElevation(p.r,p.g,p.b,p.a));
            }
            UnloadImageColors(pixels);
            UnloadImage(image);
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
    EngineSceneState<float> state{};
    if(v12) {
        state.model=EngineSceneModel::v12;
        state.propellerDiameter_m=3.3f;
    }
    scene->build(state);
    scene->enableTerrainWorker();
    scene->inspectRoutes(true);
    auto deadline=std::chrono::steady_clock::now()+std::chrono::seconds(30);
    while(!scene->routeSnapshot() && std::chrono::steady_clock::now()<deadline) {
        scene->build(state);
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    const auto* data=scene->routeSnapshot();
    if(!data) throw std::runtime_error("workshop capture timed out");
    std::cerr<<"Workshop ways "<<data->modes.size()<<" sections "<<data->tested.sections.size()
             <<" contacts "<<data->groups.size()<<" faces "<<data->drawing.indices.size()/3<<'\n';
    if(!data->reason.empty()) throw std::runtime_error(data->reason);
    if(data->sharp.empty() || data->rounded.empty() || data->drawing.indices.empty())
        throw std::runtime_error("missing workshop outline or triangulation");
    if(!data->product) throw std::runtime_error("incomplete district "+data->productFailure);
    auto stats=scene->routeStatistics();
    std::cerr<<"District lanes "<<data->product->traffic->lanes.size()<<" marks "<<data->product->markings.size()
             <<" structure faces "<<data->product->structures.skin.size()<<" track parts "<<data->product->track.parts.size()
             <<" retained bytes "<<stats.cacheBytes<<'\n';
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
    tile->transport.resize(RoadPaint::capacity);
    if(cuts.finish(maps,&complete)[slot] || complete)
        throw std::runtime_error("partial coverage published when paint slot was full");
}
void liveInspection() {
    paintCoverage();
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
    auto scene=std::make_unique<EngineScene>();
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
    scene->setMapWindow({},detail);
    scene->setTerrainLod(0);
    scene->build({});
    const auto support=scene->truckSurface(0,0);
    const auto revision=scene->terrainRevision();
    const auto indices=scene->roadMesh().indices.size();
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
    if(data->groups.empty() || data->modes.size()!=2) throw std::runtime_error("missing crossing");
    if(!data->product || data->product->traffic->lanes.empty() || data->product->track.parts.empty() ||
       data->product->connections.edges.empty() || data->product->markings.empty() ||
       !data->drawing.contact({0,0},{1,{}})) throw std::runtime_error("missing district product "+data->productFailure);
    workshop_ui::Canvas canvas;
    workshop_ui::Input input;
    workshop_ui::Frame frame(canvas,input);
    route_inspection::Camera camera{{0,0,85},{1,0,0},{0,1,0},{0,0,-1},800,1280,800};
    auto view=View::normal;
    for(auto expected:{View::volumes,View::sharp,View::rounded,View::fill,View::normal}) {
        view=next(view);
        if(view!=expected) throw std::runtime_error("F8 cycle");
        scene->inspectRoutes(view!=View::normal);
        canvas.start(1280,800);
        display(view,scene->routeSnapshot(),camera);
        if(view==View::normal) {
            if(scene->routeSnapshot() || !canvas.vertices.empty()) throw std::runtime_error("inspection retained");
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
           scene->terrainRevision()!=revision || scene->roadMesh().indices.size()!=indices)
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
        while(!scene->routeSnapshot() && std::chrono::steady_clock::now()<limit) {
            scene->build({});
            std::this_thread::sleep_for(2ms);
        }
        auto* current=scene->routeSnapshot();
        if(!current || !current->reason.empty()) throw std::runtime_error("route worker refresh failed");
        return scene->routeStatistics();
    };
    move(2);
    if(scene->routeSnapshot()!=data || scene->routeStatistics().submitted!=1)
        throw std::runtime_error("camera inside coverage triggered placement");
    move(34);
    if(scene->routeSnapshot() || !scene->routeStatistics().pending)
        throw std::runtime_error("new window was not submitted asynchronously");
    stats=awaitResult();
    if(stats.submitted!=2 || stats.completed!=2 || !stats.sourceHits || !stats.groundHits ||
       stats.curveHits!=2 || stats.curveBuilds!=2)
        throw std::runtime_error("worker discarded unchanged network or curves");
    // Change only one source way. The railway remains reusable.
    auto changed=std::make_shared<const std::string>(
        route_fixture::layer(21,"primary",{{3000,1025},{3144,1025}})+
        route_fixture::layer(22,"rail",{{3072,970},{3072,1078}}));
    detail[world::MapTile::slot(parent)]=world::decodeMap(parent,*changed,true,nullptr,false,changed,{14,14});
    scene->setMapWindow({},detail);
    if(scene->routeSnapshot()) throw std::runtime_error("stale vector snapshot");
    stats=awaitResult();
    if(stats.curveHits!=3 || stats.curveBuilds!=3) throw std::runtime_error("changed way invalidated unrelated rail");
    // Supersede a job between submission and the next foreground poll,
    // even if the worker has already finished computing the old window.
    move(-35);
    if(!scene->routeStatistics().pending) throw std::runtime_error("missing pending route generation");
    move(0);
    stats=awaitResult();
    if(stats.cancelled!=1 || stats.completed!=4 || stats.submitted!=5)
        throw std::runtime_error("stale route job published or duplicate request scheduled");
    const auto setRadius=[](const char* value) {
#ifdef _WIN32
        _putenv_s("ENGINE_ROUTE_CORNER_RADIUS_M",value);
#else
        if(*value) setenv("ENGINE_ROUTE_CORNER_RADIUS_M",value,1);
        else unsetenv("ENGINE_ROUTE_CORNER_RADIUS_M");
#endif
    };
    const auto* original=std::getenv("ENGINE_ROUTE_CORNER_RADIUS_M");
    const std::string saved=original?original:"";
    scene->inspectRoutes(false);
    setRadius(std::atof(saved.c_str())==4.5?"3":"4.5");
    scene->inspectRoutes(true);
    setRadius(saved.c_str());
    if(scene->routeSnapshot()) throw std::runtime_error("settings change kept stale result");
    const auto changedSettings=awaitResult();
    if(changedSettings.sourceHits!=stats.sourceHits+1 || changedSettings.curveHits!=stats.curveHits+2 ||
       changedSettings.curveBuilds!=stats.curveBuilds)
        throw std::runtime_error("outline settings invalidated upstream work");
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
    move(45);
    awaitResult();
    const auto second=scene->routeCandidate()->drawing.contact({20,0},{500,{}});
    if(!second || std::abs(first->height-second->height)>1e-5)
        throw std::runtime_error("deck stepped at worker boundary");
    // Supersede an in-flight network change without moving the observer.
    // The resident detailed map cannot unlock itself without its DEM.
    const auto before=scene->routeStatistics();
    detail[world::MapTile::slot(parent)]=map;
    scene->setMapWindow({},detail);
    scene->build({});
    if(!scene->routeStatistics().pending) throw std::runtime_error("missing network upgrade");
    scene->evictTerrainTiles({});
    scene->evictTerrainTiles({key});
    const auto evicted=std::chrono::steady_clock::now()+12s;
    while(!scene->routeCandidate() && std::chrono::steady_clock::now()<evicted) {
        scene->build({});
        std::this_thread::sleep_for(2ms);
    }
    const auto cold=scene->routeCandidate();
    if(!cold || cold->product || cold->reason!="NO LOCAL ROUTES" ||
       scene->routeStatistics().cancelled<=before.cancelled)
        throw std::runtime_error("late network survived fine terrain eviction");
    scene->setTerrainTile({key,256,std::vector<float>(256*256,100)});
    awaitResult();
    const auto restored=scene->routeCandidate();
    if(!restored->product || restored->modes.size()!=2 || !restored->drawing.contact({0,0},{1,{}}))
        throw std::runtime_error("stationary network did not recover after DEM reload");
    // Simulate renderer completions independently of the placement job.
    // Crossing, elevated deck and reloaded crossing have different graphs.
    route_draw::Publication publication;
    using State=route_draw::Publication::Result;
    if(publication.present(ready,ready,{})!=State::installed ||
       publication.present(deck,{},{})!=State::pending ||
       publication.present(deck,ready,{})!=State::stale ||
       publication.present(cold,cold,{})!=State::unavailable || publication.current()!=ready)
        throw std::runtime_error("partial route publication");
    scene->truck.x=0;
    scene->truck.y=0;
    scene->truck.body.z=1;
    for(int i=0;i<5;++i) {
        scene->truck.x+=.4f;
        const auto tyres=route_draw::Publication::probes(scene->truck);
        if(publication.present(deck,deck,tyres)!=State::occupied ||
           publication.current()->product->traffic!=ready->product->traffic ||
           !publication.current()->drawing.contact({scene->truck.x,0},{2,{}}))
            throw std::runtime_error("replacement lost wheel contact or changed the graph");
    }
    scene->truck.y=50;
    scene->truck.x=50;
    const auto clear=route_draw::Publication::probes(scene->truck);
    if(publication.present(deck,deck,clear)!=State::installed || publication.current()!=deck ||
       publication.present(deck,deck,clear)!=State::unchanged)
        throw std::runtime_error("deferred route replacement never published");

    // More than 4,500 stations in one worker window. Keep all 25 roads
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
    if(!dense->product || dense->modes.size()!=25 || dense->tested.sections.size()<=4500 ||
       dense->sharp.empty() || dense->rounded.empty() || scene->routeStatistics().cacheBytes)
        throw std::runtime_error("dense district incomplete");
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
}
}
int main(int argc,char** argv) try {
    if(argc==5 && std::string_view(argv[1])=="--workshop") {
        workshopInspection(argv[2],true,world::Geodetic{std::stod(argv[3]),std::stod(argv[4]),0});
        return 0;
    }
    if(argc==3 && std::string_view(argv[1])=="--workshop") {workshopInspection(argv[2],true);return 0;}
    if(argc==3 && std::string_view(argv[1])=="--workshop-default") {workshopInspection(argv[2],false);return 0;}
    liveInspection();
    packingPrecision();
    trackChecks();
    paintChecks();
    fillInspection(wheelChecks(),argc==2?argv[1]:nullptr);
    inspection();
    auto scene=std::make_unique<EngineScene>();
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
