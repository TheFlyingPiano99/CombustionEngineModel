#include "ui/primitives.hpp"
#include "render/scene.hpp"
#include "render/route_publication.hpp"
#include "render/route_upload.hpp"
#include "render/pipeline/upload.hpp"
#include "road_placement/release_case.hpp"
#include <filesystem>
#include <fstream>
#include <iostream>

using namespace SimulatorSandbox;

namespace {
using namespace world::routes;
using Drawing=route_draw::Drawing<SceneVertex>;

size_t drive(const Drawing& draw,const Graph& graph,std::span<const Curve> curves) {
    auto truck=std::make_unique<Car>();
    truck->install(std::filesystem::path(__FILE__).parent_path().parent_path()/"engines"/Car::stockDrawing,
                   {},Car::Timing::fixed);
    size_t passes=0;
    for(const auto& edge:graph.edges) {
        const auto& c=curves[edge.route];
        if(c.source.mode!=Mode::road) continue;
        // Drive through the end of each directed arm. At a dead end
        // keep the entire wheelbase on the last stretch of pavement.
        const double sign=edge.to>edge.from?1.:-1.;
        const double start=std::clamp(edge.to-3*sign,sign>0?4.:10.,c.length()-(sign>0?10.:4.));
        auto p=c.at(start);
        const auto dir=p.tangent*sign;
        const auto id=unsigned(c.source.id.value());
        truck->x=float(p.position.x);
        truck->y=float(p.position.y);
        truck->heading=float(std::atan2(dir.y,dir.x));
        truck->board();
        truck->settle(float(draw.contact(p.position.xy(),{p.position.z+1,p.position.z}).value().height));
        truck->parking=false;
        truck->speed=6;
        const auto surface=[&](float x,float y) {
            const auto hit=draw.contact({x,y},{truck->body.z+1.2,truck->body.z});
            return Car::Ground{hit?float(hit->height):0.f,0,bool(hit)};
        };
        for(int tick=0;tick<60;++tick) {
            truck->advance(1.f/60,{},surface);
            for(const auto& wheel:route_draw::Publication::probes(*truck)) {
                const auto hit=draw.contact(wheel.position,wheel.wheel);
                route_cases::check(hit && std::abs(hit->height-truck->body.z)<1.2,id,
                    {wheel.position.x,wheel.position.y},"truck lost pavement support");
            }
        }
        const double travel=(truck->x-p.position.x)*dir.x+(truck->y-p.position.y)*dir.y;
        route_cases::check(travel>3,id,{truck->x,truck->y},"truck stopped short of junction");
        truck->parkInPlace();
        ++passes;
    }
    return passes;
}

void replay(const std::filesystem::path& path,std::ofstream& log) {
    const auto data=route_replay::load(path);
    const auto& fixture=data.fixture;
    const auto& net=data.surface.network;
    const auto& draw=data.snapshot->drawing;
    const auto& product=data.snapshot->product;

    // The preview expands track parts into triangles. Its casting policy
    // must match compact route uploads even on a mixed crossing.
    route_inspection::packDetails(*data.snapshot);
    const auto& flags=data.snapshot->detailCasters;
    if(flags.size()*3!=data.snapshot->details.size() ||
       data.snapshot->raisedFaces.size()*3!=draw.indices.size())
        throw std::runtime_error("Route shadow tags do not match the published geometry");
    size_t i=product->structures.skin.size();
    size_t sleepers=0;
    for(const auto& part:product->track.parts) {
        if(part.kind==route_draw::Kind::timber) ++sleepers;
        for(int triangle=0;triangle<12;++triangle) {
            const bool casts=flags.at(i++)!=0;
            if(casts!=part.castsShadow() || (part.kind==route_draw::Kind::timber && casts))
                throw std::runtime_error("Expanded track shadow differs from compact geometry");
        }
    }
    const auto raised=std::ranges::count(data.snapshot->raisedFaces,1);
    if((path.stem()=="dense-junction" && raised) ||
       (path.stem()=="parallel-rail-bridges" && (!sleepers || !raised || raised*3==draw.indices.size())))
        throw std::runtime_error("Ground junction or raised railway incorrectly classified");
    std::cout<<path.stem().string()<<" route caster triangles "<<raised+std::ranges::count(flags,1)
             <<"/"<<draw.indices.size()/3+flags.size()<<" excluded sleeper sections "<<sleepers<<'\n';

    // Finish a cell before the district, then deliver two competing
    // refreshes against the same previous generation in reverse order.
    render::UploadIssuer issuer(3);
    const auto district=issuer.request(7),cell=issuer.request(7);
    if(!cell.canPublish(3,7,{},true,true) || district.destination.id==cell.destination.id)
        throw std::runtime_error("independent upload lanes share a destination");
    route_draw::Upload transfer{data.snapshot};
    std::vector<std::byte> bytes(transfer.size());
    transfer.advance(bytes);
    route_draw::Publication published;
    const auto accept=[&](const render::UploadTicket& ticket,render::Resource<render::MeshId> live,
                          bool visible,bool succeeded) {
        return ticket.canPublish(3,7,live,visible,succeeded && transfer.ready()) ? transfer.ready() : nullptr;
    };
    using Result=route_draw::Publication::Result;
    if(published.present(data.snapshot,accept(district,{},false,true),nullptr)!=Result::pending ||
       published.present(data.snapshot,accept(district,{},true,false),nullptr)!=Result::pending || published.current())
        throw std::runtime_error("hidden or failed transfer changed road ownership");
    if(published.present(data.snapshot,accept(district,{},true,true),nullptr)!=Result::installed ||
       &published.current()->drawing!=&draw || &published.current()->product->coverage!=&product->coverage ||
       published.current()->product->traffic!=product->traffic)
        throw std::runtime_error("GPU completion separated drawing, paint and contacts");
    const auto late=issuer.request(7,district.destination),fresh=issuer.request(7,district.destination);
    if(!accept(fresh,district.destination,true,true) || accept(late,fresh.destination,true,true) ||
       accept(late,district.destination,true,false) || published.current()!=data.snapshot)
        throw std::runtime_error("late or failed refresh replaced a compatible publication");

    // Follow both tyre tracks through every source arm, carrying the
    // previous level through crossings, including underneath decks.
    size_t contacts=0;
    for(size_t i=0;i<net.curves.size();++i) {
        const auto& curve=net.curves[i];
        const auto& way=fixture.ways[i];
        route_cases::check(curve.source.id==way.id,way.id,way.line.front(),"changed source identity");
        const auto count=size_t(std::ceil(curve.length()/.25));
        for(double side:{-1.,1.}) {
            double previous=curve.stations.front().position.z-bedDepth(curve.source.mode);
            for(size_t k=1;k<count;++k) {
                auto p=curve.at(curve.length()*k/count);
                const auto point=p.edge(side*(way.rail?trackGauge/2:.85)/p.halfWidth);
                const auto hit=draw.contact(point.xy(),{previous+1.2,previous});
                route_cases::check(hit && std::abs(previous-hit->height)<.5,way.id,
                                   {point.x,point.y},"lost support or switched levels");
                previous=hit->height;
                ++contacts;
                if(log.is_open()) log<<way.id<<','<<side<<','<<p.distance<<','<<point.x<<','<<point.y<<','
                           <<hit->height<<','<<hit->sheet<<','<<hit->face<<'\n';
            }
        }
    }
    const auto passes=drive(draw,*product->connections,net.curves);
    std::cout<<path.stem().string()<<" ways "<<net.curves.size()<<" contacts "<<net.contacts.size()
             <<" faces "<<draw.indices.size()/3<<" wheel samples "<<contacts<<" drives "<<passes<<'\n';
}
}

int main(int argc,char** argv) {
    if(argc!=2 && argc!=3) return 2;
    std::ofstream log;
    if(argc==3) {
        log.open(argv[2]);
        if(!log) return 2;
        log<<"source,side,distance,x,y,height,sheet,face\n";
    }
    int failures=0;
    for(auto name:{"dense-junction","riverside-fork","parallel-rail-bridges","grade-separated-loop"}) {
        try {replay(std::filesystem::path(argv[1])/(std::string(name)+".route"),log);}
        catch(const std::exception& e) {std::cerr<<name<<" "<<e.what()<<'\n';++failures;}
    }
    return failures?1:0;
}
