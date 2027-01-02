#pragma once
#include "render/route_publication.hpp"
#include "fixture.hpp"
#include <filesystem>
#include <fstream>

namespace SimulatorSandbox {

namespace route_replay {
struct Case {
    route_cases::Fixture fixture;
    world::routes::pavement::Surface surface;
    std::shared_ptr<route_inspection::Snapshot> snapshot;
};

inline Case load(const std::filesystem::path& path) {
    using namespace world::routes;
    using Drawing=route_draw::Drawing<SceneVertex>;
    std::ifstream input(path);
    auto fixture=route_cases::readFixture(input);
    Ground terrain;
    for(auto triangle:fixture.ground) {
        Face face;
        for(int i=0;i<3;++i) {
            const auto v=triangle[i];
            face[i]={{v.x,v.y,v.z},{0,0,1}};
        }
        terrain.add(face);
    }
    std::vector<WaterBody> water;
    if(!fixture.water.empty()) {
        auto& ring=water.emplace_back(WaterBody{{{}},0}).rings.front();
        for(auto p:fixture.water) ring.push_back({p.x,p.y});
    }
    std::vector<Crossing> prepared;
    for(const auto& way:fixture.ways) {
        Attributes src{};
        src.id=way.id;
        src.mode=way.rail?Mode::rail:Mode::road;
        src.layer=way.layer;
        src.bridge=way.bridge;
        src.width=way.width;
        std::vector<XY> points;
        for(auto p:way.line) points.push_back({p.x,p.y});
        auto curve=fit(src,points,terrain);
        std::vector<Penetration> clips;
        route_cases::check(curve && lift(*curve,terrain,clips),way.id,way.line.front(),"missing ribbon");
        auto intervals=spans(*curve,water);
        prepared.push_back(plan(std::move(*curve),intervals));
    }
    if(!elevate(prepared,terrain)) throw std::runtime_error("profile");
    std::vector<Curve> curves;
    for(auto& c:prepared) curves.push_back(std::move(c.curve));
    auto surface=pavement::buildPrepared(curves,terrain);
    const auto& net=surface.network;
    if(net.failure) throw std::runtime_error(net.failure->reason);
    if(net.curves.size()!=curves.size() || surface.meshes.empty()) throw std::runtime_error("incomplete surface");
    auto draw=Drawing::pack(surface.meshes,test_stand::unitsPerMeter).value();
    std::string why;
    auto product=route_draw::prepare(draw,surface,terrain,water,{},world::LocalFrame{}, {},{},why);
    if(!product) throw std::runtime_error(why);

    auto snapshot=std::make_shared<route_inspection::Snapshot>();
    snapshot->drawing=std::move(draw);
    snapshot->raisedFaces=std::move(product->structures.raisedFaces);
    snapshot->product=std::move(product);
    return {std::move(fixture),std::move(surface),std::move(snapshot)};
}
}

} // namespace SimulatorSandbox
