#include "world/map_tile.hpp"
#include "route_fixture.hpp"
#include <algorithm>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <stdexcept>

using namespace SimulatorSandbox;

namespace {
using namespace world;
using namespace world::routes;
void require(bool ok,const char* why) {
    if(!ok) throw std::runtime_error(why);
}

using route_fixture::layer;
Input tile(TileKey key,std::string bytes) {
    return {key,std::make_shared<const std::string>(std::move(bytes)),9};
}
Area ready(TileKey key) {
    return {key,std::make_shared<const TerrainTile>(TerrainTile{key,2,{0,0,0,0}})};
}
bool has(const Network& network,unsigned id) {
    return std::ranges::any_of(network.ways,[&](const Way& way){return way.attributes.id==id;});
}
}
void routeSourceTests() {
    const auto limits=networkLimits(R"({"maxzoom":14,"vector_layers":[{"id":"transportation","maxzoom":15}]})");
    const auto split=networkLimits(R"({"maxzoom":15,"vector_layers":[{"id":"road","maxzoom":14},{"id":"railway","maxzoom":15}]})");
    require(limits && limits->road==14 && limits->rail==14 && split && split->road==14 && split->rail==15,
        "provider or layer maximum ignored");
    constexpr TileKey base{13,1000,2000},fine{14,2000,4000},a{15,4000,8000},b{15,4001,8000};
    const auto street=layer(10,"service",{{-32,256},{800,256},{2560,256}});
    const auto bank=layer(17,"water",{{100,100},{1500,100},{1500,500},{100,500}});
    const auto track=layer(12,"rail",{{100,800},{1300,800}});
    const auto turnout=layer(13,"rail",{{200,1400},{500,800}});
    const auto coarse=layer(1,"primary",{{-40,128},{400,128},{1280,128}});
    std::array sources{tile(base,coarse),tile(fine,street+bank+track+turnout),tile(a,track+turnout)};
    std::array areas{Area{a,{}},Area{b,{}}};
    require(requests(areas,*limits)==std::vector{base},"premature fine request during elevation load");
    auto pending=collect(areas,*limits,sources);
    require(pending.ways.size()==1 && has(pending,1) && pending.water.empty(),"leaked cached fine routes");
    const auto detail=decodeMap(fine,*sources[1].bytes,true,nullptr,false,sources[1].bytes,*limits);
    require(detail && detail->routeBytes==sources[1].bytes && !detail->roads &&
            detail->transport.empty(),"building request decoded or lost fine routes");
    areas[0].elevation=ready(b).elevation;
    require(requests(areas,*limits)==std::vector{base},"neighbouring DEM unlocked an unrelated tile");
    areas[0]=ready(a);
    require(requests(areas,*split)==std::vector{base,fine,a},"wrong split layer requests");
    auto mixed=collect(areas,*split,sources);
    require(has(mixed,10) && has(mixed,12) && has(mixed,13) && has(mixed,1),"side street, turnout or coarse coverage missing");
    require(mixed.coverage.size()==4 && mixed.coverage[0].source==fine && mixed.coverage[1].source==a &&
        mixed.coverage[2].source==base && mixed.coverage[3].source==base,"partial terrain coverage leaked");
    for(const auto& way:mixed.ways) for(auto p:way.points)
        require(way.attributes.id==1 ? p.x>=4001 : p.x<=4001,"parent or child margin leaked");
    const auto& road=std::ranges::find_if(mixed.ways,[](const Way& w){return w.attributes.id==10;})->attributes;
    require(road.width==6.25 && road.bridge && road.layer==2 && road.direction==-1 && road.speed==35 &&
        road.access=="destination" && road.surface=="concrete","source attributes lost");
    require(mixed.water.size()==1 && mixed.water[0].rings[0].size()==5 &&
        mixed.water[0].rings[0].front()==mixed.water[0].rings[0].back(),"water ring changed");
    auto offline=collect(areas,*split,std::span(sources).first(2));
    require(offline.coverage[1].source==fine && has(offline,13),"offline best native rail source missed");
    auto parentOnly=collect(areas,*limits,std::span(sources).first(1));
    require(parentOnly.coverage[0].source==base && !has(parentOnly,10),"enlarged parent treated as fine");
    areas[1]=ready(b);
    const auto both=collect(areas,*limits,sources);
    require(both.ways.size()==3 && !has(both,1) && has(both,10),"duplicate parent or split source");
    // Restore the exact same PBF bytes with fresh handles in reverse order.
    const auto scratch=std::filesystem::temp_directory_path()/
        ("road-source-"+std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    require(std::filesystem::create_directory(scratch),"could not isolate cache replay");
    for(auto& input:sources) {
        const auto path=scratch/(std::to_string(input.key.zoom)+".pbf");
        std::ofstream(path,std::ios::binary)<<*input.bytes;
        std::ifstream saved(path,std::ios::binary);
        std::string bytes(std::istreambuf_iterator<char>{saved},{});
        saved.close();
        std::filesystem::remove(path);
        require(bytes==*input.bytes,"cache bytes changed");
        input=tile(input.key,std::move(bytes));
    }
    std::filesystem::remove(scratch);
    std::ranges::reverse(sources);
    std::ranges::reverse(areas);
    auto reversed=collect(areas,*limits,sources);
    require(reversed.ways==both.ways && reversed.water==both.water,"arrival order changed geometry");
    sources[1]=tile(fine,bank);
    auto empty=collect(areas,*limits,sources);
    require(empty.ways.empty() && empty.coverage.size()==4,"empty child resurrected parent");
    sources[1]=tile(fine,"bad tile");
    require(has(collect(areas,*limits,sources),1),"invalid child suppressed parent");
    areas[0].elevation.reset();
    areas[1].elevation.reset();
    require(requests(areas,*split)==std::vector{base},"eviction did not revoke eligibility");
    // Both provider buffers cross a tile cut. Neither may extend into
    // its neighbour or duplicate the shared segment.
    const TileKey east{14,2001,4000};
    std::array edge{ready(b),ready({15,4002,8000})};
    std::array margins{tile(fine,layer(20,"primary",{{3000,500},{4200,500}})),
                       tile(east,layer(20,"primary",{{-104,500},{1096,500}}))};
    auto seam=collect(edge,*limits,margins);
    require(seam.ways.size()==1 && seam.ways[0].points.size()==3 &&
        seam.ways[0].points[1].x==4002,"provider seam duplicated, gapped or split");
    std::ranges::reverse(margins);
    require(collect(edge,*limits,margins).ways==seam.ways,"reversed seam");
}

void replayMapExtracts(const std::filesystem::path& directory) {
    std::vector<Input> inputs;
    std::vector<Area> areas;
    for(int x:{4529,4530}) {
        std::ifstream saved(directory/("landing-13-"+std::to_string(x)+"-2865.bin"),std::ios::binary);
        require(bool(saved),"missing Budapest PBF");
        std::string bytes(std::istreambuf_iterator<char>{saved},{});
        inputs.push_back(tile({13,x,2865},std::move(bytes)));
        for(int i=0;i<4;++i) for(int j=0;j<4;++j)
            areas.push_back(ready({15,4*x+i,4*2865+j}));
    }
    const auto first=collect(areas,{},inputs);
    std::ranges::reverse(inputs);
    std::ranges::reverse(areas);
    const auto second=collect(areas,{},inputs);
    const auto rails=std::ranges::count_if(first.ways,[](const Way& w){return w.attributes.mode==Mode::rail;});
    require(rails && first.ways.size()>rails && !first.water.empty() && first.ways==second.ways &&
            first.water==second.water,"Budapest route replay");
    std::cout<<"Budapest: "<<first.ways.size()-rails<<" roads, "<<rails<<" tracks, "
             <<first.water.size()<<" water features\n";
}
