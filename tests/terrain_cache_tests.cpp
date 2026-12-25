#include "world/terrain_cache.hpp"
#include "world/weather_service.hpp"
#include <atomic>
#include <fstream>
#include <iostream>

namespace {
using namespace std::chrono_literals;
namespace fs=std::filesystem;
using namespace world;

void require(bool ok,const char* what) {
    if(!ok) throw std::runtime_error(what);
}
struct Temporary {
    fs::path root=fs::temp_directory_path()/("cem-cache-test-"+
        std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    Temporary() { require(fs::create_directory(root),"create isolated test directory"); }
    ~Temporary() { std::error_code ec; fs::remove_all(root,ec); }
};
TileBytes bytes(std::string s) { return std::make_shared<const std::string>(std::move(s)); }
constexpr TileKey a{15,12000,10000},b{15,12001,10000},c{15,12010,10000};
const auto keys=TerrainCache::keys(a);
const TerrainCache::Sources data{bytes("fine DEM bytes"),bytes("full surface"),bytes("features")};

template<class Predicate> void waitFor(Predicate ready) {
    const auto end=std::chrono::steady_clock::now()+5s;
    while(!ready()) {
        require(std::chrono::steady_clock::now()<end,"stream timed out");
        std::this_thread::sleep_for(2ms);
    }
}

void completion() {
    Temporary temp;
    TerrainCache cache(temp.root);
    ElevationStream elevations([](TileKey key,auto& out) {
        out.decoded=std::make_shared<TerrainTile>(TerrainTile{key,256,std::vector<float>(256*256,12.f)});
        out.online=data[0];
        return true;
    },4,1);
    GroundStream maps([](TileKey key,auto& out) {
        auto tile=std::make_shared<MapTile>();
        tile->key=key;
        if(key==keys[1]) tile->surface.resize(MapTile::side*MapTile::side);
        out.decoded=std::move(tile);
        out.online=key==keys[1] ? data[1] : data[2];
        return true;
    },4,1);
    const auto eye=tileCenter(a);
    elevations.request({a,c});
    maps.request({keys[1]});
    waitFor([&]{return elevations.size()==2 && maps.size()==1;});
    elevations.collect({a,c});
    maps.collect({keys[1]});
    cache.publish({a,c},eye,0,{},elevations,maps);
    require(cache.read(a).empty() && cache.read(keys[1]).empty(),"no partial area");
    maps.request({keys[2]});
    waitFor([&]{return maps.size()==2;});
    cache.publish({a},eye,0,{},elevations,maps);
    require(cache.read(a).empty(),"not published until collected");
    maps.collect({keys[2]});
    cache.publish({a},eye,2000,{},elevations,maps);
    cache.publish({a},tileCenter(c),0,{},elevations,maps);
    require(cache.read(a).empty(),"no high-altitude, lead or dock-only cache writes");
    cache.publish({a,c},eye,0,{},elevations,maps);
    for(int i=0;i<3;++i) require(cache.read(keys[i])==*data[i],"complete area");
    require(!cache.enqueue(keys[1],data) && !cache.enqueue(c,{data[0],nullptr,data[2]}) &&
            !cache.enqueue({15,-1,0},data) && cache.read(c).empty(),"only complete fine inputs");
}

void eviction() {
    Temporary temp;
    constexpr auto limit=512*1024;
    auto large=data;
    large[0]=bytes(std::string(165*1024,'A'));
    {
        TerrainCache cache(temp.root,limit);
        require(cache.enqueue(a,large) && cache.enqueue(b,large),"queue adjacent high detail");
        require(cache.read(a)==*large[0],"touch older area before closing");
        cache.read(keys[1]);
        cache.read(keys[2]);
    }
    {
        TerrainCache cache(temp.root,limit);
        require(cache.enqueue(c,large),"queue area beyond capacity");
        require(cache.read(b).empty() && cache.read(a)==*large[0] && cache.read(c)==*large[0],
                "persistent least-recently-used eviction");
        require(cache.read(keys[1])==*large[1] && cache.read(keys[2])==*large[2],
                "retain shared inputs of newer neighbours");
        auto oversized=data;
        oversized[0]=bytes(std::string(limit,'X'));
        cache.enqueue(a,oversized);
        require(cache.read(a)==*large[0] && cache.read(c)==*large[0],"failed replacement rolls back");
    }
    require(fs::file_size(temp.root/"terrain-v1.sqlite")<=limit,"hard file limit including indexes");
}

void failures() {
    Temporary temp;
    const auto file=temp.root/"terrain-v1.sqlite";
    std::ofstream(file,std::ios::binary)<<"broken database";
    {
        TerrainCache cache(temp.root);
        require(cache.enqueue(a,data),"accepted after bad header");
    }
    {
        std::ifstream stream(file,std::ios::binary);
        std::string contents{std::istreambuf_iterator<char>(stream),{}};
        const auto i=contents.find(*data[0]);
        require(i!=contents.npos,"database recovered and drained on shutdown");
        stream.close();
        std::fstream change(file,std::ios::in|std::ios::out|std::ios::binary);
        change.seekp(i);
        change.put('X');
    }
    TerrainCache cache(temp.root);
    require(cache.read(a).empty(),"reject damaged payload before decoding");
    cache.enqueue(a,data);
    require(cache.read(a)==*data[0],"fresh online input repairs bad bytes");

    TerrainCache blocked(file); // regular file, not a cache directory
    blocked.enqueue(a,data);
    require(blocked.read(a).empty(),"filesystem failure is a cache miss");
}

void weatherRecovery() {
    Temporary temp;
    const auto here=workshopLocations.front().coordinate;
    const auto down=[](const auto&,auto&) -> bool { throw std::runtime_error("offline"); };
    WeatherService service;
    const auto offline=[&] {
        service.start(here,down,30s,temp.root);
        waitFor([&]{return service.status().find("RETRYING")!=std::string::npos;});
    };
    offline();
    const auto initial=service.sample();
    require(initial.valid && initial.temperature_C==15 && initial.pressure_kPa==101.325f &&
            initial.windSpeed_m_s==2 && !initial.precipitation_mm_h,"safe cold start without network");
    const auto online=[](const auto&,std::string& body) {
        body=R"({"current":{"temperature_2m":21,"relative_humidity_2m":68,"surface_pressure":1004,
              "wind_speed_10m":4,"wind_direction_10m":90,"cloud_cover":30,"precipitation":2}})";
        return true;
    };
    service.start(here,online,30s,temp.root);
    waitFor([&]{return service.status()=="LIVE WEATHER";});
    const auto stamp=service.sample().observedUnixSeconds;
    offline();
    require(service.status()=="CACHED WEATHER / RETRYING" && service.sample().temperature_C==21 &&
            service.sample().observedUnixSeconds==stamp && service.sample().precipitation_mm_h==2,
            "offline restart recovers original local observation");
    auto far=here;
    far.latitude_deg-=5.12; // same slot, outside the cached area
    service.setLocation(far);
    waitFor([&]{return service.status()=="DEFAULT WEATHER / RETRYING";});
    require(service.sample().temperature_C==15,"do not carry weather into another region");
    service.stop();
    for(const auto& item:fs::directory_iterator(temp.root))
        std::ofstream(item.path(),std::ios::trunc)<<"corrupt";
    offline();
    require(service.status()=="DEFAULT WEATHER / RETRYING","corrupt snapshot is a cache miss");
    service.start(here,online,30s,temp.root);
    waitFor([&]{return service.status()=="LIVE WEATHER";});
    require(service.sample().temperature_C==21,"online recovery replaces corrupt cache");
    require(!parseOpenMeteo(R"({"current":{"temperature_2m":21,"relative_humidity_2m":68,
        "surface_pressure":1004,"wind_speed_10m":1e30,"wind_direction_10m":0}})").valid,
        "reject unsafe wind before physics and particle generation");
    const auto polar=parseOpenMeteo(R"({"current":{"temperature_2m":-78,"relative_humidity_2m":60,
        "surface_pressure":670,"wind_speed_10m":2,"wind_direction_10m":45}})");
    require(polar.valid && polar.temperature_C==-78 && polar.atmosphere().temperature_C==-70,
            "polar weather stays readable without exceeding engine limits");
}

void recovery() {
    Temporary temp;
    TerrainCache cache(temp.root);
    cache.enqueue(a,data);
    std::atomic<int> attempts=0,restores=0;
    std::atomic<bool> connected=false;
    TileStreamService stream([&](TileKey key,std::string& value) {
        ++attempts;
        if(!connected) throw std::runtime_error("TileJSON unavailable");
        value="updated";
        return true;
    },3,2,[&](TileKey key,std::string& value) {
        ++restores;
        value=cache.read(key);
        return !value.empty();
    },0ms);
    stream.request({a});
    waitFor([&]{return stream.get(a).has_value();});
    require(stream.takeReady(a)==*data[0],"serve cache on network exception");
    stream.request({a});
    waitFor([&]{return attempts>=2;});
    require(stream.get(a)==*data[0] && !stream.takeReady(a),"failed refresh does not disturb fallback");
    connected=true;
    waitFor([&]{stream.request({a}); return stream.get(a)=="updated";});
    require(stream.takeReady(a)=="updated" && restores==1,"replace fallback once, no second disk read");
    stream.retain({});
    stream.request({a});
    waitFor([&]{return stream.get(a)=="updated";});
    require(restores==1,"online source is always first");
}
}
int main() try {
    completion();
    eviction();
    failures();
    recovery();
    weatherRecovery();
    return 0;
} catch(const std::exception& e) {
    std::cerr<<e.what()<<'\n';
    return 1;
}
