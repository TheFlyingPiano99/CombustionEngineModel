#include "world/terrain_cache.hpp"
#include "world/water_flow.hpp"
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

void lakeRecovery() {
    Temporary temp;
    constexpr TileKey key{10,512,512};
    const std::string body=R"({"features":[{"attributes":{"Elevation":-28,"Depth_avg":null},"geometry":{"rings":[[[0,0],[2000,0],[2000,-2000],[0,-2000],[0,0]]]}}]})";
    {
        TerrainCache cache(temp.root);
        require(cache.enqueueLakes(key,body) && !cache.enqueueLakes(a,body),"lake cache accepts only survey keys");
    }
    TerrainCache cache(temp.root);
    DepthTile tile;
    tile.key=key;
    require(tile.readLakes(cache.readLakes(key)) && tile.level(.02f,.02f)==-28 &&
            !std::isfinite(tile.level(.3f,.3f)) && !tile.sample(.02f,.02f,false),
            "offline lake level is independent of depth, including negative surfaces");
    require(!tile.readLakes(R"({"features":[],"exceededTransferLimit":true})") &&
            !tile.readLakes(R"({"error":{"code":400}})") && tile.level(.02f,.02f)==-28 &&
            cache.readLakes({10,513,512}).empty(),"partial or unrelated surveys cannot erase a lake");
}

void eviction() {
    Temporary temp;
    constexpr auto limit=512*1024;
    const auto site=tileCenter(a);
    auto large=data;
    large[0]=bytes(std::string(165*1024,'A'));
    {
        TerrainCache cache(temp.root,limit);
        require(cache.enqueueFlow(site,true,"old") && cache.enqueueFlow(site,false,"recent"),"queue flows");
        require(cache.enqueue(a,large) && cache.enqueue(b,large),"queue adjacent high detail");
        require(cache.read(a)==*large[0],"touch older area before closing");
        require(cache.readFlow(site,false).body=="recent","touch older flow before closing");
        cache.read(keys[1]);
        cache.read(keys[2]);
    }
    {
        TerrainCache cache(temp.root,limit);
        require(cache.enqueue(c,large),"queue area beyond capacity");
        require(cache.read(b).empty() && cache.read(a)==*large[0] && cache.read(c)==*large[0],
                "persistent least-recently-used eviction");
        require(cache.readFlow(site,true).body.empty() && cache.readFlow(site,false).body=="recent",
                "flow forecasts and terrain share one persistent LRU");
        require(cache.read(keys[1])==*large[1] && cache.read(keys[2])==*large[2],
                "retain shared inputs of newer neighbours");
        auto oversized=data;
        oversized[0]=bytes(std::string(limit,'X'));
        cache.enqueue(a,oversized);
        require(cache.read(a)==*large[0] && cache.read(c)==*large[0],"failed replacement rolls back");
    }
    require(fs::file_size(temp.root/"terrain-v1.sqlite")<=limit,"hard file limit including indexes");
}

void flowRecovery() {
    Temporary temp;
    const Geodetic site{47.5,19,0};
    const std::string river=R"({"latitude":47.5,"longitude":19,"daily_units":{"river_discharge":"m\u00b3/s"},"daily":{"river_discharge":[1245]}})";
    const std::string sea=R"({"latitude":47.5,"longitude":19,"current_units":{"ocean_current_velocity":"km/h"},"current":{"ocean_current_velocity":7.2,"ocean_current_direction":90}})";
    const auto sample=[](TerrainCache& cache,Geodetic point,bool marine,CurrentService::Fetcher fetch) {
        CurrentService service(std::move(fetch),&cache);
        std::optional<FlowReading> reading;
        waitFor([&]{
            reading=service.sample(point,marine);
            return reading.has_value();
        });
        return *reading;
    };
    const auto caller=std::this_thread::get_id();
    const auto online=[&](const std::string& url,std::string& body) {
        if(std::this_thread::get_id()==caller) return false;
        body=url.find("marine-api")!=url.npos ? sea : river;
        return true;
    };
    {
        TerrainCache cache(temp.root);
        require(sample(cache,site,false,online).discharge_m3_s==1245,"download river sample");
        require(sample(cache,site,true,online).marine_m_s.x==2,"download marine sample at the same coordinate");
    }
    {
        TerrainCache cache(temp.root);
        const auto offline=[](const auto&,auto&) -> bool { throw std::runtime_error("offline"); };
        const auto nearby=Geodetic{47.509,19,0};
        const auto further=Geodetic{47.52,19,0};
        require(sample(cache,nearby,false,offline).discharge_m3_s==1245,"recover river after restart and network exception");
        require(cache.readFlow(further,false).body.empty(),"river cache cannot follow the vessel beyond its radius");
        const auto marine=sample(cache,further,true,{});
        require(marine.marine_m_s.x==2 && std::abs(marine.marine_m_s.y)<.001f,
                "recover marine velocity and direction without a downloader");
        require(cache.readFlow({47.53,19,0},true).body.empty(),"do not import distant marine readings");
        const auto malformed=[](const auto&,auto& body){body="{}"; return true;};
        require(sample(cache,site,false,malformed).discharge_m3_s==1245 && cache.readFlow(site,false).body==river,
                "malformed live data must not replace the saved source");
        const auto changed=[&](const auto&,auto& body) {
            body=river;
            body.replace(body.find("1245"),4,"2345");
            return true;
        };
        require(sample(cache,site,false,changed).discharge_m3_s==2345,"live forecast wins over cache");
        require(!cache.enqueueFlow(site,true,std::string(TerrainCache::maxFlowBytes+1,'x')),
                "reject oversized flow payloads");
        cache.enqueueFlow({0,179.999,0},true,"across date line");
        require(cache.readFlow({0,-179.999,0},true).body=="across date line","wrap marine longitude");
    }
    {
        TerrainCache cache(temp.root);
        require(sample(cache,site,false,{}).discharge_m3_s==2345 && cache.readFlow(site,true).body==sea,
                "replacement survives shutdown without overwriting the other product");
    }
    TerrainCache blocked(temp.root/"terrain-v1.sqlite");
    require(sample(blocked,site,false,online).discharge_m3_s==1245 && blocked.readFlow(site,false).body.empty(),
            "an unavailable cache must not lose a live reading or block the current worker");
}

void failures() {
    Temporary temp;
    const auto file=temp.root/"terrain-v1.sqlite";
    const Geodetic site{47.5,19,0}, nearby{47.5,19.01,0};
    std::ofstream(file,std::ios::binary)<<"broken database";
    {
        TerrainCache cache(temp.root);
        require(cache.enqueue(a,data),"accepted after bad header");
        cache.enqueueFlow(site,false,"local discharge");
        cache.enqueueFlow(nearby,false,"next discharge");
        require(cache.readFlow(site,false).body=="local discharge","closest reading wins over newer neighbour");
    }
    {
        std::ifstream stream(file,std::ios::binary);
        std::string contents{std::istreambuf_iterator<char>(stream),{}};
        const auto i=contents.find(*data[0]);
        const auto j=contents.find("local discharge");
        require(i!=contents.npos && j!=contents.npos,"database recovered and drained on shutdown");
        stream.close();
        std::fstream change(file,std::ios::in|std::ios::out|std::ios::binary);
        change.seekp(i);
        change.put('X');
        change.seekp(j);
        change.put('X');
        require(bool(change),"damage both stored payloads");
    }
    TerrainCache cache(temp.root);
    require(cache.read(a).empty(),"reject damaged payload before decoding");
    require(cache.readFlow(site,false).body=="next discharge","skip damaged nearest flow and use healthy neighbour");
    cache.enqueueFlow(site,false,"fresh discharge");
    require(cache.readFlow(site,false).body=="fresh discharge","repair a damaged forecast");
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
    lakeRecovery();
    eviction();
    failures();
    recovery();
    weatherRecovery();
    flowRecovery();
    return 0;
} catch(const std::exception& e) {
    std::cerr<<e.what()<<'\n';
    return 1;
}
