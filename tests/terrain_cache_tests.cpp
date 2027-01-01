#include "world/terrain_cache.hpp"
#include "world/terrain_memory.hpp"
#include "world/water_flow.hpp"
#include "world/weather_service.hpp"
#include <atomic>
#include <cstdlib>
#include <fstream>
#include <iostream>

using namespace SimulatorSandbox;

namespace {
using namespace std::chrono_literals;
namespace fs=std::filesystem;
using namespace world;

void require(bool ok,const char* what) {
    if(!ok) throw std::runtime_error(what);
}
struct Temporary {
    fs::path root=fs::temp_directory_path()/("simulator-sandbox-cache-test-"+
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

void residencyBudget() {
    static_assert(TileMemory::capacity==4'800'000'000ull);
    auto memory=std::make_shared<TileMemory>(40);
    const TileKey eye{15,32765,16384},front{15,7,16384},back{15,32760,16384},
                  nearby{15,32763,16384},incoming{15,32764,16384},next{15,32766,16384};
    std::atomic<int> fetched=0;
    TileStreamService heights([&](TileKey,std::string& value) {
        ++fetched;
        value="elevation";
        return true;
    },1,1);
    heights.useMemory(memory,[](const std::string&)->TileMemory::Bytes {return 10;});
    TileStream<MapData> buildings([](TileKey key,MapData& out) {
        out=std::make_shared<MapTile>(MapTile{.key=key,.cover={}});
        return true;
    },1,1);
    buildings.useMemory(memory,[](const MapData&)->TileMemory::Bytes {return 10;});
    const TileMemory::Camera east{tileCenter(eye),1,0,.5f};
    memory->observe(east);
    heights.retarget({eye,back,front,nearby});
    waitFor([&]{return heights.size()==4;});
    require(heights.collect({eye,back,front,nearby}).size()==4,"byte budget replaces per-stream count limit");
    heights.retarget({});
    require(memory->stats().used==40 && heights.deliveredCount()==0 && heights.resident(back),
            "an empty render window parks rather than purges");
    heights.retarget({eye,nearby});
    require(heights.collect({eye,nearby}).size()==2 && heights.collect({eye,nearby}).empty() &&
            fetched==4 && memory->stats().used==40,"instant redelivery without a second fetch or charge");
    heights.retarget({eye});
    buildings.retarget({incoming});
    waitFor([&]{return buildings.size()==1;});
    require(memory->stats().used==40 && !heights.resident(back) && heights.resident(nearby) &&
            heights.resident(front) && heights.get(eye),
            "shared pressure displaces just the farthest off-camera patch, across the date line");
    memory->observe({tileCenter(eye),-1,0,.5f},90);
    require(memory->stats().used==40 && heights.resident(front),"a turn or a RAM sample is not an eviction");
    buildings.retarget({incoming,next});
    waitFor([&]{return buildings.size()==2;});
    require(!heights.resident(front) && heights.resident(nearby) && heights.get(eye) && memory->stats().used==40,
            "use the new heading and keep active inputs pinned");
    heights.retarget({eye,front});
    waitFor([&]{return heights.get(front).has_value();});
    require(fetched==5 && !heights.resident(nearby) && memory->stats().used==40,"only evicted inputs refetch");
}

void admissionPressure() {
    auto memory=std::make_shared<TileMemory>(100);
    {
        const TileKey failed{15,12004,10000},tooBig{15,12005,10000},fits{15,12006,10000},larger{15,12007,10000};
        // A single worker makes the last successful delivery a barrier for the two rejected inputs.
        TileStreamService stream([&](TileKey k,std::string& value) {
            if(k==failed) return false;
            value.assign(k==tooBig ? 100 : k==fits ? 5 : k==larger ? 12 : 10,'x');
            return true;
        },1,1);
        stream.useMemory(memory,[](const std::string& value)->TileMemory::Bytes {return value.size();});
        stream.retarget({a,b,c});
        waitFor([&]{return stream.size()==3;});
        stream.retarget({a});
        memory->observe({tileCenter(a),1,0,.5f},95);
        stream.retarget({a,failed,tooBig,fits});
        waitFor([&]{return stream.get(fits).has_value();});
        const auto full=memory->stats();
        require(full.used==35 && full.parked==20 && !full.evicted && !stream.get(tooBig) &&
                stream.resident(b) && stream.resident(c),
                "Failed and oversized inputs cannot evict useful data; measured headroom is usable");
        stream.retarget({a,fits,larger});
        waitFor([&]{return stream.get(larger).has_value();});
        const auto replaced=memory->stats();
        require(replaced.used==27 && !replaced.parked && replaced.evicted==2 && stream.get(a),
                "Evict only enough whole tiles to admit a larger payload under process memory pressure");
        stream.retarget({a});
        memory->trimInactive();
        require(memory->stats().used==10 && !memory->stats().parked && stream.get(a),
                "Emergency trim leaves active tiles pinned");
    }
    require(!memory->stats().used && !memory->stats().parked,"Stream teardown releases active and parked charges");
}

void destinationPreload() {
    const auto site=tileCenter(c);
    const residency::Destination target(site);
    require(target.heights.size()==2 && target.ground.size()==2 && target.heights.front()==c,
            "Bounded destination set");
    auto area=target;
    const TileStreamPlanner planner;
    area.planArrival(planner,site,5000);
    require(area.heights==planner.streamTiles(site,0) && !area.depths.empty() &&
            area.heights[0]==c && area.heights[1]==target.heights[1],
            "The complete on-ground destination plan starts at departure");
    for(auto dem:planner.visibleTiles(site,0)) {
        const auto keys=TerrainCache::keys(dem);
        require(std::ranges::count(area.heights,dem)==1 && std::ranges::count(area.ground,keys[1])==1 &&
                std::ranges::count(area.ground,keys[2])==1,"Shared landing tiles requested once");
    }
    std::vector<TileKey> order;
    auto memory=std::make_shared<TileMemory>();
    ElevationStream heights([&](TileKey key,auto& out) {
        order.push_back(key);
        const float h=key.zoom==15 ? 325 : 300;
        out.decoded=std::make_shared<TerrainTile>(TerrainTile{key,2,{h,h,h,h}});
        return true;
    },1,1);
    heights.useMemory(memory,residency::cost);
    require(!target.elevation(site,heights),"Missing DEM has no estimate");
    const auto parent=target.heights.back();
    heights.retarget({a,b,parent},{},{parent});
    waitFor([&]{return heights.size()==3;});
    require(target.elevation(site,heights)==300 && order==std::vector{a,b,parent},
            "Visible centre first, shared parent only once");
    heights.retarget({a,b},{},target.heights);
    waitFor([&]{return heights.size()==4;});
    require(target.elevation(site,heights)==325 && heights.collect({a,b}).size()==2 &&
            !heights.get(c,true),"Detail available without publishing remote terrain");
    heights.retarget({},{},target.heights);
    require(heights.size()==2 && heights.deliveredCount()==0,"Keep destination in space mode");
    heights.retarget({c,parent});
    require(heights.collect({c,parent}).size()==2,"Promote without refetching");
    heights.retarget({a,b},{},target.heights);
    heights.retarget({c,parent});
    require(heights.collect({c,parent}).size()==2 && order.size()==4,
            "Returning from preload-only re-delivers a retired slot");

    GroundStream maps([](TileKey key,auto& out) {
        auto tile=std::make_shared<MapTile>();
        tile->key=key;
        out.decoded=tile;
        return true;
    },4,1);
    TileStream<MapData> outlines([](TileKey,MapData&){return false;},1,1);
    auto window=std::make_unique<SkylineWindow>();
    const TileKey shared{13,parent.x+32,parent.y};
    maps.retarget({shared},{},target.ground);
    waitFor([&]{return maps.size()==3;});
    residency::handoff(maps,outlines,{}, {shared},*window,target.ground);
    const auto& slot=footprintSlot(*window,parent);
    require(slot && slot->key==shared,"A remote map cannot overwrite a visible skyline slot");

    std::atomic<int> starts=0;
    std::atomic<bool> retired=false;
    TileStreamService late([&](TileKey key,std::string& value,std::stop_token stop) {
        if(key==a && ++starts==1) {
            for(int i=0;i<1000 && !stop.stop_requested();++i) std::this_thread::sleep_for(1ms);
            retired=true;
            value="stale";
        } else value="new";
        return true;
    },4,2);
    late.retarget({},{},{a});
    waitFor([&]{return starts==1;});
    late.retarget({b},{},{a});
    late.retarget({},{},{b});
    late.retarget({},{},{a});
    waitFor([&]{return retired && late.get(a).has_value();});
    require(starts==2 && late.get(a)=="new","Only the current visit owns a delayed completion");
}

void revisit() {
    auto pool=std::make_shared<TileMemory>();
    std::atomic<int> fetched=0;
    ElevationStream elevations([&](TileKey k,auto& out) {
        ++fetched;
        out.decoded=std::make_shared<TerrainTile>(TerrainTile{k,2,{1,2,3,4}});
        out.online=bytes("png");
        return true;
    },1,1);
    elevations.useMemory(pool,residency::cost);
    elevations.retarget({a,b});
    waitFor([&]{return elevations.size()==2;});
    const auto original=elevations.takeReady(a).value();
    const auto used=pool->stats().used;
    elevations.retarget({});
    std::vector<TileKey> active{c};
    residency::includeFine(active,elevations);
    require(active.size()==3 && active.front()==c && pool->stats().used==used,
            "sample previously visited native DEMs beyond the download ring");
    elevations.retarget(active);
    auto again=elevations.takeReady(a);
    require(again && again->decoded==original.decoded && again->online==original.online,
            "reactivation preserves native measurements and disk cache inputs");
    waitFor([&]{return elevations.size()==3;});
    require(fetched==3 && used==2*residency::cost(original),"charge actual sample and source storage once");

    auto window=std::make_unique<SkylineWindow>();
    std::atomic<int> downloads=0;
    GroundStream maps([&](TileKey key,auto& out) {
        ++downloads;
        auto tile=std::make_shared<MapTile>();
        tile->key=key;
        tile->buildings.resize(40);
        out.decoded=tile;
        return true;
    },1,1);
    TileStream<MapData> outlines([&](TileKey,MapData&) {++downloads; return false;},1,1);
    maps.useMemory(pool,residency::cost);
    outlines.useMemory(pool,residency::cost);
    const auto k=keys[2];
    maps.retarget({k});
    waitFor([&]{return maps.size()==1;});
    const auto full=maps.takeReady(k)->decoded;
    const auto total=pool->stats().used;
    residency::handoff(maps,outlines,{},{},*window);
    require(residency::handoff(maps,outlines,{},{k},*window).empty() && footprintSlot(*window,k)==full,
            "the skyline can reuse complete local footprints after a jump");
    residency::handoff(maps,outlines,{k},{},*window);
    require(!footprintSlot(*window,k) && maps.takeReady(k)->decoded==full && downloads==1 && pool->stats().used==total,
            "the original full map returns to the atlas without copies, thinning or new downloads");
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
    residencyBudget();
    admissionPressure();
    destinationPreload();
    revisit();
    completion();
    lakeRecovery();
    eviction();
    failures();
    recovery();
    weatherRecovery();
    flowRecovery();

    Temporary temp;
    const auto custom = temp.root / "custom cache";
#ifdef _WIN32
    require(_wputenv_s(L"ENGINE_CACHE_DIR", custom.c_str()) == 0, "set cache override");
#else
    require(setenv("ENGINE_CACHE_DIR", custom.c_str(), 1) == 0, "set cache override");
#endif
    require(TerrainCache::directory() == custom, "use exact cache override");
    {
        TerrainCache cache;
        require(cache.enqueue(a, data), "cache write with override");
    }
    require(fs::is_regular_file(custom / "terrain-v1.sqlite"), "write under cache override");
    require(TerrainCache{}.read(keys[0]) == *data[0], "reopen custom cache");
    return 0;
} catch(const std::exception& e) {
    std::cerr<<e.what()<<'\n';
    return 1;
}
