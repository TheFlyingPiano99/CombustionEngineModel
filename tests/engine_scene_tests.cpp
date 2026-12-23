#include "editor/engine_document.hpp"
#include "app/workshop_session.hpp"
#include "render/engine_scene.hpp"
#include "render/pipe_joints.hpp"
#include "world/chart.hpp"
#include <iostream>
#include <future>

namespace {
    constexpr float u = test_stand::unitsPerMeter;

    void require(bool condition, const char* message) {
        if (!condition) throw std::runtime_error(message);
    }

    // Look for a continuous shaft wall in the opaque hub geometry. The case,
    // a cap at either end or the X-ray selection highlight must not count.
    bool hasShaft(const EngineScene& scene, const ShaftLayout<float>& shaft) {
        const auto& mesh = scene.getPropellerVertices();
        const float start = std::min(shaft.from_m[0], shaft.to_m[0]);
        const float end = std::max(shaft.from_m[0], shaft.to_m[0]);
        for (std::size_t i = 0; i < scene.getHubVertexCount(); i += 3) {
            float lo = end, hi = start;
            bool wall = true;
            for (int j = 0; j < 3; ++j) {
                const auto p = mesh[i+j].position;
                lo = std::min(lo, p.x / u);
                hi = std::max(hi, p.x / u);
                wall &= std::abs(std::hypot(p.y, p.z) / u - shaft.radius_m) < 1e-5f;
            }
            if (wall && lo <= start + 1e-5f && hi >= end - 1e-5f) return true;
        }
        return false;
    }

    void checkStand(const EngineLayout<float>& layout, bool radial) {
        const auto mount = test_stand::radialMount(layout);
        require(bool(mount) == radial, "Wrong stand adapter for cylinder layout");
        if (!mount) return;
        require(shellContains(layout.shell, {mount->rearX_m, 0, mount->caseRadius_m}, 1e-5f),
                "Rear adapter must meet the crankcase");
        for (const auto& c : layout.cylinders) {
            require(mount->rearX_m < c.axialPosition_m - .5f*c.bore_m, "Ring overlaps a cylinder");
            require(mount->clearance_m > -c.point(c.headDistance_m())[2] + c.bore_m,
                    "Beam must clear the lower heads");
        }
    }
}

int main(int argc, char** argv) try {
    require(argc == 2, "Expected engine directory");
    world::PlanetWorld planet;
    {
        using namespace std::chrono;
        const auto epoch=world::skyAt({0,79.53938163,0},sys_days{year{2000}/1/1}+hours{12});
        require(epoch.equatorX[2]>.999999 && epoch.equatorY[0]>.999999 && epoch.pole[1]>.999999,
                "J2000 meridian must put RA 0 overhead, increasing RA to the east");
        // JPL Horizons, airless topocentric observation in Budapest, UTC.
        const auto sky=world::skyAt({47.4318,19.0686,0},sys_days{year{2026}/12/22}+hours{22});
        constexpr double deg=180/std::numbers::pi;
        require(std::abs(std::atan2(sky.moon[0],sky.moon[1])*deg+360-199.312589)<.2 &&
                std::abs(std::asin(sky.moon[2])*deg-68.564611)<.1 &&
                std::abs(sky.angularRadius*7200*deg-2031.600)<4 &&
                std::abs(sky.illuminated-.9782378)<.004 && sky.sun.up<0,
                "Lunar position, diameter and phase must track Horizons");
        const auto crescent=world::skyAt({-33.8688,151.2093,0},sys_days{year{2026}/6/18}+hours{10});
        require(std::abs(std::atan2(crescent.moon[0],crescent.moon[1])*deg+360-295.438085)<.15 &&
                std::abs(std::asin(crescent.moon[2])*deg-3.143224)<.1 &&
                std::abs(crescent.angularRadius*7200*deg-1951.507)<4 &&
                std::abs(crescent.illuminated-.1481442)<.004 && crescent.pole[2]<0,
                "Southern sky must match Horizons near the Sydney horizon including lunar parallax");
    }
    require(std::abs(planet.location().latitude_deg - 47.4318) < 1e-9,
            "The default workshop must be at the Budapest Danube shipyard");
    const auto weather = world::parseOpenMeteo(
        R"({"utc_offset_seconds":7200,"current_units":{"temperature_2m":"C","surface_pressure":"hPa","cloud_cover":"%"},
           "current":{"temperature_2m":18.5,"relative_humidity_2m":71,"surface_pressure":1012.4,
           "wind_speed_10m":5,"wind_direction_10m":90,"cloud_cover":62,"precipitation":1.2,
           "cloud_cover_low":10,"cloud_cover_mid":23,"cloud_cover_high":55,"dew_point_2m":12,
           "snowfall":0,"weather_code":61}})", 1234.0);
    {
        using namespace std::chrono;
        const auto day=sys_days{year{2026}/12/22};
        const auto rooms=[&](int utc,double sun=-.1,float cover=0) {
            return world::roomLighting(day+hours{utc},19,weather.utcOffsetSeconds,sun,cover);
        };
        require(rooms(4).hour==6 && rooms(4).darkness==1 && rooms(18).evening==1 &&
                rooms(18).darkness==1,"Room schedules use the observer's civil time");
        require(rooms(21).darkness==0 && rooms(0).darkness==0 && rooms(10,-.1,1).darkness==0 &&
                rooms(16,.25).darkness==0 && rooms(16,.25,1).darkness>0 &&
                world::roomLighting(day+hours{2},-90,{},-.2,0).hour==20,
                "Only dim mornings and evenings, with longitude fallback, allow window lights");
    }
    require(weather.lowCover==.10f && weather.midCover==.23f && weather.highCover==.55f && weather.dewPoint_C==12,
            "Cloud decks must be read independently");
    const auto clear = world::parseOpenMeteo(R"({"current":{"temperature_2m":10,"relative_humidity_2m":65,
        "surface_pressure":1010,"wind_speed_10m":1,"wind_direction_10m":0,"cloud_cover":0,"cloud_cover_low":99}})");
    require(clear.valid && clear.lowCover+clear.midCover+clear.highCover==0, "Clear sky must suppress all cloud layers");
    {
        using namespace std::chrono_literals;
        std::promise<std::string> moved;
        auto url=moved.get_future();
        world::WeatherService service;
        service.start(planet.location(),[&](const std::string& request,std::string& body) {
            if (request!=world::weatherUrl(planet.location())) moved.set_value(request);
            body=R"({"current":{"temperature_2m":10,"relative_humidity_2m":65,"surface_pressure":1010,
                "wind_speed_10m":1,"wind_direction_10m":0,"cloud_cover":0}})";
            return true;
        });
        const auto deadline=std::chrono::steady_clock::now()+2s;
        while (service.status()!="LIVE WEATHER" && std::chrono::steady_clock::now()<deadline)
            std::this_thread::sleep_for(1ms);
        auto next=planet.location();
        next.height_m=3000;
        service.follow(next);
        next.latitude_deg+=.04;
        next.height_m=0;
        service.follow(next);
        require(url.wait_for(2s)==std::future_status::ready && url.get()==world::weatherUrl(next),
                "Weather must follow horizontal travel, not climbing");
        require(service.sample().valid,"Keep the last reading through a travel refresh");
    }
    auto west=planet.location();
    west.longitude_deg-=.01;
    auto home=world::nearestWorkshop(west);
    require(home.index==0 && home.distance_m>740 && home.distance_m<770
            && std::abs(home.radians-std::numbers::pi/2)<.001, "Hangar should be east of the camera");
    require(weather.valid && std::abs(weather.temperature_C - 18.5f) < 1e-4f,
            "Weather JSON temperature must be parsed");
    require(!world::parseOpenMeteo(R"({"error":true})").valid &&
            !world::parseOpenMeteo(R"({"current":{"temperature_2m":null}})").valid,
            "Missing weather must not be presented as a live reading");
    require(std::abs(weather.relativeHumidity - .71f) < 1e-4f
                && std::abs(weather.pressure_kPa - 101.24f) < 1e-3f,
            "Weather humidity and pressure must use simulation units");
    require(weather.windEast_m_s < -4.99f && std::abs(weather.windNorth_m_s) < 1e-4f,
            "Meteorological wind direction must become an ENU wind-to vector");
    require(std::abs(weather.cloudCover - .62f) < 1e-4f && weather.precipitation_mm_h > 1.19f,
            "Cloud and precipitation fields must be retained");
    require(std::abs(world::terrariumElevation(128, 0, 0) + 0.0f) < 1e-4f,
            "Terrarium RGB elevation decoding must preserve the zero datum");
    {
        const auto empty=world::terrariumElevation(0,0,0);
        const auto transparent=world::terrariumElevation(128,4,0,0);
        require(!std::isfinite(empty) && !std::isfinite(transparent) &&
                !std::isfinite(world::terrariumElevation(255,255,255)),
                "Empty, transparent and impossible elevation pixels are not ground");
        world::TerrainTile partial{{},2,{empty,transparent,1200,1600}};
        require(std::abs(partial.sample(.25,.5)-1300)<.01 && !std::isfinite(partial.sample(.5,0)),
                "Renormalize valid DEM weights and leave empty footprints for the parent");
        partial.elevation_m={-430,-430,-430,-430};
        require(partial.sample(.5,.5)==-430,"Below-sea-level dry terrain must survive");
        partial.elevation_m={-5800,-5800,-5800,-5800};
        require(partial.sample(.5,.5)==0,"Do not draw the abyss while waiting for ocean coverage");
        require(partial.seabed(.5,.5)==-5800,"Seafloor must remain available to bathymetry");
        world::DepthTile depth;
        depth.key={10,512,512};
        depth.bed=partial;
        require(depth.readLakes(R"({"features":[{"attributes":{"Depth_avg":3.3},"geometry":{"rings":[[[0,0],[2000,0],[2000,-2000],[0,-2000],[0,0]]]}}]})")
                && std::abs(depth.sample(.01f,.01f,false)-3.3f)<.1f &&
                depth.sample(.2f,.2f,false)==0 && depth.sample(.01f,.01f,true)==5800,
                "Clip lake depths to the right water body; never apply negative land heights as inland depth");
        require(!depth.readLakes(R"({"features":[{"attributes":{"Depth_avg":7},"geometry":{"rings":[[[0,0]})"),
                "Reject truncated lake polygons");
    }
    const auto localTiles = world::TileStreamPlanner{}.visibleTiles(planet.location(), 0);
    require(localTiles.size() == 9 && localTiles.front() == world::tileFor(planet.location(), 15),
            "Local terrain must preload only the centred 3x3 bubble");
    const auto globalTiles = world::TileStreamPlanner{}.visibleTiles(planet.location(), 10'000'000);
    require(globalTiles.size() == 1 && globalTiles.front().zoom == 3,
            "Planet view must retain only one coarse tile instead of downloading the whole globe");
    const auto budapestTile = world::tileFor(planet.location(), 15);
    const auto window = world::TileStreamPlanner{}.streamTiles(planet.location(), 0);
    std::array<bool,std::tuple_size_v<world::MapWindow>> seen{};
    for (auto k:window) if (k.zoom==13) {
        require(!seen[world::MapTile::slot(k)], "No alias in the cover atlas");
        seen[world::MapTile::slot(k)]=true;
    }
    const world::Geodetic balaton{46.97,17.93,0};
    for (const auto location:{planet.location(),balaton,world::Geodetic{0,179.9999,0},world::Geodetic{0,-179.9999,0}}) {
        const auto keys=world::TileStreamPlanner{}.streamTiles(location,0);
        const auto center=world::tileFor(location,15);
        const int side=world::tileSide(15);
        require(keys.size()<=world::StreamPolicy{}.maxVisibleTiles && keys[1]==world::tileFor(location,13),
                "Keep the fine window bounded and prioritize the central parent");
        std::array<bool,std::tuple_size_v<world::HorizonWindow>> masks{};
        for(auto key:keys) if(key.zoom==11) {
            require(!masks[world::horizonSlot(key)],"Horizon masks must not overwrite one another");
            masks[world::horizonSlot(key)]=true;
        }
        for(int dy=-24;dy<=24;++dy) for(int dx=-24;dx<=24;++dx) {
            if(dx*dx+dy*dy>24*24) continue;
            const world::TileKey k{11,((center.x+dx+side)%side)/16,(center.y+dy)/16};
            require(std::ranges::find(keys,k)!=keys.end(),"Cover the doubled horizon across the date line");
        }
        require(std::ranges::find(keys,world::TileKey{13,center.x/4,(center.y+20)/4})==keys.end(),
                "The opposite bank should not request z13 ground detail");
        for(int dy=-12;dy<=12;++dy) for(int dx=-12;dx<=12;++dx) {
            if(dx*dx+dy*dy>12*12) continue;
            const world::TileKey k{13,((center.x+dx+side)%side)/4,(center.y+dy)/4};
            require(std::ranges::find(keys,k)!=keys.end(),"Stream through the fade band across the date line");
        }
    }
    {
        // Tiny MVT fixture with a square in the middle half of each axis.
        auto field=[](char tag,std::string bytes) { return std::string{tag,char(bytes.size())}+bytes; };
        auto polygon=field(34,std::string{9,8,8,26,16,0,0,16,15,0,15});
        auto layer=[&](std::string name) {
            return field(26,field(10,name)+field(18,std::string{24,3}+polygon)+std::string{40,16,120,2});
        };
        auto payload=layer("building")+layer("water")+layer("park");
        const auto mask=world::decodeHorizon(world::tileFor(balaton,11),payload);
        require(mask && mask->cover[256*512+256]==255 && mask->cover.front()==0 &&
                mask->buildings.empty() && mask->transport.empty() && mask->surface.empty(),
                "Distant water must not load a second set of ground objects or detailed surface");
        const auto tile=world::decodeMap(window[1],payload);
        require(tile && tile->buildings.size()==1 && tile->buildings.front().u==.5f
                && tile->cover[256*512+256]==world::MapTile::water && tile->cover.front()==world::MapTile::land,
                "Vector tiles decode footprints and water with priority over park");
        payload.pop_back();
        require(!world::decodeMap(window[1],payload),"Truncated vector tiles must not reach renderer");
        auto line=[&](std::string kind,std::string structure) {
            auto feature=field(18,std::string{0,0,1,1})+std::string{24,2}
                        +field(34,std::string{9,8,16,10,16,0});
            return field(26,field(10,"transportation")+field(18,feature)+field(26,"class")+field(26,"brunnel")
                       +field(34,field(10,kind))+field(34,field(10,structure))+std::string{40,16,120,2});
        };
        auto routes=world::decodeMap(window[1],line("primary","bridge")+line("rail","")
                             +line("minor","tunnel")+line("ferry",""));
        {
            auto air=[&](std::string kind,std::string ref,bool area=false) {
                auto geometry=area ? polygon : field(34,std::string{9,28,16,10,23,0});
                auto feature=field(18,std::string{0,0,1,1})+std::string{24,char(area?3:2)}+geometry;
                return field(26,field(10,"aeroway")+field(18,feature)+field(26,"class")+field(26,"ref")
                    +field(34,field(10,kind))+field(34,field(10,ref))+std::string{40,16});
            };
            const auto flight=air("runway","09L/27R")+air("taxiway","A2")+air("apron","P1",true);
            auto fieldTile=world::decodeMap(window[1],flight+layer("water"));
            require(fieldTile && fieldTile->runwaySegments==1 && fieldTile->taxiSegments==1 &&
                    !fieldTile->roads && fieldTile->crossings.empty(),"Aeroways never become roads or bridges");
            auto& data=fieldTile->transport;
            auto bin=data.at(64*128+64);
            auto strip=data.at(bin>>8);
            require((bin&255)==2 && data.at(strip+3)==world::aviation::inscription("27R") &&
                    data.at(strip+4)==world::aviation::inscription("09L") &&
                    data.at(data.at((bin>>8)+1)+3)==world::aviation::inscription("A2") &&
                    (data.at(data.at(16385)+256*32+16)&3)==1,
                    "Runway numbers must follow approach direction, with taxi references and apron mask");
            auto chart=world::chart::decode(flight);
            require(chart && chart->features.size()==3 && chart->features.back().name=="09L/27R",
                    "Airport geometry and references must appear on the navigation map");
            const world::aviation::Catalog catalog(
                R"(1,2,"LHBP",12162,148,"CON",1,0,"13L",47.4454,19.2575,495,132,100,"31R",47.423,19.2939,417,312,)");
            world::aviation::Paint paint;
            world::TileKey k{13,4534,2866};
            catalog.match(k,887.f/8,1709.f/8,3565.f/8,4160.f/8,world::mvt::Routes(k).metersPerPixel,paint);
            require(paint.surveyed && paint.lighted && paint.width==45 && paint.first==world::aviation::designation("13L") &&
                    paint.toEnd>3500 && paint.fromStart<0,"Clipped Budapest runway retains its distant threshold");
            // Model a curved, width-tagged taxiway and a missing runway
            // centreline over two adjacent Budapest airport tiles.
            const auto turn=field(18,std::string{0,0,1,1,2,2})+std::string{24,2}
                           +field(34,std::string{9,4,4,26,8,0,6,6,0,8});
            const auto taxi=field(26,field(10,"aeroway")+field(18,turn)+field(26,"class")+field(26,"ref")
                +field(26,"width")+field(34,field(10,"taxiway"))+field(34,field(10,"A1"))
                +field(34,field(10,"23 m"))+std::string{40,16});
            world::MapWindow detail{};
            world::AirportAtlas atlas;
            for(int y:{5732,5733}) {
                world::TileKey child{14,9068,y};
                auto fine=world::decodeMap(child,taxi+air("apron","A",true)+layer("building")
                                           +line("primary",""),true,&catalog);
                require(fine && fine->taxiSegments==3 && fine->runwaySegments==1 &&
                        fine->matchedRunways==1 && fine->roads==0 && fine->buildings.size()==1 &&
                        fine->cover.empty(),"Fine tiles keep airport paths and buildings without duplicating roads");
                const auto& records=fine->transport;
                const auto s=world::mvt::Routes::header;
                require((records.at(s+2)&255)==23 && records.at(s+3)==world::aviation::inscription("A1") &&
                        records.at(s+1)==records.at(s+7) && records.at(s+8)==records.at(s+14),
                        "Taxiway segments must follow each bend at the tagged width");
                const auto r=s+3*7;
                require(records.at(r+3)==world::aviation::designation("13L") &&
                        records.at(r+4)==world::aviation::designation("31R") &&
                        (y==5732 ? std::bit_cast<float>(records.at(r+5))<0 :
                                   std::bit_cast<float>(records.at(r+5))>100),
                        "Catalog runway retains its displaced threshold across the seam");
                detail[world::MapTile::slot(child)]=fine;
            }
            atlas.select(detail);
            for(int y:{5732,5733}) {
                const auto entry=atlas.directory[(y&31)*32+(9068&31)];
                require((entry&31)==25 && atlas.tiles.at(entry>>5)->key.y==y,
                        "Fine atlas replaces only available apron, taxi and runway layers");
            }
            atlas.select({});
            require(std::ranges::all_of(atlas.directory,[](auto x){return x==0;}),
                    "Eviction must restore the generalized airport layout");
        }
        require(routes && routes->roads==1 && routes->rails==1 && routes->nearRoute(256,256)
                && !routes->nearRoute(0,0),"Map routes must index roads and rail but exclude tunnels and ferries");
        const auto& data=routes->transport;
        auto bin=data.at(64*128+64);
        require((bin&255)==2 && data.at(data.at(bin>>8)+2)==(512|9)
                && data.at(data.at((bin>>8)+1)+2)==(256|4),"GPU route layout must retain bridge and rail attributes");
        auto river=world::decodeMap(window[1],line("primary","bridge")+line("rail","")+layer("water"));
        require(river && river->crossings.size()==2 && river->crossings[0].tagged &&
                river->crossings[1].rail && !river->crossings[1].tagged,
                "Both tagged and inferred water crossings must survive reversed layer order");
        require(river->wetness(127.75f,256)<.5f && river->wetness(128.25f,256)>.5f &&
                std::abs(river->wetness(128,256)-.5f)<.001f,"Shore should interpolate at the vector boundary");
        auto house=[&](std::string key,std::string val) {
            return world::decodeMap(window[1],field(26,field(10,"building")+
                field(18,field(18,std::string{0,0})+std::string{24,3}+polygon)+field(26,key)+
                field(34,field(10,val))+std::string{40,16,120,2}));
        };
        require(house("render_height","27")->buildings.at(0).height==27 &&
                house("height","18 m")->buildings.at(0).height==18 &&
                std::abs(house("building:levels","4")->buildings.at(0).height-12.4f)<.01f,
                "Map heights and level estimates are metres");
        auto tower=house("height","300 ft")->buildings.at(0);
        tower.length=.04f;
        tower.width=.02f;
        require(tower.skyscraper(1000) && !tower.skyscraper(1500),
                "Use the full mapped footprint in metres, not its half extent or the narrow axis alone");
        std::swap(tower.length,tower.width);
        require(tower.skyscraper(1000) && !tower.skyscraper(1500),"Tower detection must be rotation independent");
        tower.bottom=70;
        require(!tower.skyscraper(1000),"A short rooftop part is not another skyscraper");
        tower={.5f,.5f,.002f,.002f,0,14};
        require(!tower.skyscraper(1000),"A tiny footprint must not turn a shed into a tower");
    }
    require(world::tileCenter(budapestTile).valid(), "A streamed tile must have a valid globe centre");
    for (std::size_t i = 0; i < world::workshopLocations.size(); ++i) {
        planet.teleportTo(i);
        require(world::nearestWorkshop(planet.location()).index==i,"Bearing must choose the nearest hangar globally");
        require(planet.workshopIndex() == i && planet.location().valid(),
                "Workshop teleport must preserve a valid WGS-84 location");
        const auto local = planet.localFrame().toLocal(world::LocalFrame::toEcef(planet.location()));
        require(std::hypot(local.east_m, local.north_m, local.up_m) < 0.01f,
                "The local frame must keep its origin numerically stable");
    }
    const auto farAway = world::LocalFrame::toEcef(world::Geodetic{-33.8688, 151.2093, 0});
    require(planet.rebaseIfNeeded(farAway, 2048), "Long-distance travel must rebase the floating origin");
    require(std::hypot(planet.floatingOrigin().frame().toLocal(farAway).east_m,
                       planet.floatingOrigin().frame().toLocal(farAway).north_m,
                       planet.floatingOrigin().frame().toLocal(farAway).up_m) < 0.01f,
            "Rebasing must keep the active camera near the float origin");
    PipeRoute<float> a{PipeRole::oil,{},{{0,0,0},{.1f,0,0}},.01f};
    PipeRoute<float> b{PipeRole::oil,{},{{.1f,0,0},{.1f,.1f,0}},.01f};
    PipeRoute<float> elbow{PipeRole::oil,{},{{.08f,0,0},{.1f,0,0},{.1f,.02f,0}},.01f};
    pipe_mesh::seat(a,elbow);
    pipe_mesh::seat(b,elbow);
    require(a.path_m.back()[0]>.08f && a.path_m.back()[0]<.09f &&
            b.path_m.front()[1]>.01f && b.path_m.front()[1]<.02f,"Elbow must replace both square ends");
    auto scene = std::make_unique<EngineScene>();
    scene->boat.install(std::filesystem::path(argv[1]) / "canal-launch.xml");
    {
        const auto dir=std::filesystem::path(argv[1]);
        const auto launch=dir/"canal-launch.xml";
        const auto homeBoat=scene->boat.layout;
        scene->fishing.caught=42;
        scene->placeEngineer({-3,2},1.5f);
        const auto makeStand=[&](std::size_t site) {
            const auto index=workshops::defaultEngine(0,site);
            auto stand=std::make_unique<workshops::Stand>(index,engine_document::loadStock(dir,index),
                                                         workshops::Radio::preset(site));
            stand->engine=stand->profile.assemble(stand->profile.design);
            return stand;
        };
        auto active=makeStand(0);
        active->engine.setThrottle(.37f);
        active->radio.powered=true;
        const auto homeLayout=active->engine.getEngineLayout();
        for (std::size_t i=1;i<world::workshopLocations.size();++i) {
            auto next=makeStand(i);
            scene->teleportWorkshop(i,launch);
            std::swap(*active,*next);
            require(active->engineIndex==i && active->engine.getEngineLayout()!=homeLayout &&
                    !active->radio.powered && active->radio.tuning!=next->radio.tuning,
                    "Each workshop must have an independent receiver and engine");
            require(scene->boat.layout && scene->boat.layout!=homeBoat && scene->fishing.caught==0 &&
                    std::abs(scene->locationAt({}).longitude_deg-world::workshopLocation(i).coordinate.longitude_deg)<1e-6,
                    "Launch and fishing state must belong to this particular shore");
            scene->fishing.caught=int(i);
            scene->placeEngineer({float(i),0},0);
            scene->boat.time=float(i);
            scene->teleportWorkshop(0,launch);
            std::swap(*active,*next);
            require(active->engine.getEngineLayout()==homeLayout && std::abs(active->engine.getThrottle()-.37f)<1e-5 &&
                    active->radio.powered && scene->boat.layout==homeBoat && scene->fishing.caught==42 &&
                    scene->getEngineerFeet_m()[0]==-3,
                    "Returning must restore the exact engine, tuning and boat");
        }
        scene->teleportWorkshop(3,launch);
        require(scene->boat.time==3 && scene->fishing.caught==3 && scene->getEngineerFeet_m()[0]==3,
                "Revisiting a foreign berth restores its launch and workshop equipment");
        scene->teleportWorkshop(0,launch);
    }
    scene->setEngineerEnabled(false);
    scene->setSmokeLines(false);
    scene->setWing(false);
    for (auto name : engine_document::stockNames) {
        std::cout << name << std::endl;
        const auto doc = engine_document::load<float>(std::filesystem::path(argv[1]) / (std::string(name) + ".xml"));
        auto engine = doc.assemble(doc.design);
        auto state = engine.getEngineSceneState(doc.exhaustPipes, doc.tailpipes, true);
        state.model = doc.model;
        const auto& layout = *state.layout;
        const auto shaft = std::ranges::find(layout.shafts, ShaftRole::propeller, &ShaftLayout<float>::role);
        require(shaft != layout.shafts.end(), "Missing stock output shaft");
        checkStand(layout, name == "continental-r975-c4");

        state.propellerAngle_rad = 1.2f;
        const Vector3 hub{state.propellerHubX_m * u, 0, 0};
        const auto mount = doc.propeller.hubGeometry();
        if (name == "continental-r975-c4") {
            // The direct-drive hub sits just beyond the tapered nose, not at the V12 stand datum.
            float nose = 0;
            for (const auto& part : layout.shell)
                nose = std::max({nose, part.a_m[0], part.b_m[0]});
            const float gap = state.propellerHubX_m - mount.rear * state.propellerDiameter_m * .5f - nose;
            require(gap > 0 && gap < .06f, "Radial hub must clear the nose without a long extension");
        }
        require(shaft->to_m[0] >= state.propellerHubX_m - mount.rear * state.propellerDiameter_m * .5f,
                "Stock shaft must reach the hub back plate");
        require(Vector3Distance(Vector3Transform(hub, scene->getPropellerTransform(state)), hub) < 1e-5f,
                "The shutter must place the hub on the output axis, even above a lowered crank");
        state.block.orientation_rad = {.004f, -.002f, .001f};
        state.block.position_m = {.001f, 0, -.002f};
        for (bool xray : {false, true}) {
            scene->setXRay(xray);
            scene->build(state);
            if (name == "v8" && !xray) {
                const auto eye = Vector3Scale({-3.5f,1,.6f}, u);
                const auto pick = [&](Vector3 offset) {
                    const auto point = Vector3Add(scene->boatPosition(), Vector3Scale(offset, u));
                    return scene->pickBoat(eye, Vector3Normalize(Vector3Subtract(point, eye))).has_value();
                };
                require(pick({0,0,.30f}), "Clicking the visible hull should board the launch");
                require(pick({0,.6f,1.8f}), "Clicking the striped canopy should board the launch");
                require(!pick({0,-1.45f,1.6f}), "Empty space above the stern must not board the launch");
                scene->selectScenery(eye,{});
                require(scene->instances()[EngineScene::detailedHouse].empty() &&
                        scene->getGlassVertexStart()==scene->getSortedGlassStart() &&
                        !scene->rainSurfaceAt(40,0).water,
                        "No artificial wharf or canal while waiting for the map");
                const auto nearCount=scene->getMeshVertexCount();
                const Vector3 above{0,0,500*u};
                scene->setObserver(above);
                scene->build(state);
                scene->selectScenery(above,{});
                require(scene->instances()[EngineScene::roofHouse].size()==1 &&
                        scene->getMeshVertexCount()<nearCount && scene->getPropellerVertices().empty(),
                        "Distant workshop must use an instance instead of the interactive interior");
                scene->setObserver({});
                scene->build(state);
                const world::TileStreamPlanner planner;
                const auto dock = planner.streamTiles(scene->getGlobalLocation(), 0);
                scene->evictTerrainTiles(dock);
                require(scene->fadeStart()>8100*u && scene->fadeStart()<8400*u &&
                        std::abs(scene->loadRadius()-1.2f*scene->fadeStart())<.01f*u,
                        "Budapest must retain double the full view before the fade band");
                auto shore=std::make_shared<world::MapTile>();
                shore->key=dock[1];
                world::MapWindow harbor{};
                harbor[world::MapTile::slot(shore->key)]=shore;
                scene->setMapWindow(harbor);
                scene->build(state);
                scene->selectScenery({},{});
                require(!scene->rainSurfaceAt(28,0).water && !scene->rainSurfaceAt(65,0).water,
                        "A dry map must not be overwritten with a rectangular launch basin");
                auto river=std::make_shared<world::MapTile>();
                river->key=dock[1];
                const auto bank=world::tileUv(river->key,scene->locationAt({18*u,0,0}));
                for(int y=0;y<512;++y) for(int x=int(bank[0]*512);x<512;++x)
                    river->cover[y*512+x]=world::MapTile::water;
                harbor[world::MapTile::slot(river->key)]=river;
                scene->setMapWindow(harbor);
                scene->build(state);
                require(!scene->terrainVertices().empty() && !scene->terrainCalibrated() &&
                        scene->rainSurfaceAt(28,0).water && scene->rainSurfaceAt(120,0).water &&
                        !scene->rainSurfaceAt(-35,0).water,"Mapped water must extend through the former wharf");
                scene->setTerrainTile({dock.front(),2,{-32768,-9999,world::missingElevation,32767}});
                scene->build(state);
                require(!scene->terrainCalibrated() && std::isfinite(scene->terrainHeightAt({})),
                        "A missing dock measurement must not poison the reference height");
                scene->setTerrainTile({dock.front(), 2, {100,100,100,100}});
                scene->build(state);
                // The dock is still inside the coarse mesh after the
                // flight, but its surveyed tile will have been evicted.
                const auto base=scene->terrainHeightAt({});
                scene->boat.board();
                scene->boat.x=120;
                scene->boat.y=210;
                scene->boat.speed=2;
                scene->advanceLaunch(.04f,{});
                const auto& sailing=scene->build(state);
                auto wake=sailing.begin()+scene->getGlassVertexStart();
                auto wakeEnd=sailing.begin()+scene->getSortedGlassStart();
                require(scene->boat.x>120 && scene->boat.y>210 && !scene->waitingForWater() &&
                        wake<wakeEnd && std::all_of(wake,wakeEnd,[&](auto& v){
                            return v.material.w==-5 && Vector3Distance(v.position,scene->boatPosition())<12*u;
                        }),"Open river travel and wake must not hit the old canal limits");
                harbor[world::MapTile::slot(shore->key)]=shore;
                scene->setMapWindow(harbor);
                const auto stop=scene->boat.y;
                scene->advanceLaunch(.04f,{});
                require(scene->boat.y==stop && !scene->waitingForWater(),"Mapped land blocks the hull");
                scene->setMapWindow({});
                scene->advanceLaunch(.04f,{});
                require(scene->boat.y==stop && scene->waitingForWater(),"Wait for unloaded shoreline data");
                Vector3 detached=scene->boatPosition();
                scene->boat.speed=2;
                scene->observeLaunch(.04f,detached);
                require(scene->boat.aboard && scene->boat.y==stop && scene->boat.speed==2,
                        "A detached camera without shoreline coverage must leave the launch in place");
                {
                    // Power across a z13 boundary with the bow in the
                    // neighbouring tile and the stern still in the first.
                    auto next=std::make_shared<world::MapTile>();
                    next->key=river->key;
                    ++next->key.x;
                    std::ranges::fill(next->cover,world::MapTile::water);
                    world::MapWindow crossing{};
                    crossing[world::MapTile::slot(river->key)]=river;
                    crossing[world::MapTile::slot(next->key)]=next;
                    scene->setMapWindow(crossing);
                    const auto seam=scene->terrainFrame().toLocal(world::tileCoordinate(next->key,0,.5));
                    scene->boat.x=seam.east_m-18.08f;
                    scene->boat.y=seam.north_m;
                    scene->boat.heading=0;
                    scene->boat.speed=2;
                    scene->advanceLaunch(.08f,{.throttle=1,.pull=true,.paddle=true});
                    require(!scene->waitingForWater() && scene->boat.x>seam.east_m-18 &&
                            world::tileFor(scene->locationAt(scene->boatPosition()),13)==next->key,
                            "Tile boundaries must not act like walls across connected water");
                    scene->boat.heading=1.04719755f;
                }
                // Double the old flight and stay inside one fine tile so
                // the height sample doesn't interpolate its unloaded neighbour.
                constexpr float east=13000, north=8400;
                const Vector3 flight{east*u, north*u, 150*u};
                const auto moved = planner.streamTiles(scene->locationAt(flight), 0);
                require(moved.size() <= planner.settings().maxVisibleTiles && std::ranges::find(moved, dock.front()) == moved.end(),
                        "A long flight should replace the original window");
                scene->evictTerrainTiles(moved);
                require(scene->terrainTileCount() == 0 && scene->terrainCalibrated(),
                        "Evict the dock tile without losing its datum");
                scene->setTerrainTile({moved[1], 2, {130,130,130,130}});
                auto channel=std::make_shared<world::MapTile>();
                channel->key=moved[1];
                std::ranges::fill(channel->cover,world::MapTile::water);
                world::MapWindow openWater{};
                openWater[world::MapTile::slot(channel->key)]=channel;
                scene->setMapWindow(openWater);
                scene->setObserver(flight);
                scene->boat.x=east-18;
                scene->boat.y=north;
                scene->boat.speed=2;
                scene->advanceLaunch(.04f,{});
                scene->build(state);
                require(!scene->workshopVisible() && scene->boat.y>north &&
                        scene->getSortedGlassStart()>scene->getGlassVertexStart() &&
                        std::abs(scene->boatPosition().z-scene->terrainHeightAt(flight))<u,
                        "A distant launch rides the new water level with its wake after dock eviction");
                {
                    scene->boat.x=24000;
                    scene->boat.y=0;
                    const auto destination=scene->locationAt(scene->boatPosition());
                    auto sea=std::make_shared<world::MapTile>();
                    sea->key=world::tileFor(destination,13);
                    std::ranges::fill(sea->cover,world::MapTile::water);
                    sea->ocean.resize(sea->cover.size(),true);
                    world::MapWindow ocean{};
                    ocean[world::MapTile::slot(sea->key)]=sea;
                    scene->setMapWindow(ocean);
                    auto data=std::make_shared<world::DepthTile>();
                    data->key=world::DepthTile::parent(sea->key);
                    data->bed={data->key,2,{-2300,-2300,-2300,-2300}};
                    world::DepthWindow depths{};
                    depths[world::DepthTile::slot(data->key)]=data;
                    scene->setDepthWindow(depths);
                    detached=Vector3Add(scene->boatPosition(),{120*u,-70*u,80*u});
                    const auto cameraGeo=scene->locationAt(detached);
                    const auto throttle=scene->boat.throttle;
                    scene->observeLaunch(.04f,detached);
                    require(scene->boat.aboard && scene->boat.throttle==throttle &&
                            world::bearingTo(cameraGeo,scene->locationAt(detached)).distance_m<.05,
                            "Keep the camera stationary and the helm attached across a sailing rebase");
                    const auto after=scene->locationAt(scene->boatPosition());
                    require(scene->offshoreFrame() && !scene->waitingForWater() && scene->boat.y>0 &&
                            world::bearingTo(destination,after).distance_m<.5 &&
                            scene->berthBearing().distance_m>23000 && scene->boatDepth().meters>2299,
                            "Rebase at sea without losing position, bathymetry or bearing home");
                    auto home=scene->terrainFrame().toLocal(scene->getGlobalLocation());
                    scene->boat.x=home.east_m-18+28;
                    scene->boat.y=home.north_m;
                    scene->setMapWindow(harbor);
                    scene->advanceLaunch(0,{});
                    require(!scene->offshoreFrame() && scene->boat.nearDock(),"Rejoin the actual berth on return");
                    scene->setDepthWindow({});
                }
                scene->boat.x=workshop::FishingBoat::dockX;
                scene->boat.y=0;
                scene->boat.dock();
                scene->setObserver(flight);
                scene->setMapWindow({});
                scene->build(state);
                require(std::abs(scene->terrainHeightAt(flight) - base - 30*u) < .02f,
                        "Parent terrain should cover the flight before detail arrives");
                // A missing neighbour on a high plateau must not become a
                // vertical drop to the distant workshop's elevation.
                const Vector3 gap=Vector3Add(flight,{4500*u,0,0});
                require(std::abs(scene->terrainHeightAt(gap)-base-30*u)<.02f,
                        "A pending tile should continue the surrounding plateau");
                const auto gapKey=world::tileFor(scene->locationAt(gap),13);
                scene->setTerrainTile({gapKey,2,{1850,1850,1850,1850}});
                scene->build(state);
                require(std::abs(scene->terrainHeightAt(gap)-base-1750*u)<.02f &&
                        std::ranges::all_of(scene->terrainVertices(),[&](const auto& v){
                            return v.position.z>=base+29.9f*u && v.position.z<=base+1750.1f*u;
                        }),"Delayed real heights replace estimates without dropping unmeasured vertices to zero");
                scene->setTerrainTile({moved.front(),2,{-32768,-32768,-32768,-32768}});
                scene->build(state);
                require(std::abs(scene->terrainHeightAt(flight)-base-30*u)<.02f,
                        "A void detail tile must not punch a pit through its parent");
                scene->setTerrainTile({moved.front(),2,{-390,-390,-390,-390}});
                scene->build(state);
                require(std::abs(scene->terrainHeightAt(flight)-base-30*u)<.02f,
                        "A delayed water mask must not expose seafloor below the neighbouring terrain");
                scene->setMapWindow(openWater);
                scene->build(state);
                require(std::abs(scene->terrainHeightAt(flight)-base+100*u)<.02f,
                        "Mapped seafloor must be drawn at sea level relative to the dock");
                auto dry=std::make_shared<world::MapTile>();
                dry->key=moved[1];
                world::MapWindow basin{};
                basin[world::MapTile::slot(dry->key)]=dry;
                scene->setMapWindow(basin);
                scene->build(state);
                require(std::abs(scene->terrainHeightAt(flight)-base+490*u)<.02f,
                        "Confirmed land below sea level must keep its elevation");
                scene->setMapWindow({});
                scene->setTerrainTile({moved.front(), 2, {155,155,155,155}});
                scene->build(state);
                require(std::abs(scene->terrainHeightAt(flight) - base - 55*u) < .02f,
                        "Detail must replace the parent with the correct relative height");
                for(auto key:moved) if(key.zoom==13)
                    scene->setTerrainTile({key,2,{130,130,130,130}});
                scene->build(state);
                for(float fraction:{.75f,.92f,.98f}) for(int i=0;i<16;++i) {
                    const float angle=i*PI/8;
                    const float radius=fraction*scene->loadRadius();
                    const Vector3 rim{flight.x+radius*std::cos(angle),flight.y+radius*std::sin(angle),0};
                    require(std::abs(scene->terrainHeightAt(rim)-base-30*u)<.02f,
                            "Coarse elevation must continue across the full-strength view and fade band");
                }
                require(!scene->terrainVertices().empty() && std::ranges::all_of(scene->terrainVertices(),
                        [](const auto& v){ return v.normal.z > 0; }), "Terrain must face the sky");
                const auto revision = scene->terrainRevision();
                scene->build(state);
                require(scene->terrainRevision() == revision, "Static terrain should not be uploaded every frame");
                auto tile=std::make_shared<world::MapTile>();
                tile->key=moved[1];
                auto uv=world::tileUv(tile->key,scene->locationAt(flight));
                tile->buildings.push_back({float(uv[0]),float(uv[1]),.01f,.005f,0,12});
                constexpr int side=world::MapTile::side;
                const int cell=(int(uv[1]*side)&~3)*side+(int(uv[0]*side)&~3);
                for(int y=0;y<4;++y) for(int x=0;x<4;++x)
                    tile->cover[cell+y*side+x]=world::MapTile::trees;
                world::MapWindow maps{};
                maps[world::MapTile::slot(tile->key)]=tile;
                const auto grid=scene->terrainVertices().size();
                scene->setMapWindow(maps);
                scene->build(state);
                scene->selectScenery(flight,{});
                const auto& batches=scene->instances();
                require(scene->terrainVertices().size()==grid && batches[EngineScene::detailedHouse].size()==1 &&
                        batches[EngineScene::solidTree].size()==4,"A 4x4 woodland patch should have four detailed trees");
                scene->selectScenery(Vector3Add(flight,{0,0,500*u}),{});
                require(batches[EngineScene::roofHouse].size()==1 && batches[EngineScene::treeCard].size()==4 &&
                        batches[EngineScene::solidTree].empty(),"Distant trees must be billboards only");
                scene->selectScenery(Vector3Add(flight,{0,0,1500*u}),{});
                require(batches[EngineScene::blockHouse].size()==1,"Far buildings should be simple blocks");
                const auto empty=[](const auto& batch){return batch.empty();};
                scene->selectScenery(flight,{0,0,0});
                require(std::ranges::all_of(batches,empty),"Zero range hides all scenery");
                const auto models=EngineScene::sceneryModels();
                require(models[EngineScene::treeCard].size()==6 &&
                        models[EngineScene::detailedHouse].size()>models[EngineScene::roofHouse].size() &&
                        models[EngineScene::roofHouse].size()>models[EngineScene::blockHouse].size(),
                        "Each LOD must reduce vertex work");
                require(models[EngineScene::detailedTower].size()>models[EngineScene::steppedTower].size() &&
                        models[EngineScene::steppedTower].size()>models[EngineScene::distantTower].size(),
                        "A tower must lose setback geometry with distance");
                for(auto lod:{EngineScene::detailedTower,EngineScene::steppedTower,EngineScene::distantTower}) {
                    int windows=0;
                    float roof=0;
                    for(const auto& v:models[lod]) {
                        roof=std::max(roof,v.position.z);
                        if(v.material.w==-10) {
                            ++windows;
                            require(v.material.x==u && v.material.y>0 &&
                                    Vector3DotProduct(v.position,v.normal)>.5f && v.normal.z==0,
                                    "Tower windows belong to the outward walls, not extra pane geometry");
                        } else require(v.material.w==-11 && v.normal.z>=0,
                                       "The crown and exposed terrace rings must face outward");
                    }
                    require(roof==1 && windows>=24,"All tower LODs keep the full height and four lit facades");
                }
                const auto card=EngineScene::bakeTree(models[EngineScene::solidTree]);
                auto opaque=std::ranges::count_if(card,[](auto pixel){return pixel.a!=0;});
                require(models[EngineScene::solidTree].size()>1500 && opaque>5000 &&
                        opaque<50000 && !card.front().a,"Tree impostor must be a cutout of the branching model");
                auto detail=std::make_shared<world::MapTile>();
                detail->key=world::tileFor(scene->locationAt(flight),14);
                auto part=world::tileUv(detail->key,scene->locationAt(flight));
                detail->buildings.push_back({float(part[0]),float(part[1]),.02f,.01f,0,45,5});
                world::MapWindow parts{};
                parts[world::MapTile::slot(detail->key)]=detail;
                auto before=scene->terrainRevision();
                scene->setMapWindow(maps,parts);
                scene->build(state);
                scene->selectScenery(flight,{});
                require(before==scene->terrainRevision() && batches[EngineScene::detailedHouse].size()==1 &&
                        std::abs(batches[EngineScene::detailedHouse][0].sizeTint.z-40*u)<.01f,
                        "Detailed parts replace parent buildings without rebuilding terrain");
                auto high=std::make_shared<world::MapTile>(*detail);
                high->buildings.front().height=365;
                parts[world::MapTile::slot(high->key)]=high;
                scene->setMapWindow(maps,parts);
                scene->build(state);
                scene->selectScenery(flight,{});
                require(batches[EngineScene::detailedHouse].empty() && batches[EngineScene::detailedTower].size()==1 &&
                        std::abs(batches[EngineScene::detailedTower].front().sizeTint.z-360*u)<.01f,
                        "A streamed height change must replace rather than overlay the parent house");
                const auto foot=batches[EngineScene::detailedTower].front().positionAngle;
                const Vector3 crown{foot.x,foot.y,foot.z+360*u};
                scene->selectScenery(crown,{});
                require(batches[EngineScene::detailedTower].size()==1,"Close to a tower top still needs full detail");
                scene->selectScenery(Vector3Add(crown,{500*u,0,0}),{});
                require(batches[EngineScene::steppedTower].size()==1,"Mid-range skyscraper LOD");
                scene->selectScenery(Vector3Add(crown,{1500*u,0,0}),{});
                require(batches[EngineScene::distantTower].size()==1,"Distant skyscraper LOD");
                scene->setMapWindow(maps,{});
                scene->build(state);
                scene->selectScenery(flight,{});
                require(batches[EngineScene::detailedTower].empty() && batches[EngineScene::detailedHouse].size()==1,
                        "Unloading height detail must remove the tower and restore only the fallback footprint");
                auto crossing=std::make_shared<world::MapTile>();
                crossing->key=tile->key;
                float cx=float(uv[0]*side),cy=float(uv[1]*side);
                crossing->crossings.push_back({{{cx-40,cy},{cx,cy}},4,true,true});
                crossing->crossings.push_back({{{cx+40,cy},{cx,cy}},4,true,true});
                maps[world::MapTile::slot(tile->key)]=crossing;
                scene->setObserver(flight);
                scene->setMapWindow(maps);
                scene->build(state);
                scene->selectScenery(flight,{});
                require(!batches[EngineScene::bridgeDeck].empty() && !batches[EngineScene::bridgeRail].empty()
                        && batches[EngineScene::bridgePier].size()>4,"Long split rail crossings need supports and rails");
                bool slope=false;
                for(auto& beam:batches[EngineScene::bridgeDeck]) {
                    float grade=std::abs(beam.sizeTint.w);
                    slope|=grade>.005f;
                    require(grade<.023f,"Railway ramps should be gentle");
                }
                require(slope,"Bridge approaches must descend to land");
                for(auto& pier:batches[EngineScene::bridgePier])
                    require(std::abs(pier.positionAngle.x-flight.x)>74*u,"Keep the central fairway clear");
                scene->setMapWindow({});
                scene->build(state);
                scene->selectScenery(flight,{});
                require(std::ranges::all_of(batches,empty),"Eviction must unload the scenery");
                scene->setObserver(flight);
                scene->build(state);
                require(!scene->workshopVisible() && scene->getMeshVertexCount()==0 &&
                        scene->getPropellerVertices().empty() && scene->getCharacterVertices().empty() &&
                        scene->getGlassVertexStart()==scene->getSortedGlassStart() && !pick({0,0,.3f}) &&
                        !scene->terrainVertices().empty(),"Flight must unload dock objects but retain streamed terrain");
                world::WeatherSample shower{};
                shower.valid=true;
                shower.precipitation_mm_h=3;
                scene->setWeather(shower);
                const auto& rain=scene->build(state);
                require(!rain.empty() && Vector3Distance(rain.front().position,flight)<60*u,
                        "Precipitation must stay with the observer after dock eviction");
                scene->setWeather({});
                scene->setObserver({});
                scene->evictTerrainTiles(dock);
                scene->setTerrainTile({dock.front(),2,{100,100,100,100}});
                harbor[world::MapTile::slot(river->key)]=river;
                scene->setMapWindow(harbor);
                scene->build(state);
                require(scene->workshopVisible() && pick({0,0,.3f}),"Returning must restore dock geometry and picking");
                const auto roof=scene->rainSurfaceAt(0,0), edge=scene->rainSurfaceAt(16.35f,15);
                const auto yard=scene->rainSurfaceAt(-35,0), canal=scene->rainSurfaceAt(40,0);
                require(!roof.water && roof.height_m>yard.height_m+13 && edge.height_m>yard.height_m+8 &&
                        !yard.water && canal.water && canal.height_m<roof.height_m &&
                        !scene->rainSurfaceAt(19,0).water,"Rain must land on the arch, overhang, ramp, yard or water");
                shower.precipitation_mm_h=8;
                shower.windEast_m_s=11;
                shower.windNorth_m_s=-9;
                scene->setWeather(shower);
                require(scene->rainIntensity()>0,"Liquid precipitation drives water ripples");
                const auto& wet=scene->build(state);
                bool sawRain=false,sawSplash=false;
                for (auto k=scene->getDustVertexStart();k<scene->getGlassVertexStart();++k) {
                    const auto& v=wet[k];
                    const bool drop=v.material.x==.45f && v.material.y==.68f && v.material.z==.92f;
                    const bool splash=v.material.x==.62f && v.material.y==.83f && v.material.z==1;
                    if (!drop && !splash) continue;
                    const Vector3 p=Vector3Scale(v.position,1/u);
                    if (p.x>=-26.4f && p.x<=16.4f && std::abs(p.y)<=15.3f)
                        require(p.z+.001f>=scene->rainSurfaceAt(p.x,p.y).height_m,
                                "Crosswind must not push precipitation through the roof");
                    sawRain |= drop;
                    sawSplash |= splash && std::abs(p.y)>16 && p.x<15 && std::abs(p.z-yard.height_m)<.2f;
                }
                require(sawRain && sawSplash,"A shower must emit streaks and ground-level splash particles");
                shower.snowfall_mm_h=8;
                scene->setWeather(shower);
                require(scene->rainIntensity()==0,"Snow must not produce raindrop rings");
                const auto home=scene->getGlobalLocation();
                // Simulate a low southern bank 14 km across Lake Balaton.
                // Only the north shore has local data. Keep the two source
                // heights distinct to detect hole filling instead of sampling.
                scene->setFlightOrigin(balaton);
                const auto shores=planner.streamTiles(balaton,0);
                scene->evictTerrainTiles(shores);
                // This point is less than one grid cell from a tile edge.
                // Populate the entire 3x3 near window for interpolation.
                for(auto key:shores) {
                    if(key.zoom==15) scene->setTerrainTile({key,2,{105,105,105,105}});
                    if(key.zoom==11) scene->setTerrainTile({key,2,{145,145,145,145}});
                }
                scene->build(state);
                const auto level=scene->terrainHeightAt({});
                require(scene->loadRadius()<11000*u && scene->terrainRadius()==2*scene->loadRadius() &&
                        scene->terrainRadius()>19500*u && scene->fadeStart()*2>14000*u,
                        "Double only the coarse fade and cutoff around Balaton");
                require(std::abs(scene->terrainHeightAt({0,-14000*u,0})-level-40*u)<.1f*u,
                        "Sample the far shore from the horizon tiles");
                for(int i=0;i<32;++i) {
                    const float r=.99f*scene->terrainRadius(),a=i*PI/16;
                    require(std::abs(scene->terrainHeightAt({r*std::cos(a),r*std::sin(a),0})-level-40*u)<.1f*u,
                            "Mesh and height queries must reach the end of the coarse fade");
                }
                require(level/u<scene->localSnowLine_m()-540 &&
                        world::mountainSnowLine_m(0)>world::mountainSnowLine_m(46) &&
                        world::mountainSnowLine_m(46)>world::mountainSnowLine_m(70) &&
                        world::mountainSnowLine_m(46)==world::mountainSnowLine_m(-46),
                        "Keep lowlands green and lower the snowline towards either pole");
                // A mountain that becomes the flight origin has a local
                // height near zero but must still be above the snowline.
                const world::Geodetic summit{45.83,6.86,0};
                scene->setFlightOrigin(summit);
                const auto alpine=planner.streamTiles(summit,0);
                scene->evictTerrainTiles(alpine);
                scene->setTerrainTile({alpine[1],2,{4100,4100,4100,4100}});
                scene->build(state);
                require(scene->terrainHeightAt({})/u>scene->localSnowLine_m()+500,
                        "Coarse elevation must retain snow before detail arrives");
                for(auto key:alpine) if(key.zoom==15)
                    scene->setTerrainTile({key,2,{4700,4700,4700,4700}});
                scene->build(state);
                require(std::abs(scene->terrainHeightAt({})/u-scene->localSnowLine_m()-
                                 (4700-world::mountainSnowLine_m(summit.latitude_deg)))<.1f,
                        "Snow follows absolute elevation after fine tile calibration");
                scene->setPlanetOverview(true);
                scene->setTerrainTile({world::tileFor(summit,3),2,{4700,4700,4700,4700}});
                const auto& globe=scene->build(state);
                require(std::ranges::any_of(globe,[](const auto& v){
                    return v.position.z>25 && v.material.x>.8f && v.material.z>.95f;
                }),"The globe also shows high alpine snow");
                scene->setPlanetOverview(false);
                const world::Geodetic target{-33.86,151.21,0};
                scene->setFlightOrigin(target);
                const auto remote=planner.streamTiles(target,0);
                scene->evictTerrainTiles(remote);
                scene->setTerrainTile({remote.front(),2,{22,22,22,22}});
                auto lake=std::make_shared<world::MapTile>();
                lake->key=remote[1];
                std::ranges::fill(lake->cover,world::MapTile::water);
                world::MapWindow window{};
                window[world::MapTile::slot(lake->key)]=lake;
                scene->setMapWindow(window);
                scene->build(state);
                require(scene->terrainCalibrated() && !scene->workshopVisible() &&
                        std::abs(scene->locationAt({}).latitude_deg-target.latitude_deg)<1e-6 &&
                        scene->getGlobalLocation().latitude_deg==home.latitude_deg &&
                        scene->rainSurfaceAt(0,0).water && !scene->getWeather().valid,
                        "A remote flight must anchor the new terrain without copying the dock or its weather");
                scene->setFlightOrigin(std::nullopt);
                scene->build(state);
                require(scene->workshopVisible() && !scene->terrainCalibrated() &&
                        std::abs(scene->locationAt({}).latitude_deg-home.latitude_deg)<1e-6,"Return restores the dock");
                scene->teleportWorkshop(0);
                require(!scene->terrainCalibrated(), "Teleport must reset the datum");
            }
            require(hasShaft(*scene, *shaft), "Output shaft missing from rotor");
            std::vector<Matrix> transforms;
            scene->getMovingPartTransforms(state, transforms);
            const auto pose = scene->getPropellerTransform(state);
            for (Vector3 p : {hub, Vector3{0,1,0}, Vector3{0,0,1}})
                require(Vector3Distance(Vector3Transform(p, transforms.front()), Vector3Transform(p, pose)) < 1e-5f,
                        "Shutter and opaque rotor disagree under block motion");
        }

        view_settings::XRayGroups groups;
        groups[view_settings::XRayGroup::drive] = false;
        scene->setXRayGroups(groups);
        scene->build(state);
        require(!hasShaft(*scene, *shaft), "Hidden drive still visible");
        scene->setXRayGroups({});

        if (doc.propeller.bladeType==BladeType::marine) {
            scene->boat.board();
            scene->boat.advance(.02f,{});
            const auto& view=scene->build(state);
            const auto first=view.begin()+scene->getGlassVertexStart();
            const auto end=view.begin()+scene->getSortedGlassStart();
            require(first==end,"Boarding without terrain must not create artificial water");
            scene->boat.dock();
        }
        const auto removed = *shaft;
        auto stripped = std::make_shared<EngineLayout<float>>(layout);
        std::erase_if(stripped->shafts, [](const auto& s) { return s.role == ShaftRole::propeller; });
        state.layout = stripped;
        scene->setXRay(false);
        scene->build(state);
        require(!hasShaft(*scene, removed), "A removed shaft must not be redrawn as hub hardware");
    }
} catch (const std::exception& e) {
    std::cerr << e.what() << std::endl;
    return 1;
}
