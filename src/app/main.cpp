#include "common/paths.hpp"
#include <algorithm>
#include <array>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <exception>
#include <filesystem>
#include <format>
#include <limits>
#include <fstream>
#include <iostream>
#include <memory>
#include <numbers>
#include <optional>
#include <string>
#include <vector>
#include "engine/combustion_engine.hpp"
#include "engine/scene_playback.hpp"
#include "airflow/CFD_simulation.hpp"
#include "audio/exhaust_audio_pump.hpp"
#include "editor/engine_editor_panel.hpp"
#include "editor/engine_document.hpp"
#include "engine/mounted_drive.hpp"
#include "common/frame_monitor.hpp"
#include "editor/engine_dialog.hpp"
#include "ui/gui.hpp"
#include "app/propeller_controls.hpp"
#include "app/performance_run.hpp"
#include "app/edit_history.hpp"
#include "app/audio_preferences.hpp"
#include "app/workshop_session.hpp"
#include "audio/master_volume.hpp"
#include "workshop/test_stand.hpp"
#include "render/vulkan_view.hpp"
#include "app/flight_rig.hpp"
#include "app/single_flight_rig.hpp"
#include "workshop/launch_hull.hpp"
#include "audio/workshop_radio.hpp"
#include "audio/radio_http.hpp"
#include "world/planet_world.hpp"
#include "world/route_tile_curve.hpp"
#include "world/terrain_cache.hpp"
#include "world/terrain_memory.hpp"
#include "world/weather_service.hpp"
#include <future>
#include <thread>

namespace SimulatorSandbox {

namespace {
    using workshop_radio::downloadLimited;

    bool downloadWorldData(const std::string& url,std::string& body) {
        return downloadLimited(url,body,2*1024*1024);
    }

    bool downloadVectorTile(world::TileKey key,std::string& body,std::stop_token token={},
                            world::routes::Limits* limits=nullptr) {
        // Resolve the current snapshot from TileJSON, never a hard-coded release.
        static const auto provider = [] {
            // C++ retries a failed local-static initializer on the next
            // call, serializing every map worker behind it. During an
            // outage, share the failure too, so disk restores can proceed.
            using Clock=std::chrono::steady_clock;
            static Clock::time_point retry{};
            if(Clock::now()<retry) throw std::runtime_error("Map catalog unavailable");
            std::string json;
            constexpr std::string_view root = "https://tiles.openfreemap.org/planet/";
            const bool available=downloadWorldData("https://tiles.openfreemap.org/planet",json);
            retry=Clock::now()+std::chrono::seconds(5);
            if(!available) throw std::runtime_error("Map catalog unavailable");
            auto start = json.find(root);
            auto end = json.find("{z}/{x}/{y}.pbf", start);
            if (end == json.npos || end-start > 120 ||
                json.find_first_not_of("0123456789_pt/", start+root.size()) != end)
                throw std::runtime_error("Unknown map catalog");
            return std::pair{json.substr(start,end-start),world::routes::networkLimits(json)};
        }();
        if(limits) *limits=provider.second.value_or(world::routes::Limits{});
        return downloadLimited(std::format("{}{}/{}/{}.pbf",provider.first,key.zoom,key.x,key.y),body,world::maxVectorBytes,token)
               && !token.stop_requested();
    }

    bool decodeMapPayload(world::TileKey key,const std::string& body,world::MapData& out,bool online,
                          world::TileBytes source,world::routes::Limits limits) {
        if(body.empty() || body.size()>world::maxVectorBytes) return false;
        if(key.zoom==world::StreamPolicy{}.localZoom-4) {
            out=world::decodeHorizon(key,body);
            return bool(out);
        }
        const bool detail=key.zoom==world::StreamPolicy{}.localZoom-1;
        const world::aviation::Catalog* catalog=nullptr;
        if(online && (body.find("aeroway")!=body.npos || body.find("aerodrome_label")!=body.npos)) {
            // Even a polygon-only airport can have published runway ends.
            // This runs on the map workers, never the main/render thread.
            static const auto runways=[] {
                std::string csv;
                if(!downloadLimited("https://davidmegginson.github.io/ourairports-data/runways.csv",
                                    csv,12*1024*1024)) csv.clear();
                return world::aviation::Catalog(csv);
            }();
            catalog=&runways;
        }
        out = world::decodeMap(key,body,detail,catalog,false,std::move(source),limits,world::routes::projectTileCurve);
        return bool(out);
    }

    bool decodeLocalMap(world::TileKey key,const std::string& body,world::MapData& out,bool online) {
        return decodeMapPayload(key,body,out,online,std::make_shared<const std::string>(body),{});
    }

    bool downloadMap(world::TileKey key,world::MapData& out) {
        std::string body;
        return downloadVectorTile(key,body) && decodeLocalMap(key,body,out,true);
    }

    bool loadElevation(world::TileKey key,world::SourcedTile<world::ElevationData>& out,
                       world::TerrainCache* fallback=nullptr,std::stop_token token={}) {
        const bool fine=key.zoom==world::TerrainCache::zoom;
        std::string bytes;
        if(fallback) {
            if(!fine) return false; // z13 on disk is a vector tile, never a coarse DEM.
            bytes=fallback->read(key);
        } else if(!downloadLimited(world::terrariumElevationTileUrl(key),bytes,2*1024*1024,token) ||
                  token.stop_requested()) return false;
        auto dem=VulkanView::decodeElevationTile(key,bytes);
        if(!dem.valid()) return false;
        out.decoded=std::make_shared<const world::TerrainTile>(std::move(dem));
        if(fine && !fallback) out.online=std::make_shared<const std::string>(std::move(bytes));
        return true;
    }

    bool loadGround(world::TileKey key,world::SourcedTile<world::MapData>& out,
                    world::TerrainCache* fallback=nullptr,std::stop_token token={}) {
        const bool local=key.zoom==world::TerrainCache::zoom-2 || key.zoom==world::TerrainCache::zoom-1;
        world::routes::Limits limits;
        std::string bytes;
        if(fallback) {
            if(!local) return false;
            bytes=fallback->read(key);
        } else if(!downloadVectorTile(key,bytes,token,&limits)) return false;
        if(!local) return decodeMapPayload(key,bytes,out.decoded,!fallback,{},limits);
        auto source=std::make_shared<const std::string>(std::move(bytes));
        if(!decodeMapPayload(key,*source,out.decoded,!fallback,source,limits)) return false;
        if(!fallback) out.online=std::move(source);
        return true;
    }

    bool downloadDepth(world::TileKey key,world::DepthData& out,std::stop_token token={},
                       world::TerrainCache* cache=nullptr) {
        auto tile=std::make_shared<world::DepthTile>();
        tile->key=key;
        std::string body;
        bool lakes=cache && tile->readLakes(cache->readLakes(key));
        if(!lakes && !token.stop_requested() && downloadLimited(tile->lakeUrl(),body,world::maxVectorBytes,token) &&
           !token.stop_requested() && tile->readLakes(body)) {
            lakes=true;
            if(cache) cache->enqueueLakes(key,std::move(body));
        }
        body.clear();
        if(downloadLimited(world::terrariumElevationTileUrl(key),body,2*1024*1024,token) && !token.stop_requested())
            tile->bed=VulkanView::decodeElevationTile(key,body);
        if(!tile->bed.valid() && !lakes) return false;
        out=std::move(tile);
        return true;
    }

    // Measure a complete area, including both decoders and the cache worker
    // round trips. Use a disposable database, never refresh the player's LRU.
    int checkTerrainCache() {
        namespace fs=std::filesystem;
        using Clock=std::chrono::steady_clock;
        const auto temporary=fs::temp_directory_path()/
            ("simulator-sandbox-terrain-check-"+std::to_string(Clock::now().time_since_epoch().count()));
        if(!fs::create_directory(temporary)) return 1;
        struct Cleanup {
            fs::path dir;
            ~Cleanup() {
                std::error_code ec;
                fs::remove(dir/"terrain-v1.sqlite",ec);
                fs::remove(dir,ec);
            }
        } cleanup{temporary};
        const auto origin=world::tileFor(world::workshopLocations.front().coordinate,world::TerrainCache::zoom);
        std::array<double,5> online{},disk{};
        const auto elapsed=[](auto start) {
            return std::chrono::duration<double,std::milli>(Clock::now()-start).count();
        };
        std::array<world::TileKey,5> samples{origin,origin,origin,origin,origin};
        ++samples[1].x; --samples[2].x; ++samples[3].y; --samples[4].y;
        {
            world::TerrainCache cache(temporary);
            for(int i=0;i<int(samples.size());++i) {
                const auto k=world::TerrainCache::keys(samples[i]);
                world::SourcedTile<world::ElevationData> dem;
                world::SourcedTile<world::MapData> base,detail;
                const auto start=Clock::now();
                if(!loadElevation(k[0],dem) || !loadGround(k[1],base) || !loadGround(k[2],detail)) {
                    std::fprintf(stderr,"Incomplete online area %d; cannot compare.\n",i);
                    return 1;
                }
                online[i]=elapsed(start);
                if(!cache.enqueue(k[0],{dem.online,base.online,detail.online})) return 1;
            }
        }
        world::TerrainCache reopened(temporary);
        for(int i=0;i<int(samples.size());++i) {
            const auto k=world::TerrainCache::keys(samples[i]);
            world::SourcedTile<world::ElevationData> dem;
            world::SourcedTile<world::MapData> base,detail;
            const auto start=Clock::now();
            if(!loadElevation(k[0],dem,&reopened) || !loadGround(k[1],base,&reopened) ||
               !loadGround(k[2],detail,&reopened)) {
                std::fprintf(stderr,"Failed to restore area %d.\n",i);
                return 1;
            }
            disk[i]=elapsed(start);
            std::fprintf(stderr,"Area %d/%d/%d: online %.2f ms, disk %.2f ms\n",
                         samples[i].zoom,samples[i].x,samples[i].y,online[i],disk[i]);
        }
        std::ranges::sort(online);
        std::ranges::sort(disk);
        std::fprintf(stderr,"Median (serial, with decode): online %.2f ms, disk %.2f ms\n",online[2],disk[2]);
        return 0;
    }

    // Exercise the same network stack as the simulation without starting Vulkan or audio.
    int checkWorldData() {
        const auto origin = world::workshopLocations.front().coordinate;
        auto weather = std::async(std::launch::async, [origin] {
            std::string body;
            const bool ok = downloadWorldData(world::weatherUrl(origin), body);
            const auto sample = world::parseOpenMeteo(body);
            std::fprintf(stderr, "Weather: HTTP success=%d bytes=%zu temperature=%.2f C pressure=%.2f kPa\n",
                         ok, body.size(), sample.temperature_C, sample.pressure_kPa);
            std::fprintf(stderr, "Cloud total/low/mid/high: %.2f %.2f %.2f %.2f\n",
                sample.cloudCover, sample.lowCover, sample.midCover, sample.highCover);
            return ok && sample.valid;
        });
        auto terrain = std::async(std::launch::async, [origin] {
            const auto distant = world::FloatingOrigin::fromEcef(
                world::LocalFrame(origin).toEcef(world::LocalPosition{-6500,4200,0}));
            const auto moved = world::TileStreamPlanner{}.streamTiles(distant, 0);
            for (const auto key : {world::tileFor(origin, 15), moved.front(), moved[1]}) {
                std::string body;
                if (!downloadWorldData(world::terrariumElevationTileUrl(key), body)) return false;
                const auto tile = VulkanView::decodeElevationTile(key, body);
                if (!tile.valid()) return false;
                float low=std::numeric_limits<float>::max(),high=std::numeric_limits<float>::lowest();
                std::size_t valid=0;
                for(float h:tile.elevation_m) if(world::usableElevation(h)) {
                    ++valid;
                    low=std::min(low,h);
                    high=std::max(high,h);
                }
                std::fprintf(stderr, "Terrain %d/%d/%d: %zu/%zu valid heights, range %.1f to %.1f m\n",
                             key.zoom, key.x, key.y, valid, tile.elevation_m.size(), low, high);
            }
            world::MapData map;
            if (!downloadMap(world::tileFor(origin,13),map)) return false;
            // Check the whole boat, not just a wet pixel at the mooring.
            world::MapWindow harbor{};
            harbor[world::MapTile::slot(map->key)]=map;
            const world::LocalFrame berth(origin);
            int clearMeters=0;
            for(;clearMeters<100;++clearMeters) {
                bool clear=true;
                for(int i:{0,4,8}) for(float sign:{-1.f,1.f}) {
                    const auto line=workshop::LaunchHull::lines[i];
                    float x=clearMeters+line.x,y=sign*line.width;
                    auto geo=world::FloatingOrigin::fromEcef(berth.toEcef(
                        world::LocalPosition{28+.5f*x-.8660254f*y,.8660254f*x+.5f*y,0}));
                    auto key=world::tileFor(geo,13);
                    auto& tile=harbor[world::MapTile::slot(key)];
                    if(!tile && !downloadMap(key,tile)) return false;
                    auto uv=world::tileUv(key,geo);
                    if(world::waterCoverage(harbor,*tile,float(uv[0]*512),float(uv[1]*512))<.5f) clear=false;
                }
                if(!clear) break;
            }
            std::fprintf(stderr,"Budapest launch: %d of first 100 m clear along departure heading\n",clearMeters);
            if(!clearMeters) return false;
            std::fprintf(stderr,"Budapest map: %zu buildings, %zu water and %zu woodland cells\n",
                map->buildings.size(), std::size_t(std::ranges::count(map->cover,world::MapTile::water)),
                std::size_t(std::ranges::count(map->cover,world::MapTile::trees)));
            std::fprintf(stderr,"Transport: %u road and %u rail segments, %zu index bytes\n",
                map->roads,map->rails,map->transport.size()*sizeof(std::uint32_t));
            std::fprintf(stderr,"Map detail: %zu heights, %zu wet route sections (%zu bridge-tagged)\n",
                std::size_t(std::ranges::count_if(map->buildings,[](auto b){return b.height>0;})),
                map->crossings.size(),
                std::size_t(std::ranges::count_if(map->crossings,[](const auto& c){return c.tagged;})));
            world::MapData detail;
            if(!downloadMap(world::tileFor(origin,14),detail)) return false;
            std::fprintf(stderr,"Building detail: %zu out of %zu with heights\n",
                std::size_t(std::ranges::count_if(detail->buildings,[](auto b){return b.height>0;})),detail->buildings.size());
            return map->roads && map->rails && !map->buildings.empty()
                && std::ranges::find(map->cover,world::MapTile::water)!=map->cover.end();
        });
        auto airports=std::async(std::launch::async,[] {
            world::MapData map;
            if(!downloadMap(world::tileFor({47.436,19.26,0},13),map)) return false;
            std::fprintf(stderr,"Budapest airport: %zu labels, %u runway segments (%u catalog matches), %u taxiway segments\n",
                map->airports.size(),map->runwaySegments,map->matchedRunways,map->taxiSegments);
            world::MapData detail;
            if(!downloadMap({14,9068,5733},detail)) return false;
            std::fprintf(stderr,"Budapest airport detail: %u runway segments (%u catalog matches), %u taxiway segments\n",
                detail->runwaySegments,detail->matchedRunways,detail->taxiSegments);
            return std::ranges::any_of(map->airports,[](auto& a){return a.icao=="LHBP";}) &&
                   map->runwaySegments && map->taxiSegments && map->matchedRunways &&
                   detail->matchedRunways>=2 && detail->taxiSegments;
        });
        auto skyline=std::async(std::launch::async,[] {
            world::MapData detail;
            const auto key=world::tileFor({40.7484,-73.9857,0},14);
            if(!downloadMap(key,detail)) return false;
            const world::LocalFrame frame(world::tileCenter(key));
            const auto edge=frame.toLocal(world::tileCoordinate(key,1,.5));
            const float width=2*std::hypot(edge.east_m,edge.north_m);
            const auto count=std::ranges::count_if(detail->buildings,[&](auto b){return b.skyscraper(width);});
            std::fprintf(stderr,"Midtown Manhattan: %zu tower parts among %zu mapped parts\n",
                         std::size_t(count),detail->buildings.size());
            return count>0;
        });
        auto depths=std::async(std::launch::async,[] {
            for(bool sea:{true,false}) {
                world::Geodetic site=sea ? world::Geodetic{0,0,0} : world::Geodetic{46.94,18,0};
                auto key=world::tileFor(site,13);
                auto parent=world::DepthTile::parent(key);
                world::DepthWindow data{};
                world::MapWindow maps{};
                if(!downloadDepth(parent,data[world::DepthTile::slot(parent)]) ||
                   !downloadMap(key,maps[world::MapTile::slot(key)])) return false;
                auto uv=world::tileUv(key,site);
                auto d=world::sounding(data,maps,key,float(uv[0]),float(uv[1]),7);
                std::fprintf(stderr,"%s: %.2f m (source %d)\n",sea ? "Atlantic" : "Lake Balaton",d.meters,int(d.source));
                if(d.source!=(sea ? world::Sounding::bathymetry : world::Sounding::lakeMean)) return false;
            }
            return true;
        });
        const bool validWeather = weather.get();
        return terrain.get() && airports.get() && depths.get() && skyline.get() && validWeather ? 0 : 1;
    }
}


namespace {
    constexpr double flowAveragingTime_s = 0.25;
    constexpr float displaySmoothingTime_s = 0.3f;         // damping of the pulsating pressure/temperature readouts
    constexpr float overspeedAveragingTime_s = 0.25f;       // of simulated time

    using Engine = CombustionEngine<float>;

    using EngineProfile = engine_document::Document;

    // Internal pressure drives the recorder; outlet flows drive sound on the same clock.
    void startExhaustRecording(Engine& engine, const EngineProfile& profile, double samplePeriod_s) {
        std::vector<std::size_t> exhaust{profile.exhaustPipes[0]};
        if (profile.exhaustPipes[1] != profile.exhaustPipes[0]) {
            exhaust.push_back(profile.exhaustPipes[1]);
        }
        engine.startExhaustRecording(exhaust, {profile.tailpipes[0], profile.tailpipes[1]}, samplePeriod_s);
    }

    /*
        The engine built to the editor's design with its layout changes, recording its exhaust for the sound.
        createAirflow couples its propeller to the air. Changes that no longer fit are dropped and reported.
    */
    Engine createEngine(const EngineProfile& profile, engine_editor::Panel& editor, double samplePeriod_s,
                        std::string* status = nullptr, bool motored=false) {
        using Drive=cycle::MountedDrive<float>;
        std::size_t dropped=0;
        auto engine=Drive::assemble(profile,motored ? Drive::Initial::motored : Drive::Initial::cold,
            [&](EngineProfile& drawing) {
                auto [host, count]=editor.build<Engine>([&](const auto& design) {
                    return drawing.assemble(design);
                });
                drawing.design=editor.getDesign();
                dropped=count;
                return std::move(host);
            });
        editor.setResolution(profile.resolve(editor.getDesign()));
        if (dropped > 0 && status) {
            *status = std::format("{} layout change(s) no longer fit and were dropped", dropped);
        }
        engine.switchOffElectricalSystems();
        const bool incomplete=engine.getEngineLayout()->incomplete;
        std::fprintf(stderr,"[stand] %s\n",incomplete ? "dismantled" : "predictive");
        startExhaustRecording(engine, profile, samplePeriod_s);
        return std::move(engine);
    }

    /*
        The test stand's air for an engine: its propeller, its stand, the engineer standing beside it and the
        engine's own shell and radiators. A parked stand can prepare this before coupling its propeller.
    */
    std::unique_ptr<CFD_simulation> buildAirflow(const EngineProfile& profile, const Engine& engine) {
        return std::make_unique<CFD_simulation>(test_stand::airflowSettings(
            profile.model, profile.propeller.diameter_m,
            test_stand::makeEngineer(profile.model, profile.propeller.diameter_m), *engine.getEngineLayout(), {},
            profile.propeller.spinner, profile.hubX_m, profile.propeller.hubGeometry()));
    }

    std::unique_ptr<CFD_simulation> createAirflow(const EngineProfile& profile, Engine& engine) {
        auto airflow=buildAirflow(profile,engine);
        engine.setPropellerAirflowCoupling(airflow->getCoupling());
        return airflow;
    }

    float meanExhaustTemperature_K(const Engine& engine, const std::array<std::size_t, 2>& pipes) {
        return (engine.getPipeComponentState(pipes[0]).getTemperature_Kelvin()
                + engine.getPipeComponentState(pipes[1]).getTemperature_Kelvin()) / 2;
    }

    // Exponential smoothing over real (frame) time.
    float smooth(float previous, float value, float frameTime_s) {
        if (!std::isfinite(previous)) {
            return value;
        }
        return previous + (value - previous) * std::min(1.0f, frameTime_s / displaySmoothingTime_s);
    }

    // Stops the work thread; a simulation error it reports is returned as a message.
    std::string stopEngine(Engine& engine) {
        try {
            engine.stopWorkThread();
        } catch (const std::exception& error) {
            return std::string("Simulation stopped: ") + error.what() + "  -  press R to reset";
        }
        return {};
    }

    const char* electricDeviceName(ElectricDeviceRole role) {
        switch (role) {
        case ElectricDeviceRole::battery: return "BATTERY";
        case ElectricDeviceRole::groundPower: return "GROUND PWR";
        case ElectricDeviceRole::generator: return "GENERATOR";
        case ElectricDeviceRole::bus: return "BUS BAR";
        case ElectricDeviceRole::accessoryLoad: return "ACCESSORY LOAD";
        case ElectricDeviceRole::starterMotor: return "STARTER MTR";
        case ElectricDeviceRole::instruments: return "INSTRUMENTS";
        case ElectricDeviceRole::fuelPump: return "FUEL BOOST";
        case ElectricDeviceRole::primingPump: return "OIL PRIMING";
        case ElectricDeviceRole::coolantPump: return "AUX COOLANT";
        }
        return "DEVICE";
    }

    constexpr float slowCrankSpeed_rpm = 10;
    constexpr float slowCrankTorque_Nm = 4000;

    void applyControls(Engine& engine, const ControlInput& input, int& starterSwitch, EngineProfile& profile) {
        Engine::HostInput command;
        if (input.throttlePosition) {
            command.throttle = *input.throttlePosition;
        } else if (input.throttleChange != 0) {
            command.throttle = std::clamp(engine.getThrottle() + input.throttleChange, 0.0f, 1.0f);
        }
        if (input.mixturePosition) {
            command.mixture = *input.mixturePosition;
        } else if (input.mixtureChange != 0) {
            command.mixture = std::clamp(engine.getMixture() + input.mixtureChange, 0.0f, 1.0f);
        }
        if (input.replenishOil || input.replenishCoolant)
            engine.replenishFluids(input.replenishOil, input.replenishCoolant);
        if (input.radiatorPosition) {
            engine.setRadiatorOpening(*input.radiatorPosition);
        }
        // The inertia starter's spring-loaded switch winds the flywheel while held down, meshes the jaw while held
        // up and lets the flywheel coast in the middle; an electric starter cranks while either is held. Neither
        // can spin the engine past cranking speed.
        if (input.starterSwitch != starterSwitch) {
            starterSwitch = input.starterSwitch;
            if (engine.hasInertiaStarter()) {
                engine.setInertiaStarterSwitch(starterSwitch > 0 ? InertiaStarterSwitch::engage
                                               : starterSwitch < 0 ? InertiaStarterSwitch::wind
                                                                   : InertiaStarterSwitch::neutral);
            } else {
                command.starter = starterSwitch != 0;
            }
        }
        if (command.throttle || command.mixture || command.starter) engine.setHostInput(command);
        const std::size_t magnetoCount = engine.getMagnetoCount();
        if (input.toggleAllMagnetos) {
            bool anyEnabled = false;
            for (std::size_t magneto = 0; magneto < magnetoCount; ++magneto) {
                anyEnabled = anyEnabled || engine.getMagnetoEnabled(magneto);
            }
            for (std::size_t magneto = 0; magneto < magnetoCount; ++magneto) {
                engine.setMagnetoEnabled(magneto, !anyEnabled);
            }
        }
        for (const auto magneto : input.toggledMagnetos) {
            engine.setMagnetoEnabled(magneto, !engine.getMagnetoEnabled(magneto));
        }
        if (const auto blower = engine.getSuperchargerStatus()) {
            if (input.toggleSupercharger) {
                engine.setSuperchargerEngaged(!blower->engaged);
            }
            if (input.toggleSuperchargerGear) {
                engine.setSuperchargerHighGear(!blower->highGear);
            }
        }
        // Slow cranking: a strong one-way drive holds the crankshaft at a few rpm, so the moving parts can be
        // watched. It only drives, so an engine that fires simply overruns it.
        if (input.toggleSlowCrank) {
            if (engine.isCrankingDriveEngaged()) {
                engine.releaseCrankingDrive();
            } else {
                engine.setCrankingDrive(slowCrankSpeed_rpm * 2 * std::numbers::pi_v<float> / 60, slowCrankTorque_Nm);
            }
        }
        if (const auto electrics = engine.getElectricalStatus()) {
            if (input.toggleBatteryMaster) {
                engine.setBatteryMaster(!electrics->batteryMaster);
            }
            if (input.toggleGroundPower) {
                engine.setGroundPower(!electrics->groundPower);
            }
            if (input.toggleGeneratorField) {
                engine.setGeneratorField(!electrics->generatorField);
            }
            if (input.toggleElectricDevice && *input.toggleElectricDevice < electrics->devices.size()) {
                const auto& device = electrics->devices[*input.toggleElectricDevice];
                if (device.switchable) {
                    engine.setElectricLoadSwitch(device.role, !device.switchedOn);
                }
            }
        }
        propeller_controls::apply(engine, input, profile);
    }

    // Volume lever, mute switch and the propeller sound switches. The lever is mapped to amplitude squared, which
    // sounds about evenly spaced.
    void applyVolume(ExhaustAudioPump& audio, const ControlInput& input, float& volume, bool& muted) {
        const float previous = volume;
        if (input.volumePosition) {
            volume = *input.volumePosition;
        }
        volume = std::clamp(volume + input.volumeChange, 0.0f, 1.0f);
        muted = input.toggleMute ? !muted : muted && volume <= previous;   // turning the volume up unmutes
        MasterVolume::setGain(muted ? 0.0f : volume * volume);
        if (input.toggleTipVortexSound) {
            audio.setTipVortexSoundEnabled(!audio.isTipVortexSoundEnabled());
        }
        if (input.togglePropwashSound) {
            audio.setPropwashSoundEnabled(!audio.isPropwashSoundEnabled());
        }
        // The audio buffer steps through preset sizes; a longer one rides out playback stutter but lags more.
        if (input.audioBufferChange != 0) {
            const auto current = std::lower_bound(bufferSizes_s.begin(), bufferSizes_s.end(),
                                                  audio.getBufferLatency_s() - 1e-9);
            const auto index = std::clamp<std::ptrdiff_t>(current - bufferSizes_s.begin() + input.audioBufferChange,
                                                          0, std::ptrdiff_t(bufferSizes_s.size()) - 1);
            audio.setBufferLatency(bufferSizes_s[std::size_t(index)]);
        }
    }
}

namespace {
// The command line picks the engineer: "--avatar file.vrm" or just a .vrm path (so a model dropped onto the
// executable is used), and "--cloth-skirt" / "--no-cloth-skirt" to override whether she wears the simulated skirt.
// "--engine <stock XML stem>" picks the engine the simulation starts with.
struct AvatarOptions {
    bool debugFps = false;
    bool engineBaseline = false;
    bool visibleBenchmark = false;
    bool benchmarkAudio = false;
    bool checkRoadHost = false;
    bool liveEntry = false;
    bool checkRecovery = false;
    bool measureLive = false,standOnly = false;
    std::filesystem::path avatar;
    std::optional<bool> clothSkirt;
    std::size_t engine = 0;   // index into engine_document::stockNames
};

AvatarOptions parseAvatarOptions(int argc, char** argv) {
    AvatarOptions options;
    bool roadModeSelected = false;
    for (int i = 1; i < argc; ++i) {
        const std::string argument = argv[i];
        if (argument == "--avatar" && i + 1 < argc) {
            options.avatar = std::filesystem::u8path(argv[++i]);
        } else if (argument == "--engine" && i + 1 < argc) {
            const std::string engine = argv[++i];
            const auto& names = engine_document::stockNames;
            const auto found = std::ranges::find(names, engine);
            if (found != names.end()) {
                options.engine = std::size_t(found - names.begin());
            } else {
                std::fprintf(stderr, "Unknown engine %s. Available engines:", engine.c_str());
                for (auto name : names) std::fprintf(stderr, " %s", name.data());
                std::fprintf(stderr, "\n");
            }
        } else if (argument == "--check-road-host") {
            options.checkRoadHost = true;
        } else if (argument == "--visible-benchmark") {
            options.visibleBenchmark = true;
        } else if (argument == "--benchmark-audio") {
            options.benchmarkAudio = true;
        } else if (argument == "--engine-baseline" || argument == "--engine-road-predictive" ||
                   argument == "--engine-road-live" ||
                   argument == "--engine-road-recover" || argument == "--measure-live-road" ||
                   argument == "--measure-live-stand") {
            if (roadModeSelected) throw std::invalid_argument("Choose only one benchmark");
            roadModeSelected = true;
            options.engineBaseline = true;
            options.checkRecovery = argument == "--engine-road-recover";
            options.standOnly = argument == "--measure-live-stand";
            options.measureLive = options.standOnly || argument == "--measure-live-road";
            options.liveEntry = options.checkRecovery || argument == "--engine-road-live" || argument == "--measure-live-road";
        } else if (argument == "--debug-fps") {
            options.debugFps = true;
        } else if (argument == "--cloth-skirt") {
            options.clothSkirt = true;
        } else if (argument == "--no-cloth-skirt") {
            options.clothSkirt = false;
        } else if (!argument.starts_with("--")) {
            options.avatar = std::filesystem::u8path(argument);
        } else {
            std::fprintf(stderr,
                         "Unknown option %s (use --avatar <file.vrm>, --engine <stock XML stem>, --cloth-skirt, "
                         "--no-cloth-skirt, --debug-fps)\n",
                         argument.c_str());
        }
    }
    if (options.visibleBenchmark && !options.engineBaseline)
        throw std::invalid_argument("--visible-benchmark requires a scripted benchmark");
    if (options.benchmarkAudio && !options.engineBaseline)
        throw std::invalid_argument("--benchmark-audio requires a scripted benchmark");
    if (options.engineBaseline && options.checkRoadHost)
        throw std::invalid_argument("Check the live road solver separately from a benchmark");
    return options;
}
}  // namespace

namespace {
// The console stencil font only has ASCII glyphs, so a title in another script falls back to the file name.
std::string displayName(const std::string& title, const std::filesystem::path& file) {
    const auto ascii = [](const std::string& text) {
        std::string result;
        for (const char character : text) {
            if (static_cast<unsigned char>(character) >= 32 && static_cast<unsigned char>(character) < 127) {
                result += character;
            }
        }
        return result;
    };
    if (const auto name = ascii(title); !name.empty() && name.size() * 2 >= title.size()) {
        return name;
    }
    if (const auto name = ascii(file.stem().string()); !name.empty()) {
        return name;
    }
    return "AVATAR";
}

// Rescan user avatars on each swap, followed by the bundled samples.
std::vector<std::filesystem::path> findAvatars(const std::filesystem::path& commandLineAvatar) {
    std::vector<std::filesystem::path> avatars;
    const auto add = [&](const std::filesystem::path& path) {
        std::error_code error;
        if (path.empty() || !std::filesystem::is_regular_file(path, error)) {
            return;
        }
        const auto canonical = std::filesystem::weakly_canonical(path, error);
        if (std::ranges::find(avatars, canonical) == avatars.end()) {
            avatars.push_back(canonical);
        }
    };
    const auto scan = [&](const std::filesystem::path& folder) {
        std::error_code error;
        std::vector<std::filesystem::path> found;
        for (std::filesystem::directory_iterator entry(folder, error), end; !error && entry != end;
             entry.increment(error)) {
            auto extension = entry->path().extension().string();
            std::ranges::transform(extension, extension.begin(), [](unsigned char c) { return char(std::tolower(c)); });
            if (extension == ".vrm") {
                found.push_back(entry->path());
            }
        }
        std::ranges::sort(found);
        std::ranges::for_each(found, add);
    };
    scan(paths::data() / "avatars");
    add(paths::resources() / "assets/engineer_girl.vrm");
    scan(paths::resources() / "assets/avatars");
    add(commandLineAvatar);
    return avatars;
}
}  // namespace

int run(int argc, char** argv) {
    try {
#ifdef _WIN32
        if (!performance::installProcessLimit())
            throw std::runtime_error("Unable to enforce the 6 GB process memory limit. Startup cancelled.");
        if (argc==2 && std::string_view(argv[1])=="--check-memory-limit") {
            const auto sample=performance::processMemory();
            if (!sample || sample->committed>performance::processLimitBytes) return 1;
            std::printf("process_limit_bytes,%llu,committed_bytes,%llu\n",
                static_cast<unsigned long long>(performance::processLimitBytes),
                static_cast<unsigned long long>(sample->committed));
            return 0;
        }
#endif
        if (argc == 2 && std::string_view(argv[1]).starts_with("--engine-flight-rig")) {
            const auto dir = paths::resources() / "engines";
            const std::string_view mode(argv[1]);
            if (mode == "--engine-flight-rig-single" || mode == "--engine-flight-rig-single-long")
                return flight_rig::single(dir,mode.ends_with("-long"),decodeLocalMap);
            if (mode == "--engine-flight-rig-single-normal" || mode == "--engine-flight-rig-single-long-normal")
                return flight_rig::single(dir,mode.ends_with("-long-normal"),decodeLocalMap,false);
            if (mode == "--engine-flight-rig") return flight_rig::render(dir);
            if (mode == "--engine-flight-rig-cruise" || mode == "--engine-flight-rig-mesh")
                return flight_rig::render(dir,true,true);
            if (mode == "--engine-flight-rig-cruise-full") return flight_rig::render<float>(dir,false,true);
            if (mode == "--engine-flight-rig-float") return flight_rig::render<float>(dir,false);
            if (mode == "--engine-flight-rig-double") return flight_rig::render<double>(dir,false);
        }
        if (argc == 2 && std::string_view(argv[1]) == "--check-world-data") return checkWorldData();
        if (argc == 2 && std::string_view(argv[1]) == "--check-terrain-cache")
            return std::async(std::launch::async,checkTerrainCache).get();
        std::error_code pathError;
        const auto& resources = paths::resources();
        const auto userData = paths::data();
        const auto config = paths::config();
        if (argc == 2 && std::string_view(argv[1]) == "--check-install") {
            paths::checkResources();
            std::cout << "resources=" << resources << "\ndata=" << userData << "\nconfig=" << config
                      << "\ncache=" << paths::cache() << '\n';
            for (std::size_t i = 0; i < engine_document::stockNames.size(); ++i)
                engine_document::loadStock(resources / "engines", i);
            return 0;
        }
        [[maybe_unused]] const auto avatarOptions = parseAvatarOptions(argc, argv);
        if (avatarOptions.checkRoadHost) {
            // Exercise the same cold installation in a hidden window, before starting any world streams.
            VulkanView view(avatarOptions.avatar, avatarOptions.clothSkirt,
                resources / "engines" / "canal-launch.xml", true);
            const auto truck = view.baselineFrame();
            if (!truck.predictive || truck.roadSim_s != 0 ||
                !(truck.fuel_kg > 0) || !truck.cells)
                throw std::runtime_error("Unexpected cold T4 installation");
            std::printf("road_host,predictive,%zu,%.6f\n",
                        truck.cells,truck.roadSim_s);
            for(std::size_t i=0;i<engine_document::stockNames.size();++i) {
                const auto drawing=engine_document::loadStock(resources/"engines",i);
                engine_editor::Panel panel(drawing.design,drawing.physical);
                auto stand=createEngine(drawing,panel,1./48000);
                std::printf("stand_host,%s,%s,%zu\n",engine_document::stockNames[i].data(),
                            stand.predictiveInstalled() ? "predictive" : "dismantled",drawing.layout.cylinders.size());
            }
            return 0;
        }
        std::filesystem::create_directories(config, pathError);
        std::filesystem::create_directories(userData / "avatars", pathError);
        const auto stockEngine = [&](std::size_t index) {
            return engine_document::loadStock(resources / "engines", index);
        };
        // The airflow runs on its own thread, following the engine's simulated time; a reset engine restarts
        // it from still air.
        const auto preferencesPath = config / "audio-settings.cfg";
        const bool baseline = avatarOptions.engineBaseline;
        auto preferences = baseline ? AudioPreferences{} : AudioPreferences::load(preferencesPath);
        if (baseline) {
            preferences.muted = !avatarOptions.benchmarkAudio;
            AudioOutput::measurePlayback(avatarOptions.benchmarkAudio);
            std::fprintf(stderr,"[benchmark-audio] muted=%d master=%.2f\n",int(preferences.muted),preferences.master);
        }
        auto lastPreferences = preferences;
        bool savePending = false;
        auto saveAfter = std::chrono::steady_clock::now();
        AudioRateGovernor audioRate;
        audioRate.setCeiling(preferences.ceiling);
        double samplePeriod_s = 1 / audioSampleRates_Hz[audioRate.getLevel()];
        const auto initialEngine = baseline ? std::size_t(1) : avatarOptions.engine;
        workshops::Stand active(initialEngine,stockEngine(initialEngine),workshops::Radio::from(preferences));
        const auto startEngine = [&active,skip=!baseline || avatarOptions.liveEntry || avatarOptions.measureLive,
                                  measureStand=avatarOptions.standOnly](Engine& engine) {
            if(!engine.predictiveInstalled()) throw std::logic_error("Cannot run an unassembled engine");
            const bool mountedV12=active.profile.layout.cylinders.size()==12;
            void (*prepare)()=nullptr;
            if(mountedV12) prepare=[] {
                std::fprintf(stderr,"[stand] above_normal=%d\n",int(performance::prioritizeWorker()));
            };
            // The measured V12 must carry all real-time demand. The live
            // driving host still bounds catch-up when the stand is in the background.
            engine.startWorkThread(float(engine.getWorkTimeStepLimit_s()),.020f,
                                   skip && !(mountedV12 && measureStand),false,prepare);
        };
        auto& engineIndex = active.engineIndex;
        auto& profile = active.profile;
        auto& referencePropeller = active.reference;
        auto& editor = active.editor;
        auto& history = active.history;
        auto& engine = active.engine;
        auto& air = active.air;
        auto& capture = active.capture;
        auto& paused = active.paused;
        auto& failed = active.failed;
        engine = createEngine(profile, editor, samplePeriod_s,nullptr,baseline);
        auto airflow = createAirflow(profile, engine);
        performance::Archive profiles(userData / "profiles");
        engine.setAtmosphere(air);
        airflow->setAtmosphere(air);
        GUI gui;
        gui.frameMonitor.debug = avatarOptions.debugFps;
        MasterVolume::setGain(preferences.muted ? 0.f : preferences.master * preferences.master);
        ExhaustAudioPump audio;
        audio.setBufferLatency(preferences.buffer);
        audio.setTipVortexSoundEnabled(preferences.tipVortex);
        audio.setPropwashSoundEnabled(preferences.propwash);
        std::string status = audio.isPlaybackAvailable() ? "" : "No audio output device available, running silently";
        workshop_radio::Player radio(userData / "music");
        // Chart and current workers belong to the view. Join them and the
        // terrain streams, before draining the shared disk cache.
        world::TerrainCache terrainCache;
        auto simulatorView = std::make_unique<VulkanView>(avatarOptions.avatar, avatarOptions.clothSkirt,
            resources / "engines" / "canal-launch.xml", baseline,
            !avatarOptions.standOnly,avatarOptions.visibleBenchmark);
        if (baseline && std::getenv("ENGINE_TEST_RENDER_REFERENCE")) {
            auto state=engine.getSceneState(profile.exhaustPipes,profile.tailpipes,false);
            state.model=profile.model;
            const auto directory=std::getenv("ENGINE_TEST_REFERENCE_DIR");
            simulatorView->captureReference(std::move(state),gui,directory && *directory ? directory : "reference");
            return 0;
        }
        if (!baseline && !avatarOptions.liveEntry) simulatorView->openDeliveries(userData / "deliveries.json");
        if (avatarOptions.liveEntry) simulatorView->testLiveTruckEntry(avatarOptions.checkRecovery);
        simulatorView->setChartSource([&terrainCache](auto k,auto& out) {
            try {
                if(downloadVectorTile(k,out)) return true;
            } catch(const std::exception&) { /* catalog unavailable */ }
            if(k.zoom!=13 && k.zoom!=14) return false;
            out=terrainCache.read(k);
            return !out.empty();
        },downloadWorldData,terrainCache);
        gui.placeSearch.fetch = downloadWorldData;
        std::string destination;
        world::WeatherService weather;
        weather.start(simulatorView->workshopLocation(), downloadWorldData, std::chrono::minutes(10),
                      world::TerrainCache::directory());
        world::ElevationStream elevationTiles([](auto k,auto& out,std::stop_token stop){return loadElevation(k,out,nullptr,stop);},
            world::StreamPolicy{}.maxVisibleTiles+1,4,
            [&](auto k,auto& out){return loadElevation(k,out,&terrainCache);});
        const world::TileStreamPlanner tilePlanner;
        // Independent queue: orbital imagery must not delay the road,
        // bathymetry or elevation requests under a moving vehicle.
        world::TileStream<world::AerialData> globe([](world::TileKey key,world::AerialData& data,std::stop_token stop) {
            std::string bytes;
            if(!downloadLimited(world::terrariumElevationTileUrl(key),bytes,2*1024*1024,stop) ||
               stop.stop_requested()) return false;
            const auto dem=VulkanView::decodeElevationTile(key,bytes);
            if(!dem.valid()) return false;
            bytes.clear();
            world::MapData map;
            if(downloadVectorTile(key,bytes,stop)) map=world::decodeHorizon(key,bytes);
            if(stop.stop_requested()) return false;
            data=world::aerialTile(dem,map);
            return bool(data);
        },world::AerialTile::count,3);
        world::AerialWindow aerial{};
        std::vector<world::TileKey> aerialKeys;
        std::chrono::steady_clock::time_point nextAerial{};
        world::GroundStream maps([](auto k,auto& out,std::stop_token stop){return loadGround(k,out,nullptr,stop);},
            tilePlanner.settings().maxVisibleTiles,3,
            [&](auto k,auto& out){return loadGround(k,out,&terrainCache);});
        world::TileStream<world::MapData> outlines([](world::TileKey key,world::MapData& out,std::stop_token stop) {
            std::string bytes;
            if(!downloadVectorTile(key,bytes,stop)) return false;
            out=world::decodeMap(key,bytes,false,nullptr,true);
            return bool(out);
        },5*std::tuple_size_v<world::SkylineWindow>,2,
            [&terrainCache](world::TileKey key,world::MapData& out) {
                if(key.zoom!=13 && key.zoom!=14) return false;
                out=world::decodeMap(key,terrainCache.read(key),false,nullptr,true);
                return bool(out);
            });
        auto skylineStorage=std::make_unique<world::SkylineWindow>();
        auto& skyline=*skylineStorage;
        std::vector<world::TileKey> skylineKeys;
        std::chrono::steady_clock::time_point nextOutlines{};
        float plannedRange=-1;
        bool plannedRoofs=false;
        world::TileStream<world::DepthData> depths([&terrainCache](auto key,auto& out,std::stop_token stop) {
            return downloadDepth(key,out,stop,&terrainCache);
        },4,2);
        auto tileMemory=std::make_shared<world::TileMemory>();
        elevationTiles.useMemory(tileMemory,world::residency::cost);
        maps.useMemory(tileMemory,world::residency::cost);
        outlines.useMemory(tileMemory,world::residency::cost);
        depths.useMemory(tileMemory,world::residency::cost);
        globe.useMemory(tileMemory,world::residency::cost);
        std::vector<world::TileKey> depthKeys;
        world::DepthWindow depthWindow{};
        std::vector<world::TileKey> mapKeys;
        std::vector<world::TileKey> routeKeys;
        world::routes::Limits routeLimits;
        bool routeLimitsChanged=false;
        world::MapWindow mapWindow{};
        world::MapWindow buildingWindow{};
        world::HorizonWindow horizonWindow{};
        std::vector<world::TileKey> previousVisibleTerrain;
        std::vector<world::TileKey> elevationKeys;
        bool planned=false;
        std::chrono::steady_clock::time_point nextPoll{},nextRetry{};
        world::Geodetic lastPoll{};
        double lastHeight=0;
        bool wasSpace=false,wasFast=false;
        std::uint64_t preloadId=0;
        world::residency::Destination preload(std::nullopt);
        std::unique_ptr<world::residency::ArrivalWindow> arrivalWindow;
        // Stream the actual waterfront during the main menu as well as play.
        const auto streamTerrain = [&] {
            const auto view=simulatorView->streamingView();
            const auto eye=view.separateArrival ? view.center : view.preloadCamera.eye;
            const auto ahead=view.ahead;
            const double terrainDistance_m=view.distance_m;
            const bool space=view.space;
            const bool fast=!space && ahead && tilePlanner.fastFlight(eye,view.speed_m_s,wasFast);
            const bool retarget=preloadId!=view.travelId || bool(arrivalWindow)!=view.separateArrival;
            const bool modeChanged=space!=wasSpace || fast!=wasFast || retarget || !planned;
            if(retarget) {
                preloadId=view.travelId;
                preload=world::residency::Destination(view.destination);
                arrivalWindow.reset();
                if(view.separateArrival) {
                    preload.planArrival(tilePlanner,view.preloadCamera.eye,view.buildingRange_m);
                    arrivalWindow=std::make_unique<world::residency::ArrivalWindow>();
                }
            }
            const auto frameTime=std::chrono::steady_clock::now();
            // Fast flight, teleports and returns from orbit bypass batching.
            if(frameTime<nextPoll && !modeChanged &&
               std::abs(eye.latitude_deg-lastPoll.latitude_deg)<.0008 &&
               std::abs(eye.longitude_deg-lastPoll.longitude_deg)<.0008 &&
               std::abs(terrainDistance_m-lastHeight)<80) return;
            const bool jump=world::bearingTo(lastPoll,eye).distance_m>tilePlanner.settings().localRadius_m;
            wasSpace=space;
            wasFast=fast;
            lastPoll=eye;
            lastHeight=terrainDistance_m;
            nextPoll=frameTime+std::chrono::milliseconds(ahead ? 50 : 100);
            const bool retry=frameTime>=nextRetry;
            if(retry) nextRetry=frameTime+std::chrono::seconds(1);
            std::optional<world::TileMemory::Bytes> footprint;
            if(retry) {
                if(const auto sample=performance::processMemory()) {
                    footprint=sample->committed;
                    if(*footprint>=world::TileMemory::capacity) tileMemory->trimInactive();
                } else if(const auto mib=gui.frameMonitor.stats().residentMiB)
                    footprint=world::TileMemory::Bytes(*mib*1024*1024);
            }
            tileMemory->observe(view.preloadCamera,footprint);
            if(retry && gui.frameMonitor.debug) {
                const auto stats=tileMemory->stats();
                constexpr double mib=1024.*1024.;
                std::fprintf(stderr,"[terrain] %.1f MiB active, %.1f MiB retained | %llu reuses, %llu evictions total\n",
                    (stats.used-stats.parked)/mib,stats.parked/mib,
                    static_cast<unsigned long long>(stats.reused),static_cast<unsigned long long>(stats.evicted));
            }
            if((jump || modeChanged || frameTime>=nextAerial) && (view.aerialAltitude_m>0 || !aerialKeys.empty())) {
                nextAerial=frameTime+std::chrono::milliseconds(200);
                auto keys=world::aerialPlan(view.center,view.aerialAltitude_m);
                if(keys!=aerialKeys) {
                    globe.retarget(keys);
                    for(auto& tile:aerial)
                        if(tile && std::ranges::find(keys,tile->key)==keys.end()) tile.reset();
                    aerialKeys=std::move(keys);
                } else globe.request(aerialKeys);
                for(auto& [key,data]:globe.collect(aerialKeys))
                    aerial[world::AerialTile::slot(key)]=std::move(data);
                simulatorView->setAerialWindow(aerial);
            }
            const double localRadius = tilePlanner.settings().localRadius_m;
            auto visibleTerrain = space ? std::vector<world::TileKey>{} :
                tilePlanner.streamTiles(eye,std::min(localRadius,terrainDistance_m),ahead);
            const float range=view.buildingRange_m;
            const bool roofs=range>0 && !space;
            const bool replan=modeChanged || visibleTerrain!=previousVisibleTerrain || (retry && view.destination);
            const auto transit=fast && replan ? tilePlanner.transitTiles(eye,*ahead) : world::TileStreamPlanner::Transit{};
            if(replan) {
                planned=true;
                auto active=visibleTerrain;
                world::residency::includeFine(active,elevationTiles);
                // Keep the dock datum available even if the player flies away immediately.
                if(!space && !simulatorView->terrainCalibrated()) {
                    const auto dock=world::tileFor(simulatorView->terrainOrigin(),tilePlanner.settings().localZoom);
                    if(std::ranges::find(active,dock)==active.end())
                        active.insert(active.begin()+std::min<size_t>(2,active.size()),dock);
                }
                elevationKeys=std::move(active);
                // The observer's z15 key is the renderer's UV origin, not
                // necessarily the tile most likely to arrive before we pass.
                simulatorView->evictTerrainTiles(elevationKeys);
                auto priority=elevationKeys;
                if(fast) world::residency::prioritize(priority,transit.elevation);
                else if(priority.size()>2) {
                    const auto broad=world::tileFor(eye,tilePlanner.settings().localZoom-4);
                    const auto it=std::find(priority.begin()+2,priority.end(),broad);
                    if(it!=priority.end()) std::rotate(priority.begin()+2,it,it+1);
                }
                elevationTiles.retarget(priority,{},preload.heights);
            }
            auto readyElevations=elevationTiles.collect(elevationKeys);
            for(auto& [key,data]:readyElevations)
                simulatorView->setElevationTile(std::move(data.decoded));
            bool routesChanged=false;
            if(replan || routeLimitsChanged || !readyElevations.empty()) {
                routeLimitsChanged=false;
                std::vector<world::routes::Area> areas;
                for(auto key:visibleTerrain) if(key.zoom==world::routes::elevationZoom) {
                    if(auto terrain=elevationTiles.get(key,true))
                        areas.push_back({key,terrain->decoded});
                }
                auto next=world::routes::requests(areas,routeLimits);
                routesChanged=next!=routeKeys;
                routeKeys=std::move(next);
            }
            const bool mapChanged=replan || routesChanged || range!=plannedRange || roofs!=plannedRoofs;
            if (mapChanged) {
                plannedRange=range;
                plannedRoofs=roofs;
                auto plan=world::planMaps(visibleTerrain,eye,ahead,range,roofs);
                // Building/airport consumers can request shared PBFs independently.
                // Only add route demand after delivery of its fine elevation.
                for(auto key:routeKeys) {
                    if(key.zoom!=world::routes::generalZoom+1 ||
                       std::ranges::find(plan.local,key)!=plan.local.end()) continue;
                    plan.local.push_back(key);
                    std::erase(plan.skyline,key);
                }
                mapKeys=std::move(plan.local);
                if(fast) world::residency::prioritize(mapKeys,transit.ground);
                depthKeys.clear();
                for(auto key:mapKeys) if(key.zoom==tilePlanner.settings().localZoom-2) {
                    const auto parent=world::DepthTile::parent(key);
                    if(std::ranges::find(depthKeys,parent)==depthKeys.end()) depthKeys.push_back(parent);
                }
                depths.retarget(depthKeys,{},preload.depths);
                for(auto& d:depthWindow)
                    if(d && std::ranges::find(depthKeys,d->key)==depthKeys.end()) d.reset();
                skylineKeys=world::residency::handoff(maps,outlines,mapKeys,plan.skyline,skyline,preload.ground,preload.skyline);
                nextOutlines={};
                const auto local=[&](auto key){return std::ranges::find(mapKeys,key)!=mapKeys.end();};
                for(auto* window:{&mapWindow,&buildingWindow,&horizonWindow})
                    for(auto& tile:*window) if(tile && !local(tile->key)) tile.reset();
            }
            if(replan) previousVisibleTerrain=std::move(visibleTerrain);
            if(!replan && retry) elevationTiles.request(elevationKeys);
            if(!mapChanged && retry) {
                depths.request(depthKeys);
                maps.request(mapKeys);
            }
            for(auto& [key,tile]:depths.collect(depthKeys))
                depthWindow[world::DepthTile::slot(key)]=std::move(tile);
            simulatorView->setDepthWindow(depthWindow);
            auto readyMaps=maps.collect(mapKeys);
            for (auto& [key,loaded] : readyMaps) {
                auto& tile=loaded.decoded;
                if(loaded.online && tile && (routeLimits.road!=tile->routeLimits.road ||
                                            routeLimits.rail!=tile->routeLimits.rail)) {
                    routeLimits=tile->routeLimits;
                    routeLimitsChanged=true;
                }
                if(key.zoom==tilePlanner.settings().localZoom-4) {
                    horizonWindow[world::horizonSlot(key)]=std::move(tile);
                    continue;
                }
                auto& window=key.zoom==tilePlanner.settings().localZoom-1 ? buildingWindow : mapWindow;
                window[world::MapTile::slot(key)]=std::move(tile);
                world::footprintSlot(skyline,key).reset();
            }
            // Batch completions and retries. Do not lock hundreds of
            // individual tile handles on every rendered frame.
            const auto now=std::chrono::steady_clock::now();
            if(!skylineKeys.empty() && (retry || now>=nextOutlines)) {
                nextOutlines=now+std::chrono::milliseconds(200);
                if(retry) outlines.request(skylineKeys);
                for(auto& [key,tile]:outlines.collect(skylineKeys))
                    world::footprintSlot(skyline,key)=std::move(tile);
            }
            simulatorView->setMapWindow(mapWindow,buildingWindow,horizonWindow,skyline);
            if(arrivalWindow) {
                preload.collect(*arrivalWindow,elevationTiles,maps,depths,outlines);
                simulatorView->setArrivalWindow(preloadId,preload.heights,*arrivalWindow);
            }
            // Only transfer immutable handles here, including during play.
            const bool menu = simulatorView->inMainMenu();
            if(view.destination) {
                if(auto height=preload.elevation(*view.destination,elevationTiles))
                    simulatorView->destinationElevation(*height);
            }
            // A stationary, complete window needs no per-frame cache work.
            // The one-second retry covers motion within the same tile plan
            // and submissions deferred by a saturated disk queue.
            if(replan || retry || !readyMaps.empty() || !readyElevations.empty())
                terrainCache.publish(elevationKeys,eye,terrainDistance_m,{},elevationTiles,maps);
            if (menu) {
                simulatorView->setMapPreload(elevationTiles.deliveredCount() + maps.deliveredCount() + depths.deliveredCount(),
                                         elevationKeys.size() + mapKeys.size() + depthKeys.size());
            }
            simulatorView->setTerrainLod(space ? 4 : 0);
        };
        streamTerrain();
        auto& workshopPower = active.power;
        simulatorView->restoreReceiver(preferences.powered,workshopPower,preferences.tuning);
        std::array<std::unique_ptr<workshops::Stand>,world::workshopLocations.size()> parked;
        const auto radioPath = [&](std::size_t site) {
            return config / ("radio-" + std::string(world::workshopLocation(site).id) + ".cfg");
        };
        // A cancelled or superseded flight must never start a worker on a
        // parked engine or change the departure stand. Only read parked state
        // here. All swaps and coupling changes stay on the application thread.
        struct PreparedStand {
            std::unique_ptr<workshops::Stand> fresh;
            std::unique_ptr<CFD_simulation> flow;
        };
        const auto prepareStand=[&](std::size_t next,double period) {
            PreparedStand result;
            const auto* stand=parked[next].get();
            if(!stand) {
                const auto id=workshops::defaultEngine(avatarOptions.engine,next);
                auto receiver=workshops::Radio::preset(next);
                if(std::filesystem::exists(radioPath(next)))
                    receiver=workshops::Radio::from(AudioPreferences::load(radioPath(next)));
                auto& fresh=result.fresh;
                fresh=std::make_unique<workshops::Stand>(id,stockEngine(id),receiver);
                fresh->engine=createEngine(fresh->profile,fresh->editor,period);
                fresh->paused=fresh->engine.getEngineLayout()->incomplete;
                stand=fresh.get();
            }
            result.flow=buildAirflow(stand->profile,stand->engine);
            result.flow->setAtmosphere(stand->air);
            return result;
        };
        std::optional<std::size_t> requestedStand;
        std::size_t preparing=0;
        std::future<PreparedStand> preparation;
        std::jthread retiringAirflow;
        const auto saveAudio = [&] {
            if (baseline) return true;
            const auto site = simulatorView->workshopLocationIndex();
            if (!site) return preferences.save(preferencesPath);
            // The startup file always contains the home receiver, even when
            // quitting abroad. Mixer preferences apply at every workshop.
            auto shared = preferences;
            parked[0]->radio.apply(shared);
            return preferences.save(radioPath(site)) && shared.save(preferencesPath);
        };
        bool radioOn = preferences.powered;
        engine.setWorkshopRadio(radioOn);
        engine.setWorkshopPower(workshopPower);
        {
            auto preview = engine.getSceneState(profile.exhaustPipes, profile.tailpipes, false);
            preview.model = profile.model;
            const DashboardData menu;
            auto previousMenuFrame = std::chrono::steady_clock::now();
            while (simulatorView->inMainMenu() && simulatorView->isOpen()) {
                streamTerrain();
                // Terrain and water blends use frame time even before the
                // simulation starts, just as they do in the pause menu.
                const auto now = std::chrono::steady_clock::now();
                const float elapsed = std::chrono::duration<float>(now - previousMenuFrame).count();
                previousMenuFrame = now;
                simulatorView->readControls(gui, 0, false, elapsed);
                if (simulatorView->inMainMenu() && simulatorView->isOpen()) simulatorView->draw(preview, gui, menu);
            }
            if (!simulatorView->isOpen()) return 0;
        }
        std::filesystem::path currentAvatar;
        {
            std::error_code error;
            const auto startAvatar = avatarOptions.avatar.empty()
                ? resources / "assets/engineer_girl.vrm" : avatarOptions.avatar;
            if (!startAvatar.empty()) {
                currentAvatar = std::filesystem::weakly_canonical(startAvatar, error);
            }
        }

        // The engine is fully assembled: from here on it runs in real time on its own work thread.
        if (baseline) {
            engine.enableWorkerTiming();
            engine.setFuelPumpEnabled(true);
            engine.setThrottle(.75f);
            engine.setMixture(.8f);
            engine.setRadiatorOpening(1);
            for (std::size_t i=0; i<engine.getMagnetoCount(); ++i) engine.setMagnetoEnabled(i,true);
            const float omega=1200.f*std::numbers::pi_v<float>/30;
            engine.getCrankshaft()->setSpeed_rad_s(omega);
            engine.getDriveshaft()->setSpeed_rad_s(omega/profile.ratio);
        }
        airflow->start();
        paused = engine.getEngineLayout()->incomplete;
        if (!paused) startEngine(engine);
        const bool interactiveAudio=!baseline || avatarOptions.liveEntry || avatarOptions.measureLive;
        audio.setLiveContinuity(interactiveAudio && !paused);
        audio.start(engine, samplePeriod_s, profile.exhaustPipes, profile.hubX_m);
        bool resumeAfterMenu = false;
        int starterSwitch = 0;
        bool overspeed = false;
        float overspeedRPM = 0;                       // crank speed averaged over the firing pulses
        double overspeedSampleTime_s = 0;
        auto& volume = preferences.master;
        auto& ambience = preferences.ambience;
        auto& liveRadio = preferences.live;
        auto& radioLocation = preferences.location;
        auto& muted = preferences.muted;
        {
            const auto location = simulatorView->workshopLocation();
            radioLocation = {location.latitude_deg, location.longitude_deg};
        }
        double flowStartTime_s = 0;
        double flowStartMass_kg = 0;
        double flowStartFuel_kg = 0;
        float carburettorFlow_kg_s = 0;
        float fuelFlow_kg_s = 0;
        DashboardData data;
        data.exhaustPressureSamplePeriod_s = samplePeriod_s;
        data.manifoldPressure_kPa = data.exhaustTemperature_K = std::numeric_limits<float>::quiet_NaN();
        auto previousFrame = std::chrono::steady_clock::now();

        auto baselineStart = previousFrame;
        const bool hangarTest = baseline && std::getenv("ENGINE_TEST_HANGAR_EXIT") != nullptr;
        cycle::ScenePlayback<float> scenePlayback;
        bool injectedStall = false, recoveringFromStall = false;
        const bool compareViews=baseline && std::getenv("ENGINE_TEST_WORKSHOP_COMPARE");
        const bool inspectRoutes=compareViews && std::string_view(std::getenv("ENGINE_TEST_WORKSHOP_COMPARE"))=="routes";
        const bool aggregateOnly=compareViews && !avatarOptions.debugFps;
        const bool waitForTraffic=compareViews && !inspectRoutes &&
            std::string_view(std::getenv("ENGINE_TEST_WORKSHOP_COMPARE"))=="loaded";
        std::optional<double> comparisonStart;
        struct Window {
            double seconds=0;
            std::vector<float> durations;
        };
        std::array<Window,2> windows{};
        if (baseline) std::puts("baseline,wall_s,frame_ms,stand_sim_s,stand_skip_s,stand_backlog_s,"
            "stand_busy_s,stand_steps,stand_rpm,road_sim_s,road_skip_s,road_backlog_s,road_busy_s,"
            "road_steps,road_rpm,speed_m_s,driving,airflow_s,traffic,terrain_revision,audio_open,underruns,"
            "sample_wall_s,audio_rate_Hz,after_stall,road_solver,road_fuel_kg,road_mount_roll_rad,"
            "road_vertical_Ns,road_roll_Nms,road_output_J,road_cells,road_tick_us,road_max_tick_us,"
            "road_scaled_steps,road_scaled_us,road_rest_s,stand_replay_s,road_policy,stand_solver,road_credit_s");
        if(avatarOptions.measureLive || avatarOptions.liveEntry)
            std::puts("live,wall_s,frame_id,deadline_miss,queue_ms,min_queue_ms,starvations,input_dispatch_ms,detail,"
                      "stand_tick_us,stand_scaled_steps,stand_changes,vehicle_bridged_samples");
        while (simulatorView->isOpen()) {
            const auto now = std::chrono::steady_clock::now();
            const float frameTime_s = std::chrono::duration<float>(now - previousFrame).count();
            previousFrame = now;
            const double frameSimulation_s = engine.getSimulatedTime_s();
            const bool wasInMenu = simulatorView->inMainMenu();
            const auto deliveries=simulatorView->deliveryGeneration();
            const bool wasGuided=simulatorView->guidedFlight();
            auto input = simulatorView->readControls(gui, engine.getMagnetoCount(),
                                                  engine.getCoolantState().has_value(), frameTime_s);
            if (!simulatorView->isOpen()) break;
            const bool inMenu = simulatorView->inMainMenu();
            if (!wasInMenu && inMenu) {
                resumeAfterMenu = !paused && !failed;
                input.togglePause = resumeAfterMenu;
            } else if (wasInMenu && !inMenu) {
                input.togglePause = std::exchange(resumeAfterMenu, false);
            }

            // The console and desk are locked during a sweep. Preserve workshop
            // controls (camera, avatar, sound, radio); the test owns its air sample.
            if (capture.active()) input.atmosphere.reset();
            if (input.atmosphere) air = *input.atmosphere;
            if (input.planetViewToggle) simulatorView->togglePlanetOverview();
            if (input.useRealTime || input.localTime) simulatorView->setLocalTime(input.localTime);
            const auto current=simulatorView->workshopLocationIndex();
            if(wasGuided && !simulatorView->guidedFlight()) destination.clear();
            std::optional<std::size_t> arrived;
            if (input.flyTo) {
                requestedStand.reset();
                simulatorView->flyTo(input.flyTo->location);
                destination = input.flyTo->name;
            } else if(input.workshopLocationChange || input.returnToWorkshop) {
                const auto index=world::workshopDestination(current,input.workshopLocationChange);
                if(index==current && !simulatorView->planetOverview() && !simulatorView->standInBackground())
                    simulatorView->teleportWorkshop(current);
                else {
                    const auto& site=world::workshopLocation(index);
                    if(index!=current) requestedStand=index;
                    else requestedStand.reset();
                    simulatorView->flyTo(site.coordinate,index);
                    destination=site.name;
                }
            } else arrived=simulatorView->advanceFlight(frameTime_s);
            // Keep at most one preparation in flight. Discard stale work only
            // when ready, since destroying a running async future would block input.
            if(!simulatorView->guidedFlight() && !arrived) requestedStand.reset();
            if(preparation.valid() && requestedStand!=preparing && arrived!=preparing &&
               preparation.wait_for(std::chrono::seconds(0))==std::future_status::ready)
                preparation={};
            if(requestedStand && !arrived && !preparation.valid()) {
                preparing=*requestedStand;
                try {
                    preparation=std::async(std::launch::async,prepareStand,preparing,samplePeriod_s);
                } catch(const std::system_error&) {
                    requestedStand.reset(); // Fall back to preparing at arrival.
                }
            }
            // Only a presented arrival may transfer the stand, even if a menu
            // selection was replaced or cancelled during the approach.
            if(arrived && *arrived==current) simulatorView->teleportWorkshop(current);
            else if(arrived) try {
                const auto next=*arrived;
                // Validate the new stand before leaving the old one.
                auto ready=preparation.valid() && preparing==next ?
                    preparation.get() : prepareStand(next,samplePeriod_s);
                auto& arrival=parked[next];
                if(ready.fresh) arrival=std::move(ready.fresh);
                auto nextAirflow=std::move(ready.flow);
                startExhaustRecording(arrival->engine,arrival->profile,samplePeriod_s);
                active.drawing = gui.drawing();
                active.radio = workshops::Radio::from(preferences);
                if (savePending) savePending = !saveAudio();
                simulatorView->teleportWorkshop(next);
                // Never move an engine while a worker can still read it.
                audio.stop();
                if (!stopEngine(engine).empty()) failed=true;
                engine.setPropellerAirflowCoupling(nullptr);
                // The solver owns its remaining step and its detached coupling.
                // Let it finish without holding up the listener or camera.
                try {
                    retiringAirflow=std::jthread([old=std::move(airflow)] { old->stop(); });
                } catch(const std::system_error&) {
                    // The captured solver's destructor joins it on launch failure.
                }
                std::swap(active,*arrival);
                parked[current]=std::move(arrival);
                airflow=std::move(nextAirflow);
                engine.setPropellerAirflowCoupling(airflow->getCoupling());
                active.radio.apply(preferences);
                radioOn=preferences.powered;
                simulatorView->restoreReceiver(radioOn,workshopPower,preferences.tuning);
                engine.setWorkshopRadio(radioOn);
                engine.setWorkshopPower(workshopPower);
                engine.setAtmosphere(air);
                airflow->start();
                if (!paused && !failed) startEngine(engine);
                audio.start(engine,samplePeriod_s,profile.exhaustPipes,profile.hubX_m);
                audioRate.settle();
                gui.restoreDrawing(profile.name,active.drawing);
                gui.clearHistory();
                simulatorView->restoreSelection(editor.relocate(*engine.getEngineLayout()));
                starterSwitch=0;
                overspeed=false;
                overspeedRPM=0;
                overspeedSampleTime_s=flowStartTime_s=engine.getSimulatedTime_s();
                flowStartMass_kg=engine.getPipeConnectionTransferredMass_kg(profile.throttle);
                flowStartFuel_kg=engine.getTotalFuelConsumed_kg();
                carburettorFlow_kg_s=fuelFlow_kg_s=0;
                data.manifoldPressure_kPa=data.exhaustTemperature_K=std::numeric_limits<float>::quiet_NaN();
                status=simulatorView->workshopLocationName()+" / "+profile.name;
            } catch (const std::exception& error) {
                destination.clear();
                status=std::string("Workshop transfer failed: ")+error.what();
                simulatorView->showTravelError(status);
            }
            if (!simulatorView->remoteFlight() && !simulatorView->guidedFlight()) destination.clear();
            // A guided flight can rebase during input without discarding any geographic data.
            if (deliveries!=simulatorView->deliveryGeneration()) {
                weather.setLocation(simulatorView->terrainCenter());
                simulatorView->setWeather({});
                elevationTiles.resetDelivery();
                maps.resetDelivery();
                outlines.resetDelivery();
                depths.resetDelivery();
                skyline.fill({});
                mapWindow = {};
                buildingWindow = {};
                depthWindow = {};
                horizonWindow = {};
                previousVisibleTerrain.clear();
                planned=false;
            }
            weather.follow(simulatorView->terrainCenter());
            const auto workshopListener = simulatorView->audioListener();
            audio.setListener(workshopListener);
            const auto listener = simulatorView->vehicleListener(workshopListener);
            audio.setLiveContinuity(interactiveAudio && !paused && !failed && !inMenu,
                                    simulatorView->standInBackground());
            const auto weatherNow = weather.sample();
            if (weatherNow.valid) {
                simulatorView->setWeather(weatherNow);
                air = weatherNow.atmosphere();
                engine.setAtmosphere(air);
                airflow->setAtmosphere(air);
                const float precipitation = std::max(weatherNow.precipitation_mm_h, weatherNow.snowfall_mm_h);
                const float rainLevel = std::clamp(precipitation / 8.0f, 0.0f, 1.0f);
                audio.setWeatherSound({.groundRain = rainLevel,
                    .roofRain = std::min(1.0f,1.15f*rainLevel)*workshopListener.proximity({},15,65)});
            } else {
                audio.setWeatherSound({});
            }
            // Exercise the first turn with startup geometry, then repeat with streamed scenery.
            if (!hangarTest || now-baselineStart >= std::chrono::seconds(8)) streamTerrain();
            if (input.profileStep) profiles.cycle(input.profileStep);
            if (input.deleteProfile) profiles.eraseSelected();
            if (input.startProfile && paused && !failed) input.togglePause = true;

            const auto chooseFile = [&](bool save) {
                return simulatorView->chooseEngineFile(save);
            };
            if (input.saveEngine) {
                try {
                    if (const auto file = chooseFile(true)) {
                        auto document = profile;
                        document.design = editor.getDesign();
                        document.layout = *engine.getEngineLayout();
                        // Keep estimated routes separate from the fitted scene.
                        // The saved physical inputs reproduce the fit on load.
                        if (!document.layout.incomplete && document.layout.pipes.size() == profile.layout.pipes.size())
                            for (std::size_t i = 0; i < document.layout.pipes.size(); ++i)
                                if (isGasPipe(document.layout.pipes[i].role))
                                    document.layout.pipes[i] = profile.layout.pipes[i];
                        document.drawing = gui.drawing();
                        document.ratio = engine.getTransmissionGearRatio();
                        document.throttleOpening = engine.getThrottle();
                        document.mixture = engine.getMixture();
                        propeller_controls::capture(engine, document);
                        engine_document::save(document, *file);
                        status = "Engine configuration saved";
                    }
                } catch (const std::exception& error) {
                    status = std::string("Save failed: ") + error.what();
                }
            }
            using Checkpoint = engine_editor::Checkpoint;
            using Kind = Checkpoint::Kind;
            const auto* target = history.target(input.historyStep);
            const auto snapshot = [&](Kind kind) {
                return Checkpoint{kind, editor, propeller_controls::Setup(profile), engine.getEngineLayout(),
                                  gui.drawing(), paused};
            };
            std::optional<Checkpoint> before;
            bool changed = false;
            bool rebuild = false;
            const bool restoreLayout = target && target->kind == Kind::layout;
            if (target) {
                before = snapshot(target->kind);
                if (target->kind == Kind::drawing) {
                    gui.restoreDrawing(profile.name, target->drawing);
                    changed = true;
                } else if (target->kind == Kind::propeller) {
                    input.applyPropeller = target->propeller.propeller;
                    input.appliedRatio = target->propeller.ratio;
                    input.appliedHubX_m = target->propeller.hubX;
                    input.appliedGovernorMaximum_rpm = target->propeller.maximumRPM;
                } else if (target->kind == Kind::design) rebuild = true;
            } else if (input.drawingBefore) {
                before = snapshot(Kind::drawing);
                before->drawing = std::move(*input.drawingBefore);
                changed = true;
            } else if (input.applyPropeller) before = snapshot(Kind::propeller);
            else if (input.editorStep || input.toolboxEdit || input.deleteSelection) before = snapshot(Kind::layout);
            // The editor dialog's arrows: a layout change goes into the running engine, a design change rebuilds it.
            std::optional<engine_editor::LayoutEdit> layoutEdit;
            if (input.editorStep) {
                const auto [row, step] = *input.editorStep;
                const auto action = editor.action(row);
                try {
                    if (const auto* adjustment = std::get_if<engine_editor::Adjustment>(&action)) {
                        layoutEdit = editor.edit(*adjustment, step);
                    } else if (const auto* parameter = std::get_if<engine_editor::DesignParameter>(&action)) {
                        before->kind = Kind::design;
                        editor.stepDesign(*parameter, step);
                        rebuild = true;
                    } else if (const auto* review = std::get_if<engine_editor::Panel::PhysicsAction>(&action)) {
                        if (editor.physicsAction(*review, step)) {
                            before->kind = Kind::design;
                            rebuild = true;
                        }
                    } else if (std::holds_alternative<engine_editor::Panel::ResetDesign>(action)) {
                        before->kind = Kind::design;
                        editor.resetDesign();
                        referencePropeller.restore(profile);
                        gui.restoreDrawing(profile.name, profile.drawing);
                        rebuild = true;
                    }
                } catch (const std::exception& error) {
                    status = error.what();
                }
            }
            if (input.applyPropeller && !input.engineChange && !input.loadEngine && !rebuild) try {
                const auto& next = *input.applyPropeller;
                // Resize only the wake grid. Construct it before changing the live engine.
                std::unique_ptr<CFD_simulation> resized;
                const float hubX = input.appliedHubX_m;
                const float inertia = target ? target->propeller.inertia : propeller_controls::resizedInertia(profile,hubX);
                const bool moved = hubX != profile.hubX_m;
                if (moved || next.diameter_m != profile.propeller.diameter_m) {
                    resized = std::make_unique<CFD_simulation>(test_stand::airflowSettings(
                        profile.model, next.diameter_m, test_stand::makeEngineer(profile.model, next.diameter_m),
                        *engine.getEngineLayout(), {}, next.spinner, hubX, next.hubGeometry()));
                    resized->setAtmosphere(air);
                    resized->start();
                }
                if (moved) engine.reconfigurePropeller(next,std::pair{hubX,inertia});
                else engine.reconfigurePropeller(next);
                active.stockDrawing=false;
                propeller_controls::setShaft(profile,hubX,inertia);
                if (resized) {
                    engine.setPropellerAirflowCoupling(resized->getCoupling());
                    airflow->stop();
                    airflow = std::move(resized);
                }
                if (input.appliedRatio != profile.ratio) engine.setTransmissionGearRatio(input.appliedRatio);
                airflow->setObstacleGroup(test_stand::spinnerObstacleGroup,
                    test_stand::spinnerObstacles(profile.hubX_m, next.diameter_m, next.spinner, next.hubGeometry()));
                if (!next.variablePitch) {
                    profile.pitchMode = PropellerPitchMode::manual;
                    profile.commandedOffset_rad = 0;
                } else {
                    propeller_controls::setGovernorMaximum(engine, profile, input.appliedGovernorMaximum_rpm);
                    if (!profile.propeller.variablePitch) engine.setPropellerPitchMode(profile.pitchMode);
                    propeller_controls::capture(engine, profile);
                }
                profile.ratio = input.appliedRatio;
                profile.propeller = next;
                audio.setPropeller(next.bladeCount,hubX);
                if (target) {
                    target->propeller.restore(profile);
                    if (next.variablePitch) {
                        engine.setPropellerGovernorEngineRPM(profile.governorRPM);
                        engine.setPropellerPitchMode(profile.pitchMode);
                        engine.setPropellerCommandedPitchOffset_rad(profile.commandedOffset_rad);
                    }
                }
                changed = true;
                status = "Propeller configuration applied";
                if (input.fitToBoat) {
                    auto fitted = profile;
                    fitted.design = editor.getDesign();
                    fitted.layout = *engine.getEngineLayout();
                    fitted.mixture = engine.getMixture();
                    propeller_controls::capture(engine,fitted);
                    simulatorView->fitBoat(fitted);
                    status = "Fitted to launch: " + fitted.name;
                }
            } catch (const std::exception& error) {
                status = error.what();
            }
            if (input.reset || input.engineChange || rebuild || input.loadEngine) try {
                std::optional<std::filesystem::path> file;
                std::optional<engine_document::Drawing> drawing;
                if (input.loadEngine) file = chooseFile(false);
                if (file) {
                    drawing.emplace(engine_document::loadDrawing(*file,input.inspectEngine));
                    if (auto* measured = std::get_if<engine_document::MeasuredAssembly>(&*drawing)) {
                        const bool resume = !paused && !failed;
                        simulatorView->inspect(std::move(*measured), resume);
                        input.togglePause = resume;
                        file.reset();  // Leave the engine, drawing and its undo stack intact.
                    }
                }
                if (!input.loadEngine || file) {
                    // Validate and build off to the side. A bad drawing must not stop
                    // the live engine, discard edits or disturb the audio worker.
                    const auto count = std::ptrdiff_t(engine_document::stockNames.size());
                    const auto nextIndex = std::size_t((std::ptrdiff_t(engineIndex) + input.engineChange + count) % count);
                    const bool replace = file || input.engineChange;
                    auto candidate = file ? std::get<EngineProfile>(std::move(*drawing)) : input.engineChange ? stockEngine(nextIndex) : profile;
                    auto nextEditor = replace ? engine_editor::Panel(candidate.design, candidate.physical) : target ? target->panel : editor;
                    candidate.physical = nextEditor.getPhysical();
                    if (target) target->propeller.restore(candidate);
                    auto message = replace ? candidate.name + " on the test stand"
                        : std::string(input.reset ? "Engine reset" : "Engine rebuilt to the new design");
                    auto nextEngine = createEngine(candidate, nextEditor, samplePeriod_s,&message);
                    nextEngine.setAtmosphere(air);
                    auto nextAirflow = createAirflow(candidate, nextEngine);
                    nextAirflow->setAtmosphere(air);
                    audio.stop();
                    stopEngine(engine);
                    airflow->stop();
                    engineIndex = nextIndex;
                    if(replace) active.stockDrawing=!file;
                    else if(rebuild || target) active.stockDrawing=false;
                    profile = std::move(candidate);
                    editor = std::move(nextEditor);
                    engine = std::move(nextEngine);
                    airflow = std::move(nextAirflow);
                    airflow->start();
                    status = std::move(message);
                    if (replace) {
                        history.clear();
                        before.reset();
                        referencePropeller = propeller_controls::Setup(profile);
                        gui.restoreDrawing(profile.name, profile.drawing);
                        gui.clearHistory();
                        rebuild = true;
                    }
                    engine.setWorkshopRadio(radioOn);
                    engine.setWorkshopPower(workshopPower);
                    if (target) gui.restoreDrawing(profile.name, target->drawing);
                    paused = engine.getEngineLayout()->incomplete || (target && target->paused);
                    if (!paused) startEngine(engine);
                    audio.start(engine, samplePeriod_s, profile.exhaustPipes, profile.hubX_m);
                    audioRate.settle();
                    changed = rebuild && !replace;
                    failed = overspeed = false;
                    starterSwitch = 0;
                    overspeedRPM = 0;
                    overspeedSampleTime_s = 0;
                    flowStartTime_s = flowStartMass_kg = flowStartFuel_kg = 0;
                    carburettorFlow_kg_s = fuelFlow_kg_s = 0;
                    data.manifoldPressure_kPa = data.exhaustTemperature_K = std::numeric_limits<float>::quiet_NaN();
                }
            } catch (const std::exception& error) {
                if (before && before->kind == Kind::design) {
                    editor = before->panel;
                    before->propeller.restore(profile);
                    gui.restoreDrawing(profile.name, before->drawing);
                }
                status = std::string("Engine not changed: ") + error.what();
            }
            std::optional<engine_editor::DeleteEdit> deletion;
            if (input.deleteSelection && !input.schematicSelection && !input.toolboxEdit && !input.editorStep
                    && !input.reset && !input.engineChange) {
                editor.follow(*engine.getEngineLayout(), simulatorView->getSelection());
                deletion = editor.deletion();
                if (!deletion) status = "Select a component to delete";
            }
            if (layoutEdit || input.toolboxEdit || deletion || restoreLayout) {
                // Apply the new layout to both the engine and the test stand's airflow.
                audio.stop();
                const bool running = !paused && !failed;
                if (running) {
                    if (auto error = stopEngine(engine); !error.empty()) {
                        status = std::move(error);
                        failed = true;
                    }
                }
                try {
                    auto layout = restoreLayout ? *target->layout : *engine.getEngineLayout();
                    if (layoutEdit) engine_editor::apply(layout, *layoutEdit);
                    if (input.toolboxEdit) engine_editor::apply(layout, *input.toolboxEdit);
                    const auto removed = deletion ? engine_editor::apply(layout, *deletion)
                                                  : std::vector<engine_editor::PartRef>{};
                    const auto vessels = engine.setLayout(std::move(layout));
                    active.stockDrawing=false;
                    if (restoreLayout) {
                        editor = target->panel;
                        gui.restoreDrawing(profile.name, target->drawing);
                        paused = target->paused;
                    }
                    if (engine.getEngineLayout()->incomplete) paused = true;
                    if (layoutEdit) editor.record(*layoutEdit);
                    if (input.toolboxEdit) editor.record(*input.toolboxEdit);
                    if (deletion) {
                        editor.record(*deletion);
                        gui.removeSchematicParts(removed, vessels);
                    }
                    airflow->stop();
                    airflow = createAirflow(profile, engine);
                    airflow->setAtmosphere(air);
                    airflow->start();
                    changed = true;
                    status = deletion ? "Component deleted"
                        : input.toolboxEdit ? "Toolbox component or connection added"
                        : std::format("Layout changed ({} change(s) to the design)", editor.editCount());
                } catch (const std::exception& error) {
                    status = error.what();
                }
                if (!paused && !failed) {
                    startEngine(engine);
                }
                audio.start(engine, samplePeriod_s, profile.exhaustPipes, profile.hubX_m);
                audioRate.settle();
            }
            if (before && changed) {
                history.commit(std::move(*before), input.historyStep);
                if (input.historyStep) status = input.historyStep < 0 ? "Edit undone" : "Edit redone";
            }
            data.canUndo = history.target(-1) != nullptr;
            data.canRedo = history.target(1) != nullptr;
            data.incomplete = engine.getEngineLayout()->incomplete;
            if (restoreLayout || layoutEdit || input.toolboxEdit || deletion || rebuild || input.reset || input.engineChange != 0) {
                simulatorView->restoreSelection(editor.relocate(*engine.getEngineLayout()));
            }
            if (input.avatarChange != 0) {
                const auto avatars = findAvatars(avatarOptions.avatar);
                if (avatars.empty()) {
                    status = "No .vrm avatars found - put some into " + (userData / "avatars").string();
                } else {
                    // The one after (or before) the current avatar, wrapping round
                    const auto current = std::ranges::find(avatars, currentAvatar);
                    const auto count = std::ptrdiff_t(avatars.size());
                    const std::ptrdiff_t index = current == avatars.end()
                                                     ? (input.avatarChange > 0 ? 0 : count - 1)
                                                     : ((current - avatars.begin() + input.avatarChange) % count
                                                        + count) % count;
                    const auto next = avatars.begin() + index;
                    currentAvatar = *next;   // a model that fails to load is skipped next time
                    if (const auto error = simulatorView->loadAvatar(*next); error.empty()) {
                        status = "Avatar: " + displayName(simulatorView->getAvatarName(), *next);
                    } else {
                        status = "Avatar " + next->filename().string() + ": " + error;
                    }
                }
            }
            if (input.togglePause && !failed && !data.incomplete) {
                if (paused) {
                    startEngine(engine);
                    audioRate.settle();
                } else {
                    status = stopEngine(engine);
                    failed = !status.empty();
                }
                paused = !paused && !failed;
            }
            const bool contact = input.switchClicked || input.toggleBatteryMaster || input.toggleGroundPower
                || input.toggleGeneratorField || input.toggleElectricDevice || !input.toggledMagnetos.empty()
                || input.toggleAllMagnetos || input.toggleGovernor || input.toggleSupercharger
                || input.toggleSuperchargerGear || input.toggleSlowCrank || input.starterSwitch != starterSwitch
                || input.toggleTipVortexSound || input.togglePropwashSound || input.toggleMute
                || input.supplyControl == ControlInput::SupplyControl::lamp;
            try {
                applyControls(engine, input, starterSwitch, profile);
            } catch (const std::exception& error) {
                status = error.what();
            }
            // Average over firing pulses; the warning stays lit until the engine is back below the green arc's top.
            try {
                const double simulatedTime_s = engine.getSimulatedTime_s();
                const float sampleInterval_s = float(std::max(0.0, simulatedTime_s - overspeedSampleTime_s));
                overspeedSampleTime_s = simulatedTime_s;
                overspeedRPM += (engine.getCranckshaftRPM() - overspeedRPM)
                              * std::min(1.0f, sampleInterval_s / overspeedAveragingTime_s);
                const float crankRPM = overspeedRPM;
                if (crankRPM > profile.ranges.overspeedWarning_rpm) {
                    overspeed = true;
                } else if (crankRPM < profile.ranges.tachometerGreenTo_rpm) {
                    overspeed = false;
                }
            } catch (const std::exception& error) {
                status = error.what();
            }
            applyVolume(audio, input, volume, muted);
            if (input.toggleLiveRadio) liveRadio = !liveRadio;
            if (input.radioLatitude) radioLocation.latitude = *input.radioLatitude;
            if (input.radioLongitude) radioLocation.longitude = *input.radioLongitude;
            if (input.ambiencePosition) ambience = std::clamp(*input.ambiencePosition, 0.f, 1.f);
            if (contact && !muted) audio.switchClick(paused || failed);
            if (input.audioBufferChange != 0) {
                audioRate.settle();   // the device reopens with an empty queue
            }
            // Audio sample rate: the dashboard sets the ceiling, the governor lowers it while the sound would stutter.
            {
                const std::size_t previousLevel = audioRate.getLevel();
                int change = 0;
                if (input.audioSampleRateChange != 0) {
                    const auto ceiling = std::clamp<std::ptrdiff_t>(
                        std::ptrdiff_t(audioRate.getCeiling()) - input.audioSampleRateChange, 0,
                        std::ptrdiff_t(audioSampleRates_Hz.size()) - 1);
                    audioRate.setCeiling(std::size_t(ceiling));
                } else if (!paused && !failed) {
                    const float reserve=audio.takeLowestQueueFill();
                    change = interactiveAudio ? audioRate.updateLive(frameTime_s,reserve) :
                        audioRate.update(frameTime_s,reserve,engine.getSkippedRealTime_s());
                }
                if (audioRate.getLevel() != previousLevel) {
                    // Switch the consumer clock without stopping or retiming the stand.
                    samplePeriod_s = 1 / audioSampleRates_Hz[audioRate.getLevel()];
                    audio.stop();
                    startExhaustRecording(engine, profile, samplePeriod_s);
                    audio.start(engine, samplePeriod_s, profile.exhaustPipes, profile.hubX_m);
                    data.exhaustPressureSamplePeriod_s = samplePeriod_s;
                    if (!failed) {
                        const double rate_kHz = audioSampleRates_Hz[audioRate.getLevel()] / 1000;
                        status = change < 0   ? std::format("Audio rate lowered to {:.3g} kHz to keep the sound smooth", rate_kHz)
                                 : change > 0 ? std::format("Audio rate raised back to {:.3g} kHz", rate_kHz)
                                              : std::format("Audio rate {:.3g} kHz", rate_kHz);
                    }
                }
            }
            if (!paused && !failed && !engine.isWorkThreadRunning()) {
                status = stopEngine(engine);
                failed = true;
            }
            if (const auto audioError = audio.getError(); !audioError.empty()) {
                status = audioError;
            }

            if (input.startProfile && !failed && !paused) {
                capture.begin(engine, air, profile.name, profile.ranges, profile.intake);
            }
            if (capture.active()) {
                if (failed || input.cancelProfile) {
                    capture.restore(engine, air);
                    if (!failed) status = "Performance capture cancelled";
                } else if (capture.advance(engine, air, profiles)) {
                    gui.showProfiles();
                }
            }
            engine.setAtmosphere(air);
            airflow->setAtmosphere(air);
            data.air = air;
            data.capture = capture.progress();
            data.profiles = &profiles;

            // Readings: consistent snapshots of the pipes, flows averaged over whole intake pulses
            data.engineName = profile.name;
            data.propellerDesign = profile.propeller;
            data.hubX_m = profile.hubX_m;
            data.shaftStart_m = propeller_controls::shaftStart(profile);
            data.pullStarter = profile.starter && profile.starter->pullDuration_s > 0;
            data.independentIgnition = !profile.electrical && !profile.inertiaStarter;
            data.ranges = profile.ranges;
            // Expand only the displayed scale; the design's red arc and warning stay put.
            if (profile.propeller.variablePitch && data.ranges.governorMaximum_rpm > data.ranges.tachometerMaximum_rpm) {
                auto& ranges = data.ranges;
                while (ranges.governorMaximum_rpm > 12 * ranges.tachometerStep_rpm) ranges.tachometerStep_rpm *= 2;
                ranges.tachometerMaximum_rpm = std::ceil(ranges.governorMaximum_rpm / ranges.tachometerStep_rpm)
                                             * ranges.tachometerStep_rpm;
            }
            data.simulatedTime_s = engine.getSimulatedTime_s();
            data.skippedRealTime_s = engine.getSkippedRealTime_s();
            data.crankshaftRPM = engine.getCranckshaftRPM();
            data.engineBlockPose = engine.getEngineBlockPose();
            data.propellerRPM = engine.getDriveshaftRPM();
            data.power_kW = engine.getDriveshaftLoadPower_W() / 1000;
            // Air through the carburettor throat and fuel metered by the main jet, averaged over the same window
            const double carburettorMass_kg = engine.getPipeConnectionTransferredMass_kg(profile.throttle);
            const double fuelConsumed_kg = engine.getTotalFuelConsumed_kg();
            if (data.simulatedTime_s - flowStartTime_s >= flowAveragingTime_s) {
                const double interval_s = data.simulatedTime_s - flowStartTime_s;
                carburettorFlow_kg_s = float((carburettorMass_kg - flowStartMass_kg) / interval_s);
                fuelFlow_kg_s = float((fuelConsumed_kg - flowStartFuel_kg) / interval_s);
                flowStartTime_s = data.simulatedTime_s;
                flowStartMass_kg = carburettorMass_kg;
                flowStartFuel_kg = fuelConsumed_kg;
            }
            data.fuelFlow_kg_h = std::max(0.0f, fuelFlow_kg_s) * 3600;
            if (fuelFlow_kg_s > 1e-7f && carburettorFlow_kg_s > 0) {
                data.airFuelRatio = carburettorFlow_kg_s / fuelFlow_kg_s;
            } else {
                // Engine stopped or no flow measured yet: the carburettor's metered ratio
                const float fuelFraction = engine.getMixtureFuelMassFraction();
                data.airFuelRatio = fuelFraction > 0 ? (1 - fuelFraction) / fuelFraction : 0;
            }
            data.fuelReserve_kg = engine.getFuelTank_kg() + engine.getFloatBowlFuel_kg();
            data.fuelCapacity_kg = engine.getFuelTankCapacity_kg();
            const float frameDamping_s = paused ? 0.0f : frameTime_s;
            data.manifoldPressure_kPa = smooth(data.manifoldPressure_kPa,
                                               engine.getPipeComponentState(profile.intake).getPressure_kPa(),
                                               frameDamping_s);
            data.exhaustTemperature_K = smooth(data.exhaustTemperature_K,
                                               meanExhaustTemperature_K(engine, profile.exhaustPipes), frameDamping_s);
            float headTemperature_K = 0;
            for (const auto& cylinder : profile.layout.cylinders) {
                headTemperature_K +=
                    engine.getPipeComponentState(cylinder.chamberPipe).getWallTemperature_Kelvin();
            }
            data.cylinderHeadTemperature_K = headTemperature_K / float(profile.layout.cylinders.size());
            const auto oil = engine.getLubricationState();
            data.hasLubricationSystem = oil.has_value();
            if (oil) {
                data.oilTemperature_K = oil->oilTemperature_K;
                data.oilPressure_kPa = oil->oilPressure_kPa;
                data.oilTank = {oil->inventory.level(), oil->inventory.rate()};
            } else {
                data.oilTemperature_K = data.oilPressure_kPa = std::numeric_limits<float>::quiet_NaN();
            }
            const auto coolant = engine.getCoolantState();
            data.hasCoolingSystem = coolant.has_value();
            data.radiatorFlow_m3_s = coolant ? coolant->radiatorFlow_m3_s : 0.0f;
            data.radiatorOpening = coolant ? coolant->radiatorOpening : 0.0f;
            data.coolantBoiling = coolant && coolant->boiling;
            if (coolant) data.coolantTank = {coolant->inventory.level(), coolant->inventory.rate()};
            if (const auto charge = engine.getChargeCoolingState()) {
                data.coolantTank.level = std::min(data.coolantTank.level, charge->inventory.level());
                data.coolantTank.loss_kg_s += charge->inventory.rate();
            }
            data.coolantTemperature_K = coolant ? coolant->temperature_K : std::numeric_limits<float>::quiet_NaN();
            data.throttle = engine.getThrottle();
            data.diesel = profile.diesel.has_value();
            data.mixture = engine.getMixture();
            data.audio.volume = volume;
            data.audio.ambience = ambience;
            data.audio.liveRadio = liveRadio;
            data.audio.radioLocation = radioLocation;
            data.audio.muted = muted;
            data.audio.tipVortexSound = audio.isTipVortexSoundEnabled();
            data.audio.propwashSound = audio.isPropwashSoundEnabled();
            data.audio.available = audio.isPlaybackAvailable();
            data.audio.buffer_ms = float(audio.getBufferLatency_s() * 1000);
            data.audio.sampleRate_kHz = float(audioSampleRates_Hz[audioRate.getLevel()] / 1000);
            data.audio.sampleRateReduced = audioRate.isReduced();
            {
                const auto location = simulatorView->terrainCenter();
                const auto sun = simulatorView->solarPosition();
                data.world.location = simulatorView->remoteFlight() ? (destination.empty() ? "Free flight" : destination)
                                                                 : simulatorView->workshopLocationName();
                data.world.latitude = location.latitude_deg;
                data.world.longitude = location.longitude_deg;
                data.world.clock = simulatorView->localTime();
                data.world.solarElevation_deg = float(sun.elevation_deg);
                data.world.locationIndex = simulatorView->workshopLocationIndex();
                data.world.locationCount = simulatorView->workshopLocationCount();
                const auto weatherNow = weather.sample();
                data.world.weatherStatus = weather.status();
                data.world.weatherValid = weatherNow.valid;
                if (weatherNow.valid) {
                    data.world.temperature_C = weatherNow.temperature_C;
                    data.world.relativeHumidity = weatherNow.relativeHumidity;
                    data.world.pressure_kPa = weatherNow.pressure_kPa;
                    data.world.windSpeed_m_s = weatherNow.windSpeed_m_s;
                    data.world.windDirection_deg = weatherNow.windDirection_deg;
                    data.world.cloudCover = weatherNow.cloudCover;
                    data.world.precipitation_mm_h = weatherNow.precipitation_mm_h;
                    data.world.snowfall_mm_h = weatherNow.snowfall_mm_h;
                    data.world.weatherValid = true;
                }
                data.world.planetOverview = simulatorView->planetOverview();
                data.world.freeCamera = simulatorView->inFreeCamera();
            }
            data.starterSwitch = starterSwitch;
            data.overspeed = overspeed;
            data.slowCrank = engine.isCrankingDriveEngaged();
            data.supercharger.reset();
            if (const auto blower = engine.getSuperchargerStatus()) {
                const auto drive = engine.getSuperchargerParameters();
                data.supercharger = SuperchargerReading{.fixedDrive = drive.fixedDrive, .permanentDrive = drive.permanentDrive,
                                                        .singleStage = drive.stageCount == 1,
                                                        .engaged = blower->engaged,
                                                        .highGear = blower->highGear,
                                                        .slipping = blower->slipping,
                                                        .impellerRPM = blower->impellerSpeed_rpm,
                                                        .inletPressure_kPa = blower->inletPressure_kPa,
                                                        .interstagePressure_kPa = blower->interstagePressure_kPa,
                                                        .deliveryPressure_kPa = blower->deliveryPressure_kPa,
                                                        .power_kW = blower->gasPower_W / 1000};
            }
            data.inertiaStarter.reset();
            if (const auto starter = engine.getInertiaStarterStatus()) {
                const auto parameters = engine.getInertiaStarterParameters();
                data.inertiaStarter = InertiaStarterReading{
                    .flywheelRPM = starter->flywheelSpeed_rpm,
                    .flywheelFraction = starter->flywheelSpeed_rpm / parameters.motorNoLoadSpeed_rpm,
                    .winding = starter->phase == InertiaStarterPhase::winding,
                    .meshed = starter->phase == InertiaStarterPhase::meshed,
                    .slipping = starter->slipPower_W > 1};
            }
            data.electrics.reset();
            data.instrumentBusPowered = true;
            if (radioOn != simulatorView->isRadioOn() || workshopPower != simulatorView->workshopPower()) {
                workshopPower = simulatorView->workshopPower();
                if (!muted && radioOn != simulatorView->isRadioOn()) audio.switchClick(paused || failed);
                radioOn = simulatorView->isRadioOn();
                engine.setWorkshopRadio(radioOn);
                engine.setWorkshopPower(workshopPower);
            }
            preferences.powered = radioOn;
            preferences.radioVolume = workshopPower.volume;
            data.workshopPower = workshopPower;
            // Stands without an engine electrical system still have a
            // mains-powered workshop receiver. Modelled buses override it.
            float radioSupply = 1;
            if (const auto electrics = engine.getElectricalStatus()) {
                const auto parameters = engine.getElectricalParameters();
                radioSupply = electrics->radioVoltage_V / parameters.groundPowerVoltage_V;
                ElectricsReading reading{.gridPower_W = electrics->gridPower_W,
                                         .mains_A = electrics->primary_A,
                                         .winding_A = electrics->secondary_A,
                                         .bridge_V = electrics->rectified_V,
                                         .target_V = electrics->regulated_V,
                                         .cart_V = electrics->hangarLampVoltage_V,
                                         .radio_W = electrics->radioCurrent_A * electrics->radioVoltage_V,
                                         .nominalVoltage_V = parameters.nominalVoltage_V,
                                         .busVoltage_V = electrics->busVoltage_V,
                                         .batteryCharge = electrics->batteryCharge,
                                         .batteryCurrent_A = electrics->batteryCurrent_A,
                                         .generatorRPM = electrics->generatorSpeed_rpm,
                                         .generatorCurrent_A = electrics->generatorCurrent_A,
                                         .generatorOnline = electrics->generatorOnline,
                                         .currentLimited = electrics->currentLimited,
                                         .batteryMaster = electrics->batteryMaster,
                                         .groundPower = electrics->groundPower,
                                         .generatorField = electrics->generatorField};
                for (const auto& device : electrics->devices) {
                    reading.hasGenerator = reading.hasGenerator || device.role == ElectricDeviceRole::generator;
                    if (device.role == ElectricDeviceRole::instruments) {
                        data.instrumentBusPowered = device.switchedOn && device.energised && device.voltage_V > 0;
                    }
                    const bool pump = device.role == ElectricDeviceRole::fuelPump
                                      || device.role == ElectricDeviceRole::primingPump
                                      || device.role == ElectricDeviceRole::coolantPump;
                    reading.devices.push_back({electricDeviceName(device.role), device.voltage_V, device.current_A,
                                               device.energised, device.switchable, device.switchedOn,
                                               pump ? device.motorSpeed : -1.0f});
                }
                data.electrics = std::move(reading);
            }
            data.gearRatio = engine.getTransmissionGearRatio();
            data.propellerPitch = propeller_controls::reading(engine);
            data.paused = paused;
            data.magnetosEnabled.resize(engine.getMagnetoCount());
            for (std::size_t magneto = 0; magneto < data.magnetosEnabled.size(); ++magneto) {
                data.magnetosEnabled[magneto] = engine.getMagnetoEnabled(magneto);
            }
            data.exhaustPressureWave_kPa = audio.getRecentSamples();
            data.status = status;
            simulatorView->setRadioReception(radioSupply, radio.message(), liveRadio, radio.directory(radioLocation));
            preferences.tuning = simulatorView->radioTuning();
            radio.update(radioOn, !simulatorView->inMainMenu(), simulatorView->getRadioFrequency_kHz(), radioSupply,
                         workshopPower.volume*listener.radioReach(), listener, ambience * ambience, simulatorView->speechCue(),
                         liveRadio, simulatorView->isRadioFM(), radioLocation, simulatorView->launchSound(),
                         simulatorView->tireSounds(),simulatorView->winchSound(listener),simulatorView->splashSounds(listener),
                         simulatorView->trafficSounds(listener));
            if (input.viewSettings) simulatorView->setSettings(*input.viewSettings);
            data.viewSettings = simulatorView->getSettings();
            data.viewRanges = simulatorView->getRanges();
            auto viewScene = engine.getSceneState(profile.exhaustPipes, profile.tailpipes, true);
            viewScene.model = profile.model;
            if (input.schematicSelection && !input.engineChange && !input.reset) {
                simulatorView->selectPart(*viewScene.layout, *input.schematicSelection);
            }
            editor.follow(*viewScene.layout, simulatorView->getSelection());
            data.editor = editor.read(engine, &viewScene);
            data.schematicScene = &viewScene;
            data.editorSelection = simulatorView->getSelection();
            data.avatarName = simulatorView->getAvatarName().empty() ? std::string("PROCEDURAL ENGINEER")
                              : displayName(simulatorView->getAvatarName(), currentAvatar);
            gui.update(data, frameTime_s);
            scenePlayback.present(viewScene,frameSimulation_s);
            simulatorView->draw(viewScene, gui, data, airflow.get());
            data.schematicScene = nullptr;
            if (baseline) {
                const double wall = std::chrono::duration<double>(now-baselineStart).count();
                const auto stand = engine.workerTiming();
                const double sampleWall = std::chrono::duration<double>(
                    std::chrono::steady_clock::now()-baselineStart).count();
                const auto road = simulatorView->baselineFrame();
                if((avatarOptions.checkRecovery || hangarTest || inspectRoutes) &&
                   !road.driving && simulatorView->presentedFrames()==1) {
                    // Run the full scripted route even when the first draw compiles shaders.
                    std::fprintf(stderr,"[%s] first frame %.3f s\n",hangarTest?"exit":inspectRoutes?"routes":"recovery",sampleWall);
                    previousFrame=baselineStart=std::chrono::steady_clock::now();
                    continue;
                }
                if(compareViews) {
                    // Preserve all startup rows and their frame IDs. Only the
                    // camera script and the two sample windows shift together.
                    if(waitForTraffic && !comparisonStart) {
                        simulatorView->resetComparisonCameraClock();
                        if(road.traffic>=750) {
                            comparisonStart=wall;
                            std::fprintf(stderr,"[comparison-start] %.6f traffic=%zu\n",wall,road.traffic);
                        } else if(wall>=180) {
                            throw std::runtime_error("Workshop comparison did not reach 750 traffic residents");
                        }
                    }
                    const double elapsed=wall-comparisonStart.value_or(waitForTraffic?wall:0.);
                    for(unsigned i=0;i<2;++i) {
                        const double begin=i ? 28. : 4.;
                        if(elapsed>=begin && elapsed<begin+15.) {
                            windows[i].seconds+=frameTime_s;
                            windows[i].durations.push_back(frameTime_s);
                        }
                    }
                    // A cross-district replay includes the wider mesh and
                    // its sliced GPU upload before the five camera views.
                    const bool travel=inspectRoutes && std::getenv("ENGINE_TEST_ROUTE_TRAVEL");
                    // A cold district may finish after the timing windows. Keep the
                    // hidden readback running until the publication sequence is saved.
                    if(inspectRoutes && elapsed>=240 && simulatorView->routeCapturePending())
                        throw std::runtime_error("Route replay timed out before the district capture completed");
                    if(elapsed>=(travel?200:44) && (!inspectRoutes || !simulatorView->routeCapturePending())) {
                        for(unsigned i=0;i<2;++i) {
                            // Compute percentiles after the replay without per-frame
                            // diagnostic readbacks or per-frame logging.
                            auto& w=windows[i];
                            std::ranges::sort(w.durations);
                            const auto frames=w.durations.size();
                            auto percentile=[&](size_t percent) {
                                return frames ? 1000.*w.durations[(frames*percent-1)/100] : 0.;
                            };
                            std::fprintf(stderr,"[comparison] %s frames=%zu seconds=%.4f fps=%.3f p95_ms=%.3f p99_ms=%.3f\n",
                                i ? "outside" : "workshop",frames,w.seconds,w.seconds>0 ? frames/w.seconds : 0.,
                                percentile(95),percentile(99));
                        }
                        break;
                    }
                }
                if(!aggregateOnly) std::printf("baseline,%.6f,%.3f,%.6f,%.6f,%.6f,%.6f,%llu,%.1f,%.6f,%.6f,%.6f,%.6f,"
                            "%llu,%.1f,%.3f,%d,%.6f,%zu,%llu,%d,%llu,%.6f,%.0f,%d,%s,%.9f,%.9g,%.9g,%.9g,%.9g,%zu,"
                            "%llu,%llu,%llu,%llu,%.6f,%.6f,%s,%s,%.6f\n",
                    wall,1000*frameTime_s,stand.simulated_s,stand.skipped_s,stand.backlog_s,stand.busy_s,
                    static_cast<unsigned long long>(stand.steps),engine.getCranckshaftRPM(),
                    road.roadSim_s,road.roadSkipped_s,road.roadBacklog_s,road.roadBusy_s,
                    static_cast<unsigned long long>(road.roadSteps),road.roadRPM,road.speed,int(road.driving),
                    airflow->getSimulatedTime_s(),road.traffic,static_cast<unsigned long long>(road.terrainRevision),
                    int(audio.isPlaybackAvailable()),static_cast<unsigned long long>(AudioOutput::underruns()),
                    sampleWall,1./samplePeriod_s,int(recoveringFromStall),
                    road.predictive ? "predictive" : "absent",road.fuel_kg,road.roll_rad,
                    road.vertical_Ns,road.roll_Nms,road.output_J,road.cells,
                    static_cast<unsigned long long>(road.tick_us),static_cast<unsigned long long>(road.maxTick_us),
                    static_cast<unsigned long long>(road.scaledSteps),static_cast<unsigned long long>(road.scaled_us),
                    road.resting_s,audio.replayedSeconds(),interactiveAudio ? "live" : "protected",
                    engine.predictiveInstalled() ? "predictive" : "dismantled",road.presentationCredit_s);
                recoveringFromStall=false;
                if(avatarOptions.measureLive || avatarOptions.liveEntry) {
                    std::printf("live,%.6f,%llu,%d,%.3f,%.3f,%llu,%.3f,%.3f,%d,%llu,%llu,%llu\n",sampleWall,
                        static_cast<unsigned long long>(simulatorView->presentedFrames()),int(frameTime_s>1./60),
                        audio.queuedMilliseconds(),audio.takeMinimumQueue(),
                        static_cast<unsigned long long>(audio.starvationEvents()),road.inputAge_ms,road.detail,
                        stand.tick_us,static_cast<unsigned long long>(stand.scaledSteps),
                        static_cast<unsigned long long>(stand.changes),
                        static_cast<unsigned long long>(radio.exhaustStats().bridged));
                }
                if(avatarOptions.measureLive) {
                    if(sampleWall>=390 || failed) break;
                    continue;
                }
                // The comparison has its own duration above. The smoke
                // test's artificial stall and 48 s cutoff would interrupt it.
                if(compareViews && !failed) continue;
                if (!injectedStall && wall>=(avatarOptions.liveEntry ? 3 : 44)) {
                    injectedStall=recoveringFromStall=true;
                    std::this_thread::sleep_for(std::chrono::milliseconds(150));
                }
                // Allow slow test hosts to reach both injection points. A
                // regular smoke run retains its original wall-clock cutoff.
                const bool repeated=avatarOptions.checkRecovery && std::getenv("ENGINE_TEST_REPEAT_LOSS");
                if(repeated) {
                    if(road.roadSim_s-road.resting_s>=3.0 || wall>=180 || failed) break;
                } else if (wall>=(avatarOptions.liveEntry ? 32 : 48) || failed) break;
            }
            // Save user choices, not the adaptive playback rate or transient stream state.
            preferences.ceiling = audioRate.getCeiling();
            preferences.buffer = audio.getBufferLatency_s();
            preferences.tipVortex = audio.isTipVortexSoundEnabled();
            preferences.propwash = audio.isPropwashSoundEnabled();
            if (preferences != lastPreferences) {
                lastPreferences = preferences;
                savePending = true;
                saveAfter = now + std::chrono::milliseconds(500);
            }
            if (savePending && now >= saveAfter) {
                savePending = !saveAudio();
                if (savePending) {
                    status = "Unable to save audio settings";
                    saveAfter = now + std::chrono::seconds(30);
                }
            }
        }

        if(baseline) {
            const auto stats=radio.exhaustStats();
            std::fprintf(stderr,"[vehicle-audio] 24000 Hz | fresh %llu | bridged %llu | overwritten %llu | unfilled %llu\n",
                static_cast<unsigned long long>(stats.fresh),static_cast<unsigned long long>(stats.bridged),
                static_cast<unsigned long long>(stats.dropped),static_cast<unsigned long long>(stats.missing));
        }
        if (savePending && !saveAudio())
            std::fprintf(stderr, "Unable to save audio settings\n");
        audio.stop();
        airflow->stop();
        if (const auto error = stopEngine(engine); !error.empty() && !failed) {
            std::printf("%s\n", error.c_str());
            return 1;
        }
    } catch (const std::exception& error) {
        std::fprintf(stderr, "Error: %s\n", error.what());
        // Windowed launches may have no console. Keep the last fatal C++
        // exception without making error reporting depend on writable storage.
        try {
            const auto directory=world::TerrainCache::directory();
            if(!directory.empty()) {
                std::filesystem::create_directories(directory);
                std::ofstream(directory/"last-error.txt")<<std::chrono::system_clock::now()
                    <<" UTC: "<<error.what()<<'\n';
            }
        } catch(...) {}
        return 1;
    }
    return 0;
}

} // namespace SimulatorSandbox

int main(int argc, char** argv) {
    return SimulatorSandbox::run(argc, argv);
}
