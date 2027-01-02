#pragma once
#include "render/scene.hpp"
#include <random>
#include <string_view>

namespace SimulatorSandbox {
// The reference driver runs before any streaming service or simulation
// worker starts. It uses the normal application meshes and light collection.
struct ReferenceScene {
    static constexpr unsigned seed=0x5EED;
    static constexpr auto date=std::chrono::sys_days{std::chrono::year{2026}/3/20};
    static void configure(Scene& scene,std::string_view name) {
        if(name!="workshop" && name!="night-drive" && name!="intersection" && name!="dock" && name!="globe")
            throw std::invalid_argument("Expected workshop, night-drive, intersection, dock or globe");
        const int hour=(name=="night-drive" || name=="intersection") ? 22 : name=="dock" ? 19 : 12;
        scene.planetWorld.clock.freeze(date+std::chrono::hours(hour)-std::chrono::seconds(scene.localTime().offsetSeconds));
        world::WeatherSample weather{};
        weather.observedUnixSeconds=scene.worldClock().unixSeconds();
        weather.valid=true;
        weather.windEast_m_s=weather.windSpeed_m_s=name=="dock" ? 5.f : 1.f;
        weather.cloudCover=weather.lowCover=.37f;
        scene.setWeather(weather);
    }

    static void prepare(Scene& scene,const SceneState<float>& state,std::string_view name,
                        const std::filesystem::path& launch,Vector3& eye,Vector3& direction) {
        constexpr float u=test_stand::unitsPerMeter;
        scene.build(state);
        if(name=="workshop" || name=="globe") return;
        const auto tiles=world::TileStreamPlanner{}.streamTiles(scene.getGlobalLocation(),0);
        scene.evictTerrainTiles(tiles);
        scene.setTerrainTile({tiles.front(),2,{100,100,100,100}});
        auto map=std::make_shared<world::MapTile>();
        map->key=tiles.at(1);
        if(name=="dock") {
            const auto bank=world::tileUv(map->key,scene.locationAt({18*u,0,0}));
            for(int y=0;y<512;++y) for(int x=std::clamp(int(bank[0]*512),0,512);x<512;++x)
                map->cover[y*512+x]=world::MapTile::water;
        }
        map->finishWater(false);
        world::MapWindow window{};
        window[world::MapTile::slot(map->key)]=map;
        scene.setMapWindow(window);
        scene.build(state);
        if(name=="dock") {
            const auto first=scene.boatPosition();
            if(!scene.spawnBoat(Vector3Add(first,{11*u,0,4*u}),0,launch))
                throw std::runtime_error("Reference dock needs a second launch");
            eye=Vector3Add(first,{7*u,-15*u,5*u});
            direction=Vector3Normalize(Vector3Subtract(Vector3Add(first,{5*u,0,u}),eye));
        } else {
            // Frozen headlight and brake poses span the mesh/card boundary.
            // Nothing is advanced by the traffic worker between captures.
            std::minstd_rand random(seed);
            eye={-110*u,-2*u,0};
            eye.z=scene.terrainHeightAt(eye)+1.65f*u;
            direction=Vector3Normalize({-1,0,-.08f});
            const bool junction=name=="intersection";
            if(junction) {
                eye={-99*u,-49*u,0};
                eye.z=scene.terrainHeightAt(eye)+19*u;
                direction=Vector3Normalize({-61,49,-18});
            }
            for(unsigned id=1;id<=64;++id) {
                traffic::Pose car{};
                car.id=id;
                car.model=garage::Model(1+random()%3);
                car.p={-124.f-13.f*float((id-1)/2)-float(random()%5),id%2 ? -2.f : 2.f};
                car.forward={id%2 ? -1.f : 1.f,0};
                if(junction) {
                    // Four queues of sixteen cars face a common crossing.
                    const float distance=7.f+6.5f*float((id-1)/4);
                    const float sign=((id-1)&2) ? -1.f : 1.f;
                    if(id%2) {
                        car.p={-160.f+sign*distance,sign*2.f};
                        car.forward={-sign,0};
                    } else {
                        car.p={-160.f-sign*2.f,sign*distance};
                        car.forward={0,-sign};
                    }
                }
                car.z=scene.terrainHeightAt({car.p.x*u,car.p.y*u,0})/u;
                car.lights=true;
                car.braking=id%3==1;
                car.card=Vector3Distance(eye,{car.p.x*u,car.p.y*u,car.z*u})>=150*u;
                scene.trafficPoses.push_back(car);
            }
        }
    }
};
}
