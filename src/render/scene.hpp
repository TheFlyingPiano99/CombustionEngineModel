#pragma once
namespace SimulatorSandbox::world::routes { struct RouteFocus; }
#include "delivery/store.hpp"
#include "delivery/physics.hpp"
#include "delivery/routes.hpp"
#include <algorithm>
#include <array>
#include <bit>
#include <chrono>
#include <filesystem>
#include <functional>
#include <future>
#include <memory>
#include <optional>
#include <random>
#include <span>
#include <set>
#include <stop_token>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>
#include "render/scene_vertex.hpp"
#include "railway/upload.hpp"
#include "railway/atlas.hpp"
#include "render/pipeline/admission.hpp"
#include "render/pipeline/frame.hpp"
#include "character/character_animation.hpp"
#include "editor/engine_editor.hpp"
#include "engine/scene_state.hpp"
#include "workshop/hangar.hpp"
#include "workshop/fishing_boat.hpp"
#include "car/car.hpp"
#include "car/traffic_driver.hpp"
#include "workshop/fishing_game.hpp"
#include "workshop/test_stand.hpp"
#include "workshop/view_settings.hpp"
#include "render/terrain_spline.hpp"
#include "render/architecture.hpp"
#include "render/foliage.hpp"
#include "render/road_grade.hpp"
#include "render/road_mesh.hpp"
#include "render/railway.hpp"
#include "render/bridge_surface.hpp"
#include "render/road_paint.hpp"
#include "render/water_surface.hpp"
#include "world/planet_world.hpp"
#include "world/map_tile.hpp"
#include "world/route_parameters.hpp"
#include "world/aerial.hpp"
#include "world/level_crossing.hpp"
#include "world/bathymetry.hpp"
#include "world/water_flow.hpp"
#include "world/weather_service.hpp"
#include "world/celestial.hpp"

namespace SimulatorSandbox {

namespace trains { struct Network; struct Simulation; template<class> class Worker; }
namespace traffic { struct Roads; struct Scenery; class Worker; }

/*
    A rigid moving part, built once per frame at rest - every angle zero, in the engine block's frame - and moved
    by Scene::getMovingPartTransforms to any moment, so the motion blur can draw it at many moments of
    one frame.
*/
struct MovingPart {
    enum class Motion {
        propeller,        // the propeller, turned and placed by Scene::getPropellerTransform
        crank,            // turns about x through centre at ratio times the crankshaft's angle
        propellerShaft,   // output gears in block coordinates, turning about the propeller axis
        starter,          // turns about x through centre with the inertia starter's flywheel
        supercharger,     // turns about x through centre with the supercharger's impellers
        piston,           // slides up its cylinder's axis (index: the layout cylinder)
        rod,              // the connecting rod between the piston pin and the crank pin (index: the cylinder)
        valve,            // lifted down its cylinder's axis by the cam (index: the layout valve)
        planet,           // a reduction gear planet orbiting with the carrier; ratio: sun over planet radius
    };
    Motion motion = Motion::propeller;
    Vector3 centre{};
    float ratio = 1;
    std::size_t index = 0;
};

// A skinned vertex of the engineer's avatar in scene units, with its texture coordinate.
using CharacterVertex=render::SkinVertex;

namespace route_inspection {
struct TileMap;
enum class View;
struct Inspection;
struct Snapshot;
struct Worker;
struct Statistics {
    world::routes::StageRecords stages{};
    std::uint64_t submitted=0,completed=0,cancelled=0,reused=0,curveHits=0,curveBuilds=0,sourceHits=0;
    std::uint64_t evictions=0,groundHits=0;
    std::uint64_t districtBuilds=0,districtHits=0,windowHits=0;
    std::size_t cacheBytes=0,activeBytes=0,peakSolveBytes=0,pendingUploadBytes=0;
    std::size_t sharpAreas=0,sharpTotal=0,sharpBytes=0,sharpPromotions=0;
    bool pending=false,deferred=false;
};
}
class Scene {
    friend struct ReferenceScene;
public:
    std::shared_ptr<delivery::Store> deliveries;
    std::shared_ptr<const delivery::Catalogue> catalogue;
    std::future<delivery::Planning> planning;
    std::vector<world::Geodetic> directions;
    delivery::Id ledgerVersion=0,routeJob=0,routePhase=0;
    std::weak_ptr<const traffic::Roads> routeRoads;
    float planDue=0;
    delivery::Id carrierId(bool launch,size_t id) const {
        return ((delivery::Id(getWorkshopLocationIndex())+1)<<48) | (delivery::Id(launch)<<47) | id;
    }
    delivery::Id occupiedCarrier() const {
        return truck.driving ? carrierId(false,activeTruck) : boat.aboard ? carrierId(true,activeLaunch) : 0;
    }
    delivery::District deliveryDistrict() const;
    void updateDeliveries(float seconds,Vector3 position);
    std::map<delivery::Id,delivery::Body> crates;
    std::map<delivery::Id,delivery::Motion> previousDecks;
    std::map<delivery::Id,float> stationary;
    float checkpoint=0;
    bool bedFull=false,bedMissing=false;
    delivery::Id pickupTruck=0;
    void handovers(float seconds,const delivery::District&);
    std::vector<delivery::Deck> cargoDecks(bool presentation=false) const;
    uint64_t loadSerial=0;
    std::map<delivery::Id,delivery::Id> loadCarriers;
    void stepCargo(float dt);
    void releaseCrate(delivery::Id id);
    void drawCargo(std::vector<SceneVertex>& mesh);
    void inspectRoutes(bool enabled);
    world::routes::Parameters routeParameters() const;
    void invalidateRouteStage(world::routes::Stage);
    bool setRouteParameters(const world::routes::Parameters&);
    // Streaming prepares the same immutable result independently of F8.
    // Admission runs on the placement thread, before accessing terrain.
    void enableRouteStreaming(std::function<void(std::stop_token)> admission={},
                              std::function<std::size_t()> processAvailable={},bool fullWindow=false);
    void routeUploadStatus(std::size_t allocated,bool deferred);
    void setRouteCacheBudget(std::size_t bytes);
    std::uint64_t routeOriginRevision() const { return routeEpoch; }
    std::shared_ptr<const route_inspection::Snapshot> routeCandidate() const;
#ifdef ENGINE_ROUTE_PREVIEW
    void previewRouteCase(std::shared_ptr<const route_inspection::Snapshot> fixture);
#endif
    // A renderer opts into the replacement by supplying the last fully
    // uploaded buffer before build(). An empty handle means still pending.
    void stageRouteUpload(std::shared_ptr<const route_inspection::Snapshot> uploaded,bool menu=false);
    // Published GPU windows, newest first. Only request reclamation when
    // a specific new allocation cannot be admitted.
    using RouteRevision=std::shared_ptr<const route_inspection::Snapshot>;
    const std::vector<RouteRevision>& residentRoutes() const;
    std::vector<RouteRevision> eligibleRouteCells(float radius) const;
    RouteRevision nextRouteCell(float radius) const;
    void installRouteCell(const RouteRevision& uploaded);
    bool reclaimRouteGeometry();
    const bridge_layout::RoadPaintWindow& residentRoutePaint() const;
    const route_inspection::Snapshot* publishedRoutes() const;
    const std::shared_ptr<const traffic::Roads>& trafficNetwork() const;
    const route_inspection::Snapshot* routeSnapshot() const;
    route_inspection::TileMap routeTiles(route_inspection::View,const route_inspection::Inspection&) const;
    route_inspection::Inspection routeInspection(route_inspection::View view) const;
    route_inspection::Statistics routeStatistics() const;
    workshop::FishingBoat boat;
    Car truck;
    workshop::FishingGame fishing;
    // Keep launch and truck impacts spatially distinct during a tow.
    std::array<workshop::SplashCloud,2> waterSpray;
    // Global WGS-84 location of the current workshop. Geometry remains in the
    // precise local hangar frame; this coordinate drives world time, weather,
    // solar lighting and future streamed terrain tiles.
    void setGlobalLocation(world::Geodetic location);
    const world::Geodetic& getGlobalLocation() const { return planetWorld.location(); }
    // A search flight borrows the renderer, not the workshop or its boat.
    void setFlightOrigin(std::optional<world::Geodetic> origin);
    Vector3 flightPosition(world::Geodetic eye);
    std::uint64_t deliveryGeneration() const { return deliveryEpoch; }
    bool remoteFlight() const { return flightFrame.has_value(); }
    const world::LocalFrame& terrainFrame() const {
        if(flightFrame) return *flightFrame;
        return sailingFrame ? *sailingFrame : planetWorld.localFrame();
    }
    bool offshoreFrame() const { return sailingFrame.has_value(); }
    world::WorkshopBearing berthBearing() const;
    world::Sounding boatDepth() const;
    void setCurrentSource(world::CurrentService::Fetcher fetch,world::TerrainCache& cache) {
        currents=std::make_unique<world::CurrentService>(std::move(fetch),&cache);
    }
    void setDepthWindow(const world::DepthWindow& depths) {
        if(depthWindow!=depths) { depthWindow=depths; invalidateBed(); terrainMeshDirty=true; }
    }
    world::SolarPosition getSolarPosition() const;
    const world::RealTimeClock& worldClock() const { return planetWorld.clock; }
    world::LocalTime localTime() const;
    void setLocalTime(std::optional<world::LocalDateTime> value);
    const world::CelestialSky& sky() const { return celestial; }
    const world::WorkshopLocation& getWorkshopLocation() const { return planetWorld.workshop(); }
    std::size_t getWorkshopLocationIndex() const { return planetWorld.workshopIndex(); }
    std::size_t getWorkshopLocationCount() const { return world::workshopLocations.size(); }
    void teleportWorkshop(std::size_t index, const std::filesystem::path& stockLaunch = {});
    void setWeather(world::WeatherSample reading) {
        weather=std::move(reading);
        if(!weather.valid) groundRain={};
        else groundRain.observe(rainIntensity()>0 ? weather.precipitation_mm_h : 0.f);
    }
    const Mud::Rain& groundWetness() const { return groundRain; }
    const world::WeatherSample& getWeather() const { return weather; }
    void setObserver(Vector3 position,bool freeFlight=false,
                     std::optional<world::Geodetic> preload={});
    // Keep the requested location geographic across changes of tangent frame.
    // Only the schedulers use this eye. Visibility and physics use observer.
    std::optional<Vector3> projectPreload(Vector3 eye,world::Geodetic target) const;
    Vector3 preloadPosition() const {
        return preloadTarget ? projectPreload(observer,*preloadTarget).value_or(observer) : observer;
    }
    // A terrain worker can publish a new tangent frame during build().
    Vector3 observerPosition() const { return observer; }
    void setObjectRanges(view_settings::Scenery ranges) { objectRanges=ranges; }
    float loadRadius() const { return localRadius; } // detail atlas, scene units
    float cameraRadius() const { return localRadius*world::StreamPolicy::cameraScale; }
    float fadeStart() const { return cameraRadius()/world::StreamPolicy::fadeScale; }
    float buildingRadiusLimit() const { return terrainRadius(); } // never draw beyond the ground
    float terrainRadius() const { return localRadius*world::StreamPolicy::horizonScale; }
    float terrainDatum_m() const {
        return terrainReferenceSet ? terrainReference_m : coarseDockHeight.value_or(0.f)-terrainBase_m;
    }
    float localSnowLine_m() const {
        return world::mountainSnowLine_m(locationAt(observer).latitude_deg)-terrainDatum_m();
    }
    bool workshopVisible() const { return !planetOverview && renderWorkshop; }
    bool waitingForWater() const { return waitingForMap; }
    Vector4 wakeBounds() const { return wakeRect; }
    const auto& wakeHeights() const { return wakeGrid; }
    void advanceLaunch(float seconds, workshop::FishingBoat::Controls controls);
    bool recoverBoat();
    void observeLaunch(float seconds, Vector3& freeEye);
    void advanceUncontrolled(float seconds,Vector3* freeEye=nullptr);
    bool workshopDetailed() const { return !planetOverview && detailedWorkshop; }
    void setMapWindow(const world::MapWindow& maps,const world::MapWindow& detail={},
                      const world::HorizonWindow& horizon={},const world::SkylineWindow& skyline=world::emptySkyline) {
        if(skylineWindow!=skyline) {
            skylineWindow=skyline;
            buildingsDirty=true;
        }
        // Keep a solved shoreline visible during a same-key refresh. New
        // tiles, unlike refreshes, must never inherit an aliased atlas slot.
        const auto stage=[&](auto& sources,auto& visible,const auto& incoming) {
            for(size_t i=0;i<incoming.size();++i) {
                if(sources[i]==incoming[i]) continue;
                if(!terrainBack) visible[i]=incoming[i];
                else if(!incoming[i] || (visible[i] && visible[i]->key!=incoming[i]->key)) visible[i].reset();
            }
            sources=incoming;
        };
        if(sourceHorizon!=horizon) {
            stage(sourceHorizon,horizonWindow,horizon);
            terrainMeshDirty=true;
        }
        if(buildingWindow!=detail) {
            ++routeInputRevision;
            if(!terrainBack) invalidateGrass(buildingWindow,detail,true);
            buildingWindow=detail;
            buildingsDirty=true;
        }
        if (sourceMaps != maps) {
            ++routeInputRevision;
            if(!terrainBack) invalidateGrass(sourceMaps,maps,false);
            stage(sourceMaps,mapWindow,maps);
            invalidateBed();
            terrainMeshDirty = true;
        }
    }
    const auto& getMapWindow() const { return mapWindow; }
    const auto& getHorizonWindow() const { return horizonWindow; }
    const bridge_layout::RoadPaintWindow& roadPaint() const;
    using BuildingFades=std::array<float,std::tuple_size_v<world::SkylineWindow>>;
    BuildingFades buildingFades() const;
    void setTerrainTile(world::TerrainTile tile);
    void setElevationData(world::ElevationData tile);
    void enableTerrainWorker();
    std::unique_ptr<Scene> createArrival(world::Geodetic target,
                                             std::optional<std::size_t> workshop={}) const;
    void prepareArrival(float seconds);
    void adoptArrival(Scene& prepared);
    void evictTerrainTiles(const std::vector<world::TileKey>& visible);
    void setTerrainLod(int lod);
    void setTerrainBase(float base_m);
    // Returns the best currently streamed ground height in local scene units.
    // Inside the grid, gaps use parent data or interpolated neighbours.
    // Outside the grid (or without any samples) use the local shore base.
    float terrainHeightAt(Vector3 localPosition) const;
    bool coversFlightTarget(Vector3 p,float up_m) const {
        return !terrainGrid.empty() && std::abs(up_m)<100 &&
            std::hypot(p.x-gridCenter.x,p.y-gridCenter.y)<std::min(cameraRadius(),1000.f*test_stand::unitsPerMeter);
    }
    float waterDepthAt(Vector3 p) const; // metres; zero on land
    float cameraFloor(Vector3 p,float dryClearance_m) const;
    // Surface elevation (m), depth (m, zero when dry), east/north grade.
    Vector4 immersion(Vector3 eye) const;
    struct RainSurface { float height_m; bool water; };
    RainSurface rainSurfaceAt(float east_m, float north_m) const;
    float rainIntensity() const;
    double weatherSeconds() const { return worldClock().isFrozen() ? worldClock().unixSeconds() : world::weatherUnixNow(); }
    world::Geodetic locationAt(Vector3 position) const;
    bool terrainCalibrated() const { return terrainReferenceSet; }
    const auto& terrainVertices() const { return std::as_const(*terrainStorage); }
    bool hasWaterLayer() const {
        const auto loaded=[](const auto& m){return bool(m);};
        return waterSurface.active() || std::ranges::any_of(mapWindow,loaded) || std::ranges::any_of(horizonWindow,loaded);
    }
    std::span<const SceneVertex> nativeVertices() const;
    std::span<const uint32_t> terrainIndices() const;
    enum SceneryLod { detailedHouse, detailedTower=detailedHouse+architecture::roofCount,
                      houseCard, towerCard, buildingBase, solidTree, treeCard=solidTree+foliage::assets, shadowTree, leafQuad,
                      bridgeDeck, bridgePier, bridgeSteel, bridgeGuard, stoneGuard, stoneArch, stoneWall, bridgeSlab, bridgeRail, roadStripe,
                      deckCard, guardCard, stoneGuardCard, pierCard, steelCard, trackBed, trackCrossing,
                      crossingGate, crossingCard, signPost, signCard, hangarCard, truckCard, boatCard,
                      sevenCard, balillaCard, saloonCard, tankCard, coachCard, coveredCard, openCard, stakeCard,
                      grassClose, grassTuft, grassCard, grassFarEdge, grassFar, lodCount };
    // Only these models have billboard geometry in the colour pass.
    static constexpr bool farBillboard(size_t kind) {
        return kind==houseCard || kind==towerCard || kind==treeCard ||
               kind==crossingCard || kind==signCard || (kind>=hangarCard && kind<=saloonCard) ||
               (kind>=grassTuft && kind<=grassFar);
    }
    static constexpr bool bridgeSweep(int kind) {
        return kind==bridgeDeck || kind==deckCard || kind==bridgeGuard || kind==stoneGuard ||
               kind==guardCard || kind==stoneGuardCard || kind==bridgeRail || kind==roadStripe ||
               kind==stoneArch || kind==stoneWall || kind==bridgeSlab;
    }
    using CrossingId=std::uint64_t;
    struct CrossingSite {
        CrossingId id;
        Vector2 centre; // metres in the current terrain frame
        struct Post {
            Vector3 foot;
            float yaw,length,lowered;
        };
        std::array<Post,2> posts;
        Vector2 road;
        float width,approach;
        int layer;
    };
    const auto& levelCrossings() const { return crossingSites; }
    world::CrossingGate crossingState(CrossingId id) const;
    bool setCrossingClosed(CrossingId id,bool close);
    void toggleNearestCrossing();
    bool benchmarkWithoutTrains=false;
    std::shared_ptr<trains::Upload> trainUpload;
    std::shared_ptr<const trains::Slice> trainSlice;
    std::optional<trains::Atlas> railwayAtlas() const;
    void detachTrainUpload();
    void throwNearestPoint() {pickedLever.reset();++pointCommand;}
    bool pickPointLever(Vector3 eye,Vector3 direction);
    void recoverTrain() {++recoveryCommand;}
    std::string takeRailMessage() {return std::exchange(railMessage,{});}
    using Instance=render::Instance;
    // Two 3D meshes per design. Each rigid part uses the existing 32-byte
    // instance layout: translation + lamp flags, then a unit quaternion.
    static constexpr int trafficDesigns=saloonCard-sevenCard+1;
    static constexpr float trafficClose_m=24;
    struct TrafficModel {
        std::vector<SceneVertex> body,wheel,panes;
        std::array<Car::Bulb,8> bulbs;
    };
    using TrafficModels=std::array<TrafficModel,2*trafficDesigns>;
    static const TrafficModels& trafficCarModels();
    struct TrafficDraw {
        Instance body;
        std::array<Instance,4> wheels;
        int model;
        bool visible;
    };
    static TrafficDraw trafficDraw(const traffic::Pose& car,Vector3 eye,Vector3 forward,float coneCos,
                                   const std::array<float,4>& stroke={});
    const auto& trafficInstances() const { return trafficDraws; }
    // Per-form Vulkan instance stream, also used by the CPU card baker.
    // Only the attachment point scales with tree height. Blade vectors
    // are in metres, including the transparent margin of the cutout.
    struct Leaf {
        Vector3 stem,axis;
        Vector4 acrossTint; // half-width vector and pigment multiplier
        Vector3 corner(float side,float tip,float treeHeight_m) const {
            return {stem.x+(tip*axis.x+side*acrossTint.x)/treeHeight_m,
                    stem.y+(tip*axis.y+side*acrossTint.y)/treeHeight_m,
                    stem.z+(tip*axis.z+side*acrossTint.z)/treeHeight_m};
        }
    };
    static std::span<const Leaf> leafLayout(int asset);
    bool crownInView(const Instance& tree) const;
    using Batches = std::array<std::vector<Instance>,lodCount>;
    static std::array<std::vector<SceneVertex>,lodCount> sceneryModels();
    struct IndexedScenery {
        std::vector<SceneVertex> vertices;
        std::vector<uint32_t> indices;
        void append(std::span<const SceneVertex> triangles);
    };
    struct CardPixel { unsigned char r,g,b,a; };
    // First 32 layers pair grass side views with hand-drawn leaf sheets;
    // subsequent layers hold eight independent 64px views per layer.
    struct PlantAtlas {
        static constexpr int bearings=8,views=2*bearings+1;
        static constexpr int grasses=4,assets=foliage::assets+grasses;
        static constexpr int buildings=architecture::roofCount+1;
        static constexpr int fullLayers=bearings*grasses;
        static_assert(fullLayers==foliage::count);
        static constexpr int buildingStart=views*assets;
        static constexpr int crossingStart=views*(assets+buildings);
        static constexpr int objectStart=crossingStart+views;
        // Moving vehicles use one actual projection, never a crossfade
        // of unrelated silhouettes. Three rings at 0, 30 and 60 degrees
        // plus one yaw-independent overhead image.
        static constexpr int trafficStart=objectStart+(sevenCard-hangarCard)*views;
        static constexpr int trafficBearings=24,trafficViews=3*trafficBearings+1;
        static constexpr int trainStart=trafficStart+(saloonCard-sevenCard+1)*trafficViews;
        static constexpr int trainBearings=16,trainViews=3*trainBearings+1;
        static constexpr int frames=trainStart+(stakeCard-tankCard+1)*trainViews;
        static int trafficView(Vector3 toEye,float yaw,int sectors=trafficBearings) {
            constexpr float turn=6.283185307f;
            const float tilt=std::atan2(std::max(0.f,toEye.z),std::hypot(toEye.x,toEye.y));
            const int ring=int(std::round(tilt*12/turn));
            if(ring>=3) return 3*sectors;
            const float bearing=std::atan2(toEye.x,-toEye.y)-yaw;
            const int sector=int(std::round(bearing*sectors/turn))%sectors;
            return ring*sectors+(sector+sectors)%sectors;
        }
        static constexpr int layers=fullLayers+(frames-fullLayers+7)/8;
        static_assert(layers<=256);
        static constexpr int side=128,levels=8,planes=6;
        static constexpr int leafSide=side/4; // top-left of each shared bark plane
        static constexpr int frame(int asset,int view) {
            if(asset>=assets) return buildingStart+(asset-assets)*views+view;
            if(view<bearings) return (asset<foliage::assets ? fullLayers+asset*bearings :
                                      (asset-foliage::assets)*bearings)+view;
            return assets*bearings+(views-bearings)*asset+view-bearings;
        }
        static constexpr int layer(int frame) {
            return frame<fullLayers ? frame : fullLayers+(frame-fullLayers)/8;
        }
        static constexpr int offset(int frame,int mipSide=side) {
            if(frame<fullLayers) return 0;
            const int tile=(frame-fullLayers)%8;
            return (mipSide/2)*((tile%2)+planes*(tile/4)+(tile/2%2)*mipSide*planes);
        }
        static constexpr size_t layerPixels=planes*(4*side*side-1)/3;
        static constexpr std::chrono::minutes interval{5};
        std::vector<CardPixel> pixels;
        float lightUp=0;
        static float elevation(Vector3 direction) { return std::clamp(direction.z,0.f,1.f); }
    };
    // Immutable local-space snapshots can be baked while the simulation moves.
    struct CardSource {
        std::vector<SceneVertex> mesh;
        Vector3 centre{};
        float radius=0,halfHeight=0;
    };
    using CardSources=std::array<std::shared_ptr<const CardSource>,stakeCard-hangarCard+1>;
    const CardSources& cardSources() const { return captures; }
    static PlantAtlas foliageAtlas(const std::array<std::vector<SceneVertex>,lodCount>& models,
                                   float lightUp,const CardSources& objects={});
    static world::RoofData bakeRoofs(const world::SkylineTile& tile);
    // Finish both independent lanes before publishing scene data or unmapping an upload.
    void prepareScenery(std::function<void()> buildings,std::function<void()> vegetation,
                        std::function<void()> other={});
    void selectScenery(Vector3 eye, view_settings::Scenery ranges, const Matrix* viewProjection=nullptr);
    std::size_t shadowCardCount() const { return shadowCards; }
    void advanceLeaves(float dt,Vector3 eye,Vector2 wind);
    const auto& fallingLeaves() const { return litter; }
    const auto& treeImpulses() const { return impulses; }
    const auto& impulseAge() const { return ages; }
    const Batches& instances() const { return batches; }
    std::uint64_t instanceRevision() const { return instanceGeneration; }
    std::uint64_t buildingRevision() const { return buildingGeneration; }
    std::uint64_t vegetationRevision() const { return vegetationGeneration; }
    std::uint64_t terrainRevision() const { return terrainGeneration; }
    // Only the central rows change while an elevation update settles.
    std::pair<size_t,size_t> terrainUpload(std::uint64_t uploaded) const;
    std::size_t terrainTileCount() const { return terrainTiles.size(); }
    void setPlanetOverview(bool enabled) { planetOverview = enabled; }
    bool getPlanetOverview() const { return planetOverview; }
    Vector3 boatPosition() const;
    Vector3 truckPosition() const;
    Car::Ground truckSurface(float x,float y) const;
    void advanceTruck(float seconds,Car::Controls keys);
    struct WinchTarget { Winch::Anchor anchor; Vector3 position; }; // scene units
    std::vector<WinchTarget> winchTargets(bool crane=false) const;
    std::optional<Winch::Anchor> craneTarget() const;
    bool toggleCrane();
    bool toggleHook(std::optional<Winch::Anchor> shown);
    struct ParkedTruck {
        size_t workshop,slot;
        const void* engine;
        garage::Mount mount;
        std::string label;
    };
    bool insideGarage(size_t id) const;
    bool canParkInside() const;
    std::vector<ParkedTruck> parkedTrucks() const;
    bool refit(const ParkedTruck& bay,garage::Mount mount);
    static constexpr int practiceCount=3;
    static constexpr delivery::Id practiceFirst=UINT64_MAX-practiceCount+1;
    bool yardCargoActive() const;
    void prepareYard();
    const char* refitError="";
    const char* hitchError="";
    bool toggleHitch();
    struct TrailerHit { delivery::Id id; float distance; };
    std::optional<TrailerHit> pickTrailer(Vector3 eye,Vector3 direction) const;
    static constexpr float hitchRange=.30f,autoHitchSpeed=1.f;
    delivery::Id hitchCandidate(bool reversing=false) const;
    std::map<delivery::Id,Flatbed> trailers;
    std::optional<Winch::Anchor> pickWinchAnchor(Vector3 eye,Vector3 direction) const;
    bool connectWinch(Winch::Anchor anchor);
    void disconnectWinch();
    Vector3 winchEnd() const;
    const Winch& activeWinch() const { return boat.aboard ? boat.rig.winch : truck.winch; }
    Winch::End winchSource() const;
    bool toggleAnchor();
    bool toggleMooring();
    bool canMoor() const;
    bool canSpawnBoat(Vector3 eye,float heading) const;
    bool spawnBoat(Vector3 eye,float heading,const std::filesystem::path& drawing);
    unsigned lineBreaks=0;
    std::optional<float> pickTruck(Vector3 eye,Vector3 direction) const;
    // Distance in scene units to a visible launch triangle in the last frame.
    std::optional<float> pickBoat(Vector3 eye, Vector3 direction) const;
    enum class FlightTarget { hangar, truck, boat };
    struct FlightHit { FlightTarget target; float distance; size_t truckId=0; };
    std::optional<FlightHit> pickLaunchTarget(Vector3 eye,Vector3 direction) const;
    bool isActiveLaunch(size_t id) const { return activeLaunch==id; }
    std::optional<FlightHit> pickTruckTarget(Vector3 eye,Vector3 direction) const;
    std::optional<FlightHit> pickOtherVehicle(Vector3 eye,Vector3 direction) const;
    std::optional<FlightHit> pickFlightTarget(Vector3 eye,Vector3 direction) const;
    void takeControl(FlightTarget target,size_t truckId=0);
    bool canSpawnTruck(Vector3 eye,float heading);
    bool spawnInHangar(garage::Livery finish,const std::filesystem::path& directory);
    size_t vehicleCount() const { return fleet.size(); }
    std::span<const traffic::Pose> roadTraffic() const { return trafficPoses; }
    void setTrafficView(Vector3 forward,float coneCos) {
        trafficForward=forward;
        trafficConeCos=coneCos;
        if(sceneryFocus) updateSceneryFocus();
    }
    size_t selectedVehicle() const;
    bool spawnTruck(Vector3 eye,float heading,const std::filesystem::path& engineFile);
    bool truckInFrame() const;
    bool activeTruckVisible() const { return !planetOverview && detailedTruck; }
    bool launchVisible() const { return !planetOverview && detailedBoat; }
    bool isActiveTruck(size_t id) const { return activeTruck==id; }
    bool atTruckBay() const { return !remoteFlight() && !sailingFrame && truck.nearBay(); }
    void recoverTruck();
    void parkTruck();
    void returnFromFlight();
    // Loads the engineer's VRM avatar - the given file, or the bundled one when empty; without an avatar a
    // procedural engineer stands on the test stand. The avatar's own clothes are blown by the wind; the extra
    // simulated cloth skirt is only sewn to her hips when clothSkirt asks for it.
    explicit Scene(const std::filesystem::path& avatarPath = {}, std::optional<bool> clothSkirt = {});
    ~Scene();

    // Swaps in another VRM 0.x or 1.0 avatar; on failure keeps the current one and returns the error.
    std::string loadAvatar(const std::filesystem::path& path, std::optional<bool> clothSkirt = {});
    // The avatar's title (or file name), empty without an avatar.
    const std::string& getAvatarName() const { return avatarName; }
    // The extra CFD cloth skirt over the avatar, off unless asked for.
    void setClothSkirt(bool enabled);
    bool getClothSkirt() const { return clothSkirt; }
    // The flow obstacle behind the engine, drawn and put into the airflow; on unless switched off.
    void setWing(bool enabled) { wing = enabled; }
    bool getWing() const { return wing; }
    // Its type and where it is moved and turned to; the offsets are kept inside the stand's range.
    void setFlowObstaclePose(const test_stand::FlowObstaclePose& pose);
    const test_stand::FlowObstaclePose& getFlowObstaclePose() const { return flowObstaclePose; }
    // The smoke lines blown from the rake ahead of the propeller and carried by the airflow; on unless switched off.
    void setSmokeLines(bool enabled);
    bool getSmokeLines() const { return smokeLines; }
    // X-ray: hide the casing and draw the insides from the layout - the
    // crankshaft, rods and pistons in their liners, camshafts, gears, the inertia starter, and every gas, oil and
    // coolant pipe coloured by what flows in it (air, fuel charge, exhaust smoke, burning gas). Off by default.
    void setXRay(bool enabled) { xray = enabled; }
    bool getXRay() const { return xray; }
    void setXRayGroups(const view_settings::XRayGroups& groups) { xrayGroups = groups; }
    const view_settings::XRayGroups& getXRayGroups() const { return xrayGroups; }
    // X-ray highlights the part selected at the desk or in the scene.
    void setSelection(std::optional<engine_editor::PartRef> part) { selection = part; }
    std::optional<engine_editor::PartRef> getSelection() const { return selection; }
    // The nearest layout part a scene-space ray from eye along dir meets, with the block where state shakes it.
    std::optional<engine_editor::Pick> pick(const SceneState<float>& state, Vector3 eye, Vector3 dir) const;
    // Floor travel and nozzle-bank elevation remain independent in either orientation.
    void setSmokeRakePosition(float position) {
        smokeRakeOffset_m[1] = std::clamp(position, -1.f, 1.f) * test_stand::rakeTravel_m;
    }
    float getSmokeRakePosition() const { return smokeRakeOffset_m[1] / test_stand::rakeTravel_m; }
    void setSmokeRakeHeight_m(float height) { rakeHeight_m = height; }
    float getSmokeRakeHeight_m() const {
        return std::clamp(rakeHeight_m, test_stand::minRakeHeight_m(smokeRakeHorizontal, smokeNozzleSpacing),
                          test_stand::maxRakeHeight_m);
    }
    // The rake upright or turned through 90 degrees to lie level; turning it clears the smoke lines.
    void setSmokeRakeHorizontal(bool horizontal);
    bool getSmokeRakeHorizontal() const { return smokeRakeHorizontal; }
    test_stand::SmokeRake getSmokeRake() const;
    void placeSmokeRake(std::array<float, 2> center_m);
    // 0: thin crisp lines; 1: wide soft smoke that fades soon.
    void setSmokeDiffusion(float diffusion) { smokeDiffusion = std::clamp(diffusion, 0.0f, 1.0f); }
    float getSmokeDiffusion() const { return smokeDiffusion; }
    // The gap between the rake's nozzles, scaled from the default (see test_stand::smokeRake).
    void setSmokeNozzleSpacing(float spacing) {
        smokeNozzleSpacing = std::clamp(spacing, test_stand::minSmokeNozzleSpacing, test_stand::maxSmokeNozzleSpacing);
    }
    float getSmokeNozzleSpacing() const { return smokeNozzleSpacing; }
    // The engineer on the deck or hangar floor, drawn and put into the airflow; on unless switched off.
    void setEngineerEnabled(bool enabled);
    bool getEngineerEnabled() const { return engineerEnabled; }
    float getEngineerWind_m_s() const { return engineerWind_m_s; }
    // Carries her (with her cloth and hair) to feet_m (x, y), kept inside getEngineerArea(), facing heading_rad.
    // A new engine's stand puts her back on her default spot.
    void placeEngineer(std::array<float, 2> feet_m, float heading_rad);
    std::array<float, 2> getEngineerFeet_m() const;
    float getEngineerHeading_rad() const;
    // The current stand's area for the engineer and range of the flow obstacle's offsets.
    test_stand::Area getEngineerArea() const;
    std::array<std::array<float, 2>, 3> getFlowObstacleOffsetRange() const;

    // With an airflow, the engineer's skirt and hair are blown by it and push back on it, and the wing is put into
    // it or taken out. The vertices are the engine and stand, then the engineer's extras (procedural engineer,
    // cloth skirt), then the alpha-blended effects and the X-ray glass. The engine and stand
    // end with the moving parts (getPropellerVertexStart() to getMeshVertexCount()).
    struct BuildTimes {
        double setup{},terrain{},roads{},machinery{},boats{},trucks{},traffic{},hangar{},effects{},lighting{};
        double railway{},simulation{},geometry{};
        const char* detail="none";
        uint64_t railTick{},railUpdates{};
    };
    // Vulkan retains the building and indexes the stand plume. Snapshot
    // callers still receive a triangle list. Views expire at the next build.
    struct WorkshopDraw {
        // Join before reading character vertices or changing the avatar.
        std::future<void> skin;
        std::span<const SceneVertex> building;
        std::uint64_t revision{};
        std::size_t buildingFirst{};
        std::span<const std::uint32_t> exhaustIndices;
        std::size_t exhaustFirst{}, exhaustCount{};
    };
    const std::vector<SceneVertex>& build(const SceneState<float>& state,
                                                CFD_simulation* airflow = nullptr,
                                                float frameSeconds = -1, // negative: immediate snapshot
                                                bool drivingView = false, BuildTimes* times = nullptr,
                                                WorkshopDraw* workshopDraw = nullptr);
    std::size_t getMeshVertexCount() const { return meshVertexCount; }
    std::size_t getDustVertexStart() const { return dustVertexStart; }
    std::size_t getPropellerVertexStart() const { return propellerVertexStart; }
    std::size_t getGlassVertexStart() const { return glassVertexStart; }
    std::size_t getSortedGlassStart() const { return sortedGlassStart; }
    // The last build's moving parts at rest in the engine block's frame - the propeller (part 0) first - and the
    // transforms that move each part (by SceneVertex::part) to a state's moment and place it with that
    // state's block pose: for motion-blur sub-frames between builds.
    const std::vector<SceneVertex>& getPropellerVertices() const { return propellerVertices; }
    // Part 0: shaft and hub first, then blades. Moving X-ray internals follow in both meshes.
    std::size_t getHubVertexCount() const { return hubVertexCount; }
    std::size_t getRotorVertexCount() const {
        return std::partition_point(propellerVertices.begin(), propellerVertices.end(),
                                    [](const auto& vertex) { return vertex.part == 0; }) - propellerVertices.begin();
    }
    std::size_t getMovingPartCount() const { return movingParts.size(); }
    void getMovingPartTransforms(const SceneState<float>& state, std::vector<Matrix>& transforms) const;
    Matrix getPropellerTransform(const SceneState<float>& state) const;

    // The avatar, or null when it is unavailable; its vertices are skinned by the last build, in the order of
    // the model's vertex array, so the model's indices, primitives and materials draw them.
    const character::Model* getCharacterModel() const { return avatar.get(); }
    const std::vector<CharacterVertex>& getCharacterVertices() const { return characterVertices; }
    // After the skin job joins, return the previous frame's storage for reuse.
    void takeCharacterPose(std::vector<CharacterVertex>& pose) { pose.swap(characterVertices); }
    // The engineer's chest, in scene units, for a camera looking at her.
    Vector3 getEngineerFocus() const;
    // The flow obstacle's centre in scene units, or nothing while it is out of the flow.
    std::optional<Vector3> getFlowObstacleFocus() const;

    // A light in scene units: its colour is its brightness, range the distance where it has fallen to half.
    using PointLight=render::Point;
    using ShadowBeam=render::Beam;
    using VehicleLights=render::Rig;
    /*
        The light of the last build, in scene units: the hangar's hanging lamp (a spotlight down its shade, its
        brightness the ground power loop's - see SceneState::hangarLampLight), the flames at the exhaust
        outlets, the individual vehicle lamps and the hall bounds.
    */
    struct Lighting {
        // Only shadow maps have independent camera cutoffs.
        static constexpr float lanternShadow_m=120,workshopShadow_m=80;
        static float rangeFade(float distance,float limit) {
            return std::clamp((limit-distance)/(.2f*limit),0.f,1.f);
        }
        PointLight lamp;
        Vector3 lampAxis{0, 0, -1};
        float lampShadow=0;
        Vector3 lightDirection{0, 0, 1}; // Sun by day, Moon at night
        world::RoomLighting rooms{};
        Vector3 skyColor{0.62f, 0.62f, 0.60f};
        Vector3 ambient{0.30f, 0.32f, 0.36f};
        std::vector<PointLight> flames;
        // Only the first group needs atlas space or caster selection.
        std::vector<VehicleLights> vehicles,unshadowed;
        void addVehicle(VehicleLights rig);
        void addTraffic(const traffic::Pose& car);
        Vector3 hallMin{}, hallMax{};
    };
    const Lighting& getLighting() const { return lighting; }
    // The vertices from here on cast the lamp's shadow; those before are the lamp itself.
    std::size_t getShadowCasterStart() const { return shadowCasterStart; }
    // First vertex and count of the elevation rows touched by a light's shadow volume.
    std::pair<uint32_t,uint32_t> shadowTerrain(float centerY, float reach) const;
    std::size_t boatCasterStart() const { return boatStart; }
    std::size_t vehicleCasterStart() const { return boatEnd; } // slab and truck
    std::size_t vehicleCasterEnd() const { return truckEnd; }
    // Omit out-of-range hulls and chassis, not the cables, moorings or slab
    // between them. Consecutive visible vehicles share a single draw.
    void vehicleCasters(auto casts,auto draw) const {
        auto first=boatStart;
        const auto visit=[&](const auto& bodies,float radius) {
            for(const auto& body:bodies) {
                if(body.first==body.end || casts(body.position,radius)) continue;
                if(first<body.first) draw(first,body.first-first);
                first=body.end;
            }
        };
        visit(boatDraws,9*test_stand::unitsPerMeter);
        visit(truckDraws,7*test_stand::unitsPerMeter);
        if(first<truckEnd) draw(first,truckEnd-first);
    }
    // The hangar's simulated wall plates, lamp and cables (see hangar.hpp), for inspection.
    const std::vector<hangar::WallPlate>& getWallPlates() const { return plates; }
    const hangar::Lamp& getLamp() const { return lamp; }
    // The hall's own coarse CFD (see hangar::hallAirflowSettings), running while the stand's airflow drives it.
    const CFD_simulation* getHallAirflow() const { return hallAir.get(); }

private:
    struct Plume {
        float smoke{};
        float flame{};
    };
    void buildMesh(const SceneState<float>& state, std::vector<SceneVertex>& mesh,
                   std::vector<SceneVertex>& translucent, std::vector<SceneVertex>& glass,
                   std::vector<SceneVertex>& moving,
                   std::vector<MovingPart>& parts);
    std::size_t buildPropeller(const SceneState<float>& state, std::vector<SceneVertex>& mesh) const;
    void buildDust(const SceneState<float>& state);
    void buildEngineer();
    void buildSkirt();
    void buildCharacter();
    void resetEngineer(SceneModel model, float propellerDiameter_m);
    void dressSkirt();
    void advanceAirflow(float dt, CFD_simulation* airflow);
    void advanceDust(float dt, CFD_simulation* airflow);
    void buildSmoke();
    void advanceSmoke(float dt, const SceneState<float>& state, CFD_simulation* airflow);
    void advanceExhaust(float dt, const SceneState<float>& state, CFD_simulation* airflow);
    void advanceBoatExhaust(float dt);
    void buildWeatherEffects();
    void buildSplashes();
    void buildTerrain(float frameSeconds);
    void buildNativeTerrain(float radius);
    struct TerrainOnly {};
    explicit Scene(TerrainOnly);
    enum class TerrainJob { full, buildings, furniture };
    bool inspectNetwork=false;
    std::uint64_t routeInputRevision=0;
    std::shared_ptr<route_inspection::Worker> routeWorker;
    bool presentingRoutes=false;
    void updateRoutes();
    void presentRoutes();
    void clearPublishedRoutes();
    std::optional<float> routeHeight(Vector2 position,float ceiling,std::optional<float> previous) const;
    std::optional<float> tyreHeight(float x,float y,float chassisZ) const;
    void submitTerrain(float elapsed,TerrainJob job);
    void publishTerrain();
    void resetTerrainFrame(bool projectionChanged=true);
    std::uint64_t deliveryEpoch=0;
    enum class FlightShift { none, away, home };
    FlightShift flightShift=FlightShift::none;
    void changeFlightFrame(std::optional<world::LocalFrame> next);
    void carryTruck(float before);
    void refreshLocalSurface();
    float interpolatedHeight(float x,float y) const;
    std::optional<float> waterPlane(float x,float y,float* basis=nullptr,bool* spill=nullptr,
                                    float bank=0) const;
    workshop::LaunchBed::Column naturalColumn(Vector3 p,float reference,float ground,float bank) const;
    workshop::LaunchBed::Column waterColumn(Vector3 p,float reference,float ground,float bank) const;
    float groundHeight(Vector3 p,float* slope) const;
    struct SceneryWork;
    std::unique_ptr<SceneryWork> sceneryWork;
    std::shared_ptr<world::routes::RouteFocus> sceneryFocus;
    void updateSceneryFocus();
    template<class Work> void scheduleSceneryTiles(std::span<const world::MapData> maps,Work work);
    void buildMapObjects(bool buildingsOnly=false);
    void buildMapLayer(bool vegetation);
    void selectGrass(Vector3 eye,const std::array<Vector4,4>& planes,bool warm=false);
    static void grassModels(std::array<std::vector<SceneVertex>,lodCount>& models);
    float terrainIndex(float offset) const;
    float foundationDepth(const Instance& building) const;
    void buildRouteFurniture();
    void appendRouteBarriers(Vector2 center,bool launch);
    bool nearRouteRail(Vector2 position) const;
    void buildLevelCrossings();
    void advanceCrossings(float dt);
    void selectCrossings(Vector3 eye);
    void crossingBarriers(Vector2 centre);
    void refreshBarriers(Vector2 center,bool launch,bool spawning=false);
    Car::Ground truckSurface(float x,float y,float chassisZ) const;
    void buildPlanetGlobe();
    void resetCables(const SceneState<float>& state, float propellerDiameter_m);
    void resetHangar(const SceneState<float>& state, float propellerDiameter_m);
    void advanceHangar(float dt, const SceneState<float>& state, CFD_simulation* airflow);
    using Launch=workshop::FishingBoat;
    void buildFishingBoat(std::vector<SceneVertex>& mesh,const Launch& b);
    void buildLaunches(std::vector<SceneVertex>& mesh);
    Vector3 boatPosition(const Launch& b) const;
    void switchLaunch(size_t id);
    Launch& launchAt(size_t id) { return id==activeLaunch ? boat : *launches[id].parked; }
    const Launch& launchAt(size_t id) const { return id==activeLaunch ? boat : *launches[id].parked; }
    Car& truckAt(size_t id) { return id==activeTruck ? truck : *fleet[id].parked; }
    const Car& truckAt(size_t id) const { return id==activeTruck ? truck : *fleet[id].parked; }
    float buildingCardRange(const view_settings::Scenery& ranges) const {
        return std::min(buildingRadiusLimit(),ranges.buildingReach()*test_stand::unitsPerMeter);
    }
    float vehicleCardRange(const view_settings::Scenery& ranges) const {
        return std::min(cameraRadius(),buildingCardRange(ranges));
    }
    bool cardInRange(SceneryLod card,Vector3 eye,Vector3 position,float reach) const {
        return captures[card-hangarCard] && Vector3DistanceSqr(eye,position)<reach*reach;
    }
    void collectLantern(const Launch& vessel,size_t id);
    void collectTruckLights(const Car& t,float shadowStrength,size_t id);
    void buildTruck(std::vector<SceneVertex>& mesh,const Car& t,std::vector<SceneVertex>& panes,bool portrait=false);
    bool boatInMeshRange(Vector3 eye,const Launch& b) const;
    bool boatInMeshRange(Vector3 eye) const { return boatInMeshRange(eye,boat); }
    bool truckInMeshRange(Vector3 eye,Vector3 position) const;
    void buildTrucks(std::vector<SceneVertex>& mesh);
    void updateRoadTraffic(float seconds);
    void buildTraffic();
    void buildTrains(double dt,BuildTimes* times);
    std::unique_ptr<trains::Worker<trains::Simulation>> trainWorker;
    std::weak_ptr<const trains::Network> lastRail;
    uint64_t railRevision=0,pointCommand=0,recoveryCommand=0;
    std::optional<Vector3> pickedLever;
    std::string railMessage;
    std::set<CrossingId> trainHolds,manualHolds;
    void selectTrafficCards(Vector3 eye,float reach);
    struct TrainCard {Vector3 p;float yaw;int type;};
    std::vector<TrainCard> trainCards;
    std::vector<TrafficDraw> trafficDraws;
    std::unique_ptr<traffic::Worker> trafficWorker;
    std::shared_ptr<const traffic::Scenery> trafficScenery;
    std::shared_ptr<const traffic::Scenery> buildTrafficScenery(std::span<const Instance> forest) const;
    std::vector<traffic::Pose> trafficPoses;
    Vector3 trafficForward{1,0,0};
    float trafficConeCos=.65f;
    std::unique_ptr<Car> trafficProxy; // one unpowered drawing jig, not a simulated vehicle
    bool selectVehicleCards(Vector3 eye,float reach,SceneryLod card);
    void rememberTruckSite();
    void switchTruck(size_t id);
    std::optional<float> spawnFloor(Vector3 eye,float heading);
    std::optional<Vector2> truckLocal(size_t id) const;
    void truckBarriers(Vector2 center,bool includeTrucks);
    void launchObstacles(Vector2 center,std::optional<size_t> skip={});
    void coupleTrailer(delivery::Id id);
    void stepTrailers(float dt);
    void trailerContact(Flatbed& bed);
    void advanceTraffic(float seconds,Vector3 eye,bool drive,Car::Controls keys={});
    void rememberParkedTruck(size_t id);
    void leaveTruck();
    using Hook=Winch::Anchor;
    using Kind=Winch::Kind;
    Winch::End boatEye(const Launch& b,Winch::Vec3 p) const;
    Winch::End winchEndpoint(Hook anchor) const;
    Winch& drumFor(Hook vehicle);
    std::optional<Winch::Tow>& inbound(Hook vehicle);
    void releaseLine(Hook source);
    bool trailerInUse(delivery::Id id) const;
    void applyLineImpulse(Hook target,Winch::Vec3 impulse,float seconds,const Crane* crane=nullptr);
    void finishLine(Winch& w,Hook before);
    bool playerAtOtherEnd(Hook target) const;
    bool pairAwake(Hook vehicle,Vector3 eye);
    void advancePair(Hook vehicle,float seconds,Car::Controls keys={},Launch::Controls helm={});
    void stepTruck(size_t id,float seconds,Car::Controls keys);
    void stepLaunch(size_t id,float seconds,Launch::Controls controls);
    const workshop::LaunchBed* launchBed(size_t id);
    void invalidateBed() {
        for(auto& slot:launches) slot.bed.reset();
    }
    void stepRig(Launch& b,float seconds,const Launch::Controls& controls);
    void alignLaunchRopes(size_t id);
    void buildCable(std::vector<SceneVertex>& mesh,const Winch& w,Winch::Vec3 source,
                    Winch::Vec3 tip,bool rope=false) const;
    void buildWinch(std::vector<SceneVertex>& mesh,const Winch& w,Winch::Vec3 from) const;
    float launchWaterline(Vector3 p) const;
    struct LaunchSite {
        Vector2 center,post; // workshop metres, not relative to the boat datum
        float heading;
        size_t cleat;
    };
    std::optional<LaunchSite> findBerth(const Launch& b) const;
    Winch::Vec3 hangarPost() const;
    void prepareHangarLaunch();
    void buildMoorings(std::vector<SceneVertex>& mesh);
    std::optional<std::pair<Winch::Vec3,Winch::Vec3>> nearestPost() const;
    std::vector<Winch::Vec3> posts;
    std::optional<Vector2> postCentre;
    std::uint64_t postRevision=0;
    void advanceTruckExhaust(float dt);
    Car::WaterEnvironment truckWater();
    Vector2 currentAt(float east,float north);
    void updateLaunchCurrent();
    std::optional<float> pickMesh(Vector3 eye,Vector3 direction,size_t first,size_t end) const;
    void buildWake(std::vector<SceneVertex>& mesh,const workshop::CanalWater& patch,float datumX);
    std::optional<bool> mappedWater(float east_m,float north_m) const;
    std::optional<float> mappedCoverage(float east_m,float north_m) const;
    void recenterLaunch();
    void setSailingFrame(std::optional<world::LocalFrame> frame);
    bool launchSiteClear(Vector2 p,float heading,std::optional<size_t> skip={}) const;
    float boatDatumX() const { return hall.fore_m+2; }
    void updateSlipway(const SceneState<float>& state);
    void rebuildHangarMesh(const SceneState<float>& state);
    void buildHangarStatic(const SceneState<float>& state);
    void buildHangar(std::vector<SceneVertex>& mesh, const SceneState<float>& state) const;
    void resetFuelSupply(const SceneState<float>& state);
    void buildLamp(std::vector<SceneVertex>& mesh, const SceneState<float>& state) const;
    void updateLighting(const SceneState<float>& state);
    std::array<float, 3> cableEngineEnd(const SceneState<float>& state, const std::array<float, 3>& local_m) const;

    struct Dust {
        std::array<float, 3> position_m;
        float age_s;
        float life_s;
        float spin;
    };
    static constexpr float dustFadeIn_s = 3;
    static constexpr float dustFadeOut_s = 4;

    // A streakline: the puffs from one nozzle, newest first. A smooth tube runs through them, broken where a puff
    // was lost in an obstacle.
    struct SprayParticle {
        hangar::Vec3 position_m, velocity_m_s;
        float age_s, weight;
        bool oil, airborne;
    };
    void advanceSpray(float dt, const SceneState<float>& state, CFD_simulation* airflow);
    void buildSpray();
    std::vector<SprayParticle> spray;
    std::array<double, 4> sprayDebt{};
    unsigned spraySeed = 193;
    struct SmokePuff {
        std::array<float, 3> position_m;
        float age_s;
        bool joinedToOlder;
        float speed_m_s = 0;   // the air's, which stretches and so thins the line
        float fade_s = 0;      // age weighted by speed: fast air spreads the smoke thin, and it fades sooner
        float density = 1;     // how much smoke it carries (exhaust smoke: the outlet's at release)
    };
    struct SmokeLine {
        std::array<float, 3> nozzle_m;
        std::vector<SmokePuff> puffs;
        float travel_m = 0;
        std::array<float, 3> jet_m_s{};   // an exhaust outlet's gas leaving it, slowed by the air it mixes into
        float radius_m = 0;               // an exhaust outlet's bore
    };
    void buildExhaust(std::vector<SceneVertex>& mesh,std::span<const SmokeLine> lines,
                      Matrix rotation=MatrixIdentity(), Vector3 origin={},
                      std::vector<std::uint32_t>* indices=nullptr) const;
    static constexpr float smokeLife_s = 3;          // in still air
    static constexpr float smokeFastFade_m_s = 6;    // at this air speed, smoke fades twice as fast
    static float smokeFadeRate(float speed_m_s) { return 1 + std::max(speed_m_s, 0.0f) / smokeFastFade_m_s; }
    float smokeLife() const { return smokeLife_s * (1 - 0.8f * smokeDiffusion); }
    static constexpr float exhaustLife_s = 0.35f;
    static constexpr float exhaustJet_m_s = 14;
    static constexpr float exhaustJetDecay_s = 0.035f;
    float propellerDiameter() const { return engineerPropellerDiameter_m > 0 ? engineerPropellerDiameter_m : 2.1f; }

    SceneState<float> previous;
    bool sampled = false;
    std::array<Plume, 2> plumes{};
    std::vector<Plume> outletPlumes;     // per layout pipe route; only exhaust outlets'
    std::vector<SmokeLine> exhaustLines; // per exhaust outlet, while an airflow carries them
    std::vector<SmokeLine> boatExhaustLines; // boat-local exhaust streaklines, advected by breeze and boat motion
    float boatExhaustTime = 0;
    std::array<SmokeLine,2> truckExhaustLines{}; // world metres, one streak per silencer
    std::optional<EngineerGirl> engineer;
    SceneModel engineerModel = SceneModel::v8;
    float engineerPropellerDiameter_m = 0;
    std::vector<SceneVertex> vertices;
    // Local geometry, before applying this frame's elastic block motion.
    std::vector<SceneVertex> shellMesh,outerPipes,standVertices,engineMesh,hangarServices,standExhaust;
    std::vector<std::uint32_t> standIndices;
    std::vector<float> outerWallTemperatures;
    std::vector<SceneVertex> propellerVertices;   // every moving part at rest, the propeller first
    std::vector<MovingPart> movingParts;
    std::vector<Matrix> partTransforms;
    std::size_t boatStart = 0, boatEnd = 0;
    std::size_t truckEnd = 0;
    std::size_t hangarStart = 0;
    // Slot zero follows the current berth. The selected slot's car lives
    // in 'truck'; inactive slots own their actual engines and running gear.
    struct TruckSlot {
        std::unique_ptr<Car> parked;
        world::Geodetic site{},spawn{};
        float spawnHeading=0;
        bool hangarSpawn=false;
        std::vector<SceneVertex> mesh,panes;
    };
    std::vector<TruckSlot> fleet=std::vector<TruckSlot>(1);
    bool rigWaiting(const Car& t,delivery::Id id,const delivery::Body& cargo) const {
        const auto& target=t.crane.target;
        if(!(target.kind==Winch::Kind::crate && target.id==id) &&
           !(t.trailer && cargo.support==t.trailer)) return false;
        auto p=cargo.motion.p;
        if(id>=practiceFirst && !remoteFlight() && !sailingFrame &&
           std::hypot(p.x,p.y)<100 && std::hypot(t.x,t.y)<100) return false;
        return !mappedCoverage(p.x,p.y) || !mappedCoverage(t.x,t.y);
    }
    bool vehicleGroundReady(size_t id) const {
        const auto& t=truckAt(id);
        if(t.trailer || t.crane.attached())
            for(auto& [key,body]:crates) if(rigWaiting(t,key,body)) return false;
        return !id || !terrainGrid.empty() || (fleet[id].hangarSpawn && !remoteFlight() && !sailingFrame);
    }
    struct LaunchSlot {
        std::unique_ptr<Launch> parked;
        // Outside the local sailing frame keep a double-precision site.
        std::optional<world::Geodetic> distant;
        Vector2 spawn{Launch::dockX,0};
        float spawnHeading=PI/2;
        std::optional<world::LocalFrame> spawnFrame;
        std::optional<workshop::LaunchBed> bed;
        std::uint64_t bedRevision=0;
        std::uint64_t ropeRevision=~std::uint64_t{};
        // Only the stock slot has an automatically selected workshop berth.
        std::optional<LaunchSite> berth;
        std::uint64_t berthRevision=~std::uint64_t{};
        bool waitingForBerth=false;
    };
    using Launches=std::vector<LaunchSlot>;
    Launches launches=Launches(1);
    size_t activeLaunch=0;
    size_t activeTruck=0;
    std::optional<world::Geodetic> truckFlightOrigin;
    float truckDatum_m=0;
    struct VehicleDraw {
        size_t id,first,end,glassFirst,glassEnd;
        Vector3 position;
        float heading;
        std::optional<Vector3> cardCentre;
    };
    std::vector<VehicleDraw> truckDraws,boatDraws;
    struct TrailerDraw { delivery::Id id; size_t first,end; };
    std::vector<TrailerDraw> trailerDraws;
    std::vector<SceneVertex> truckGlass;
    std::size_t hubVertexCount = 0, propellerVertexStart = 0, meshVertexCount = 0, dustVertexStart = 0;
    std::vector<Dust> dust;
    float dustSpawnClock = 0;
    std::minstd_rand dustRandom{20250601};
    std::vector<SmokeLine> smoke;
    float smokeCell_m = 0.085f;
    bool wing = true;
    test_stand::FlowObstaclePose flowObstaclePose;
    bool smokeLines = true;
    bool xray = false;
    view_settings::XRayGroups xrayGroups;
    std::optional<engine_editor::PartRef> selection;
    std::vector<SceneVertex> translucentEngine;   // editor highlight and fallback smoke, drawn with the dust
    std::vector<SceneVertex> xrayGlassMesh;
    std::size_t glassVertexStart = 0, sortedGlassStart = 0;
    float rakeHeight_m = 1.35f;
    std::array<float, 2> smokeRakeOffset_m{0, .52f};
    bool smokeRakeHorizontal = false;
    float smokeDiffusion = 0;
    float smokeNozzleSpacing = 1;
    bool engineerEnabled = true;
    float engineerWind_m_s = 0;
    std::optional<std::array<float, 2>> engineerFeet_m;   // her default spot unless placed
    std::optional<float> engineerHeading_rad;
    // The airflow is told where the engineer and the flow obstacle are whenever they change, and when it is
    // a new solver.
    unsigned obstacleVersion = 0, syncedObstacleVersion = 0;
    std::uint64_t syncedAirflow = 0;

    std::unique_ptr<character::Model> avatar;
    std::string avatarName;
    bool clothSkirt = false;
    std::unique_ptr<character::Rig> rig;
    std::unique_ptr<character::EngineerAnimator> animator;
    std::vector<character::Rig::SkinnedVertex> skinned;
    std::vector<CharacterVertex> characterVertices;

    // The hangar: its frame, roof, floor, tools and the world outside are built once per stand; the wall
    // plates, the lamp and the cables move.
    struct Cable {
        hangar::Rope rope;
        std::array<float, 3> anchor_m;   // on the engine, in its own frame
        std::array<float, 3> far_m;      // where it is led away to
        Vector4 strandA, strandB;
        bool groundPower = false;
    };
    bool hangarReady = false;
    SceneModel hangarModel = SceneModel::v8;
    float hangarDiameter_m = 0;
    hangar::Hall hall{};
    hangar::Footings footings{};
    std::uint64_t slipRevision=~std::uint64_t{};
    std::vector<hangar::WallPlate> plates;
    hangar::Lamp lamp;
    std::vector<Cable> cables;
    double groundPowerDashDistance_m = 0;
    std::array<double, 2> governorDash_m{};
    double chargeTravel_m{};
    double lampDashDistance_m = 0, radioDashDistance_m = 0;
    std::vector<hangar::Vec3> lampFeed, radioFeed;  // load to cart, metres
    std::vector<Vector3> mainsFeed, windingFeed, bridgeFeed, regulatorFeed;
    double supplyDash_m = 0;
    std::vector<double> wireDashDistance_m;
    std::vector<PipeRoute<float>> seatedPipes;
    std::optional<FuelSupplyRoutes<float>> fuelRoutes;
    hangar::Rope fuelHose;
    LayoutPoint<float> fuelTankCentre_m{}, fuelTankHalf_m{}, fuelTankOutlet_m{};
    std::vector<std::vector<double>> liquidDashDistance_m;
    std::vector<double> radiatorDashDistance_m;
    std::unique_ptr<CFD_simulation> hallAir;
    std::uint64_t hallAirFollows = 0;    // the instance of the stand's airflow whose propeller loads drive it
    std::vector<SceneVertex> hangarStatic;
    // The plate vertices are the first range in hangarServices.
    size_t wallPlateCount=0;
    std::uint64_t hangarRevision = 0;
    Lighting lighting;
    std::size_t shadowCasterStart = 0;
    world::PlanetWorld planetWorld;
    struct Berth {
        std::optional<world::LocalFrame> sailingFrame;
        workshop::FishingBoat launch;
        Car truck;
        Launches launches=Launches(1);
        size_t activeLaunch=0;
        std::map<delivery::Id,Flatbed> trailers;
        std::map<delivery::Id,delivery::Body> practice;
        std::vector<TruckSlot> fleet=std::vector<TruckSlot>(1);
        workshop::FishingGame game;
        std::optional<std::array<float,2>> feet;
        std::optional<float> heading;
        test_stand::FlowObstaclePose obstacle;
        bool wing=true, smokeLines=true, horizontal=false;
        std::array<float,2> rakeOffset{0,.52f};
        float rakeHeight=1.35f, diffusion=0, spacing=1;
    };
    std::array<std::unique_ptr<Berth>,world::workshopLocations.size()> berths;
    std::optional<world::LocalFrame> flightFrame;
    std::optional<world::LocalFrame> sailingFrame;
    world::DepthWindow depthWindow{};
    float bottomDepth(world::Geodetic geo,float& bank) const;
    float shoreDetailAt(Vector3 p) const;
    std::optional<float> bedDrop(Vector3 p,Vector2 uv,world::BedCache& cache) const;
    float shoreWeight(Vector3 p) const;
    float solidHeightAt(Vector3 p) const;
    world::WeatherSample weather;
    Mud::Rain groundRain;
    Vector2 lastRainPosition{};
    world::CelestialSky celestial{};
    std::vector<Instance> houses, towers;
    // Footprint jobs borrow the resident forest read-only. Replacing the
    // local frame can retire that forest before the worker acknowledges cancellation.
    std::shared_ptr<std::vector<Instance>> trees=std::make_shared<std::vector<Instance>>();
    // Distances to a point or a tower's vertical segment change by at
    // most the distance travelled. Cache LOD decisions up to that limit.
    struct SelectionRun {
        static constexpr size_t width=64;
        Vector3 eye{};
        float clearance=0,range=0,transition=0,meshLimit=0;
        std::array<unsigned char,width> models{};
    };
    struct SelectionCache {
        std::vector<SelectionRun> runs;
        std::vector<float> foundations;
    };
    struct BuildingPatch {
        world::TileKey key;
        size_t firstHouse,firstTower,houseCount,towerCount;
        Vector3 center;
        float radius;
        SelectionCache homes{},blocks{};
    };
    std::vector<BuildingPatch> buildingPatches;
    bool buildingPatchVisible(const BuildingPatch& patch) const;
    void invalidateChangedBuildings(Scene& next);
    struct Arrival {
        world::TileKey key{};
        std::chrono::steady_clock::time_point time{};
    };
    std::array<Arrival,std::tuple_size_v<world::SkylineWindow>> arrivals{};
    // Contiguous runs in trees. Only nearby patches need individual LOD,
    // collision and shadow checks. Distant patches share the same quad.
    enum class TreeSelection { culled, nearby, distant, boundary };
    struct TreePatch {
        std::size_t first, count;
        Vector3 center;
        float radius;
        TreeSelection selection=TreeSelection::culled;
        SelectionCache cache{};
        void updateBounds(std::span<const Instance> trees);
    };
    std::vector<TreePatch> treePatches;
    void shakeTree(planar_contact::VegetationImpact hit);
    void shed(const Instance& tree,int count,float retained);
    static constexpr int leafLimit=640;
    std::array<Vector4,4> impulses{};
    std::array<float,4> ages{};
    struct FallingLeaf : Instance { Vector2 drift; };
    std::vector<FallingLeaf> litter;
    unsigned leafSeed=95731;
    float leafSampleTime=0;
    float leafRandom() {
        return float(world::mixBits(++leafSeed)>>8)/16777216.f;
    }
    // Streaming a map several kilometres away must not rebuild the local
    // grass masks. Track consulted atlas slots, including missing tiles.
    using GrassSlots=std::array<bool,std::tuple_size_v<world::MapWindow>>;
    struct GrassCache {
        GrassSlots cover{},detail{};
        Vector2 origin{};
        std::vector<std::uint64_t> masks;
    };
    std::array<GrassCache,2> grassCaches,readyGrass;
    struct GrassHeights {
        std::uint64_t revision=0;
        Vector2 origin{};
        std::vector<float> z;
    };
    std::array<GrassHeights,2> grassHeights;
    void invalidateGrass(const world::MapWindow& oldMaps,const world::MapWindow& newMaps,
                         bool fine) {
        for(auto& cache:grassCaches) {
            const auto& used=fine ? cache.detail : cache.cover;
            for(size_t i=0;i<used.size();++i)
                if(used[i] && oldMaps[i]!=newMaps[i]) {
                    cache.masks.clear();
                    break;
                }
        }
    }
    std::array<Vector4,4> grassPlanes{};
    std::size_t shadowCards=0;
    std::vector<planar_contact::Barrier> barriers;
    std::optional<Vector2> barrierCenter;
    size_t staticBarrierCount=0;
    bool launchBarriers=false;
    Batches batches;
    std::vector<CrossingSite> crossingSites;
    std::unordered_map<CrossingId,world::CrossingGate> gateStates;
    bool gatesChanged=false;
    Vector3 lastEye{};
    view_settings::Scenery lastRanges{};
    std::uint64_t instanceGeneration = 0, selectedTerrain = ~std::uint64_t{};
    std::uint64_t vegetationTerrain=~std::uint64_t{};
    std::uint64_t buildingGeneration=0,vegetationGeneration=0;
    Vector3 observer{};
    std::optional<world::Geodetic> preloadTarget;
    bool flightObserver=false;
    float localRadius = float(world::StreamPolicy{}.localRadius_m)*world::StreamPolicy::fadeScale*test_stand::unitsPerMeter;
    bool renderWorkshop = true;
    bool waitingForMap = false;
    Vector4 wakeRect{}; // XY bounds in metres, empty outside the active patch
    std::array<float,workshop::CanalWater::side*workshop::CanalWater::side> wakeGrid{};
    bool detailedWorkshop = true;
    bool detailedTruck=false,detailedBoat=false;
    view_settings::Scenery objectRanges{};
    CardSources captures{};
    decltype(boat.layout) capturedLaunch;
    void capture(SceneryLod card,std::span<const SceneVertex> mesh,Vector3 position={},float yaw=0);
    std::vector<Instance> roadSigns;
    void buildSigns();
    void selectSigns(Vector3 eye,const view_settings::Scenery& ranges);
    bool workshopInterior = true;
    world::MapWindow sourceMaps{},mapWindow{};
    std::unique_ptr<world::CurrentService> currents;
    world::HorizonWindow sourceHorizon{},horizonWindow{};
    world::MapWindow buildingWindow{};
    world::SkylineWindow skylineWindow{};
    TerrainJob terrainJob=TerrainJob::full;
    bool buildingsDirty=false;
    std::unordered_map<world::TileKey, world::ElevationData, world::TileKeyHash> terrainTiles;
    using TerrainVertices=std::vector<SceneVertex>;
    std::shared_ptr<TerrainVertices> terrainStorage=std::make_shared<TerrainVertices>();
    void clearTerrainStorage() {
        if(terrainStorage.use_count()==1) terrainStorage->clear();
        else terrainStorage=std::make_shared<TerrainVertices>();
    }
    // The native mesh and its contact surface travel together between the
    // worker and renderer, including on footprint-only jobs.
    struct NativeTerrain;
    std::shared_ptr<const NativeTerrain> nativeTerrain;
    std::uint64_t terrainGeneration = 0;
    std::uint64_t terrainFullRevision = 0;
    int dirtyFirstRow=0,dirtyEndRow=0;
    terrain::Spline terrainSpline;
    std::shared_ptr<const terrain::RoadGrade> roadGrade;
    terrain::WaterSurface waterSurface;
    std::optional<world::TileKey> terrainCenter;
    std::vector<float> terrainGrid;
    std::vector<float> surfaceHeights; // previous inner mesh heights, no duplicated triangle corners
    int terrainCells = 0;
    int innerCells = 0, middleCells = 0;
    float terrainSpacing = 0, outerSpacing = 0, horizonSpacing = 0;
    float tileWidth_m = 0, generatedTrees_m = 0, generatedBuildings_m = 0;
    Vector2 gridCenter{};
    float terrainReference_m = 0;
    float terrainSourceReference_m = 0;
    std::optional<float> coarseDockHeight;
    float terrainBase_m = 0;
    bool terrainReferenceSet = false;
    bool terrainMeshDirty = true;
    int terrainLod = 0;
    static constexpr terrain::Lod terrainDetail{};
    int terrainAltitudeBand = 0;
    bool planetOverview = false;
    // One reusable back buffer. Only the worker touches it between launch
    // and future completion. The future must be destroyed before the buffer.
    std::optional<world::TileKey> meshOrigin;
    std::uint64_t terrainEpoch=0,routeEpoch=0;
    bool hasRouteTerrain() const;
    float terrainElapsed=0;
    float blendElapsed=0;
    std::optional<world::TileKey> submittedCenter;
    std::stop_source terrainStop{std::nostopstate};
    std::stop_token terrainCancel; // worker snapshot only
    std::unique_ptr<Scene> terrainBack;
    std::chrono::steady_clock::time_point terrainRetry{};
    void terrainJobFailed(const char* reason);
    std::future<void> terrainWork;
};

} // namespace SimulatorSandbox
