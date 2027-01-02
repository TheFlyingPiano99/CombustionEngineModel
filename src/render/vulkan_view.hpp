#pragma once
#include "audio/spatial_audio.hpp"
#include "audio/tire_sound.hpp"
#include "audio/radio_stations.hpp"
#include "electrical/workshop_power.hpp"
#include <filesystem>
#include <memory>
#include <optional>
#include <string>
#include "editor/engine_editor.hpp"
#include "engine/scene_state.hpp"
#include "workshop/view_settings.hpp"
#include "workshop/dialogue.hpp"
#include "world/world_clock.hpp"
#include "world/weather_service.hpp"
#include "world/planet_world.hpp"
#include "world/map_tile.hpp"
#include "world/aerial.hpp"
#include "world/bathymetry.hpp"

namespace SimulatorSandbox {

namespace engine_document { struct MeasuredAssembly; template<class T> struct BasicDocument; }
namespace world { class TerrainCache; }
namespace world::residency { struct ArrivalWindow; }
class CFD_simulation;
class GUI;
struct ControlInput;
struct DashboardData;

// Owns the fullscreen window and routes input between the scene and its workshop stations.
class VulkanView {
public:
    // The engineer is the VRM avatar at avatarPath (the bundled one when empty); see Scene. Dropping a
    // .vrm file onto the window swaps her for that avatar.
    explicit VulkanView(const std::filesystem::path& avatarPath = {}, std::optional<bool> clothSkirt = {},
                              const std::filesystem::path& boatEngine = {}, bool engineBaseline = false,
                              bool scriptedDriving = true, bool visibleBenchmark = false);
    struct BaselineFrame {
        double roadSim_s, roadBusy_s, roadSkipped_s, roadBacklog_s;
        std::uint64_t roadSteps, terrainRevision;
        std::size_t traffic;
        float roadRPM, speed;
        bool driving;
        bool predictive;
        double fuel_kg,roll_rad,vertical_Ns,roll_Nms,output_J;
        std::size_t cells;
        std::uint64_t tick_us, maxTick_us, scaledSteps, scaled_us;
        double resting_s;
        double inputAge_ms;
        float detail;
        float presentationCredit_s;
    };
    BaselineFrame baselineFrame() const;
    void resetComparisonCameraClock();
    bool routeCapturePending() const;
    void captureReference(SceneState<float> state,GUI& gui,const std::filesystem::path& directory);
    void testLiveTruckEntry(bool exerciseRecovery = false);
    std::uint64_t presentedFrames() const;
    ~VulkanView();
    void openDeliveries(const std::filesystem::path& path);
    void fitBoat(const engine_document::BasicDocument<float>& document);
    bool isOpen() const;
    bool inMainMenu() const;
    bool inFreeCamera() const;
    bool drivingTruck() const;
    bool standInBackground() const;
    void inspect(engine_document::MeasuredAssembly drawing, bool resumeStand);
    std::optional<std::filesystem::path> chooseEngineFile(bool save);
    const WorkshopPower& workshopPower() const;
    spatial::Listener audioListener() const;
    spatial::Listener vehicleListener(const spatial::Listener& workshop) const;
    spatial::LaunchSound launchSound() const;
    spatial::TrafficSounds trafficSounds(const spatial::Listener& listener) const;
    tire_audio::Frame tireSounds() const;
    tire_audio::SplashFrame splashSounds(const spatial::Listener& listener) const;
    spatial::WinchSound winchSound(const spatial::Listener& listener) const;
    workshop::SpeechCue speechCue() const;
    void restoreReceiver(bool on, WorkshopPower power, const workshop_radio::Tuning& tuning);
    const workshop_radio::Tuning& radioTuning() const;
    bool isRadioOn() const;
    float getRadioFrequency_kHz() const;
    bool isRadioFM() const;
    void setRadioReception(float supply, std::string message, bool live, workshop_radio::Dial stations);
    void teleportWorkshop(std::size_t index);
    void setWeather(world::WeatherSample reading);
    void setDepthWindow(const world::DepthWindow& depths);
    void setMapPreload(std::size_t loaded, std::size_t total);
    void setMapWindow(const world::MapWindow& maps,const world::MapWindow& detail,
                       const world::HorizonWindow& horizon,const world::SkylineWindow& skyline);
    struct StreamingView {
        world::Geodetic center;
        world::TileMemory::Camera preloadCamera;
        bool separateArrival=false;
        std::optional<world::Geodetic> ahead,destination;
        std::uint64_t travelId=0;
        float speed_m_s, buildingRange_m;
        double distance_m, aerialAltitude_m;
        bool space;
    };
    StreamingView streamingView() const;
    void setArrivalWindow(std::uint64_t id,const std::vector<world::TileKey>& keys,
                          const world::residency::ArrivalWindow& tiles);
    void setChartSource(world::TileStreamService::Fetcher fetch,world::WeatherService::Fetcher weather,
                        world::TerrainCache& cache);
    static world::TerrainTile decodeElevationTile(world::TileKey tile, const std::string& png);
    void setElevationTile(world::ElevationData tile);
    void setAerialWindow(const world::AerialWindow& tiles);
    void evictTerrainTiles(const std::vector<world::TileKey>& visible);
    void setTerrainLod(int lod);
    world::Geodetic terrainCenter() const;
    world::Geodetic terrainOrigin() const;
    std::uint64_t deliveryGeneration() const;
    bool remoteFlight() const;
    void flyTo(world::Geodetic location,std::optional<std::size_t> hangar={});
    std::optional<std::size_t> advanceFlight(double seconds);
    bool guidedFlight() const;
    void showTravelError(std::string message);
    void destinationElevation(double metres);
    bool terrainCalibrated() const;
    void setPlanetOverview(bool enabled);
    void togglePlanetOverview();
    bool planetOverview() const;
    std::size_t workshopLocationIndex() const;
    std::size_t workshopLocationCount() const;
    world::Geodetic workshopLocation() const;
    world::SolarPosition solarPosition() const;
    world::LocalTime localTime() const;
    void setLocalTime(std::optional<world::LocalDateTime> value);
    std::string workshopLocationName() const;
    ControlInput readControls(GUI& gui, std::size_t magnetos, bool hasCooling, float frameTime);
    // The airflow, if given, blows the engineer's clothes.
    void draw(const SceneState<float>& state, GUI& gui, const DashboardData& data,
              CFD_simulation* airflow = nullptr);
    // Swaps the engineer for the VRM avatar at path; returns the error, or empty when she was swapped.
    std::string loadAvatar(const std::filesystem::path& path);
    // The current avatar's title, or empty for the procedural engineer.
    std::string getAvatarName() const;
    // The camera, smoke rake, engineer and flow obstacle; the engineer and the obstacle are kept inside the
    // current stand's ranges.
    view_settings::Settings getSettings() const;
    void setSettings(const view_settings::Settings& settings);
    view_settings::Ranges getRanges() const;
    // Desk clicks and X-ray picks share one inspector. Rebuilding the layout restores it silently.
    std::optional<engine_editor::PartRef> getSelection() const;
    void selectPart(const EngineLayout<float>& layout, engine_editor::PartRef part);
    void restoreSelection(std::optional<engine_editor::PartRef> part);

private:
    struct Impl;
    struct Display;
    std::unique_ptr<Display> display;
    // Truck, engine and terrain lifetimes are independent of the GPU.
    std::unique_ptr<class Scene> worldScene;
    std::unique_ptr<Impl> impl;
    std::optional<std::uint64_t> previousLoss, earlierLoss;
    bool exerciseDeviceLoss=false;
    bool secondLoss=false;
};

} // namespace SimulatorSandbox
