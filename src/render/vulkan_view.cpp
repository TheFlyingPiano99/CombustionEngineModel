#include "render/pipeline/packing.hpp"
#include "render/pipeline/uniforms.hpp"
#include "render/pipeline/upload.hpp"
#include "render/pipeline/recovery.hpp"
#include "render/pipeline/probe.hpp"
#include "common/paths.hpp"
#include "car/frame_pacing.hpp"
#include "car/traffic.hpp"
#include "common/game_identity.hpp"
#include "car/presentation_worker.hpp"
#include "common/frame_monitor.hpp"
#include <cstdlib>
#include <thread>
#include <vulkan/vulkan.hpp>
#include "common/image.hpp"
#include "render/vulkan_view.hpp"
#include "render/scene.hpp"
#include "render/route_upload.hpp"
#include "render/railway_upload.hpp"
#include "render/route_preload_worker.hpp"
#include "render/scenery_upload.hpp"
#include "world/terrain_memory.hpp"
#include "world/route_window.hpp"
#include "render/route_frame_probe.hpp"
#include "render/reference_scene.hpp"
#include "render/frame_adapter.hpp"
#include "render/geometry_adapter.hpp"
#include "render/route_controls.hpp"
#include "car/predictive_drive.hpp"
#include "render/forward_plus.hpp"
#include "render/pipeline/vulkan.hpp"
#include "render/pipeline/capture.hpp"
#include "render/shadow_probe.hpp"
#include "render/sun_shadows.hpp"
#include "render/scene_depth.hpp"
#include "render/sky_lighting.hpp"
#include "render/camera_motion.hpp"
#include "render/inventory_compass.hpp"
#include "render/inventory.hpp"
#include "render/contracts.hpp"
#include "render/delivery_map.hpp"
#include "render/railway_map.hpp"
#include "render/train_inspection.hpp"
#include "render/inventory_book.hpp"
#include "render/shutter_sampling.hpp"
#include "layout/propeller_geometry.hpp"
#include <span>
#include "ui/gui.hpp"
#include "ui/chrome.hpp"
#include "ui/radio.hpp"
#include "ui/vehicle_bay.hpp"
#include "editor/engine_dialog.hpp"
#include "workshop/workshop_layout.hpp"
#include "workshop/component_comments.hpp"
#include "audio/workshop_radio.hpp"
#include "audio/radio_http.hpp"
#include "world/star_catalog.hpp"
#include "world/world_travel.hpp"
#include "world/terrain_cache.hpp"
#include "ui/workshop_ui.hpp"
#include "ui/navigation_map.hpp"
#include "ui/dialogue_ui.hpp"
#include "ui/assembly_desk.hpp"
#include <algorithm>
#include <array>
#include <cctype>
#include <cstddef>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <future>
#include <iostream>
#include <limits>
#include <map>
#include <random>
#include <sstream>
#include <stdexcept>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

namespace SimulatorSandbox {

namespace {
    struct GlfwSession {
        GlfwSession() {
#ifdef __APPLE__
            glfwInitVulkanLoader(vkGetInstanceProcAddr);
#endif
            if (!glfwInit()) throw std::runtime_error("Could not initialize GLFW");
        }
        ~GlfwSession() { glfwTerminate(); }
    };

    constexpr uint64_t gpuWaitSliceNs = 50'000'000;
    constexpr auto sceneFormat = vk::Format::eR16G16B16A16Sfloat;

    void check(vk::Result result, const char* operation) {
        if (result == vk::Result::eErrorDeviceLost) throw vk::DeviceLostError(operation);
        if (result != vk::Result::eSuccess) {
            throw std::runtime_error(std::string(operation) + ": " + vk::to_string(result));
        }
    }

    std::vector<uint32_t> readShader(const char* name) {
        const auto path = paths::resources() / "shaders" / name;
        std::ifstream input(path, std::ios::binary | std::ios::ate);
        const std::streamoff size = input.tellg();
        if (size <= 0 || size % sizeof(uint32_t) != 0) {
            throw std::runtime_error("Invalid Vulkan shader: " + path.string());
        }
        std::vector<uint32_t> words(static_cast<std::size_t>(size) / sizeof(uint32_t));
        input.seekg(0);
        if (!input.read(reinterpret_cast<char*>(words.data()), size)) {
            throw std::runtime_error("Could not read Vulkan shader: " + path.string());
        }
        return words;
    }

    using render::CameraPush;
    using render::CharacterPush;

    using render::BlurPush;
    using render::PropellerPush;

    // A moving part's transform and time at one sub-frame, as propeller_blur.vert reads them (std430).
    struct PropellerMoment {
        float16 model;
        float time;
        float padding[3];
    };
    static_assert(sizeof(PropellerMoment) == 80);

    // The hangar's light as lighting.glsl reads it (std140).
    constexpr uint32_t shadowMapSize = sun_shadow::atlasWidth;
    static constexpr auto defaultCascades=sun_shadow::levels(test_stand::unitsPerMeter);
    std::array<sun_shadow::Level,defaultCascades.size()> cascades=defaultCascades;
    using BeamUniform=forward_plus::BeamUniform;
    using VehicleUniform=forward_plus::VehicleUniform;
    using LightingUniform=render::LightingUniform;
    static constexpr size_t routeSlots=std::tuple_size_v<decltype(LightingUniform::routeCoverage)>;
    static_assert(defaultCascades.size()==std::tuple_size_v<decltype(LightingUniform::sun)>);

    struct GpuTexture {
        vk::UniqueImage image;
        vk::UniqueDeviceMemory memory;
        vk::UniqueImageView view;
    };

    enum class SceneBlend { opaque, cutout, translucent, alphaLayer, depthOnly, premultiplied };
    // Specialization ID 0 in scenery.vert and scene.frag. The
    // shadow-only vertex stage defaults to opaque scenery.
    enum class ScenePass : uint32_t { general=0, scenery=1, cards=2, grass=3, plantShadow=4, canopy=5, traffic=6, terrain=7 };

    struct Swapchain {
        std::chrono::steady_clock::duration pacing{};
        std::chrono::steady_clock::time_point deadline{};
        // Match the source artwork. A larger window shouldn't allocate
        // another full-resolution, potentially ultrawide render target.
        static constexpr vk::Extent2D printExtent{uint32_t(inventory::ChartView::width),
                                                  uint32_t(inventory::ChartView::height)};
        vk::Extent2D extent;
        vk::UniqueSwapchainKHR swapchain;
        std::vector<vk::UniqueImageView> colors;
        GpuTexture sceneColor, sceneDepth, propellerSum, internalSum, propellerDepth;
        GpuTexture glassColor, glassDepth;
        vk::UniqueRenderPass sceneRenderPass, propellerRenderPass, presentRenderPass;
        GpuTexture chartPrint;
        vk::UniqueRenderPass inventoryRenderPass, printRenderPass;
        vk::UniquePipeline pipeline, terrainPipeline, prismPipeline;
        vk::UniquePipeline sceneryPipeline, treeCardPipeline, grassPipeline, canopyPipeline, trafficPipeline;
        vk::UniquePipeline characterPipeline, outlinePipeline;
        vk::UniquePipeline glassPipeline, glassDepthPipeline;
        vk::UniquePipeline propellerDepthPipeline, propellerPipeline;
        vk::UniquePipeline blurPipeline, hubDepthPipeline, presentDustPipeline, panelPipeline, chromePipeline;
        vk::UniquePipeline inventoryPipeline, inventoryChromePipeline, printPipeline;
        vk::UniqueFramebuffer printFramebuffer;
        vk::UniqueFramebuffer sceneFramebuffer, glassFramebuffer, propellerFramebuffer, internalFramebuffer;
        std::vector<vk::UniqueFramebuffer> framebuffers;        // per swapchain image
        std::vector<vk::UniqueFramebuffer> inventoryFramebuffers;
        // A present wait can outlive the submission fence. Reuse its semaphore only after reacquiring that image.
        std::vector<vk::UniqueSemaphore> rendered;
    };
}

struct VulkanView::Display {
    explicit Display(bool hiddenWindow): hidden(hiddenWindow) {}
    const bool hidden;
    GLFWmonitor* monitor=nullptr;
    int width=0,height=0;
    GlfwSession glfw;
    const std::int64_t session=std::chrono::system_clock::now().time_since_epoch().count();
    std::unique_ptr<GLFWwindow, decltype(&glfwDestroyWindow)> window{nullptr, glfwDestroyWindow};
    void detach() {
        if(!window) return;
        glfwSetKeyCallback(window.get(),nullptr);
        glfwSetScrollCallback(window.get(),nullptr);
        glfwSetCharCallback(window.get(),nullptr);
        glfwSetMouseButtonCallback(window.get(),nullptr);
        glfwSetDropCallback(window.get(),nullptr);
        glfwSetWindowUserPointer(window.get(),nullptr);
        glfwSetCursor(window.get(),nullptr);
    }
    bool retry(const char* message) {
        const auto old=glfwGetWindowAttrib(window.get(),GLFW_AUTO_ICONIFY);
        glfwSetWindowAttrib(window.get(),GLFW_AUTO_ICONIFY,GLFW_FALSE);
        const bool again=engine_document::retrySimulation(message);
        glfwSetWindowAttrib(window.get(),GLFW_AUTO_ICONIFY,old);
        return again;
    }
};

struct VulkanView::Impl {
    const char* reference=nullptr;
    // Both jobs start before window/scene construction. Only the final
    // immutable mip chain goes to the graphics queue during preload.
    std::shared_future<std::string> starDownload=std::async(std::launch::async,[offline=reference!=nullptr] {
        if(offline) return std::string{};
        std::string body;
        const bool ok=workshop_radio::download(world::stars::url,{
            [] {return false;},[&](workshop_radio::Bytes bytes) {
                if(body.size()+bytes.size()>1024*1024) return false;
                body.append(reinterpret_cast<const char*>(bytes.data()),bytes.size());
                return true;
            }});
        if(!ok) body.clear();
        return body;
    }).share();
    std::future<world::stars::Panorama> starBake=std::async(std::launch::async,[source=starDownload,offline=reference!=nullptr] {
        // A DNS/proxy timeout must not hold up the menu. The fallback
        // contains the same measurements, never a photographic sky.
        std::string_view data;
        try {
            if(source.wait_for(std::chrono::seconds(4))==std::future_status::ready) data=source.get();
        } catch(const std::exception& e) {
            std::fprintf(stderr,"[sky] Download failed, using packaged catalogue: %s\n",e.what());
        }
        const auto catalog=world::stars::load(data,(paths::resources() / "assets/sky")/"yale-v50.tsv",
                                              offline ? ReferenceScene::date : std::chrono::system_clock::now());
        std::fprintf(stderr,"[sky] %zu catalogue stars, %zu online bytes\n",catalog.size(),data.size());
        return world::stars::Panorama(catalog);
    });
    Display& display;
    decltype(Display::window)& window;
    vk::UniqueInstance instance;
    vk::UniqueSurfaceKHR surface;
    vk::PhysicalDevice adapter;
    uint32_t queueFamily{};
    vk::UniqueDevice device;
    vk::Queue queue;
    PFN_vkCmdSetCheckpointNV markPass{};
    PFN_vkGetQueueCheckpointDataNV readPasses{};
    PFN_vkGetPhysicalDeviceMemoryProperties2KHR readMemory{};
    VkDeviceSize localUsed{},localBudget{},localPeak{};
    void sampleDeviceMemory() {
        if(!readMemory) return;
        VkPhysicalDeviceMemoryBudgetPropertiesEXT budget{VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_MEMORY_BUDGET_PROPERTIES_EXT};
        VkPhysicalDeviceMemoryProperties2 info{VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_MEMORY_PROPERTIES_2,&budget};
        readMemory(adapter,&info);
        localUsed=localBudget=0;
        for(uint32_t i=0;i<info.memoryProperties.memoryHeapCount;++i) {
            if(!(info.memoryProperties.memoryHeaps[i].flags & VK_MEMORY_HEAP_DEVICE_LOCAL_BIT)) continue;
            localUsed+=budget.heapUsage[i];
            localBudget+=budget.heapBudget[i];
        }
        localPeak=std::max(localPeak,localUsed);
    }
    static constexpr std::array passNames{"begin", "lights", "shadows", "far", "ground", "scenery", "present",
                                          "near mesh", "near roads", "near terrain", "far roads",
                                          "far terrain", "near scenery", "far scenery", "geometry ready"};
    void logDeviceLoss(const char* operation) const noexcept {
        waitPresent();
        std::fprintf(stderr,"[graphics] session=%lld frame=%llu tick=%llu sim=%.6f %s\n",
            static_cast<long long>(display.session),static_cast<unsigned long long>(presentedFrames),
            static_cast<unsigned long long>(scene.truck.engineSteps),scene.truck.time,operation);
        try {
            const auto directory=world::TerrainCache::directory();
            if(directory.empty()) return;
            std::filesystem::create_directories(directory);
            std::ofstream log;
            if(!engineBaseline) log.open(directory/"truck-render.log",std::ios::app);
            std::ostream& out=engineBaseline ? std::cerr : log;
            const auto gpu=adapter.getProperties();
            out<<std::chrono::system_clock::now()<<" UTC session "<<display.session
               <<" tick "<<scene.truck.engineSteps<<" sim "<<scene.truck.time<<" "<<gpu.deviceName.data()<<" driver "<<gpu.driverVersion
               <<" frame "<<presentedFrames<<" rpm "<<scene.truck.rpm<<" "<<(engineBaseline ? "device lost" : operation)
               <<" camera "<<(freeCamera ? "free" : scene.truck.driving ? "driving" : "workshop")
               <<" terrain "<<uploadedTerrain<<" instances "<<uploadedInstances
               <<" eye "<<rayEye.x<<' '<<rayEye.y<<' '<<rayEye.z
               <<" forward "<<rayForward.x<<' '<<rayForward.y<<' '<<rayForward.z
               <<" groundVertices "<<scene.terrainVertices().size()<<" nativeVertices "<<scene.nativeVertices().size()
               <<" indices "<<scene.terrainIndices().size()<<" water "<<scene.hasWaterLayer();
            if(const auto memory=performance::processMemory())
                out<<" commit "<<memory->committed<<" peak "<<memory->peakCommitted<<" resident "<<memory->resident;
            if(readMemory) out<<" gpuUsed "<<localUsed<<" gpuPeak "<<localPeak<<" gpuBudget "<<localBudget;
            out<<std::endl;
            if(!readPasses) return;
            uint32_t count=0;
            readPasses(queue,&count,nullptr);
            std::vector<VkCheckpointDataNV> checkpoints(count,{VK_STRUCTURE_TYPE_CHECKPOINT_DATA_NV});
            if(count) readPasses(queue,&count,checkpoints.data());
            for(const auto& item:checkpoints)
                for(const auto& label:passNames)
                    if(item.pCheckpointMarker==&label)
                        out<<"stage "<<item.stage<<" reached "<<label<<'\n';
        } catch(...) {} // Diagnostics must never prevent recovery.
    }
    vk::UniqueCommandPool commandPool;
    vk::UniqueCommandBuffer command;
    vk::UniqueSemaphore acquired;
    vk::UniqueFence finished;
    // At most one submission, with the same fence and buffer leases as
    // synchronous rendering. The worker never reads mutable scene state.
    route_inspection::PreloadWorker presenter{false};
    std::future<vk::Result> queuedPresent;
    bool refreshSwapchain=false;

    void waitPresent() const {
        // The Windows presentation backend can send synchronous messages
        // to the window owner. Pump events while joining the queue worker.
        using namespace std::chrono_literals;
        while(queuedPresent.valid() && queuedPresent.wait_for(2ms)!=std::future_status::ready)
            glfwPollEvents();
    }

    void collectPresent(GUI& gui) {
        if(!queuedPresent.valid()) return;
        waitPresent();
        auto result=queuedPresent.get();
        if(result==vk::Result::eSuccess || result==vk::Result::eSuboptimalKHR) {
            if(++presentedFrames%60==1) sampleDeviceMemory();
            if(planetMode || localView(rayEye).altitude_m>=scene_depth::LocalView::space_m) adaptiveRange.restartWindow();
            else if(!fixedHangarDetail) adaptiveRange.presented(scenery.minimumFps);
            gui.frameMonitor.presented();
        }
        if(result==vk::Result::eErrorOutOfDateKHR || result==vk::Result::eSuboptimalKHR)
            refreshSwapchain=true;
        else check(result,"Present Vulkan view");
    }
    vk::UniqueDeviceMemory vertexMemory;
    vk::UniqueDeviceMemory hallMemory;
    vk::UniqueBuffer hallBuffer;
    std::uint64_t hallRevision{};
    vk::DeviceSize hallCapacity{};
    vk::UniqueBuffer vertexBuffer;
    std::optional<uint32_t> railwayFamily;
    std::unique_ptr<trains::RailwayBuffers> railwayBuffers;
    std::shared_ptr<const trains::Slice> railwayFlight;
    std::byte* vertexMapped=nullptr;
    vk::DeviceSize vertexBegin=0,vertexEnd=0;
    vk::UniqueDeviceMemory terrainMemory;
    vk::UniqueBuffer terrainBuffer;
    inline static std::atomic<uint64_t> nextDevice{};
    const uint64_t deviceGeneration=++nextDevice;
    render::UploadIssuer routeAllocations{deviceGeneration};
    struct RouteBuffer {
        render::UploadTicket allocation{};
        route_draw::Upload upload;
        vk::DeviceSize allocated=0,capacity=0;
        vk::UniqueDeviceMemory memory;
        vk::UniqueBuffer buffer;
        void clear() {
            buffer.reset();
            memory.reset();
            upload={};
            allocation={};
            allocated=capacity=0;
        }
    };
    RouteBuffer pendingRoutes;
    Vector2 routeEye{};
    static constexpr float routeUnit=test_stand::unitsPerMeter;
    std::map<const route_inspection::Snapshot*,RouteBuffer> routeBuffers;
    const route_inspection::Snapshot* lastRoute=nullptr;
    RouteFrameProbe routeFrames;
    vk::UniqueDeviceMemory modelMemory, modelIndexMemory, instanceMemory;
    vk::UniqueBuffer modelBuffer, modelIndexBuffer, instanceBuffer;
    vk::DeviceSize instanceCapacity=0;
    vk::UniqueDeviceMemory leafMemory;
    vk::UniqueBuffer leafBuffer;
    size_t leafCapacity=0;
    uint32_t leafCount=0;
    // Each asset has a single immutable leaf stream. The other vertex
    // input is a batch of indexed quads (one per visible tree), with the
    // same transform on all four corners. This instances every leaf
    // without uploading thousands of copies for each tree.
    static constexpr uint32_t crownGroup=render::ScenePlan::crownGroup;
    vk::UniqueDeviceMemory bladeMemory;
    vk::UniqueBuffer bladeBuffer;
    uint32_t crownIndices=0;
    struct CrownBatch {
        vk::DeviceSize bladeOffset=0,treeOffset=0;
        uint32_t woodStart=0,trees=0,blades=0,retained=0;
    };
    std::array<CrownBatch,foliage::assets> crowns{};
    std::uint64_t uploadedInstances=0,uploadedBuildings=0,uploadedVegetation=0;
    // Independent from the cached scenery buffer: even switching from
    // a card to moving wheels never changes a tree or building offset.
    vk::UniqueDeviceMemory trafficMemory;
    vk::UniqueBuffer trafficBuffer;
    size_t trafficCapacity=0;
    render::RenderFrame extracted{};
    std::vector<size_t> trafficBatch;
    uint32_t characterGeneration=0;
    using DrawRange=render::IndexRange;
    struct CarGeometry { DrawRange body,wheel; };
    static constexpr int designs=Scene::trafficDesigns;
    std::array<CarGeometry,2*designs> carGeometry{};
    std::array<DrawRange,2*designs> carColour{};
    static constexpr int cardDesigns=Scene::stakeCard-Scene::sevenCard+1;
    std::array<DrawRange,cardDesigns> carCards{};
    std::array<DrawRange,designs> carBeams{};
    std::array<std::array<DrawRange,designs>,defaultCascades.size()> carSun{};
    using ModelCounts=std::array<uint32_t,Scene::lodCount>;
    ModelCounts modelSizes{}, modelStarts{}, beamInstances{};
    ModelCounts nearOnly{},farOnly{};
    std::array<Vector2,Scene::lodCount> batchDistances{};
    std::array<ModelCounts,defaultCascades.size()> sunInstances{};
    SceneryUpload<Scene::Instance,Scene::lodCount> sceneryUpload;
    struct SceneryScratch {
        std::vector<Scene::Instance> packed,casters;
    };
    std::array<SceneryScratch,3> sceneryScratch;
    Vector3 uploadedSun{},uploadedForward{};
    struct LightBounds { Vector3 center; float radius; };
    std::vector<LightBounds> uploadedLights;
    // Only collected with --debug-fps. The fence is CPU wait time, not
    // total GPU time: the previous frame runs concurrently with the CPU.
    struct FrameCosts {
        double sceneMs=0,waitMs=0,sceneryMs=0,drivingMs=0,peakDrivingMs=0;
        unsigned drivingFrames=0;
        unsigned frames=0,uploads=0;
        std::array<double,6> gpuMs{};
        unsigned samples=0;
    } frameCosts;
    vk::UniqueQueryPool gpuTiming;
    double tickMs=0;
    uint64_t tickMask=0;
    bool timingPending=false;

    // Called after the existing frame fence. Never wait for profiling data.
    void readTimings() {
        if(tickMs<0) return;
        if(!gpuTiming) {
            const auto info=adapter.getProperties();
            const auto bits=adapter.getQueueFamilyProperties()[queueFamily].timestampValidBits;
            std::fprintf(stderr,"[render] GPU: %s\n",info.deviceName.data());
            if(!bits) {tickMs=-1;return;}
            tickMs=info.limits.timestampPeriod*1e-6;
            tickMask=~uint64_t{}>>(64-bits);
            gpuTiming=device->createQueryPoolUnique({{},vk::QueryType::eTimestamp,10});
        }
        if(!timingPending) return;
        timingPending=false;
        std::array<uint64_t,10> t{};
        if(device->getQueryPoolResults(*gpuTiming,0,uint32_t(t.size()),sizeof(t),t.data(),sizeof(t[0]),
                                       vk::QueryResultFlagBits::e64)!=vk::Result::eSuccess) return;
        if(engineBaseline) std::fprintf(stderr,"[gpu-ms] %llu %.4f %.4f %.4f %.4f %.4f %.4f\n",
            static_cast<unsigned long long>(presentedFrames),((t[1]-t[0])&tickMask)*tickMs,
            ((t[2]-t[1])&tickMask)*tickMs,((t[3]-t[2])&tickMask)*tickMs,
            ((t[4]-t[3])&tickMask)*tickMs,((t[5]-t[4])&tickMask)*tickMs,((t[6]-t[5])&tickMask)*tickMs);
        if(engineBaseline) std::fprintf(stderr,"[exposure-ms] %llu %.4f %.4f %.4f %.4f\n",
            static_cast<unsigned long long>(presentedFrames),((t[7]-t[5])&tickMask)*tickMs,
            ((t[8]-t[7])&tickMask)*tickMs,((t[9]-t[8])&tickMask)*tickMs,((t[6]-t[9])&tickMask)*tickMs);
        for(size_t i=0;i<frameCosts.gpuMs.size();++i) frameCosts.gpuMs[i]+=((t[i+1]-t[i])&tickMask)*tickMs;
        ++frameCosts.samples;
    }
    view_settings::Scenery scenery;
    performance::AdaptiveRange adaptiveRange;
    GpuTexture starsTexture, moonTexture;
    using PlantAtlas=Scene::PlantAtlas;
    using BakeClock=std::chrono::steady_clock;
    std::array<GpuTexture,2> plantImages;
    vk::UniqueDeviceMemory plantStagingMemory;
    vk::UniqueBuffer plantStaging;
    void* plantMapped=nullptr;
    std::future<float> plantBake;
    std::uint64_t bakeGeneration=0;
    Scene::CardSources bakingObjects{};
    BakeClock::time_point nextBake{},retryPlants{};
    float plantUp=0, pendingUp=0;
    int activePlants=0, nextPlantLayer=-1;
    vk::UniqueShaderModule sceneryShader, plantShadowShader;
    vk::UniqueDeviceMemory mapMemory;
    vk::UniqueBuffer mapBuffer;
    world::MapWindow uploadedMaps{};
    bridge_layout::RoadPaintWindow uploadedPaint{};
    world::HorizonWindow uploadedHorizon{};
    static constexpr std::size_t mapBytes = world::MapTile::slotWords*sizeof(std::uint32_t);
    static constexpr std::size_t coverBytes = world::MapTile::coverWords*sizeof(std::uint32_t);
    static constexpr std::size_t detailBytes = mapBytes*std::tuple_size_v<world::MapWindow>;
    world::AirportAtlas airports;
    decltype(airports.tiles) uploadedAirports{};
    static constexpr std::size_t airportOffset = detailBytes+coverBytes*std::tuple_size_v<world::HorizonWindow>;
    static constexpr std::size_t airportBytes = world::AirportAtlas::slotWords*sizeof(std::uint32_t);
    static constexpr std::size_t trackOffset = airportOffset+sizeof(airports.directory)+
                                              airportBytes*std::tuple_size_v<decltype(airports.tiles)>;
    static_assert(Mud::resolution==512 && Mud::samples==4 && Mud::sampleSpacing==.0625f);
    static constexpr std::size_t trackBytes=Mud::resolution*Mud::resolution;
    std::vector<std::uint32_t> trackStaging;
    // Keep the small wake coefficient grid last: the water shader indexes
    // it relative to the end of the storage buffer.
    static_assert(workshop::CanalWater::side==57 && workshop::CanalWater::dx==.25f);
    world::AerialWindow aerial{},uploadedAerial{};
    world::RoofWindow roofs{},uploadedRoofs{};
    world::SkylineWindow roofSources{};
    struct RoofJob {
        size_t slot;
        world::SkylineTile source;
        world::RoofData output;
    };
    std::future<std::vector<RoofJob>> bakingRoofs;
    std::chrono::steady_clock::time_point nextRoofs{};
    static constexpr std::size_t aerialOffset=trackOffset+trackBytes;
    static constexpr std::size_t roofOffset=aerialOffset+world::AerialTile::count*
        (1+world::AerialTile::pixels)*sizeof(uint32_t);
    static constexpr std::size_t wakeOffset=roofOffset+std::tuple_size_v<world::RoofWindow>*
        world::RoofTile::pixels*sizeof(uint32_t);
    static constexpr std::size_t wakeBytes=57*57*sizeof(float);
    static constexpr std::size_t atlasBytes=wakeOffset+wakeBytes;
    static_assert(atlasBytes<=128*1024*1024 && aerialOffset%16==0 && roofOffset%16==0);

    void updateRoofs(const world::MapWindow& maps,const world::MapWindow& detail,
                     const world::SkylineWindow& skyline) try {
        using namespace std::chrono;
        const auto now=steady_clock::now();
        if(now<nextRoofs) return;
        if(bakingRoofs.valid()) {
            if(bakingRoofs.wait_for(seconds(0))!=std::future_status::ready) return;
            for(auto& job:bakingRoofs.get()) {
                roofSources[job.slot]=std::move(job.source);
                roofs[job.slot]=std::move(job.output);
            }
        }
        nextRoofs=now+milliseconds(100);
        std::vector<RoofJob> jobs;
        auto sources=std::make_unique<world::SkylineWindow>(skyline);
        for(const auto& local:maps) if(local) world::footprintSlot(*sources,local->key)=local;
        for(const auto& local:detail) if(local) world::footprintSlot(*sources,local->key)=local;
        for(size_t i=0;i<sources->size();++i) {
            auto& source=(*sources)[i];
            if(source==roofSources[i]) continue;
            const auto key=source.key();
            if(!key) {
                roofSources[i]={};
                roofs[i].reset();
                continue;
            }
            if(roofs[i] && roofs[i]->key!=*key) roofs[i].reset();
            if((!source.parent || source.parent->buildings.empty()) &&
               std::ranges::none_of(source.children,[](const auto& t) {
                    return t && !t->buildings.empty();
                })) {
                roofs[i].reset();
                roofSources[i]=std::move(source);
                continue;
            }
            if(jobs.size()<12) jobs.push_back({i,std::move(source),{}});
        }
        if(!jobs.empty()) bakingRoofs=std::async(std::launch::async,[jobs=std::move(jobs)]() mutable {
            for(auto& job:jobs) job.output=Scene::bakeRoofs(job.source);
            return std::move(jobs);
        });
    } catch(const std::exception& e) {
        nextRoofs=std::chrono::steady_clock::now()+std::chrono::seconds(5);
        std::fprintf(stderr,"[roofs] Keeping previous tiles: %s\n",e.what());
    }
    Vector2 cloudDrift{};
    float grassPhase=0;
    vk::DeviceSize terrainCapacity = 0;
    bool terrainIndexed = false;
    route_draw::DrawRanges groundRanges;
    std::uint64_t uploadedTerrain = 0;
    vk::DeviceSize vertexCapacity{};
    vk::UniquePipelineLayout pipelineLayout;
    vk::UniqueShaderModule vertexShader, prismShader, fragmentShader, glassFragmentShader, dustFragmentShader;
    // The motion blur pass reads the static scene and the propeller's sum; the propeller's sub-frames read
    // their moments and the static scene's depth.
    vk::UniqueShaderModule fullscreenShader, blurShader, propellerVertexShader, propellerFragmentShader;
    vk::UniqueDescriptorSetLayout blurSetLayout, propellerSetLayout;
    vk::UniquePipelineLayout blurPipelineLayout, glassPipelineLayout, propellerPipelineLayout;
    vk::UniqueSampler blurSampler;
    vk::UniqueDescriptorPool blurPool;
    vk::DescriptorSet blurSet, propellerSet;
    vk::UniqueBuffer momentBuffer;
    vk::UniqueDeviceMemory momentMemory;
    std::vector<PropellerMoment> moments;              // per sub-frame, every moving part's
    std::vector<Matrix> partTransforms;
    vk::DeviceSize momentCapacity{};
    vk::UniqueDeviceMemory splitMemory;
    vk::UniqueBuffer splitBuffer;
    vk::UniqueDeviceMemory panelBaseMemory;
    vk::UniqueBuffer panelBase;
    std::optional<render::PanelCapture> uiSnapshot;
    std::unique_ptr<render::GlobeCapture> globeSnapshot;
    bool checkSplit() const { return reference && std::getenv("ENGINE_TEST_SPLIT_DEPTH"); }
    vk::Format depthFormat = vk::Format::eD16Unorm;      // sampled by the propeller's sub-frames
    vk::Format propellerSumFormat = vk::Format::eR16G16B16A16Sfloat;
    view_settings::Camera camera;
    SceneState<float> previousState;
    bool havePreviousState = false;
    std::minstd_rand shutterJitter{0x5EED};
  // the frame's scene, then the moving geometry at rest
    std::vector<std::pair<float, uint32_t>> glassDrawOrder;  // back to front by triangle centre in camera space
    // The engineer's avatar: skinned vertices streamed every frame, static indices, one texture set per material.
    vk::UniqueDeviceMemory characterVertexMemory, characterIndexMemory;
    vk::UniqueBuffer characterVertexBuffer, characterIndexBuffer;
    vk::DeviceSize characterVertexCapacity{};
    vk::UniqueDescriptorSetLayout characterSetLayout;
    vk::UniquePipelineLayout characterPipelineLayout;
    vk::UniqueShaderModule characterVertexShader, characterFragmentShader, outlineVertexShader, outlineFragmentShader;
    vk::UniqueSampler characterSampler;
    vk::UniqueDescriptorPool characterPool;
    std::vector<vk::DescriptorSet> characterSets;  // per material, then the default material's
    std::vector<GpuTexture> characterTextures;
    bool characterReady = false;
    // The hangar's lighting: its uniforms and the lamp's shadow map, shared by every toon-shaded pass.
    vk::UniqueDescriptorSetLayout lightingSetLayout;
    vk::UniqueDescriptorPool lightingPool;
    vk::DescriptorSet lightingSet;
    vk::UniqueBuffer lightingBuffer;
    vk::UniqueDeviceMemory lightingMemory;
    GpuTexture shadowMap;
    vk::UniqueSampler shadowSampler;
    vk::UniqueRenderPass shadowRenderPass,shadowPreservePass;
    vk::UniqueFramebuffer shadowFramebuffer;
    struct FleetShadows {
        GpuTexture depth;
        vk::DeviceSize allocated=0;
        std::vector<vk::UniqueImageView> layers;
        std::vector<vk::UniqueFramebuffer> targets;
        bool fresh=true;
    } fleetShadows;
    Scene::Lighting frameLighting;
    render::ShadowStats shadowStats;
    vk::UniqueDeviceMemory shadowReadMemory;
    vk::UniqueBuffer shadowReadBuffer;
    size_t shadowReadCapacity=0;
    bool shadowReadPending=false;
    // Opt-in comparison with forced redraw. No snapshots on ordinary frames.
    const bool referenceTiming=reference && std::getenv("ENGINE_TEST_REFERENCE_TIMINGS");
    unsigned motionStep=0;
    const bool testReuse=reference && std::getenv("ENGINE_TEST_SHADOW_REUSE");
    const bool testShadowMotion=reference && std::string_view(reference)=="dock" &&
                                std::getenv("ENGINE_TEST_SHADOW_MOTION");
    bool testShadowGrowth() const {
        return testReuse && std::string_view(reference)=="dock" && extracted.id==5 &&
               std::getenv("ENGINE_TEST_SHADOW_FAILURE");
    }
    std::unique_ptr<render::ShadowProbe> shadowProbe=(testReuse || std::getenv("ENGINE_TEST_SHADOW_HISTORY"))
        ? std::make_unique<render::ShadowProbe>() : nullptr;
    render::Admission admission;
    std::vector<uint64_t> residents;
    // Only the offline comparison may override the qualification profile.
    const render::ShadowBudget fleetBudget=[&] {
        render::ShadowBudget b{8,32,8388608,32ull<<20};
        if(reference) if(const auto* raw=std::getenv("ENGINE_TEST_SHADOW_BUDGET")) {
            std::istringstream input(raw);
            uint64_t layers,faces,texels;
            if(!(input>>layers>>faces>>texels) || !(input>>std::ws).eof() ||
               layers>b.layers || faces>b.faces || texels>b.texels)
                throw std::invalid_argument("Invalid shadow budget (layers faces texels)");
            b.layers=uint32_t(layers);
            b.faces=uint32_t(faces);
            b.texels=texels;
        }
        return b;
    }();
    struct LightBuffer {
        vk::UniqueDeviceMemory memory;
        vk::UniqueBuffer buffer;
        size_t capacity=0;
    } vehicleBuffer,lightSources,lightMasks;
    vk::UniquePipeline lightCullPipeline;
    std::vector<forward_plus::Word4> packedLights;
    std::vector<VehicleUniform> vehicleUniforms;
    vk::UniquePipeline shadowPipeline, prismShadowPipeline, characterShadowPipeline, sceneryShadowPipeline, plantShadowPipeline, trafficShadowPipeline;
    vk::UniquePipeline canopyShadowPipeline;
    std::unique_ptr<Swapchain> frame;
    Scene& scene;
    std::filesystem::path stockLaunch,truckDrawing;
    bool showroom=false,spawnFailed=false;
    garage::Livery order{};
    ui::VehicleBay bay;
    std::vector<Scene::ParkedTruck> parked;
    std::optional<Winch::Anchor> shownHook;
    bool craneNeutral=true,driveNeutral=false;
    double hitchHintUntil=0;
    bool garageAvailable() const {
        return !mainMenu && !profiling && !freeCamera && !planetMode && !scene.truck.driving &&
               !scene.boat.aboard && anchor==Anchor::engine && !browsing() && !truckDrawing.empty();
    }
    bool garageInput(Vector2 mouse,bool click) {
        if(!garageAvailable()) { showroom=false; return false; }
        if(!showroom) {
            if(!((overlaysVisible && chrome.action() == "bay" && click) || uiInput.pressed[GLFW_KEY_B])) return false;
            showroom=true;
            bay.customizing=false;
            spawnFailed=false;
            return true;
        }
        bay.update(order, spawnFailed, chromeWidth, chromeHeight, mouse);
        if (!bay.action().empty()) uiInput.cursor = MOUSE_CURSOR_POINTING_HAND;
        const auto action = click ? bay.action() : std::string{};
        if(uiInput.pressed[GLFW_KEY_ESCAPE] || uiInput.pressed[GLFW_KEY_B] || action == "cancel") {
            showroom=false;
            return true;
        }
        if(action=="vehicles") {
            bay.customizing=false;
            spawnFailed=false;
            return true;
        }
        if(action=="customize") {
            parked=scene.parkedTrucks();
            bay.customizing=true;
            bay.selected=0;
            bay.trucks.clear();
            for(auto& row:parked) bay.trucks.push_back(row.label);
            if(!parked.empty()) bay.mount=parked.front().mount;
            spawnFailed=false;
            return true;
        }
        if(bay.customizing) {
            if(parked.empty()) return true;
            if(parked.front().workshop!=scene.getWorkshopLocationIndex()) {showroom=false;return true;}
            for(size_t i=0;i<parked.size();++i) if(action=="parked"+std::to_string(i)) {
                bay.selected=i;
                bay.mount=parked[i].mount;
                spawnFailed=false;
            }
            for(size_t i=0;i<garage::mountNames.size();++i) if(action=="mount"+std::to_string(i)) {
                bay.mount=garage::Mount(i);
                spawnFailed=false;
            }
            if(action=="order" || uiInput.pressed[GLFW_KEY_ENTER] || uiInput.pressed[GLFW_KEY_KP_ENTER]) {
                showroom=spawnFailed=!scene.refit(parked[bay.selected],bay.mount);
                bay.refitError=scene.refitError;
            }
            return true;
        }
        for(int i=0;i<int(garage::catalogue.size());++i) if(action == "model"+std::to_string(i)) {
            const auto& car=garage::catalogue[i];
            if(order.model!=car.model) order={car.model,car.body,car.wings};
            spawnFailed=false;
        }
        for(int i=0;i<int(garage::paints.size());++i) {
            if(action == "body"+std::to_string(i)) order.body=i;
            if(action == "wing"+std::to_string(i)) order.wings=i;
        }
        if(action == "order" || uiInput.pressed[GLFW_KEY_ENTER] || uiInput.pressed[GLFW_KEY_KP_ENTER]) {
            spawnFailed=!scene.spawnInHangar(order,truckDrawing.parent_path());
            showroom=spawnFailed;
        }
        return true;
    }
    render::Drawable drawable{deviceGeneration};
    bool sceneBuilt=false;
    bool replayProbe=false;
    const char* uploadFault=nullptr;

    void report(render::DeviceEvent event) const {
        using State=render::DeviceEvent::State;
        const char* name=event.state==State::deferred?"suspended":event.state==State::lost?"lost":
                         event.state==State::resized?"resized":"ready";
        std::fprintf(stderr,"[renderer-event] %s device=%llu extent=%llu size=%ux%u frame=%llu tick=%llu\n",
            name,static_cast<unsigned long long>(event.device),static_cast<unsigned long long>(event.extentGeneration),
            event.width,event.height,static_cast<unsigned long long>(event.frame),
            static_cast<unsigned long long>(scene.truck.engineSteps));
    }
    bool dragging = false;
    bool clickCandidate = false;
    Vector2 scenePress{};
    // Look across the engine toward the instrument panel and drafting desk.
    float azimuth = -1.22f;
    float elevation = 0.55f;
    float zoom = 13.0f;
    float standZoom = 13.0f;     // the default distance for the current engine's stand
    bool planetMode = false;
    bool freeCamera = false;
    std::optional<workshop::TrainInspection> trainInspection;
    struct FlightPose {
        Vector3 eye;
        float yaw,pitch;
        world::Geodetic origin;
        bool remote;
    };
    std::optional<FlightPose> orbitReturn;
    std::optional<world::travel::Journey> journey;
    std::unique_ptr<Scene> arrival;
    void retireArrival() {
        if(arrival) retireWorker.submit([old=std::move(arrival)]() mutable { old.reset(); });
    }
    std::optional<double> destinationHeight;
    std::uint64_t travelId=0;
    bool enteringHangar=false;
    std::string travelError;
    double travelErrorUntil=0;

    void cancelFlight() {
        trainInspection.reset();
        retireArrival();
        enteringHangar=false;
        journey.reset();
        destinationHeight.reset();
        flightResidual=freeVelocity={};
    }
    Vector3 flightResidual{};
    Vector3 freeEye{0, -8.0f * test_stand::unitsPerMeter, 3.0f * test_stand::unitsPerMeter};
    Vector3 freeVelocity{}; // metres/s, only while actively flying
    Vector3 freeForward{1, 0, 0};
    float freeYaw = 0;
    float freePitch = 0;
    world::travel::Pose flightStart() const {
        if(planetMode) return world::travel::globePose(rayEye.x,rayEye.y,rayEye.z);
        const auto eye=freeCamera ? freeEye : rayEye;
        const auto forward=freeCamera ? freeForward : rayForward;
        const auto site=scene.locationAt(eye);
        const auto yaw=world::travel::localYaw(std::atan2(forward.y,forward.x),scene.terrainFrame().origin(),site);
        return world::travel::localPose(site,eye.z/test_stand::unitsPerMeter,
            scene.terrainDatum_m(),yaw,
            std::atan2(forward.z,std::hypot(forward.x,forward.y)));
    }
    workshop::FlightSpeed freeSpeed;
    float flightSpeed() const {
        const auto& key=uiInput.keys;
        return freeSpeed.effective(key[GLFW_KEY_LEFT_SHIFT] || key[GLFW_KEY_RIGHT_SHIFT],
                                   key[GLFW_KEY_LEFT_CONTROL] || key[GLFW_KEY_RIGHT_CONTROL]);
    }
    SceneModel viewModel = SceneModel::v8;
    // What the camera orbits; F steps to the next one that is in the scene.
    enum class Anchor { engine, engineer, obstacle, console, desk, radio, board };
    Anchor anchor = Anchor::engine;
    Vector3 target{0.3f, 0, -1.2f};
    std::filesystem::path pendingAvatar;  // dropped onto the window, loaded before the next frame
    std::string avatarError;
    workshop_ui::Input uiInput;
    workshop::Dialogue dialogue;
    inventory::ClientVisit clientVisit;
    void visitClients(float seconds) {
        if(!scene.deliveries || freeCamera) return;
        if(!scene.truck.driving && !scene.boat.aboard) {
            clientVisit.leave(dialogue);
            return;
        }
        auto p=Vector3Scale(vehiclePosition(),1.f/test_stand::unitsPerMeter);
        clientVisit.advance(scene.deliveries->state,scene.deliveryDistrict(),{p.x,p.y,p.z},
                            dialogue,seconds,browsing());
    }
    dialogue_ui::Panel dialoguePanel;
    workshop_ui::Canvas consoleCanvas, deskCanvas, radioCanvas, boardCanvas, chromeCanvas, printCanvas;
    std::vector<workshop_ui::Vertex> paperVertices;
    uint32_t printFirst=0, paperFirst=0, inventoryBackdrop=0;
    std::optional<AssemblyDesk> assemblyDesk;
    int loadedPlate = -1;
    float plateAspect = 1;
    bool plateReady = false;
    GpuTexture plateTexture,bookCover,bookPages;
    vk::UniqueDeviceMemory inkMemory;
    vk::UniqueBuffer inkStaging;
    vk::UniqueDescriptorSetLayout plateLayout;
    vk::UniqueDescriptorPool platePool;
    vk::DescriptorSet plateSet, printSet,coverSet,pagesSet;
    vk::UniquePipelineLayout uiLayout;
    vk::UniqueShaderModule uiVertexShader, uiFragmentShader;
    vk::UniqueDeviceMemory uiMemory;
    vk::UniqueBuffer uiBuffer;
    vk::DeviceSize uiCapacity = 0;
    bool inspectionAllocation=false;
    using ItemPush=render::ItemTransform;
    static_assert(sizeof(ItemPush)<=128);
    Vector4 itemLight{};
    inventory::Carousel carousel;
    inventory::Contracts contracts;
    scripture::Bible bible;
    inventory::BookMesh bookMesh;
    workshop::PaperChart paperChart;
    workshop::PocketCompass compass;
    const inventory::Compass compassModel;
    vk::UniquePipelineLayout inventoryLayout;
    vk::UniqueShaderModule inventoryVertexShader, inventoryFragmentShader;
    vk::UniqueDeviceMemory compassMemory;
    vk::UniqueBuffer compassBuffer;
    std::array<workshop::Surface, 4> surfaces{};
    enum class FloorObject { engineer, obstacle, rake };
    struct FloorDrag {
        FloorObject object;
        Vector2 pointer_m, start_m;
    };
    std::optional<FloorDrag> floorDrag;
    bool radioOn = false, tuningRadio = false;
    WorkshopPower powerSettings;
    bool adjustingVolume = false;
    workshop_radio::Tuner tuner;
    ui::Radio receiver;
    float radioSupply = 0;
    std::string radioMessage;
    bool mainMenu = true, enteredWorkshop = false, overlaysVisible = true, chromeCapture = false;
    route_inspection::Inspection inspection;
    route_inspection::View routeView=route_inspection::View::normal;
    route_inspection::PlacementPanel placementPanel;
    void cycleRoutes() {
        placementPanel.cancel();
        routeView=route_inspection::next(routeView);
        if(testRoutes) std::fprintf(stderr,"[route-cache] lean=%d\n",int(route_inspection::leanCache));
        scene.inspectRoutes(routeView!=route_inspection::View::normal);
        if(routeView==route_inspection::View::normal) {
            decltype(chromeCanvas.vertices){}.swap(chromeCanvas.vertices);
            if(testRoutes) std::fprintf(stderr,"[inspection-buffer] cpu_capacity=%zu gpu=%s\n",
                chromeCanvas.vertices.capacity(),inspectionAllocation?"retiring":"shared");
        }
    }
    bool showingRoutes() const {
        if(planetMode || mainMenu || routeView==route_inspection::View::normal ||
           route_inspection::statusOnly(routeView)) return false;
        return inspection.ready;
    }
    std::size_t preloadLoaded = 0, preloadTotal = 0;
    navigation::Map chart;
    inventory::RailwayMap railMap;
    navigation::CloudForecast globalForecast,regionalForecast;
    bool browsing() const { return contracts.open || carousel.open || chart.open || bible.book.visible(); }
    Vector3 vehiclePosition() const {
        if(scene.truck.driving) return scene.truckPosition();
        if(scene.boat.aboard) return scene.boatPosition();
        return {};
    }
    world::Geodetic chartPosition() const {
        return scene.locationAt(freeCamera ? freeEye : vehiclePosition());
    }
    // Streaming is polled after input, before the next scene build.
    // Use the last resolved boom/glide, not the vehicle or its zoom.
    Vector3 streamEye() const { return freeCamera ? freeEye : scene.observerPosition(); }
    std::optional<world::Geodetic> preloadTarget() const {
        return journey ? journey->preloadTarget() : std::nullopt;
    }
    Vector2 travelVelocity() const {
        if(freeCamera) return {freeVelocity.x,freeVelocity.y};
        const auto velocity=[](const auto& vehicle) {
            return Vector2Rotate({vehicle.speed,vehicle.sway},vehicle.heading);
        };
        if(scene.truck.driving) return velocity(scene.truck);
        if(scene.boat.aboard) return velocity(scene.boat);
        return {};
    }
    bool panelCapture = false;
    bool cameraReady = false;
    workshop::CameraMotion cameraMotion;
    bool profiling = false;
    bool canUndo = false, canRedo = false;
    bool showHistory() const { return !freeCamera && !profiling && scene.getXRay() && (canUndo || canRedo); }

    workshop::ChaseCamera boatCamera{9.4f},truckCamera{8.6f};
    Vector3 cameraUp{0,0,1};


    bool spawnAvailable=false,spawnLaunch=false;

    Vector2 lastWindowMouse{}, windowMouse{};
    Vector3 rayEye{}, rayForward{}, rayRight{}, rayUp{};
    float cameraFar = 0;
    scene_depth::Partition partition=scene_depth::fixed;
    float rayAspect = 1;
    int windowWidth = 0, windowHeight = 0;
    float chromeWidth = workshop_ui::width, chromeHeight = workshop_ui::height;
    std::unique_ptr<GLFWcursor, decltype(&glfwDestroyCursor)> hand{nullptr, glfwDestroyCursor};
    int shownCursor = MOUSE_CURSOR_DEFAULT;

    bool engineBaseline=false;
    bool scriptedDriving=true;
    bool testHangarExit=false, testOutside=false;
    bool compareViews=false;
    bool testRoutes=false;
    std::optional<world::Geodetic> routeDestination;
    int testRouteStep=0;
    double testRouteStart=0;
    int reportedRoute=-1;
    bool cyclePanels=false;
    bool fixedHangarDetail=false, adaptiveOutside=false;
    bool liveEntry=false;
    double baselineTime=0;
    std::uint64_t presentedFrames{};
    bool shifted=false;

    Impl(Display& host, Scene& worldScene, bool baseline,
         const vk::PhysicalDeviceProperties* failed=nullptr)
        : reference(baseline ? std::getenv("ENGINE_TEST_RENDER_REFERENCE") : nullptr),
          display(host), window(host.window), scene(worldScene), engineBaseline(baseline) {
        if(reference) ReferenceScene::configure(scene,reference);
        else scene.enableTerrainWorker();
        bible.fetch=[](const std::string& url,std::string& bytes,std::stop_token stop) {
            return workshop_radio::downloadLimited(url,bytes,8*1024*1024,stop);
        };
        if (glfwVulkanSupported() == GLFW_FALSE) {
            throw std::runtime_error("GLFW could not find a Vulkan loader and display backend");
        }
        glfwDefaultWindowHints();
        glfwWindowHint(GLFW_CLIENT_API, GLFW_NO_API);
        auto* monitor = glfwGetPrimaryMonitor();
        const auto* mode = monitor ? glfwGetVideoMode(monitor) : nullptr;
        if (!mode) throw std::runtime_error("Could not query the primary display for fullscreen");
        glfwWindowHint(GLFW_RED_BITS, mode->redBits);
        glfwWindowHint(GLFW_GREEN_BITS, mode->greenBits);
        glfwWindowHint(GLFW_BLUE_BITS, mode->blueBits);
        glfwWindowHint(GLFW_REFRESH_RATE, mode->refreshRate);
        if (host.hidden) {
            glfwWindowHint(GLFW_VISIBLE, GLFW_FALSE);
            // A decorated window can lose part of its client area to
            // the Windows title bar. Keep the requested framebuffer
            // extent and the benchmark's display checks intact.
            glfwWindowHint(GLFW_DECORATED, GLFW_FALSE);
        }
        if(!window) {
            host.monitor=host.hidden ? nullptr : monitor;
            host.width=reference && host.hidden ? 1920 : mode->width;
            host.height=reference && host.hidden ? 1080 : mode->height;
            window.reset(glfwCreateWindow(host.width,host.height,
                                      game::title,host.monitor,nullptr));
        }
        if (!window) {
            throw std::runtime_error("Could not open the Vulkan window");
        }
        int w,h;
        glfwGetWindowSize(window.get(),&w,&h);
        std::fprintf(stderr,"[display] handle=%p fullscreen=%d visible=%d size=%dx%d rebuild=%d\n",
            static_cast<void*>(window.get()),glfwGetWindowMonitor(window.get())!=nullptr,
            glfwGetWindowAttrib(window.get(),GLFW_VISIBLE),w,h,failed!=nullptr);
        hand.reset(glfwCreateStandardCursor(GLFW_HAND_CURSOR));
        glfwSetWindowUserPointer(window.get(), this);
        glfwSetScrollCallback(window.get(), [](GLFWwindow* handle, double, double delta) {
            static_cast<Impl*>(glfwGetWindowUserPointer(handle))->uiInput.wheel += float(delta);
        });
        glfwSetKeyCallback(window.get(), [](GLFWwindow* handle, int key, int, int action, int) {
            auto& input = static_cast<Impl*>(glfwGetWindowUserPointer(handle))->uiInput;
            if (key < 0 || std::size_t(key) >= input.keys.size()) return;
            input.keys[key] = action != GLFW_RELEASE;
            if (action == GLFW_PRESS) input.pressed[key] = true;
            if (action == GLFW_REPEAT) input.repeated[key] = true;
        });
        glfwSetCharCallback(window.get(), [](GLFWwindow* handle, unsigned int codepoint) {
            static_cast<Impl*>(glfwGetWindowUserPointer(handle))->uiInput.characters.push_back(int(codepoint));
        });
        glfwSetMouseButtonCallback(window.get(), [](GLFWwindow* handle, int button, int action, int) {
            auto& input = static_cast<Impl*>(glfwGetWindowUserPointer(handle))->uiInput;
            if (button < 0 || std::size_t(button) >= input.buttons.size()) return;
            input.buttons[button] = action == GLFW_PRESS;
            if (action == GLFW_PRESS) input.clicked[button] = true;
        });
        // A VRM file dropped onto the window becomes the engineer.
        glfwSetDropCallback(window.get(), [](GLFWwindow* handle, int count, const char** paths) {
            auto& view = *static_cast<Impl*>(glfwGetWindowUserPointer(handle));
            for (int i = count - 1; i >= 0; --i) {
                const auto path = std::filesystem::u8path(paths[i]);
                auto extension = path.extension().string();
                std::transform(extension.begin(), extension.end(), extension.begin(),
                               [](unsigned char c) { return char(std::tolower(c)); });
                if (extension == ".vrm" || extension == ".glb") {
                    view.pendingAvatar = path;
                    return;
                }
            }
        });
        const vk::ApplicationInfo app(game::title, 1, game::simulatorName, 1, VK_API_VERSION_1_0);
        uint32_t extensionCount = 0;
        const auto extensions = glfwGetRequiredInstanceExtensions(&extensionCount);
        if (!extensions || extensionCount == 0) {
            throw std::runtime_error("GLFW did not provide Vulkan surface extensions");
        }
        std::vector<const char*> requested(extensions,extensions+extensionCount);
        const auto instanceExtensions=vk::enumerateInstanceExtensionProperties();
        const auto supports=[](const auto& list,const char* name) {
            return std::ranges::any_of(list,[&](const auto& e){ return !std::strcmp(e.extensionName,name); });
        };
        const auto props2=VK_KHR_GET_PHYSICAL_DEVICE_PROPERTIES_2_EXTENSION_NAME;
        const bool diagnosticSupport=supports(instanceExtensions,props2);
        if(diagnosticSupport && !std::ranges::any_of(requested,[&](const char* n){return !std::strcmp(n,props2);}))
            requested.push_back(props2);
        vk::InstanceCreateFlags flags{};
        if (supports(instanceExtensions, VK_KHR_PORTABILITY_ENUMERATION_EXTENSION_NAME)) {
            requested.push_back(VK_KHR_PORTABILITY_ENUMERATION_EXTENSION_NAME);
            flags |= vk::InstanceCreateFlagBits::eEnumeratePortabilityKHR;
        }
        instance = vk::createInstanceUnique(vk::InstanceCreateInfo(flags, &app, 0, nullptr,
                                            uint32_t(requested.size()), requested.data()));
        VkSurfaceKHR rawSurface{};
        check(vk::Result(glfwCreateWindowSurface(*instance, window.get(), nullptr, &rawSurface)), "Create Vulkan surface");
        surface = vk::UniqueSurfaceKHR(rawSurface, {*instance});
        // The first present-capable device on hybrid laptops is often
        // the display controller rather than the discrete renderer.
        auto devices = instance->enumeratePhysicalDevices();
        std::stable_sort(devices.begin(), devices.end(), [](auto a, auto b) {
            const auto rank = [](auto device) {
                switch (device.getProperties().deviceType) {
                    case vk::PhysicalDeviceType::eDiscreteGpu: return 0;
                    case vk::PhysicalDeviceType::eIntegratedGpu: return 1;
                    case vk::PhysicalDeviceType::eCpu: return 3;
                    default: return 2;
                }
            };
            return rank(a) < rank(b);
        });
        const char* preferred=reference ? std::getenv("ENGINE_TEST_REFERENCE_GPU") : nullptr;
        for (const auto candidate : devices) {
            const auto info=candidate.getProperties();
            if(preferred && !((std::string_view(preferred)=="integrated" &&
                               info.deviceType==vk::PhysicalDeviceType::eIntegratedGpu) ||
                              (std::string_view(preferred)=="discrete" &&
                               info.deviceType==vk::PhysicalDeviceType::eDiscreteGpu))) continue;
            if(failed && (info.vendorID!=failed->vendorID || info.deviceID!=failed->deviceID ||
                          std::strcmp(info.deviceName,failed->deviceName))) continue;
            const auto extensions = candidate.enumerateDeviceExtensionProperties();
            if (std::none_of(extensions.begin(), extensions.end(), [](const auto& extension) {
                    return std::strcmp(extension.extensionName, VK_KHR_SWAPCHAIN_EXTENSION_NAME) == 0;
                })) {
                continue;
            }
            if (candidate.getSurfaceFormatsKHR(*surface).empty() ||
                candidate.getSurfacePresentModesKHR(*surface).empty()) continue;
            const auto families = candidate.getQueueFamilyProperties();
            for (uint32_t i = 0; i < families.size(); ++i) {
                constexpr auto required=vk::QueueFlagBits::eGraphics | vk::QueueFlagBits::eCompute;
                if ((families[i].queueFlags & required)==required && candidate.getSurfaceSupportKHR(i, *surface)) {
                    adapter = candidate;
                    queueFamily = i;

                    break;
                }
            }
            if(adapter) break;
        }
        if (!adapter) {
            throw std::runtime_error("No Vulkan adapter with graphics, compute, presentation and swapchain support. Check the Vulkan driver for your GPU.");
        }
        const float priority = 1;
        std::vector<vk::DeviceQueueCreateInfo> queues{{{},queueFamily,1,&priority}};
#if ENGINE_RAILWAY
        railwayFamily=trains::transferFamily(adapter);
        if(railwayFamily) queues.emplace_back(vk::DeviceQueueCreateFlags{},*railwayFamily,1,&priority);
#endif
        std::vector<const char*> deviceExtensions{VK_KHR_SWAPCHAIN_EXTENSION_NAME};
        const auto diagnostic=VK_NV_DEVICE_DIAGNOSTIC_CHECKPOINTS_EXTENSION_NAME;
        const auto extensionsAvailable=adapter.enumerateDeviceExtensionProperties();
        if (supports(extensionsAvailable,"VK_KHR_portability_subset"))
            deviceExtensions.push_back("VK_KHR_portability_subset");
        const bool checkpoints=diagnosticSupport && supports(extensionsAvailable,diagnostic);
        if(checkpoints) deviceExtensions.push_back(diagnostic);
        if(diagnosticSupport && supports(extensionsAvailable,VK_EXT_MEMORY_BUDGET_EXTENSION_NAME)) {
            deviceExtensions.push_back(VK_EXT_MEMORY_BUDGET_EXTENSION_NAME);
            readMemory=reinterpret_cast<PFN_vkGetPhysicalDeviceMemoryProperties2KHR>(
                instance->getProcAddr("vkGetPhysicalDeviceMemoryProperties2KHR"));
        }
        const auto info=adapter.getProperties();
        std::fprintf(stderr,"[render] Vulkan adapter %s, driver %u\n",info.deviceName.data(),info.driverVersion);
        vk::PhysicalDeviceFeatures enabled{};
        enabled.robustBufferAccess=adapter.getFeatures().robustBufferAccess;
        device = adapter.createDeviceUnique(vk::DeviceCreateInfo({}, uint32_t(queues.size()), queues.data(), 0, nullptr,
                                            uint32_t(deviceExtensions.size()),deviceExtensions.data(),&enabled));
        if(checkpoints) {
            markPass=reinterpret_cast<PFN_vkCmdSetCheckpointNV>(device->getProcAddr("vkCmdSetCheckpointNV"));
            readPasses=reinterpret_cast<PFN_vkGetQueueCheckpointDataNV>(device->getProcAddr("vkGetQueueCheckpointDataNV"));
        }
        queue = device->getQueue(queueFamily, 0);
        commandPool = device->createCommandPoolUnique({vk::CommandPoolCreateFlagBits::eResetCommandBuffer, queueFamily});
        auto commands = device->allocateCommandBuffersUnique({*commandPool, vk::CommandBufferLevel::ePrimary, 1});
        command = std::move(commands.front());
        acquired = device->createSemaphoreUnique({});
        finished = device->createFenceUnique({vk::FenceCreateFlagBits::eSignaled});
        ensureVertexCapacity(400'000 * sizeof(SceneVertex));
        const vk::PushConstantRange camera(vk::ShaderStageFlagBits::eVertex | vk::ShaderStageFlagBits::eFragment,
                                           0, sizeof(CameraPush));
        constexpr auto lightStages=vk::ShaderStageFlagBits::eFragment | vk::ShaderStageFlagBits::eCompute;
        const std::array lightingBindings{
            vk::DescriptorSetLayoutBinding(0, vk::DescriptorType::eUniformBuffer, 1,
                                           vk::ShaderStageFlagBits::eVertex | lightStages),
            vk::DescriptorSetLayoutBinding(1, vk::DescriptorType::eCombinedImageSampler, 1,
                                           vk::ShaderStageFlagBits::eFragment),
            vk::DescriptorSetLayoutBinding(2, vk::DescriptorType::eStorageBuffer, 1,
                                           vk::ShaderStageFlagBits::eFragment),
            vk::DescriptorSetLayoutBinding(3, vk::DescriptorType::eCombinedImageSampler, 1,
                                           vk::ShaderStageFlagBits::eFragment),
            vk::DescriptorSetLayoutBinding(4, vk::DescriptorType::eCombinedImageSampler, 1,
                                           vk::ShaderStageFlagBits::eFragment),
            vk::DescriptorSetLayoutBinding(5, vk::DescriptorType::eCombinedImageSampler, 1,
                                           vk::ShaderStageFlagBits::eFragment),
            vk::DescriptorSetLayoutBinding(6, vk::DescriptorType::eCombinedImageSampler, 1,
                                           vk::ShaderStageFlagBits::eFragment),
            vk::DescriptorSetLayoutBinding(7, vk::DescriptorType::eStorageBuffer, 1,
                                           vk::ShaderStageFlagBits::eFragment),
            vk::DescriptorSetLayoutBinding(8, vk::DescriptorType::eCombinedImageSampler, 1,
                                           vk::ShaderStageFlagBits::eFragment),
            vk::DescriptorSetLayoutBinding(9, vk::DescriptorType::eStorageBuffer, 1,lightStages),
            vk::DescriptorSetLayoutBinding(10,vk::DescriptorType::eStorageBuffer, 1,lightStages)};
        lightingSetLayout = device->createDescriptorSetLayoutUnique(
            {{}, uint32_t(lightingBindings.size()), lightingBindings.data()});
        pipelineLayout = device->createPipelineLayoutUnique({{}, 1, &*lightingSetLayout, 1, &camera});
        const auto load = [&](const char* path) {
            const auto code = readShader(path);
            return device->createShaderModuleUnique({{}, code.size() * sizeof(uint32_t), code.data()});
        };
        const auto cullShader=load("forward_plus.comp.spv");
        auto cull=device->createComputePipelineUnique({},vk::ComputePipelineCreateInfo({},
            vk::PipelineShaderStageCreateInfo({},vk::ShaderStageFlagBits::eCompute,*cullShader,"main"),*pipelineLayout));
        check(cull.result,"Create Forward+ light culling pipeline");
        lightCullPipeline=std::move(cull.value);
        vertexShader = load("scene.vert.spv");
        prismShader = load("route_prism.vert.spv");
        sceneryShader = load("scenery.vert.spv");
        plantShadowShader = load("plant_shadow.frag.spv");
        fragmentShader = load("scene.frag.spv");
        glassFragmentShader = load("xray_glass.frag.spv");
        dustFragmentShader = load("dust.frag.spv");
        fullscreenShader = load("fullscreen.vert.spv");
        blurShader = load("motion_blur.frag.spv");
        propellerVertexShader = load("propeller_blur.vert.spv");
        propellerFragmentShader = load("propeller_blur.frag.spv");
        characterVertexShader = load("character.vert.spv");
        characterFragmentShader = load("character.frag.spv");
        outlineVertexShader = load("character_outline.vert.spv");
        outlineFragmentShader = load("character_outline.frag.spv");
        uiVertexShader = load("workshop_ui.vert.spv");
        uiFragmentShader = load("workshop_ui.frag.spv");
        inventoryVertexShader = load("inventory.vert.spv");
        inventoryFragmentShader = load("inventory.frag.spv");
        const vk::PushConstantRange itemTransform(vk::ShaderStageFlagBits::eVertex, 0, sizeof(ItemPush));
        {
            const auto& model=compassModel;
            std::tie(compassBuffer,compassMemory) = hostBuffer(model.vertices.size()*sizeof(inventory::Vertex),
                vk::BufferUsageFlagBits::eVertexBuffer,model.vertices.data(),true);
        }
        const vk::PushConstantRange uiTransform(vk::ShaderStageFlagBits::eVertex, 0, sizeof(float16));
        const vk::DescriptorSetLayoutBinding plateBinding(0, vk::DescriptorType::eCombinedImageSampler, 1,
                                                          vk::ShaderStageFlagBits::eFragment);
        plateLayout = device->createDescriptorSetLayoutUnique({{}, 1, &plateBinding});
        inventoryLayout = device->createPipelineLayoutUnique({{}, 1, &*plateLayout, 1, &itemTransform});
        const vk::DescriptorPoolSize plateSize(vk::DescriptorType::eCombinedImageSampler, 4);
        platePool = device->createDescriptorPoolUnique({{}, 4, 1, &plateSize});
        plateSet = device->allocateDescriptorSets({*platePool, 1, &*plateLayout}).front();
        printSet = device->allocateDescriptorSets({*platePool, 1, &*plateLayout}).front();
        coverSet = device->allocateDescriptorSets({*platePool, 1, &*plateLayout}).front();
        pagesSet = device->allocateDescriptorSets({*platePool, 1, &*plateLayout}).front();
        uiLayout = device->createPipelineLayoutUnique({{}, 1, &*plateLayout, 1, &uiTransform});
        createBlurLayout();
        createCharacterLayout();
        const uint32_t white = 0xffffffff;
        setPlate(1,1,&white);
        createLighting();
        createAtmosphereBlurLayout();
        if (const auto* model = scene.getCharacterModel()) {
            uploadCharacter(*model);
        }
        updateTitle();
    }

    ~Impl() {
        waitPresent();
        scene.detachTrainUpload();
        display.detach();
        // Destructors must not throw, including when a device-lost error is unwinding draw().
        cancelUploads(); // join before destroying any Vulkan objects
        if(plantBake.valid()) plantBake.wait();
        if (device) {
            vkDeviceWaitIdle(*device);
            railwayBuffers.reset();
            if(vertexMapped) device->unmapMemory(*vertexMemory);
            if(plantMapped) device->unmapMemory(*plantStagingMemory);
        }
    }

    bool anchorAvailable(Anchor candidate) const {
        switch (candidate) {
        case Anchor::desk: case Anchor::console: return !profiling;
        case Anchor::engineer: return scene.getEngineerEnabled();
        case Anchor::obstacle: return scene.getFlowObstacleFocus().has_value();
        case Anchor::engine:
        default: return true;
        }
    }

    // The anchor after from in the cycle that is in the scene; the engine always is.
    Anchor nextAnchor(Anchor from) const {
        constexpr std::array cycle{Anchor::engine, Anchor::console, Anchor::desk, Anchor::radio, Anchor::board, Anchor::engineer,
                                   Anchor::obstacle};
        const auto at = std::size_t(std::find(cycle.begin(), cycle.end(), from) - cycle.begin());
        for (std::size_t step = 1; step <= cycle.size(); ++step) {
            const Anchor candidate = cycle[(at + step) % cycle.size()];
            if (anchorAvailable(candidate)) {
                return candidate;
            }
        }
        return Anchor::engine;
    }

    float anchorZoom(Anchor which) const {
        switch (which) {
        case Anchor::engineer: return 6.0f;
        case Anchor::obstacle: return 0.7f * standZoom;
        case Anchor::engine:
        default: return standZoom;
        }
    }

    void setAnchor(Anchor next) {
        if (anchor == next || !anchorAvailable(next)) return;
        anchor = next;
        zoom = anchorZoom(anchor);
        cameraMotion.redirect();
        cameraReady = false;
        panelCapture = false;
        dragging = clickCandidate = false;
        floorDrag.reset();
        tuningRadio = adjustingVolume = false;
    }

    void setPlanetMode(bool enabled) {
        if (planetMode == enabled) return;
        cancelFlight();
        if (enabled && freeCamera) {
            scene.returnFromFlight();
            freeCamera = false;
            updateTitle();
            cameraReady = false;
        }
        planetMode = enabled;
        scene.setPlanetOverview(enabled);
        zoom = enabled ? 160.0f : standZoom;
        azimuth = enabled ? -1.05f : azimuth;
        elevation = enabled ? 0.35f : elevation;
        cameraReady = false;
        dragging = clickCandidate = false;
    }

    void toggleFreeCamera() {
        cancelFlight();
        orbitReturn.reset();
        flightResidual={};
        chromeCapture=panelCapture=dragging=clickCandidate=false;
        floorDrag.reset();
        tuningRadio=adjustingVolume=false;
        freeCamera = !freeCamera;
        if (freeCamera) {
            if (planetMode) {
                planetMode = false;
                scene.setPlanetOverview(false);
                zoom = standZoom;
            }
            if (cameraReady && Vector3Length(rayForward) > 1e-4f) {
                freeEye = rayEye;
                freeForward = Vector3Normalize(rayForward);
            } else {
                freeEye = scene.truck.driving || scene.boat.aboard ? vehiclePosition() :
                          Vector3{0,-8.f*test_stand::unitsPerMeter,3.f*test_stand::unitsPerMeter};
                freeForward = {1, 0, 0};
            }
            freeYaw = std::atan2(freeForward.y, freeForward.x);
            freePitch = std::asin(std::clamp(freeForward.z, -1.0f, 1.0f));
            freeSpeed = {};
            cameraReady = true;
        } else {
            scene.returnFromFlight();
            scene.setObserver(vehiclePosition()); // discard the detached eye before the next stream poll
            cameraReady = false;
            // The boat may have travelled far from the last chase pose.
            if(scene.boat.aboard || scene.truck.driving) cameraMotion={};
            else cameraMotion.redirect();
        }
        updateTitle();
    }

    std::optional<std::size_t> station() const {
        if (anchor == Anchor::console) return 0;
        if (anchor == Anchor::desk) return 1;
        if (anchor == Anchor::radio) return 2;
        if (anchor == Anchor::board) return 3;
        return std::nullopt;
    }

    static constexpr Vector2 outsidePanel{-1000000, -1000000};
    static constexpr Color ivory{240, 232, 210, 255};
    static constexpr Color mutedIvory{187, 189, 175, 255};
    static constexpr Color copper{198, 157, 106, 255};
    static constexpr float halfFov = 0.325f;

    ui::Chrome chrome;
    static constexpr std::array workshopMenus{GUI::WorkshopMenu::camera, GUI::WorkshopMenu::smoke,
                                              GUI::WorkshopMenu::avatar, GUI::WorkshopMenu::obstacle, GUI::WorkshopMenu::audio,
                                              GUI::WorkshopMenu::atmosphere, GUI::WorkshopMenu::world};
    static constexpr std::array stations{Anchor::engine, Anchor::console, Anchor::desk, Anchor::radio, Anchor::board};

    void updateChrome(const GUI& gui, bool incomplete = false) {
        ui::ChromeState state{mainMenu, enteredWorkshop, !freeCamera && !scene.boat.aboard && !scene.truck.driving,
            overlaysVisible, freeCamera, profiling, showHistory(), canUndo, canRedo, garageAvailable() && !showroom,
            spawnAvailable, spawnLaunch, incomplete, preloadLoaded, preloadTotal, {}, {}};
        for (size_t i = 0; i < workshopMenus.size(); ++i) state.open[i] = gui.workshopMenuOpen(workshopMenus[i]);
        for (size_t i = 0; i < stations.size(); ++i) state.selected[i] = anchor == stations[i];
        chrome.update(state, chromeWidth, chromeHeight, chromeMouse());
    }

    Vector2 chromeMouse() const {
        const float scale = chromeHeight / std::max(1, windowHeight);
        return {windowMouse.x * scale, windowMouse.y * scale};
    }

    struct Ray { Vector3 position, direction; };
    Ray pointerRay(Vector2 cursor) const {
        const float half = std::tan(halfFov);
        const float x = (2 * cursor.x / windowWidth - 1) * half * rayAspect;
        const float y = (1 - 2 * cursor.y / windowHeight) * half;
        return {rayEye, Vector3Normalize(Vector3Add(rayForward, Vector3Add(Vector3Scale(rayRight, x),
                                                                           Vector3Scale(rayUp, y))))};
    }

    Vector2 panelMouse(const workshop::Surface& surface, Vector2 cursor) const {
        const auto ray = pointerRay(cursor);
        return surface.intersect(ray.position, ray.direction, workshop_ui::width, workshop_ui::height).value_or(outsidePanel);
    }

    std::optional<FloorDrag> pickFloorObject(const Ray& ray) const {
        constexpr float unit = test_stand::unitsPerMeter;
        const float diameter = previousState.propellerDiameter_m > 0 ? previousState.propellerDiameter_m : 2.1f;
        const float deck = test_stand::deckHeight_m(previousState.model, diameter) * unit;
        const auto cursor = workshop::floorPoint(ray.position, ray.direction, deck);
        if (!cursor) return std::nullopt;
        const auto part = scene.pick(previousState, ray.position, ray.direction);
        float nearest = part ? float(part->distance_m) * unit : std::numeric_limits<float>::infinity();
        for (const auto& surface : surfaces) {
            if (const auto hit = workshop::stationHit(surface, ray.position, ray.direction)) nearest = std::min(nearest, *hit);
        }
        std::optional<FloorDrag> target;
        const auto test = [&](FloorObject object, Vector2 start, Vector3 center, Vector3 half,
                              Matrix orientation = MatrixIdentity()) {
            const auto inv = MatrixTranspose(orientation);
            const auto hit = workshop::boxHit(Vector3Transform(Vector3Subtract(ray.position, center), inv),
                                              Vector3Transform(ray.direction, inv), half);
            if (hit && *hit < nearest) {
                nearest = *hit;
                target = FloorDrag{object, Vector2Scale(*cursor, 1 / unit), start};
            }
        };
        const auto post = [&](FloorObject object, Vector2 start, Vector2 position, float top, float radius) {
            const float bottom = test_stand::groundHeight_m(previousState.model, diameter, position.x / unit, position.y / unit) * unit;
            if (top > bottom) {
                test(object, start, {position.x, position.y, (top + bottom) / 2},
                     {radius, radius, (top - bottom) / 2});
            }
        };
        if (scene.getEngineerEnabled()) {
            const auto feet = scene.getEngineerFeet_m();
            const auto focus = scene.getEngineerFocus();
            post(FloorObject::engineer, {feet[0], feet[1]}, {feet[0] * unit, feet[1] * unit},
                 std::max(focus.z + 0.42f * unit, deck + 1.65f * unit), 0.28f * unit);
        }
        if (scene.getFlowObstacleFocus()) {
            const auto& pose = scene.getFlowObstaclePose();
            const auto shape = test_stand::flowObstacle(previousState.model, diameter, pose);
            const auto vector = [](const auto& v) { return Vector3{v[0], v[1], v[2]}; };
            const auto forward = vector(shape.forward), span = vector(shape.span), up = vector(shape.up);
            const Matrix axes{forward.x, span.x, up.x, 0, forward.y, span.y, up.y, 0, forward.z, span.z, up.z, 0,
                              0, 0, 0, 1};
            const Vector2 start{pose.offset_m[0], pose.offset_m[1]};
            const auto center = Vector3Scale(vector(shape.centre_m), unit);
            test(FloorObject::obstacle, start, center, Vector3Scale(
                {shape.chord_m / 2, shape.span_m / 2, std::max(0.035f, shape.thickness_m / 2)}, unit), axes);
            post(FloorObject::obstacle, start, {center.x, center.y}, center.z, 0.08f * unit);
        }
        if (scene.getSmokeLines()) {
            const auto rake = scene.getSmokeRake();
            const Vector2 start{rake.x_m, (rake.first_m[0] + rake.last_m[0]) / 2};
            const float radius = (test_stand::rakeRadius_m + .03f) * unit;
            const float x = rake.x_m * unit, z = rake.last_m[1] * unit;
            const float overhang = test_stand::rakeOverhang_m * unit;
            if (rake.horizontal) {
                const float y0 = rake.first_m[0] * unit - overhang, y1 = rake.last_m[0] * unit + overhang;
                test(FloorObject::rake, start, {x, (y0 + y1) / 2, z}, {radius, (y1 - y0) / 2, radius});
                post(FloorObject::rake, start, {x, y0}, z + overhang / 2, radius);
                post(FloorObject::rake, start, {x, y1}, z + overhang / 2, radius);
            } else {
                post(FloorObject::rake, start, {x, start.y * unit}, z + overhang, radius);
            }
        }
        return target;
    }

    void moveFloorObject(const Ray& ray) {
        constexpr float unit = test_stand::unitsPerMeter;
        const float diameter = previousState.propellerDiameter_m > 0 ? previousState.propellerDiameter_m : 2.1f;
        const float deck = test_stand::deckHeight_m(previousState.model, diameter) * unit;
        const auto cursor = workshop::floorPoint(ray.position, ray.direction, deck);
        if (!cursor) return;
        const auto& drag = *floorDrag;
        const auto delta = Vector2Subtract(Vector2Scale(*cursor, 1 / unit), drag.pointer_m);
        const auto at = Vector2Add(drag.start_m, delta);
        switch (drag.object) {
        case FloorObject::engineer: scene.placeEngineer({at.x, at.y}, scene.getEngineerHeading_rad()); break;
        case FloorObject::obstacle: {
            auto pose = scene.getFlowObstaclePose();
            pose.offset_m[0] = at.x;
            pose.offset_m[1] = at.y;
            scene.setFlowObstaclePose(pose);
            break;
        }
        case FloorObject::rake: scene.placeSmokeRake({at.x, at.y}); break;
        }
    }

    void selectPart(const EngineLayout<float>& layout, engine_editor::PartRef part) {
        const auto selected = engine_editor::exists(layout, part) ? std::optional{part} : std::nullopt;
        const bool same = selected == scene.getSelection();
        scene.setSelection(selected);
        if (!selected || !scene.getXRay() || !overlaysVisible || !scene.getEngineerEnabled() || profiling) {
            dialogue.endInspection();
            return;
        }
        // A double-click on a drawing card also starts renaming it. Don't restart the voice.
        using Event = workshop::Dialogue::Event;
        if (same && dialogue.active() && dialogue.event() == Event::inspection) return;
        dialogue.trigger(Event::inspection, workshop::componentComment(layout, part));
    }

    void beginTransfer(GUI& gui,workshop::CameraMotion::Focus focus) {
        updateTitle();
        cameraMotion.redirect(2.2f,2.f*test_stand::unitsPerMeter,focus);
        cameraReady=false;
        selectingLine=false;
        lineMarkers.clear();
        winding=mouseWinding=mouseRopeKey=0;
        lineHint=0;
        dialogue.dismiss();
        gui.cancelInteraction();
        chromeCapture=panelCapture=dragging=clickCandidate=false;
        floorDrag.reset();
    }

    void transferTruck(bool enter,GUI& gui,size_t truckId=0) {
        if(enter) {
            truckCamera.resetOrbit();
            scene.takeControl(Scene::FlightTarget::truck,truckId);
            truckCamera.zoom=scene.truck.hasWinch() ? 8.6f : 6.3f;
        } else scene.parkTruck();
        using Focus=workshop::CameraMotion::Focus;
        beginTransfer(gui,enter ? Focus::arrival : Focus::departure);
    }

    void inspectTrain(std::uint64_t service,GUI& gui) {
        const auto atlas=scene.railwayAtlas();
        if(!atlas || !atlas->train || atlas->train->service!=service) return;
        paperChart.raised=false;
        railMap.cancel();
        if(!freeCamera) toggleFreeCamera();
        else cancelFlight();
        orbitReturn.reset();
        freeEye=rayEye;
        freeForward=rayForward;
        trainInspection.emplace(service,freeEye,freeForward);
        spawnAvailable=dragging=clickCandidate=false;
        gui.cancelInteraction();
        updateTitle();
    }

    void glideToSelection(GUI& gui,float distance) {
        cancelFlight();
        if(scene.truck.driving) {
            truckCamera.resetOrbit();
            drivingClock={};
        }
        if(scene.boat.aboard) boatCamera.resetOrbit();
        freeCamera=false;
        spawnAvailable=false;
        orbitReturn.reset();
        anchor=Anchor::engine;
        zoom=standZoom;
        // Seed both camera and listener from the last displayed view.
        cameraMotion={};
        cameraMotion.advance({rayEye,Vector3Add(rayEye,Vector3Scale(rayForward,distance))},0);
        beginTransfer(gui,workshop::CameraMotion::Focus::blend);
    }

    bool selectFromFlight(GUI& gui) {
        const auto ray=pointerRay(windowMouse);
        const auto hit=scene.pickFlightTarget(ray.position,ray.direction);
        if(!hit) return false;
        scene.takeControl(hit->target,hit->truckId);
        glideToSelection(gui,hit->distance);
        return true;
    }

    void updateChase(workshop::ChaseCamera& chase,float seconds,float forward_m_s,bool orbit) {
        const auto delta=uiInput.clicked[GLFW_MOUSE_BUTTON_RIGHT] ? Vector2{} :
                         Vector2Subtract(windowMouse,lastWindowMouse);
        chase.advance(seconds,forward_m_s,orbit,delta,uiInput.wheel);
    }

#include "render/winch_hud.inl"

    truck_view::FramePacing drivingClock;
    truck_view::PresentationWorker worker;
    struct DriveInput {
        Car::Controls keys;
        float span,frame;
        double sampled;
    };
    std::optional<DriveInput> pendingDrive;
    float advancedDuringPresent=0;
    double inputAge_ms=0;
    bool injectStartup=false;

    void driveFailure(const std::exception& e,const DriveInput& input) {
        auto& truck=scene.truck;
        const auto& k=input.keys;
        std::ostringstream line;
        line<<std::chrono::system_clock::now()<<" UTC session "<<display.session<<" engine failure frame "
            <<presentedFrames<<" tick "<<truck.engineSteps<<" sim "<<truck.time<<" rpm "<<truck.rpm
            <<" sampled "<<input.sampled<<" span "<<input.span<<" starter "<<k.start<<" stop "<<k.stop
            <<" throttle "<<k.throttle<<" brake "<<k.brake<<" clutch "<<k.clutch<<" shift "<<k.shift
            <<" predictive "<<bool(truck.roadDrive())<<" "<<e.what();
        std::cerr<<line.str()<<'\n';
        try {
            const auto directory=world::TerrainCache::directory();
            if(!engineBaseline && !directory.empty()) {
                std::filesystem::create_directories(directory);
                std::ofstream(directory/"truck-render.log",std::ios::app)<<line.str()<<'\n';
            }
        } catch(...) {}
        if(engineBaseline && !injectStartup) throw;
        const auto message=std::string("Truck simulation paused. Retry with a cold engine at the spawn point or cancel to exit.\n")+e.what();
        if(!engineBaseline && !display.retry(message.c_str())) {
            glfwSetWindowShouldClose(window.get(),GLFW_TRUE);
            return;
        }
        injectStartup=false;
        // Build the replacement before releasing the old towing links.
        Car fresh;
        fresh.install(truckDrawing.parent_path()/truck.spec().drawing,truck.livery);
        fresh.measureEngine=truck.measureEngine;
        scene.recoverTruck();
        truck=std::move(fresh);
        scene.recoverTruck();
        drivingClock={};
        advancedDuringPresent=0;
        cameraMotion={};
        std::fprintf(stderr,"[T4] cold restart predictive=%d\n",bool(truck.roadDrive()));
    }

    float advanceLiveTruck(float seconds,Car::Controls controls) {
        scene.truck.prioritizeDriving();
        // Sleeping used almost no CPU. Re-measure under starter load
        // before granting a long first batch under starter load.
        if (controls.start && !scene.truck.ignition && scene.truck.roadDrive())
            drivingClock.liveLimit=.012f;
        const float credit=std::min(seconds,advancedDuringPresent);
        advancedDuringPresent-=credit;
        const float span=drivingClock.live(seconds-credit);
        if(pendingDrive) {
            // A minimized window or failed acquisition can interrupt a
            // frame before submission. Preserve pending edge-triggered input.
            const auto& prior=pendingDrive->keys;
            controls.shift+=prior.shift;
            controls.stop|=prior.stop;
            controls.refuel|=prior.refuel;
            controls.toggleAssist^=prior.toggleAssist;
            controls.range^=prior.range;
            controls.lamp^=prior.lamp;
            controls.park^=prior.park;
            drivingClock.skipped_s+=pendingDrive->span;
        }
        pendingDrive=DriveInput{controls,span,seconds,glfwGetTime()};
        return span+credit;
    }
    void driveTruck(GUI& gui,float seconds,bool orbit,bool click) {
        auto& t=scene.truck;
        // Physics starts on the first frame of the glide, including the drop.
        if(cameraMotion.moving()) {
            advanceLiveTruck(seconds,{});
            return;
        }
        const auto& hit=uiInput.pressed;
        const auto& key=uiInput.keys;
        if(hit[GLFW_KEY_Z] && scene.toggleCrane()) {
            driveNeutral=!t.crane.operating;
            craneNeutral=true;
            shownHook.reset();
            selectingLine=false;
            winding=mouseWinding=0;
            advanceLiveTruck(seconds,{});
            return;
        }
        if(t.crane.operating) {
            Car::Controls controls;
            controls.start=key[GLFW_KEY_P]; controls.stop=hit[GLFW_KEY_K]; controls.lamp=hit[GLFW_KEY_L];
            Crane::Axes axes{key[GLFW_KEY_D]-key[GLFW_KEY_A],key[GLFW_KEY_W]-key[GLFW_KEY_S],
                             key[GLFW_KEY_E]-key[GLFW_KEY_Q],key[GLFW_KEY_O]-key[GLFW_KEY_I]};
            if(!craneNeutral) {
                controls.crane=axes;
                if(hit[GLFW_KEY_SPACE]) scene.toggleHook(shownHook);
            }
            if(axes==Crane::Axes{} && !key[GLFW_KEY_SPACE]) craneNeutral=false;
            updateChase(truckCamera,advanceLiveTruck(seconds,controls),t.speed,orbit);
            return;
        }
        if(driveNeutral) {
            driveNeutral=key[GLFW_KEY_W] || key[GLFW_KEY_S] || key[GLFW_KEY_A] || key[GLFW_KEY_D] ||
                         key[GLFW_KEY_Q] || key[GLFW_KEY_E] || key[GLFW_KEY_SPACE];
            if(driveNeutral) {
                advanceLiveTruck(seconds,{});
                return;
            }
        }
        if(hit[GLFW_KEY_H] && t.hasPintle())
            hitchHintUntil=scene.toggleHitch()?0:glfwGetTime()+2.5;
        bool park=scene.canParkInside() && hud.action() == "dock";
        if(park) uiInput.cursor=MOUSE_CURSOR_POINTING_HAND;
        if(scene.canParkInside() && ((click && park) || hit[GLFW_KEY_ENTER] || hit[GLFW_KEY_KP_ENTER])) {
            transferTruck(false,gui);
            return;
        }
        if(hit[GLFW_KEY_HOME] && (t.drowned || std::abs(t.speed)<.6f)) {
            scene.recoverTruck();
            cameraMotion={};
            return;
        }
        Car::Controls controls;
        controls.start=key[GLFW_KEY_P]; controls.stop=hit[GLFW_KEY_K];
        controls.throttle=key[GLFW_KEY_W]; controls.brake=key[GLFW_KEY_S];
        controls.steer=float(key[GLFW_KEY_A]-key[GLFW_KEY_D]);
        controls.shift=int(hit[GLFW_KEY_E])-int(hit[GLFW_KEY_Q]);
        controls.clutch=key[GLFW_KEY_LEFT_SHIFT] || key[GLFW_KEY_RIGHT_SHIFT];
        controls.toggleAssist=hit[GLFW_KEY_V];
        controls.range=hit[GLFW_KEY_R]; controls.lamp=hit[GLFW_KEY_L];
        controls.park=hit[GLFW_KEY_SPACE]; controls.refuel=hit[GLFW_KEY_F] && scene.atTruckBay();
        controls.winch=t.hasWinch() && t.crane.secured && !t.trailer ? winding : 0;
        if(hit[GLFW_KEY_G]) scene.toggleNearestCrossing();
        const float step=advanceLiveTruck(seconds,controls);
        updateChase(truckCamera,step,t.speed,orbit);
    }

    void drawTruckHud() {
        const auto& t=scene.truck;
        hud.text("dock", "PARK  [ENTER]");
        const int gear=t.gearbox.currentGear;
        const auto gearText=gear>0 ? std::to_string(gear) : gear<0 ? "REV" : "N";
        char line[160];
        const char* hint=t.drowned?"FLOODED - HOME TO RECOVER":t.intakeDepth>0?"INTAKE UNDER WATER":
            t.blocked?"OBSTRUCTION":t.rpm<400?"HOLD P TO START":t.parking?"SPACE: RELEASE BRAKE":
            gear==0?(t.clutchAssist?"E: FIRST   Q: REVERSE":"HOLD SHIFT + E: FIRST  /  Q: REVERSE"):
            gear>0 && gear<t.gearbox.highest && t.rpm>=2600 &&
                t.roadDrive()->locked
                ? (t.clutchAssist?"E: SHIFT UP":"SHIFT + E: SHIFT UP") : "";
        std::snprintf(line,sizeof(line),"%.1f KM/H    %.0f RPM    %s    %s%s%s%s",t.speed*3.6f,t.rpm,
            gearText.c_str(),!t.hasWinch()?"RWD":t.drive.locked?"LOW LOCK":"HIGH",
            t.parking?"    PARK":t.braking?"    BRAKE":"",t.lights?"    LIGHTS":"",t.trailer?"    HITCHED":"");
        hud.text("speed", line);
        std::snprintf(line,sizeof(line),"FUEL %.1f L    %.1f V    %.0f C    CLUTCH %s %.0f%%%s",
            t.fuel/.72f,t.volts,t.coolant,t.clutchAssist?"AUTO":"MANUAL",100*t.gearbox.clutchEngagement,
            "    PREDICTIVE");
        hud.text("engine", line);
        hud.text("warning", hint);
        if (drivingClock.skipped_s>=.01) {
            std::snprintf(line,sizeof(line),"SKIPPED %.2f S",drivingClock.skipped_s);
            hud.text("delay", line);
        }
        auto& c=t.crane;
        if(c.operating) {
            shownHook=scene.craneTarget();
            std::snprintf(line,sizeof(line),"SLEW %.0f   LIFT %.0f   JIB %.2f m   LINE %.2f m   %.0f N   %.1f V",
                c.slew*RAD2DEG,c.elevation*RAD2DEG,c.extension,c.freeLength(),c.rope.tension,t.volts);
            hud.text("speed",line);
            hud.text("engine",c.needsNeutral?"RELEASE CRANE KEYS TO RESET":
                c.unstable?"UNSTABLE   LOWER LOAD OR RETRACT":c.overload?"OVERLOAD   PAY OUT":
                c.limited?"LIMIT   CHECK CLEARANCE AND PAYOUT":
                c.aligned()?"Z   SECURE AND DRIVE":"Z   DRIVE WITH CRANE EXTENDED");
            hud.text("warning",c.broken?"LINE BROKEN   REFIT AT HANGAR":c.attached()?"SPACE   RELEASE HOOK":
                shownHook?"SPACE   ATTACH HOOK":"");
            hud.text("keys","A/D  SLEW    W/S  RAISE/LOWER    Q/E  RETRACT/EXTEND    I/O  HOIST/PAY OUT");
            hud.text("shortcuts","Z  CRANE MODE    P/K  START/STOP    L  LIGHTS    RIGHT DRAG  ORBIT");
            return;
        }
        if(t.hasPintle() && *scene.hitchError && glfwGetTime()<hitchHintUntil) hud.text("warning",scene.hitchError);
        else if(scene.hitchCandidate()) hud.text("warning",t.trailer?"H   PARK AND UNHITCH":"H   COUPLE FLATBED");
        else if(!c.secured) hud.text("warning",t.parking ? "Z   RESUME CRANE    SPACE   RELEASE BRAKE" :
            c.attached() ? "LOAD ATTACHED    PARK TO OPERATE CRANE" : "CRANE EXTENDED    PARK TO OPERATE CRANE");
        else if(t.hasPintle() && !t.trailer && !t.winch.connected() && !scene.remoteFlight() && !scene.offshoreFrame()) {
            const auto pintle=t.anchor(rig::pintle).position;
            float gap=6;
            for(const auto& [id,bed]:scene.trailers) if(!bed.tractor)
                gap=std::min(gap,length(bed.anchor(rig::eye).position-pintle));
            if(gap<6) {
                std::snprintf(line,sizeof(line),"HITCH %.0f CM   REVERSE AT %.1f KM/H OR LESS   AUTO AT %.0f CM",
                              100*gap,3.6f*Scene::autoHitchSpeed,100*Scene::hitchRange);
                hud.text("warning",line);
            } else if(t.hasCrane() && t.parking) hud.text("warning","Z   OPERATE CRANE");
        }
        if(t.hasWinch() && !t.trailer && c.secured) drawWinch();
        hud.text("keys", t.hasWinch() ? "W/S  GAS/BRAKE    A/D  STEER    SHIFT  CLUTCH    Q/E  GEAR    R  RANGE    SPACE  PARK" :
                                      "W/S  GAS/BRAKE    A/D  STEER    SHIFT  CLUTCH    Q/E  GEAR    SPACE  PARK");
        std::snprintf(line,sizeof(line),"P/K START/STOP   V CLUTCH ASSIST   L LIGHTS   F REFUEL   HOME RECOVER   %s   C FLY",
                      carousel.navigationHint());
        hud.text("shortcuts", line);
    }

    void transferToBoat(bool board, GUI& gui,size_t id=0) {
        if (board) {
            boatCamera.resetOrbit();
            scene.takeControl(Scene::FlightTarget::boat,id);
        } else {
            scene.boat.dock();
            scene.fishing.stow();
        }
        // The slipway is about 30 m from the stand. Use the station
        // controller for both legs, with time to glide through the doorway.
        using Focus = workshop::CameraMotion::Focus;
        beginTransfer(gui,board ? Focus::arrival : Focus::departure);
    }

    void selectScene(GUI& gui) {
        if (!cameraReady || !havePreviousState) return;
        const auto ray = pointerRay(windowMouse);
        Anchor stationAnchor = Anchor::engine;
        float stationDistance = std::numeric_limits<float>::infinity();
        if (!station()) {
            constexpr std::array anchors{Anchor::console, Anchor::desk, Anchor::radio, Anchor::board};
            for (std::size_t i = 0; i < surfaces.size(); ++i) {
                if (const auto hit = workshop::stationHit(surfaces[i], ray.position, ray.direction);
                    hit && *hit < stationDistance) {
                    stationAnchor = anchors[i];
                    stationDistance = *hit;
                }
            }
        }
        if(const auto truck=scene.pickTruckTarget(ray.position,ray.direction); truck && truck->distance<stationDistance) {
            transferTruck(true,gui,truck->truckId);
            return;
        }
        if (anchor == Anchor::engine) {
            const auto hit = scene.pickLaunchTarget(ray.position,ray.direction);
            if (hit && hit->distance < stationDistance) {
                transferToBoat(true,gui,hit->truckId);
                return;
            }
        }
        const auto part = scene.getXRay() || stationAnchor != Anchor::engine
            ? scene.pick(previousState, ray.position, ray.direction) : std::nullopt;
        if (stationAnchor != Anchor::engine && (anchor == Anchor::engine || stationAnchor == Anchor::radio || stationAnchor == Anchor::board) &&
            (!part || stationDistance < part->distance_m * test_stand::unitsPerMeter)) {
            setAnchor(stationAnchor);
            gui.cancelInteraction();
        } else if (scene.getXRay() && previousState.layout) {
            selectPart(*previousState.layout, part ? part->part : engine_editor::PartRef{});
        }
    }

    void applyCursor() {
        if (shownCursor == uiInput.cursor) return;
        shownCursor = uiInput.cursor;
        glfwSetCursor(window.get(), shownCursor == MOUSE_CURSOR_POINTING_HAND ? hand.get() : nullptr);
    }

    view_settings::Settings captureSettings() const {
        view_settings::Settings settings;
        settings.camera = camera;
        settings.scenery = scenery;
        settings.smoke = {scene.getSmokeLines(), scene.getSmokeRakePosition(), scene.getSmokeRakeHorizontal(),
                          scene.getSmokeDiffusion(), scene.getSmokeNozzleSpacing(), scene.getSmokeRakeHeight_m()};
        settings.engineer = {scene.getEngineerEnabled(), scene.getEngineerFeet_m(), scene.getEngineerHeading_rad()};
        const auto& pose = scene.getFlowObstaclePose();
        settings.obstacle = {scene.getWing(), int(pose.type), pose.offset_m, pose.yaw_rad, pose.pitch_rad, pose.roll_rad};
        settings.xray = scene.getXRay();
        settings.xrayGroups = scene.getXRayGroups();
        return settings;
    }

    std::optional<inventory::Item> inventoryHover(Vector2 mouse) const {
        using namespace inventory;
        if(!carousel.open) return {};
        Picker pick{mouse};
        const auto pose=[&](Item item){return carousel.pose(item,chromeWidth,chromeHeight);};
        // The last frame's paper and book meshes are still the ones on screen.
        const std::span paper(paperVertices);
        const auto count=bookMesh.end ? bookMesh.first : paper.size();
        if(count) pick.test(Item::map,pose(Item::map),MatrixRotateZ(ChartView(paperChart,chromeWidth,chromeHeight,carousel).angle),
                            paper.first(count));
        if(bookMesh.end) pick.test(Item::bible,pose(Item::bible),bookMesh.model,paper.subspan(bookMesh.first));
        if(carousel.contains(Item::compass)) {
            const auto transforms=Compass::transforms({});
            for(auto part:{Compass::casework,Compass::lid}) {
                const auto range=compassModel.parts[part];
                pick.test(Item::compass,pose(Item::compass),transforms[part],
                          std::span(compassModel.vertices).subspan(range.first,range.size));
            }
        }
        if(scene.deliveries) for(auto id:scene.deliveries->state.papers()) {
            Item entry{Item::contract,id};
            auto p=pose(entry);
            if(p.depth>pick.depth && CheckCollisionPointRec(mouse,Contracts::thumbnail(p))) {
                pick.hit=entry;
                pick.depth=p.depth;
            }
        }
        return pick.hit;
    }

    ControlInput readControls(GUI& gui, std::size_t magnetos, bool hasCooling, float seconds) {
        static_assert(int(GLFW_KEY_ESCAPE) == GLFW_KEY_ESCAPE && int(GLFW_KEY_KP_ENTER) == GLFW_KEY_KP_ENTER &&
                      int(GLFW_MOUSE_BUTTON_LEFT) == GLFW_MOUSE_BUTTON_LEFT && int(GLFW_MOUSE_BUTTON_RIGHT) == GLFW_MOUSE_BUTTON_RIGHT);
        uiInput.pressed.fill(false);
        uiInput.repeated.fill(false);
        uiInput.clicked.fill(false);
        uiInput.characters.clear();
        uiInput.nextCharacter = 0;
        uiInput.wheel = 0;
        uiInput.seconds = seconds;
        freeVelocity={}; // Also stop predicting on pause, map open and lost focus.
        if(!scene.truck.driving) drivingClock={};
        if(mainMenu || browsing() || freeCamera || !cameraReady) {
            boatCamera.interruptFollow();
            truckCamera.interruptFollow();
        }
        if((!scene.truck.driving && !scene.boat.aboard) || freeCamera || mainMenu || browsing() || !cameraReady) {
            selectingLine=false;
            lineMarkers.clear();
            winding=mouseWinding=mouseRopeKey=0;
        }
        lineHint=std::max(0.f,lineHint-seconds);
        breakNotice=std::max(0.f,breakNotice-seconds);
        if(seenBreaks!=scene.lineBreaks) {
            seenBreaks=scene.lineBreaks;
            breakNotice=2.5f;
            winding=mouseWinding=0;
        }
        uiInput.cursor = MOUSE_CURSOR_DEFAULT;
        glfwPollEvents();
        glfwGetWindowSize(window.get(), &windowWidth, &windowHeight);
        if (engineBaseline) {
            if(uiInput.pressed[GLFW_KEY_ESCAPE]) glfwSetWindowShouldClose(window.get(),GLFW_TRUE);
            int width,height;
            glfwGetFramebufferSize(window.get(),&width,&height);
            if(glfwGetWindowMonitor(window.get())!=display.monitor ||
               bool(glfwGetWindowAttrib(window.get(),GLFW_VISIBLE))==display.hidden ||
               width!=display.width || height!=display.height ||
               (!display.hidden && (glfwGetWindowAttrib(window.get(),GLFW_ICONIFIED) ||
                                    !glfwGetWindowAttrib(window.get(),GLFW_FOCUSED))))
                throw std::runtime_error("Benchmark interrupted by a display, visibility or focus change");
            // Same world, chassis and engine paths as manual driving. Script
            // controls locally, without sending keys to a desktop window.
            baselineTime+=seconds;
            if(cyclePanels && baselineTime<22) {
                setAnchor(baselineTime<3 ? Anchor::engine : baselineTime<8 ? Anchor::console :
                          baselineTime<13 ? Anchor::desk : baselineTime<18 ? Anchor::radio : Anchor::engine);
            }
            if(testRoutes) {
                if(mainMenu) {
                    const auto* active=scene.publishedRoutes();
                    if((!active || active->radius<world::routes::geometryRadius) && baselineTime<120) return {};
                    std::fprintf(stderr,"[route-menu] seconds=%.2f radius=%.0f traffic=%d\n",baselineTime,
                        active?active->radius:0.,int(bool(scene.trafficNetwork())));
                    mainMenu=false;
                    enteredWorkshop=true;
                    baselineTime=0;
                    return {};
                }
                constexpr float u=test_stand::unitsPerMeter;
                if (!std::exchange(freeCamera, true)) updateTitle();
#ifdef ENGINE_ROUTE_PREVIEW
                if(!routeFrames.views.empty()) {
                    const auto& view=routeFrames.views[std::min(routeFrames.view,routeFrames.views.size()-1)];
                    scene.previewRouteCase(view.fixture);
                    freeEye=view.eye;
                    freeVelocity={};
                    freeForward=Vector3Normalize(view.forward);
                    return {};
                }
#endif
                // Allow the initial streamed terrain and diagnostic capture
                // to settle before cycling the remaining cached stages.
                const bool travelling=routeDestination && baselineTime>=12;
                const auto* displayed=scene.publishedRoutes();
                const bool arrived=travelling && baselineTime>=13 && displayed && displayed->radius>=world::routes::geometryRadius &&
                                   scene.routeCandidate().get()==displayed;
                if(!testRouteStart && ((showingRoutes() && (!routeDestination || arrived)) ||
                                       baselineTime>=(routeDestination?184:29)))
                    testRouteStart=baselineTime;
                const double elapsed=testRouteStart ? baselineTime-testRouteStart : 0.;
                constexpr int endStep=route_inspection::leanCache?5:8;
                const int step=routeFrames.enabled() || baselineTime<4 ? 0 : std::min(endStep,1+int(elapsed/2.5));
                while(testRouteStep<step) {
                    cycleRoutes();
                    ++testRouteStep;
                }
                // Hold identical overhead poses through each switch. Fly
                // across the same strip during the last part of each view.
                const float t=step==0 || step==endStep ? 0.f : std::clamp(float(elapsed-2.5*(step-1)-1.5),0.f,1.f);
                freeEye=Vector3Scale({-203.48f+12*std::sin(t*2*PI),-13.88f,0},u);
                if(travelling) {
                    const auto p=scene.terrainFrame().toLocal(*routeDestination);
                    freeEye={float(p.east_m)*u,float(p.north_m)*u,0};
                }
                freeEye.z=scene.terrainHeightAt(freeEye)+110.f*u;
                freeVelocity={};
                freeForward=Vector3Normalize({.08f,0,-1});
                scene.advanceUncontrolled(seconds,&freeEye);
                return {};
            }
            if(compareViews && !testOutside && baselineTime>=22) {
                constexpr float u=test_stand::unitsPerMeter;
                if (!std::exchange(freeCamera, true)) updateTitle();
                freeEye=Vector3Scale({-203.48f,-13.88f,0},u);
                freeEye.z=scene.terrainHeightAt(freeEye)+2.5f*u;
                freeVelocity={};
                freeForward=Vector3Normalize({1,.06f,-.12f});
                scene.advanceUncontrolled(seconds,&freeEye);
                return {};
            }
            if(testHangarExit) {
                // Sweep both doors twice, including a look back through the
                // building. The scripted drive normally stops inside the bay.
                const float t=float(std::fmod(baselineTime,22.0));
                const float phase=t*(2.f*PI/22.f);
                constexpr float u=test_stand::unitsPerMeter;
                if (!std::exchange(freeCamera, true)) updateTitle();
                // The outdoor run stays beyond the doors, looking both
                // towards the workshop and away from it at the same speed.
                const bool outside=testOutside && (!compareViews || baselineTime>=22);
                // Keep all 750 residents through the comparison warm-up.
                // The live controller also scales the traffic population.
                if(outside && adaptiveOutside) fixedHangarDetail=false;
                const float centre=outside ? -165.f : -5.f;
                freeEye=Vector3Scale({centre-69*std::sin(phase),3,scene.getLighting().hallMin.z/u+2.6f},u);
                if(outside) freeEye.z=scene.terrainHeightAt(freeEye)+2.5f*u;
                freeVelocity={-69*(2.f*PI/22.f)*std::cos(phase),0,0};
                const float yaw=PI+std::clamp((t-5.f)*2.f,0.f,1.f)*PI+std::clamp((t-16.f)*2.f,0.f,1.f)*PI;
                freeForward=Vector3Normalize({std::cos(yaw),std::sin(yaw),-.21f});
                scene.advanceUncontrolled(seconds,&freeEye);
                return {};
            }
            scene.advanceUncontrolled(seconds,nullptr);
            if (scriptedDriving && !compareViews && baselineTime>=(liveEntry ? 1 : 20)) {
                if (!scene.truck.driving) {
                    if (!scene.truck.engine) throw std::runtime_error("Missing benchmark truck");
                    if(liveEntry) {
                        workshop_ui::Frame scope(consoleCanvas,uiInput);
                        transferTruck(true,gui);
                    } else {
                        scene.takeControl(Scene::FlightTarget::truck,0);
                        updateTitle();
                    }
                    scene.truck.measureEngine=true;
                }
                Car::Controls keys;
                // The predictive preflight may lag far behind wall time.
                // Wait for two physical seconds before engaging first.
                const auto* drive=scene.truck.roadDrive();
                if (liveEntry && (cameraMotion.moving() || drive->resting<std::chrono::milliseconds(100) ||
                                  drive->total.elapsed-drive->resting<std::chrono::milliseconds(1800))) {
                    // Exercise the same keyboard mapping and camera handoff as a driver.
                    uiInput.keys[GLFW_KEY_P]=!cameraMotion.moving() && drive->resting>=std::chrono::milliseconds(100);
                    workshop_ui::Frame scope(consoleCanvas,uiInput);
                    driveTruck(gui,seconds,false,false);
                    uiInput.keys[GLFW_KEY_P]=false;
                    return {};
                }
                const double elapsed=std::chrono::duration<double>(drive->total.elapsed-drive->resting).count();
                keys.start=elapsed<1.8;
                if (!shifted && elapsed>=2.) {
                    keys.shift=1;
                    keys.park=scene.truck.parking;
                    shifted=true;
                }
                keys.throttle=shifted && (liveEntry || baselineTime<42) ? .75f : 0;
                keys.brake=!liveEntry && baselineTime>=42 ? 1.f : 0.f;
                if (liveEntry) advanceLiveTruck(seconds,keys);
                else scene.advanceTruck(drivingClock.advance(seconds),keys);
            }
            return {};
        }
        if(mainMenu || freeCamera || browsing() || cameraMotion.moving() || !glfwGetWindowAttrib(window.get(),GLFW_FOCUSED)) {
            craneNeutral=true;
            if(pendingDrive) pendingDrive->keys.crane={};
        }
        if (windowWidth <= 0 || windowHeight <= 0 || !glfwGetWindowAttrib(window.get(), GLFW_FOCUSED)) {
            workshop_ui::Frame scope(consoleCanvas, uiInput);
            winding=mouseWinding=mouseRopeKey=0;
            gui.cancelInteraction();
            chromeCapture = panelCapture = dragging = clickCandidate = false;
            floorDrag.reset();
            tuningRadio = adjustingVolume = false;
            return {};
        }
        chromeHeight = std::max(float(workshop_ui::height), 1110.0f * windowHeight / windowWidth);
        chromeWidth = chromeHeight * float(windowWidth) / windowHeight;
        double x, y;
        glfwGetCursorPos(window.get(), &x, &y);
        lastWindowMouse = windowMouse;
        windowMouse = {float(x), float(y)};
        const auto mouse = chromeMouse();
        const bool leftClick = uiInput.clicked[GLFW_MOUSE_BUTTON_LEFT];
        const bool leftHeld = uiInput.buttons[GLFW_MOUSE_BUTTON_LEFT];
        const bool rightHeld = uiInput.buttons[GLFW_MOUSE_BUTTON_RIGHT];
        const bool escape = uiInput.pressed[GLFW_KEY_ESCAPE];
        if (assemblyDesk) {
            ControlInput input;
            const Vector2 delta{(windowMouse.x-lastWindowMouse.x)*chromeWidth/windowWidth,
                                (windowMouse.y-lastWindowMouse.y)*chromeHeight/windowHeight};
            if (!assemblyDesk->input(uiInput, mouse, delta, chromeWidth, chromeHeight)) {
                input.togglePause = assemblyDesk->resume;
                assemblyDesk.reset();
                chromeCapture = true;
            }
            applyCursor();
            return input;
        }
        if (!mainMenu && (freeCamera || (!scene.truck.driving && !scene.boat.aboard))) updateChrome(gui);
        if (profiling && !mainMenu && !freeCamera && !browsing() && (escape || chrome.action() == "stop")) {
            uiInput.cursor = MOUSE_CURSOR_POINTING_HAND;
            if (escape || leftClick) {
                ControlInput input;
                input.cancelProfile = true;
                applyCursor();
                return input;
            }
        }
        if (!leftHeld) chromeCapture = false;
        if (!leftHeld && !rightHeld) panelCapture = false;
        if (mainMenu) {
            updateChrome(gui);
            const bool start = chrome.action() == "start";
            const bool quit = chrome.action() == "exit";
            if (start || quit) uiInput.cursor = MOUSE_CURSOR_POINTING_HAND;
            if (quit && leftClick) glfwSetWindowShouldClose(window.get(), GLFW_TRUE);
            if (start && leftClick) chromeCapture = true;
            if ((start && leftClick) || uiInput.pressed[GLFW_KEY_ENTER] || uiInput.pressed[GLFW_KEY_KP_ENTER]) {
                mainMenu = false;
                if (!enteredWorkshop) {
                    enteredWorkshop = true;
                    dialogue.trigger(workshop::Dialogue::Event::welcome);
                    setAnchor(Anchor::engine);
                }
            }
            applyCursor();
            return {};
        }

        workshop_ui::Frame scope(consoleCanvas, uiInput);
        if (freeCamera && scene.truck.driving) {
            const auto span=drivingClock.live(seconds);
            const auto start=glfwGetTime();
            scene.advanceUncontrolled(span,&freeEye);
            drivingClock.observe(span,glfwGetTime()-start,seconds);
        } else scene.advanceUncontrolled(seconds,freeCamera ? &freeEye : nullptr);
        if(trainInspection) {
            // Continue unattended simulation, but consume all vehicle, lever
            // and recovery inputs before they reach the normal controllers.
            scene.updateDeliveries(seconds,freeEye);
            if(escape || uiInput.pressed[GLFW_KEY_C]) {
                trainInspection.reset();
                if(!escape) toggleFreeCamera();
                else updateTitle();
            }
            applyCursor();
            return {};
        }
        if (gui.placeSearch.active) {
            ControlInput input;
            chromeCanvas.bounds = {0, 0, chromeWidth, chromeHeight};
            workshop_ui::Frame chromeFrame(chromeCanvas, uiInput);
            uiInput.mouse = mouse;
            gui.readWorkshopMenus(input);
            applyCursor();
            return input;
        }
        if(routeView!=route_inspection::View::normal && !route_inspection::statusOnly(routeView) &&
           !planetMode && !browsing() &&
           !uiInput.pressed[GLFW_KEY_F8] && placementPanel.input(scene,uiInput,mouse,chromeWidth,chromeHeight)) {
            chromeCapture=true;
            dragging=clickCandidate=false;
            applyCursor();
            return {};
        }
        if((showroom || !uiInput.escapeReserved) && garageInput(mouse,leftClick)) {
            chromeCapture=true;
            dragging=clickCandidate=false;
            applyCursor();
            return {};
        }
        if(uiInput.pressed[GLFW_KEY_F8] && !planetMode && !browsing()) {
            cycleRoutes();
        }
        const bool tab=uiInput.pressed[GLFW_KEY_TAB];
        scene.updateDeliveries(seconds,freeCamera ? freeEye : vehiclePosition());
        if(scene.deliveries) contracts.sync(scene.deliveries->state,carousel,seconds);
        visitClients(seconds);
        const bool wasBrowsing=browsing();
        const bool reading=contracts.open!=0;
        if(reading) contracts.input(*scene.deliveries,uiInput,mouse,chromeWidth,chromeHeight);
        // M/N belong to the engine in the workshop. The ring and map
        // already own keyboard input, even when opened at the workbench.
        const bool navigationKeys=freeCamera || scene.truck.driving || scene.boat.aboard;
        // The reader owns all typing, including M and N in search terms.
        const auto hovered=inventoryHover(mouse);
        if(hovered) uiInput.cursor=MOUSE_CURSOR_POINTING_HAND;
        const auto selected=reading || bible.book.visible() ? std::nullopt :
            carousel.controls(uiInput,navigationKeys || wasBrowsing,hovered);
        if(selected && selected->kind==inventory::Item::contract && scene.deliveries) {
            contracts.inspect(scene.deliveries->state.jobs.at(selected->id),carousel.pose(*selected,chromeWidth,chromeHeight).center);
        } else if(selected==inventory::Item::bible) {
            bible.open();
        } else if(selected==inventory::Item::map) {
            if(compass.isRaised()) compass.toggle();
            if(!chart.open) chart.toggle(chartPosition());
            paperChart.raised=!paperChart.raised;
        } else if(selected==inventory::Item::compass) {
            paperChart.raised=false;
            compass.toggle();
        }
        // A direct compass toggle leaves steering and flight input live.
        // Enter from the ring must still be consumed before docking/parking.
        if (wasBrowsing || chart.open || (!uiInput.escapeReserved && (tab || (escape && compass.isRaised())))) {
            if (!wasBrowsing) {
                if(compass.isRaised()) compass.toggle();
                carousel.open=tab;
                chromeCapture=panelCapture=dragging=clickCandidate=false;
                tuningRadio=adjustingVolume=selectingLine=false;
                winding=mouseWinding=mouseRopeKey=0;
                floorDrag.reset();
                gui.cancelInteraction();
            } else if(bible.book.visible() && !selected) {
                bible.controls(uiInput,mouse,chromeWidth,chromeHeight);
            } else if (chart.open && !selected) {
                if (escape || tab) paperChart.raised=false;
                else if(paperChart.raised) {
                    // Pick both endpoints against the same snapshot. Flutter
                    // under a stationary cursor must not drag the world.
                    const inventory::ChartView view(paperChart,chromeWidth,chromeHeight,carousel);
                    const float scale=chromeHeight/windowHeight;
                    const auto p=view.pick(paperChart,mouse);
                    const auto last=view.pick(paperChart,Vector2Scale(lastWindowMouse,scale));
                    const auto delta=p && last ? Vector2Subtract(*p,*last) : Vector2{};
                    if(auto service=railMap.controls(uiInput,p,mouse)) {
                        inspectTrain(*service,gui);
                    } else chart.controls(uiInput,p.value_or(Vector2{-1,-1}),delta,chartPosition());
                }
            }
            if(scene.truck.driving && !freeCamera) advanceLiveTruck(seconds,{});
            if (scene.boat.aboard && !freeCamera) {
                scene.advanceLaunch(seconds,{});
                scene.fishing.advance(seconds,scene.boat.groundSpeed(),false,false,false);
            }
            applyCursor();
            return {};
        }
        if (escape && !uiInput.escapeReserved) {
            mainMenu = true;
            chromeCapture = panelCapture = dragging = clickCandidate = false;
            floorDrag.reset();
            tuningRadio = adjustingVolume = false;
            gui.cancelInteraction();
            return {};
        }
        // Flight owns the movement keys regardless of where it began.
        // Leave the boarding state and chase camera settings intact.
        if(!uiInput.escapeReserved && uiInput.pressed[GLFW_KEY_C]) {
            for(auto menu:workshopMenus)
                if(gui.workshopMenuOpen(menu)) gui.toggleWorkshopMenu(menu);
            gui.cancelInteraction();
            toggleFreeCamera();
            applyCursor();
            return {};
        }
        if(clientVisit.speaker && dialogue.active() && !freeCamera && overlaysVisible) {
            auto a=dialoguePanel.action(chromeWidth,chromeHeight,mouse);
            if((leftClick && !a.empty()) || uiInput.pressed[GLFW_KEY_ENTER]) {
                if(leftClick && a=="skip") dialogue.dismiss();
                else dialogue.finish();
                if(scene.truck.driving) advanceLiveTruck(seconds,{});
                if(scene.boat.aboard) scene.advanceLaunch(seconds,{});
                applyCursor();
                return {};
            }
        }
        const bool dockVisible=(scene.truck.driving && scene.canParkInside() && !scene.truck.crane.operating) ||
                               (scene.boat.aboard && !scene.offshoreFrame() && scene.boat.nearDock());
        if (!freeCamera && (scene.truck.driving || scene.boat.aboard)) updateVehicleHud(dockVisible);
        const bool winchClick=!freeCamera && cameraReady && ((scene.truck.driving && scene.truck.hasWinch() && !scene.truck.trailer && scene.truck.crane.secured) || scene.boat.aboard) &&
                              lineInput(mouse,leftClick,leftHeld);
        if(!uiInput.escapeReserved && uiInput.pressed[GLFW_KEY_Y]) {
            if(uiInput.keys[GLFW_KEY_LEFT_SHIFT] || uiInput.keys[GLFW_KEY_RIGHT_SHIFT]) scene.recoverTrain();
            else scene.throwNearestPoint();
        }
        if(auto message=scene.takeRailMessage();!message.empty()) {
            lineHint=2;
            lineMessage=std::move(message);
        }
        if(!winchClick && leftClick && cameraReady && !panelCapture && !cameraMotion.moving() &&
           !uiInput.escapeReserved && chrome.action().empty()) {
            const auto ray=pointerRay(windowMouse);
            if(scene.pickPointLever(ray.position,ray.direction)) return {};
        }
        if(!winchClick && !freeCamera && leftClick && cameraReady && !cameraMotion.moving() &&
           (scene.truck.driving || scene.boat.aboard) && !(dockVisible && hud.action() == "dock")) {
            const auto ray=pointerRay(windowMouse);
            const auto hit=scene.pickOtherVehicle(ray.position,ray.direction);
            if(auto bed=scene.pickTrailer(ray.position,ray.direction);bed && (!hit || bed->distance<hit->distance)) {
                scene.hitchError=scene.truck.trailer==bed->id?"PARK ON LEVEL GROUND AND PRESS H TO UNHITCH":
                    "ALIGN THE PINTLE WITH THE RING, PARK AND PRESS H";
                hitchHintUntil=glfwGetTime()+2.5;
                return {};
            }
            if(hit) {
                scene.takeControl(hit->target,hit->truckId);
                glideToSelection(gui,hit->distance);
                applyCursor();
                return {};
            }
        }
        if(scene.truck.driving && !freeCamera) {
            driveTruck(gui,seconds,rightHeld,leftClick && !winchClick);
            applyCursor();
            return {};
        }
        if (scene.boat.aboard && !freeCamera) {
            if (cameraMotion.moving()) {
                scene.advanceLaunch(seconds, {});
                return {};
            }
            if(uiInput.pressed[GLFW_KEY_HOME]) {
                const auto& b=scene.boat;
                const bool ready=b.aground || b.groundSpeed()<.6f || b.attitude().m10<.5f || scene.waitingForWater();
                if(ready && scene.recoverBoat()) {
                    selectingLine=false;
                    lineMarkers.clear();
                    lineHint=0;
                    cameraMotion={};
                    boatCamera.resetOrbit();
                    return {};
                }
                lineHint=2;
                lineMessage=ready ? "NO CLEAR WATER NEAR LAUNCH SITE" : "SLOW DOWN TO RECOVER";
            }
            const bool near = !scene.offshoreFrame() && scene.boat.nearDock();
            const bool dock = near && hud.action() == "dock";
            if (dock) uiInput.cursor = MOUSE_CURSOR_POINTING_HAND;
            if (near && ((dock && leftClick && !winchClick) || uiInput.pressed[GLFW_KEY_ENTER] || uiInput.pressed[GLFW_KEY_KP_ENTER])) {
                transferToBoat(false,gui);
                chromeCapture = true;
            } else {
                const auto& key = uiInput.keys;
                const auto& hit = uiInput.pressed;
                scene.advanceLaunch(seconds, {
                    .throttle=float(key[GLFW_KEY_W]-key[GLFW_KEY_S]), .steer=float(key[GLFW_KEY_A]-key[GLFW_KEY_D]),
                    .trim=float(key[GLFW_KEY_E]-key[GLFW_KEY_Q]), .pull=hit[GLFW_KEY_P], .kill=hit[GLFW_KEY_K],
                    .paddle=key[GLFW_KEY_R], .backPaddle=key[GLFW_KEY_R] && (key[GLFW_KEY_LEFT_SHIFT] || key[GLFW_KEY_RIGHT_SHIFT]),
                    .winch=winding, .lamp=hit[GLFW_KEY_L], .mooring=scene.boat.rig.mooring.adjustable() ? ropeTrim(moorRow) : 0,
                    .anchor=scene.boat.rig.anchor.adjustable() ? ropeTrim(anchorRow) : 0});
                updateChase(boatCamera,std::min(seconds,.1f),scene.boat.speed,rightHeld);
                scene.fishing.advance(seconds,scene.boat.groundSpeed(),hit[GLFW_KEY_F],hit[GLFW_KEY_SPACE] || (leftClick && !winchClick),
                                      key[GLFW_KEY_SPACE] || (leftHeld && !winchClick));
            }
            applyCursor();
            return {};
        }
        auto newAnchor = anchor;
        if (!uiInput.escapeReserved && !freeCamera) {
            if(!profiling && !planetMode && anchor==Anchor::engine && scene.truck.engine &&
               uiInput.pressed[GLFW_KEY_T] && cameraReady) {
                transferTruck(true,gui,scene.selectedVehicle());
                return {};
            }
            if (uiInput.pressed[GLFW_KEY_F]) newAnchor = nextAnchor(anchor);
            if (uiInput.pressed[GLFW_KEY_O]) scene.setWing(!scene.getWing());
            if (uiInput.pressed[GLFW_KEY_L]) scene.setSmokeLines(!scene.getSmokeLines());
            if (uiInput.pressed[GLFW_KEY_X]) {
                scene.setXRay(!scene.getXRay());
                updateTitle();
            }
            if (uiInput.pressed[GLFW_KEY_J] && scene.getCharacterModel()) scene.setClothSkirt(!scene.getClothSkirt());
        }
        if (!uiInput.escapeReserved && !scene.boat.aboard && !scene.truck.driving && uiInput.pressed[GLFW_KEY_G]) setPlanetMode(!planetMode);
        const auto action = chrome.action();
        bool overChrome = !action.empty() && action != "spawn";
        if (!action.empty()) uiInput.cursor = MOUSE_CURSOR_POINTING_HAND;
        if (leftClick && !panelCapture) {
            if (action == "visibility") {
                chromeCapture = true;
                overlaysVisible = !overlaysVisible;
                if (!overlaysVisible) dialogue.dismiss();
                gui.cancelInteraction();
            }
            for (size_t i = 0; i < stations.size(); ++i) {
                if (action == ui::Chrome::stations[i]) {
                    chromeCapture = true;
                    newAnchor = stations[i];
                }
            }
        }
        if (newAnchor != anchor) {
            setAnchor(newAnchor);
            gui.cancelInteraction();
        }
        if (!freeCamera && overlaysVisible && dialogue.active() && !panelCapture && !dragging && !floorDrag) {
            const auto messageAction = dialoguePanel.action(chromeWidth, chromeHeight, mouse);
            const bool overMessage = !messageAction.empty();
            const bool advance = !uiInput.escapeReserved &&
                                 (uiInput.pressed[GLFW_KEY_ENTER] || uiInput.pressed[GLFW_KEY_KP_ENTER]);
            if (overMessage) {
                overChrome = true;
                uiInput.cursor = MOUSE_CURSOR_POINTING_HAND;
            }
            if (advance || (overMessage && leftClick)) {
                if (leftClick) chromeCapture = true;
                if (leftClick && messageAction == "skip") dialogue.dismiss();
                else dialogue.finish();
                applyCursor();
                return {};
            }
        }
        if (overlaysVisible && !panelCapture && !dragging && !floorDrag) {
            if (leftClick && ((action == "redo" && canRedo) || (action == "undo" && canUndo))) {
                chromeCapture = true;
                gui.cancelInteraction();
                ControlInput input;
                input.historyStep = action == "redo" ? 1 : -1;
                return input;
            }
            for (size_t i = 0; i < workshopMenus.size(); ++i) {
                if (leftClick && action == ui::Chrome::settings[i]) {
                    chromeCapture = true;
                    gui.toggleWorkshopMenu(workshopMenus[i]);
                }
            }
            if (!overChrome && !chromeCapture) {
                ControlInput input;
                chromeCanvas.bounds = {0, 0, chromeWidth, chromeHeight};
                workshop_ui::Frame chromeFrame(chromeCanvas, uiInput);
                uiInput.mouse = mouse;
                if (gui.readWorkshopMenus(input)) {
                    applyCursor();
                    return input;
                }
            }
        }
        if (!leftHeld) floorDrag.reset();
        const bool overScene = !station() && !chromeCapture && (!overChrome || dragging || floorDrag);

        if (freeCamera) {
            if (!overChrome && !chromeCapture) {
                if(overlaysVisible && spawnAvailable && action == "spawn") {
                    uiInput.cursor=MOUSE_CURSOR_POINTING_HAND;
                    if(leftClick && cameraReady) {
                        if(spawnLaunch ? scene.spawnBoat(freeEye,freeYaw,stockLaunch) : scene.spawnTruck(freeEye,freeYaw,truckDrawing))
                            glideToSelection(gui,std::max(3*test_stand::unitsPerMeter,
                                                         Vector3Distance(rayEye,vehiclePosition())));
                        applyCursor();
                        return {};
                    }
                }
                if(leftClick && cameraReady && selectFromFlight(gui)) {
                    applyCursor();
                    return {};
                }
                const auto& key=uiInput.keys;
                const bool looking=rightHeld && !uiInput.clicked[GLFW_MOUSE_BUTTON_RIGHT] &&
                    (lastWindowMouse.x!=windowMouse.x || lastWindowMouse.y!=windowMouse.y);
                if(journey && (looking || key[GLFW_KEY_W] || key[GLFW_KEY_S] || key[GLFW_KEY_A] || key[GLFW_KEY_D] ||
                               key[GLFW_KEY_E] || key[GLFW_KEY_Q] || uiInput.pressed[GLFW_KEY_O]))
                    cancelFlight();
                if(uiInput.pressed[GLFW_KEY_O]) {
                    if(orbitReturn) {
                        // The shortcut stores local coordinates, which may
                        // belong to an earlier frame after an orbital flight.
                        const auto& origin=scene.terrainFrame().origin();
                        if(orbitReturn->remote!=scene.remoteFlight() || (orbitReturn->remote &&
                           (origin.latitude_deg!=orbitReturn->origin.latitude_deg ||
                            origin.longitude_deg!=orbitReturn->origin.longitude_deg)))
                            scene.setFlightOrigin(orbitReturn->remote ? std::optional{orbitReturn->origin} : std::nullopt);
                        freeEye=orbitReturn->eye;
                        freeYaw=orbitReturn->yaw;
                        freePitch=orbitReturn->pitch;
                        orbitReturn.reset();
                    } else {
                        orbitReturn=FlightPose{freeEye,freeYaw,freePitch,scene.terrainFrame().origin(),scene.remoteFlight()};
                        freeEye.z=18'000'000.f*test_stand::unitsPerMeter;
                        freeYaw=PI/2;
                        freePitch=-1.5706f;
                    }
                    flightResidual=freeVelocity={};
                    adaptiveRange.restartWindow();
                }
                if (rightHeld && !uiInput.clicked[GLFW_MOUSE_BUTTON_RIGHT]) {
                    freeYaw -= (windowMouse.x - lastWindowMouse.x) * 0.006f;
                    freePitch = std::clamp(freePitch - (windowMouse.y - lastWindowMouse.y) * 0.006f,
                                           -1.5706f, 1.5706f);
                }
                if (uiInput.wheel) freeSpeed.scroll(uiInput.wheel);
                freeForward = {std::cos(freePitch) * std::cos(freeYaw),
                               std::cos(freePitch) * std::sin(freeYaw), std::sin(freePitch)};
                const Vector3 worldUp{0, 0, 1};
                const Vector3 right = Vector3Normalize(Vector3CrossProduct(freeForward, worldUp));
                Vector3 move = Vector3Add(Vector3Scale(freeForward, float(key[GLFW_KEY_W] - key[GLFW_KEY_S])),
                                          Vector3Scale(right, float(key[GLFW_KEY_D] - key[GLFW_KEY_A])));
                move.z += float(key[GLFW_KEY_E] - key[GLFW_KEY_Q]);
                if (Vector3Length(move) > 1e-4f) {
                    const float speed=flightSpeed();
                    const auto direction=Vector3Normalize(move);
                    const auto step=Vector3Add(flightResidual,Vector3Scale(direction,speed*test_stand::unitsPerMeter*seconds));
                    const auto next=Vector3Add(freeEye,step);
                    flightResidual=Vector3Subtract(step,Vector3Subtract(next,freeEye));
                    freeEye=next;
                    freeVelocity=Vector3Scale(direction,speed);
                }
            }
            // Clearance is measured from the submerged bed on mapped water.
            freeEye.z = std::max(freeEye.z, scene.cameraFloor(freeEye,1));
            dragging = clickCandidate = false;
            applyCursor();
            return {};
        }
        if (overScene && leftClick && cameraReady && havePreviousState) {
            const auto ray = pointerRay(windowMouse);
            floorDrag = pickFloorObject(ray);
            if (floorDrag) {
                gui.cancelInteraction();
                dragging = clickCandidate = false;
            }
        }
        if (floorDrag) {
            if (leftHeld && !leftClick && Vector2Distance(windowMouse, lastWindowMouse) > 0) {
                moveFloorObject(pointerRay(windowMouse));
            }
            uiInput.cursor = MOUSE_CURSOR_POINTING_HAND;
            if (!leftHeld) floorDrag.reset();
            applyCursor();
            return {};
        }
        if (overScene && leftClick) {
            scenePress = windowMouse;
            clickCandidate = true;
        }
        if (overScene && (dragging || leftClick)) {
            if (Vector2Distance(windowMouse, scenePress) > 4) clickCandidate = false;
            if (leftHeld && !leftClick && !clickCandidate) {
                const auto delta = Vector2Subtract(windowMouse, lastWindowMouse);
                azimuth -= delta.x * 0.008f;
                elevation = std::clamp(elevation + delta.y * 0.008f, -0.22f, 1.30f);
            }
            if (!leftHeld && clickCandidate && !overChrome) selectScene(gui);
        }
        dragging = overScene && leftHeld && (dragging || leftClick) && !station();
        if (overScene && !station() && uiInput.wheel) {
            if (planetMode) {
                zoom = std::clamp(zoom * std::exp(-0.09f * uiInput.wheel), 70.0f, 4000.0f);
            } else {
                zoom = std::clamp(zoom * std::exp(-0.09f * uiInput.wheel), 2.5f,
                                  2.3f * std::max(13.0f, standZoom));
            }
        }
        const auto active = station();
        uiInput.mouse = outsidePanel;
        uiInput.delta = {};
        consoleCanvas.bounds = {0, 0, workshop_ui::width, workshop_ui::height};
        if (active && cameraReady && !chromeCapture && (!overChrome || panelCapture)) {
            const auto p = panelMouse(surfaces[*active], windowMouse);
            if (panelCapture || CheckCollisionPointRec(p, consoleCanvas.bounds)) {
                const auto old = panelMouse(surfaces[*active], lastWindowMouse);
                uiInput.mouse = p;
                uiInput.delta = Vector2Subtract(p, old);
                if (leftClick || uiInput.clicked[GLFW_MOUSE_BUTTON_RIGHT]) panelCapture = true;
            }
        }
        if(anchor==Anchor::board && scene.deliveries) {
            auto& ledger=scene.deliveries->state;
            if(auto id=inventory::Contracts::hit(ledger,scene.getWorkshopLocationIndex(),uiInput.mouse)) {
                uiInput.cursor=MOUSE_CURSOR_POINTING_HAND;
                if(leftClick) {
                    contracts.inspect(ledger.jobs.at(id),chromeMouse());
                    panelCapture=false;
                    applyCursor();
                    return {};
                }
            }
            uiInput.mouse=outsidePanel;
        }
        bool bandClick = false;
        if (anchor == Anchor::radio) {
            const auto target = receiver.action(uiInput.mouse);
            const bool overBand = target == "band";
            if (overBand && leftClick) {
                tuner.toggleBand();
                bandClick = true;
            }
            if (!leftHeld) tuningRadio = adjustingVolume = false;
            const bool power = target == "power";
            const bool knob = target == "tuning";
            if (power && leftClick) radioOn = !radioOn;
            if (knob && leftClick) tuningRadio = leftHeld;
            const bool volume = target == "volume";
            if (volume && leftClick) adjustingVolume = leftHeld;
            const float change = (adjustingVolume && !leftClick ? (windowMouse.x - lastWindowMouse.x +
                lastWindowMouse.y - windowMouse.y) / 220.f : 0) + (volume ? .05f * uiInput.wheel : 0);
            powerSettings.volume = std::clamp(powerSettings.volume + change, 0.f, 1.f);
            if (power || knob || tuningRadio || volume || adjustingVolume || overBand)
                uiInput.cursor = MOUSE_CURSOR_POINTING_HAND;
            const float drag = tuningRadio && !leftClick ? (windowMouse.x - lastWindowMouse.x +
                lastWindowMouse.y - windowMouse.y) / 1100.f : 0;
            tuner.turn(drag, knob ? uiInput.wheel : 0);
        }
        if (profiling) {
            applyCursor();
            ControlInput input;
            input.switchClicked = bandClick;
            return input;
        }
        auto result = gui.readInput(magnetos, hasCooling, anchor == Anchor::desk, anchor == Anchor::desk || scene.getXRay(),
                                    anchor == Anchor::console);
        if (bandClick) result.switchClicked = true;
        using Supply = ControlInput::SupplyControl;
        const auto adjust = [&](float& value, float step, float low, float high) {
            value = std::clamp(value + (result.decreaseSupply ? -step : step), low, high);
        };
        switch (result.supplyControl) {
        case Supply::lamp: powerSettings.lamp = !powerSettings.lamp; break;
        case Supply::tap: adjust(powerSettings.tap, .025f, .85f, 1.15f); break;
        case Supply::diode: adjust(powerSettings.diode, .05f, .4f, 1.2f); break;
        case Supply::regulator: adjust(powerSettings.trim, .01f, .9f, 1.05f); break;
        case Supply::none: break;
        }
        if (overChrome) uiInput.cursor = MOUSE_CURSOR_POINTING_HAND;
        applyCursor();
        return result;
    }

    void bindArtwork(const GpuTexture& texture,vk::DescriptorSet set) {
        const vk::DescriptorImageInfo image(*characterSampler, *texture.view, vk::ImageLayout::eShaderReadOnlyOptimal);
        const vk::WriteDescriptorSet write(set, 0, 0, 1, vk::DescriptorType::eCombinedImageSampler, &image);
        device->updateDescriptorSets(write, {});
    }

    void setPlate(uint32_t w, uint32_t h, const void* rgba) {
        if(reference && (std::getenv("ENGINE_TEST_CAPTURE_UI") || std::getenv("ENGINE_TEST_CAPTURE_GLOBE"))) {
            if(!uiSnapshot) uiSnapshot.emplace();
            auto& capture=*uiSnapshot;
            capture.plateWidth=w;
            capture.plateHeight=h;
            ++capture.plate.version.revision;
            const auto* src=static_cast<const uint8_t*>(rgba);
            capture.pixels.assign(src,src+size_t(w)*h*4);
        }
        auto next=uploadTexture(w,h,rgba);
        bindArtwork(next,plateSet);
        std::swap(plateTexture,next);
        plateAspect = float(w)/h;
    }

    // The prior frame fence has signalled. Reuse a single image and record
    // dirty ink in this frame, without draining the queue between turns.
    render::TextureUpload stageBookPrint(const scripture::Print& ink) {
        const auto w=uint32_t(ink.width),h=uint32_t(ink.height);
        const auto bytes=ink.pixels.size()*sizeof(Color);
        if(!inkStaging) {
            std::tie(inkStaging,inkMemory)=hostBuffer(bytes,vk::BufferUsageFlagBits::eTransferSrc);
            bookPages=flatImage(vk::Format::eR8G8B8A8Srgb,
                vk::ImageUsageFlagBits::eTransferDst|vk::ImageUsageFlagBits::eSampled,vk::ImageAspectFlagBits::eColor,{w,h});
            bindArtwork(bookPages,pagesSet);
        }
        std::memcpy(device->mapMemory(*inkMemory,0,bytes),ink.pixels.data(),bytes);
        device->unmapMemory(*inkMemory);
        return {*inkStaging,*bookPages.image,{w,h}};
    }

    void drawBoatHud() {
        using Fish = workshop::FishingGame::State;
        const auto& game = scene.fishing;
        const auto& b = scene.boat;
        char label[180];
        const auto depth=scene.boatDepth();
        const char* source=depth.source==world::Sounding::lakeMean ? "LAKE AVG" :
                           depth.source==world::Sounding::bathymetry ? "DEPTH" : "EST.";
        std::snprintf(label,sizeof(label),"%.1f KM/H   %.0f RPM   THR %.0f%%   FISH %d   %s %.1f M",
                      3.6f*b.groundSpeed(),b.rpm,100*b.throttle,game.caught,source,depth.meters);
        hud.text("speed", label);
        hud.text("warning", scene.waitingForWater() ? "Shoreline unavailable - position held" :
                            b.aground ? "AGROUND   HOME RECOVER" : "");
        hud.text("dock", "DOCK  [ENTER]");
        hud.text("keys", "P  START   K  STOP   W/S  THROTTLE   A/D  STEER   E/Q  SHAFT   R  ROW   SHIFT+R  BACK ROW");
        std::snprintf(label,sizeof(label),"F CAST / CANCEL   SPACE REEL   RIGHT DRAG LOOK   WHEEL ZOOM   HOME RECOVER   %s   C FLY",
                      carousel.navigationHint());
        hud.text("shortcuts", label);
        if (game.state == Fish::stowed) return;
        hud.style("fish-detail", "danger", game.state == Fish::fighting && (game.tension < .105f || game.tension > .895f));
        if (game.state == Fish::fighting) {
            hud.text("fish-title", "HOLD TO REEL / RELEASE TO EASE TENSION");
            std::snprintf(label,sizeof(label),"TENSION %.0f%%   /   REELED IN %.0f%%",
                          game.tension*100,(1-game.line)*100);
            hud.text("fish-detail", label);
        } else if (game.state == Fish::landed) {
            constexpr const char* names[]{"SILVER BREAM","RED MULLET","SEA BASS","GILTHEAD"};
            std::snprintf(label,sizeof(label),"%s   /   %.2f KG",names[game.species],game.weight);
            hud.text("fish-title", "CATCH LANDED");
            hud.text("fish-detail", label);
        } else {
            hud.text("fish-title", game.state==Fish::waiting ? "WATCH THE FLOAT..." :
                        game.state==Fish::bite ? "BITE!  PRESS SPACE NOW" : "IT GOT AWAY!");
            hud.text("fish-detail", "");
        }
    }

    void createUi(const DashboardData& data, GUI& gui) {
        inventoryBackdrop=0;
        printCanvas.vertices.clear();
        paperVertices.clear();
        bookMesh={};
        if(!bible.book.visible() && inkStaging) {
            inkStaging.reset();
            inkMemory.reset();
            bookPages=GpuTexture{};
        }
        if (assemblyDesk) {
            if (loadedPlate != assemblyDesk->index) {
                const auto bytes = assemblyDesk->model.plates[assemblyDesk->index].png();
                auto image = media::decodeImage(bytes);
                plateReady = bool(image.pixels);
                if (plateReady) setPlate(image.width, image.height, image.pixels.get());
                loadedPlate = assemblyDesk->index;
            }
            chromeCanvas.start(chromeWidth, chromeHeight);
            workshop_ui::Frame scope(chromeCanvas, uiInput);
            assemblyDesk->draw(chromeCanvas,chromeWidth,chromeHeight,plateAspect,plateReady);
            return;
        }
        drawChrome(data,gui);
        if(scene.deliveries && !mainMenu) {
            workshop_ui::Frame scope(chromeCanvas,uiInput);
            contracts.wallet(*scene.deliveries,carousel.open,chromeWidth,chromeHeight);
            if(scene.bedMissing && !browsing()) inventory::Contracts::label("Fit a wooden truck bed to collect this parcel.",
                30,chromeHeight*.3f,21,chromeWidth-60,WHITE);
            else if(scene.bedFull && !browsing()) inventory::Contracts::label("Truck bed full. Clear a space for the crate.",
                30,chromeHeight*.3f,21,chromeWidth-60,WHITE);
        }
    }

    // Only the physical station surfaces are pure CPU canvas
    // work. Texture uploads and inventory resources stay behind the fence.
    struct PanelState {
        double due{};
        bool selected{}, distant{}, dirty=true;
        std::size_t first{}, count{};
        unsigned refreshes{};
    };
    std::array<PanelState,4> panels{};
    std::size_t panelBytes{},panelCopied{};
    void buildPanels(const DashboardData& data,GUI& gui) {
        if(assemblyDesk) return;
        const auto active = freeCamera || browsing() ? std::nullopt : station();
        if (!scene.workshopDetailed() || (scene.truck.driving && !freeCamera && (!engineBaseline || liveEntry))) {
            consoleCanvas.vertices.clear();
            deskCanvas.vertices.clear();
            radioCanvas.vertices.clear();
            boardCanvas.vertices.clear();
        } else if (!mainMenu) {
            const double now=glfwGetTime();
            const bool distant=Vector3Length(rayEye)>Scene::Lighting::workshopShadow_m*test_stand::unitsPerMeter;
            const std::array canvases{&consoleCanvas,&deskCanvas,&radioCanvas,&boardCanvas};
            unsigned refreshed=0;
            for(std::size_t i=0;i<panels.size();++i) {
                auto& panel=panels[i];
                auto& canvas=*canvases[i];
                const bool selected=active==i;
                const auto& panelSurface=surfaces[i];
                if(!selected && distant) {
                    const auto delta=Vector3Subtract(panelSurface.center,rayEye);
                    const auto radius=.5f*std::hypot(panelSurface.width,panelSurface.height);
                    const auto diagonal=std::tan(halfFov)*std::hypot(1.f,rayAspect);
                    if(Vector3DotProduct(rayForward,delta)+radius<Vector3Length(delta)/std::hypot(1.f,diagonal)) {
                        // An empty canvas forces an immediate repaint on return.
                        canvas.vertices.clear();
                        continue;
                    }
                }
                // Clear focus on the very first passive frame, and repaint on approach.
                if(!selected && !panel.selected && !canvas.vertices.empty() &&
                   (distant || !panel.distant) && now<panel.due) continue;
                panel.selected=selected;
                panel.distant=distant;
                panel.due=now+(distant ? .5 : i==0 ? .125 : .25);
                panel.dirty=true;
                ++panel.refreshes;
                refreshed|=1u<<i;
                canvas.start(workshop_ui::width, workshop_ui::height);
                workshop_ui::Input passive;
                workshop_ui::Frame scope(canvas,selected ? uiInput : passive);
                if(i==3) contracts.board(canvas,scene.deliveries.get(),scene.getWorkshopLocationIndex());
                else if (i == 2) receiver.draw(tuner, radioOn, radioSupply, powerSettings.volume, radioMessage);
                else gui.draw(data,i==1,selected);
            }
            if(cyclePanels && baselineTime<22)
                std::fprintf(stderr,"[panel-cycle] %zu %u\n",active.value_or(3),refreshed);
        }
    }
    void drawChrome(const DashboardData& data,GUI& gui) {
        chromeCanvas.start(chromeWidth, chromeHeight);
        workshop_ui::Frame scope(chromeCanvas, uiInput);
        using namespace workshop_ui;
        if (browsing()) {
            using View=inventory::ChartView;
            if(contracts.open && scene.deliveries) {
                contracts.sheet.advance(uiInput.seconds,{1.5f,.4f,1});
                printCanvas.start(View::width,View::height);
                {
                    workshop_ui::Frame printFrame(printCanvas,uiInput);
                    contracts.print(scene.deliveries->state);
                }
                View::mesh(contracts.sheet,paperVertices);
                inventory::drawBackdrop(true,chromeWidth,chromeHeight);
                inventoryBackdrop=uint32_t(chromeCanvas.vertices.size());
                text("TAB / ESC   CLOSE",{30,chromeHeight-42},19,ivory);
                return;
            }
            if(chart.open) {
                printCanvas.start(View::width,View::height);
                workshop_ui::Frame printFrame(printCanvas,uiInput);
                chart.draw(printCanvas,View::width,View::height,chartPosition(),[&](const navigation::Sheet& sheet){
                    loadedPlate=-1;
                    setPlate(sheet.view.width,sheet.view.height,sheet.pixels.data());
                },scene.getWeather());
                if(scene.deliveries) inventory::deliveryMap(chart.view,scene.deliveries->state,scene.directions,
                    scene.occupiedCarrier());
                railMap.draw(chart.view,scene.railwayAtlas().value_or(trains::Atlas{}),chart.weather.enabled,
                    [&](Vector3 metres){return scene.locationAt(Vector3Scale(metres,test_stand::unitsPerMeter));});
            }
            if(!bible.book.visible() && carousel.contains(inventory::Item::map))
                View::mesh(paperChart,paperVertices);
            if(!chart.open && carousel.contains(inventory::Item::bible)) {
                if(!bookCover.image) {
                    const auto cover=scripture::Volume::cover();
                    bookCover=uploadTexture(cover.width,cover.height,cover.pixels.data());
                    bindArtwork(bookCover,coverSet);
                }
                bookMesh.build(paperVertices,bible,carousel,chromeWidth,chromeHeight);
            }
            inventory::drawBackdrop(chart.open || bible.book.visible(),chromeWidth,chromeHeight);
            inventoryBackdrop=uint32_t(chromeCanvas.vertices.size());
            if(carousel.open && scene.deliveries)
                inventory::Contracts::cards(scene.deliveries->state,carousel,chromeWidth,chromeHeight);
            if(bible.book.visible()) bible.draw(chromeWidth,chromeHeight,chromeMouse());
            else inventory::drawInventoryHints(carousel,chart.open,chromeWidth,chromeHeight);
            return;
        }
        if (mainMenu) {
            if(carousel.contains(inventory::Item::map))
                chart.preload(inventory::ChartView::width,inventory::ChartView::height,chartPosition());
            updateChrome(gui);
            chrome.render();
        } else if(trainInspection) {
            if(overlaysVisible) {
                const char* tip="TRAIN INSPECTION     ESC  FREE CAMERA     C  RETURN";
                rectangle({18,chromeHeight-43,textWidth(tip,14)+20,27},{29,36,38,222});
                text(tip,{28,chromeHeight-36},14,ivory);
            }
        } else if (!freeCamera && (scene.truck.driving || scene.boat.aboard)) {
            if (cameraReady) {
                if (scene.truck.driving) drawTruckHud();
                else {
                    drawBoatHud();
                    drawWinch();
                }
                updateVehicleHud(scene.truck.driving ? scene.canParkInside() && !scene.truck.crane.operating : !scene.offshoreFrame() && scene.boat.nearDock());
                hud.render();
                if(clientVisit.speaker && dialogue.active() && overlaysVisible)
                    dialoguePanel.draw(dialogue,chromeWidth,chromeHeight,chromeMouse(),false,clientVisit.speaker->face,clientVisit.speaker->woman);
            }
        } else {
            if (overlaysVisible) {
                const auto previousMouse = std::exchange(uiInput.mouse, chromeMouse());
                gui.drawWorkshopMenus(data);
                uiInput.mouse = previousMouse;
                const char* tip = anchor == Anchor::board ? "DELIVERY BOARD / SELECT A NOTICE"
                                : anchor == Anchor::desk ? "DESK / ENGINE SYSTEMS DRAWING"
                                : anchor == Anchor::console ? "CONSOLE / LIVE ENGINE INSTRUMENTS"
                                : anchor == Anchor::engine && scene.getXRay()
                                    ? "ENGINE / CLICK A PART TO INSPECT IT AT THE DESK"
                                : anchor == Anchor::radio ? "RADIO / AUDIO: SOURCE - CLICK AM/FM - DRAG OR SCROLL KNOBS"
                                : anchor == Anchor::engine ? "ENGINE / CLICK A STATION OR VEHICLE    [T] DRIVE    [B] VEHICLE BAY"
                                : "WORKSHOP / DRAG TO ORBIT  -  SCROLL TO ZOOM";
                char streamTip[192];
                if (freeCamera) {
                    const bool allowSpawn=cameraReady && !gui.workshopMenuOpen(GUI::WorkshopMenu::world);
                    spawnLaunch=allowSpawn && !stockLaunch.empty() && scene.canSpawnBoat(freeEye,freeYaw);
                    spawnAvailable=spawnLaunch || (allowSpawn && !truckDrawing.empty() && scene.canSpawnTruck(freeEye,freeYaw));

                    const auto geo = scene.locationAt(freeEye);
                    const char* routes="";
#ifdef ENGINE_ROUTE_PREVIEW
                    char preloadStatus[120]{};
                    if(!engineBaseline && !planetMode) {
                        const auto candidate=scene.routeCandidate();
                        const auto stats=scene.routeStatistics();
                        const auto* live=scene.publishedRoutes();
                        routes=stats.deferred ? "ROUTE PREVIEW 8.7.3 / DEFERRED   " :
                               candidate && candidate.get()!=live && candidate->product ? "ROUTE PREVIEW 8.7.3 / UPLOADING   " :
                               stats.pending ? "ROUTE PREVIEW 8.7.3 / BUILDING   " :
                               live && live->radius>=world::routes::geometryRadius ? "ROUTE PREVIEW 8.7.3 / 750 M CPU / 750 M GPU   " :
                               live ? "ROUTE PREVIEW 8.7.3 / 90 M   " :
                               !candidate ? "ROUTE PREVIEW 8.7.3 / WAITING FOR TERRAIN   " :
                               candidate->product ? "ROUTE PREVIEW 8.7.3 / UPLOADING   " :
                               "ROUTE PREVIEW 8.7.3 / 2D MAP PAINT   ";
                        if(stats.sharpTotal) {
                            std::snprintf(preloadStatus,sizeof(preloadStatus),"%sROUNDED %zu/%zu   ",
                                          routes,stats.sharpAreas,stats.sharpTotal);
                            routes=preloadStatus;
                        }
                    }
#endif
                    std::snprintf(streamTip, sizeof(streamTip),
                        "FREE CAMERA   %s%s   O: ORBIT   %.5f  %.5f    %.0f M/S    TERRAIN %zu/%zu   MAP %zu   %s   C: RETURN",
                        routes,carousel.navigationHint(),geo.latitude_deg, geo.longitude_deg, flightSpeed(),
                        scene.terrainTileCount(), terrainRequested,
                        std::size_t(std::ranges::count_if(scene.getMapWindow(),[](const auto& m){ return bool(m); })),
                        data.world.weatherStatus.c_str());
                    const auto column=scene.immersion(freeEye);
                    if(column.y>0) {
                        const float depth=column.x-freeEye.z/test_stand::unitsPerMeter;
                        std::snprintf(streamTip,sizeof(streamTip),
                            "UNDERWATER   DEPTH %.1f M   BED %.1f M BELOW   Q: DIVE   E: RISE   %s   C: RETURN",
                            depth,std::max(0.f,column.y-depth),carousel.navigationHint());
                    }
                    tip = streamTip;
                }
                if (dialogue.active() && !freeCamera) {
                    dialoguePanel.draw(dialogue, chromeWidth, chromeHeight, chromeMouse(),
                                      !scene.getCharacterModel());
                } else if (freeCamera || !profiling) {
                    if(!freeCamera) {
                        std::snprintf(streamTip,sizeof(streamTip),"%s    TAB: INVENTORY",tip);
                        tip=streamTip;
                    }
                    const float size=14*std::min(1.f,(chromeWidth-56)/std::max(1.f,textWidth(tip,14)));
                    const float tipWidth = textWidth(tip,size);
                    rectangle({18, chromeHeight - 43, tipWidth + 20, 27}, {29, 36, 38, 222});
                    text(tip, {28, chromeHeight - 36},size,ivory);
                }
            }
            if (profiling && !freeCamera) {
                const auto& run = data.capture;
                const auto& point = run.setting;
                char phase[144], setting[144], pitch[32] = "FIXED PITCH";
                std::snprintf(phase, sizeof(phase), "PERFORMANCE TEST   %d / %d    %s", run.done+1, run.total, run.phase);
                if (point.governor) std::snprintf(pitch, sizeof(pitch), "GOV %.0f", point.governor);
                std::snprintf(setting, sizeof(setting), "%.0f%% THR   %s   %.1f KPA   BOOST %s",
                    point.throttle*100, pitch, point.pressure, point.boost == 2 ? "HIGH" : point.boost ? "LOW" : "OFF");
                chrome.progress(phase, setting, run.total ? float(run.done)/run.total : 0);
            }
            updateChrome(gui, data.incomplete);
            chrome.render();
            if(lineHint>0 && !scene.boat.aboard && overlaysVisible && !dialogue.active()) {
                rectangle({18,chromeHeight-101,textWidth(lineMessage.c_str(),14)+20,26},{29,36,38,222});
                text(lineMessage.c_str(),{28,chromeHeight-95},14,ivory);
            }
            if (!freeCamera && overlaysVisible && !dialogue.active() && anchor == Anchor::radio && radioOn && !radioMessage.empty()) {
                text(radioMessage.c_str(), {28, chromeHeight - 68}, 14, ivory);
            }
        }

        if (showroom) {
            bay.update(order, spawnFailed, chromeWidth, chromeHeight, chromeMouse());
            bay.render();
        }
    }

    std::size_t terrainRequested = 0;
    static world::TerrainTile decodeElevationTile(world::TileKey key, const std::string& bytes) {
        // Validate the PNG signature, IHDR and dimensions before the
        // decoder can allocate according to an untrusted tile header.
        constexpr std::string_view header{"\x89PNG\r\n\x1a\n\0\0\0\rIHDR\0\0\x01\0\0\0\x01\0",24};
        if(bytes.size()>2*1024*1024 || !bytes.starts_with(header)) return {};
        auto image = media::decodeImage({reinterpret_cast<const unsigned char*>(bytes.data()), bytes.size()});
        if (!image.pixels || image.width != 256 || image.height != 256 || image.channels < 3) return {};
        world::TerrainTile tile;
        tile.key = key;
        tile.samplesPerSide = std::min(image.width, image.height);
        tile.elevation_m.resize(std::size_t(tile.samplesPerSide) * std::size_t(tile.samplesPerSide));
        const auto* pixels = image.pixels.get();
        for (int y = 0; y < tile.samplesPerSide; ++y) {
            for (int x = 0; x < tile.samplesPerSide; ++x) {
                const auto* pixel = pixels + 4 * (x + image.width * y);
                tile.elevation_m[std::size_t(y * tile.samplesPerSide + x)] =
                    world::terrariumElevation(pixel[0], pixel[1], pixel[2], pixel[3]);
            }
        }
        if(std::ranges::none_of(tile.elevation_m,world::usableElevation)) return {};
        return tile;
    }

    void updateTitle() {
        const auto setTitle = [&](const std::string& details) {
            const auto caption = std::string(game::title) + " - " + details;
            glfwSetWindowTitle(window.get(), caption.c_str());
        };
        if(trainInspection) {
            setTitle("Train inspection - Esc free camera, C return");
            return;
        }
        if (freeCamera) {
            setTitle("Free camera: Click truck, boat or hangar to switch, WASD/QE move, Shift boost, RMB look, Tab inventory, O orbit, C return");
            return;
        }
        if(scene.truck.driving) {
            const auto title=std::string(scene.truck.spec().name)+" - P start, Q/E shift, Space parking brake, WASD drive, Tab inventory, C free camera";
            setTitle(title);
            return;
        }
        if(scene.boat.aboard) {
            setTitle("Fishing boat - WASD throttle and steer, Tab inventory, C free camera");
            return;
        }
        std::string title = "F: camera stations, O: flow obstacle "
                            + std::string(scene.getWing() ? "off" : "on") + ", L: smoke lines "
                            + std::string(scene.getSmokeLines() ? "off" : "on") + ", X: X-ray "
                            + std::string(scene.getXRay() ? "off" : "on") + ", C: free camera (WASD/QE, Shift, RMB)"
                            + ", drop a .vrm file to change the engineer";
        if (scene.getCharacterModel()) {
            title += ", J: cloth skirt " + std::string(scene.getClothSkirt() ? "off" : "on") + " - "
                     + scene.getAvatarName();
        }
        if (!avatarError.empty()) {
            title += " - " + avatarError;
        }
        setTitle(title);
    }

    void loadPendingAvatar() {
        const auto path = std::exchange(pendingAvatar, {});
        const std::string error = scene.loadAvatar(path);
        if (error.empty()) {
            avatarError.clear();
            uploadCharacter(*scene.getCharacterModel());
        } else {
            avatarError = "could not load " + path.filename().string();
            std::fprintf(stderr, "Engineer avatar %s not loaded: %s\n", path.string().c_str(), error.c_str());
        }
        updateTitle();
    }

    vk::UniqueDeviceMemory allocate(vk::MemoryRequirements requirements, vk::MemoryPropertyFlags flags,
                                    bool preferLocal=false) const {
        return allocateFor(adapter,*device,requirements,flags,preferLocal);
    }

    static vk::UniqueDeviceMemory allocateFor(vk::PhysicalDevice adapter,vk::Device device,
            vk::MemoryRequirements requirements,vk::MemoryPropertyFlags flags,bool preferLocal) {
        const auto memory = adapter.getMemoryProperties();
        // Multi-pass geometry is written once and read by the camera,
        // shadow cascades and each local light. Prefer directly writable
        // VRAM so those reads don't repeatedly cross the PCIe bus.
        if(preferLocal) {
            const auto local=flags | vk::MemoryPropertyFlagBits::eDeviceLocal;
            for(uint32_t i=0;i<memory.memoryTypeCount;++i) {
                if(!(requirements.memoryTypeBits & (1u<<i)) ||
                   (memory.memoryTypes[i].propertyFlags & local)!=local) continue;
                try {
                    return device.allocateMemoryUnique({requirements.size,i});
                } catch(const vk::OutOfDeviceMemoryError&) {
                    // Some adapters only expose a small mapped VRAM heap.
                    // Fall back to the original coherent system heap.
                    requirements.memoryTypeBits &= ~(1u<<i);
                }
            }
        }
        for (uint32_t i = 0; i < memory.memoryTypeCount; ++i) {
            if ((requirements.memoryTypeBits & (1u << i)) && (memory.memoryTypes[i].propertyFlags & flags) == flags) {
                return device.allocateMemoryUnique({requirements.size, i});
            }
        }
        throw std::runtime_error("No suitable Vulkan memory type for the scene");
    }

    vk::UniqueImageView imageView(vk::Image image, vk::Format format, vk::ImageAspectFlagBits aspect) const {
        return device->createImageViewUnique({{}, image, vk::ImageViewType::e2D, format, {}, {aspect, 0, 1, 0, 1}});
    }

    GpuTexture flatImage(vk::Format format,vk::ImageUsageFlags usage,vk::ImageAspectFlagBits aspect,
                         vk::Extent2D size) const {
        GpuTexture result;
        result.image = device->createImageUnique(
            {{}, vk::ImageType::e2D, format, {size.width, size.height, 1}, 1, 1,
             vk::SampleCountFlagBits::e1, vk::ImageTiling::eOptimal, usage});
        result.memory = allocate(device->getImageMemoryRequirements(*result.image),
                                 vk::MemoryPropertyFlagBits::eDeviceLocal);
        device->bindImageMemory(*result.image, *result.memory, 0);
        result.view = imageView(*result.image, format, aspect);
        return result;
    }

    std::pair<vk::UniqueBuffer, vk::UniqueDeviceMemory> hostBuffer(vk::DeviceSize size, vk::BufferUsageFlags usage,
                                                                   const void* contents = nullptr,
                                                                   bool preferLocal=false) const {
        auto buffer = device->createBufferUnique({{}, size, usage});
        auto memory = allocate(device->getBufferMemoryRequirements(*buffer),
                               vk::MemoryPropertyFlagBits::eHostVisible | vk::MemoryPropertyFlagBits::eHostCoherent,
                               preferLocal);
        device->bindBufferMemory(*buffer, *memory, 0);
        if (contents) {
            std::memcpy(device->mapMemory(*memory, 0, size), contents, size);
            device->unmapMemory(*memory);
        }
        return {std::move(buffer), std::move(memory)};
    }

    static size_t routeProcessAvailable() {
        const auto sample=performance::processMemory();
        constexpr auto budget=std::min<std::uint64_t>(performance::processLimitBytes,world::TileMemory::capacity);
        return sample ? budget-std::min(budget,sample->committed) : budget;
    }

    // The uploader owns private, host-coherent Vulkan allocations. It never
    // touches a live buffer, the scene, a command pool or the graphics queue.
    enum class RouteTransfer { district,cell,refresh };
    struct RouteResult {
        RouteTransfer kind;
        RouteBuffer entry;
        bool deferred=false;
    };
    using RouteKey=const route_inspection::Snapshot*;
    struct RouteJob {
        render::UploadTicket allocation;
        std::atomic<bool> claimed=false,complete=false;
        RouteResult result{};
        std::exception_ptr error;
    };
    using UploadPool=route_inspection::ReadyGeometry<RouteKey>;
    std::stop_source uploadStop;
    std::unique_ptr<UploadPool> uploadPool=std::make_unique<UploadPool>();
    void cancelUploads() {
        uploadStop.request_stop();
        uploadPool.reset();
    }

    // Only the scripted recovery check blocks a lane. A real mapped
    // destination stays half written until the device owner cancels it.
    struct UploadProbe {
        std::promise<size_t> mapped;
        bool unmapped=false;
        void pause(size_t bytes,std::stop_token stop) {
            std::mutex mutex;
            std::condition_variable_any wake;
            std::unique_lock lock(mutex);
            mapped.set_value(bytes);
            wake.wait(lock,stop,[]{return false;});
        }
    };
    std::unique_ptr<UploadProbe> probeUpload;
    route_inspection::PreloadWorker retireWorker;
    std::map<RouteKey,std::shared_ptr<RouteJob>> transfers;
    std::vector<Scene::RouteRevision> visibleRoutes;
    std::vector<render::RouteBinding> routeBindings;
    std::vector<uint32_t> castingRouteLayers;
    std::mutex uploadAdmission;
    // One retired district allocation, protected by uploadAdmission.
    // The render thread only offers it after the previous frame's fence.
    RouteBuffer refreshSpare;
    std::chrono::steady_clock::time_point retryRouteUpload{};

    void retireRouteBuffer(RouteBuffer& entry) {
        if(entry.upload.source || entry.memory)
            retireWorker.submit([old=std::move(entry)]() mutable {old.clear();});
        entry={};
    }

    struct UploadRequest {
        RouteTransfer kind;
        Scene::RouteRevision source;
        Vector2 eye;
        std::uint64_t used,limit,host,frameNumber;
        bool live;
        std::shared_ptr<const route_draw::Upload::Slice> previous;
    };
    // Worker access is limited to the allocator and the fenced spare.
    // No command pool, queue, scene or publication table crosses the lane.
    struct RouteWriter {
        vk::PhysicalDevice adapter;
        vk::Device device;
        PFN_vkGetPhysicalDeviceMemoryProperties2KHR readMemory;
        std::mutex& uploadAdmission;
        RouteBuffer& refreshSpare;
        std::stop_token stop;
        UploadProbe* probe=nullptr;

        RouteResult write(const UploadRequest& input,render::UploadTicket allocation) const {
            const auto& [kind,source,eye,used,limit,host,frameNumber,live,previous]=input;
            RouteResult result{kind};
            auto& entry=result.entry;
            entry.allocation=allocation;
            entry.upload.source=source;
            const auto start=std::chrono::steady_clock::now();
            try {
                if(!host || !limit) {
                    std::fprintf(stderr,"[route-deferred] frame=%llu host=%llu device=%llu resident=%d\n",
                        static_cast<unsigned long long>(frameNumber),static_cast<unsigned long long>(host),
                        static_cast<unsigned long long>(limit),int(live));
                    result.deferred=true;
                    return result;
                }
                if(stop.stop_requested()) return result;
                entry.upload.select(eye,routeUnit,previous.get());
                if(stop.stop_requested()) return result;
                const auto bytes=entry.upload.size();
                if(!bytes) return result;
                auto write=[&](bool reused) {
                    auto* dst=static_cast<std::byte*>(device.mapMemory(*entry.memory,0,bytes));
                    try {
                        if(probe) {
                            entry.upload.advance({dst,bytes/2});
                            probe->pause(entry.upload.written,stop);
                        } else if(!stop.stop_requested()) entry.upload.advance({dst,bytes});
                    } catch(...) {
                        device.unmapMemory(*entry.memory);
                        throw;
                    }
                    device.unmapMemory(*entry.memory);
                    if(probe) probe->unmapped=true;
                    if(std::getenv("ENGINE_TEST_ROUTE_TRACE") ||
                       (kind==RouteTransfer::refresh && bytes>=16*1024*1024 && std::getenv("ENGINE_TEST_ROUTE_REFRESH")))
                        std::fprintf(stderr,"[route-upload-worker] kind=%d bytes=%zu ms=%.2f reused=%d\n",int(kind),bytes,
                            std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-start).count(),int(reused));
                };
                if(kind==RouteTransfer::refresh && !source->cell) {
                    std::unique_lock lock(uploadAdmission);
                    // The driver can pad an allocation. Only the buffer's
                    // original byte count is addressable by draw commands.
                    if(refreshSpare.buffer && refreshSpare.upload.source==source && bytes<=refreshSpare.capacity) {
                        entry.buffer=std::move(refreshSpare.buffer);
                        entry.memory=std::move(refreshSpare.memory);
                        entry.allocated=refreshSpare.allocated;
                        entry.capacity=refreshSpare.capacity;
                        refreshSpare.clear();
                        lock.unlock();
                        write(true);
                        return result;
                    }
                    if(refreshSpare.upload.source==source) refreshSpare.clear();
                }
                const auto create=[&](size_t capacity) {
                    return device.createBufferUnique({{},capacity,vk::BufferUsageFlagBits::eVertexBuffer |
                                                                vk::BufferUsageFlagBits::eIndexBuffer});
                };
                // Only admission and allocation are serialized. Selection,
                // copying and mapping private allocations run in parallel.
                std::unique_lock admission(uploadAdmission);
                auto currentUsed=used,currentLimit=limit;
                if(readMemory) {
                    VkPhysicalDeviceMemoryBudgetPropertiesEXT budget{VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_MEMORY_BUDGET_PROPERTIES_EXT};
                    VkPhysicalDeviceMemoryProperties2 info{VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_MEMORY_PROPERTIES_2,&budget};
                    readMemory(adapter,&info);
                    std::uint64_t reserved=0,available=0;
                    for(uint32_t i=0;i<info.memoryProperties.memoryHeapCount;++i)
                        if(info.memoryProperties.memoryHeaps[i].flags & VK_MEMORY_HEAP_DEVICE_LOCAL_BIT) {
                            reserved+=budget.heapUsage[i];
                            available+=budget.heapBudget[i];
                        }
                    currentUsed=std::max(currentUsed,reserved);
                    currentLimit=std::min(currentLimit,available);
                }
                if(stop.stop_requested()) return result;
                const auto available=std::min<std::uint64_t>(host,routeProcessAvailable());
                const auto reserve=[&](size_t capacity) {
                    auto buffer=create(capacity);
                    const auto req=device.getBufferMemoryRequirements(*buffer);
                    if(!route_draw::canUpload(req.size,available,currentUsed,currentLimit)) return false;
                    auto memory=allocateFor(adapter,device,req,vk::MemoryPropertyFlagBits::eHostVisible |
                                             vk::MemoryPropertyFlagBits::eHostCoherent,true);
                    device.bindBufferMemory(*buffer,*memory,0);
                    entry.memory=std::move(memory);
                    entry.buffer=std::move(buffer);
                    entry.allocated=req.size;
                    entry.capacity=capacity;
                    return true;
                };
                // Only district refreshes can donate a spare. Optional slack
                // must never displace an otherwise affordable exact upload.
                if(kind==RouteTransfer::refresh && !source->cell) {
                    const auto capacity=route_draw::refreshCapacity(bytes,entry.upload.sourceBytes());
                    if(capacity>bytes) {
                        try { reserve(capacity); }
                        catch(const vk::OutOfDeviceMemoryError&) {}
                        catch(const vk::OutOfHostMemoryError&) {}
                    }
                }
                if(!entry.buffer && !reserve(bytes)) {
                    refreshSpare.clear();
                    result.deferred=true;
                    return result;
                }
                admission.unlock();
                write(false);
            } catch(const vk::OutOfDeviceMemoryError&) {result.deferred=true;}
              catch(const vk::OutOfHostMemoryError&) {result.deferred=true;}
              catch(const std::bad_alloc&) {result.deferred=true;}
            return result;
        }
    };

    [[noreturn]] void simulateUploadLoss() {
        // Use the live scheduler and allocator even when streaming has
        // not produced its first map tile yet. Never publish this fixture.
        auto tile=std::make_shared<route_inspection::Snapshot>();
        tile->drawing.vertices.resize(3);
        tile->drawing.vertices[1].position.x=1;
        tile->drawing.vertices[2].position.y=1;
        tile->drawing.indices={0,1,2};
        const auto allocation=routeAllocations.request(scene.routeOriginRevision());
        const UploadRequest request{RouteTransfer::cell,tile,{},localUsed,readMemory?localBudget:UINT64_MAX,
                                    routeProcessAvailable(),presentedFrames,false,{}};
        probeUpload=std::make_unique<UploadProbe>();
        const RouteWriter writer{adapter,*device,readMemory,uploadAdmission,refreshSpare,
                                 uploadStop.get_token(),probeUpload.get()};
        auto mapped=probeUpload->mapped.get_future();
        uploadPool->replace([](RouteKey){return world::routes::RoutePriority{0,0};},
            {{tile.get(),[writer,request,allocation] {
                try {
                    const auto result=writer.write(request,allocation);
                    if(!result.entry.upload.written) writer.probe->mapped.set_value(0);
                } catch(...) {writer.probe->mapped.set_exception(std::current_exception());}
            }}});
        if(mapped.wait_for(std::chrono::seconds(10))!=std::future_status::ready)
            throw std::runtime_error("Recovery upload timed out");
        const auto bytes=mapped.get();
        if(!bytes) throw std::runtime_error("Recovery upload could not map a destination");
        std::fprintf(stderr,"[recovery-upload] mapped device=%llu bytes=%zu frame=%llu tick=%llu\n",
            static_cast<unsigned long long>(deviceGeneration),bytes,
            static_cast<unsigned long long>(presentedFrames+1),static_cast<unsigned long long>(scene.truck.engineSteps));
        throw vk::DeviceLostError(uploadFault);
    }

    // Poll only after the previous submission fence. Never wait for the
    // uploaders. Replace unclaimed work using the latest camera position.
    void updateRouteBuffers() {
        using namespace std::chrono;
        const auto origin=scene.routeOriginRevision();
        const auto* active=scene.publishedRoutes();
        const auto& resident=scene.residentRoutes();
        const auto candidate=scene.routeCandidate();
        // GPU admission, prioritization and retirement always follow the
        // actual camera, including when the CPU has a distant destination.
        const Vector2 eye{rayEye.x,rayEye.y};
        const auto inRange=[&](const auto& source) {
            return !planetMode && route_draw::inRenderRange(*source,rayEye,rayForward,cameraFar,routeUnit);
        };
        const auto farFrom=[](Vector2 a,Vector2 b,float metres) {
            return std::hypot(a.x-b.x,a.y-b.y)>=metres*routeUnit;
        };
        if(farFrom(eye,routeEye,16)) routeEye=eye;
        const bool keepSpare=active && !active->cell && !routeFrames.enabled() &&
            (!readMemory || localUsed<localBudget-localBudget/5);
        if(std::unique_lock lock(uploadAdmission,std::try_to_lock);lock && refreshSpare.buffer &&
           (!keepSpare || refreshSpare.upload.source.get()!=active || !inRange(refreshSpare.upload.source)))
            retireRouteBuffer(refreshSpare);
        const auto retire=[&] {
            for(auto it=routeBuffers.begin();it!=routeBuffers.end();) {
                if(it->second.allocation.current(deviceGeneration,origin) &&
                   std::ranges::find(resident,it->second.upload.source)!=resident.end()) {++it;continue;}
                retireRouteBuffer(it->second);
                it=routeBuffers.erase(it);
            }
        };
        retire();
        if(active && pendingRoutes.allocation.current(deviceGeneration,origin) && pendingRoutes.upload.ready().get()==active) {
            routeBuffers.emplace(active,std::move(pendingRoutes));
            pendingRoutes={};
        }
        if(active!=lastRoute) {
            lastRoute=active;
            std::fprintf(stderr,"[route-publication] frame %llu bytes %zu faces %zu radius %.0f resident %zu\n",
                static_cast<unsigned long long>(presentedFrames),routeBuffers.contains(active)?routeBuffers.at(active).upload.size():0,
                routeBuffers.contains(active)?routeBuffers.at(active).upload.indexCount()/3:0,active?active->radius:0.,routeBuffers.size());
        }
        if(pendingRoutes.upload.source && (pendingRoutes.upload.source!=candidate ||
           !pendingRoutes.allocation.current(deviceGeneration,origin) || !inRange(candidate) ||
           farFrom(eye,pendingRoutes.upload.slice->centre,250))) retireRouteBuffer(pendingRoutes);
        // Consume independent completions in any order. Only the render
        // thread can publish wheel support, coverage or an updated buffer.
        for(auto it=transfers.begin();it!=transfers.end();) {
            auto& ticket=*it->second;
            if(!ticket.complete.load()) {++it;continue;}
            if(ticket.error) std::rethrow_exception(ticket.error);
            auto done=std::move(ticket.result);
            it=transfers.erase(it);
            auto& entry=done.entry;
            const auto& source=entry.upload.source;
            const auto prior=routeBuffers.find(source.get());
            const auto live=prior==routeBuffers.end() ? render::Resource<render::MeshId>{} :
                                                       prior->second.allocation.destination;
            const bool wanted=inRange(source) && (done.kind!=RouteTransfer::district || source==candidate);
            if(!entry.allocation.canPublish(deviceGeneration,origin,live,wanted,!done.deferred && entry.upload.ready())) {
                const bool retry=done.deferred && entry.allocation.canPublish(deviceGeneration,origin,live,wanted,true);
                retireRouteBuffer(entry);
                if(!retry) continue;
                if(done.kind==RouteTransfer::district && routeFrames.enabled() && routeFrames.pressureDeferrals<2)
                    ++routeFrames.pressureDeferrals;
                scene.routeUploadStatus(0,true);
                retryRouteUpload=steady_clock::now()+milliseconds(200);
                continue;
            }
            if(!farFrom(entry.upload.slice->centre,eye,250)) {
                if(done.kind==RouteTransfer::district && source==candidate && !pendingRoutes.upload.source) {
                    pendingRoutes=std::move(entry);
                } else if(done.kind==RouteTransfer::refresh) {
                    auto found=routeBuffers.find(source.get());
                    if(found!=routeBuffers.end()) {
                        std::swap(found->second,entry);
                        if(keepSpare && source.get()==active && entry.buffer) {
                            std::unique_lock lock(uploadAdmission,std::try_to_lock);
                            if(lock && !refreshSpare.buffer) std::swap(refreshSpare,entry);
                        }
                    }
                } else if(done.kind==RouteTransfer::cell && entry.buffer) {
                    scene.installRouteCell(source);
                    if(std::ranges::find(resident,source)!=resident.end()) {
                        if(std::getenv("ENGINE_TEST_ROUTE_TRACE"))
                            std::fprintf(stderr,"[cell-upload] %.0f %.0f bytes=%zu frame=%llu\n",
                                source->centre.x,source->centre.y,entry.upload.size(),static_cast<unsigned long long>(presentedFrames));
                        const auto* key=source.get();
                        routeBuffers.emplace(key,std::move(entry));
                        retire();
                    }
                }
            }
            retireRouteBuffer(entry);
        }
        const bool paused=steady_clock::now()<retryRouteUpload;
        scene.routeUploadStatus(pendingRoutes.allocated,paused);
        std::map<RouteKey,world::routes::RoutePriority> ranks;
        std::map<RouteKey,std::function<void()>> jobs;
        const bool inspectUploads=routeView==route_inspection::View::uploads;
        std::vector<RouteKey> eligible;
        const double ex=eye.x/routeUnit,ey=eye.y/routeUnit;
        const auto enqueue=[&](RouteTransfer kind,const Scene::RouteRevision& item) {
            const auto* key=item.get();
            const auto r=item->radius;
            const double d=item->cell?world::routes::tileDistance(ex,ey,item->centre.x-r,item->centre.y-r,2*r):
                std::pow(std::max(0.,std::hypot(ex-item->centre.x,ey-item->centre.y)-r),2.);
            if(!inRange(item)) return;
            if(inspectUploads) eligible.push_back(key);
            if(paused) return;
            if(auto old=transfers.find(key);old!=transfers.end() && old->second->claimed.load()) return;
            const world::routes::DispatchView view{{ex,ey},{rayForward.x,rayForward.y},
                1./std::hypot(1.,std::tan(halfFov)*std::hypot(1.f,rayAspect))};
            ranks.emplace(key,world::routes::RoutePriority{d,int(kind)}.inView(
                view.visible(item->centre,item->cell ? 1.414214*r : r)));
            auto& slot=transfers[key];
            if(!slot) {
                slot=std::make_shared<RouteJob>();
                const auto previous=kind==RouteTransfer::refresh ?
                    routeBuffers.at(key).allocation.destination : render::Resource<render::MeshId>{};
                slot->allocation=routeAllocations.request(origin,previous);
            }
            UploadRequest input{kind,item,routeEye,localUsed,readMemory?localBudget:UINT64_MAX,
                                UINT64_MAX,presentedFrames,active!=nullptr};
            if(kind==RouteTransfer::refresh) input.previous=routeBuffers.at(key).upload.slice;
            if(kind==RouteTransfer::district && routeFrames.enabled()) {
                input.host=routeProcessAvailable();
                routeFrames.constrain(input.host,input.limit);
            }
            const RouteWriter writer{adapter,*device,readMemory,uploadAdmission,refreshSpare,uploadStop.get_token()};
            jobs.emplace(key,[writer,ticket=slot,input=std::move(input)]{
                if(ticket->claimed.exchange(true)) return;
                try {ticket->result=writer.write(input,ticket->allocation);}
                catch(...) {ticket->error=std::current_exception();}
                ticket->complete.store(true);
            });
        };
        // A missing GPU slice does not evict the CPU mesh. Build the draw
        // and coverage lists together, excluding all nonresident GPU slots.
        visibleRoutes.clear();
        bool covered=false;
        for(const auto& item:resident) {
            if(covered || !inRange(item) || visibleRoutes.size()>=routeSlots) {
                if(auto old=routeBuffers.find(item.get());old!=routeBuffers.end()) {
                    retireRouteBuffer(old->second);
                    routeBuffers.erase(old);
                }
                continue;
            }
            auto& entry=routeBuffers[item.get()];
            const double distance=std::hypot(item->centre.x*routeUnit-routeEye.x,item->centre.y*routeUnit-routeEye.y);
            const double extent=item->radius*routeUnit;
            const double reach=route_draw::Upload::radius*routeUnit;
            if(entry.buffer) visibleRoutes.push_back(item);
            const auto& slice=entry.upload.slice;
            const bool stale=!slice || farFrom(slice->centre,routeEye,16);
            covered=entry.buffer && !stale && item->parameters==scene.routeParameters() && distance+reach<=extent;
            if(!stale) continue;
            if(slice && item->cell && distance+extent*1.415<=reach &&
               std::hypot(item->centre.x*routeUnit-slice->centre.x,item->centre.y*routeUnit-slice->centre.y)+extent*1.415<=reach)
                continue;
            enqueue(RouteTransfer::refresh,item);
        }
        if(candidate && candidate->product && !routeBuffers.contains(candidate.get()) && !pendingRoutes.upload.ready() &&
           std::ranges::find(resident,candidate)==resident.end())
            enqueue(RouteTransfer::district,candidate);
        if(!covered && visibleRoutes.size()+1<routeSlots)
            for(const auto& cell:scene.eligibleRouteCells(route_draw::Upload::radius))
                enqueue(RouteTransfer::cell,cell);
        if(!jobs.empty() || !transfers.empty()) {
            uploadPool->replace([ranks=std::move(ranks)](RouteKey key)->std::optional<world::routes::RoutePriority>{
                if(auto i=ranks.find(key);i!=ranks.end()) return i->second;
                return {};
            },std::move(jobs));
            std::erase_if(transfers,[&](const auto& pair) {
                return !pair.second->claimed.load() && pair.second.use_count()==1;
            });
        }
        if(inspectUploads) {
            for(const auto& item:visibleRoutes)
                route_draw::markUploaded(inspection,routeBuffers.at(item.get()).upload);
            route_draw::markUploaded(inspection,pendingRoutes.upload);
            for(auto source:eligible) {
                const auto found=transfers.find(source);
                route_draw::markTransfer(inspection,*source,found!=transfers.end() && found->second->claimed.load());
            }
        }
    }

    // An sRGB texture with its mip chain blitted on the GPU when the format allows it.
    GpuTexture uploadTexture(uint32_t width, uint32_t height, const void* rgba,
                             render::SkyImage* snapshot=nullptr) const {
        waitPresent();
        constexpr auto format = vk::Format::eR8G8B8A8Srgb;
        const auto features = adapter.getFormatProperties(format).optimalTilingFeatures;
        const auto blitting = vk::FormatFeatureFlagBits::eBlitSrc | vk::FormatFeatureFlagBits::eBlitDst
                              | vk::FormatFeatureFlagBits::eSampledImageFilterLinear;
        const uint32_t levels = (features & blitting) == blitting
                                    ? 1 + uint32_t(std::floor(std::log2(double(std::max(width, height))))) : 1;
        if(snapshot) snapshot->assign(width,height,levels,rgba);
        const vk::DeviceSize bytes = vk::DeviceSize(width) * height * 4;
        const auto [staging, stagingMemory] = hostBuffer(bytes, vk::BufferUsageFlagBits::eTransferSrc, rgba);
        GpuTexture texture;
        texture.image = device->createImageUnique(
            {{}, vk::ImageType::e2D, format, {width, height, 1}, levels, 1, vk::SampleCountFlagBits::e1,
             vk::ImageTiling::eOptimal,
             vk::ImageUsageFlagBits::eTransferDst | vk::ImageUsageFlagBits::eTransferSrc | vk::ImageUsageFlagBits::eSampled});
        texture.memory = allocate(device->getImageMemoryRequirements(*texture.image), vk::MemoryPropertyFlagBits::eDeviceLocal);
        device->bindImageMemory(*texture.image, *texture.memory, 0);

        auto commands = device->allocateCommandBuffersUnique({*commandPool, vk::CommandBufferLevel::ePrimary, 1});
        const auto& upload = *commands.front();
        upload.begin({vk::CommandBufferUsageFlagBits::eOneTimeSubmit});
        render::recordMipUpload(upload,*staging,*texture.image,width,height,levels);
        upload.end();
        queue.submit(vk::SubmitInfo(0, nullptr, nullptr, 1, &upload));
        queue.waitIdle();
        texture.view = device->createImageViewUnique(
            {{}, *texture.image, vk::ImageViewType::e2D, format, {}, {vk::ImageAspectFlagBits::eColor, 0, levels, 0, 1}});
        return texture;
    }

    // Grows the host-visible vertex buffer when a frame's meshes outgrow it; only between frames.
    void ensureVertexCapacity(vk::DeviceSize bytes) {
        if (bytes <= vertexCapacity && vertexBuffer) {
            return;
        }
        queue.waitIdle();
        if(vertexMapped) device->unmapMemory(*vertexMemory);
        vertexMapped=nullptr;
        vertexBegin=vertexEnd=0;
        vertexBuffer.reset();
        vertexMemory.reset();
        vertexCapacity = std::max(bytes + bytes / 2, vk::DeviceSize(400'000 * sizeof(SceneVertex)));
        std::tie(vertexBuffer, vertexMemory) = hostBuffer(vertexCapacity,
            vk::BufferUsageFlagBits::eVertexBuffer|vk::BufferUsageFlagBits::eIndexBuffer,nullptr,true);
        vertexMapped=static_cast<std::byte*>(device->mapMemory(*vertexMemory,0,vertexCapacity));
    }

    void createBlurLayout() {
        // The depth must be sampled; the propeller's sum is blended, and 32-bit floats keep 256 small weighted
        // additions accurate.
        const auto supports = [&](vk::Format format, vk::FormatFeatureFlags needed) {
            return (adapter.getFormatProperties(format).optimalTilingFeatures & needed) == needed;
        };
        if (supports(vk::Format::eD32Sfloat,
                     vk::FormatFeatureFlagBits::eDepthStencilAttachment | vk::FormatFeatureFlagBits::eSampledImage)) {
            depthFormat = vk::Format::eD32Sfloat;
            partition=scene_depth::floating;
        } else if (supports(vk::Format::eX8D24UnormPack32,
                            vk::FormatFeatureFlagBits::eDepthStencilAttachment | vk::FormatFeatureFlagBits::eSampledImage)) {
            depthFormat = vk::Format::eX8D24UnormPack32;
        }
        if (supports(vk::Format::eR32G32B32A32Sfloat, vk::FormatFeatureFlagBits::eColorAttachmentBlend
                                                          | vk::FormatFeatureFlagBits::eSampledImage)) {
            propellerSumFormat = vk::Format::eR32G32B32A32Sfloat;
        }

        const auto sampled = [](uint32_t binding) {
            return vk::DescriptorSetLayoutBinding(binding, vk::DescriptorType::eCombinedImageSampler, 1,
                                                  vk::ShaderStageFlagBits::eFragment);
        };
        const std::array blurBindings{sampled(0), sampled(1), sampled(2), sampled(3), sampled(4)};
        blurSetLayout = device->createDescriptorSetLayoutUnique({{}, uint32_t(blurBindings.size()), blurBindings.data()});
        const vk::PushConstantRange camera(vk::ShaderStageFlagBits::eVertex | vk::ShaderStageFlagBits::eFragment,
                                           0, sizeof(CameraPush));
        const std::array glassLayouts{*lightingSetLayout, *blurSetLayout};
        glassPipelineLayout = device->createPipelineLayoutUnique(
            {{}, uint32_t(glassLayouts.size()), glassLayouts.data(), 1, &camera});

        const std::array propellerBindings{
            vk::DescriptorSetLayoutBinding(0, vk::DescriptorType::eStorageBuffer, 1, vk::ShaderStageFlagBits::eVertex),
            sampled(1), sampled(2), sampled(3)};
        propellerSetLayout = device->createDescriptorSetLayoutUnique(
            {{}, uint32_t(propellerBindings.size()), propellerBindings.data()});
        const vk::PushConstantRange shot(vk::ShaderStageFlagBits::eVertex | vk::ShaderStageFlagBits::eFragment, 0,
                                         sizeof(PropellerPush));
        const std::array propellerLayouts{*propellerSetLayout, *lightingSetLayout};
        propellerPipelineLayout = device->createPipelineLayoutUnique(
            {{}, uint32_t(propellerLayouts.size()), propellerLayouts.data(), 1, &shot});

        blurSampler = device->createSamplerUnique(
            {{}, vk::Filter::eNearest, vk::Filter::eNearest, vk::SamplerMipmapMode::eNearest,
             vk::SamplerAddressMode::eClampToEdge, vk::SamplerAddressMode::eClampToEdge,
             vk::SamplerAddressMode::eClampToEdge, 0, VK_FALSE, 1, VK_FALSE, vk::CompareOp::eAlways, 0, 0});
        const std::array poolSizes{vk::DescriptorPoolSize(vk::DescriptorType::eCombinedImageSampler, 8),
                                   vk::DescriptorPoolSize(vk::DescriptorType::eStorageBuffer, 1)};
        blurPool = device->createDescriptorPoolUnique({{}, 2, uint32_t(poolSizes.size()), poolSizes.data()});
        const std::array setLayouts{*blurSetLayout, *propellerSetLayout};
        const auto sets = device->allocateDescriptorSets({*blurPool, uint32_t(setLayouts.size()), setLayouts.data()});
        blurSet = sets[0];
        propellerSet = sets[1];
        ensureMomentCapacity((shutter::maxRotorSamples + shutter::internalSamples * 64) * sizeof(PropellerMoment));
    }

    void createAtmosphereBlurLayout() {
        // The post-process pass already owns the scene textures at set 0. Put
        // the solar and atmosphere data at set 1 for both sky and landscape.
        const vk::PushConstantRange push(vk::ShaderStageFlagBits::eFragment, 0, sizeof(BlurPush));
        const std::array layouts{*blurSetLayout, *lightingSetLayout};
        blurPipelineLayout = device->createPipelineLayoutUnique(
            {{}, uint32_t(layouts.size()), layouts.data(), 1, &push});
    }

    // The moments' storage grows with the moving parts (every part's transform at every sub-frame).
    void ensureMomentCapacity(vk::DeviceSize bytes) {
        if (bytes <= momentCapacity && momentBuffer) {
            return;
        }
        queue.waitIdle();
        momentBuffer.reset();
        momentMemory.reset();
        momentCapacity = std::max(bytes + bytes / 4, momentCapacity);
        std::tie(momentBuffer, momentMemory) = hostBuffer(momentCapacity, vk::BufferUsageFlagBits::eStorageBuffer);
        const vk::DescriptorBufferInfo momentInfo(*momentBuffer, 0, VK_WHOLE_SIZE);
        const vk::WriteDescriptorSet write(propellerSet, 0, 0, 1, vk::DescriptorType::eStorageBuffer, nullptr, &momentInfo);
        device->updateDescriptorSets(write, {});
    }

    // The descriptor layout, pipeline layout and sampler every avatar's materials share.
    void createCharacterLayout() {
        const std::array<vk::DescriptorSetLayoutBinding, 3> bindings{
            vk::DescriptorSetLayoutBinding(0, vk::DescriptorType::eCombinedImageSampler, 1, vk::ShaderStageFlagBits::eFragment),
            vk::DescriptorSetLayoutBinding(1, vk::DescriptorType::eCombinedImageSampler, 1, vk::ShaderStageFlagBits::eFragment),
            vk::DescriptorSetLayoutBinding(2, vk::DescriptorType::eCombinedImageSampler, 1, vk::ShaderStageFlagBits::eFragment)};
        characterSetLayout = device->createDescriptorSetLayoutUnique({{}, uint32_t(bindings.size()), bindings.data()});
        const vk::PushConstantRange push(vk::ShaderStageFlagBits::eVertex | vk::ShaderStageFlagBits::eFragment, 0,
                                         sizeof(CharacterPush));
        const std::array characterLayouts{*characterSetLayout, *lightingSetLayout};
        characterPipelineLayout = device->createPipelineLayoutUnique(
            {{}, uint32_t(characterLayouts.size()), characterLayouts.data(), 1, &push});
        characterSampler = device->createSamplerUnique(
            {{}, vk::Filter::eLinear, vk::Filter::eLinear, vk::SamplerMipmapMode::eLinear, vk::SamplerAddressMode::eRepeat,
             vk::SamplerAddressMode::eRepeat, vk::SamplerAddressMode::eRepeat, 0, VK_FALSE, 1, VK_FALSE,
             vk::CompareOp::eAlways, 0, VK_LOD_CLAMP_NONE});
    }

    // The worker writes only its own coherent transfer buffer. No device,
    // descriptor or command pool access, and no references into the scene.
    void startPlantBake(float up) {
        bakeGeneration=scene.worldClock().generation();
        nextBake=BakeClock::now()+PlantAtlas::interval;
        bakingObjects=scene.cardSources();
        plantBake=std::async(std::launch::async,[dst=plantMapped,up,objects=bakingObjects] {
            const auto atlas=Scene::foliageAtlas(Scene::sceneryModels(),up,objects);
            std::memcpy(dst,atlas.pixels.data(),atlas.pixels.size()*sizeof(Scene::CardPixel));
            return atlas.lightUp;
        });
    }

    void createPlantImages() {
        constexpr auto bytes=PlantAtlas::layerPixels*PlantAtlas::layers*sizeof(Scene::CardPixel);
        std::tie(plantStaging,plantStagingMemory)=hostBuffer(bytes,vk::BufferUsageFlagBits::eTransferSrc);
        plantMapped=device->mapMemory(*plantStagingMemory,0,bytes);
        const auto sky=world::skyAt(scene.getGlobalLocation(),scene.worldClock().now());
        startPlantBake(PlantAtlas::elevation(sky_light::evaluate(sky,0).direction));
        constexpr auto format=vk::Format::eR8G8B8A8Unorm;
        for(auto& image:plantImages) {
            image.image=device->createImageUnique({{},vk::ImageType::e2D,format,
                {PlantAtlas::planes*PlantAtlas::side,PlantAtlas::side,1},PlantAtlas::levels,PlantAtlas::layers,
                vk::SampleCountFlagBits::e1,vk::ImageTiling::eOptimal,
                vk::ImageUsageFlagBits::eTransferDst|vk::ImageUsageFlagBits::eSampled});
            image.memory=allocate(device->getImageMemoryRequirements(*image.image),vk::MemoryPropertyFlagBits::eDeviceLocal);
            device->bindImageMemory(*image.image,*image.memory,0);
            image.view=device->createImageViewUnique({{},*image.image,vk::ImageViewType::e2DArray,format,{},
                {vk::ImageAspectFlagBits::eColor,0,PlantAtlas::levels,0,PlantAtlas::layers}});
        }
    }

    render::TextureUpload plantLayers(int bank,uint32_t first,uint32_t count) const {
        return {*plantStaging,*plantImages[bank].image,{PlantAtlas::side,PlantAtlas::side},
                first,count,PlantAtlas::levels,PlantAtlas::planes,
                vk::DeviceSize(first)*PlantAtlas::layerPixels*sizeof(Scene::CardPixel),sizeof(Scene::CardPixel)};
    }

    // Called after the previous submission fence. Keep the old image bound
    // until the last slice has landed. No queue drain for periodic updates.
    void refreshPlants() try {
        if(BakeClock::now()<retryPlants) return;
        // A manual jump can change the light source without changing its
        // elevation. Never publish an obsolete bake, even mid-upload. Wait
        // asynchronously for the staging writer and coalesce further jumps.
        if(bakeGeneration!=scene.worldClock().generation() || bakingObjects!=scene.cardSources()) {
            if(plantBake.valid()) {
                if(plantBake.wait_for(std::chrono::seconds(0))!=std::future_status::ready) return;
                plantBake.get();
            }
            nextPlantLayer=-1;
            const auto light=planetMode ? sky_light::evaluate(scene.sky(),0).direction
                                        : scene.getLighting().lightDirection;
            startPlantBake(PlantAtlas::elevation(light));
            return;
        }
        if(nextPlantLayer==PlantAtlas::layers) {
            activePlants^=1;
            if(shadowProbe) ++shadowProbe->alpha;
            plantUp=pendingUp;
            nextPlantLayer=-1;
            const vk::DescriptorImageInfo info(*characterSampler,*plantImages[activePlants].view,
                                                vk::ImageLayout::eShaderReadOnlyOptimal);
            device->updateDescriptorSets(vk::WriteDescriptorSet(lightingSet,3,0,1,
                vk::DescriptorType::eCombinedImageSampler,&info),{});
        }
        if(nextPlantLayer>=0) return;
        if(plantBake.valid()) {
            if(plantBake.wait_for(std::chrono::seconds(0))==std::future_status::ready) {
                pendingUp=plantBake.get();
                nextPlantLayer=0;
            }
            return;
        }
        const float up=PlantAtlas::elevation(scene.getLighting().lightDirection);
        // A teleport or a switch from Sun to Moon can change elevation
        // much faster than the regular five-minute refresh.
        if(!planetMode && (BakeClock::now()>=nextBake || std::abs(plantUp-up)>.055f)) startPlantBake(up);
    } catch(const std::exception& e) {
        // Never switch descriptors to a failed or partially written atlas.
        nextPlantLayer=-1;
        nextBake=retryPlants=BakeClock::now()+std::chrono::seconds(5);
        std::fprintf(stderr,"[plants] Keeping previous atlas: %s\n",e.what());
    }

    // Shared scenery meshes and textures, including the shadow-only tree silhouette.
    void createWorldAssets() {
        createPlantImages();
        Scene::IndexedScenery geometry;
        const auto models=Scene::sceneryModels();
        for (std::size_t i=0;i<models.size();++i) {
            modelStarts[i]=uint32_t(geometry.indices.size());
            modelSizes[i]=uint32_t(models[i].size());
            geometry.append(models[i]);
        }
        const auto& cars=Scene::trafficCarModels();
        const auto append=[&](const auto& mesh) {
            const DrawRange range{uint32_t(geometry.indices.size()),uint32_t(mesh.size())};
            geometry.append(mesh);
            return range;
        };
        for(size_t i=0;i<cars.size();++i)
            carGeometry[i]={append(cars[i].body),append(cars[i].wheel)};
        crownIndices=uint32_t(geometry.indices.size());
        for(uint32_t i=0;i<4*crownGroup;i+=4)
            geometry.indices.insert(geometry.indices.end(),{i,i+1,i+2,i,i+2,i+3});
        std::vector<Scene::Leaf> blades;
        for(int i=0;i<foliage::assets;++i) {
            const auto layout=Scene::leafLayout(i);
            crowns[i].bladeOffset=blades.size()*sizeof(Scene::Leaf);
            crowns[i].blades=uint32_t(layout.size());
            blades.insert(blades.end(),layout.begin(),layout.end());
        }
        std::tie(bladeBuffer,bladeMemory)=hostBuffer(blades.size()*sizeof(Scene::Leaf),
            vk::BufferUsageFlagBits::eVertexBuffer,blades.data(),true);
        std::tie(modelBuffer,modelMemory)=hostBuffer(geometry.vertices.size()*sizeof(SceneVertex),
            vk::BufferUsageFlagBits::eVertexBuffer,geometry.vertices.data(),true);
        std::tie(modelIndexBuffer,modelIndexMemory)=hostBuffer(geometry.indices.size()*sizeof(uint32_t),
            vk::BufferUsageFlagBits::eIndexBuffer,geometry.indices.data(),true);

        if(reference && std::getenv("ENGINE_TEST_CAPTURE_GLOBE"))
            globeSnapshot=std::make_unique<render::GlobeCapture>();
        const auto loadSky=[&](const char* name) {
            const auto path=(paths::resources() / "assets/sky")/name;
            std::ifstream input(path, std::ios::binary);
            const std::vector<unsigned char> bytes(std::istreambuf_iterator<char>{input}, {});
            auto image = media::decodeImage(bytes);
            if (!image.pixels) throw std::runtime_error("Cannot load sky texture: "+path.string());
            return uploadTexture(image.width,image.height,image.pixels.get(),
                                 globeSnapshot ? &globeSnapshot->moon : nullptr);
        };
        moonTexture=loadSky("lroc_color_2k.jpg");
        const auto starMap=starBake.get();
        starsTexture=uploadTexture(starMap.width,starMap.height,starMap.pixels.data(),
                                   globeSnapshot ? &globeSnapshot->stars : nullptr);
    }

    void createLighting() {
        createWorldAssets();
        std::tie(lightingBuffer, lightingMemory) = hostBuffer(sizeof(LightingUniform), vk::BufferUsageFlagBits::eUniformBuffer);
        using Usage = vk::ImageUsageFlagBits;
        using Layout = vk::ImageLayout;
        using Stage = vk::PipelineStageFlagBits;
        using Access = vk::AccessFlagBits;
        shadowMap.image = device->createImageUnique(
            {{}, vk::ImageType::e2D, depthFormat, {shadowMapSize, sun_shadow::atlasHeight, 1}, 1, 1, vk::SampleCountFlagBits::e1,
             vk::ImageTiling::eOptimal, Usage::eDepthStencilAttachment | Usage::eSampled |
             (shadowProbe && !referenceTiming ? vk::ImageUsageFlags(Usage::eTransferSrc) : vk::ImageUsageFlags{})});
        shadowMap.memory = allocate(device->getImageMemoryRequirements(*shadowMap.image), vk::MemoryPropertyFlagBits::eDeviceLocal);
        device->bindImageMemory(*shadowMap.image, *shadowMap.memory, 0);
        shadowMap.view = imageView(*shadowMap.image, depthFormat, vk::ImageAspectFlagBits::eDepth);
        const bool linear = bool(adapter.getFormatProperties(depthFormat).optimalTilingFeatures
                                 & vk::FormatFeatureFlagBits::eSampledImageFilterLinear);
        const auto filter = linear ? vk::Filter::eLinear : vk::Filter::eNearest;
        shadowSampler = device->createSamplerUnique(
            {{}, filter, filter, vk::SamplerMipmapMode::eNearest, vk::SamplerAddressMode::eClampToEdge,
             vk::SamplerAddressMode::eClampToEdge, vk::SamplerAddressMode::eClampToEdge, 0, VK_FALSE, 1, VK_TRUE,
             vk::CompareOp::eLessOrEqual, 0, 0, vk::BorderColor::eFloatOpaqueWhite});

        const vk::AttachmentDescription depth({}, depthFormat, vk::SampleCountFlagBits::e1, vk::AttachmentLoadOp::eClear,
                                              vk::AttachmentStoreOp::eStore, vk::AttachmentLoadOp::eDontCare,
                                              vk::AttachmentStoreOp::eDontCare, Layout::eUndefined,
                                              Layout::eDepthStencilReadOnlyOptimal);
        const vk::AttachmentReference depthRef(0, Layout::eDepthStencilAttachmentOptimal);
        const vk::SubpassDescription subpass({}, vk::PipelineBindPoint::eGraphics, 0, nullptr, 0, nullptr, nullptr, &depthRef);
        const std::array dependencies{
            vk::SubpassDependency(VK_SUBPASS_EXTERNAL, 0, Stage::eFragmentShader,
                                  Stage::eEarlyFragmentTests | Stage::eLateFragmentTests, {},
                                  Access::eDepthStencilAttachmentRead | Access::eDepthStencilAttachmentWrite),
            vk::SubpassDependency(0, VK_SUBPASS_EXTERNAL, Stage::eEarlyFragmentTests | Stage::eLateFragmentTests, Stage::eFragmentShader,
                                  Access::eDepthStencilAttachmentWrite, Access::eShaderRead)};
        shadowRenderPass = device->createRenderPassUnique(
            {{}, 1, &depth, 1, &subpass, uint32_t(dependencies.size()), dependencies.data()});
        if(testReuse) {
            auto preserve=depth;
            preserve.loadOp=vk::AttachmentLoadOp::eLoad;
            preserve.initialLayout=Layout::eDepthStencilReadOnlyOptimal;
            shadowPreservePass=device->createRenderPassUnique(
                {{},1,&preserve,1,&subpass,uint32_t(dependencies.size()),dependencies.data()});
        }
        shadowFramebuffer = device->createFramebufferUnique(
            {{}, *shadowRenderPass, 1, &*shadowMap.view, shadowMapSize, sun_shadow::atlasHeight, 1});

        const vk::VertexInputBindingDescription sceneBinding(0, sizeof(SceneVertex), vk::VertexInputRate::eVertex);
        const std::array sceneAttributes{
            vk::VertexInputAttributeDescription(0, 0, vk::Format::eR32G32B32Sfloat, offsetof(SceneVertex, position)),
            vk::VertexInputAttributeDescription(1, 0, vk::Format::eR32G32B32Sfloat, offsetof(SceneVertex, normal)),
            vk::VertexInputAttributeDescription(2, 0, vk::Format::eR32G32B32A32Sfloat, offsetof(SceneVertex, material)),
            vk::VertexInputAttributeDescription(3, 0, vk::Format::eR32Uint, offsetof(SceneVertex, part))};
        shadowPipeline = createShadowPipeline(
            *vertexShader, *pipelineLayout,
            {{}, 1, &sceneBinding, uint32_t(sceneAttributes.size()), sceneAttributes.data()});
        const PrismInput prisms;
        prismShadowPipeline=createShadowPipeline(*prismShader,*pipelineLayout,prisms.inputs());
        sceneryShadowPipeline=createSceneryPipeline(nullptr);
        trafficShadowPipeline=createSceneryPipeline(nullptr,ScenePass::traffic);
        plantShadowPipeline=createSceneryPipeline(nullptr,ScenePass::plantShadow);
        canopyShadowPipeline=createSceneryPipeline(nullptr,ScenePass::canopy);
        const vk::VertexInputBindingDescription characterBinding(0, sizeof(CharacterVertex), vk::VertexInputRate::eVertex);
        const std::array characterAttributes{
            vk::VertexInputAttributeDescription(0, 0, vk::Format::eR32G32B32Sfloat, offsetof(CharacterVertex, position)),
            vk::VertexInputAttributeDescription(1, 0, vk::Format::eR32G32B32Sfloat, offsetof(CharacterVertex, normal)),
            vk::VertexInputAttributeDescription(2, 0, vk::Format::eR32G32Sfloat, offsetof(CharacterVertex, u))};
        characterShadowPipeline = createShadowPipeline(
            *characterVertexShader, *characterPipelineLayout,
            {{}, 1, &characterBinding, uint32_t(characterAttributes.size()), characterAttributes.data()});

        const auto bytes = atlasBytes;
        std::tie(mapBuffer,mapMemory) = hostBuffer(bytes,vk::BufferUsageFlagBits::eStorageBuffer,nullptr,true);
        std::memset(device->mapMemory(*mapMemory,0,bytes),0,bytes);
        device->unmapMemory(*mapMemory);
        const vk::DescriptorBufferInfo atlas(*mapBuffer,0,bytes);
        const std::array poolSizes{vk::DescriptorPoolSize(vk::DescriptorType::eUniformBuffer, 1),
                                   vk::DescriptorPoolSize(vk::DescriptorType::eStorageBuffer, 4),
                                   vk::DescriptorPoolSize(vk::DescriptorType::eCombinedImageSampler, 6)};
        lightingPool = device->createDescriptorPoolUnique({{}, 1, uint32_t(poolSizes.size()), poolSizes.data()});
        lightingSet = device->allocateDescriptorSets({*lightingPool, 1, &*lightingSetLayout}).front();
        const vk::DescriptorBufferInfo uniforms(*lightingBuffer, 0, sizeof(LightingUniform));
        const vk::DescriptorImageInfo shadow(*shadowSampler, *shadowMap.view, Layout::eDepthStencilReadOnlyOptimal);
        const vk::DescriptorImageInfo card(*characterSampler,*plantImages[0].view,Layout::eShaderReadOnlyOptimal);
        const vk::DescriptorImageInfo stars(*characterSampler,*starsTexture.view,Layout::eShaderReadOnlyOptimal);
        const vk::DescriptorImageInfo moon(*characterSampler,*moonTexture.view,Layout::eShaderReadOnlyOptimal);
        // Read blocker depths without comparison from the same image, not a second map.
        const vk::DescriptorImageInfo blockers(*blurSampler,*shadowMap.view,Layout::eDepthStencilReadOnlyOptimal);
        const std::array writes{
            vk::WriteDescriptorSet(lightingSet, 0, 0, 1, vk::DescriptorType::eUniformBuffer, nullptr, &uniforms),
            vk::WriteDescriptorSet(lightingSet, 1, 0, 1, vk::DescriptorType::eCombinedImageSampler, &shadow),
            vk::WriteDescriptorSet(lightingSet, 2, 0, 1, vk::DescriptorType::eStorageBuffer, nullptr, &atlas),
            vk::WriteDescriptorSet(lightingSet, 3, 0, 1, vk::DescriptorType::eCombinedImageSampler, &card),
            vk::WriteDescriptorSet(lightingSet, 4, 0, 1, vk::DescriptorType::eCombinedImageSampler, &stars),
            vk::WriteDescriptorSet(lightingSet, 5, 0, 1, vk::DescriptorType::eCombinedImageSampler, &moon),
            vk::WriteDescriptorSet(lightingSet, 6, 0, 1, vk::DescriptorType::eCombinedImageSampler, &blockers)};
        device->updateDescriptorSets(writes, {});

        // Until the first shadow pass, the shadow map must already be in its sampled layout.
        auto commands = device->allocateCommandBuffersUnique({*commandPool, vk::CommandBufferLevel::ePrimary, 1});
        const auto& setup = *commands.front();
        setup.begin({vk::CommandBufferUsageFlagBits::eOneTimeSubmit});
        plantUp=plantBake.get(); // initial assets only, before the first frame
        render::recordUpload(setup,plantLayers(0,0,PlantAtlas::layers));
        const vk::ImageMemoryBarrier readable({}, Access::eShaderRead, Layout::eUndefined,
                                              Layout::eDepthStencilReadOnlyOptimal, VK_QUEUE_FAMILY_IGNORED,
                                              VK_QUEUE_FAMILY_IGNORED, *shadowMap.image,
                                              {vk::ImageAspectFlagBits::eDepth, 0, 1, 0, 1});
        setup.pipelineBarrier(Stage::eTopOfPipe, Stage::eFragmentShader, {}, {}, {}, readable);
        setup.end();
        queue.submit(vk::SubmitInfo(0, nullptr, nullptr, 1, &setup));
        queue.waitIdle();
    }

    // Depth only: both faces cast (thin sheets have one), biased against acne.
    vk::UniquePipeline createShadowPipeline(vk::ShaderModule vertex, vk::PipelineLayout layout,
                                            const vk::PipelineVertexInputStateCreateInfo& inputs,
                                            ScenePass pass=ScenePass::general) const {
        const bool plants=pass==ScenePass::plantShadow || pass==ScenePass::canopy;
        const vk::SpecializationMapEntry entry{0,0,sizeof(pass)};
        const vk::SpecializationInfo specialization{1,&entry,sizeof(pass),&pass};
        const std::array stages{
            vk::PipelineShaderStageCreateInfo({},vk::ShaderStageFlagBits::eVertex,vertex,"main",
                                               plants || pass==ScenePass::traffic ? &specialization : nullptr),
            vk::PipelineShaderStageCreateInfo({},vk::ShaderStageFlagBits::eFragment,*plantShadowShader,"main")};
        const vk::PipelineInputAssemblyStateCreateInfo triangles({}, vk::PrimitiveTopology::eTriangleList);
        const std::array dynamicStates{vk::DynamicState::eViewport,vk::DynamicState::eScissor};
        const vk::PipelineDynamicStateCreateInfo dynamic({},2,dynamicStates.data());
        const vk::PipelineViewportStateCreateInfo region({}, 1, nullptr, 1, nullptr);
        const vk::PipelineRasterizationStateCreateInfo raster({}, VK_FALSE, VK_FALSE, vk::PolygonMode::eFill,
                                                              vk::CullModeFlagBits::eNone,
                                                              vk::FrontFace::eCounterClockwise, VK_TRUE, 1.25f, 0, 1.75f, 1);
        const vk::PipelineMultisampleStateCreateInfo samples({}, vk::SampleCountFlagBits::e1);
        const vk::PipelineDepthStencilStateCreateInfo depth({}, VK_TRUE, VK_TRUE, vk::CompareOp::eLess);
        const vk::PipelineColorBlendStateCreateInfo blend({}, VK_FALSE, vk::LogicOp::eCopy, 0, nullptr);
        auto result = device->createGraphicsPipelineUnique({},
            {{}, plants ? 2u : 1u, stages.data(), &inputs, &triangles, nullptr, &region, &raster, &samples, &depth, &blend, &dynamic, layout,
             *shadowRenderPass});
        check(result.result, "Create lamp shadow pipeline");
        return std::move(result.value);
    }

    // Called after the previous submission fence, before collecting casters.
    void planLighting() {
        const auto limits=adapter.getProperties().limits;
        const auto range=limits.maxStorageBufferRange;
        const auto [width,height]=frame->extent;
        const auto& input=scene.getLighting();
        auto admit=[&](size_t rigs,size_t sources,size_t masks) {
            frameLighting=input;
            if(testShadowMotion && (referenceTiming ? motionStep>0 : extracted.id>=7 && extracted.id<=18)) {
                // Sway a lantern within its existing caster selection while
                // the neighbouring lantern and camera remain fixed.
                auto& rig=frameLighting.vehicles.at(0);
                const auto dz=.1f*test_stand::unitsPerMeter*std::sin(float(referenceTiming ? motionStep : extracted.id));
                rig.center.z+=dz;
                for(uint32_t i=0;i<rig.count;++i) rig.faces[i].position.z+=dz;
            }
            if(testShadowGrowth()) {
                // Add a third, low-priority lantern. The two real lanterns
                // already share every available layer of the original atlas.
                auto extra=frameLighting.vehicles.at(0);
                extra.id=UINT64_MAX;
                extra.shadowStrength=.001f;
                frameLighting.vehicles.push_back(extra);
            }
            admission=render::admit(frameLighting.vehicles,frameLighting.unshadowed,frameLighting.lamp,
                frameLighting.flames,rayEye,test_stand::unitsPerMeter,width,height,
                {rigs,sources,masks,limits.maxComputeWorkGroupCount[0],limits.maxComputeWorkGroupCount[1]});
            if(!Vector3LengthSqr(frameLighting.lamp.color)) frameLighting.lampShadow=0;
        };
        admit(range,range,range);
        constexpr auto clouds=forward_plus::cloudSamples*sizeof(uint32_t);
        // Keep descriptors usable on the first frame even if growth fails.
        lightBuffer(vehicleBuffer,7,0);
        lightBuffer(lightSources,9,0);
        lightBuffer(lightMasks,10,clouds);
        try {
            lightBuffer(vehicleBuffer,7,size_t(admission.rigs)*sizeof(VehicleUniform));
            lightBuffer(lightSources,9,size_t(admission.admitted)*sizeof(forward_plus::Light));
            lightBuffer(lightMasks,10,forward_plus::Grid(width,height,admission.admitted).bytes()+clouds);
        } catch(const vk::OutOfDeviceMemoryError&) {
            admit(vehicleBuffer.capacity,lightSources.capacity,lightMasks.capacity);
        } catch(const vk::OutOfHostMemoryError&) {
            admit(vehicleBuffer.capacity,lightSources.capacity,lightMasks.capacity);
        }
        auto budget=fleetBudget;
        budget.layers=std::min(budget.layers,limits.maxImageArrayLayers);
        const float tangent=std::tan(halfFov);
        const render::Frustum camera{rayEye,rayForward,rayRight,rayUp,tangent*rayAspect,tangent,
                                     .1f*test_stand::unitsPerMeter};
        auto plan=[&] {
            auto available=budget;
            render::ShadowStats initial;
            if(testReuse) {
                // Storage placement precedes caster extraction. Charge actual
                // updates after testing every face against completed history.
                available.faces=UINT32_MAX;
                available.texels=UINT64_MAX;
            }
            if(frameLighting.lampShadow>0 &&
               !initial.charge(available,1,uint64_t(shadowMapSize)*shadowMapSize))
                frameLighting.lampShadow=0;
            shadowStats=render::schedule(frameLighting.vehicles,frameLighting.unshadowed,available,
                                         &camera,residents,initial);
        };
        plan();
        const auto capacity=uint32_t(fleetShadows.targets.size());
        // The old allocation stays live throughout a transactional replacement.
        const auto room=uint32_t((budget.bytes-fleetShadows.allocated)/render::ShadowBudget::layerBytes);
        if(shadowStats.layers>capacity && shadowStats.layers>room) {
            budget.layers=std::max(capacity,room);
            admit(vehicleBuffer.capacity,lightSources.capacity,lightMasks.capacity);
            plan();
        }
        const auto needed=std::max(1u,shadowStats.layers);
        if(testShadowGrowth() && (capacity!=1 || needed!=2))
            throw std::runtime_error("Expected a second shadow layer on the fault frame");
        if(needed>capacity) {
            try {
                prepareFleetShadows(needed);
            } catch(const vk::OutOfDeviceMemoryError&) {
                // Preserve the last complete atlas and repeat admission using
                // its real capacity. The sampled descriptor needs one layer.
                if(!capacity) prepareFleetShadows(1);
                budget.layers=capacity;
                admit(vehicleBuffer.capacity,lightSources.capacity,lightMasks.capacity);
                plan();
                ++shadowStats.allocationFailures;
                if(testShadowGrowth()) {
                    const auto& direct=frameLighting.unshadowed;
                    if(shadowStats.layers!=1 || shadowStats.faces!=12 || shadowStats.denied!=1 ||
                       std::none_of(direct.begin(),direct.end(),[](const auto& rig) {
                           return rig.id==UINT64_MAX && !rig.shadowStrength && Vector3LengthSqr(rig.faces[0].color)>0;
                       })) throw std::runtime_error("Shadow allocation fallback lost resident faces or direct light");
                    std::fprintf(stderr,"[shadow-failure] resident=12 denied=1 direct=1\n");
                }
            }
        }
        residents.clear();
        for(const auto& rig:frameLighting.vehicles) residents.push_back(rig.id);
    }

    void prepareFleetShadows(uint32_t count) {
        constexpr auto side=render::Rig::side;
        FleetShadows next;
        auto& depth=next.depth;
        depth.image=device->createImageUnique(
            {{},vk::ImageType::e2D,depthFormat,{side,side,1},1,count,vk::SampleCountFlagBits::e1,
             vk::ImageTiling::eOptimal,vk::ImageUsageFlagBits::eDepthStencilAttachment|vk::ImageUsageFlagBits::eSampled|
             (shadowProbe && !referenceTiming ? vk::ImageUsageFlags(vk::ImageUsageFlagBits::eTransferSrc) : vk::ImageUsageFlags{})});
        if(testShadowGrowth() && count==2)
            throw vk::OutOfDeviceMemoryError("Injected fleet shadow growth failure");
        const auto req=device->getImageMemoryRequirements(*depth.image);
        if(req.size>fleetBudget.bytes-fleetShadows.allocated)
            throw vk::OutOfDeviceMemoryError("Fleet depth replacement exceeds budget");
        next.allocated=req.size;
        depth.memory=allocate(req,vk::MemoryPropertyFlagBits::eDeviceLocal);
        device->bindImageMemory(*depth.image,*depth.memory,0);
        depth.view=device->createImageViewUnique({{},*depth.image,vk::ImageViewType::e2DArray,depthFormat,{},
            {vk::ImageAspectFlagBits::eDepth,0,1,0,count}});
        for(uint32_t layer=0;layer<count;++layer) {
            next.layers.push_back(device->createImageViewUnique({{},*depth.image,vk::ImageViewType::e2D,
                depthFormat,{},{vk::ImageAspectFlagBits::eDepth,0,1,layer,1}}));
            next.targets.push_back(device->createFramebufferUnique(
                {{},*shadowRenderPass,1,&*next.layers.back(),side,side,1}));
        }
        const vk::DescriptorImageInfo maps(*shadowSampler,*depth.view,vk::ImageLayout::eDepthStencilReadOnlyOptimal);
        device->updateDescriptorSets(vk::WriteDescriptorSet(lightingSet,8,0,1,
            vk::DescriptorType::eCombinedImageSampler,&maps),{});
        std::swap(fleetShadows,next);
        if(shadowProbe) ++shadowProbe->storage;
    }

    // Called after the previous submission fence. Only the inputs travel
    // from host memory; the cluster masks never leave the GPU.
    void lightBuffer(LightBuffer& dst,uint32_t binding,size_t bytes,const void* data=nullptr) {
        if(!dst.buffer || bytes>dst.capacity) {
            const auto limit=adapter.getProperties().limits.maxStorageBufferRange;
            if(bytes>limit) throw std::runtime_error("Forward+ exceeds device storage buffer range");
            LightBuffer next;
            next.capacity=std::min<size_t>(limit,std::max<size_t>(16384,bytes>limit/2 ? limit : 2*bytes));
            constexpr auto usage=vk::BufferUsageFlagBits::eStorageBuffer;
            if(binding==10) {
                next.buffer=device->createBufferUnique({{},next.capacity,usage|vk::BufferUsageFlagBits::eTransferSrc});
                next.memory=allocate(device->getBufferMemoryRequirements(*next.buffer),vk::MemoryPropertyFlagBits::eDeviceLocal);
                device->bindBufferMemory(*next.buffer,*next.memory,0);
            } else std::tie(next.buffer,next.memory)=hostBuffer(next.capacity,usage);
            const vk::DescriptorBufferInfo info(*next.buffer,0,next.capacity);
            device->updateDescriptorSets(vk::WriteDescriptorSet(lightingSet,binding,0,1,
                vk::DescriptorType::eStorageBuffer,nullptr,&info),{});
            std::swap(dst,next);
        }
        if(!bytes || !data) return;
        std::memcpy(device->mapMemory(*dst.memory,0,bytes),data,bytes);
        device->unmapMemory(*dst.memory);
    }

    // Diagnostic only. Sample three complete slabs at screen centre and
    // 100 metres, after the final timestamp. No extra queue or fence wait.
    LightBuffer probeBuffer;
    forward_plus::Grid pendingProbe{};
    std::optional<forward_plus::Probe> lastProbe;

    void readProbe() {
        const auto grid=std::exchange(pendingProbe,forward_plus::Grid{});
        lastProbe.reset();
        if(!grid.blocks) return;
        const auto words=size_t(grid.blocks)*forward_plus::Grid::words;
        const auto* x=static_cast<const uint32_t*>(
            device->mapMemory(*probeBuffer.memory,0,3*words*sizeof(uint32_t)));
        lastProbe=forward_plus::probe(grid,x,x+words,x+2*words);
        device->unmapMemory(*probeBuffer.memory);
    }

    void recordProbe(const forward_plus::Grid& grid) {
        if(!grid.blocks) return;
        const auto stride=size_t(grid.blocks)*forward_plus::Grid::words*sizeof(uint32_t);
        if(probeBuffer.capacity<3*stride) {
            LightBuffer next;
            next.capacity=3*stride;
            try {
                std::tie(next.buffer,next.memory)=hostBuffer(next.capacity,vk::BufferUsageFlagBits::eTransferDst);
            } catch(const vk::OutOfDeviceMemoryError&) {return;}
              catch(const vk::OutOfHostMemoryError&) {return;}
            std::swap(probeBuffer,next);
        }
        using Stage=vk::PipelineStageFlagBits;
        using Access=vk::AccessFlagBits;
        const vk::MemoryBarrier ready(Access::eShaderWrite,Access::eTransferRead);
        command->pipelineBarrier(Stage::eComputeShader,Stage::eTransfer,{},ready,{},{});
        const auto z=grid.columns+grid.rows+uint32_t(10*std::log2(101.));
        const auto x=(frame->extent.width/2)/forward_plus::Grid::tile;
        const auto y=grid.columns+(frame->extent.height/2)/forward_plus::Grid::tile;
        const std::array copies{vk::BufferCopy(x*stride,0,stride),vk::BufferCopy(y*stride,stride,stride),
                                vk::BufferCopy(z*stride,2*stride,stride)};
        command->copyBuffer(*lightMasks.buffer,*probeBuffer.buffer,copies);
        const vk::MemoryBarrier host(Access::eTransferWrite,Access::eHostRead);
        command->pipelineBarrier(Stage::eTransfer,Stage::eHost,{},host,{},{});
        pendingProbe=grid;
    }

    // The local atlas slots are already assigned. A rejected group is
    // removed from history and keeps its direct photometric parameters.
    void fundShadowUpdates(LightingUniform& lighting) {
        auto budget=fleetBudget;
        auto views=std::span(extracted.geometry.depth.views);
        size_t view=0,trial=0;
        const auto fund=[&](size_t count) {
            auto group=views.subspan(view,count);
            for(size_t i=0;i<count;++i) {
                // Deliberately refresh just one lantern in the static dock check.
                const bool refresh=!referenceTiming && extracted.id==3 && trial==0 && group[i].layer>=0;
                group[i].reuse=shadowProbe->trials.at(trial+i).unchanged && !refresh;
            }
            const bool ok=render::fundDepth(group,budget,shadowStats);
            if(!ok) shadowProbe->discard(trial,count);
            trial+=count;
            view+=count;
            return ok;
        };
        const bool lampDenied=lighting.lampAxis.w>0 && !fund(1);
        if(lampDenied) {
            lighting.lampAxis.w=0;
            frameLighting.lampShadow=0;
        }
        while(view<views.size() && views[view].scenery>0) ++view;
        for(size_t i=0;i<frameLighting.vehicles.size();++i) {
            auto& rig=frameLighting.vehicles[i];
            if(fund(rig.count)) continue;
            rig.shadowStrength=vehicleUniforms[i].shadowStrength=0;
            for(uint32_t j=0;j<rig.count;++j) vehicleUniforms[i].faces[j].tile.w=-1;
        }
    }

    // Finish scene queries before recording the shared atlas and fleet layers.
    void extractDepth(const LightingUniform& lighting,const CameraPush& camera,bool drawCharacter,
                      uint32_t meshCount,uint32_t propellerStart,uint32_t dustStart,
                      uint32_t hallFirst,uint32_t hallCount) {
        const auto& lights=frameLighting;
        const CameraPush lampCamera{scene_depth::shadow(lighting.lampViewProjection), camera.eye};
        auto& plan=extracted.geometry.depth;
        const bool sunshine=lighting.sunEye.w>0;
        plan.reset(shadowMapSize,sunshine ? sun_shadow::atlasHeight : shadowMapSize,shadowStats.layers);
        const auto drawWithHall=[&](uint32_t first,uint32_t end) {
            if(hallCount) {
                if(hallFirst>first) plan.add(first,hallFirst-first);
                plan.add(0,hallCount,true);
                first=hallFirst;
            }
            if(end>first) plan.add(first,end-first);
        };
        if(lights.lampShadow>0) {
            auto& face=plan.begin(lampCamera,{0,0,float(shadowMapSize),0},-1,-1);
            const auto casterStart = uint32_t(std::min<std::size_t>(scene.getShadowCasterStart(), meshCount));
            drawWithHall(casterStart,dustStart);
            face.character=drawCharacter;
        }
        const auto shadowGround=[&](render::DepthView& face,float y,float reach) {
            if(const auto [row,count]=scene.shadowTerrain(y,reach); count) face.terrain={row,count};
        };
        const auto drawVehicles=[&](size_t first,size_t count) {
            plan.add(uint32_t(first),uint32_t(count));
        };
        const auto drawBeam=[&](const Scene::ShadowBeam& beam,const BeamUniform& u,int32_t layer) {
            // Negative eye.w selects light-relative vertices in the three caster shaders.
            const CameraPush view{u.viewProjection,{u.position.x,u.position.y,u.position.z,-1},camera.grassWind};
            auto& face=plan.begin(view,u.tile,layer,0);
            // Don't replay the dense workshop and propeller for low-range
            // rear lights or when the truck is away from the hangar.
            const auto p=beam.position;
            const auto pad=6*test_stand::unitsPerMeter;
            // Include the two projecting decks when headlights face a ramp.
            const float rear=lights.hallMin.x-hangar::Hall::entryRun_m*test_stand::unitsPerMeter;
            const float front=lights.hallMax.x+hangar::Hall::slipRun_m*test_stand::unitsPerMeter;
            const Vector3 farCorner{beam.axis.x>0?front:rear,
                                    beam.axis.y>0?lights.hallMax.y:lights.hallMin.y,
                                    beam.axis.z>0?lights.hallMax.z:lights.hallMin.z};
            const bool nearHall=scene.workshopVisible() &&
                Vector3DotProduct(beam.axis,Vector3Subtract(farCorner,p))>=-pad &&
                p.x+beam.reach>=rear-pad && p.x-beam.reach<=front+pad &&
                std::abs(p.y)<=lights.hallMax.y+pad+beam.reach;
            scene.vehicleCasters([&](Vector3 center,float radius) {
                const float range=beam.reach+radius;
                return Vector3DistanceSqr(center,p)<=range*range &&
                       Vector3DotProduct(beam.axis,Vector3Subtract(center,p))>=-radius;
            },drawVehicles);
            if(nearHall) {
                const bool engine=Vector3Length(p)<beam.reach+pad && Vector3DotProduct(p,beam.axis)<pad;
                if(engine && scene.boatCasterStart()) plan.add(0,uint32_t(scene.boatCasterStart()));
                const auto begin=uint32_t(scene.vehicleCasterEnd());
                const auto stop=engine ? dustStart : propellerStart;
                drawWithHall(begin,stop);
            }
            shadowGround(face,p.y,beam.reach);
            if(nearHall && drawCharacter) {
                const auto feet=scene.getEngineerFeet_m();
                const float dx=p.x-feet[0]*test_stand::unitsPerMeter,dy=p.y-feet[1]*test_stand::unitsPerMeter;
                if(dx*dx+dy*dy<(beam.reach+pad)*(beam.reach+pad)) face.character=drawCharacter;
            }
        };
        if(sunshine) for(size_t i=0;i<lighting.sun.size();++i) {
            const auto& u=lighting.sun[i];
            const auto& level=cascades[i];
            const CameraPush view{scene_depth::shadow(u.viewProjection),camera.eye,camera.grassWind,
                {lighting.source.x,lighting.source.y,lighting.source.z,.5f/level.halfDepth()},
                {lighting.wind.z,lighting.wind.w,0,0}};
            auto& face=plan.begin(view,u.tile,-1,int32_t(i)+1);
            // Separate mesh ranges keep a distant dock out of the near
            // passes, but still let it cast towards the camera at low sun.
            constexpr float unit=test_stand::unitsPerMeter;
            const auto casts=[&](Vector3 center,float extent) {
                return level.casts(Vector3Subtract(center,rayEye),lights.lightDirection,extent);
            };
            const auto boatStart=uint32_t(scene.boatCasterStart());
            const auto hallStart=uint32_t(scene.vehicleCasterEnd());
            scene.vehicleCasters(casts,drawVehicles);
            const auto hallCenter=Vector3Lerp(lights.hallMin,lights.hallMax,.5f);
            const float hallRadius=Vector3Distance(lights.hallMax,hallCenter)+(hangar::Hall::slipRun_m+2)*unit; // slipway
            if((hallCount || propellerStart>hallStart) && casts(hallCenter,hallRadius))
                drawWithHall(hallStart,propellerStart);
            // Only the finest tile needs individual engine and rotor parts.
            const bool detailed=i==0 && scene.workshopDetailed() && casts({},12*unit);
            if(detailed && boatStart) plan.add(0,boatStart);
            if(detailed && dustStart>propellerStart) plan.add(propellerStart,dustStart-propellerStart);
            shadowGround(face,rayEye.y,level.radius+std::abs(lights.lightDirection.y)*level.halfDepth());
            if(detailed) face.character=drawCharacter;
        }
        for(size_t i=0;i<lights.vehicles.size();++i) {
            const auto& rig=lights.vehicles[i];
            for(uint32_t j=0;j<rig.count;++j)
                drawBeam(rig.faces[j],vehicleUniforms[i].faces[j],int32_t(rig.layer()));
        }
    }

    render::Environment extractEnvironment(const render::DisplayCamera& view,const view_settings::Scenery& ranges) {
        const auto& transport=showingRoutes() && inspection.coverage ? *inspection.coverage : scene.residentRoutePaint();
        return frame_adapter::environment(scene,frameLighting,view,ranges,cloudDrift,uiInput.seconds,plantUp,transport,
            [&](world::Geodetic location,bool global) {
                auto& forecast=global ? globalForecast : regionalForecast;
                const auto field=forecast.update(navigation::CloudForecast::region(location,global),chart.weather.fetch);
                return render::CloudField{field.grid,field.cover};
            });
    }

    LightingUniform prepareLighting(const render::Environment& env) {
        const auto& light=frameLighting;
        auto u=render::packEnvironment(env);
        u.flight.x=float(aerialOffset/4);
        u.flight.y=float(roofOffset/4);
        for(int i=0;i<foliage::assets;++i) {
            const int s=foliage::speciesOf(i);
            // Elevation interpolation cannot exceed either band. The
            // vertex shader trims the remaining prefix at the tree root.
            const float keep=planetMode ? 0.f : std::max(u.plants[s].w,u.plants[s+foliage::stride].w);
            crowns[i].retained=uint32_t(std::ceil(std::clamp(keep,0.f,1.f)*crowns[i].blades));
        }
        render::packLamp(u,light.lamp,light.lampAxis,light.lampShadow,shadowMapSize);
        render::packRigs(vehicleUniforms,light.vehicles,light.unshadowed,test_stand::unitsPerMeter);
        u.fleet={scene.truck.x,scene.truck.y,0,float(vehicleUniforms.size())};
        itemLight=inventory::viewLight(env.itemDirection,env.itemColor,rayRight,rayUp,rayForward);
        const auto& source=light.lightDirection;
        if(!planetMode && source.z>0 && light.skyColor.z>0) {
            u.sunEye={rayEye.x,rayEye.y,rayEye.z,cascades.front().casterPadding};
            for(size_t i=0;i<u.sun.size();++i) {
                const auto& level=cascades[i];
                u.sun[i].viewProjection=MatrixToFloatV(level.projection(rayEye,source));
                u.sun[i].tile={float(level.x),float(shadowMapSize),float(level.side),level.radius};
            }
        }
        u.roadPatch=Vector4{routeEye.x,routeEye.y,route_draw::Upload::radius*routeUnit,0};
        {
            size_t index=0;
            constexpr float unit=test_stand::unitsPerMeter;
            for(const auto& item:visibleRoutes) {
                u.routeCoverage.at(index++)={float(item->centre.x)*unit,float(item->centre.y)*unit,
                    float(item->radius)*unit,item->cell?-1.f:item->radius>=world::routes::geometryRadius?1.f:0.f};
            }
        }
        if(showingRoutes()) u.roadPatch.w=routeView==route_inspection::View::curves?-2.f:-1.f;
        // The frame fence has signalled. Update only the 256 KiB local
        // contact field, not the terrain mesh or streamed map tiles.
        const auto& truck=scene.truck;
        if(truck.driving && truck.soil.hasTracks() && !planetMode && scene.activeTruckVisible()) {
            // Pack dirty footprints into cached RAM, then issue one linear
            // copy instead of scattered writes to write-combined memory.
            trackStaging.resize(trackBytes/sizeof(std::uint32_t));
            truck.soil.writeTracks(trackStaging.data(),truck.x,truck.y);
            auto* dst=device->mapMemory(*mapMemory,trackOffset,trackBytes);
            std::memcpy(dst,trackStaging.data(),trackBytes);
            device->unmapMemory(*mapMemory);
            u.terrainRange.w=float(trackOffset/sizeof(std::uint32_t));
        }
        if(u.wakeBounds.z>u.wakeBounds.x && !planetMode) {
            std::memcpy(device->mapMemory(*mapMemory,wakeOffset,wakeBytes),scene.wakeHeights().data(),wakeBytes);
            device->unmapMemory(*mapMemory);
        }
        return u;
    }

    // One upload, after final shadow funding. The direct-only records and
    // the immutable frame now reflect exactly the same assignments.
    void uploadLighting(LightingUniform& u) {
        forward_plus::collect(extracted.lights,frameLighting,test_stand::unitsPerMeter);
        if(!drawable.accepts(extracted)) throw std::logic_error("Stale drawable during light grid creation");
        render::packClusters(u,extracted.camera.clusters,extracted.width,extracted.height,extracted.lights);
        extracted.camera.clusters=u.clusters;
        lightBuffer(vehicleBuffer,7,vehicleUniforms.size()*sizeof(VehicleUniform),vehicleUniforms.data());
        forward_plus::pack(packedLights,extracted.lights);
        lightBuffer(lightSources,9,packedLights.size()*sizeof(forward_plus::Word4),packedLights.data());
        lightBuffer(lightMasks,10,u.clusters.grid.bytes()+forward_plus::cloudSamples*sizeof(uint32_t));
        std::memcpy(device->mapMemory(*lightingMemory,0,sizeof(u)),&u,sizeof(u));
        device->unmapMemory(*lightingMemory);
    }

    // Uploads the avatar's geometry and textures and gives every material its descriptor set, replacing the
    // previous avatar's once the GPU is done with them.
    void uploadCharacter(const character::Model& model) {
        waitPresent();
        queue.waitIdle();
        characterReady = false;
        ++characterGeneration;
        characterSets.clear();
        characterPool.reset();
        characterTextures.clear();
        characterVertexBuffer.reset();
        characterVertexMemory.reset();
        characterIndexBuffer.reset();
        characterIndexMemory.reset();
        if (model.vertices.empty() || model.indices.empty()) {
            return;
        }

        characterVertexCapacity = model.vertices.size() * sizeof(CharacterVertex);
        std::tie(characterVertexBuffer, characterVertexMemory) =
            hostBuffer(characterVertexCapacity, vk::BufferUsageFlagBits::eVertexBuffer,nullptr,true);
        std::tie(characterIndexBuffer, characterIndexMemory) =
            hostBuffer(model.indices.size() * sizeof(uint32_t), vk::BufferUsageFlagBits::eIndexBuffer, model.indices.data(),true);

        const uint32_t white = 0xFFFFFFFFu, black = 0xFF000000u;
        characterTextures.push_back(uploadTexture(1, 1, &white));
        characterTextures.push_back(uploadTexture(1, 1, &black));
        std::map<int, std::size_t> textureOfImage;
        const auto texture = [&](int image, std::size_t fallback) -> std::size_t {
            if (image < 0 || std::size_t(image) >= model.images.size()) {
                return fallback;
            }
            if (const auto found = textureOfImage.find(image); found != textureOfImage.end()) {
                return found->second;
            }
            const auto& encoded = model.images[image];
            auto decoded = media::decodeImage(encoded.bytes);
            std::size_t index = fallback;
            if (decoded.pixels) {
                characterTextures.push_back(uploadTexture(decoded.width, decoded.height, decoded.pixels.get()));
                index = characterTextures.size() - 1;
            }
            return textureOfImage[image] = index;
        };

        const uint32_t setCount = uint32_t(model.materials.size()) + 1;
        const vk::DescriptorPoolSize poolSize(vk::DescriptorType::eCombinedImageSampler, 3 * setCount);
        characterPool = device->createDescriptorPoolUnique({{}, setCount, 1, &poolSize});
        const std::vector layouts(setCount, *characterSetLayout);
        characterSets = device->allocateDescriptorSets({*characterPool, setCount, layouts.data()});
        for (uint32_t set = 0; set < setCount; ++set) {
            std::array<std::size_t, 3> textures{0, 0, 1};
            if (set < model.materials.size()) {
                const auto& material = model.materials[set];
                const std::size_t base = texture(material.baseImage, 0);
                textures = {base, texture(material.shadeImage, base), texture(material.emissiveImage, 1)};
            }
            std::array<vk::DescriptorImageInfo, 3> images;
            std::array<vk::WriteDescriptorSet, 3> writes;
            for (uint32_t binding = 0; binding < 3; ++binding) {
                images[binding] = {*characterSampler, *characterTextures[textures[binding]].view,
                                   vk::ImageLayout::eShaderReadOnlyOptimal};
                writes[binding] = vk::WriteDescriptorSet(characterSets[set], binding, 0, 1,
                                                         vk::DescriptorType::eCombinedImageSampler, &images[binding]);
            }
            device->updateDescriptorSets(writes, {});
        }
        characterReady = true;
    }

    // Check candidate hits against actual forced redraws. Copy only occupied
    // tiles, never untouched pixels between the two packed lanterns.
    void captureLocalDepth() {
        using Stage=vk::PipelineStageFlagBits;
        using Access=vk::AccessFlagBits;
        using Layout=vk::ImageLayout;
        constexpr auto aspect=vk::ImageAspectFlagBits::eDepth;
        shadowReadPending=true;
        if(referenceTiming) return;
        const auto bytes=shadowProbe->texels*(depthFormat==vk::Format::eD16Unorm ? 2 : 4);
        if(!bytes) return;
        if(bytes>shadowReadCapacity) {
            std::tie(shadowReadBuffer,shadowReadMemory)=hostBuffer(bytes,vk::BufferUsageFlagBits::eTransferDst);
            shadowReadCapacity=bytes;
        }
        const auto tests=Stage::eEarlyFragmentTests|Stage::eLateFragmentTests;
        const auto capture=[&](vk::Image image,bool fleet,uint32_t layers) {
            std::vector<vk::BufferImageCopy> regions;
            for(const auto& trial:shadowProbe->trials) {
                const auto& s=trial.slot;
                if((s.layer>=0)!=fleet) continue;
                const auto offset=trial.offset*(depthFormat==vk::Format::eD16Unorm ? 2 : 4);
                regions.push_back({offset,0,0,{aspect,0,fleet ? uint32_t(s.layer) : 0u,1},
                                   {int32_t(s.x),int32_t(s.y),0},{s.side,s.side,1}});
            }
            if(regions.empty()) return;
            const vk::ImageSubresourceRange range(aspect,0,1,0,layers);
            const vk::ImageMemoryBarrier read(Access::eDepthStencilAttachmentWrite|Access::eShaderRead,
                Access::eTransferRead,Layout::eDepthStencilReadOnlyOptimal,Layout::eTransferSrcOptimal,
                VK_QUEUE_FAMILY_IGNORED,VK_QUEUE_FAMILY_IGNORED,image,range);
            command->pipelineBarrier(tests|Stage::eFragmentShader,Stage::eTransfer,{},{},{},read);
            command->copyImageToBuffer(image,Layout::eTransferSrcOptimal,*shadowReadBuffer,regions);
            const vk::ImageMemoryBarrier restore(Access::eTransferRead,Access::eShaderRead|Access::eDepthStencilAttachmentWrite,
                Layout::eTransferSrcOptimal,Layout::eDepthStencilReadOnlyOptimal,VK_QUEUE_FAMILY_IGNORED,
                VK_QUEUE_FAMILY_IGNORED,image,range);
            const vk::MemoryBarrier host(Access::eTransferWrite,Access::eHostRead);
            command->pipelineBarrier(Stage::eTransfer,Stage::eHost|Stage::eFragmentShader|tests,{},host,{},restore);
        };
        capture(*shadowMap.image,false,1);
        capture(*fleetShadows.depth.image,true,shadowStats.layers);
    }

    void finishShadowProbe() {
        if(!shadowReadPending) return;
        shadowReadPending=false;
        if(referenceTiming) {
            shadowProbe->completeTimed();
            return;
        }
        const auto n=shadowProbe->texels;
        if(!n) {
            shadowProbe->complete({});
            return;
        }
        std::vector<uint32_t> depth(n);
        const bool narrow=depthFormat==vk::Format::eD16Unorm;
        const auto* src=device->mapMemory(*shadowReadMemory,0,n*(narrow ? 2 : 4));
        if(narrow) std::copy_n(static_cast<const uint16_t*>(src),n,depth.begin());
        else std::memcpy(depth.data(),src,n*4);
        device->unmapMemory(*shadowReadMemory);
        if(depthFormat==vk::Format::eX8D24UnormPack32)
            for(auto& d:depth) d&=0xffffff;
        shadowProbe->complete(depth);
    }

    // Copy the opaque reversed-Z attachment before the resolve can change it.
    // Only the last frame of an explicit offline split check takes this path.
    void captureSplitDepth() {
        using Stage=vk::PipelineStageFlagBits;
        using Access=vk::AccessFlagBits;
        using Layout=vk::ImageLayout;
        constexpr auto aspect=vk::ImageAspectFlagBits::eDepth;
        const auto size=frame->extent;
        const auto bytes=size_t(size.width)*size.height*(depthFormat==vk::Format::eD16Unorm ? 2 : 4);
        std::tie(splitBuffer,splitMemory)=hostBuffer(bytes,vk::BufferUsageFlagBits::eTransferDst);
        const auto image=*frame->sceneDepth.image;
        const auto tests=Stage::eEarlyFragmentTests|Stage::eLateFragmentTests;
        const vk::ImageMemoryBarrier read(Access::eDepthStencilAttachmentWrite,Access::eTransferRead,
            Layout::eDepthStencilReadOnlyOptimal,Layout::eTransferSrcOptimal,VK_QUEUE_FAMILY_IGNORED,
            VK_QUEUE_FAMILY_IGNORED,image,{aspect,0,1,0,1});
        command->pipelineBarrier(tests|Stage::eFragmentShader,Stage::eTransfer,{},{},{},read);
        const vk::BufferImageCopy copy(0,0,0,{aspect,0,0,1},{0,0,0},{size.width,size.height,1});
        command->copyImageToBuffer(image,Layout::eTransferSrcOptimal,*splitBuffer,copy);
        const vk::ImageMemoryBarrier restore(Access::eTransferRead,Access::eShaderRead|Access::eDepthStencilAttachmentRead,
            Layout::eTransferSrcOptimal,Layout::eDepthStencilReadOnlyOptimal,VK_QUEUE_FAMILY_IGNORED,
            VK_QUEUE_FAMILY_IGNORED,image,{aspect,0,1,0,1});
        const vk::MemoryBarrier host(Access::eTransferWrite,Access::eHostRead);
        command->pipelineBarrier(Stage::eTransfer,Stage::eHost|Stage::eFragmentShader|tests,{},host,{},restore);
    }

    void saveSplitDepth(const std::filesystem::path& path) {
        const auto count=size_t(frame->extent.width)*frame->extent.height;
        const auto bytes=count*(depthFormat==vk::Format::eD16Unorm ? 2 : 4);
        std::vector<float> depths(count);
        const void* src=device->mapMemory(*splitMemory,0,bytes);
        size_t nearPixels=0,farPixels=0;
        for(size_t i=0;i<count;++i) {
            const float z=depthFormat==vk::Format::eD32Sfloat ? static_cast<const float*>(src)[i] :
                depthFormat==vk::Format::eD16Unorm ? static_cast<const uint16_t*>(src)[i]/65535.f :
                float(static_cast<const uint32_t*>(src)[i]&0xffffffu)/16777215.f;
            depths[i]=z;
            nearPixels+=z>partition.boundary;
            farPixels+=z>0 && z<partition.boundary;
        }
        device->unmapMemory(*splitMemory);
        std::ofstream out(path,std::ios::binary);
        out.write(reinterpret_cast<const char*>(depths.data()),std::streamsize(count*sizeof(float)));
        if(!out) throw std::runtime_error("Cannot save split depth");
        std::fprintf(stderr,"[split] near=%zu far=%zu boundary=%.9g meters=%.2f\n",
                     nearPixels,farPixels,partition.boundary,partition.split_m);
        if(!nearPixels || !farPixels) throw std::runtime_error("Reference must cover both depth ranges");
    }

    void resize(int width, int height) {
        waitPresent();
        queue.waitIdle();
        routeFrames.save(*device);
        frame.reset();
        auto next = std::make_unique<Swapchain>();
        const auto capabilities = adapter.getSurfaceCapabilitiesKHR(*surface);
        const auto formats = adapter.getSurfaceFormatsKHR(*surface);
        if (formats.empty()) {
            throw std::runtime_error("The Vulkan engine surface exposes no image formats");
        }
        auto color = formats.front();
        for (const auto format : formats) {
            if (format.format == vk::Format::eB8G8R8A8Srgb && format.colorSpace == vk::ColorSpaceKHR::eSrgbNonlinear) {
                color = format;
                break;
            }
        }
        if (color.format == vk::Format::eUndefined) {
            color.format = vk::Format::eB8G8R8A8Srgb;
        }
        next->extent = capabilities.currentExtent;
        if (next->extent.width == std::numeric_limits<uint32_t>::max()) {
            next->extent = vk::Extent2D(
                std::clamp(uint32_t(width), capabilities.minImageExtent.width, capabilities.maxImageExtent.width),
                std::clamp(uint32_t(height), capabilities.minImageExtent.height, capabilities.maxImageExtent.height));
        }
        if (!next->extent.width || !next->extent.height) {
            if(drawable.ready()) report(drawable.suspend(presentedFrames+1));
            return;
        }
        uint32_t imageCount = capabilities.minImageCount + 1;
        if (capabilities.maxImageCount) {
            imageCount = std::min(imageCount, capabilities.maxImageCount);
        }
        auto alpha = vk::CompositeAlphaFlagBitsKHR::eOpaque;
        for (const auto mode : {alpha, vk::CompositeAlphaFlagBitsKHR::ePreMultiplied,
                                vk::CompositeAlphaFlagBitsKHR::ePostMultiplied, vk::CompositeAlphaFlagBitsKHR::eInherit}) {
            if (capabilities.supportedCompositeAlpha & mode) {
                alpha = mode;
                break;
            }
        }
        // Hidden diagnostics default to FIFO. Allow a replay to request
        // the same mailbox presentation used on the live display.
        auto presentationMode=vk::PresentModeKHR::eFifo;
        const char* configured=std::getenv("ENGINE_PRESENT_MODE");
        const std::string_view request=configured && *configured ? configured : "mailbox";
        const auto* screen=display.monitor ? glfwGetVideoMode(display.monitor) : nullptr;
        if((request=="mailbox" && (screen || (configured && *configured))) || (screen && request=="paced")) {
            const auto modes=adapter.getSurfacePresentModesKHR(*surface);
            if(std::ranges::find(modes,vk::PresentModeKHR::eMailbox)!=modes.end()) {
                presentationMode=vk::PresentModeKHR::eMailbox;
                if(screen && request=="paced" && screen->refreshRate>0)
                    next->pacing=std::chrono::round<std::chrono::steady_clock::duration>(
                        std::chrono::duration<double>(1./screen->refreshRate));
            } else std::fprintf(stderr,"[swapchain] Mailbox unavailable, retaining FIFO\n");
        }
        vk::ImageUsageFlags swapUsage=vk::ImageUsageFlagBits::eColorAttachment;
        if(routeFrames.enabled()) {
            if(!(capabilities.supportedUsageFlags & vk::ImageUsageFlagBits::eTransferSrc) ||
               color.format!=vk::Format::eB8G8R8A8Srgb)
                throw std::runtime_error("Route readback needs a transferable BGRA sRGB swapchain");
            swapUsage|=vk::ImageUsageFlagBits::eTransferSrc;
            routeFrames.extent=next->extent;
            std::tie(routeFrames.buffer,routeFrames.memory)=hostBuffer(
                4ull*next->extent.width*next->extent.height,vk::BufferUsageFlagBits::eTransferDst);
        }
        next->swapchain = device->createSwapchainKHRUnique(
            {{}, *surface, imageCount, color.format, color.colorSpace, next->extent, 1,
             swapUsage, vk::SharingMode::eExclusive, 0, nullptr,
             capabilities.currentTransform, alpha, presentationMode, VK_TRUE});
        const auto image = [&](vk::Format format, vk::ImageUsageFlags usage, vk::ImageAspectFlagBits aspect,
                               vk::Extent2D size={}) {
            if(!size.width) size=next->extent;
            return flatImage(format,usage,aspect,size);
        };
        using Usage = vk::ImageUsageFlagBits;
        next->sceneColor = image(sceneFormat, Usage::eColorAttachment | Usage::eSampled, vk::ImageAspectFlagBits::eColor);
        auto depthUsage=Usage::eDepthStencilAttachment | Usage::eSampled;
        if(checkSplit()) depthUsage|=Usage::eTransferSrc;
        next->sceneDepth = image(depthFormat,depthUsage,
                                 vk::ImageAspectFlagBits::eDepth);
        next->glassColor = image(sceneFormat, Usage::eColorAttachment | Usage::eSampled, vk::ImageAspectFlagBits::eColor);
        next->glassDepth = image(depthFormat, Usage::eDepthStencilAttachment | Usage::eSampled,
                                 vk::ImageAspectFlagBits::eDepth);
        next->propellerSum = image(propellerSumFormat, Usage::eColorAttachment | Usage::eSampled,
                                   vk::ImageAspectFlagBits::eColor);
        next->internalSum = image(propellerSumFormat, Usage::eColorAttachment | Usage::eSampled,
                                  vk::ImageAspectFlagBits::eColor);
        next->propellerDepth = image(depthFormat, Usage::eDepthStencilAttachment, vk::ImageAspectFlagBits::eDepth);

        using Stage = vk::PipelineStageFlagBits;
        using Access = vk::AccessFlagBits;
        using Layout = vk::ImageLayout;
        const auto attachmentStages = Stage::eColorAttachmentOutput | Stage::eEarlyFragmentTests | Stage::eLateFragmentTests;
        const auto attachmentWrites = Access::eColorAttachmentWrite | Access::eDepthStencilAttachmentRead
                                      | Access::eDepthStencilAttachmentWrite;
        const vk::AttachmentReference colorRef(0, Layout::eColorAttachmentOptimal);
        const vk::AttachmentReference depthRef(1, Layout::eDepthStencilAttachmentOptimal);
        const vk::SubpassDescription subpass({}, vk::PipelineBindPoint::eGraphics, 0, nullptr, 1, &colorRef, nullptr, &depthRef);
        // A pass of a colour and a depth attachment, cleared, whose colour (and depth, if kept) the later passes
        // read in their fragment shaders.
        const auto renderPass = [&](vk::Format colorFormat, bool keepDepth) {
            constexpr auto load=vk::AttachmentLoadOp::eClear;
            const std::array attachments{
                vk::AttachmentDescription({}, colorFormat, vk::SampleCountFlagBits::e1, load,
                    vk::AttachmentStoreOp::eStore, vk::AttachmentLoadOp::eDontCare, vk::AttachmentStoreOp::eDontCare,
                    Layout::eUndefined, Layout::eShaderReadOnlyOptimal),
                vk::AttachmentDescription({}, depthFormat, vk::SampleCountFlagBits::e1, load,
                    keepDepth ? vk::AttachmentStoreOp::eStore : vk::AttachmentStoreOp::eDontCare,
                    vk::AttachmentLoadOp::eDontCare, vk::AttachmentStoreOp::eDontCare,
                    Layout::eUndefined,
                    keepDepth ? Layout::eDepthStencilReadOnlyOptimal : Layout::eDepthStencilAttachmentOptimal)};
            const std::array dependencies{
                // Finish earlier reads and any writes to the depth buffer shared by the two exposures.
                vk::SubpassDependency(VK_SUBPASS_EXTERNAL, 0, attachmentStages | Stage::eFragmentShader,
                                      attachmentStages, Access::eDepthStencilAttachmentWrite | Access::eColorAttachmentWrite,
                                      attachmentWrites | Access::eColorAttachmentRead),
                vk::SubpassDependency(0, VK_SUBPASS_EXTERNAL, attachmentStages,
                                      Stage::eFragmentShader | attachmentStages,
                                      Access::eColorAttachmentWrite | Access::eDepthStencilAttachmentWrite,
                                      Access::eShaderRead | Access::eColorAttachmentRead | attachmentWrites)};
            return device->createRenderPassUnique({{}, uint32_t(attachments.size()), attachments.data(), 1, &subpass,
                                                   uint32_t(dependencies.size()), dependencies.data()});
        };
        next->sceneRenderPass = renderPass(sceneFormat, true);
        next->propellerRenderPass = renderPass(propellerSumFormat, false);
        // Resolve against the unmodified static depth first. Only then may the
        // hub write depth for smoke, without hiding its own shutter samples.
        const std::array presentAttachments{
            vk::AttachmentDescription({}, color.format, vk::SampleCountFlagBits::e1, vk::AttachmentLoadOp::eDontCare,
                vk::AttachmentStoreOp::eStore, vk::AttachmentLoadOp::eDontCare, vk::AttachmentStoreOp::eDontCare,
                Layout::eUndefined, Layout::ePresentSrcKHR),
            vk::AttachmentDescription({}, depthFormat, vk::SampleCountFlagBits::e1, vk::AttachmentLoadOp::eLoad,
                vk::AttachmentStoreOp::eDontCare, vk::AttachmentLoadOp::eDontCare, vk::AttachmentStoreOp::eDontCare,
                Layout::eDepthStencilReadOnlyOptimal, Layout::eDepthStencilReadOnlyOptimal)};
        const vk::AttachmentReference readDepthRef(1, Layout::eDepthStencilReadOnlyOptimal);
        const vk::SubpassDescription presentSubpass({}, vk::PipelineBindPoint::eGraphics, 0, nullptr, 1, &colorRef,
                                                    nullptr, &readDepthRef);
        const std::array presentSubpasses{presentSubpass, subpass};
        const std::array presentDependencies{
            vk::SubpassDependency(VK_SUBPASS_EXTERNAL, 0, Stage::eColorAttachmentOutput, Stage::eColorAttachmentOutput,
                                  {}, Access::eColorAttachmentWrite),
            vk::SubpassDependency(VK_SUBPASS_EXTERNAL, 0, Stage::eEarlyFragmentTests | Stage::eLateFragmentTests,
                                  Stage::eEarlyFragmentTests | Stage::eLateFragmentTests,
                                  Access::eDepthStencilAttachmentWrite, Access::eDepthStencilAttachmentRead),
            vk::SubpassDependency(VK_SUBPASS_EXTERNAL, 1, Stage::eFragmentShader,
                                  Stage::eEarlyFragmentTests | Stage::eLateFragmentTests,
                                  Access::eShaderRead, Access::eDepthStencilAttachmentWrite),
            vk::SubpassDependency(0, 1, attachmentStages | Stage::eFragmentShader, attachmentStages,
                                  Access::eShaderRead | Access::eColorAttachmentWrite | Access::eDepthStencilAttachmentRead,
                                  attachmentWrites | Access::eColorAttachmentRead)};
        next->presentRenderPass = device->createRenderPassUnique(
            {{}, uint32_t(presentAttachments.size()), presentAttachments.data(),
             uint32_t(presentSubpasses.size()), presentSubpasses.data(),
             uint32_t(presentDependencies.size()), presentDependencies.data()});

        // Optional inspection pass: load only the resolved colour. Recycle
        // the now idle exposure scratch image, never the scene depth. Its
        // contents are discarded and cleared to reversed-Z far every draw.
        const std::array inventoryAttachments{
            vk::AttachmentDescription({}, color.format, vk::SampleCountFlagBits::e1, vk::AttachmentLoadOp::eLoad,
                vk::AttachmentStoreOp::eStore, vk::AttachmentLoadOp::eDontCare, vk::AttachmentStoreOp::eDontCare,
                Layout::ePresentSrcKHR, Layout::ePresentSrcKHR),
            vk::AttachmentDescription({}, depthFormat, vk::SampleCountFlagBits::e1, vk::AttachmentLoadOp::eClear,
                vk::AttachmentStoreOp::eDontCare, vk::AttachmentLoadOp::eDontCare, vk::AttachmentStoreOp::eDontCare,
                Layout::eUndefined, Layout::eDepthStencilAttachmentOptimal)};
        const vk::SubpassDependency inventoryReady(VK_SUBPASS_EXTERNAL, 0, attachmentStages, attachmentStages,
            attachmentWrites, attachmentWrites | Access::eColorAttachmentRead);
        next->inventoryRenderPass = device->createRenderPassUnique(
            {{}, uint32_t(inventoryAttachments.size()), inventoryAttachments.data(), 1, &subpass, 1, &inventoryReady});

        // Print the complete chart (including vector weather, lettering and
        // moving markers) before the inspection pass bends it over the mesh.
        constexpr auto printFormat=vk::Format::eR8G8B8A8Srgb;
        const vk::AttachmentDescription printAttachment({},printFormat,vk::SampleCountFlagBits::e1,
            vk::AttachmentLoadOp::eDontCare,vk::AttachmentStoreOp::eStore,vk::AttachmentLoadOp::eDontCare,
            vk::AttachmentStoreOp::eDontCare,Layout::eUndefined,Layout::eShaderReadOnlyOptimal);
        const vk::SubpassDescription printPass({},vk::PipelineBindPoint::eGraphics,0,nullptr,1,&colorRef);
        const vk::SubpassDependency inkReady(0,VK_SUBPASS_EXTERNAL,Stage::eColorAttachmentOutput,
            Stage::eFragmentShader,Access::eColorAttachmentWrite,Access::eShaderRead);
        next->printRenderPass=device->createRenderPassUnique({{},1,&printAttachment,1,&printPass,1,&inkReady});
        const auto printSize=Swapchain::printExtent;
        next->chartPrint=image(printFormat,Usage::eColorAttachment | Usage::eSampled,vk::ImageAspectFlagBits::eColor,
                               printSize);
        next->printFramebuffer=device->createFramebufferUnique({{},*next->printRenderPass,1,&*next->chartPrint.view,
            printSize.width,printSize.height,1});
        const vk::DescriptorImageInfo printImage(*characterSampler,*next->chartPrint.view,Layout::eShaderReadOnlyOptimal);
        device->updateDescriptorSets(vk::WriteDescriptorSet(printSet,0,0,1,
            vk::DescriptorType::eCombinedImageSampler,&printImage),{});
        // A cold driver cache can take seconds per pipeline. Keep GLFW
        // callbacks on this thread while the worker only builds pipelines.
        auto compile=std::async(std::launch::async,[&] {
            next->printPipeline=createUiPipeline(*next,*next->printRenderPass,false);

            next->pipeline = createScenePipeline(*next, *fragmentShader, SceneBlend::opaque,
                                                 *next->sceneRenderPass, *pipelineLayout);
            next->terrainPipeline = createScenePipeline(*next, *fragmentShader, SceneBlend::opaque,
                                                        *next->sceneRenderPass, *pipelineLayout, 0, ScenePass::terrain);
            const PrismInput prisms;
            next->prismPipeline=createPipeline(*next,*next->sceneRenderPass,*prismShader,*fragmentShader,
                *pipelineLayout,prisms.inputs(),vk::CullModeFlagBits::eBack,true,SceneBlend::opaque,0,ScenePass::general);
            next->sceneryPipeline = createSceneryPipeline(next.get());
            next->trafficPipeline = createSceneryPipeline(next.get(),ScenePass::traffic);
            next->treeCardPipeline = createSceneryPipeline(next.get(),ScenePass::cards);
            next->canopyPipeline = createSceneryPipeline(next.get(),ScenePass::canopy);
            next->grassPipeline = createSceneryPipeline(next.get(),ScenePass::grass);
            next->characterPipeline = createCharacterPipeline(*next, *characterVertexShader, *characterFragmentShader,
                                                              vk::CullModeFlagBits::eNone);
            next->outlinePipeline = createCharacterPipeline(*next, *outlineVertexShader, *outlineFragmentShader,
                                                            vk::CullModeFlagBits::eFront);
            next->propellerDepthPipeline = createPropellerPipeline(*next, false);
            next->propellerPipeline = createPropellerPipeline(*next, true);
            const vk::PipelineVertexInputStateCreateInfo noInputs;
            next->blurPipeline = createPipeline(*next, *next->presentRenderPass, *fullscreenShader, *blurShader,
                                                *blurPipelineLayout, noInputs, vk::CullModeFlagBits::eNone, false);
            next->hubDepthPipeline = createScenePipeline(*next, {}, SceneBlend::depthOnly,
                                                         *next->presentRenderPass, *pipelineLayout, 1);
            next->presentDustPipeline = createScenePipeline(*next, *dustFragmentShader, SceneBlend::translucent,
                                                            *next->presentRenderPass, *pipelineLayout, 1);
            next->panelPipeline = createUiPipeline(*next, *next->sceneRenderPass, true);
            next->chromePipeline = createUiPipeline(*next, *next->presentRenderPass, false, 1);
            next->inventoryChromePipeline = createUiPipeline(*next, *next->inventoryRenderPass, false);
            const vk::VertexInputBindingDescription itemBinding(0, sizeof(inventory::Vertex), vk::VertexInputRate::eVertex);
            const std::array itemAttributes{
                vk::VertexInputAttributeDescription(0, 0, vk::Format::eR32G32B32Sfloat, offsetof(inventory::Vertex, position)),
                vk::VertexInputAttributeDescription(1, 0, vk::Format::eR8G8B8A8Unorm, offsetof(inventory::Vertex, paint))};
            const vk::PipelineVertexInputStateCreateInfo items({}, 1, &itemBinding, uint32_t(itemAttributes.size()),
                                                               itemAttributes.data());
            next->inventoryPipeline = createPipeline(*next, *next->inventoryRenderPass, *inventoryVertexShader,
                *inventoryFragmentShader, *inventoryLayout, items, vk::CullModeFlagBits::eNone);
            next->glassPipeline = createScenePipeline(*next, *glassFragmentShader, SceneBlend::alphaLayer,
                                                      *next->sceneRenderPass, *glassPipelineLayout);
            next->glassDepthPipeline = createScenePipeline(*next, *glassFragmentShader, SceneBlend::depthOnly,
                                                           *next->sceneRenderPass, *glassPipelineLayout);
        });
        while(compile.wait_for(std::chrono::milliseconds(30))!=std::future_status::ready)
            glfwPollEvents();
        compile.get();
        const auto framebuffer = [&](vk::RenderPass pass, const GpuTexture& color, const GpuTexture& depth) {
            const std::array views{*color.view, *depth.view};
            return device->createFramebufferUnique({{}, pass, uint32_t(views.size()), views.data(), next->extent.width,
                                                    next->extent.height, 1});
        };
        next->sceneFramebuffer = framebuffer(*next->sceneRenderPass, next->sceneColor, next->sceneDepth);
        next->glassFramebuffer = framebuffer(*next->sceneRenderPass, next->glassColor, next->glassDepth);
        next->propellerFramebuffer = framebuffer(*next->propellerRenderPass, next->propellerSum, next->propellerDepth);
        next->internalFramebuffer = framebuffer(*next->propellerRenderPass, next->internalSum, next->propellerDepth);
        const auto swapImages=device->getSwapchainImagesKHR(*next->swapchain);
        if(routeFrames.enabled()) routeFrames.images=swapImages;
        std::fprintf(stderr,"[swapchain] mode=%s images=%zu refresh_Hz=%d paced=%d\n",
            presentationMode==vk::PresentModeKHR::eMailbox ? "mailbox" : "fifo",
            swapImages.size(),screen ? screen->refreshRate : 0,int(next->pacing.count()!=0));
        for (const auto image : swapImages) {
            next->colors.push_back(imageView(image, color.format, vk::ImageAspectFlagBits::eColor));
            const std::array views{*next->colors.back(), *next->sceneDepth.view};
            next->framebuffers.push_back(device->createFramebufferUnique(
                {{}, *next->presentRenderPass, uint32_t(views.size()), views.data(), next->extent.width,
                 next->extent.height, 1}));
            const std::array itemViews{*next->colors.back(), *next->propellerDepth.view};
            next->inventoryFramebuffers.push_back(device->createFramebufferUnique(
                {{}, *next->inventoryRenderPass, uint32_t(itemViews.size()), itemViews.data(), next->extent.width,
                 next->extent.height, 1}));
            next->rendered.push_back(device->createSemaphoreUnique({}));
        }

        // The optional passes may be skipped, but their sampled images still need valid descriptor layouts.
        auto commands = device->allocateCommandBuffersUnique({*commandPool, vk::CommandBufferLevel::ePrimary, 1});
        const auto& setup = *commands.front();
        setup.begin({vk::CommandBufferUsageFlagBits::eOneTimeSubmit});
        const auto readable = [&](vk::Image target, vk::ImageAspectFlagBits aspect, Layout layout) {
            return vk::ImageMemoryBarrier({}, Access::eShaderRead, Layout::eUndefined, layout,
                                          VK_QUEUE_FAMILY_IGNORED, VK_QUEUE_FAMILY_IGNORED, target, {aspect, 0, 1, 0, 1});
        };
        const std::array transitions{
            readable(*next->internalSum.image, vk::ImageAspectFlagBits::eColor, Layout::eShaderReadOnlyOptimal),
            readable(*next->propellerSum.image, vk::ImageAspectFlagBits::eColor, Layout::eShaderReadOnlyOptimal),
            readable(*next->glassColor.image, vk::ImageAspectFlagBits::eColor, Layout::eShaderReadOnlyOptimal),
            readable(*next->glassDepth.image, vk::ImageAspectFlagBits::eDepth, Layout::eDepthStencilReadOnlyOptimal)};
        setup.pipelineBarrier(Stage::eTopOfPipe, Stage::eFragmentShader, {}, {}, {}, transitions);
        setup.end();
        queue.submit(vk::SubmitInfo(0, nullptr, nullptr, 1, &setup));
        queue.waitIdle();
        const std::array images{
            vk::DescriptorImageInfo(*blurSampler, *next->sceneColor.view, Layout::eShaderReadOnlyOptimal),
            vk::DescriptorImageInfo(*blurSampler, *next->propellerSum.view, Layout::eShaderReadOnlyOptimal),
            vk::DescriptorImageInfo(*blurSampler, *next->glassColor.view, Layout::eShaderReadOnlyOptimal),
            vk::DescriptorImageInfo(*blurSampler, *next->sceneDepth.view, Layout::eDepthStencilReadOnlyOptimal),
            vk::DescriptorImageInfo(*blurSampler, *next->glassDepth.view, Layout::eDepthStencilReadOnlyOptimal),
            vk::DescriptorImageInfo(*blurSampler, *next->internalSum.view, Layout::eShaderReadOnlyOptimal)};
        const std::array writes{
            vk::WriteDescriptorSet(blurSet, 0, 0, 1, vk::DescriptorType::eCombinedImageSampler, &images[0]),
            vk::WriteDescriptorSet(blurSet, 1, 0, 1, vk::DescriptorType::eCombinedImageSampler, &images[1]),
            vk::WriteDescriptorSet(blurSet, 2, 0, 1, vk::DescriptorType::eCombinedImageSampler, &images[2]),
            vk::WriteDescriptorSet(blurSet, 3, 0, 1, vk::DescriptorType::eCombinedImageSampler, &images[3]),
            vk::WriteDescriptorSet(blurSet, 4, 0, 1, vk::DescriptorType::eCombinedImageSampler, &images[5]),
            vk::WriteDescriptorSet(propellerSet, 1, 0, 1, vk::DescriptorType::eCombinedImageSampler, &images[3]),
            vk::WriteDescriptorSet(propellerSet, 2, 0, 1, vk::DescriptorType::eCombinedImageSampler, &images[2]),
            vk::WriteDescriptorSet(propellerSet, 3, 0, 1, vk::DescriptorType::eCombinedImageSampler, &images[4])};
        device->updateDescriptorSets(writes, {});
        frame = std::move(next);
        report(drawable.install(presentedFrames+1,width,height,frame->extent.width,frame->extent.height));
    }

    vk::UniquePipeline createPipeline(const Swapchain& target, vk::RenderPass renderPass, vk::ShaderModule vertex,
                                      vk::ShaderModule fragment, vk::PipelineLayout layout,
                                      const vk::PipelineVertexInputStateCreateInfo& inputs, vk::CullModeFlags cull,
                                      bool depthTested = true, SceneBlend mode = SceneBlend::opaque, uint32_t subpass = 0,
                                      ScenePass pass = ScenePass::general) const {
        std::array shaderStages{
            vk::PipelineShaderStageCreateInfo({}, vk::ShaderStageFlagBits::eVertex, vertex, "main"),
            vk::PipelineShaderStageCreateInfo({}, vk::ShaderStageFlagBits::eFragment, fragment, "main")};
        const vk::SpecializationMapEntry entry{0,0,sizeof(pass)};
        const vk::SpecializationInfo specialization{1,&entry,sizeof(pass),&pass};
        if(pass!=ScenePass::general)
            for(auto& stage:shaderStages) stage.pSpecializationInfo=&specialization;
        const vk::PipelineInputAssemblyStateCreateInfo triangles({}, vk::PrimitiveTopology::eTriangleList);
        const bool ranged=vertex==*vertexShader || vertex==*prismShader || vertex==*sceneryShader;
        const vk::DynamicState dynamicViewport=vk::DynamicState::eViewport;
        const vk::PipelineDynamicStateCreateInfo dynamic({},1,&dynamicViewport);
        const auto size=target.printRenderPass && renderPass==*target.printRenderPass ?
                        Swapchain::printExtent : target.extent;
        const vk::Viewport viewport(0, 0, float(size.width), float(size.height), partition.boundary, 1);
        const vk::Rect2D scissor({0, 0}, size);
        const vk::PipelineViewportStateCreateInfo region({}, 1, &viewport, 1, &scissor);
        const vk::PipelineRasterizationStateCreateInfo raster(
            {}, VK_FALSE, VK_FALSE, vk::PolygonMode::eFill, cull,
            vk::FrontFace::eCounterClockwise, VK_FALSE, 0, 0, 0, 1);
        const vk::PipelineMultisampleStateCreateInfo samples({}, vk::SampleCountFlagBits::e1);
        const bool premultiplied = mode == SceneBlend::premultiplied;
        const bool alphaLayer = mode == SceneBlend::alphaLayer || premultiplied;
        const bool blended = mode == SceneBlend::translucent || alphaLayer;
        // At multi-kilometre range a crown and its slope can round to
        // the same depth. Let the cutout win ties without biasing it
        // forward through a closer ridge.
        const auto compare=mode==SceneBlend::cutout ? vk::CompareOp::eGreaterOrEqual : vk::CompareOp::eGreater;
        const vk::PipelineDepthStencilStateCreateInfo depth({}, depthTested, depthTested && !blended, compare);
        const auto channels = vk::ColorComponentFlagBits::eR | vk::ColorComponentFlagBits::eG
                              | vk::ColorComponentFlagBits::eB | vk::ColorComponentFlagBits::eA;
        const vk::PipelineColorBlendAttachmentState attachment =
            blended ? vk::PipelineColorBlendAttachmentState(
                          VK_TRUE, premultiplied ? vk::BlendFactor::eOne : vk::BlendFactor::eSrcAlpha,
                          vk::BlendFactor::eOneMinusSrcAlpha, vk::BlendOp::eAdd,
                          alphaLayer ? vk::BlendFactor::eOne : vk::BlendFactor::eZero,
                          alphaLayer ? vk::BlendFactor::eOneMinusSrcAlpha : vk::BlendFactor::eOne,
                          vk::BlendOp::eAdd, channels)
                    : vk::PipelineColorBlendAttachmentState(VK_FALSE, {}, {}, {}, {}, {}, {},
                          mode == SceneBlend::depthOnly ? vk::ColorComponentFlags{} : channels);
        const vk::PipelineColorBlendStateCreateInfo blend({}, VK_FALSE, vk::LogicOp::eCopy, 1, &attachment);
        auto result = device->createGraphicsPipelineUnique({},
            {{}, fragment ? 2u : 1u, shaderStages.data(), &inputs, &triangles, nullptr, &region, &raster,
             &samples, &depth, &blend, ranged ? &dynamic : nullptr, layout, renderPass, subpass});
        check(result.result, "Create engine graphics pipeline");
        return std::move(result.value);
    }

    vk::UniquePipeline createUiPipeline(const Swapchain& target, vk::RenderPass pass, bool depth, uint32_t subpass = 0) const {
        using workshop_ui::Vertex;
        const vk::VertexInputBindingDescription binding(0, sizeof(Vertex), vk::VertexInputRate::eVertex);
        const std::array attributes{
            vk::VertexInputAttributeDescription(0, 0, vk::Format::eR32G32B32Sfloat, offsetof(Vertex, position)),
            vk::VertexInputAttributeDescription(1, 0, vk::Format::eR8G8B8A8Unorm, offsetof(Vertex, color))};
        const vk::PipelineVertexInputStateCreateInfo inputs({}, 1, &binding, uint32_t(attributes.size()), attributes.data());
        return createPipeline(target, pass, *uiVertexShader, *uiFragmentShader, *uiLayout, inputs,
                              vk::CullModeFlagBits::eNone, depth, SceneBlend::premultiplied, subpass);
    }

    void uploadUi() {
        // The frame fence has retired the last inspection draw. Drop
        // the enlarged allocation before acquiring the normal HUD size.
        if(inspectionAllocation && routeView==route_inspection::View::normal) {
            uiBuffer.reset();
            uiMemory.reset();
            uiCapacity=0;
            inspectionAllocation=false;
            if(testRoutes) std::fprintf(stderr,"[inspection-buffer] retired\n");
        }
        printFirst=uint32_t(consoleCanvas.vertices.size()+deskCanvas.vertices.size()+radioCanvas.vertices.size()+boardCanvas.vertices.size()
                            +chromeCanvas.vertices.size());
        paperFirst=printFirst+uint32_t(printCanvas.vertices.size());
        const auto bytes=(paperFirst+paperVertices.size())*sizeof(workshop_ui::Vertex);
        if (!bytes) return;
        if (bytes > uiCapacity) {
            auto [buffer, memory] = hostBuffer(bytes * 2, vk::BufferUsageFlagBits::eVertexBuffer);
            uiBuffer = std::move(buffer);
            uiMemory = std::move(memory);
            uiCapacity = bytes * 2;
            inspectionAllocation=routeView!=route_inspection::View::normal;
            for(auto& panel:panels) panel.dirty=true;
        }
        auto* destination = static_cast<workshop_ui::Vertex*>(device->mapMemory(*uiMemory, 0, bytes));
        std::size_t first=0,index=0;
        for (const auto* vertices : {&consoleCanvas.vertices, &deskCanvas.vertices, &radioCanvas.vertices, &boardCanvas.vertices,
                                     &chromeCanvas.vertices, &printCanvas.vertices, &paperVertices}) {
            const auto size=vertices->size()*sizeof(*destination);
            bool copy=true;
            if(index<panels.size()) {
                auto& panel=panels[index];
                // A changing earlier canvas may move even a retained panel.
                copy=panel.dirty || panel.first!=first || panel.count!=vertices->size();
                panel.first=first;
                panel.count=vertices->size();
                panel.dirty=false;
                panelBytes+=size;
                if(copy) panelCopied+=size;
            }
            if(size && copy) std::memcpy(destination+first,vertices->data(),size);
            first+=vertices->size();
            ++index;
        }
        device->unmapMemory(*uiMemory);
        if(compareViews && presentedFrames%120==119) {
            std::fprintf(stderr,"[panel-refresh] %u %u %u %zu %zu\n",panels[0].refreshes,panels[1].refreshes,
                         panels[2].refreshes,panelCopied,panelBytes);
            for(auto& panel:panels) panel.refreshes=0;
            panelCopied=panelBytes=0;
        }
    }

    inventory::Pose heldCompass() const {
        // Leave the bottom two control rows (and any fishing prompt)
        // readable on wide displays.
        float margin = freeCamera ? 54.f : 94.f;
        if (!freeCamera && scene.boat.aboard) {
            if (scene.fishing.state != workshop::FishingGame::State::stowed) margin += 104;
            if (profiling) margin += 108;
        }
        // Use the same limiting dimension as the thumbnail so opening
        // also grows the compass on a narrow or portrait canvas.
        const float radius = .155f*std::min(chromeWidth,chromeHeight);
        return carousel.present(inventory::Item::compass,chromeWidth,chromeHeight,compass.lift(),
                                {{chromeWidth*.5f,chromeHeight-margin-1.08f*radius},radius});
    }

    enum ItemTexture : uint32_t {plate,printSheet,cover,pages};
    void extractInventory() {
        using namespace inventory;
        auto& items=extracted.geometry.inventory;
        const auto texture=chart.open || contracts.open ? printSheet : plate;
        const auto add=[&](uint32_t mesh,ItemTexture sheet,uint32_t first,uint32_t count,
                           Matrix model,Pose pose,float material,Quaternion toBlade={}) {
            if(count) items.push_back({{mesh,1},{sheet,1},{first,count},
                frame_adapter::placement(model,pose,material,toBlade,itemLight,chromeWidth,chromeHeight)});
        };
        if(contracts.open) {
            const auto v=contracts.view(chromeWidth,chromeHeight);
            add(0,texture,paperFirst,uint32_t(paperVertices.size()),MatrixRotateZ(v.angle),v.pose,-1);
            return;
        }
        const auto mapCount=bookMesh.end ? bookMesh.first : uint32_t(paperVertices.size());
        if(mapCount) {
            static_assert(sizeof(workshop_ui::Vertex)==sizeof(Vertex) &&
                          offsetof(workshop_ui::Vertex,color)==offsetof(Vertex,paint));
            const ChartView view(paperChart,chromeWidth,chromeHeight,carousel);
            const float print=chart.open ? std::clamp((paperChart.lift()-.1f)/.22f,0.f,1.f) : 0;
            add(0,texture,paperFirst,mapCount,MatrixRotateZ(view.angle),view.pose,-2.f+print);
            if(chart.open) return;
        }
        if(bookMesh.end) {
            ItemTexture sheet=cover;
            const auto part=[&](uint32_t first,uint32_t end,float material) {
                if(end>first) add(0,sheet,paperFirst+first,end-first,bookMesh.model,bookMesh.pose,material);
            };
            part(bookMesh.first,bookMesh.cover,0);
            part(bookMesh.cover,bookMesh.pages,-6);
            if(bible.book.visible() && bible.readable()) {
                sheet=pages;
                part(bookMesh.pages,bookMesh.leaf,-3);
                part(bookMesh.leaf,bookMesh.end,bible.book.next>bible.book.spread ? -4.f : -5.f);
            } else part(bookMesh.pages,bookMesh.leaf,-7);
            if(bible.book.visible()) return;
        }
        if(!carousel.contains(Item::compass)) return;
        const auto pose=heldCompass();
        const auto motion=carousel.open ? workshop::PocketCompass{} : compass;
        const auto transforms=Compass::transforms(motion);
        const auto toBlade=Compass::toBlade(transforms[Compass::needle]);
        for(size_t part=0;part<compassModel.parts.size();++part) {
            const auto range=compassModel.parts[part];
            add(1,plate,range.first,range.size,transforms[part],pose,part==Compass::card ? 1.f : 0.f,toBlade);
        }
    }

    void savePanelCapture(const std::filesystem::path& directory) {
        auto& capture=*uiSnapshot;
        const auto& overlay=extracted.overlays.back();
        const auto& source=chromeCanvas.vertices;
        if(!overlay.count || overlay.count>source.size()) throw std::runtime_error("Missing interface draw");
        capture.frame=extracted.id;
        capture.device=extracted.device;
        capture.origin=extracted.origin;
        capture.width=extracted.width;
        capture.height=extracted.height;
        const render::Version current{capture.device,capture.origin,capture.frame};
        capture.mesh=capture.drawMesh={{0,1},current};
        capture.background=capture.load={{1,1},current};
        capture.material=capture.drawMaterial={{0,1},{capture.device,capture.origin,1}};
        capture.plate.id=overlay.texture.id;
        capture.plate.version.device=capture.device;
        capture.plate.version.origin=capture.origin;
        capture.surface.plate=capture.plate;
        capture.projection=overlay.transform;
        capture.vertices={uint32_t(source.size()-overlay.count),overlay.count};
        static_assert(sizeof(render::PanelVertex)==sizeof(workshop_ui::Vertex));
        static_assert(offsetof(workshop_ui::Vertex,color)==offsetof(render::PanelVertex,paint));
        capture.geometry.resize(source.size());
        std::memcpy(capture.geometry.data(),source.data(),source.size()*sizeof(workshop_ui::Vertex));
        const auto bytes=size_t(capture.width)*capture.height*4;
        if(globeSnapshot) {
            auto& g=*globeSnapshot;
            const auto& plan=extracted.resolve;
            if(!extracted.camera.globe || !extracted.lights.empty() || !extracted.geometry.depth.views.empty() ||
               !extracted.geometry.character.empty() || plan.inventory || plan.hub.count || plan.particles.count ||
               std::any_of(extracted.overlays.begin(),extracted.overlays.end()-1,[](const auto& o){return o.count!=0;}))
                throw std::runtime_error("Globe capture requires an isolated globe view");
            g.inputs=current;
            const auto gpu=adapter.getProperties();
            g.vendorId=gpu.vendorID;
            g.deviceId=gpu.deviceID;
            g.blur=plan.blur;
            static_assert(sizeof(LightingUniform)==sizeof(g.lighting) &&
                          offsetof(LightingUniform,flight)==g.flightOffset &&
                          offsetof(LightingUniform,plants)==g.plantsOffset &&
                          offsetof(LightingUniform,impacts)==g.plantsOffset+sizeof(foliage::Palette) &&
                          offsetof(LightingUniform,impactAge)==g.plantsOffset+sizeof(foliage::Palette)+4*sizeof(Vector4) &&
                          offsetof(LightingUniform,skyDirection)==g.skyOffset);
            LightingUniform u;
            std::memcpy(&u,device->mapMemory(*lightingMemory,0,sizeof(u)),sizeof(u));
            device->unmapMemory(*lightingMemory);
            u.flight.x=0; // Rebase the aerial range to the start of the replay buffer.
            std::memcpy(g.lighting.data(),&u,sizeof(u));
            static_assert(roofOffset-aerialOffset==g.atlasWords*4);
            g.atlas.resize(g.atlasWords);
            const auto* atlas=static_cast<const uint8_t*>(device->mapMemory(*mapMemory,0,atlasBytes));
            std::memcpy(g.atlas.data(),atlas+aerialOffset,roofOffset-aerialOffset);
            device->unmapMemory(*mapMemory);
            g.panel=std::move(capture);
            std::ofstream package(directory/"globe.ptgl",std::ios::binary);
            render::writeGlobe(package,g);
        } else {
            capture.base.resize(bytes);
            std::memcpy(capture.base.data(),device->mapMemory(*panelBaseMemory,0,bytes),bytes);
            device->unmapMemory(*panelBaseMemory);
            std::ofstream package(directory/"interface.ptui",std::ios::binary);
            render::writePanel(package,capture);
        }
        std::ofstream expected(directory/(globeSnapshot ? "globe.bgra" : "interface.bgra"),std::ios::binary);
        const auto* pixel=static_cast<const char*>(device->mapMemory(*routeFrames.memory,0,bytes));
        expected.write(pixel,std::streamsize(bytes));
        device->unmapMemory(*routeFrames.memory);
        if(!expected) throw std::runtime_error("Cannot save live interface comparison");
    }

    void extractOverlays(bool inventoryOpen,Matrix projection) {
        auto& overlays=extracted.overlays;
        overlays.clear();
        const auto canvas=[](float w,float h) {
            return Matrix{2/w,0,0,-1, 0,-2/h,0,1, 0,0,0,0, 0,0,0,1};
        };
        const auto add=[&](Matrix transform,uint32_t first,uint32_t count,float w,float h) {
            overlays.push_back({{{plate,1},{}},{0,0,w,h},first,count,transform});
        };
        const auto w=inventory::ChartView::width,h=inventory::ChartView::height;
        add(canvas(w,h),printFirst,uint32_t(printCanvas.vertices.size()),w,h);
        uint32_t first=0;
        const std::array counts{consoleCanvas.vertices.size(),deskCanvas.vertices.size(),
                                radioCanvas.vertices.size(),boardCanvas.vertices.size()};
        for(size_t i=0;i<surfaces.size();++i) {
            const auto local=surfaces[i].canvasToWorld(workshop_ui::width,workshop_ui::height);
            add(MatrixMultiply(local,projection),first,scene.workshopDetailed() ? uint32_t(counts[i]) : 0,
                float(extracted.width),float(extracted.height));
            first+=uint32_t(counts[i]);
        }
        const auto transform=canvas(chromeWidth,chromeHeight);
        const uint32_t backdrop=inventoryOpen ? inventoryBackdrop : 0;
        add(transform,first,backdrop,chromeWidth,chromeHeight);
        first+=backdrop;
        add(transform,first,printFirst-first,chromeWidth,chromeHeight);
        extracted.geometry.inventory.clear();
        if(inventoryOpen) extractInventory();
    }

    vk::UniquePipeline createSceneryPipeline(const Swapchain* target, ScenePass pass=ScenePass::scenery) const {
        const bool leaves=pass==ScenePass::canopy;
        using Blade=Scene::Leaf;
        const auto perVertex=vk::VertexInputRate::eVertex,perInstance=vk::VertexInputRate::eInstance;
        const std::array bindings{
            vk::VertexInputBindingDescription(0,leaves ? sizeof(Blade) : sizeof(SceneVertex),leaves ? perInstance : perVertex),
            vk::VertexInputBindingDescription(1,sizeof(Scene::Instance),leaves ? perVertex : perInstance)};
        constexpr auto xyz=vk::Format::eR32G32B32Sfloat, xyzw=vk::Format::eR32G32B32A32Sfloat;
        const std::array attributes{
            vk::VertexInputAttributeDescription(0,0,xyz,leaves ? offsetof(Blade,stem) : offsetof(SceneVertex,position)),
            vk::VertexInputAttributeDescription(1,0,xyz,leaves ? offsetof(Blade,axis) : offsetof(SceneVertex,normal)),
            vk::VertexInputAttributeDescription(2,0,xyzw,leaves ? offsetof(Blade,acrossTint) : offsetof(SceneVertex,material)),
            vk::VertexInputAttributeDescription(3,1,xyzw,offsetof(Scene::Instance,positionAngle)),
            vk::VertexInputAttributeDescription(4,1,xyzw,offsetof(Scene::Instance,sizeTint))};
        const vk::PipelineVertexInputStateCreateInfo inputs({},uint32_t(bindings.size()),bindings.data(),
                                                            uint32_t(attributes.size()),attributes.data());
        if(!target) return createShadowPipeline(*sceneryShader,*pipelineLayout,inputs,pass);
        const auto mode=pass==ScenePass::scenery || pass==ScenePass::traffic ? SceneBlend::opaque : SceneBlend::cutout;
        const auto cull=mode==SceneBlend::cutout ? vk::CullModeFlags{} : vk::CullModeFlags{vk::CullModeFlagBits::eBack};
        return createPipeline(*target,*target->sceneRenderPass,*sceneryShader,*fragmentShader,*pipelineLayout,
                              inputs,cull,true,mode,0,pass);
    }

    // Called after the previous frame fence. LOD changes replace only compact
    // instance attributes, never the shared meshes or terrain vertex buffer.
    void uploadLeaves(float dt,Vector2 wind) {
        scene.advanceLeaves(dt,rayEye,wind);
        const auto& leaves=scene.fallingLeaves();
        leafCount=scenery.trees_m>0 ? uint32_t(leaves.size()) : 0;
        if(!leafCount) return;
        const size_t bytes=leafCount*sizeof(Scene::Instance);
        if(bytes>leafCapacity) {
            leafCapacity=std::max(bytes*2,size_t(4096));
            std::tie(leafBuffer,leafMemory)=hostBuffer(leafCapacity,vk::BufferUsageFlagBits::eVertexBuffer);
        }
        auto* dst=static_cast<Scene::Instance*>(device->mapMemory(*leafMemory,0,bytes));
        std::copy(leaves.begin(),leaves.end(),dst);
        device->unmapMemory(*leafMemory);
    }

    static bool trafficCard(size_t i) {
        return i>=Scene::sevenCard && i<=Scene::stakeCard;
    }

    void uploadTraffic() {
        auto& trafficStream=extracted.geometry.traffic;
        auto& bounds=extracted.geometry.vehicleBounds;
        trafficStream.clear();
        bounds.clear();
        const auto& cars=scene.trafficInstances();
        const auto& lights=frameLighting;
        for(const auto& car:cars) {
            const auto p=car.body.positionAngle;
            bounds.push_back({{p.x,p.y,p.z},3.2f*test_stand::unitsPerMeter});
        }
        const auto pack=[&](auto& groups,const auto& accepts) {
            frame_adapter::vehicles(trafficStream,trafficBatch,cars,groups,accepts);
        };
        pack(carColour,[&](size_t i) {return cars[i].visible;});
        pack(carBeams,[&](size_t i) {
            const auto& b=bounds[i];
            return std::ranges::any_of(lights.vehicles,[&](const auto& rig){
                return rig.intersects(b.center,b.radius);
            });
        });
        for(size_t j=0;j<carSun.size();++j)
            pack(carSun[j],[&](size_t i) {
                const auto& b=bounds[i];
                return lights.lightDirection.z>0 && cascades[j].casts(
                    Vector3Subtract(b.center,rayEye),lights.lightDirection,b.radius);
            });
        for(int i=0;i<cardDesigns;++i) {
            const auto& cards=scene.instances()[Scene::sevenCard+i];
            carCards[i]={uint32_t(trafficStream.size()),uint32_t(cards.size())};
            trafficStream.insert(trafficStream.end(),cards.begin(),cards.end());
        }
        const auto bytes=trafficStream.size()*sizeof(Scene::Instance);
        if(!bytes) return;
        if(bytes>trafficCapacity) {
            trafficCapacity=std::max<size_t>(32768,2*bytes);
            std::tie(trafficBuffer,trafficMemory)=hostBuffer(trafficCapacity,vk::BufferUsageFlagBits::eVertexBuffer);
        }
        std::memcpy(device->mapMemory(*trafficMemory,0,bytes),trafficStream.data(),bytes);
        device->unmapMemory(*trafficMemory);
    }

    void uploadScenery() {
        uploadTraffic();
        const auto& rigs=frameLighting.vehicles;
        const auto sun=frameLighting.lightDirection;
        const float slack=4*test_stand::unitsPerMeter;
        constexpr float turnSlack=.05f;
        const bool sameLights=std::ranges::equal(uploadedLights,rigs,[&](const LightBounds& a,const Scene::VehicleLights& b) {
            return a.radius==b.radius && Vector3DistanceSqr(a.center,b.center)<slack*slack;
        });
        const bool sameView=Vector3DistanceSqr(rayForward,uploadedForward)<=turnSlack*turnSlack;
        const bool sameSun=(sun.z>0)==(uploadedSun.z>0) &&
            (sun.z<=0 || Vector3DistanceSqr(sun,uploadedSun)<.0001f);
        const bool refreshAll=!sameView || !sameLights || !sameSun || uploadedInstances==~std::uint64_t{};
        if(!refreshAll && uploadedInstances==scene.instanceRevision()) return;
        using Instance=Scene::Instance;
        std::array<size_t,Scene::lodCount> counts{};
        for(size_t i=0;i<modelSizes.size();++i) if(!trafficCard(i)) {
            const bool tree=i>=Scene::solidTree && i<Scene::treeCard;
            counts[i]=scene.instances()[i].size()*(tree ? 6 : 1);
        }
        const auto layout=sceneryUpload.revision();
        const vk::DeviceSize bytes=sceneryUpload.layout(counts)*sizeof(Instance);
        const bool repack=refreshAll || sceneryUpload.revision()!=layout;
        const bool buildings=repack || uploadedBuildings!=scene.buildingRevision();
        const bool vegetation=repack || uploadedVegetation!=scene.vegetationRevision();
        // Keep the original shadow and turn guard anchors until every
        // model has been evaluated against the new light and camera pose.
        if(buildings && vegetation) {
            uploadedSun=sun;
            uploadedForward=rayForward;
            uploadedLights.clear();
            for(const auto& rig:rigs) uploadedLights.push_back({rig.center,rig.radius});
        }
        if(vegetation) for(auto& batch:crowns) batch.trees=0;
        uploadedInstances=scene.instanceRevision();
        uploadedBuildings=scene.buildingRevision();
        uploadedVegetation=scene.vegetationRevision();
        if(!bytes) return;
        if(bytes>instanceCapacity) {
            std::tie(instanceBuffer,instanceMemory)=hostBuffer(bytes,vk::BufferUsageFlagBits::eVertexBuffer,nullptr,true);
            instanceCapacity=bytes;
        }
        auto* mapped=static_cast<Instance*>(device->mapMemory(*instanceMemory,0,bytes));
        const auto addCrowns=[&](size_t i,std::span<const Instance> items,Instance* dst) {
            if(i<Scene::solidTree || i>=Scene::treeCard) return;
            auto& batch=crowns[i-Scene::solidTree];
            // The original list still serves every shadow cascade. Reuse
            // the tighter crown selection for the colour pass's wood too.
            batch.woodStart=uint32_t(sceneryUpload.first(i)+items.size());
            auto* wood=dst+items.size();
            auto* nextCrown=wood+items.size();
            batch.treeOffset=(batch.woodStart+items.size())*sizeof(Instance);
            const auto required=std::max(beamInstances[i],sunInstances[0][i]);
            for(auto tree:items) {
                // Preserve both shadow prefixes exactly, even behind the viewer.
                if(batch.trees>=required && !scene.crownInView(tree)) continue;
                wood[batch.trees++]=tree;
                tree.sizeTint.y=1.f/batch.blades;
                nextCrown=std::fill_n(nextCrown,4,tree);
            }
        };
        // Nested prefixes in the ordinary instance buffer: local lights,
        // then near, middle and far sun. Never read back mapped GPU memory.
        const auto pack=[&](size_t i,Instance* dst,std::vector<Instance>& casterScratch) {
            const auto& batch=scene.instances()[i];
            const bool grass=i>=Scene::grassClose;
            // Sweeps pack two end rings, not centre and radii. Include
            // the entire chord and deck width when culling shadow casters.
            const bool sweep=i==Scene::trackBed || i==Scene::trackCrossing || Scene::bridgeSweep(i);
            const float sweepBound=(Scene::bridgeSweep(i) ? 24.f : 5.f)*test_stand::unitsPerMeter;
            // These long-range batches have no shadow prefixes. Write
            // [near only | straddling | far only] once, without reading
            // mapped GPU memory. Only the middle slice needs both draws.
            if(i==Scene::houseCard || i==Scene::towerCard ||
               i==Scene::grassFar || i==Scene::grassFarEdge) {
                const float split=partition.split_m*test_stand::unitsPerMeter;
                auto* front=dst;
                auto* back=dst+batch.size();
                casterScratch.clear();
                for(const auto& item:batch) {
                    const auto p=item.positionAngle,s=item.sizeTint;
                    const float z=grass ? s.x : p.z;
                    const Vector3 delta{p.x-rayEye.x,p.y-rayEye.y,z-rayEye.z};
                    const float depth=Vector3DotProduct(rayForward,delta);
                    // Bound the quad, ground relief and camera motion
                    // for the lifetime of this cached instance upload.
                    const float radius=grass ? 42*test_stand::unitsPerMeter+
                        std::max({std::abs(s.y-z),std::abs(s.z-z),std::abs(s.w-z)})
                        : 2*(s.x+s.y+s.z);
                    const float guard=radius+slack+turnSlack*Vector3Length(delta);
                    if(depth+guard<split) *front++=item;
                    else if(depth-guard>split) *--back=item;
                    else casterScratch.push_back(item);
                }
                nearOnly[i]=uint32_t(front-dst);
                farOnly[i]=uint32_t(dst+batch.size()-back);
                std::copy(casterScratch.begin(),casterScratch.end(),front);
                batchDistances[i]={0,std::numeric_limits<float>::max()};
                return;
            }
            // Bound whole draws at upload time, not each frame. Conservative
            // spheres cover camera-facing cards and the selection cache slack.
            float closest=std::numeric_limits<float>::max(),farthest=0,extent=0;
            for(const auto& item:batch) {
                const auto p=item.positionAngle,s=item.sizeTint;
                const float z=grass ? s.x : p.z; // grass packs its four corner elevations in s
                const float d2=Vector3DistanceSqr(rayEye,{p.x,p.y,z});
                closest=std::min(closest,d2);
                farthest=std::max(farthest,d2);
                if(sweep) extent=sweepBound;
                else if(i==Scene::signPost || i==Scene::signCard) extent=5*test_stand::unitsPerMeter;
                else if(grass) extent=std::max(extent,32*test_stand::unitsPerMeter+
                    std::max({std::abs(s.y-z),std::abs(s.z-z),std::abs(s.w-z)}));
                else extent=std::max(extent,2*(std::abs(s.x)+std::abs(s.y)+std::abs(s.z)));
            }
            batchDistances[i]={std::sqrt(closest)-extent-slack,std::sqrt(farthest)+extent+slack};
            const bool local=!uploadedLights.empty() && i!=Scene::treeCard;
            // Grass receives light and shadows in the colour pass only.
            // Leave all its beam and cascade counts at zero, even nearby.
            if(grass || i==Scene::leafQuad || (sun.z<=0 && !local) || i==Scene::roadStripe ||
               (i>=Scene::deckCard && i<=Scene::steelCard) || i==Scene::crossingCard ||
               (i>=Scene::signPost && i<=Scene::saloonCard)) {
                addCrowns(i,batch,dst);
                std::copy(batch.begin(),batch.end(),dst);
                return;
            }
            // Distant cards never cast into a local shadow cascade. Copy
            // them straight into the same instance buffer after its prefix.
            const auto casterEnd=i==Scene::treeCard ? batch.begin()+scene.shadowCardCount() : batch.end();
            casterScratch.assign(batch.begin(),casterEnd);
            const auto first=casterScratch.begin();
            auto end=casterScratch.end();
            auto localEnd=first;
            if(local) localEnd=std::partition(first,end,[&](const auto& item) {
                const auto p=item.positionAngle;
                const auto nearby=[&](Vector3 source,float radius) {
                    const float extent=(sweep ? sweepBound : item.sizeTint.x+item.sizeTint.y)+radius;
                    return std::abs(p.x-source.x)<extent && std::abs(p.y-source.y)<extent;
                };
                return std::ranges::any_of(uploadedLights,[&](const auto& light) {
                    return nearby(light.center,light.radius+slack);
                });
            });
            beamInstances[i]=uint32_t(localEnd-first);
            if(sun.z>0) for(size_t j=sunInstances.size();j-- > 0;) {
                const auto& level=cascades[j];
                // Allow for the cached camera movement and solar rotation.
                const float margin=slack+.02f*level.halfDepth();
                end=std::partition(localEnd,end,[&](const auto& item) {
                    const auto b=frame_adapter::caster(item,sweep,sweepBound);
                    return level.casts(Vector3Subtract(b.center,rayEye),sun,b.radius+margin);
                });
                sunInstances[j][i]=uint32_t(end-first);
            }
            addCrowns(i,casterScratch,dst);
            dst=std::copy(first,casterScratch.end(),dst);
            std::copy(casterEnd,batch.end(),dst);
        };
        const auto upload=[&](SceneryScratch& scratch,size_t begin,size_t end) {
            for(size_t i=begin;i<end;++i) {
                beamInstances[i]=nearOnly[i]=farOnly[i]=0;
                for(auto& level:sunInstances) level[i]=0;
                if(!counts[i]) continue;
                if(scratch.packed.size()<counts[i]) scratch.packed.resize(counts[i]);
                pack(i,scratch.packed.data(),scratch.casters);
                sceneryUpload.write(i,{scratch.packed.data(),counts[i]},mapped);
            }
        };
        try {
            const auto furniture=[&] {
                upload(sceneryScratch[2],Scene::bridgeDeck,Scene::sevenCard);
            };
            if(!buildings && !vegetation) furniture();
            else scene.prepareScenery([&] {
                if(buildings) upload(sceneryScratch[0],Scene::detailedHouse,Scene::solidTree);
            },[&] {
                if(!vegetation) return;
                upload(sceneryScratch[1],Scene::solidTree,Scene::bridgeDeck);
                upload(sceneryScratch[1],Scene::grassClose,Scene::lodCount);
            },furniture);
        } catch(...) {
            device->unmapMemory(*instanceMemory);
            uploadedInstances=~std::uint64_t{};
            throw;
        }
        device->unmapMemory(*instanceMemory);
        if(shadowProbe) ++shadowProbe->scenery;
    }

    void extractScenery(float split,float nearReach) {
        auto& geometry=extracted.geometry;
        auto& plan=geometry.scene;
        for(auto& list:geometry.scenery) list.clear();
        for(auto& list:plan.vehicles) list.clear();
        for(auto& list:plan.crowns) list.clear();
        plan.leafCount=instanceBuffer && !planetMode ? leafCount : 0;
        plan.leaves={modelStarts[Scene::leafQuad],modelSizes[Scene::leafQuad]};
        plan.crownIndices=crownIndices;
        if(planetMode) return;
        const auto select=[&](size_t list,const ModelCounts* casters,size_t lod,float from,float to) {
            if(!geometry.traffic.empty()) {
                auto& cars=plan.vehicles[list];
                if(!casters) {
                    for(int i=0;i<cardDesigns;++i) if(carCards[i].count) {
                        const auto k=Scene::sevenCard+i;
                        cars.push_back({{modelStarts[k],modelSizes[k]},carCards[i],true});
                    }
                }
                // Far traffic consists entirely of cards.
                if(from==0 && !geometry.vehicleBounds.empty()) {
                    const auto append=[&](const auto& groups,int base) {
                        for(size_t i=0;i<groups.size();++i) {
                            const auto [first,count]=groups[i];
                            if(!count) continue;
                            const auto& g=carGeometry[base+i];
                            cars.push_back({g.body,{first,count},false});
                            cars.push_back({g.wheel,{first+count,4*count},false});
                        }
                    };
                    if(casters) append(list==2 ? carBeams : carSun[lod],designs);
                    else append(carColour,0);
                }
            }
            if(!instanceBuffer) return;
            frame_adapter::scenery(geometry.scenery[list],scene.instances(),sceneryUpload,crowns,batchDistances,
                                    nearOnly,farOnly,casters,list>=3,lod,from,to,showingRoutes());
            // Coarser sun cascades already draw the complete light-facing card.
            if(lod!=0 || from!=0) return;
            for(size_t id=0;id<crowns.size();++id) {
                const auto& batch=crowns[id];
                const size_t model=Scene::solidTree+id;
                const uint32_t trees=casters ? (*casters)[model] : batch.trees;
                if(!trees || !batch.retained) continue;
                if(trees>batch.trees || batch.retained>batch.blades)
                    throw std::runtime_error("Invalid crown draw range");
                if(!casters && (batchDistances[model].y<from || batchDistances[model].x>to)) continue;
                plan.crowns[list].push_back({batch.bladeOffset,batch.treeOffset,trees,batch.retained});
            }
        };
        select(0,nullptr,0,0,nearReach);
        select(1,nullptr,0,split,std::numeric_limits<float>::max());
        if(!frameLighting.vehicles.empty()) select(2,&beamInstances,0,0,0);
        if(frameLighting.lightDirection.z>0)
            for(size_t i=0;i<sunInstances.size();++i) select(3+i,&sunInstances[i],i,0,0);
    }

    bool extractGround(uint32_t elements,float nearReach) {
        auto& geometry=extracted.geometry;
        auto& plan=geometry.scene;
        plan.terrain.clear();
        geometry.routes.clear();
        routeBindings.clear();
        castingRouteLayers.clear();
        if(!routeBuffers.empty() && !showingRoutes() && !routeFrames.terrainOnly()) {
            // Keep the layer number stable even if a revision is out of range.
            for(const auto& item:visibleRoutes) {
                const auto& entry=routeBuffers.at(item.get());
                const double dx=item->centre.x*test_stand::unitsPerMeter-rayEye.x;
                const double dy=item->centre.y*test_stand::unitsPerMeter-rayEye.y;
                const bool distant=!routeBindings.empty() &&
                    std::hypot(dx,dy)>scene.terrainRadius()+2*item->radius*test_stand::unitsPerMeter;
                if(!entry.buffer || distant) {
                    routeBindings.push_back({});
                    continue;
                }
                // Omit ground-only uploads once, before visiting any light.
                const auto& slice=*entry.upload.slice;
                if(!slice.pavement.casters.empty() || !slice.trim.casters.empty() || !slice.structures.casters.empty())
                    castingRouteLayers.push_back(uint32_t(routeBindings.size()));
                routeBindings.push_back({entry.allocation.destination.id,*entry.buffer,
                                         entry.upload.indexOffset(),entry.upload.prismOffset()});
            }
        }
        bool drewRoutes=false;
        const auto select=[&](render::GroundDraw& out,const CameraPush& view,DrawRange rows,
                              bool surface=false,bool nearField=false) {
            const route_draw::RouteFrustum frustum(view.viewProjection,view.eye);
            out.routes.first=uint32_t(geometry.routes.size());
            // Far colour uses terrain paint for roads and railways.
            const auto collect=[&](uint32_t id) {
                const auto& draw=routeBuffers.at(visibleRoutes[id].get()).upload;
                frame_adapter::routes(geometry.routes,routeBindings[id].mesh,id,draw,frustum,!surface);
            };
            if(!surface) {
                for(auto id:castingRouteLayers) collect(id);
            } else if(nearField) {
                for(uint32_t id=0;id<routeBindings.size();++id) if(routeBindings[id].buffer) {
                    drewRoutes=true;
                    collect(id);
                }
            }
            out.routes.count=uint32_t(geometry.routes.size())-out.routes.first;
            out.terrain.first=uint32_t(plan.terrain.size());
            groundRanges.visible(frustum,[&](uint32_t first,uint32_t count) {
                plan.terrain.push_back({first,count});
            },rows.first,rows.first+rows.count);
            out.terrain.count=uint32_t(plan.terrain.size())-out.terrain.first;
        };
        for(auto& face:geometry.depth.views)
            if(face.terrain.count) select(face.ground,face.camera,face.terrain);
        if(!planetMode && elements) {
            select(plan.farView.ground,plan.farView.camera,{0,elements},true);
            if(const auto [row,count]=scene.shadowTerrain(rayEye.y,nearReach); count)
                select(plan.nearView.ground,plan.nearView.camera,{row,count},true,true);
        }
        return drewRoutes;
    }

    struct PrismInput {
        using Prism=route_inspection::Prism;
        vk::VertexInputBindingDescription binding{0,sizeof(Prism),vk::VertexInputRate::eInstance};
        std::array<vk::VertexInputAttributeDescription,9> attributes;
        PrismInput() {
            for(uint32_t i=0;i<8;++i)
                attributes[i]=vk::VertexInputAttributeDescription(i,0,vk::Format::eR32G32B32Sfloat,
                    uint32_t(offsetof(Prism,corners)+i*sizeof(Vector3)));
            attributes[8]=vk::VertexInputAttributeDescription(8,0,vk::Format::eR32G32B32A32Sfloat,offsetof(Prism,material));
        }
        vk::PipelineVertexInputStateCreateInfo inputs() const {
            return {{},1,&binding,uint32_t(attributes.size()),attributes.data()};
        }
    };

    vk::UniquePipeline createScenePipeline(const Swapchain& target, vk::ShaderModule fragment, SceneBlend mode,
                                           vk::RenderPass renderPass, vk::PipelineLayout layout, uint32_t subpass = 0,
                                           ScenePass pass = ScenePass::general) const {
        const vk::VertexInputBindingDescription binding(0, sizeof(SceneVertex), vk::VertexInputRate::eVertex);
        const std::array attribute{
            vk::VertexInputAttributeDescription(0, 0, vk::Format::eR32G32B32Sfloat, offsetof(SceneVertex, position)),
            vk::VertexInputAttributeDescription(1, 0, vk::Format::eR32G32B32Sfloat, offsetof(SceneVertex, normal)),
            vk::VertexInputAttributeDescription(2, 0, vk::Format::eR32G32B32A32Sfloat, offsetof(SceneVertex, material)),
            vk::VertexInputAttributeDescription(3, 0, vk::Format::eR32Uint, offsetof(SceneVertex, part))};
        const vk::PipelineVertexInputStateCreateInfo inputs({}, 1, &binding, uint32_t(attribute.size()), attribute.data());
        return createPipeline(target, renderPass, *vertexShader, fragment, layout, inputs, vk::CullModeFlagBits::eBack,
                              mode != SceneBlend::alphaLayer, mode, subpass, pass);
    }

    // The depth pre-pass only needs the nearest moving surface: shutter weight is shared by the whole
    // sub-frame at each pixel, and if static geometry hides the nearest mover then it also hides the rest.
    vk::UniquePipeline createPropellerPipeline(const Swapchain& target, bool colorPass) const {
        const std::array shaderStages{
            vk::PipelineShaderStageCreateInfo({}, vk::ShaderStageFlagBits::eVertex, *propellerVertexShader, "main"),
            vk::PipelineShaderStageCreateInfo({}, vk::ShaderStageFlagBits::eFragment, *propellerFragmentShader, "main")};
        const vk::VertexInputBindingDescription binding(0, sizeof(SceneVertex), vk::VertexInputRate::eVertex);
        const std::array attribute{
            vk::VertexInputAttributeDescription(0, 0, vk::Format::eR32G32B32Sfloat, offsetof(SceneVertex, position)),
            vk::VertexInputAttributeDescription(1, 0, vk::Format::eR32G32B32Sfloat, offsetof(SceneVertex, normal)),
            vk::VertexInputAttributeDescription(2, 0, vk::Format::eR32G32B32A32Sfloat, offsetof(SceneVertex, material)),
            vk::VertexInputAttributeDescription(3, 0, vk::Format::eR32Uint, offsetof(SceneVertex, part))};
        const vk::PipelineVertexInputStateCreateInfo inputs({}, 1, &binding, uint32_t(attribute.size()), attribute.data());
        const vk::PipelineInputAssemblyStateCreateInfo triangles({}, vk::PrimitiveTopology::eTriangleList);
        const vk::Viewport viewport(0, 0, float(target.extent.width), float(target.extent.height), partition.boundary, 1);
        const vk::Rect2D scissor({0, 0}, target.extent);
        const vk::PipelineViewportStateCreateInfo region({}, 1, &viewport, 1, &scissor);
        const vk::PipelineRasterizationStateCreateInfo raster({}, VK_FALSE, VK_FALSE, vk::PolygonMode::eFill,
                                                              vk::CullModeFlagBits::eBack,
                                                              vk::FrontFace::eCounterClockwise, VK_FALSE, 0, 0, 0, 1);
        const vk::PipelineMultisampleStateCreateInfo samples({}, vk::SampleCountFlagBits::e1);
        const vk::PipelineDepthStencilStateCreateInfo depth({}, VK_TRUE, colorPass ? VK_FALSE : VK_TRUE,
                                                            colorPass ? vk::CompareOp::eEqual : vk::CompareOp::eGreater);
        const auto channels = vk::ColorComponentFlagBits::eR | vk::ColorComponentFlagBits::eG
                              | vk::ColorComponentFlagBits::eB | vk::ColorComponentFlagBits::eA;
        const vk::PipelineColorBlendAttachmentState attachment(
            VK_TRUE, vk::BlendFactor::eOne, vk::BlendFactor::eOne, vk::BlendOp::eAdd, vk::BlendFactor::eOne,
            vk::BlendFactor::eOne, vk::BlendOp::eAdd, colorPass ? channels : vk::ColorComponentFlags{});
        const vk::PipelineColorBlendStateCreateInfo blend({}, VK_FALSE, vk::LogicOp::eCopy, 1, &attachment);
        auto result = device->createGraphicsPipelineUnique({},
            {{}, colorPass ? 2u : 1u, shaderStages.data(), &inputs, &triangles, nullptr, &region, &raster,
             &samples, &depth, &blend, nullptr, *propellerPipelineLayout, *target.propellerRenderPass});
        check(result.result, "Create propeller motion blur pipeline");
        return std::move(result.value);
    }

    vk::UniquePipeline createCharacterPipeline(const Swapchain& target, vk::ShaderModule vertex,
                                               vk::ShaderModule fragment, vk::CullModeFlags cull) const {
        const vk::VertexInputBindingDescription binding(0, sizeof(CharacterVertex), vk::VertexInputRate::eVertex);
        const std::array attribute{
            vk::VertexInputAttributeDescription(0, 0, vk::Format::eR32G32B32Sfloat, offsetof(CharacterVertex, position)),
            vk::VertexInputAttributeDescription(1, 0, vk::Format::eR32G32B32Sfloat, offsetof(CharacterVertex, normal)),
            vk::VertexInputAttributeDescription(2, 0, vk::Format::eR32G32Sfloat, offsetof(CharacterVertex, u))};
        const vk::PipelineVertexInputStateCreateInfo inputs({}, 1, &binding, uint32_t(attribute.size()), attribute.data());
        return createPipeline(target, *target.sceneRenderPass, vertex, fragment, *characterPipelineLayout, inputs, cull);
    }

    scene_depth::LocalView localView(Vector3 eye) const {
        return frame_adapter::localView(scene,eye);
    }

    // Only the pose depends on the mount. Resolve it before building the
    // scene so its LOD tests see the same eye as the GPU, even mid-glide.
    void positionCamera(const SceneState<float>& state,const hangar::Hall& hall) {
        constexpr float units=test_stand::unitsPerMeter;
        rayAspect=float(frame->extent.width)/frame->extent.height;
        if(freeCamera) {
            if(trainInspection) {
                workshop::CameraPose pose{freeEye,Vector3Add(freeEye,Vector3Scale(freeForward,12*units))};
                if(trainInspection->advance(scene.railwayAtlas(),uiInput.seconds,pose)) {
                    freeEye=pose.eye;
                    freeEye.z=std::max(freeEye.z,scene.cameraFloor(freeEye,1));
                    freeForward=Vector3Normalize(Vector3Subtract(pose.focus,freeEye));
                    freeYaw=std::atan2(freeForward.y,freeForward.x);
                    freePitch=std::asin(std::clamp(freeForward.z,-1.f,1.f));
                } else {
                    trainInspection.reset();
                    updateTitle();
                }
            }
            rayEye=freeEye;
            cameraUp={0,0,1};
            cameraReady=true;
            return;
        }

        Vector3 eye, up{0,0,1};
        if(!planetMode && scene.truck.driving) {
            target=Vector3Add(scene.truckPosition(),{0,0,.5f*scene.truck.spec().height*units});
            eye=Vector3Add(target,Vector3Scale(truckCamera.arm(scene.truck.heading),truckCamera.zoom*units));
            const float wall=(hall.aft_m-.45f)*units;
            if(scene.workshopVisible() && target.x<wall && eye.x>wall && std::abs(eye.y)<hall.halfWidth_m*units)
                eye=Vector3Lerp(target,eye,(wall-target.x)/(eye.x-target.x));
            eye.z=std::max(eye.z,scene.cameraFloor(eye,.55f));
            target.z+=truckCamera.focusLift()*Vector3Distance(eye,target);
        } else if(!planetMode && scene.boat.aboard) {
            const auto& b=scene.boat;
            // Keep the focus aboard, with a damped fraction of deck roll.
            const auto mount=b.rotation(.42f);
            up=Vector3Transform({0,0,1},mount);
            const auto boat=scene.boatPosition();
            const auto focus=Vector3Transform({-std::min(.9f,.38f*b.shaft),0,.53f},mount);
            target=Vector3Add(boat,Vector3Scale(focus,units));
            const float distance=boatCamera.zoom*units;
            eye=Vector3Add(target,Vector3Scale(Vector3Transform(boatCamera.arm(),mount),distance));
            eye.z=std::max({eye.z,boat.z+.32f*units,scene.terrainHeightAt(eye)+.32f*units});
            target.z+=boatCamera.focusLift()*distance;
        } else {
            if (!anchorAvailable(anchor)) setAnchor(nextAnchor(anchor));
            const auto active=station();
            if (!planetMode && active) {
                const auto& surface=surfaces[*active];
                target=surface.center;
                const float fit=std::max(surface.height,surface.width/rayAspect);
                const auto direction=Vector3Normalize(Vector3Add(surface.normal(),{0,-.07f,.10f}));
                eye=Vector3Add(target,Vector3Scale(direction,fit/(2*std::tan(halfFov)*.83f)));
            } else {
                if(planetMode) target={};
                else if(!floorDrag) {
                    const auto center=state.layout ? test_stand::blockCentre_m(*state.layout) : LayoutPoint<float>{};
                    Vector3 goal=Vector3Scale({center[0],center[1],center[2]},units);
                    if(anchor==Anchor::engineer) goal=scene.getEngineerFocus();
                    if(anchor==Anchor::obstacle) goal=scene.getFlowObstacleFocus().value_or(goal);
                    target=cameraReady ? Vector3Lerp(target,goal,1-std::exp(-uiInput.seconds/.1f)) : goal;
                }
                const float distance=zoom/std::min(1.f,rayAspect);
                eye=Vector3Add(target,{distance*std::cos(elevation)*std::cos(azimuth),
                                       distance*std::cos(elevation)*std::sin(azimuth),
                                       distance*std::sin(elevation)});
            }
            // Slide the hangar camera in towards its focus at walls and roof.
            if(!planetMode) {
                const std::array<float,3> low{(hall.aft_m+.5f)*units,(-hall.halfWidth_m+.5f)*units,
                                              (hall.floor_m+.3f)*units};
                const std::array<float,3> high{(hall.fore_m-.5f)*units,(hall.halfWidth_m-.5f)*units,
                                               (hall.floor_m+hall.eaves_m-.3f)*units};
                const std::array<float, 3> from{target.x, target.y, target.z}, to{eye.x, eye.y, eye.z};
                float reach = 1;
                for (int a = 0; a < 3; ++a) {
                    const float run = to[a] - from[a];
                    if (high[a] > low[a] && from[a] > low[a] && from[a] < high[a]) {
                        if (to[a] > high[a] && run > 0) {
                            reach = std::min(reach, (high[a] - from[a]) / run);
                        } else if (to[a] < low[a] && run < 0) {
                            reach = std::min(reach, (low[a] - from[a]) / run);
                        }
                    }
                }
                eye = Vector3Lerp(target, eye, std::max(reach, 0.05f));
            }
        }
        cameraUp=Vector3Normalize(Vector3Lerp(cameraUp,up,1-std::exp(-uiInput.seconds*12.f)));
        const auto pose=cameraMotion.advance({eye,target},uiInput.seconds);
        rayEye=pose.eye;
        target=pose.focus;
        cameraReady=!cameraMotion.moving();
    }

    render::DisplayCamera displayedCamera() {
        // A terrain worker can publish new ground or rebase a flight in build().
        if(freeCamera) {
            rayEye=scene.observerPosition();
            if(trainInspection) trainInspection->translate(Vector3Subtract(rayEye,freeEye));
            rayEye.z=std::max(rayEye.z,scene.cameraFloor(rayEye,1));
            freeEye=rayEye;
        } else if(scene.truck.driving && !planetMode)
            rayEye.z=std::max(rayEye.z,scene.cameraFloor(rayEye,.55f));
        rayForward=Vector3Normalize(freeCamera ? freeForward : Vector3Subtract(target,rayEye));
        auto base=partition.boundary==scene_depth::fixed.boundary ? scene_depth::fixed : scene_depth::floating;
        // Put both frusta inside the small offline terrain fixture.
        if(checkSplit()) base.split_m=48.f;
        const auto view=frame_adapter::camera(scene,rayEye,rayForward,cameraUp,target,halfFov,
                                               frame->extent.width,frame->extent.height,base,planetMode);
        const auto& c=view.clusters;
        rayRight={c.right.x,c.right.y,c.right.z};
        rayUp={-c.down.x,-c.down.y,-c.down.z};
        if(!planetMode) {
            if(partition.split_m!=view.splitMeters) uploadedInstances=~std::uint64_t{};
            partition.split_m=view.splitMeters;
        }
        cameraFar=view.farPlane;
        return view;
    }

    void draw(const SceneState<float>& state, GUI& gui, const DashboardData& data, CFD_simulation* airflow) {
        const bool timing=gui.frameMonitor.debug;
        const auto start=timing ? glfwGetTime() : 0.;
        canUndo = data.canUndo;
        canRedo = data.canRedo;
        if (profiling != data.capture.active()) {
            profiling = data.capture.active();
            if (profiling && (anchor == Anchor::console || anchor == Anchor::desk)) setAnchor(Anchor::engine);
            panelCapture = chromeCapture = dragging = false;
            dialogue.dismiss();
        }
        if (!pendingAvatar.empty()) {
            loadPendingAvatar();
        }
        if (!havePreviousState || state.model != viewModel) {
            viewModel = state.model;
            const auto stand = test_stand::layout(viewModel);
            standZoom = stand.cameraDistance_m * test_stand::unitsPerMeter;
            if (!havePreviousState) {
                // Establish the workshop only on entry. The small bench sits
                // lower, so a shallower angle keeps the console in frame.
                if (viewModel == SceneModel::singleTwoStroke) elevation = 0.30f;
                zoom = std::max(5.7f, stand.cameraDistance_m + 1.5f) * test_stand::unitsPerMeter;
            } else {
                zoom = anchorZoom(anchor);
            }
        }
        int width, height;
        glfwGetFramebufferSize(window.get(), &width, &height);
        if (width <= 0 || height <= 0) {
            if(drawable.ready()) report(drawable.suspend(presentedFrames+1));
            return;
        }
        if (!frame || !drawable.matches(width,height)) {
            collectPresent(gui);
            refreshSwapchain=false;
            resize(width, height);
            if (!frame) {
                return;
            }
        }
        const float diameter = state.propellerDiameter_m > 0 ? state.propellerDiameter_m : 2.1f;
        const auto hall = hangar::hall(state.model, diameter);
        const float floor = hall.floor_m;
        const auto stand = test_stand::layout(state.model);
        surfaces = {workshop::surface(workshop::Station::console, stand, floor),
                    workshop::surface(workshop::Station::desk, stand, floor),
                    workshop::surface(workshop::Station::radio, stand, floor),
                    workshop::surface(workshop::Station::deliveries, stand, floor)};
        positionCamera(state,hall);
        const auto levels=sun_shadow::levels(test_stand::unitsPerMeter,scenery.minimumFps>60);
        if(cascades.back().radius!=levels.back().radius) {
            cascades=levels;
            uploadedInstances=~std::uint64_t{}; // Reclassify every cached shadow caster.
        }
        auto ranges=scenery;
        ranges.quality=adaptiveRange.quality();
        ranges.limitMeshes(partition.split_m);
        scene.setObjectRanges(ranges);
        scene.setObserver(planetMode ? Vector3{} : rayEye,freeCamera,arrival ? std::nullopt : preloadTarget());
        if(arrival) {
            arrival->setRouteParameters(scene.routeParameters());
            arrival->prepareArrival(uiInput.seconds);
        }
        if(testHangarExit && presentedFrames%60==0)
            std::fprintf(stderr,"[exit] frame %llu time %.2f x %.2f z %.2f forward %.2f terrain %llu quality %.4f traffic %zu\n",
                static_cast<unsigned long long>(presentedFrames),baselineTime,rayEye.x/test_stand::unitsPerMeter,
                rayEye.z/test_stand::unitsPerMeter,freeForward.x,static_cast<unsigned long long>(scene.terrainRevision()),
                ranges.quality,scene.roadTraffic().size());
        const float diagonal=std::tan(halfFov)*std::hypot(1.f,rayAspect);
        scene.setTrafficView(Vector3Normalize(freeCamera ? freeForward : Vector3Subtract(target,rayEye)),
                             1.f/std::hypot(1.f,diagonal));
        const auto positioned=timing ? glfwGetTime() : 0.;
        Scene::BuildTimes stages;
        double railwayDrawMs=0;
        Scene::WorkshopDraw workshopDraw;
        {
            const auto candidate=scene.routeCandidate();
            const auto cached=routeBuffers.find(candidate.get());
            // CPU residency can outlive a GPU slice. A retired slot must
            // finish its refresh before it can become the live district.
            const auto& entry=cached!=routeBuffers.end() && cached->second.upload.slice ? cached->second : pendingRoutes;
            const auto& upload=entry.upload;
            const auto direction=Vector3Normalize(freeCamera ? freeForward : Vector3Subtract(target,rayEye));
            const bool eligible=candidate && !planetMode && upload.source==candidate && upload.slice &&
                entry.allocation.current(deviceGeneration,scene.routeOriginRevision()) &&
                route_draw::inRenderRange(*candidate,rayEye,direction,cameraFar,routeUnit) &&
                std::hypot(rayEye.x-upload.slice->centre.x,rayEye.y-upload.slice->centre.y)<250*routeUnit;
            scene.stageRouteUpload(eligible ? upload.ready() : nullptr,mainMenu);
        }
#if ENGINE_RAILWAY
        if(!scene.benchmarkWithoutTrains && !railwayBuffers && scene.trafficNetwork() && scene.trafficNetwork()->rail) {
            try {
                railwayBuffers=std::make_unique<trains::RailwayBuffers>(adapter,*device,queueFamily,railwayFamily);
            } catch(const std::runtime_error&) {
                if(!railwayFamily) throw;
                railwayFamily.reset();
                railwayBuffers=std::make_unique<trains::RailwayBuffers>(adapter,*device,queueFamily,std::nullopt);
            }
            scene.trainUpload=railwayBuffers->upload;
        }
#endif
        sceneBuilt=true;
        const auto& vertices = scene.build(state, airflow,uiInput.seconds,
            (!engineBaseline || liveEntry) && !freeCamera && !cameraMotion.moving(),timing ? &stages : nullptr,&workshopDraw);
        inspection=scene.routeInspection(routeView);
        const auto built=timing ? glfwGetTime() : 0.;
        const auto propellerStart = uint32_t(scene.getPropellerVertexStart());
        const auto meshCount = uint32_t(scene.getMeshVertexCount());
        const auto dustStart = uint32_t(scene.getDustVertexStart());
        const auto total = uint32_t(vertices.size());
        // Resolved blades and hub need real scene depth so smoke behind them stays hidden. Leave their
        // posed vertices in the opaque draw and upload only the remaining parts for shutter sampling.
        constexpr float radius = .75f;
        const float width_rad = bladeSection(state.bladeType, radius).chordFraction * state.propellerChordScale / radius;
        const auto rotorSize = uint32_t(scene.getRotorVertexCount());
        const auto solidRotor = camera.resolvesBlade(state.propellerSpeed_rad_s, width_rad) ? rotorSize : 0u;
        // In the chase camera draw the workshop machinery once at its
        // physical pose. Avoid repeating its exposure passes behind the cab.
        const bool chase=scene.truck.driving && !freeCamera;
        const auto parts=std::span(scene.getPropellerVertices());
        const auto moving = parts.subspan(chase ? parts.size() : solidRotor);
        const auto rotorVertices = chase ? 0u : rotorSize - solidRotor;
        const auto internalVertices = uint32_t(moving.size()) - rotorVertices;
        const auto budget = shutter::samples(rotorVertices, internalVertices);
        const auto partCount = uint32_t(std::max<std::size_t>(scene.getMovingPartCount(), 1));
        const auto glassStart = uint32_t(scene.getGlassVertexStart());
        const auto glassCount = total - glassStart;
        // Both layers span the same exposure. Only the internals use a coarser sample grid.
        const auto subframes = budget.exposureGrid;
        // The shutter in seconds: each row's tent window has a half-width h (stretched by 0.8 to 1.6 per pixel,
        // about the exposure on average); the rows' windows lie the readout apart from the top row (furthest
        // back) to the bottom; each pixel shifts its window at random by up to half the jitter.
        const float readout_s = std::max(camera.readout_s, 0.0f);
        const float softness = 2.5f * (1 - std::clamp(camera.definition, 0.0f, 1.0f));
        float window_s = std::max(camera.exposure_s, 0.0f) / 1.2f;
        // A rolling shutter without motion blur still spreads each window over a couple of sub-frames.
        window_s = std::max(window_s, 1.5f * readout_s / (float(subframes - 1) - 1.5f * (3.2f + softness)));
        const float jitter_s = softness * window_s;
        const float span_s = readout_s + 3.2f * window_s + jitter_s;
        shutter::Samples samples{};
        float subframePhase = 0;
        const double interval = havePreviousState ? state.time_s - previousState.time_s : 0.0;
        if (!mainMenu && !freeCamera && overlaysVisible && !profiling && !scene.boat.aboard && !scene.truck.driving) {
            if (!scene.getXRay() || !scene.getEngineerEnabled()) dialogue.endInspection();
            if (!scene.getEngineerEnabled() || !airflow || interval < 0 || state.model != previousState.model) {
                dialogue.resetWind();
            } else if (!data.paused && interval > 0) {
                const bool loaded = data.power_kW > .3f * data.ranges.powerMaximum_kW ||
                                    (data.throttle >= .5f && std::abs(data.propellerRPM) > 200);
                dialogue.wind(float(std::min(interval, .25)), scene.getEngineerWind_m_s(), loaded);
            }
            if (scene.getEngineerEnabled()) dialogue.atmosphere(data.air.pressure_kPa, data.air.temperature_C);
            dialogue.advance(std::clamp(uiInput.seconds, 0.f, .25f));
        }
        if (span_s > 0 && interval > 0 && interval < 0.5 && previousState.model == state.model && !moving.empty()) {
            std::uniform_real_distribution<float> unit(0, 1);
            const float u = unit(shutterJitter);
            samples = budget;
            subframePhase = u;
            // Keep each internal pose indexed by part ID, then pack the rotor poses
            // contiguously (only part zero). No per-cylinder work on rotor-only samples.
            const auto rotorBase = samples.internals * partCount;
            moments.resize(rotorBase + samples.rotor);
            // Each angle steps back at its speed, eased from now's to the previous frame's over the interval.
            const auto back = [&](float angle, float speed, float previousSpeed, double seconds, float f) {
                return angle - float(seconds) * (speed + 0.5f * (previousSpeed - speed) * f);
            };
            // Only the kinematic inputs are needed; the editor's graph and fluid snapshots are not sampled.
            SceneState<float> moment;
            moment.model = state.model;
            moment.layout = state.layout;
            moment.supercharger = state.supercharger;
            moment.starter = state.starter;
            const auto pose = [&](uint32_t k, uint32_t count) {
                const double fraction = k == 0 ? 0.0 : (k - 1 + u) / double(count - 1);
                const double seconds = span_s * fraction;
                const float f = float(std::min(1.0, seconds / interval));
                moment.block = state.block;
                moment.propellerAngle_rad = back(state.propellerAngle_rad, state.propellerSpeed_rad_s,
                                                 previousState.propellerSpeed_rad_s, seconds, f);
                for (int axis = 0; axis < 3; ++axis) {
                    moment.block.position_m[axis] += (previousState.block.position_m[axis] - state.block.position_m[axis]) * f;
                    moment.block.orientation_rad[axis] +=
                        (previousState.block.orientation_rad[axis] - state.block.orientation_rad[axis]) * f;
                }
                return std::pair{fraction, f};
            };
            for (uint32_t k = 0; k < samples.rotor; ++k) {
                const auto fraction = pose(k, samples.rotor).first;
                moments[rotorBase + k] = {MatrixToFloatV(scene.getPropellerTransform(moment)), float(fraction), {}};
            }
            for (uint32_t k = 0; k < samples.internals; ++k) {
                const auto [fraction, f] = pose(k, samples.internals);
                const double seconds = span_s * fraction;
                moment.crankCycleAngle_rad = back(state.crankCycleAngle_rad, state.crankshaftSpeed_rad_s,
                                                  previousState.crankshaftSpeed_rad_s, seconds, f);
                if (moment.supercharger && previousState.supercharger) {
                    moment.supercharger->impellerAngle_rad =
                        back(state.supercharger->impellerAngle_rad, state.supercharger->impellerSpeed_rad_s,
                             previousState.supercharger->impellerSpeed_rad_s, seconds, f);
                }
                if (moment.starter && previousState.starter) {
                    moment.starter->flywheelAngle_rad =
                        back(state.starter->flywheelAngle_rad, state.starter->flywheelSpeed_rad_s,
                             previousState.starter->flywheelSpeed_rad_s, seconds, f);
                }
                scene.getMovingPartTransforms(moment, partTransforms);
                for (uint32_t part = 0; part < partCount && part < partTransforms.size(); ++part) {
                    moments[std::size_t(k) * partCount + part] = {MatrixToFloatV(partTransforms[part]), float(fraction), {}};
                }
            }
        }
        const bool blurring = samples.rotor || samples.internals;
        previousState = state;
        havePreviousState = true;
        // Selection only writes CPU batches. Overlap it with the previous
        // submission, keeping writes to in-use ranges behind the fence.
        extracted.id=presentedFrames+1;
        extracted.device=deviceGeneration;
        extracted.extentGeneration=drawable.current().extentGeneration;
        extracted.origin=scene.routeOriginRevision();
        extracted.width=frame->extent.width;
        extracted.height=frame->extent.height;
        extracted.camera=displayedCamera();
        const auto& displayCamera=extracted.camera;
        CameraPush camera{MatrixToFloatV(displayCamera.nearProjection),{rayEye.x,rayEye.y,rayEye.z,displayCamera.nearPlane}};
        const auto selectStart=timing ? glfwGetTime() : 0.;
        if(!planetMode) scene.selectScenery(rayEye,ranges,&displayCamera.selection);
        const auto streamStart=timing ? glfwGetTime() : 0.;
        buildPanels(data,gui);
        constexpr auto stride=sizeof(SceneVertex);
        static_assert(stride%sizeof(uint32_t)==0);
        const auto indexStart=(vertices.size()+moving.size())*stride;
        const auto indices=workshopDraw.exhaustIndices;
        const auto bytes=indexStart+indices.size_bytes();
        const auto sortedStart=uint32_t(scene.getSortedGlassStart());
        // One graphics submission in flight. If the unused part of the
        // coherent buffer fits the next frame, fill it while the GPU reads
        // the other range. Large frames reuse the full allocation after
        // the fence. No extra VRAM or second frame of input latency.
        const vk::DeviceSize spare=bytes<=vertexBegin ? 0 : vertexEnd;
        const bool early=bytes && bytes<=vertexCapacity-spare;
        const vk::DeviceSize vertexOffset=early ? spare : 0;
        // The large workshop stream can copy while we prepare the UI,
        // scenery and glass order. Only use the spare range before the
        // fence. A growing buffer must be remapped before starting a copy.
        std::future<void> vertexCopy;
        const auto copyOpaque=[&] {
            const auto length=sortedStart*stride;
            if(!length) return;
            auto* dst=vertexMapped+vertexOffset;
            if(length<8*1024*1024) std::memcpy(dst,vertices.data(),length);
            else vertexCopy=std::async(std::launch::async,[dst,src=vertices.data(),length] {
                std::memcpy(dst,src,length);
            });
        };
        if(early) copyOpaque();
        const auto waitStart=timing ? glfwGetTime() : 0.;
        if(compareViews && timing)
            std::fprintf(stderr,"[stream-ms] %.4f %zu %d\n",1000*(waitStart-streamStart),bytes,int(early));
        // Keep processing close and focus events even when the previous
        // frame stalls. Never reset a pending fence or reuse its buffers.
        const auto waiting=[&] {
            glfwPollEvents();
            return !glfwWindowShouldClose(window.get());
        };
        collectPresent(gui);
        if(std::exchange(refreshSwapchain,false)) {
            resize(width,height);
            return;
        }
        auto fence=device->waitForFences(*finished,VK_TRUE,gpuWaitSliceNs);
        while(fence==vk::Result::eTimeout) {
            if(!waiting()) return;
            fence=device->waitForFences(*finished,VK_TRUE,gpuWaitSliceNs);
        }
        check(fence,"Wait for Vulkan render");
        finishShadowProbe();
        railwayFlight=scene.trainSlice;
        if(railwayFlight && (!railwayBuffers || railwayFlight->generation!=railwayBuffers->upload->generation))
            railwayFlight.reset();
        if(!reference) routeFrames.save(*device);
        if(replayProbe) {
            std::fprintf(stderr,"[recovery-upload] replay device=%llu frame=%llu tick=%llu seconds=%.6f\n",
                static_cast<unsigned long long>(deviceGeneration),static_cast<unsigned long long>(presentedFrames+1),
                static_cast<unsigned long long>(scene.truck.engineSteps),uiInput.seconds);
            replayProbe=false;
        }
        if(uploadFault) simulateUploadLoss();
        updateRouteBuffers();
        const auto waited=timing ? glfwGetTime() : 0.;
        if(timing) {readTimings();readProbe();}
        else pendingProbe={};
        const auto acquireStart=timing ? glfwGetTime() : 0.;
        uint32_t index = 0;
        auto acquisition=device->acquireNextImageKHR(*frame->swapchain,gpuWaitSliceNs,*acquired,{},&index);
        while(acquisition==vk::Result::eTimeout || acquisition==vk::Result::eNotReady) {
            if(!waiting()) return;
            acquisition=device->acquireNextImageKHR(*frame->swapchain,gpuWaitSliceNs,*acquired,{},&index);
        }
        const auto acquireEnd=timing ? glfwGetTime() : 0.;
        if (acquisition == vk::Result::eErrorOutOfDateKHR) {
            resize(width, height);
            return;
        }
        if (acquisition != vk::Result::eSuboptimalKHR) {
            check(acquisition, "Acquire Vulkan swapchain image");
        }
        if(bytes && !early) {
            ensureVertexCapacity(bytes);
            copyOpaque();
        }

        const auto& grassWeather=scene.getWeather();
        const auto breeze=scene.boat.water.breeze;
        const float east=grassWeather.valid ? grassWeather.windEast_m_s : breeze.x;
        const float north=grassWeather.valid ? grassWeather.windNorth_m_s : breeze.y;
        // Integrate frequency, rather than multiplying a changing wind
        // speed by absolute time (which makes the blades flicker).
        // Trees use quarter-speed harmonics of the grass gust clock.
        grassPhase=std::fmod(grassPhase+uiInput.seconds*(1.9f+.48f*std::hypot(east,north)),8.f*PI);
        camera.grassWind={east,north,grassPhase,test_stand::unitsPerMeter};
        const float reach=ranges.grassReach();
        camera.grassVehicle={0,0,reach,0};
        if(!planetMode && scene.activeTruckVisible()) {
            const auto& t=scene.truck;
            camera.grassVehicle={t.x,t.y,reach*std::cos(t.heading),reach*std::sin(t.heading)};
            camera.grassAxles={t.axleX(0),t.axles[0].halfSpan(),t.speed,t.body.z};
        }
        const auto selectionStart=timing ? glfwGetTime() : 0.;
        const auto beforeSelection=uploadedInstances;
        planLighting();
        if (!planetMode) {
            uploadScenery();
            uploadLeaves(data.paused ? 0.f : uiInput.seconds,{east,north});
        }
        const auto selected=timing ? glfwGetTime() : 0.;
        const auto sceneryTime=(streamStart-selectStart)+(selected-selectionStart);
        if(timing) {
            frameCosts.sceneMs+=1000*(built-start);
            frameCosts.waitMs+=1000*(waited-waitStart);
            frameCosts.sceneryMs+=1000*sceneryTime;
            frameCosts.uploads+=beforeSelection!=uploadedInstances;
            ++frameCosts.frames;
        }
        const float split=displayCamera.split;
        const bool inspect = !mainMenu && !assemblyDesk && !gui.placeSearch.active;
        if (inspect) {
            if(!carousel.contains(inventory::Item::compass)) compass={};
            if(!carousel.contains(inventory::Item::bible)) bible.book={};
            else bible.advance(uiInput.seconds);
            if(chart.open && !carousel.contains(inventory::Item::map)) {
                paperChart={};
                chart.toggle(chartPosition());
            }
            // When switching directly from the map, wait for the paper
            // to fold away before raising the compass.
            if(!chart.open || !compass.isRaised()) compass.advance(uiInput.seconds,rayForward);
            if(chart.open) {
                const auto velocity=travelVelocity();
                const Vector3 flow{east-velocity.x,north-velocity.y,0};
                paperChart.advance(uiInput.seconds,inventory::inView(flow,rayRight,rayUp,rayForward));
                // Keep the live print until the last fold leaves the screen.
                if(!paperChart.visible()) {
                    railMap.cancel();
                    chart.toggle(chartPosition());
                }
            }
        }
        createUi(data, gui);
        if(enteringHangar && !cameraMotion.moving()) enteringHangar=false;
        if(!mainMenu && !scene.remoteFlight() && !scene.offshoreFrame() &&
           (enteringHangar || (journey && !journey->presented))) {
            // Briefly mask an opaque surface crossing along the flight path.
            const auto eye=Vector3Scale(rayEye,1.f/test_stand::unitsPerMeter);
            const float distance=workshop::hangarSurfaceDistance(hall,eye);
            if(distance<1.5f) {
                workshop_ui::Frame scope(chromeCanvas,uiInput);
                const auto alpha=uint8_t(255*world::travel::ease(1-distance/1.5));
                workshop_ui::rectangle({0,0,chromeWidth,chromeHeight},{15,21,24,alpha});
            }
        }
        if(!mainMenu && glfwGetTime()<travelErrorUntil) {
            workshop_ui::Frame scope(chromeCanvas,uiInput);
            workshop_ui::rectangle({18,70,chromeWidth-36,36},{29,36,38,235});
            workshop_ui::text(travelError.c_str(),{30,79},16,copper);
        }
        const auto beforeInspection=chromeCanvas.vertices.size();
        if(routeView!=route_inspection::View::normal && !planetMode && !mainMenu) {
            workshop_ui::Frame scope(chromeCanvas,uiInput);
            auto vector=[](Vector3 v){return world::routes::Vec{v.x,v.y,v.z};};
            const route_inspection::Camera pose{vector(rayEye)*(1./test_stand::unitsPerMeter),
                vector(rayRight),vector(rayUp),vector(rayForward),
                chromeHeight*.5/std::tan(halfFov),chromeWidth,chromeHeight};
            route_inspection::display(routeView,inspection,pose);
            placementPanel.draw(scene,inspection,routeView,chromeMouse());
        }
        if(testRoutes) {
            const auto* snapshot=scene.routeSnapshot();
            const int state=10*testRouteStep+(showingRoutes()?2:snapshot?1:0);
            if(routeDestination && (presentedFrames%30==0 || state!=reportedRoute)) {
                const auto stats=scene.routeStatistics();
                const auto candidate=scene.routeCandidate();
                const auto* active=scene.publishedRoutes();
                std::fprintf(stderr,"[sharp-preload] t=%.2f ready=%zu total=%zu bytes=%zu promoted=%zu\n",
                    baselineTime,stats.sharpAreas,stats.sharpTotal,stats.sharpBytes,stats.sharpPromotions);
                using View=route_inspection::View;
                const auto curves=scene.routeInspection(View::curves);
                std::fprintf(stderr,"[stage-ready] t=%.2f curves=%d local=%d volumes=%d sharp=%d rounded=%d fill=%d active=%d\n",
                    baselineTime,int(curves.ready),int(curves.data!=nullptr),int(scene.routeInspection(View::volumes).ready),
                    int(scene.routeInspection(View::sharp).ready),int(scene.routeInspection(View::rounded).ready),
                    int(scene.routeInspection(View::fill).ready),int(active!=nullptr));
                std::fprintf(stderr,"[travel] t=%.2f eye=%.1f,%.1f terrain=%llu mode=%d jobs=%llu done=%llu cancelled=%llu deferred=%d active=%d current=%d faces=%zu inspection=%zu status=%s radius=%.0f\n",
                    baselineTime,rayEye.x/test_stand::unitsPerMeter,rayEye.y/test_stand::unitsPerMeter,
                    static_cast<unsigned long long>(scene.terrainRevision()),int(routeView),
                    static_cast<unsigned long long>(stats.submitted),static_cast<unsigned long long>(stats.completed),
                    static_cast<unsigned long long>(stats.cancelled),int(stats.deferred),int(active!=nullptr),
                    int(active && active==candidate.get()),routeBuffers.contains(active)?routeBuffers.at(active).upload.indexCount()/3:0,
                    chromeCanvas.vertices.size()-beforeInspection,
                    !candidate?"pending":!candidate->reason.empty()?candidate->reason.c_str():
                    !candidate->product?candidate->productFailure.c_str():"ready",active?active->radius:0.);
            }
            if(state!=reportedRoute) {
                reportedRoute=state;
                std::fprintf(stderr,"[inspection] step=%d mode=%d revision=%llu vertices=%zu state=%s\n",
                    testRouteStep,int(routeView),static_cast<unsigned long long>(scene.terrainRevision()),
                    chromeCanvas.vertices.size()-beforeInspection,
                    (showingRoutes() || route_inspection::statusOnly(routeView))?"ready":
                    snapshot?snapshot->reason.c_str():routeView==route_inspection::View::normal?"off":"pending");
                const auto stats=scene.routeStatistics();
                std::fprintf(stderr,"[placement] submitted=%llu completed=%llu cancelled=%llu reused=%llu "
                    "ground_hits=%llu source_hits=%llu curve_hits=%llu curve_builds=%llu "
                    "evictions=%llu retained_bytes=%zu active_bytes=%zu peak_solve_bytes=%zu pending_upload_bytes=%zu\n",
                    static_cast<unsigned long long>(stats.submitted),static_cast<unsigned long long>(stats.completed),
                    static_cast<unsigned long long>(stats.cancelled),static_cast<unsigned long long>(stats.reused),
                    static_cast<unsigned long long>(stats.groundHits),static_cast<unsigned long long>(stats.sourceHits),
                    static_cast<unsigned long long>(stats.curveHits),static_cast<unsigned long long>(stats.curveBuilds),
                    static_cast<unsigned long long>(stats.evictions),stats.cacheBytes,stats.activeBytes,
                    stats.peakSolveBytes,stats.pendingUploadBytes);
            }
        }
        if(inspect && compass.isRaised() && !browsing() && overlaysVisible) {
            workshop_ui::Frame scope(chromeCanvas,uiInput);
            const float x=chromeWidth*.5f-54;
            workshop_ui::text("ESC  STOW",{x+2,79},16,{15,29,30,225});
            workshop_ui::text("ESC  STOW",{x,77},16,{255,238,200,255});
        }
        if (overlaysVisible || mainMenu || assemblyDesk) {
            workshop_ui::Frame scope(chromeCanvas, uiInput);
            gui.drawFrameStats();
        }
        uploadUi();
        // The previous submission has retired. Footings and layout changes
        // can invalidate the building even if its vertex count stays constant.
        const auto hallCount=uint32_t(workshopDraw.building.size());
        if(hallCount && (!hallBuffer || hallRevision!=workshopDraw.revision)) {
            const auto size=hallCount*stride;
            if(size>hallCapacity) {
                std::tie(hallBuffer,hallMemory)=hostBuffer(size,vk::BufferUsageFlagBits::eVertexBuffer,nullptr,true);
                hallCapacity=size;
            }
            std::memcpy(device->mapMemory(*hallMemory,0,size),workshopDraw.building.data(),size);
            device->unmapMemory(*hallMemory);
            hallRevision=workshopDraw.revision;
            if(compareViews) std::fprintf(stderr,"[hall-upload] %zu\n",size);
        }
        glassDrawOrder.clear();
        // Non-overlapping water cells need no per-frame triangle sort.
        // They are behind the workshop's transparent cutaway.
        if (sortedStart < total) {
            const auto& vp = camera.viewProjection.v;
            const Vector3 forward{vp[3], vp[7], vp[11]};  // clip-space w is camera depth
            for (uint32_t i = sortedStart; i < total; i += 3) {
                const Vector3 sum = Vector3Add(Vector3Add(vertices[i].position, vertices[i + 1].position),
                                               vertices[i + 2].position);
                glassDrawOrder.emplace_back(Vector3DotProduct(sum, forward), i);
            }
            std::ranges::sort(glassDrawOrder, std::ranges::greater{});
        }
        // The previous frame fence has signalled. Reuse the terrain buffer
        // across frames instead of copying it through the moving scene mesh.
        const auto& terrain = scene.terrainVertices();
        const auto& maps = scene.getMapWindow();
        const auto& horizonMaps=scene.getHorizonWindow();
        const auto& paint=showingRoutes() && inspection.coverage?*inspection.coverage:scene.residentRoutePaint();
        if (uploadedMaps != maps || uploadedPaint!=paint || uploadedHorizon != horizonMaps || uploadedAirports!=airports.tiles ||
            uploadedAerial!=aerial || uploadedRoofs!=roofs) {
            auto* dst = static_cast<unsigned char*>(device->mapMemory(*mapMemory,0,atlasBytes));
            for(size_t i=0;i<aerial.size();++i) if(aerial[i]!=uploadedAerial[i]) {
                auto* words=reinterpret_cast<uint32_t*>(dst+aerialOffset);
                const auto& tile=aerial[i];
                words[i]=tile ? world::AerialTile::tag(tile->key) : 0;
                if(tile) std::memcpy(words+aerial.size()+i*tile->pixels,tile->texels.data(),sizeof(tile->texels));
                uploadedAerial[i]=tile;
            }
            for(size_t i=0;i<roofs.size();++i) if(roofs[i]!=uploadedRoofs[i]) {
                constexpr size_t bytes=world::RoofTile::pixels*sizeof(uint32_t);
                auto* slot=dst+roofOffset+i*bytes;
                if(roofs[i]) std::memcpy(slot,roofs[i]->texels.data(),bytes);
                else std::memset(slot,0,bytes);
                uploadedRoofs[i]=roofs[i];
            }
            for (std::size_t i=0;i<maps.size();++i) {
                const bool changed=uploadedMaps[i]!=maps[i];
                if(!changed && uploadedPaint[i]==paint[i]) continue;
                auto* slot=dst+i*mapBytes;
                using Paint=bridge_layout::RoadPaint;
                std::span<uint32_t,Paint::capacity> words{reinterpret_cast<uint32_t*>(slot+coverBytes),Paint::capacity};
                // A regrade need only update the sparse flag edits. Never
                // apply cuts from a pending worker's previous tile version.
                const auto& old=uploadedPaint[i];
                const auto& patch=paint[i];
                // Keep the published transport records through a same-key
                // refresh. Offsets in the coverage mask belong to that exact
                // tile version. Ground colour may already use newer data.
                auto transport=[&](const auto& mask,const auto& tile) {
                    return mask && (!tile || mask->source->key==tile->key) ? mask->source : tile;
                };
                const auto source=transport(patch,maps[i]);
                const auto applyCuts=[&] {
                    patch->apply(words);
                    // Preserve width, level and dash phase even for a complete
                    // cut. Road/rail strokes never have both airfield bits.
                    for(auto [at,bits]:patch->flags)
                        if(bits==Paint::clipped) words[at]=source->transport[at]|Paint::clipped|3072u;
                };
                if(!changed && transport(old,uploadedMaps[i])==source) {
                    if(old && old->source==source) old->restore(words);
                    if(patch && patch->source==source) applyCuts();
                    continue;
                }
                if (maps[i] && !maps[i]->surface.empty()) std::memcpy(slot,maps[i]->surface.data(),coverBytes);
                else if (maps[i]) std::transform(maps[i]->cover.begin(),maps[i]->cover.end(),slot,
                    [](unsigned char c){ return c==world::MapTile::water ? 255 : int(c); });
                else std::memset(slot,0,coverBytes);
                if (source && !source->transport.empty()) {
                    const auto& routes=source->transport;
                    std::memcpy(slot+coverBytes,routes.data(),routes.size()*sizeof(std::uint32_t));
                    if(patch && patch->source==source) applyCuts();
                } else {
                    // Clearing the bin table makes all previous segment data unreachable.
                    std::memset(slot+coverBytes,0,world::mvt::Routes::header*sizeof(std::uint32_t));
                }
            }
            for(std::size_t i=0;i<horizonMaps.size();++i) {
                if(uploadedHorizon[i]==horizonMaps[i]) continue;
                auto* slot=dst+detailBytes+i*coverBytes;
                if(horizonMaps[i]) std::memcpy(slot,horizonMaps[i]->cover.data(),coverBytes);
                else std::memset(slot,0,coverBytes);
            }
            if(uploadedAirports!=airports.tiles) {
                auto* directory=dst+airportOffset;
                std::memcpy(directory,airports.directory.data(),sizeof(airports.directory));
                for(std::size_t i=0;i<airports.tiles.size();++i) {
                    if(!airports.tiles[i] || uploadedAirports[i]==airports.tiles[i]) continue;
                    const auto& records=airports.tiles[i]->transport;
                    std::memcpy(directory+sizeof(airports.directory)+i*airportBytes,
                                records.data(),records.size()*sizeof(std::uint32_t));
                }
                uploadedAirports=airports.tiles;
            }
            device->unmapMemory(*mapMemory);
            uploadedMaps=maps;
            uploadedPaint=paint;
            uploadedHorizon=horizonMaps;
        }
        const auto native=scene.nativeVertices();
        const auto terrainIndices=scene.terrainIndices();
        const vk::DeviceSize terrainIndexOffset=(terrain.size()+native.size())*stride;
        if (!planetMode && !terrain.empty() && uploadedTerrain != scene.terrainRevision()) {
            const auto size = terrainIndexOffset+terrainIndices.size_bytes();
            const bool rebuild=terrainIndexed && terrainIndices.empty();
            const bool allocate=size>terrainCapacity;
            if (allocate) {
                const auto usage=vk::BufferUsageFlagBits::eVertexBuffer | vk::BufferUsageFlagBits::eIndexBuffer;
                terrainCapacity=size+size/8;
                std::tie(terrainBuffer, terrainMemory) = hostBuffer(terrainCapacity,usage,nullptr,true);
            }
            terrainIndexed=!terrainIndices.empty();
            const auto [first,count]=scene.terrainUpload(allocate || rebuild ? 0 : uploadedTerrain);
            auto* dst=static_cast<std::byte*>(device->mapMemory(*terrainMemory,0,size));
            std::memcpy(dst+first*stride,terrain.data()+first,count*stride);
            if(terrainIndexed && count==terrain.size()) {
                std::memcpy(dst+terrain.size()*stride,native.data(),native.size_bytes());
                std::memcpy(dst+terrainIndexOffset,terrainIndices.data(),terrainIndices.size_bytes());
            }
            device->unmapMemory(*terrainMemory);
            // Row filtering alone still feeds the entire width of the
            // continent to each shadow cascade. Bound the exact uploaded
            // triangles, including the native heightfield seam and both
            // elevations used by the water/solid instances in scene.vert.
            const auto elements=terrainIndexed ? terrainIndices.size() : terrain.size();
            groundRanges.build(elements,3*128,[&](size_t k,auto add) {
                const auto i=terrainIndexed ? terrainIndices[k] : k;
                const auto& v=i<terrain.size() ? terrain[i] : native[i-terrain.size()];
                auto p=v.position;
                p.z=v.solidHeight();
                add(p);
                p.z=v.material.z > -1.e19f ? v.material.z : v.position.z;
                add(p);
            });
            uploadedTerrain = scene.terrainRevision();
        }
        // Away from the dock in clear weather only the cached terrain may
        // remain. Vulkan does not permit a zero-length memory mapping.
        if (bytes) {
            if(vertexCopy.valid()) vertexCopy.get();
            auto* vertexData=vertexMapped+vertexOffset;
            auto* glassData = vertexData + sortedStart * stride;
            for (const auto& entry : glassDrawOrder) {
                std::memcpy(glassData, vertices.data() + entry.second, 3 * stride);
                glassData += 3 * stride;
            }
            if (!moving.empty()) std::memcpy(vertexData + vertices.size() * stride, moving.data(), moving.size() * stride);
            if (!indices.empty()) std::memcpy(vertexData+indexStart,indices.data(),indices.size_bytes());
        }
        if (blurring) {
            const auto momentBytes = moments.size() * sizeof(PropellerMoment);
            ensureMomentCapacity(momentBytes);
            std::memcpy(device->mapMemory(*momentMemory, 0, momentBytes), moments.data(), momentBytes);
            device->unmapMemory(*momentMemory);
        }
        if(workshopDraw.skin.valid()) workshopDraw.skin.get();
        auto& characterVertices=extracted.geometry.skin;
        scene.takeCharacterPose(characterVertices);
        extracted.geometry.character.clear();
        const auto* model = scene.getCharacterModel();
        const bool drawCharacter = scene.workshopDetailed() && characterReady && model
            && characterVertices.size() == model->vertices.size();
        if (drawCharacter) {
            frame_adapter::characterDraws(extracted.geometry.character,*model,characterGeneration);
            std::memcpy(device->mapMemory(*characterVertexMemory, 0, characterVertexCapacity), characterVertices.data(),
                        characterVertexCapacity);
            device->unmapMemory(*characterVertexMemory);
        }
        refreshPlants();
        extracted.environment=extractEnvironment(displayCamera,ranges);
        auto lighting=prepareLighting(extracted.environment);
        const float tangent=std::tan(halfFov);
        const float nearReach=split*std::sqrt(1+tangent*tangent*(1+rayAspect*rayAspect));
        extractScenery(split,nearReach);
        const bool inventoryOpen=inspect && (browsing() || compass.visible());
        extractOverlays(inventoryOpen,displayCamera.nearProjection);
        extractDepth(lighting,camera,drawCharacter,meshCount,propellerStart,dustStart,
                     uint32_t(workshopDraw.buildingFirst),hallCount);
        auto& plan=extracted.geometry.scene;
        plan.nearView={render::worldCamera(displayCamera,camera,false),{}};
        plan.farView={render::worldCamera(displayCamera,camera,true),{}};
        plan.opaque={0,blurring ? propellerStart+solidRotor : meshCount};
        plan.afterTrain={meshCount,dustStart>meshCount ? dustStart-meshCount : 0u};
        plan.hallFirst=uint32_t(workshopDraw.buildingFirst);
        plan.hallCount=hallCount;
        plan.water=scene.hasWaterLayer();
        plan.trains={};
        if(railwayFlight) {
            if(const auto& fixed=railwayFlight->scenery) plan.trains[0]={fixed->offset,fixed->count};
            plan.trains[1]={railwayFlight->offset,railwayFlight->count};
        }
        const bool drewRoutes=extractGround(uint32_t(terrainIndices.empty()?terrain.size():terrainIndices.size()),nearReach);
        if(shadowProbe) {
            const auto stats=shadowProbe->track(extracted,vertices,frameLighting.vehicles,lighting.lampPosition,
                                                test_stand::unitsPerMeter,uploadedTerrain,hallRevision);
            if(testReuse) fundShadowUpdates(lighting);
            if(!referenceTiming) std::fprintf(stderr,"[shadow-history] frame=%llu forced=%u unchanged=%u reused=%u\n",
                         static_cast<unsigned long long>(extracted.id),stats.local,stats.unchanged,
                         render::localShadowWork(extracted.geometry).reused);
        }
        uploadLighting(lighting);
        if(!referenceTiming && (shadowProbe || reference)) {
            const auto work=render::localShadowWork(extracted.geometry);
            if(work.updated>fleetBudget.faces || work.texels>fleetBudget.texels ||
               shadowStats.layers>fleetBudget.layers || fleetShadows.allocated>fleetBudget.bytes)
                throw std::runtime_error("Local shadow budget exceeded");
            std::fprintf(stderr,"[shadow-work] updated=%u reused=%u texels=%llu draws=%llu layers=%u bytes=%llu "
                                "missed=%u invalid=%u layer_limit=%u byte_limit=%u face_limit=%u texel_limit=%u allocation=%u\n",
                         work.updated,work.reused,static_cast<unsigned long long>(work.texels),
                         static_cast<unsigned long long>(work.draws),shadowStats.layers,
                         static_cast<unsigned long long>(fleetShadows.allocated),shadowStats.missed,shadowStats.invalid,
                         shadowStats.layerLimit,shadowStats.byteLimit,shadowStats.faceLimit,shadowStats.texelLimit,
                         shadowStats.allocationFailures);
        }
        const render::SceneBindings bindings{
            {*shadowPipeline,*characterShadowPipeline,*pipelineLayout,*characterPipelineLayout,
             *vertexBuffer,*hallBuffer,*characterVertexBuffer,*characterIndexBuffer,vertexOffset},
            {*modelBuffer,*modelIndexBuffer,*instanceBuffer,*trafficBuffer,*bladeBuffer,*leafBuffer,
             *frame->sceneryPipeline,*frame->treeCardPipeline,*frame->grassPipeline,*frame->canopyPipeline,
             *frame->trafficPipeline,*sceneryShadowPipeline,*plantShadowPipeline,*canopyShadowPipeline,
             *trafficShadowPipeline,modelStarts,modelSizes},
            *frame->sceneRenderPass,*frame->sceneFramebuffer,lightingSet,*frame->pipeline,*frame->terrainPipeline,
            *frame->prismPipeline,*prismShadowPipeline,*frame->characterPipeline,*frame->outlinePipeline,characterSets,
            railwayFlight ? railwayBuffers->vertices() : vk::Buffer{},*terrainBuffer,terrainIndexOffset,
            terrainIndexed,routeBindings};
        auto& resolve=extracted.resolve;
        resolve={};
        resolve.camera=camera;
        resolve.glass={glassStart,glassCount};
        resolve.rotor={total,rotorVertices};
        resolve.internals={total+rotorVertices,internalVertices};
        resolve.parts=partCount;
        if(blurring && !solidRotor) resolve.hub={propellerStart,uint32_t(scene.getHubVertexCount())};
        if(glassStart>dustStart) resolve.particles={dustStart,glassStart-dustStart};
        if(!indices.empty()) {
            resolve.exhaust={uint32_t(workshopDraw.exhaustFirst),uint32_t(workshopDraw.exhaustCount)};
            resolve.indexOffset=indexStart;
            resolve.indexCount=uint32_t(indices.size());
        }
        resolve.inventory=inventoryOpen;
        // Each row's exposure window slides from the top row (further back) to the bottom row (more recent),
        // which skews and bends the blades; a global shutter (no readout) exposes every row alike. Each pixel
        // also shifts and stretches its window at random, a new pattern every frame, which dissolves the ghost
        // copies of the moving parts into fine grain; the less defined, the wider the shift.
        auto& blur=resolve.blur;
        blur.count = samples.rotor;
        blur.internalCount = samples.internals;
        blur.phase = subframePhase;
        blur.seed = uint32_t(shutterJitter());
        blur.hasGlass = glassCount > 0;
        if (blurring) {
            blur.halfWidth = window_s / span_s;
            blur.internalHalfWidth = shutter::internalHalfWidth(blur.halfWidth);
            blur.jitter = jitter_s / span_s;
            blur.centreBottom = (1.6f * window_s + 0.5f * jitter_s) / span_s;
            blur.centreTop = blur.centreBottom + readout_s / span_s;
        }
        blur.forwardX = rayForward.x;
        blur.forwardY = rayForward.y;
        blur.forwardZ = rayForward.z;
        blur.rightX = rayRight.x;
        blur.rightY = rayRight.y;
        blur.rightZ = rayRight.z;
        blur.upX = rayUp.x;
        blur.upY = rayUp.y;
        blur.upZ = rayUp.z;
        blur.tanHalfFov = std::tan(halfFov);
        blur.aspect = rayAspect;
        blur.eyeX=rayEye.x/test_stand::unitsPerMeter;
        blur.eyeY=rayEye.y/test_stand::unitsPerMeter;
        blur.eyeZ=rayEye.z/test_stand::unitsPerMeter;
        blur.nearMeters=camera.eye.w/test_stand::unitsPerMeter;
        // The rotor sits forward of the internal mechanism. Resolve the two
        // exposures back-to-front, including when viewing through the rear of the engine.
        if (samples.rotor && samples.internals) {
            const auto rotor = scene.getPropellerTransform(state);
            const auto hub = Vector3Transform({state.propellerHubX_m * test_stand::unitsPerMeter, 0, 0}, rotor);
            blur.rotorInFront = Vector3DotProduct(Vector3Subtract(rayEye, hub), {rotor.m0, rotor.m1, rotor.m2}) >= 0;
        }
        std::optional<render::TextureUpload> inkUpload;
        if(bookMesh.end) if(const auto* ink=bible.updatePrint()) inkUpload=stageBookPrint(*ink);
        const bool captureUi=uiSnapshot && !globeSnapshot && !routeFrames.file.empty();
        if(captureUi)
            std::tie(panelBase,panelBaseMemory)=hostBuffer(4ull*extracted.width*extracted.height,
                                                         vk::BufferUsageFlagBits::eTransferDst);
        const render::UiBindings ui{*uiLayout,*inventoryLayout,*uiBuffer,*compassBuffer,
            {plateSet,printSet,coverSet,pagesSet},*frame->printPipeline,*frame->panelPipeline,
            *frame->chromePipeline,*frame->inventoryChromePipeline,*frame->inventoryPipeline,
            *frame->printRenderPass,*frame->inventoryRenderPass,*frame->printFramebuffer,
            (inventoryOpen || captureUi) ? *frame->inventoryFramebuffers[index] : vk::Framebuffer{},
            Swapchain::printExtent,captureUi ? routeFrames.images.at(index) : vk::Image{},
            captureUi ? *panelBase : vk::Buffer{}};
        const render::ResolveBindings effects{*glassPipelineLayout,*propellerPipelineLayout,*blurPipelineLayout,
            blurSet,propellerSet,*frame->glassFramebuffer,*frame->internalFramebuffer,*frame->propellerFramebuffer,
            *frame->framebuffers[index],*frame->propellerRenderPass,*frame->presentRenderPass,
            *frame->glassPipeline,*frame->glassDepthPipeline,*frame->propellerPipeline,*frame->propellerDepthPipeline,
            *frame->blurPipeline,*frame->hubDepthPipeline,*frame->presentDustPipeline};
        const render::DepthTargets depthTargets{*shadowRenderPass,*shadowFramebuffer,
                                                *fleetShadows.depth.image,fleetShadows.targets,shadowPreservePass.get()};
        render::FrameBindings targets{frame->extent,bindings,depthTargets,effects,ui,*lightCullPipeline,
            timing ? *gpuTiming : vk::QueryPool{},fleetShadows.fresh,inkUpload,{}};
        if(nextPlantLayer>=0) {
            const int count=std::min(4,PlantAtlas::layers-nextPlantLayer);
            targets.plants=plantLayers(1-activePlants,nextPlantLayer,count);
        }
        const auto timestamp=[&](uint32_t slot) {
            if(markPass) markPass(*command,&passNames[slot]);
            if(timing && gpuTiming)
                command->writeTimestamp(vk::PipelineStageFlagBits::eBottomOfPipe,*gpuTiming,slot);
        };
        if(compareViews && presentedFrames%120==0)
            std::fprintf(stderr,"[view-light] up=%.3f layers=%.3f,%.3f,%.3f rotor=%u quality=%.2f\n",
                lighting.source.z,lighting.clouds.x,lighting.clouds.y,lighting.clouds.z,samples.rotor,ranges.quality);
        double railStart=0;
        std::function<void()> depthReadback;
        if(checkSplit() && !routeFrames.file.empty()) depthReadback=[&]{captureSplitDepth();};
        // Exclude the frame fence, acquire and command recording. Include
        // display selection, scene uploads, light packing and caster extraction.
        const double extractionMs=referenceTiming ?
            1000*((waitStart-selectStart)+(glfwGetTime()-selectionStart)) : 0.;
        render::recordFrame(*command,extracted,targets,{
            timestamp,
            [&](uint32_t slot){if(markPass) markPass(*command,&passNames[slot]);},
            [&](bool begin){
                if(!timing) return;
                if(begin) railStart=glfwGetTime();
                else railwayDrawMs+=1000*(glfwGetTime()-railStart);
            }
        },depthReadback);
        fleetShadows.fresh=false;
        if(targets.plants) nextPlantLayer+=int(targets.plants->count);
        if(reference && !routeFrames.file.empty())
            std::fprintf(stderr,"[passes] glass=%u rotor=%u internals=%u print=%u inventory=%zu ui=%u particles=%u\n",
                         glassCount,samples.rotor,samples.internals,extracted.overlays.front().count,
                         extracted.geometry.inventory.size(),extracted.overlays.back().count,glassStart-dustStart);
        if(reference) {
            if(!routeFrames.file.empty()) routeFrames.readback(*command,index);
        } else if(routeFrames.enabled()) {
            size_t cuts=0;
            for(const auto& mask:uploadedPaint) if(mask) cuts+=mask->flags.size();
#ifdef ENGINE_ROUTE_PREVIEW
            if(!routeFrames.views.empty()) {
                if(routeFrames.view<routeFrames.views.size()) {
                    const auto& view=routeFrames.views[routeFrames.view];
                    if(drewRoutes && scene.publishedRoutes()==view.fixture.get()) {
                        routeFrames.file=(routeFrames.directory/(view.name+".png")).string();
                        routeFrames.readback(*command,index);
                        ++routeFrames.view;
                    }
                }
            } else
#endif
            {
                routeFrames.capture(*command,index,presentedFrames,drewRoutes && scene.publishedRoutes(),pendingRoutes.upload.written,cuts);
            }
        }
        if(shadowProbe) captureLocalDepth();
        timestamp(6);
        if(timing && !referenceTiming) recordProbe(lighting.clusters.grid);
        timingPending=timing && bool(gpuTiming);
        command->end();
        device->resetFences(*finished);
        const render::Submission submission{queue,*command,*finished,*acquired,
            railwayFlight ? railwayBuffers->acquire(*railwayFlight) : vk::Semaphore{},
            *frame->rendered[index],*frame->swapchain,index};
        auto submit=[submission](double* submitted=nullptr) {
            return submission.present(submitted,glfwGetTime);
        };
        vertexBegin=vertexOffset;
        vertexEnd=vertexOffset+bytes;
        // Never apply input to a different vehicle after a seat change.
        if(!scene.truck.driving || mainMenu || freeCamera) pendingDrive.reset();
        const auto driveJob=std::exchange(pendingDrive,std::nullopt);
        // Overlap the driver with the next CPU scene build. Keep explicit
        // pacing, journey acknowledgements, driving physics and detailed
        // diagnostics synchronous.
        if(!driveJob && !timing && !journey && !mainMenu && !frame->pacing.count() &&
           !routeFrames.enabled() && acquisition==vk::Result::eSuccess) {
            queuedPresent=presenter.submit(std::move(submit));
            return;
        }
        if(driveJob) inputAge_ms=1000*(glfwGetTime()-driveJob->sampled);
        double busy=0;
        if(driveJob) worker.begin(driveJob->span,[&,keys=driveJob->keys](float dt,bool first) mutable {
            if(injectStartup && keys.start) throw std::runtime_error("Injected startup failure");
            if(!first) {
                keys.shift=0;
                keys.stop=keys.toggleAssist=keys.park=keys.lamp=keys.range=keys.refuel=false;
            }
            const auto started=std::chrono::steady_clock::now();
            scene.advanceTruck(dt,keys);
            busy+=std::chrono::duration<double>(std::chrono::steady_clock::now()-started).count();
        });
        vk::Result presentation=vk::Result::eSuccess;
        std::exception_ptr gpuFailure;
        const auto submitStart=timing ? glfwGetTime() : 0.;
        double submitted=0;
        try {
            presentation=submit(timing?&submitted:nullptr);
        } catch(...) { gpuFailure=std::current_exception(); }
        const auto presented=timing ? glfwGetTime() : 0.;
        if(driveJob) {
            try {
                const float extra=worker.finish();
                advancedDuringPresent+=extra;
                drivingClock.observe(driveJob->span+extra,busy,driveJob->frame,
                    driveJob->keys.start && scene.truck.roadDrive() && scene.truck.rpm<450);
                if(timing) {
                    frameCosts.drivingMs+=1000*busy;
                    frameCosts.peakDrivingMs=std::max(frameCosts.peakDrivingMs,1000*busy);
                    ++frameCosts.drivingFrames;
                }
            } catch(const std::exception& error) { driveFailure(error,*driveJob); }
        }
        if(gpuFailure) std::rethrow_exception(gpuFailure);
        if (presentation == vk::Result::eSuccess || presentation == vk::Result::eSuboptimalKHR) {
            ++presentedFrames;
            if(journey && !mainMenu) journey->onPresent();
            if(presentedFrames%60==1) {
                sampleDeviceMemory();
                if(timing && scene.trainUpload) {
                    auto& ring=*scene.trainUpload;
                    std::fprintf(stderr,"[railway] %s tick=%llu updates=%llu scene_ms=%.4f render_ms=%.4f "
                        "simulation_ms=%.4f geometry_ms=%.4f bytes=%llu capacity=%zu dropped=%llu\n",
                        stages.detail,static_cast<unsigned long long>(stages.railTick),
                        static_cast<unsigned long long>(stages.railUpdates),stages.railway,railwayDrawMs,
                        stages.simulation,stages.geometry,static_cast<unsigned long long>(ring.bytes.load()),
                        ring.capacity*(railwayFamily?2:1),static_cast<unsigned long long>(ring.dropped.load()));
                }
                if(timing && readMemory) std::fprintf(stderr,"[gpu-memory] local %llu peak %llu budget %llu bytes\n",
                    static_cast<unsigned long long>(localUsed),static_cast<unsigned long long>(localPeak),
                    static_cast<unsigned long long>(localBudget));
            }
            if(timing && engineBaseline) {
                const auto joined=glfwGetTime();
                if(referenceTiming) std::fprintf(stderr,"[extract-ms] %llu %.4f\n",
                    static_cast<unsigned long long>(presentedFrames),extractionMs);
                std::fprintf(stderr,"[vulkan-ms] %llu %.4f %.4f %.4f %.4f %.4f %.4f %.4f %.4f %.4f %.4f\n",
                    static_cast<unsigned long long>(presentedFrames),1000*(built-start),1000*(selectStart-built),
                    1000*(waited-waitStart),1000*(acquireEnd-acquireStart),1000*sceneryTime,
                    1000*(submitStart-selected),1000*(submitted-submitStart),1000*(presented-submitted),
                    1000*(joined-presented),1000*(joined-start));
                std::fprintf(stderr,"[scene-ms] %llu %.4f %.4f %.4f %.4f %.4f %.4f %.4f %.4f %.4f %.4f %.4f %u\n",
                    static_cast<unsigned long long>(presentedFrames),1000*(positioned-start),stages.setup,
                    stages.terrain,stages.roads,stages.machinery,stages.boats,stages.trucks,stages.traffic,
                    stages.hangar,stages.effects,stages.lighting,total);
            }
            if(frame->pacing.count()) {
                // Sleep only after the worker has released the world. Keep
                // one interval of slack, never chase an old loading stall.
                const auto now=std::chrono::steady_clock::now();
                frame->deadline+=frame->pacing;
                if(frame->deadline+frame->pacing<now) frame->deadline=now;
                if(frame->deadline>now) std::this_thread::sleep_until(frame->deadline);
            }
            if(planetMode || localView(rayEye).altitude_m>=scene_depth::LocalView::space_m) adaptiveRange.restartWindow();
            else if(!fixedHangarDetail) adaptiveRange.presented(scenery.minimumFps);
            if(gui.frameMonitor.presented() && timing) {
                const double n=frameCosts.frames;
                std::fprintf(stderr,"[render] CPU scene %.2f ms | scenery %.2f ms (%u/%u reselections) | GPU fence wait %.2f ms | buildings: mesh %.0f m, cards to %.0f m\n",
                             frameCosts.sceneMs/n,frameCosts.sceneryMs/n,frameCosts.uploads,frameCosts.frames,frameCosts.waitMs/n,
                             std::min(ranges.buildingTransition(),ranges.buildingReach()),
                             std::min(ranges.buildingReach(),scene.buildingRadiusLimit()/test_stand::unitsPerMeter));
                if(frameCosts.drivingFrames)
                    std::fprintf(stderr,"[truck] simulation %.2f ms mean, %.2f ms peak, %.2f ms deferred, %.3f s skipped | %.1f km/h, %.0f rpm\n",
                        frameCosts.drivingMs/frameCosts.drivingFrames,frameCosts.peakDrivingMs,
                        drivingClock.deferred*1000,drivingClock.skipped_s,scene.truck.speed*3.6f,scene.truck.rpm);
                if(!planetMode && !scene.roadTraffic().empty()) {
                    uint32_t close=0,road=0,cards=0;
                    uint64_t triangles=0;
                    for(int i=0;i<2*designs;++i) {
                        const auto& g=carGeometry[i];
                        (i<designs ? close : road)+=carColour[i].count;
                        triangles+=uint64_t(carColour[i].count)*(g.body.count+4*g.wheel.count)/3;
                    }
                    for(const auto& batch:carCards) cards+=batch.count;
                    std::fprintf(stderr,"[traffic] %zu residents | 3D colour: %u close, %u road, %llu triangles | %u cards | %zu instance bytes incl. shadows\n",
                        scene.roadTraffic().size(),close,road,static_cast<unsigned long long>(triangles),
                        cards,extracted.geometry.traffic.size()*sizeof(Scene::Instance));
                }
                std::fprintf(stderr,"[lights] submitted %llu admitted %u invalid %llu capacity %llu | masks %zu bytes | shadow faces %u texels %llu denied %u missed %u\n",
                    static_cast<unsigned long long>(admission.submitted),admission.admitted,
                    static_cast<unsigned long long>(admission.invalid),static_cast<unsigned long long>(admission.capacity),
                    lighting.clusters.grid.bytes(),shadowStats.faces,static_cast<unsigned long long>(shadowStats.texels),
                    shadowStats.denied,shadowStats.missed);
                if(lastProbe) std::fprintf(stderr,"[lights] previous centre at 100 m | linear %u words | summary %u coarse %u fine | %u candidates\n",
                    lastProbe->linear,lastProbe->coarse,lastProbe->fine,lastProbe->candidates);
                if(!frameCosts.samples) std::fprintf(stderr,"[gpu] timestamps unavailable\n");
                if(frameCosts.samples) {
                    auto ms=frameCosts.gpuMs;
                    for(auto& cost:ms) cost/=frameCosts.samples;
                    const auto& groups=scene.instances();
                    uint64_t grass=0;
                    for(size_t i=Scene::grassClose;i<groups.size();++i)
                        grass+=groups[i].size()*modelSizes[i]/3;
                    std::fprintf(stderr,"[gpu] Forward+ %.2f ms (%zu lights, %zu mask bytes) | shadow %.2f far %.2f near %.2f scenery %.2f post %.2f ms | grass %llu triangles | scene %u vertices\n",
                        ms[0],extracted.lights.size(),lighting.clusters.grid.bytes(),ms[1],ms[2],ms[3],ms[4],ms[5],static_cast<unsigned long long>(grass),total);
                }
                frameCosts={};
            }
        }
        if (presentation == vk::Result::eErrorOutOfDateKHR || presentation == vk::Result::eSuboptimalKHR
            || (presentation == vk::Result::eSuccess && acquisition == vk::Result::eSuboptimalKHR)) {
            resize(width, height);
        } else {
            check(presentation, "Present Vulkan view");
        }
    }
};

VulkanView::VulkanView(const std::filesystem::path& avatarPath, std::optional<bool> clothSkirt,
                                   const std::filesystem::path& boatEngine, bool engineBaseline,
                                   bool scriptedDriving, bool visibleBenchmark)
    : display(std::make_unique<Display>(engineBaseline && !visibleBenchmark)),
      worldScene(std::make_unique<Scene>(avatarPath,clothSkirt)),
      impl(std::make_unique<Impl>(*display,*worldScene, engineBaseline)) {
    impl->scriptedDriving=scriptedDriving;
    if (engineBaseline) {
        impl->scene.benchmarkWithoutTrains=std::getenv("ENGINE_TEST_NO_TRAINS")!=nullptr;
        if(const auto* comparison=std::getenv("ENGINE_TEST_WORKSHOP_COMPARE")) {
            impl->compareViews=true;
            impl->cyclePanels=std::string_view(comparison)=="panels";
            impl->testRoutes=std::string_view(comparison)=="routes";
            if(impl->testRoutes && !visibleBenchmark) {
                if(const auto* travel=std::getenv("ENGINE_TEST_ROUTE_TRAVEL")) {
                    world::Geodetic site{};
                    if(std::sscanf(travel,"%lf,%lf",&site.latitude_deg,&site.longitude_deg)==2 && site.valid())
                        impl->routeDestination=site;
                }
                if(const auto* path=std::getenv("ENGINE_TEST_ROUTE_FRAMES")) impl->routeFrames.directory=path;
#ifdef ENGINE_ROUTE_PREVIEW
                if(impl->routeFrames.enabled())
                    if(const auto* cases=std::getenv("ENGINE_TEST_ROUTE_CASES")) impl->routeFrames.loadCases(cases);
#endif
            }
            impl->fixedHangarDetail=true;
        }
        int startHour=12;
        if(const auto* flight=std::getenv("ENGINE_TEST_HANGAR_EXIT")) {
            impl->testHangarExit=true;
            const std::string_view mode=flight;
            const bool adaptive=mode=="adaptive" || mode=="adaptive-night";
            impl->testOutside=mode=="outside" || mode=="outside-night" || adaptive;
            impl->adaptiveOutside=adaptive;
            impl->fixedHangarDetail=mode=="full" || mode=="night" || impl->testOutside;
            if(mode=="night" || mode=="outside-night" || mode=="adaptive-night") startHour=22;
        }
        // Hold the date and starting hour constant across lighting comparisons.
        // Advance normally afterwards so time-dependent scenery still runs.
        if (visibleBenchmark || impl->testHangarExit || impl->testRoutes) {
            impl->scene.setLocalTime(world::LocalDateTime{std::chrono::year{2026}/3/20,startHour*60});
            const auto time=impl->scene.localTime();
            std::fprintf(stderr,"[test-clock] 2026-03-20 local_minute=%d offset_s=%d\n",
                         time.minuteOfDay,time.offsetSeconds);
        }
        impl->mainMenu=impl->routeDestination && std::getenv("ENGINE_TEST_ROUTE_MENU");
        impl->enteredWorkshop=!impl->mainMenu;
        impl->setAnchor(Impl::Anchor::engine);
    }
    worldScene->enableRouteStreaming({},Impl::routeProcessAvailable,true);
    if (!boatEngine.empty()) {
        impl->scene.boat.install(boatEngine);
        impl->stockLaunch = boatEngine;
        impl->truckDrawing=boatEngine.parent_path()/Car::stockDrawing;
        impl->scene.truck.install(impl->truckDrawing);
    }
}
VulkanView::~VulkanView() = default;
void VulkanView::captureReference(SceneState<float> state,GUI& gui,const std::filesystem::path& directory) {
    auto& v=*impl;
    if(!v.reference || !v.display.hidden) throw std::logic_error("Reference captures require a hidden baseline");
    const std::string_view name=v.reference;
    std::filesystem::create_directories(directory);
    v.routeFrames.directory=directory;
    v.fixedHangarDetail=true;
    v.overlaysVisible=false;
    v.uiInput.seconds=0;
    const bool optional=name=="workshop" && std::getenv("ENGINE_TEST_OPTIONAL_PASSES");
    if(optional) {
        v.camera.exposure_s=1.f/60;
        state.propellerSpeed_rad_s=240;
        v.carousel.open=true;
        v.chart.open=true;
    }
    state.hangarLampLight=name=="workshop" ? 1.f : 0.f;
    state.time_s=0;
    ReferenceScene::prepare(v.scene,state,name,v.stockLaunch,v.freeEye,v.freeForward);
    const bool traffic=name=="night-drive" || name=="intersection";
    v.freeCamera=traffic || name=="dock";
    const DashboardData data{};
    gui.frameMonitor.debug=true;
    // Finish the initial camera placement and atlas generation before
    // sampling. Keep the same seed and frame history in every process.
    constexpr unsigned settleLimit=16+2*((Scene::PlantAtlas::layers+3)/4);
    for(unsigned i=0;i<settleLimit;++i) {
        draw(state,gui,data);
        if(i==0 && name=="globe") v.setPlanetMode(true);
        if(v.plantBake.valid()) v.plantBake.wait();
        if(i>=3 && !v.plantBake.valid() && v.nextPlantLayer<0) break;
        if(i+1==settleLimit) throw std::runtime_error("Reference atlas failed to settle");
    }
    const auto& light=v.scene.getLighting();
    if(name=="dock" && std::ranges::count_if(light.vehicles,[](const auto& rig){return rig.lantern;})!=2)
        throw std::runtime_error("Expected paired lanterns at the reference dock");
    if(traffic && v.scene.roadTraffic().size()!=64)
        throw std::runtime_error("Missing night traffic");
    const bool measure=v.referenceTiming;
    const unsigned warmup=measure ? 120 : 4, samples=measure ? 600 : 12;
    if(measure) std::fprintf(stderr,"[timed-shadow] reuse=%d moving=%d warmup=%u samples=%u\n",
                             int(v.testReuse),int(v.testShadowMotion),warmup,samples);
    const auto file=std::string(name)+".png";
    for(unsigned i=0;i<=warmup+samples;++i) {
        v.motionStep=i+1;
        v.shutterJitter.seed(ReferenceScene::seed);
        // Keep a fixed shutter interval without advancing the simulation.
        if(optional) v.previousState.time_s=state.time_s-1.f/60;
        if(i==warmup) std::fprintf(stderr,"[sample-start] %llu\n",static_cast<unsigned long long>(v.presentedFrames+1));
        if(i==warmup+samples) v.routeFrames.file=(directory/file).string();
        draw(state,gui,data);
    }
    v.queue.waitIdle();
    if(v.checkSplit()) v.saveSplitDepth(directory/"night-drive.depth");
    v.finishShadowProbe();
    if(v.uiSnapshot) v.savePanelCapture(directory);
    const auto* compare=std::getenv("ENGINE_TEST_REFERENCE_COMPARE");
    v.routeFrames.save(*v.device,compare ? std::filesystem::path(compare)/file : std::filesystem::path{});
    v.readTimings();
    v.sampleDeviceMemory();
    const auto size=v.routeFrames.extent;
    const forward_plus::Grid grid(size.width,size.height,uint32_t(v.extracted.lights.size()));
    std::fprintf(stderr,"[capture] lights=%u mask_bytes=%zu shadow_faces=%u memory_budget=%d\n",
                 grid.count,grid.bytes(),v.shadowStats.faces,int(bool(v.readMemory)));
    std::fprintf(stderr,"[reference] %s frames=%llu seed=%u traffic=%zu local_peak=%llu\n",v.reference,
        static_cast<unsigned long long>(v.presentedFrames),ReferenceScene::seed,v.scene.roadTraffic().size(),
        static_cast<unsigned long long>(v.localPeak));
}

void VulkanView::testLiveTruckEntry(bool exerciseRecovery) {
    if (!impl->engineBaseline || !impl->scene.truck.roadDrive())
        throw std::logic_error("Live entry check requires a scripted predictive T4");
    impl->liveEntry=true;
    impl->scene.truck.prioritizeDriving();
    impl->injectStartup=exerciseRecovery && std::getenv("ENGINE_TEST_STARTUP_FAULT")!=nullptr;
    exerciseDeviceLoss=exerciseRecovery;
}
std::uint64_t VulkanView::presentedFrames() const { return impl->presentedFrames; }
void VulkanView::resetComparisonCameraClock() { impl->baselineTime=0; }
bool VulkanView::routeCapturePending() const {
    const auto& capture=impl->routeFrames;
    if(!capture.enabled()) return false;
#ifdef ENGINE_ROUTE_PREVIEW
    if(!capture.views.empty()) return capture.view<capture.views.size() || !capture.file.empty();
#endif
    return capture.liveFrames<5 || !capture.file.empty();
}
VulkanView::BaselineFrame VulkanView::baselineFrame() const {
    const auto& t=impl->scene.truck;
    const auto* drive=t.roadDrive();
    const double seconds=drive ? std::chrono::duration<double>(drive->total.elapsed).count() : 0;
    return {seconds, t.engineBusy_s,
            impl->drivingClock.skipped_s, impl->drivingClock.deferred+t.pendingStepTime_s(),
            t.engineSteps, impl->scene.terrainRevision(), impl->scene.roadTraffic().size(),
            t.rpm,t.speed,t.driving,drive!=nullptr,drive ? drive->state().tank_kg() : t.fuel,
            t.mount.orientation_rad[0],drive ? drive->total.force_Ns[2] : 0,
            drive ? drive->total.moment_Nms[0] : 0,drive ? drive->total.work_J : 0,
            drive ? drive->state().ductCells() : 0,
            drive ? std::uint64_t(drive->lastTick.count()/1000) : 0,
            drive ? std::uint64_t(drive->total.longestTick.count()/1000) : 0,
            drive ? drive->total.scaledSteps : 0,
            drive ? std::uint64_t(drive->total.scaledTime.count()/1000) : 0,
            drive ? std::chrono::duration<double>(drive->resting).count() : 0,
            impl->inputAge_ms,impl->adaptiveRange.quality(),impl->advancedDuringPresent};
}
void VulkanView::openDeliveries(const std::filesystem::path& path) {
    worldScene->deliveries=std::make_shared<delivery::Store>(path);
    try {
        worldScene->catalogue=std::make_shared<delivery::Catalogue>(paths::resources()/"assets/delivery/catalogue.xml");
    } catch(const std::exception& e) {
        worldScene->deliveries->error=e.what();
        std::fprintf(stderr,"Delivery catalogue: %s\n",e.what());
    }
}

void VulkanView::fitBoat(const engine_document::BasicDocument<float>& document) {
    impl->scene.boat.install(document);
}
std::optional<std::filesystem::path> VulkanView::chooseEngineFile(bool save) {
    // Otherwise GLFW minimizes the fullscreen owner when the modal dialog
    // gets focus, which can hide the dialog along with it.
    struct Restore {
        GLFWwindow* window;
        int previous;
        ~Restore() { glfwSetWindowAttrib(window, GLFW_AUTO_ICONIFY, previous); }
    } restore{impl->window.get(), glfwGetWindowAttrib(impl->window.get(), GLFW_AUTO_ICONIFY)};
    glfwSetWindowAttrib(restore.window, GLFW_AUTO_ICONIFY, GLFW_FALSE);
    return engine_document::chooseFile(save);
}

bool VulkanView::isOpen() const { return glfwWindowShouldClose(impl->window.get()) == GLFW_FALSE; }
void VulkanView::inspect(engine_document::MeasuredAssembly drawing, bool resumeStand) {
    impl->assemblyDesk.emplace(std::move(drawing),resumeStand);
    impl->loadedPlate = -1;
}
bool VulkanView::inMainMenu() const { return impl->mainMenu; }
void VulkanView::setMapPreload(std::size_t loaded, std::size_t total) {
    impl->preloadLoaded=loaded;
    impl->preloadTotal=total;
}
bool VulkanView::inFreeCamera() const { return impl->freeCamera; }
bool VulkanView::drivingTruck() const { return impl->scene.truck.driving; }
bool VulkanView::standInBackground() const {
    return impl->scene.truck.driving || impl->scene.boat.aboard || impl->freeCamera;
}
spatial::Listener VulkanView::vehicleListener(const spatial::Listener& workshop) const {
    if(!remoteFlight()) return workshop;
    const auto camera=Vector3Scale(impl->freeCamera ? impl->freeEye : impl->cameraMotion.listener().eye,
                                   1.f/test_stand::unitsPerMeter);
    return workshop.inTerrainFrame({camera.x,camera.y,camera.z});
}

spatial::LaunchSound VulkanView::launchSound() const {
    const bool bridge=!impl->engineBaseline || impl->liveEntry;
    const auto& t=impl->scene.truck;
    if((!impl->scene.boat.aboard || !impl->scene.boat.ignition) && t.ignition && !impl->planetMode && impl->scene.truckInFrame()) {
        auto p=Vector3Scale(impl->scene.truckPosition(),1.f/test_stand::unitsPerMeter);
        return {{p.x+t.exhaustX()*std::cos(t.heading),p.y+t.exhaustX()*std::sin(t.heading),p.z+(t.hasWinch() ? .51f : .24f)},
                t.audioFeed,t.rpm,bridge,!t.driving};
    }
    const auto& boat=impl->scene.boat;
    if (!boat.ignition || !impl->scene.launchVisible() || remoteFlight()) return {};
    const auto centre=Vector3Scale(impl->scene.boatPosition(),1.f/test_stand::unitsPerMeter);
    const auto source=Vector3Add(centre,Vector3Transform(boat.motorPosition(),boat.rotation()));
    return {{source.x,source.y,source.z},
            boat.audioFeed,boat.rpm,bridge,!boat.aboard};
}

spatial::TrafficSounds VulkanView::trafficSounds(const spatial::Listener& listener) const {
    spatial::TrafficSounds result{};
    if(impl->mainMenu || impl->planetMode || !glfwGetWindowAttrib(impl->window.get(),GLFW_FOCUSED)) return result;
    const auto eye=Vector3Scale(impl->freeCamera ? impl->freeEye : impl->cameraMotion.listener().eye,
                                1.f/test_stand::unitsPerMeter);
    std::array<float,std::tuple_size_v<spatial::TrafficSounds>> ranges;
    ranges.fill(55.f);
    for(const auto& car:impl->scene.roadTraffic()) {
        const auto& c=car.spec();
        const float rear=c.centre-.5f*c.length;
        const Vector3 delta{car.p.x+car.forward.x*rear-eye.x,car.p.y+car.forward.y*rear-eye.y,car.z+.24f-eye.z};
        const float distance=Vector3Length(delta);
        const auto slot=std::ranges::max_element(ranges);
        if(distance>=*slot) continue;
        *slot=distance;
        const spatial::Point source{listener.eye[0]+delta.x,listener.eye[1]+delta.y,listener.eye[2]+delta.z};
        const float approach=-car.speed*(delta.x*car.forward.x+delta.y*car.forward.y)/std::max(1.f,distance);
        result[slot-ranges.begin()]={car.id,source,car.rpm/30.f*343.f/(343.f-approach),car.load,
                                     listener.proximity(source,25,55)};
    }
    return result;
}

spatial::WinchSound VulkanView::winchSound(const spatial::Listener& listener) const {
    const auto& scene=impl->scene;
    spatial::WinchSound sound{};
    sound.breaks=scene.lineBreaks;
    if((!scene.boat.aboard && (!scene.truck.driving || !scene.truck.hasWinch() || !scene.truckInFrame())) ||
       impl->mainMenu || impl->freeCamera || !glfwGetWindowAttrib(impl->window.get(),GLFW_FOCUSED)) return sound;
    const auto p=scene.winchSource().position;
    const auto& w=scene.activeWinch();
    const auto eye=Vector3Scale(impl->cameraMotion.listener().eye,1.f/test_stand::unitsPerMeter);
    // Keep sound positions relative to the same camera as the listener.
    sound.position={listener.eye[0]+(p.x-eye.x),listener.eye[1]+(p.y-eye.y),listener.eye[2]+(p.z-eye.z)};
    sound.running=w.connected() && w.current>.1f;
    sound.rate=w.rate;
    sound.load=std::min(1.f,w.current/400.f);
    return sound;
}

tire_audio::SplashFrame VulkanView::splashSounds(const spatial::Listener& listener) const {
    tire_audio::SplashFrame frame{};
    if(impl->mainMenu || impl->planetMode || !glfwGetWindowAttrib(impl->window.get(),GLFW_FOCUSED)) return frame;
    const auto eye=impl->freeCamera ? impl->freeEye : impl->cameraMotion.listener().eye;
    for(size_t i=0;i<frame.size();++i) {
        const auto hit=impl->scene.waterSpray[i].sound(Vector3Scale(eye,1.f/test_stand::unitsPerMeter));
        const auto p=hit.offset;
        frame[i]={{listener.eye[0]+p.x,listener.eye[1]+p.y,listener.eye[2]+p.z},hit.strength};
    }
    return frame;
}

tire_audio::Frame VulkanView::tireSounds() const {
    tire_audio::Frame frame{};
    const auto& t=impl->scene.truck;
    // A card retains the last tread speed, but isn't rolling.
    if(!t.driving || impl->mainMenu || !impl->scene.activeTruckVisible() || !impl->scene.truckInFrame() ||
       !glfwGetWindowAttrib(impl->window.get(),GLFW_FOCUSED)) return frame;
    const auto pose=t.tilt();
    const auto cg=pose*t.body.cg;
    for(int k=0;k<4;++k) {
        const auto& axle=t.axles[k/2];
        const auto& w=axle.wheels[k%2];
        const auto& tire=w.tire;
        const auto hub=t.hubPosition(k/2,k%2);
        const auto velocity=t.hubVelocity(pose,pose*t.localHub(k/2,k%2)-cg,k/2,k%2);
        frame[k]={.position={hub.x,hub.y,hub.z-tire.radius()},
                  .ground=t.contacts[k],.treadSpeed=w.omega*tire.radius(),
                  .travelSpeed=std::hypot(velocity.x,velocity.y),
                  .slip=tire.slip,.load_N=tire.normal,.coating=tire.mudDepth_m/Tire::treadDepth_m,
                  .sink_m=tire.sink,.immersion_m=t.immersion_m[k],.verticalSpeed=velocity.z};
    }
    return frame;
}

spatial::Listener VulkanView::audioListener() const {
    const auto point = [](Vector3 v, float scale = 1.f) -> spatial::Point {
        return {v.x / scale, v.y / scale, v.z / scale};
    };
    constexpr float u = test_stand::unitsPerMeter;
    const auto station = impl->station().value_or(0);
    const auto& hall = impl->scene.getLighting();
    const float floor = hall.hallMin.z / u;
    const auto ears = impl->cameraMotion.listener();
    // Free flight bypasses cameraMotion entirely. Use the same current ENU
    // basis as the free view, leaving every sound source in world space.
    auto eye = impl->freeCamera ? impl->freeEye : ears.eye;
    if (remoteFlight()) {
        const auto local=world::LocalFrame(workshopLocation()).toLocal(terrainCenter());
        eye = {local.east_m*u,local.north_m*u,local.up_m*u+impl->freeEye.z};
    }
    const auto forward = Vector3Normalize(impl->freeCamera ? impl->freeForward : Vector3Subtract(ears.focus,ears.eye));
    const auto up = impl->freeCamera ? Vector3{0,0,1} : impl->cameraUp;
    auto right = Vector3Normalize(Vector3CrossProduct(forward,up));
    if (Vector3Length(right)<1e-4f) right={1,0,0};
    const auto offset=impl->scene.offshoreFrame() ? impl->scene.terrainFrame().toLocal(workshopLocation())
                                                  : world::LocalPosition{};
    const auto atDock=[&](Vector3 p) {
        return point(Vector3Add(p,{offset.east_m*u,offset.north_m*u,offset.up_m*u}),u);
    };
    return {point(eye, u), point(right), point(forward), point(Vector3CrossProduct(right, forward)),
            atDock(impl->surfaces[station].center),atDock(impl->surfaces[2].center),
            atDock({hall.hallMax.x+3*u,3*u,(floor-.5f)*u}),atDock({-8*u,hall.hallMin.y+.7f*u,(floor+1)*u}),
            atDock(impl->scene.getEngineerFocus())};
}

workshop::SpeechCue VulkanView::speechCue() const {
    auto cue = impl->dialogue.speech();
    if (impl->mainMenu || impl->freeCamera || !impl->overlaysVisible) cue.letter = 0;
    return cue;
}

const WorkshopPower& VulkanView::workshopPower() const { return impl->powerSettings; }
void VulkanView::restoreReceiver(bool on, WorkshopPower power, const workshop_radio::Tuning& tuning) {
    impl->radioOn = on;
    impl->powerSettings = power;
    impl->tuner.restore(tuning);
}
const workshop_radio::Tuning& VulkanView::radioTuning() const { return impl->tuner.settings(); }
bool VulkanView::isRadioOn() const { return impl->radioOn; }
float VulkanView::getRadioFrequency_kHz() const { return impl->tuner.frequency(); }
bool VulkanView::isRadioFM() const { return impl->tuner.isFM(); }
void VulkanView::setRadioReception(float supply, std::string message, bool live, workshop_radio::Dial stations) {
    impl->tuner.select(live, std::move(stations));
    impl->radioSupply = supply;
    impl->radioMessage = std::move(message);
}
world::Geodetic VulkanView::terrainOrigin() const { return impl->scene.terrainFrame().origin(); }
std::uint64_t VulkanView::deliveryGeneration() const { return impl->scene.deliveryGeneration(); }
bool VulkanView::remoteFlight() const { return impl->scene.remoteFlight(); }
void VulkanView::flyTo(world::Geodetic location,std::optional<std::size_t> hangar) {
    if(!location.valid()) return;
    auto& v=*impl;
    const auto start=v.flightStart();
    constexpr float u=test_stand::unitsPerMeter;
    const double ground=v.planetMode ? 0 :
        v.scene.terrainHeightAt(v.freeCamera ? v.freeEye : v.rayEye)/u+v.scene.terrainDatum_m();
    if(!v.freeCamera) v.toggleFreeCamera();
    v.cancelFlight();
    v.orbitReturn.reset();
    v.dragging=v.clickCandidate=false;
    v.floorDrag.reset();
    v.dialogue.dismiss();
    v.cameraReady=true;
    ++v.travelId;
    v.travelErrorUntil=0;
    v.journey.emplace(world::travel::Flight(start,location,ground),hangar);
    v.journey->ground=ground;
    // Reuse a compatible neighbourhood for a short place search. Every
    // other trip gets a stable destination frame before the first turn.
    if(hangar || !v.scene.projectPreload(v.streamEye(),location)) {
        v.arrival=v.scene.createArrival(location,hangar);
        v.arrival->enableRouteStreaming({},Impl::routeProcessAvailable,true);
    }
    advanceFlight(0);
}

bool VulkanView::guidedFlight() const {
    return impl->journey && !impl->journey->presented;
}

void VulkanView::destinationElevation(double metres) {
    if(impl->journey && std::isfinite(metres)) impl->destinationHeight=metres;
}

std::optional<std::size_t> VulkanView::advanceFlight(double seconds) {
    auto& v=*impl;
    if(!v.journey || v.mainMenu || !glfwGetWindowAttrib(v.window.get(),GLFW_FOCUSED)) return {};
    auto& trip=*v.journey;
    if(auto index=trip.takeArrival()) return index;
    trip.advance(seconds,true);
    const auto& route=trip.flight.route;
    constexpr float u=test_stand::unitsPerMeter;
    auto sample=trip.pose();
    // Only the handoff waits for approach. CPU work has been running since
    // departure. Keep a workshop's new datum isolated until transfer succeeds.
    if(v.arrival && !trip.hangar && (trip.arrived() ||
       world::bearingTo(sample.eye,route.destination).distance_m<=2*world::routes::uploadRadius)) {
        v.scene.adoptArrival(*v.arrival);
        v.retireArrival();
    }
    v.freeEye=v.scene.flightPosition(sample.eye);
    const auto& frame=v.scene.terrainFrame();
    const auto target=frame.toLocal(route.destination);
    const Vector3 landing{target.east_m*u,target.north_m*u,0};
    const double datum=v.scene.terrainDatum_m();
    // Only consult the local surface once the mesh covers the destination.
    const bool resolved=v.scene.coversFlightTarget(landing,target.up_m);
    if(resolved)
        trip.refine(v.scene.terrainHeightAt(landing)/u+datum,seconds);
    else if(v.destinationHeight)
        trip.refine(*v.destinationHeight,seconds);
    else if(route.distance()>1000)
        trip.refine(datum,seconds);
    sample=trip.pose();
    v.freeEye.z=(sample.eye.height_m-datum)*u;
    if(trip.elapsed>trip.flight.turn) {
        // A temporary flat surface can be higher than the prefetched DEM.
        // Leave room for the outdoor view even if the mesh misses the flight.
        const double approach=world::travel::ease(1-(trip.flight.duration-trip.elapsed));
        const float margin=resolved ? 1.f : float(std::lerp(1.,world::travel::clearance_m,approach));
        v.freeEye.z=std::max(v.freeEye.z,v.scene.terrainHeightAt(v.freeEye)+margin*u);
    }
    v.freeEye.z=std::max(v.freeEye.z,v.scene.cameraFloor(v.freeEye,1));
    v.freeYaw=float(world::travel::localYaw(sample.yaw,sample.eye,frame.origin()));
    v.freePitch=float(sample.pitch);
    const float east=std::cos(v.freeYaw),north=std::sin(v.freeYaw);
    v.freeForward={east*std::cos(v.freePitch),north*std::cos(v.freePitch),std::sin(v.freePitch)};
    v.freeVelocity={east*float(sample.speed_m_s),north*float(sample.speed_m_s),0};
    return {};
}

void VulkanView::showTravelError(std::string message) {
    impl->cancelFlight();
    impl->travelError=std::move(message);
    impl->travelErrorUntil=glfwGetTime()+6;
}

void VulkanView::teleportWorkshop(std::size_t index) {
    const bool glide=impl->freeCamera;
    constexpr float u=test_stand::unitsPerMeter;
    const auto eye=impl->freeEye;
    const float clearance=eye.z-impl->scene.terrainHeightAt(eye);
    impl->scene.teleportWorkshop(index,impl->stockLaunch);
    if(impl->arrival && impl->journey && impl->journey->presented &&
       impl->arrival->getWorkshopLocationIndex()==index && !impl->scene.offshoreFrame())
        impl->scene.adoptArrival(*impl->arrival);
    impl->cancelFlight();
    impl->freeCamera = impl->planetMode = false;
    impl->updateTitle();
    impl->anchor = Impl::Anchor::engine;
    impl->azimuth = -1.22f;
    impl->elevation = .55f;
    impl->cameraMotion = {};
    if(glide) {
        // The new stand is at the horizontal origin. Preserve arrival clearance
        // across the change of vertical datum and seed the listener as well.
        const Vector3 start{0,0,impl->scene.terrainHeightAt({})+clearance};
        impl->cameraMotion.advance({start,Vector3Add(start,Vector3Scale(impl->freeForward,10*u))},0);
        impl->cameraMotion.redirect(1.6f);
        impl->enteringHangar=true;
    }
    impl->cameraUp = {0,0,1};
    impl->cameraReady = impl->havePreviousState = false;
    impl->panelCapture = impl->dragging = impl->clickCandidate = false;
    impl->floorDrag.reset();
    impl->tuningRadio = impl->adjustingVolume = false;
    impl->dialogue.dismiss();
    impl->radioMessage.clear();
}
void VulkanView::setWeather(world::WeatherSample reading) { impl->scene.setWeather(std::move(reading)); }
void VulkanView::setDepthWindow(const world::DepthWindow& depths) { impl->scene.setDepthWindow(depths); }
void VulkanView::setArrivalWindow(std::uint64_t id,const std::vector<world::TileKey>& keys,
                                        const world::residency::ArrivalWindow& tiles) {
    if(!impl->arrival || id!=impl->travelId) return;
    auto& scene=*impl->arrival;
    scene.evictTerrainTiles(keys);
    for(const auto& tile:tiles.elevations) scene.setElevationData(tile);
    scene.setDepthWindow(tiles.depths);
    scene.setMapWindow(tiles.maps,tiles.detail,tiles.horizon,tiles.skyline);
}
void VulkanView::setMapWindow(const world::MapWindow& maps,const world::MapWindow& detail,
                                    const world::HorizonWindow& horizon,const world::SkylineWindow& skyline) {
    impl->scene.setMapWindow(maps,detail,horizon,skyline);
    impl->updateRoofs(maps,detail,skyline);
    impl->airports.select(detail);
}
void VulkanView::setChartSource(world::TileStreamService::Fetcher fetch,world::WeatherService::Fetcher weather,
                                      world::TerrainCache& cache) {
    impl->chart.fetch=std::move(fetch);
    impl->scene.setCurrentSource(weather,cache);
    impl->chart.weather.fetch=std::move(weather);
}
world::TerrainTile VulkanView::decodeElevationTile(world::TileKey tile, const std::string& png) {
    return Impl::decodeElevationTile(tile, png);
}
void VulkanView::setElevationTile(world::ElevationData tile) {
    impl->scene.setElevationData(std::move(tile));
}
void VulkanView::setAerialWindow(const world::AerialWindow& tiles) {
    impl->aerial=tiles;
}
void VulkanView::evictTerrainTiles(const std::vector<world::TileKey>& visible) {
    impl->terrainRequested = visible.size();
    impl->scene.evictTerrainTiles(visible);
}
bool VulkanView::terrainCalibrated() const { return impl->scene.terrainCalibrated(); }
world::Geodetic VulkanView::terrainCenter() const {
    return impl->planetMode ? workshopLocation() : impl->scene.locationAt(impl->streamEye());
}
VulkanView::StreamingView VulkanView::streamingView() const {
    StreamingView result{};
    result.center=terrainCenter();
    if(guidedFlight()) {
        result.destination=impl->journey->flight.route.destination;
        result.travelId=impl->travelId;
    }
    result.buildingRange_m=impl->scenery.buildingBudget();
    result.preloadCamera.eye=result.destination.value_or(result.center);
    result.separateArrival=bool(impl->arrival) && result.destination.has_value();
    if(impl->planetMode) {
        result.distance_m=result.aerialAltitude_m=10'000'000;
        result.space=true;
        return result;
    }
    constexpr float u=test_stand::unitsPerMeter;
    const auto eye=impl->streamEye();
    const auto forward=impl->rayForward;
    const float horizontal=std::hypot(forward.x,forward.y);
    if(horizontal>.001f) {
        result.preloadCamera.east=forward.x/horizontal;
        result.preloadCamera.north=forward.y/horizontal;
        result.preloadCamera.halfFov=std::atan(std::tan(impl->halfFov)*impl->rayAspect/horizontal);
    }
    const auto view=impl->localView(eye);
    result.distance_m=view.groundDistance_m([&]{return impl->scene.terrainHeightAt(eye)/u;});
    result.aerialAltitude_m=view.aerialAltitude_m();
    result.space=result.distance_m>=scene_depth::LocalView::space_m;
    // Aerial imagery always follows the real pose. During a distant flight
    // the visible atlas keeps its own plan alongside the destination plan.
    if(result.destination && !result.separateArrival) {
        result.distance_m=world::travel::clearance_m;
        result.space=false;
        return result;
    }
    const auto velocity=impl->travelVelocity();
    result.speed_m_s=std::hypot(velocity.x,velocity.y);
    if(!result.space && result.speed_m_s>0) {
        const float lead=u*view.lookahead_m(result.speed_m_s)/result.speed_m_s;
        result.ahead=impl->scene.locationAt({eye.x+lead*velocity.x,eye.y+lead*velocity.y,eye.z});
    }
    return result;
}
void VulkanView::setTerrainLod(int lod) { impl->scene.setTerrainLod(lod); }
void VulkanView::setPlanetOverview(bool enabled) { impl->setPlanetMode(enabled); }
void VulkanView::togglePlanetOverview() { impl->setPlanetMode(!impl->planetMode); }
bool VulkanView::planetOverview() const { return impl->planetMode; }
std::size_t VulkanView::workshopLocationIndex() const { return impl->scene.getWorkshopLocationIndex(); }
std::size_t VulkanView::workshopLocationCount() const { return impl->scene.getWorkshopLocationCount(); }
world::Geodetic VulkanView::workshopLocation() const { return impl->scene.getGlobalLocation(); }
world::SolarPosition VulkanView::solarPosition() const { return impl->scene.getSolarPosition(); }
world::LocalTime VulkanView::localTime() const { return impl->scene.localTime(); }
void VulkanView::setLocalTime(std::optional<world::LocalDateTime> value) { impl->scene.setLocalTime(value); }
std::string VulkanView::workshopLocationName() const { return std::string(impl->scene.getWorkshopLocation().name); }
ControlInput VulkanView::readControls(GUI& gui, std::size_t magnetos, bool hasCooling, float frameTime) {
    return impl->readControls(gui, magnetos, hasCooling, frameTime);
}
void VulkanView::draw(const SceneState<float>& state, GUI& gui, const DashboardData& data,
                            CFD_simulation* airflow) {
    // Retry inside this draw call. Input sampling, engine simulation and
    // scheduling the driving interval happen once in the application.
    for(;;) try {
        impl->sceneBuilt=false;
        if(exerciseDeviceLoss && worldScene->truck.driving && worldScene->truck.rpm>100)
            impl->uploadFault="Simulated truck entry device loss";
        else if(secondLoss && impl->shifted && worldScene->truck.driving)
            impl->uploadFault="Simulated driving device loss";
        impl->draw(state,gui,data,airflow);
        return;
    } catch (const vk::DeviceLostError& error) {
        const auto lost=impl->drawable.lose(impl->presentedFrames+1);
        impl->report(lost);
        impl->cancelUploads();
        const bool injected=bool(impl->probeUpload);
        if(injected) {
            if(!impl->probeUpload->unmapped) throw std::runtime_error("Upload not released on device loss");
            std::fprintf(stderr,"[recovery-upload] joined device=%llu frame=%llu tick=%llu\n",
                static_cast<unsigned long long>(lost.device),static_cast<unsigned long long>(lost.frame),
                static_cast<unsigned long long>(worldScene->truck.engineSteps));
            secondLoss=exerciseDeviceLoss && std::getenv("ENGINE_TEST_REPEAT_LOSS")!=nullptr;
            exerciseDeviceLoss=false;
        }
        impl->logDeviceLoss(error.what());
        if(impl->engineBaseline && !impl->liveEntry) throw;
        // A single driver reset may take longer than the old wall-clock
        // retry window. Count progress only when frames actually present.
        if(earlierLoss && impl->presentedFrames-*earlierLoss<1800) {
            if(impl->engineBaseline) throw;
            if(!display->retry("Repeated graphics failures. Retry fullscreen recovery or cancel to exit.")) {
                glfwSetWindowShouldClose(impl->window.get(),GLFW_TRUE);
                return;
            }
            previousLoss.reset();
        }
        earlierLoss=previousLoss;
        previousLoss=impl->presentedFrames;
        const bool menu=impl->mainMenu,entered=impl->enteredWorkshop,live=impl->liveEntry;
        const auto anchor=impl->anchor;
        const auto scripted=impl->scriptedDriving;
        const auto failed=impl->adapter.getProperties();
        const auto benchmark=impl->engineBaseline;
        const auto elapsed=impl->baselineTime;
        const auto shifted=impl->shifted;
        const auto frames=impl->presentedFrames;
        const float remaining=impl->sceneBuilt ? 0.f : impl->uiInput.seconds;
        const auto motion=impl->cameraMotion;
        const auto inspection=impl->trainInspection;
        const auto clock=impl->drivingClock;
        const auto pending=impl->pendingDrive;
        const auto keyState=impl->uiInput.keys;
        const auto freeEye=impl->freeEye;
        const auto freeCamera=impl->freeCamera;
        const auto avatarError=impl->avatarError;
        const auto freeYaw=impl->freeYaw;
        const auto credit=impl->advancedDuringPresent;
        const auto quality=impl->adaptiveRange;
        const auto chase=impl->truckCamera;
        const auto scenery=impl->scenery;
        const auto camera=impl->camera;
        const auto launch=impl->stockLaunch, drawing=impl->truckDrawing;
        const auto fetch=impl->chart.fetch;
        const auto weather=impl->chart.weather.fetch;
        const auto power=impl->powerSettings;
        const auto radio=impl->radioOn;
        const auto tuner=impl->tuner;
        const auto overlays=impl->overlaysVisible;
        {
            // cancelInteraction restores the exit key through the bound input frame.
            workshop_ui::Frame scope(impl->consoleCanvas,impl->uiInput);
            gui.cancelInteraction();
        }
        impl.reset();
        while(!impl) {
            try {
                if(benchmark && live && std::getenv("ENGINE_TEST_REBUILD_FAILURE")!=nullptr)
                    throw std::runtime_error("Injected device reconstruction failure");
                impl=std::make_unique<Impl>(*display,*worldScene,benchmark,&failed);
            } catch(const std::exception& e) {
                std::fprintf(stderr,"[graphics] rebuild failed device=%s driver=%u frame=%llu operation=create-renderer error=%s\n",
                    failed.deviceName.data(),failed.driverVersion,static_cast<unsigned long long>(frames),e.what());
                display->detach();
                if(benchmark) throw;
                const std::string message=std::string("Fullscreen recovery failed. Retry or cancel to exit.\n")+e.what();
                if(!display->retry(message.c_str())) throw;
            }
        }
        impl->liveEntry=live;
        impl->scriptedDriving=scripted;
        impl->baselineTime=elapsed;
        impl->shifted=shifted;
        impl->presentedFrames=frames;
        impl->drivingClock=clock;
        impl->pendingDrive=pending;
        impl->uiInput.keys=keyState;
        // A post-build loss already consumed this interval. A pending
        // drive is independent and survives until the submission takes it.
        impl->uiInput.seconds=remaining;
        impl->replayProbe=injected;
        impl->freeEye=freeEye;
        impl->freeCamera=freeCamera;
        impl->freeYaw=freeYaw;
        impl->advancedDuringPresent=credit;
        impl->adaptiveRange=quality;
        impl->truckCamera=chase;
        impl->scenery=scenery;
        impl->camera=camera;
        impl->stockLaunch=launch;
        impl->truckDrawing=drawing;
        impl->chart.fetch=fetch;
        impl->chart.weather.fetch=weather;
        impl->powerSettings=power;
        impl->radioOn=radio;
        impl->tuner=tuner;
        impl->overlaysVisible=overlays;
        impl->mainMenu=menu;
        impl->enteredWorkshop=entered;
        impl->setAnchor(anchor);
        impl->cameraMotion=motion;
        impl->trainInspection=inspection;
        impl->avatarError=avatarError;
        impl->updateTitle();
        std::fprintf(stderr,"[T4] Vulkan renderer restored at %.1f rpm\n",worldScene->truck.rpm);
    }
}
std::string VulkanView::loadAvatar(const std::filesystem::path& path) {
    impl->pendingAvatar = path;
    impl->loadPendingAvatar();
    return impl->avatarError;
}
std::string VulkanView::getAvatarName() const { return impl->scene.getAvatarName(); }

view_settings::Settings VulkanView::getSettings() const {
    return impl->captureSettings();
}

void VulkanView::setSettings(const view_settings::Settings& settings) {
    auto& scene = impl->scene;
    const auto before = getSettings();
    impl->scenery=settings.scenery;
    impl->camera = {std::clamp(settings.camera.exposure_s, 0.0f, view_settings::maxExposure_s),
                    std::clamp(settings.camera.readout_s, 0.0f, view_settings::maxReadout_s),
                    std::clamp(settings.camera.definition, 0.0f, 1.0f)};
    scene.setSmokeLines(settings.smoke.enabled);
    scene.setSmokeRakePosition(settings.smoke.position);
    scene.setSmokeRakeHeight_m(settings.smoke.height_m);
    scene.setSmokeRakeHorizontal(settings.smoke.horizontal);
    scene.setSmokeDiffusion(settings.smoke.diffusion);
    scene.setSmokeNozzleSpacing(settings.smoke.spacing);
    scene.setEngineerEnabled(settings.engineer.enabled);
    if (settings.engineer.feet_m != before.engineer.feet_m || settings.engineer.heading_rad != before.engineer.heading_rad) {
        scene.placeEngineer(settings.engineer.feet_m, settings.engineer.heading_rad);
    }
    scene.setWing(settings.obstacle.enabled);
    scene.setXRay(settings.xray);
    scene.setXRayGroups(settings.xrayGroups);
    const auto& o = settings.obstacle;
    const auto& b = before.obstacle;
    if (o.type != b.type || o.offset_m != b.offset_m || o.yaw_rad != b.yaw_rad || o.pitch_rad != b.pitch_rad
        || o.roll_rad != b.roll_rad) {
        const int type = ((o.type % test_stand::flowObstacleTypeCount) + test_stand::flowObstacleTypeCount)
                         % test_stand::flowObstacleTypeCount;
        scene.setFlowObstaclePose({test_stand::FlowObstacleType(type), o.offset_m, o.yaw_rad, o.pitch_rad, o.roll_rad});
    }
    if (settings.smoke.enabled != before.smoke.enabled || settings.obstacle.enabled != before.obstacle.enabled
        || settings.xray != before.xray) {
        impl->updateTitle();
    }
}

std::optional<engine_editor::PartRef> VulkanView::getSelection() const { return impl->scene.getSelection(); }
void VulkanView::selectPart(const EngineLayout<float>& layout, engine_editor::PartRef part) {
    impl->selectPart(layout, part);
}
void VulkanView::restoreSelection(std::optional<engine_editor::PartRef> part) {
    impl->dialogue.endInspection();
    impl->scene.setSelection(part);
}

view_settings::Ranges VulkanView::getRanges() const {
    const auto& scene = impl->scene;
    view_settings::Ranges ranges;
    const auto area = scene.getEngineerArea();
    ranges.engineerArea_m = {area.x_m, area.y_m};
    ranges.obstacleOffset_m = scene.getFlowObstacleOffsetRange();
    for (int i = 0; i < test_stand::flowObstacleTypeCount; ++i) {
        ranges.obstacleNames.emplace_back(test_stand::flowObstacleName(test_stand::FlowObstacleType(i)));
    }
    const auto stand = test_stand::layout(impl->viewModel);
    ranges.engineerDefaultFeet_m = stand.engineer_m;
    ranges.engineerDefaultHeading_rad = stand.engineerHeading_rad;
    return ranges;
}

} // namespace SimulatorSandbox
