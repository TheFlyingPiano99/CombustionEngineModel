#include <raylib.h>  // ahead of raymath, for its image decoders
#include "vulkan_engine_view.hpp"
#include "engine_scene.hpp"
#include <algorithm>
#include <array>
#include <cctype>
#include <cstddef>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <limits>
#include <map>
#include <random>
#include <stdexcept>
#include <string>
#include <tuple>
#include <utility>
#include <vector>
#include <vulkan/vulkan.hpp>
#define GLFW_INCLUDE_NONE
#include <GLFW/glfw3.h>

namespace {
    constexpr auto forever = std::numeric_limits<uint64_t>::max();
    // Motion blur: the fast movers - the propeller and, in X-ray mode, the engine's insides - are drawn at up to
    // this many moments of every displayed frame, fewer when their vertices would exceed the budget per frame.
    constexpr uint32_t propellerSubframes = 256;
    constexpr uint32_t minimumSubframes = 48;
    constexpr double subframeVertexBudget = 24e6;
    constexpr auto sceneFormat = vk::Format::eR16G16B16A16Sfloat;

    void check(vk::Result result, const char* operation) {
        if (result != vk::Result::eSuccess) {
            throw std::runtime_error(std::string(operation) + ": " + vk::to_string(result));
        }
    }

    std::vector<uint32_t> readShader(const char* name) {
        const std::string path = std::string(ENGINE_SHADER_DIR) + "/" + name;
        std::ifstream input(path, std::ios::binary | std::ios::ate);
        const std::streamoff size = input.tellg();
        if (size <= 0 || size % sizeof(uint32_t) != 0) {
            throw std::runtime_error("Invalid Vulkan shader: " + path);
        }
        std::vector<uint32_t> words(static_cast<std::size_t>(size) / sizeof(uint32_t));
        input.seekg(0);
        if (!input.read(reinterpret_cast<char*>(words.data()), size)) {
            throw std::runtime_error("Could not read Vulkan shader: " + path);
        }
        return words;
    }

    struct CameraPush {
        float16 viewProjection;
        Vector4 eye;
    };

    // The avatar's material for character.vert/.frag and character_outline.vert/.frag.
    struct CharacterPush {
        float16 viewProjection;
        Vector4 eye;
        Vector4 baseColor;
        Vector4 shade;
        Vector4 emissive;
    };
    static_assert(sizeof(CharacterPush) <= 128, "Vulkan guarantees 128 bytes of push constants");

    // Sub-frame 0 is now and sub-frame k > 0 lies (k - 1 + phase) / (count - 1) of the span back (matches
    // motion_blur.frag, which sums every sub-frame's weight from the spacing).
    struct BlurPush {
        uint32_t count;
        float phase;
        float centreTop;
        float centreBottom;
        float halfWidth;
        float jitter;
        uint32_t seed;
        uint32_t hasGlass;
    };
    static_assert(sizeof(BlurPush) <= 128, "Vulkan guarantees 128 bytes of push constants");

    // One sub-frame of the moving parts for propeller_blur.vert/.frag: the camera, which moment, the shutter, and
    // how many parts' transforms each moment holds.
    struct PropellerPush {
        float16 viewProjection;
        Vector4 eye;
        uint32_t index;
        float centreTop;
        float centreBottom;
        float halfWidth;
        float jitter;
        uint32_t seed;
        uint32_t partCount;
        uint32_t hasGlass;
    };
    static_assert(sizeof(PropellerPush) <= 128, "Vulkan guarantees 128 bytes of push constants");

    // A moving part's transform and time at one sub-frame, as propeller_blur.vert reads them (std430).
    struct PropellerMoment {
        float16 model;
        float time;
        float padding[3];
    };
    static_assert(sizeof(PropellerMoment) == 80);

    // The hangar's light as lighting.glsl reads it (std140).
    constexpr uint32_t maxFlameLights = 8;
    constexpr uint32_t shadowMapSize = 2048;
    struct LightingUniform {
        float16 lampViewProjection;
        Vector4 lampPosition;    // w: range
        Vector4 lampColor;       // w: a shadow map texel
        Vector4 lampAxis;
        Vector4 skyDirection;
        Vector4 skyColor;
        Vector4 ambient;
        Vector4 hallMin;
        Vector4 hallMax;         // w: how much of the sky reaches under the roof
        int32_t counts[4];
        Vector4 flamePosition[maxFlameLights];
        Vector4 flameColor[maxFlameLights];
    };
    static_assert(sizeof(LightingUniform) == 464);
    static_assert(EngineScene::maxFlameLights == maxFlameLights);

    struct GpuTexture {
        vk::UniqueImage image;
        vk::UniqueDeviceMemory memory;
        vk::UniqueImageView view;
    };

    enum class SceneBlend { opaque, translucent, alphaLayer, depthOnly };

    struct Swapchain {
        vk::Extent2D extent;
        vk::UniqueSwapchainKHR swapchain;
        std::vector<vk::UniqueImageView> colors;
        GpuTexture sceneColor, sceneDepth, propellerSum, propellerDepth;
        GpuTexture glassColor, glassDepth;
        vk::UniqueRenderPass sceneRenderPass, propellerRenderPass, presentRenderPass;
        vk::UniquePipeline pipeline;
        vk::UniquePipeline characterPipeline, outlinePipeline;
        vk::UniquePipeline glassPipeline, glassDepthPipeline;
        vk::UniquePipeline propellerDepthPipeline, propellerPipeline;
        vk::UniquePipeline blurPipeline, presentDustPipeline;
        vk::UniqueFramebuffer sceneFramebuffer, glassFramebuffer, propellerFramebuffer;
        std::vector<vk::UniqueFramebuffer> framebuffers;        // per swapchain image
        // A present wait can outlive the submission fence. Reuse its semaphore only after reacquiring that image.
        std::vector<vk::UniqueSemaphore> rendered;
    };
}

struct VulkanEngineView::Impl {
    std::unique_ptr<GLFWwindow, decltype(&glfwDestroyWindow)> window{nullptr, glfwDestroyWindow};
    vk::UniqueInstance instance;
    vk::UniqueSurfaceKHR surface;
    vk::PhysicalDevice adapter;
    uint32_t queueFamily{};
    vk::UniqueDevice device;
    vk::Queue queue;
    vk::UniqueCommandPool commandPool;
    vk::UniqueCommandBuffer command;
    vk::UniqueSemaphore acquired;
    vk::UniqueFence finished;
    vk::UniqueDeviceMemory vertexMemory;
    vk::UniqueBuffer vertexBuffer;
    vk::DeviceSize vertexCapacity{};
    vk::UniquePipelineLayout pipelineLayout;
    vk::UniqueShaderModule vertexShader, fragmentShader, glassFragmentShader, dustFragmentShader;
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
    vk::Format depthFormat = vk::Format::eD16Unorm;      // sampled by the propeller's sub-frames
    vk::Format propellerSumFormat = vk::Format::eR16G16B16A16Sfloat;
    view_settings::Camera camera;
    EngineSceneState<float> previousState;
    bool havePreviousState = false;
    std::minstd_rand shutterJitter{0x5EED};
    std::vector<EngineSceneVertex> frameVertices;  // the frame's scene, then the moving geometry at rest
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
    vk::UniqueRenderPass shadowRenderPass;
    vk::UniqueFramebuffer shadowFramebuffer;
    vk::UniquePipeline shadowPipeline, characterShadowPipeline;
    std::unique_ptr<Swapchain> frame;
    EngineScene scene;
    int framebufferWidth{}, framebufferHeight{};
    bool dragging = false;
    bool clickCandidate = false;
    double pressX = 0, pressY = 0;
    double previousMouseX{}, previousMouseY{};
    float azimuth = -0.83f;
    float elevation = 0.44f;
    float zoom = 13.0f;
    float standZoom = 13.0f;     // the default distance for the current engine's stand
    EngineSceneModel viewModel = EngineSceneModel::v8;
    // What the camera orbits; F steps to the next one that is in the scene.
    enum class Anchor { engine, engineer, obstacle };
    Anchor anchor = Anchor::engine;
    Vector3 target{0.3f, 0, -1.2f};
    std::filesystem::path pendingAvatar;  // dropped onto the window, loaded before the next frame
    std::string avatarError;

    Impl(const std::filesystem::path& avatarPath, std::optional<bool> clothSkirt) : scene(avatarPath, clothSkirt) {
        if (glfwInit() == GLFW_FALSE || glfwVulkanSupported() == GLFW_FALSE) {
            throw std::runtime_error("GLFW could not find a Vulkan loader and display backend");
        }
        glfwDefaultWindowHints();
        glfwWindowHint(GLFW_CLIENT_API, GLFW_NO_API);
        window.reset(glfwCreateWindow(850, 620, "Vulkan Engine View", nullptr, nullptr));
        if (!window) {
            throw std::runtime_error("Could not open the Vulkan engine window");
        }
        glfwSetWindowSizeLimits(window.get(), 400, 300, GLFW_DONT_CARE, GLFW_DONT_CARE);
        glfwSetWindowUserPointer(window.get(), this);
        glfwSetScrollCallback(window.get(), [](GLFWwindow* handle, double, double delta) {
            auto& view = *static_cast<Impl*>(glfwGetWindowUserPointer(handle));
            view.zoom = std::clamp(view.zoom * std::exp(float(-0.09 * delta)), 2.5f, 2.3f * std::max(13.0f, view.standZoom));
        });
        // F moves the orbit on to the next of the engine, the engineer and the flow obstacle that is in the scene
        // (the target glides over); K puts the cloth
        // skirt on the avatar or takes it off; W puts the flow obstacle into the airflow or takes it out, L
        // switches the smoke lines and X the X-ray view of the engine's insides. The dashboard's dialogs set the
        // camera's shutter and the rest.
        glfwSetKeyCallback(window.get(), [](GLFWwindow* handle, int key, int, int action, int) {
            if (action != GLFW_PRESS) return;
            auto& view = *static_cast<Impl*>(glfwGetWindowUserPointer(handle));
            if (key == GLFW_KEY_F) {
                view.setAnchor(view.nextAnchor(view.anchor));
            } else if (key == GLFW_KEY_W) {
                view.scene.setWing(!view.scene.getWing());
                view.updateTitle();
            } else if (key == GLFW_KEY_L) {
                view.scene.setSmokeLines(!view.scene.getSmokeLines());
                view.updateTitle();
            } else if (key == GLFW_KEY_X) {
                view.scene.setXRay(!view.scene.getXRay());
                view.updateTitle();
            } else if (key == GLFW_KEY_K && view.scene.getCharacterModel()) {
                view.scene.setClothSkirt(!view.scene.getClothSkirt());
                view.updateTitle();
            }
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
        const vk::ApplicationInfo app("Combustion Engine Model", 1, "Engine View", 1, VK_API_VERSION_1_0);
        uint32_t extensionCount = 0;
        const auto extensions = glfwGetRequiredInstanceExtensions(&extensionCount);
        if (!extensions || extensionCount == 0) {
            throw std::runtime_error("GLFW did not provide Vulkan surface extensions");
        }
        instance = vk::createInstanceUnique(vk::InstanceCreateInfo({}, &app, 0, nullptr, extensionCount, extensions));
        VkSurfaceKHR rawSurface{};
        check(vk::Result(glfwCreateWindowSurface(*instance, window.get(), nullptr, &rawSurface)), "Create Vulkan surface");
        surface = vk::UniqueSurfaceKHR(rawSurface, {*instance});
        for (const auto candidate : instance->enumeratePhysicalDevices()) {
            const auto extensions = candidate.enumerateDeviceExtensionProperties();
            if (std::none_of(extensions.begin(), extensions.end(), [](const auto& extension) {
                    return std::strcmp(extension.extensionName, VK_KHR_SWAPCHAIN_EXTENSION_NAME) == 0;
                })) {
                continue;
            }
            const auto families = candidate.getQueueFamilyProperties();
            for (uint32_t i = 0; i < families.size(); ++i) {
                if ((families[i].queueFlags & vk::QueueFlagBits::eGraphics) && candidate.getSurfaceSupportKHR(i, *surface)) {
                    adapter = candidate;
                    queueFamily = i;
                    break;
                }
            }
            if (adapter) {
                break;
            }
        }
        if (!adapter) {
            throw std::runtime_error("No Vulkan GPU supports graphics and presentation to the engine window");
        }
        const float priority = 1;
        const vk::DeviceQueueCreateInfo queueInfo({}, queueFamily, 1, &priority);
        const char* swapExtension = VK_KHR_SWAPCHAIN_EXTENSION_NAME;
        device = adapter.createDeviceUnique(vk::DeviceCreateInfo({}, 1, &queueInfo, 0, nullptr, 1, &swapExtension));
        queue = device->getQueue(queueFamily, 0);
        commandPool = device->createCommandPoolUnique({vk::CommandPoolCreateFlagBits::eResetCommandBuffer, queueFamily});
        auto commands = device->allocateCommandBuffersUnique({*commandPool, vk::CommandBufferLevel::ePrimary, 1});
        command = std::move(commands.front());
        acquired = device->createSemaphoreUnique({});
        finished = device->createFenceUnique({vk::FenceCreateFlagBits::eSignaled});
        ensureVertexCapacity(400'000 * sizeof(EngineSceneVertex));
        const vk::PushConstantRange camera(vk::ShaderStageFlagBits::eVertex | vk::ShaderStageFlagBits::eFragment,
                                           0, sizeof(CameraPush));
        const std::array lightingBindings{
            vk::DescriptorSetLayoutBinding(0, vk::DescriptorType::eUniformBuffer, 1,
                                           vk::ShaderStageFlagBits::eVertex | vk::ShaderStageFlagBits::eFragment),
            vk::DescriptorSetLayoutBinding(1, vk::DescriptorType::eCombinedImageSampler, 1,
                                           vk::ShaderStageFlagBits::eFragment)};
        lightingSetLayout = device->createDescriptorSetLayoutUnique(
            {{}, uint32_t(lightingBindings.size()), lightingBindings.data()});
        pipelineLayout = device->createPipelineLayoutUnique({{}, 1, &*lightingSetLayout, 1, &camera});
        const auto load = [&](const char* path) {
            const auto code = readShader(path);
            return device->createShaderModuleUnique({{}, code.size() * sizeof(uint32_t), code.data()});
        };
        vertexShader = load("engine_scene.vert.spv");
        fragmentShader = load("engine_scene.frag.spv");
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
        createBlurLayout();
        createCharacterLayout();
        createLighting();
        if (const auto* model = scene.getCharacterModel()) {
            uploadCharacter(*model);
        }
        updateTitle();
    }

    ~Impl() {
        // Destructors must not throw, including when a device-lost error is unwinding draw().
        if (device) {
            vkDeviceWaitIdle(*device);
        }
    }

    bool anchorAvailable(Anchor candidate) const {
        switch (candidate) {
        case Anchor::engineer: return scene.getEngineerEnabled();
        case Anchor::obstacle: return scene.getFlowObstacleFocus().has_value();
        case Anchor::engine:
        default: return true;
        }
    }

    // The anchor after from in the cycle that is in the scene; the engine always is.
    Anchor nextAnchor(Anchor from) const {
        constexpr std::array cycle{Anchor::engine, Anchor::engineer, Anchor::obstacle};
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
        anchor = next;
        zoom = anchorZoom(anchor);
    }

    void updateTitle() {
        std::string title = "Vulkan Engine View - drag to orbit, scroll to zoom, F: camera on engine/engineer/obstacle, W: flow obstacle "
                            + std::string(scene.getWing() ? "off" : "on") + ", L: smoke lines "
                            + std::string(scene.getSmokeLines() ? "off" : "on") + ", X: X-ray "
                            + std::string(scene.getXRay() ? "off" : "on") + ", drop a .vrm file to change the engineer";
        if (scene.getEditor()) {
            title = "Vulkan Engine View - ENGINE EDITOR: click a part to select it, drag to orbit, scroll to zoom";
        }
        if (scene.getCharacterModel()) {
            title += ", K: cloth skirt " + std::string(scene.getClothSkirt() ? "off" : "on") + " - "
                     + scene.getAvatarName();
        }
        if (!avatarError.empty()) {
            title += " - " + avatarError;
        }
        glfwSetWindowTitle(window.get(), title.c_str());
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

    vk::UniqueDeviceMemory allocate(vk::MemoryRequirements requirements, vk::MemoryPropertyFlags flags) const {
        const auto memory = adapter.getMemoryProperties();
        for (uint32_t i = 0; i < memory.memoryTypeCount; ++i) {
            if ((requirements.memoryTypeBits & (1u << i)) && (memory.memoryTypes[i].propertyFlags & flags) == flags) {
                return device->allocateMemoryUnique({requirements.size, i});
            }
        }
        throw std::runtime_error("No suitable Vulkan memory type for the engine view");
    }

    vk::UniqueImageView imageView(vk::Image image, vk::Format format, vk::ImageAspectFlagBits aspect) const {
        return device->createImageViewUnique({{}, image, vk::ImageViewType::e2D, format, {}, {aspect, 0, 1, 0, 1}});
    }

    std::pair<vk::UniqueBuffer, vk::UniqueDeviceMemory> hostBuffer(vk::DeviceSize size, vk::BufferUsageFlags usage,
                                                                   const void* contents = nullptr) const {
        auto buffer = device->createBufferUnique({{}, size, usage});
        auto memory = allocate(device->getBufferMemoryRequirements(*buffer),
                               vk::MemoryPropertyFlagBits::eHostVisible | vk::MemoryPropertyFlagBits::eHostCoherent);
        device->bindBufferMemory(*buffer, *memory, 0);
        if (contents) {
            std::memcpy(device->mapMemory(*memory, 0, size), contents, size);
            device->unmapMemory(*memory);
        }
        return {std::move(buffer), std::move(memory)};
    }

    // An sRGB texture with its mip chain blitted on the GPU when the format allows it.
    GpuTexture uploadTexture(uint32_t width, uint32_t height, const void* rgba) const {
        constexpr auto format = vk::Format::eR8G8B8A8Srgb;
        const auto features = adapter.getFormatProperties(format).optimalTilingFeatures;
        const auto blitting = vk::FormatFeatureFlagBits::eBlitSrc | vk::FormatFeatureFlagBits::eBlitDst
                              | vk::FormatFeatureFlagBits::eSampledImageFilterLinear;
        const uint32_t levels = (features & blitting) == blitting
                                    ? 1 + uint32_t(std::floor(std::log2(double(std::max(width, height))))) : 1;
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
        const auto barrier = [&](uint32_t level, uint32_t count, vk::ImageLayout from, vk::ImageLayout to,
                                 vk::AccessFlags fromAccess, vk::AccessFlags toAccess, vk::PipelineStageFlags fromStage,
                                 vk::PipelineStageFlags toStage) {
            const vk::ImageMemoryBarrier transition(fromAccess, toAccess, from, to, VK_QUEUE_FAMILY_IGNORED,
                                                    VK_QUEUE_FAMILY_IGNORED, *texture.image,
                                                    {vk::ImageAspectFlagBits::eColor, level, count, 0, 1});
            upload.pipelineBarrier(fromStage, toStage, {}, {}, {}, transition);
        };
        using Layout = vk::ImageLayout;
        using Access = vk::AccessFlagBits;
        using Stage = vk::PipelineStageFlagBits;
        barrier(0, levels, Layout::eUndefined, Layout::eTransferDstOptimal, {}, Access::eTransferWrite,
                Stage::eTopOfPipe, Stage::eTransfer);
        upload.copyBufferToImage(*staging, *texture.image, Layout::eTransferDstOptimal,
                                 vk::BufferImageCopy(0, 0, 0, {vk::ImageAspectFlagBits::eColor, 0, 0, 1}, {0, 0, 0},
                                                     {width, height, 1}));
        int32_t w = int32_t(width), h = int32_t(height);
        for (uint32_t level = 1; level < levels; ++level) {
            barrier(level - 1, 1, Layout::eTransferDstOptimal, Layout::eTransferSrcOptimal, Access::eTransferWrite,
                    Access::eTransferRead, Stage::eTransfer, Stage::eTransfer);
            const int32_t nw = std::max(1, w / 2), nh = std::max(1, h / 2);
            const vk::ImageBlit blit({vk::ImageAspectFlagBits::eColor, level - 1, 0, 1},
                                     {vk::Offset3D{0, 0, 0}, vk::Offset3D{w, h, 1}},
                                     {vk::ImageAspectFlagBits::eColor, level, 0, 1},
                                     {vk::Offset3D{0, 0, 0}, vk::Offset3D{nw, nh, 1}});
            upload.blitImage(*texture.image, Layout::eTransferSrcOptimal, *texture.image, Layout::eTransferDstOptimal,
                             blit, vk::Filter::eLinear);
            barrier(level - 1, 1, Layout::eTransferSrcOptimal, Layout::eShaderReadOnlyOptimal, Access::eTransferRead,
                    Access::eShaderRead, Stage::eTransfer, Stage::eFragmentShader);
            w = nw;
            h = nh;
        }
        barrier(levels - 1, 1, Layout::eTransferDstOptimal, Layout::eShaderReadOnlyOptimal, Access::eTransferWrite,
                Access::eShaderRead, Stage::eTransfer, Stage::eFragmentShader);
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
        device->waitIdle();
        vertexBuffer.reset();
        vertexMemory.reset();
        vertexCapacity = std::max(bytes + bytes / 2, vk::DeviceSize(400'000 * sizeof(EngineSceneVertex)));
        std::tie(vertexBuffer, vertexMemory) = hostBuffer(vertexCapacity, vk::BufferUsageFlagBits::eVertexBuffer);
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
        }
        if (supports(vk::Format::eR32G32B32A32Sfloat, vk::FormatFeatureFlagBits::eColorAttachmentBlend
                                                          | vk::FormatFeatureFlagBits::eSampledImage)) {
            propellerSumFormat = vk::Format::eR32G32B32A32Sfloat;
        }

        const auto sampled = [](uint32_t binding) {
            return vk::DescriptorSetLayoutBinding(binding, vk::DescriptorType::eCombinedImageSampler, 1,
                                                  vk::ShaderStageFlagBits::eFragment);
        };
        const std::array blurBindings{sampled(0), sampled(1), sampled(2), sampled(3)};
        blurSetLayout = device->createDescriptorSetLayoutUnique({{}, uint32_t(blurBindings.size()), blurBindings.data()});
        const vk::PushConstantRange push(vk::ShaderStageFlagBits::eFragment, 0, sizeof(BlurPush));
        blurPipelineLayout = device->createPipelineLayoutUnique({{}, 1, &*blurSetLayout, 1, &push});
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
        const std::array poolSizes{vk::DescriptorPoolSize(vk::DescriptorType::eCombinedImageSampler, 7),
                                   vk::DescriptorPoolSize(vk::DescriptorType::eStorageBuffer, 1)};
        blurPool = device->createDescriptorPoolUnique({{}, 2, uint32_t(poolSizes.size()), poolSizes.data()});
        const std::array setLayouts{*blurSetLayout, *propellerSetLayout};
        const auto sets = device->allocateDescriptorSets({*blurPool, uint32_t(setLayouts.size()), setLayouts.data()});
        blurSet = sets[0];
        propellerSet = sets[1];
        ensureMomentCapacity(propellerSubframes * 64 * sizeof(PropellerMoment));
    }

    // The moments' storage grows with the moving parts (every part's transform at every sub-frame).
    void ensureMomentCapacity(vk::DeviceSize bytes) {
        if (bytes <= momentCapacity && momentBuffer) {
            return;
        }
        device->waitIdle();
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

    /*
        The hangar's lighting: a uniform buffer rewritten every frame, and the lamp's shadow map - a depth image
        rendered from the bulb down its shade's axis before the scene, then sampled with depth comparison.
    */
    void createLighting() {
        std::tie(lightingBuffer, lightingMemory) = hostBuffer(sizeof(LightingUniform), vk::BufferUsageFlagBits::eUniformBuffer);
        using Usage = vk::ImageUsageFlagBits;
        using Layout = vk::ImageLayout;
        using Stage = vk::PipelineStageFlagBits;
        using Access = vk::AccessFlagBits;
        shadowMap.image = device->createImageUnique(
            {{}, vk::ImageType::e2D, depthFormat, {shadowMapSize, shadowMapSize, 1}, 1, 1, vk::SampleCountFlagBits::e1,
             vk::ImageTiling::eOptimal, Usage::eDepthStencilAttachment | Usage::eSampled});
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
            vk::SubpassDependency(0, VK_SUBPASS_EXTERNAL, Stage::eLateFragmentTests, Stage::eFragmentShader,
                                  Access::eDepthStencilAttachmentWrite, Access::eShaderRead)};
        shadowRenderPass = device->createRenderPassUnique(
            {{}, 1, &depth, 1, &subpass, uint32_t(dependencies.size()), dependencies.data()});
        shadowFramebuffer = device->createFramebufferUnique(
            {{}, *shadowRenderPass, 1, &*shadowMap.view, shadowMapSize, shadowMapSize, 1});

        const vk::VertexInputBindingDescription sceneBinding(0, sizeof(EngineSceneVertex), vk::VertexInputRate::eVertex);
        const std::array sceneAttributes{
            vk::VertexInputAttributeDescription(0, 0, vk::Format::eR32G32B32Sfloat, offsetof(EngineSceneVertex, position)),
            vk::VertexInputAttributeDescription(1, 0, vk::Format::eR32G32B32Sfloat, offsetof(EngineSceneVertex, normal)),
            vk::VertexInputAttributeDescription(2, 0, vk::Format::eR32G32B32A32Sfloat, offsetof(EngineSceneVertex, material))};
        shadowPipeline = createShadowPipeline(
            *vertexShader, *pipelineLayout,
            {{}, 1, &sceneBinding, uint32_t(sceneAttributes.size()), sceneAttributes.data()});
        const vk::VertexInputBindingDescription characterBinding(0, sizeof(CharacterVertex), vk::VertexInputRate::eVertex);
        const std::array characterAttributes{
            vk::VertexInputAttributeDescription(0, 0, vk::Format::eR32G32B32Sfloat, offsetof(CharacterVertex, position)),
            vk::VertexInputAttributeDescription(1, 0, vk::Format::eR32G32B32Sfloat, offsetof(CharacterVertex, normal)),
            vk::VertexInputAttributeDescription(2, 0, vk::Format::eR32G32Sfloat, offsetof(CharacterVertex, u))};
        characterShadowPipeline = createShadowPipeline(
            *characterVertexShader, *characterPipelineLayout,
            {{}, 1, &characterBinding, uint32_t(characterAttributes.size()), characterAttributes.data()});

        const std::array poolSizes{vk::DescriptorPoolSize(vk::DescriptorType::eUniformBuffer, 1),
                                   vk::DescriptorPoolSize(vk::DescriptorType::eCombinedImageSampler, 1)};
        lightingPool = device->createDescriptorPoolUnique({{}, 1, uint32_t(poolSizes.size()), poolSizes.data()});
        lightingSet = device->allocateDescriptorSets({*lightingPool, 1, &*lightingSetLayout}).front();
        const vk::DescriptorBufferInfo uniforms(*lightingBuffer, 0, sizeof(LightingUniform));
        const vk::DescriptorImageInfo shadow(*shadowSampler, *shadowMap.view, Layout::eDepthStencilReadOnlyOptimal);
        const std::array writes{
            vk::WriteDescriptorSet(lightingSet, 0, 0, 1, vk::DescriptorType::eUniformBuffer, nullptr, &uniforms),
            vk::WriteDescriptorSet(lightingSet, 1, 0, 1, vk::DescriptorType::eCombinedImageSampler, &shadow)};
        device->updateDescriptorSets(writes, {});

        // Until the first shadow pass, the shadow map must already be in its sampled layout.
        auto commands = device->allocateCommandBuffersUnique({*commandPool, vk::CommandBufferLevel::ePrimary, 1});
        const auto& setup = *commands.front();
        setup.begin({vk::CommandBufferUsageFlagBits::eOneTimeSubmit});
        const vk::ImageMemoryBarrier readable({}, Access::eShaderRead, Layout::eUndefined,
                                              Layout::eDepthStencilReadOnlyOptimal, VK_QUEUE_FAMILY_IGNORED,
                                              VK_QUEUE_FAMILY_IGNORED, *shadowMap.image,
                                              {vk::ImageAspectFlagBits::eDepth, 0, 1, 0, 1});
        setup.pipelineBarrier(Stage::eTopOfPipe, Stage::eFragmentShader, {}, {}, {}, readable);
        setup.end();
        queue.submit(vk::SubmitInfo(0, nullptr, nullptr, 1, &setup));
        queue.waitIdle();
    }

    // Depth only, from the lamp: both faces cast (thin sheets have one), biased against acne.
    vk::UniquePipeline createShadowPipeline(vk::ShaderModule vertex, vk::PipelineLayout layout,
                                            const vk::PipelineVertexInputStateCreateInfo& inputs) const {
        const vk::PipelineShaderStageCreateInfo stage({}, vk::ShaderStageFlagBits::eVertex, vertex, "main");
        const vk::PipelineInputAssemblyStateCreateInfo triangles({}, vk::PrimitiveTopology::eTriangleList);
        const vk::Viewport viewport(0, 0, float(shadowMapSize), float(shadowMapSize), 0, 1);
        const vk::Rect2D scissor({0, 0}, {shadowMapSize, shadowMapSize});
        const vk::PipelineViewportStateCreateInfo region({}, 1, &viewport, 1, &scissor);
        const vk::PipelineRasterizationStateCreateInfo raster({}, VK_FALSE, VK_FALSE, vk::PolygonMode::eFill,
                                                              vk::CullModeFlagBits::eNone,
                                                              vk::FrontFace::eCounterClockwise, VK_TRUE, 1.25f, 0, 1.75f, 1);
        const vk::PipelineMultisampleStateCreateInfo samples({}, vk::SampleCountFlagBits::e1);
        const vk::PipelineDepthStencilStateCreateInfo depth({}, VK_TRUE, VK_TRUE, vk::CompareOp::eLess);
        const vk::PipelineColorBlendStateCreateInfo blend({}, VK_FALSE, vk::LogicOp::eCopy, 0, nullptr);
        auto result = device->createGraphicsPipelineUnique({},
            {{}, 1, &stage, &inputs, &triangles, nullptr, &region, &raster, &samples, &depth, &blend, nullptr, layout,
             *shadowRenderPass});
        check(result.result, "Create lamp shadow pipeline");
        return std::move(result.value);
    }

    // The frame's light: the lamp where the scene swung it, its shadow camera looking down the shade, the flames.
    float16 writeLighting() {
        const auto& light = scene.getLighting();
        LightingUniform u{};
        const Vector3 bulb = light.lamp.position;
        const Vector3 axis = Vector3Normalize(light.lampAxis);
        const Vector3 up = std::abs(axis.x) > 0.9f ? Vector3{0, 1, 0} : Vector3{1, 0, 0};
        const auto lampView = MatrixLookAt(bulb, Vector3Add(bulb, axis), up);
        const auto lampProjection = MatrixPerspective(140.0 * DEG2RAD, 1.0, 0.3, 120.0);
        u.lampViewProjection = MatrixToFloatV(MatrixMultiply(lampView, lampProjection));
        u.lampPosition = {bulb.x, bulb.y, bulb.z, light.lamp.range};
        u.lampColor = {light.lamp.color.x, light.lamp.color.y, light.lamp.color.z, 1.0f / float(shadowMapSize)};
        u.lampAxis = {axis.x, axis.y, axis.z, 0};
        const Vector3 sky = Vector3Normalize({0.35f, -0.55f, 0.8f});
        u.skyDirection = {sky.x, sky.y, sky.z, 0};
        u.skyColor = {0.62f, 0.62f, 0.60f, 0};
        u.ambient = {0.30f, 0.32f, 0.36f, 0};
        u.hallMin = {light.hallMin.x, light.hallMin.y, light.hallMin.z - 1, 0};
        u.hallMax = {light.hallMax.x, light.hallMax.y, light.hallMax.z + 20, 0.62f};
        const auto flames = uint32_t(std::min<std::size_t>(light.flames.size(), maxFlameLights));
        u.counts[0] = int32_t(flames);
        for (uint32_t i = 0; i < flames; ++i) {
            const auto& f = light.flames[i];
            u.flamePosition[i] = {f.position.x, f.position.y, f.position.z, f.range};
            u.flameColor[i] = {f.color.x, f.color.y, f.color.z, 0};
        }
        std::memcpy(device->mapMemory(*lightingMemory, 0, sizeof(u)), &u, sizeof(u));
        device->unmapMemory(*lightingMemory);
        return u.lampViewProjection;
    }

    // Uploads the avatar's geometry and textures and gives every material its descriptor set, replacing the
    // previous avatar's once the GPU is done with them.
    void uploadCharacter(const character::Model& model) {
        device->waitIdle();
        characterReady = false;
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
            hostBuffer(characterVertexCapacity, vk::BufferUsageFlagBits::eVertexBuffer);
        std::tie(characterIndexBuffer, characterIndexMemory) =
            hostBuffer(model.indices.size() * sizeof(uint32_t), vk::BufferUsageFlagBits::eIndexBuffer, model.indices.data());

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
            const char* type = encoded.mimeType == "image/jpeg" ? ".jpg" : ".png";
            Image decoded = LoadImageFromMemory(type, encoded.bytes.data(), int(encoded.bytes.size()));
            std::size_t index = fallback;
            if (decoded.data) {
                ImageFormat(&decoded, PIXELFORMAT_UNCOMPRESSED_R8G8B8A8);
                characterTextures.push_back(uploadTexture(uint32_t(decoded.width), uint32_t(decoded.height), decoded.data));
                index = characterTextures.size() - 1;
            }
            UnloadImage(decoded);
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

    void resize(int width, int height) {
        device->waitIdle();
        frame.reset();
        framebufferWidth = width;
        framebufferHeight = height;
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
        next->swapchain = device->createSwapchainKHRUnique(
            {{}, *surface, imageCount, color.format, color.colorSpace, next->extent, 1,
             vk::ImageUsageFlagBits::eColorAttachment, vk::SharingMode::eExclusive, 0, nullptr,
             capabilities.currentTransform, alpha, vk::PresentModeKHR::eFifo, VK_TRUE});
        const auto image = [&](vk::Format format, vk::ImageUsageFlags usage, vk::ImageAspectFlagBits aspect) {
            GpuTexture result;
            result.image = device->createImageUnique(
                {{}, vk::ImageType::e2D, format, {next->extent.width, next->extent.height, 1}, 1, 1,
                 vk::SampleCountFlagBits::e1, vk::ImageTiling::eOptimal, usage});
            result.memory = allocate(device->getImageMemoryRequirements(*result.image),
                                     vk::MemoryPropertyFlagBits::eDeviceLocal);
            device->bindImageMemory(*result.image, *result.memory, 0);
            result.view = imageView(*result.image, format, aspect);
            return result;
        };
        using Usage = vk::ImageUsageFlagBits;
        next->sceneColor = image(sceneFormat, Usage::eColorAttachment | Usage::eSampled, vk::ImageAspectFlagBits::eColor);
        next->sceneDepth = image(depthFormat, Usage::eDepthStencilAttachment | Usage::eSampled,
                                 vk::ImageAspectFlagBits::eDepth);
        next->glassColor = image(sceneFormat, Usage::eColorAttachment | Usage::eSampled, vk::ImageAspectFlagBits::eColor);
        next->glassDepth = image(depthFormat, Usage::eDepthStencilAttachment | Usage::eSampled,
                                 vk::ImageAspectFlagBits::eDepth);
        next->propellerSum = image(propellerSumFormat, Usage::eColorAttachment | Usage::eSampled,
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
            const std::array attachments{
                vk::AttachmentDescription({}, colorFormat, vk::SampleCountFlagBits::e1, vk::AttachmentLoadOp::eClear,
                    vk::AttachmentStoreOp::eStore, vk::AttachmentLoadOp::eDontCare, vk::AttachmentStoreOp::eDontCare,
                    Layout::eUndefined, Layout::eShaderReadOnlyOptimal),
                vk::AttachmentDescription({}, depthFormat, vk::SampleCountFlagBits::e1, vk::AttachmentLoadOp::eClear,
                    keepDepth ? vk::AttachmentStoreOp::eStore : vk::AttachmentStoreOp::eDontCare,
                    vk::AttachmentLoadOp::eDontCare, vk::AttachmentStoreOp::eDontCare, Layout::eUndefined,
                    keepDepth ? Layout::eDepthStencilReadOnlyOptimal : Layout::eDepthStencilAttachmentOptimal)};
            const std::array dependencies{
                // The last frame's reads of these images finish before they are cleared.
                vk::SubpassDependency(VK_SUBPASS_EXTERNAL, 0, attachmentStages | Stage::eFragmentShader,
                                      attachmentStages, {}, attachmentWrites),
                vk::SubpassDependency(0, VK_SUBPASS_EXTERNAL, attachmentStages,
                                      Stage::eFragmentShader,
                                      Access::eColorAttachmentWrite | Access::eDepthStencilAttachmentWrite,
                                      Access::eShaderRead)};
            return device->createRenderPassUnique({{}, uint32_t(attachments.size()), attachments.data(), 1, &subpass,
                                                   uint32_t(dependencies.size()), dependencies.data()});
        };
        next->sceneRenderPass = renderPass(sceneFormat, true);
        next->propellerRenderPass = renderPass(propellerSumFormat, false);
        // Present the resolved scene, then blend effects against the read-only static depth.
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
        const std::array presentDependencies{
            vk::SubpassDependency(VK_SUBPASS_EXTERNAL, 0, Stage::eColorAttachmentOutput, Stage::eColorAttachmentOutput,
                                  {}, Access::eColorAttachmentWrite),
            vk::SubpassDependency(VK_SUBPASS_EXTERNAL, 0, Stage::eEarlyFragmentTests | Stage::eLateFragmentTests,
                                  Stage::eEarlyFragmentTests | Stage::eLateFragmentTests,
                                  Access::eDepthStencilAttachmentWrite, Access::eDepthStencilAttachmentRead)};
        next->presentRenderPass = device->createRenderPassUnique(
            {{}, uint32_t(presentAttachments.size()), presentAttachments.data(), 1, &presentSubpass,
             uint32_t(presentDependencies.size()), presentDependencies.data()});

        next->pipeline = createScenePipeline(*next, *fragmentShader, SceneBlend::opaque,
                                             *next->sceneRenderPass, *pipelineLayout);
        next->characterPipeline = createCharacterPipeline(*next, *characterVertexShader, *characterFragmentShader,
                                                          vk::CullModeFlagBits::eNone);
        next->outlinePipeline = createCharacterPipeline(*next, *outlineVertexShader, *outlineFragmentShader,
                                                        vk::CullModeFlagBits::eFront);
        next->propellerDepthPipeline = createPropellerPipeline(*next, false);
        next->propellerPipeline = createPropellerPipeline(*next, true);
        const vk::PipelineVertexInputStateCreateInfo noInputs;
        next->blurPipeline = createPipeline(*next, *next->presentRenderPass, *fullscreenShader, *blurShader,
                                            *blurPipelineLayout, noInputs, vk::CullModeFlagBits::eNone, false);
        next->presentDustPipeline = createScenePipeline(*next, *dustFragmentShader, SceneBlend::translucent,
                                                        *next->presentRenderPass, *pipelineLayout);
        next->glassPipeline = createScenePipeline(*next, *glassFragmentShader, SceneBlend::alphaLayer,
                                                  *next->sceneRenderPass, *glassPipelineLayout);
        next->glassDepthPipeline = createScenePipeline(*next, *glassFragmentShader, SceneBlend::depthOnly,
                                                       *next->sceneRenderPass, *glassPipelineLayout);
        const auto framebuffer = [&](vk::RenderPass pass, const GpuTexture& color, const GpuTexture& depth) {
            const std::array views{*color.view, *depth.view};
            return device->createFramebufferUnique({{}, pass, uint32_t(views.size()), views.data(), next->extent.width,
                                                    next->extent.height, 1});
        };
        next->sceneFramebuffer = framebuffer(*next->sceneRenderPass, next->sceneColor, next->sceneDepth);
        next->glassFramebuffer = framebuffer(*next->sceneRenderPass, next->glassColor, next->glassDepth);
        next->propellerFramebuffer = framebuffer(*next->propellerRenderPass, next->propellerSum, next->propellerDepth);
        for (const auto image : device->getSwapchainImagesKHR(*next->swapchain)) {
            next->colors.push_back(imageView(image, color.format, vk::ImageAspectFlagBits::eColor));
            const std::array views{*next->colors.back(), *next->sceneDepth.view};
            next->framebuffers.push_back(device->createFramebufferUnique(
                {{}, *next->presentRenderPass, uint32_t(views.size()), views.data(), next->extent.width,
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
            vk::DescriptorImageInfo(*blurSampler, *next->glassDepth.view, Layout::eDepthStencilReadOnlyOptimal)};
        const std::array writes{
            vk::WriteDescriptorSet(blurSet, 0, 0, 1, vk::DescriptorType::eCombinedImageSampler, &images[0]),
            vk::WriteDescriptorSet(blurSet, 1, 0, 1, vk::DescriptorType::eCombinedImageSampler, &images[1]),
            vk::WriteDescriptorSet(blurSet, 2, 0, 1, vk::DescriptorType::eCombinedImageSampler, &images[2]),
            vk::WriteDescriptorSet(blurSet, 3, 0, 1, vk::DescriptorType::eCombinedImageSampler, &images[3]),
            vk::WriteDescriptorSet(propellerSet, 1, 0, 1, vk::DescriptorType::eCombinedImageSampler, &images[3]),
            vk::WriteDescriptorSet(propellerSet, 2, 0, 1, vk::DescriptorType::eCombinedImageSampler, &images[2]),
            vk::WriteDescriptorSet(propellerSet, 3, 0, 1, vk::DescriptorType::eCombinedImageSampler, &images[4])};
        device->updateDescriptorSets(writes, {});
        frame = std::move(next);
    }

    vk::UniquePipeline createPipeline(const Swapchain& target, vk::RenderPass renderPass, vk::ShaderModule vertex,
                                      vk::ShaderModule fragment, vk::PipelineLayout layout,
                                      const vk::PipelineVertexInputStateCreateInfo& inputs, vk::CullModeFlags cull,
                                      bool depthTested = true, SceneBlend mode = SceneBlend::opaque) const {
        const std::array shaderStages{
            vk::PipelineShaderStageCreateInfo({}, vk::ShaderStageFlagBits::eVertex, vertex, "main"),
            vk::PipelineShaderStageCreateInfo({}, vk::ShaderStageFlagBits::eFragment, fragment, "main")};
        const vk::PipelineInputAssemblyStateCreateInfo triangles({}, vk::PrimitiveTopology::eTriangleList);
        const vk::Viewport viewport(0, 0, float(target.extent.width), float(target.extent.height), 0, 1);
        const vk::Rect2D scissor({0, 0}, target.extent);
        const vk::PipelineViewportStateCreateInfo region({}, 1, &viewport, 1, &scissor);
        const vk::PipelineRasterizationStateCreateInfo raster(
            {}, VK_FALSE, VK_FALSE, vk::PolygonMode::eFill, cull,
            vk::FrontFace::eCounterClockwise, VK_FALSE, 0, 0, 0, 1);
        const vk::PipelineMultisampleStateCreateInfo samples({}, vk::SampleCountFlagBits::e1);
        const bool blended = mode == SceneBlend::translucent || mode == SceneBlend::alphaLayer;
        const bool alphaLayer = mode == SceneBlend::alphaLayer;
        const vk::PipelineDepthStencilStateCreateInfo depth({}, depthTested, depthTested && !blended,
                                                            vk::CompareOp::eLess);
        const auto channels = vk::ColorComponentFlagBits::eR | vk::ColorComponentFlagBits::eG
                              | vk::ColorComponentFlagBits::eB | vk::ColorComponentFlagBits::eA;
        const vk::PipelineColorBlendAttachmentState attachment =
            blended ? vk::PipelineColorBlendAttachmentState(
                          VK_TRUE, vk::BlendFactor::eSrcAlpha, vk::BlendFactor::eOneMinusSrcAlpha, vk::BlendOp::eAdd,
                          alphaLayer ? vk::BlendFactor::eOne : vk::BlendFactor::eZero,
                          alphaLayer ? vk::BlendFactor::eOneMinusSrcAlpha : vk::BlendFactor::eOne,
                          vk::BlendOp::eAdd, channels)
                    : vk::PipelineColorBlendAttachmentState(VK_FALSE, {}, {}, {}, {}, {}, {},
                          mode == SceneBlend::depthOnly ? vk::ColorComponentFlags{} : channels);
        const vk::PipelineColorBlendStateCreateInfo blend({}, VK_FALSE, vk::LogicOp::eCopy, 1, &attachment);
        auto result = device->createGraphicsPipelineUnique({},
            {{}, uint32_t(shaderStages.size()), shaderStages.data(), &inputs, &triangles, nullptr, &region, &raster,
             &samples, &depth, &blend, nullptr, layout, renderPass});
        check(result.result, "Create engine graphics pipeline");
        return std::move(result.value);
    }

    vk::UniquePipeline createScenePipeline(const Swapchain& target, vk::ShaderModule fragment, SceneBlend mode,
                                           vk::RenderPass renderPass, vk::PipelineLayout layout) const {
        const vk::VertexInputBindingDescription binding(0, sizeof(EngineSceneVertex), vk::VertexInputRate::eVertex);
        const std::array attribute{
            vk::VertexInputAttributeDescription(0, 0, vk::Format::eR32G32B32Sfloat, offsetof(EngineSceneVertex, position)),
            vk::VertexInputAttributeDescription(1, 0, vk::Format::eR32G32B32Sfloat, offsetof(EngineSceneVertex, normal)),
            vk::VertexInputAttributeDescription(2, 0, vk::Format::eR32G32B32A32Sfloat, offsetof(EngineSceneVertex, material))};
        const vk::PipelineVertexInputStateCreateInfo inputs({}, 1, &binding, uint32_t(attribute.size()), attribute.data());
        return createPipeline(target, renderPass, *vertexShader, fragment, layout, inputs, vk::CullModeFlagBits::eBack,
                              mode != SceneBlend::alphaLayer, mode);
    }

    // The propeller's sub-frames: a depth pre-pass keeps only each pixel's nearest propeller surface, then the
    // colour pass adds exactly that surface's weighted colour (EQUAL depth), so overlapping parts never count
    // twice within one sub-frame.
    vk::UniquePipeline createPropellerPipeline(const Swapchain& target, bool colorPass) const {
        const std::array shaderStages{
            vk::PipelineShaderStageCreateInfo({}, vk::ShaderStageFlagBits::eVertex, *propellerVertexShader, "main"),
            vk::PipelineShaderStageCreateInfo({}, vk::ShaderStageFlagBits::eFragment, *propellerFragmentShader, "main")};
        const vk::VertexInputBindingDescription binding(0, sizeof(EngineSceneVertex), vk::VertexInputRate::eVertex);
        const std::array attribute{
            vk::VertexInputAttributeDescription(0, 0, vk::Format::eR32G32B32Sfloat, offsetof(EngineSceneVertex, position)),
            vk::VertexInputAttributeDescription(1, 0, vk::Format::eR32G32B32Sfloat, offsetof(EngineSceneVertex, normal)),
            vk::VertexInputAttributeDescription(2, 0, vk::Format::eR32G32B32A32Sfloat, offsetof(EngineSceneVertex, material)),
            vk::VertexInputAttributeDescription(3, 0, vk::Format::eR32Uint, offsetof(EngineSceneVertex, part))};
        const vk::PipelineVertexInputStateCreateInfo inputs({}, 1, &binding, uint32_t(attribute.size()), attribute.data());
        const vk::PipelineInputAssemblyStateCreateInfo triangles({}, vk::PrimitiveTopology::eTriangleList);
        const vk::Viewport viewport(0, 0, float(target.extent.width), float(target.extent.height), 0, 1);
        const vk::Rect2D scissor({0, 0}, target.extent);
        const vk::PipelineViewportStateCreateInfo region({}, 1, &viewport, 1, &scissor);
        const vk::PipelineRasterizationStateCreateInfo raster({}, VK_FALSE, VK_FALSE, vk::PolygonMode::eFill,
                                                              vk::CullModeFlagBits::eBack,
                                                              vk::FrontFace::eCounterClockwise, VK_FALSE, 0, 0, 0, 1);
        const vk::PipelineMultisampleStateCreateInfo samples({}, vk::SampleCountFlagBits::e1);
        const vk::PipelineDepthStencilStateCreateInfo depth({}, VK_TRUE, colorPass ? VK_FALSE : VK_TRUE,
                                                            colorPass ? vk::CompareOp::eEqual : vk::CompareOp::eLess);
        const auto channels = vk::ColorComponentFlagBits::eR | vk::ColorComponentFlagBits::eG
                              | vk::ColorComponentFlagBits::eB | vk::ColorComponentFlagBits::eA;
        const vk::PipelineColorBlendAttachmentState attachment(
            VK_TRUE, vk::BlendFactor::eOne, vk::BlendFactor::eOne, vk::BlendOp::eAdd, vk::BlendFactor::eOne,
            vk::BlendFactor::eOne, vk::BlendOp::eAdd, colorPass ? channels : vk::ColorComponentFlags{});
        const vk::PipelineColorBlendStateCreateInfo blend({}, VK_FALSE, vk::LogicOp::eCopy, 1, &attachment);
        auto result = device->createGraphicsPipelineUnique({},
            {{}, uint32_t(shaderStages.size()), shaderStages.data(), &inputs, &triangles, nullptr, &region, &raster,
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

    CameraPush cameraPush() {
        double x, y;
        glfwGetCursorPos(window.get(), &x, &y);
        const bool held = glfwGetMouseButton(window.get(), GLFW_MOUSE_BUTTON_LEFT) == GLFW_PRESS;
        if (dragging && held) {
            azimuth -= float(x - previousMouseX) * 0.008f;
            elevation = std::clamp(elevation + float(y - previousMouseY) * 0.008f, -0.22f, 1.30f);
            if (std::hypot(x - pressX, y - pressY) > 4) {
                clickCandidate = false;
            }
        } else if (held) {
            pressX = x;
            pressY = y;
            clickCandidate = true;
        }
        const bool clicked = dragging && !held && clickCandidate;
        dragging = held;
        previousMouseX = x;
        previousMouseY = y;
        const auto standTarget = test_stand::layout(viewModel).cameraTarget_m;
        if (!anchorAvailable(anchor)) {
            // What the camera looked at has left the scene: on to the next thing that is there.
            setAnchor(nextAnchor(anchor));
        }
        Vector3 goal = Vector3Scale({standTarget[0], standTarget[1], standTarget[2]}, test_stand::unitsPerMeter);
        if (anchor == Anchor::engineer) {
            goal = scene.getEngineerFocus();
        } else if (anchor == Anchor::obstacle) {
            goal = scene.getFlowObstacleFocus().value_or(goal);
        }
        target = Vector3Lerp(target, goal, 0.15f);
        const double aspect = double(frame->extent.width) / frame->extent.height;
        const float distance = zoom / float(std::min(1.0, aspect));
        Vector3 eye = Vector3Add(target, {distance * std::cos(elevation) * std::cos(azimuth),
                                          distance * std::cos(elevation) * std::sin(azimuth),
                                          distance * std::sin(elevation)});
        // The camera stays under the hangar's roof and inside its walls: it slides in towards the target.
        if (havePreviousState) {
            const auto& light = scene.getLighting();
            const float margin = 0.5f * test_stand::unitsPerMeter;
            const std::array<float, 3> low{light.hallMin.x + margin, light.hallMin.y + margin,
                                           light.hallMin.z + 0.3f * test_stand::unitsPerMeter};
            const std::array<float, 3> high{light.hallMax.x - margin, light.hallMax.y - margin,
                                            light.hallMax.z - 0.3f * test_stand::unitsPerMeter};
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
        if (clicked && scene.getEditor() && havePreviousState) {
            // A click without a drag in editor mode selects the part under the cursor, or nothing.
            int width = 0, height = 0;
            glfwGetWindowSize(window.get(), &width, &height);
            if (width > 0 && height > 0) {
                const Vector3 forward = Vector3Normalize(Vector3Subtract(target, eye));
                const Vector3 right = Vector3Normalize(Vector3CrossProduct(forward, {0, 0, 1}));
                const Vector3 up = Vector3CrossProduct(right, forward);
                const float halfHeight = std::tan(0.325f);
                const float sx = float(2 * x / width - 1) * halfHeight * float(aspect);
                const float sy = float(1 - 2 * y / height) * halfHeight;
                const Vector3 dir = Vector3Normalize(Vector3Add(forward, Vector3Add(Vector3Scale(right, sx),
                                                                                    Vector3Scale(up, sy))));
                scene.setSelection(scene.pick(previousState, eye, dir));
            }
        }
        const auto view = MatrixLookAt(eye, target, {0, 0, 1});
        // Far enough for the hills round the bay.
        const auto projection = MatrixPerspective(0.65, aspect, 0.10, distance + 1400);
        return {MatrixToFloatV(MatrixMultiply(view, projection)), {eye.x, eye.y, eye.z, 1}};
    }

    // The toon-shaded avatar, then its outlines as inverted hulls.
    void drawCharacterPasses(const character::Model& model, const CameraPush& camera) {
        const auto stages = vk::ShaderStageFlagBits::eVertex | vk::ShaderStageFlagBits::eFragment;
        command->bindVertexBuffers(0, *characterVertexBuffer, vk::DeviceSize(0));
        command->bindIndexBuffer(*characterIndexBuffer, 0, vk::IndexType::eUint32);
        const character::Material fallback;
        const auto materialOf = [&](const character::Primitive& primitive) -> const character::Material& {
            return primitive.material >= 0 && std::size_t(primitive.material) < model.materials.size()
                       ? model.materials[primitive.material] : fallback;
        };
        command->bindPipeline(vk::PipelineBindPoint::eGraphics, *frame->characterPipeline);
        command->bindDescriptorSets(vk::PipelineBindPoint::eGraphics, *characterPipelineLayout, 1, lightingSet, {});
        for (const auto& primitive : model.primitives) {
            const auto& material = materialOf(primitive);
            const std::size_t set = &material == &fallback ? model.materials.size() : std::size_t(primitive.material);
            command->bindDescriptorSets(vk::PipelineBindPoint::eGraphics, *characterPipelineLayout, 0,
                                        characterSets[set], {});
            const CharacterPush push{
                camera.viewProjection, camera.eye,
                {material.baseColor[0], material.baseColor[1], material.baseColor[2], material.baseColor[3]},
                {material.shadeColor[0], material.shadeColor[1], material.shadeColor[2], material.shadingToony},
                {material.emissive[0], material.emissive[1], material.emissive[2], material.shadingShift}};
            command->pushConstants(*characterPipelineLayout, stages, 0, sizeof(push), &push);
            command->drawIndexed(primitive.indexCount, 1, primitive.firstIndex, 0, 0);
        }
        command->bindPipeline(vk::PipelineBindPoint::eGraphics, *frame->outlinePipeline);
        for (const auto& primitive : model.primitives) {
            const auto& material = materialOf(primitive);
            if (!(material.outlineWidth_m > 0)) {
                continue;
            }
            const CharacterPush push{
                camera.viewProjection,
                {camera.eye.x, camera.eye.y, camera.eye.z, material.outlineWidth_m * test_stand::unitsPerMeter},
                {}, {material.outlineColor[0], material.outlineColor[1], material.outlineColor[2], 0}, {}};
            command->pushConstants(*characterPipelineLayout, stages, 0, sizeof(push), &push);
            command->drawIndexed(primitive.indexCount, 1, primitive.firstIndex, 0, 0);
        }
    }

    void draw(const EngineSceneState<float>& state, CFD_simulation* airflow) {
#ifdef ENGINE_VIEW_POLL_GLFW
        glfwPollEvents();
#endif
        if (glfwGetKey(window.get(), GLFW_KEY_ESCAPE) == GLFW_PRESS) {
            glfwSetWindowShouldClose(window.get(), GLFW_TRUE);
            return;
        }
        if (!pendingAvatar.empty()) {
            loadPendingAvatar();
        }
        if (state.model != viewModel) {
            // Each engine's stand has its own size: frame it afresh.
            viewModel = state.model;
            const auto stand = test_stand::layout(viewModel);
            standZoom = stand.cameraDistance_m * test_stand::unitsPerMeter;
            zoom = anchorZoom(anchor);
        }
        const auto& vertices = scene.build(state, airflow);
        const auto propellerStart = uint32_t(scene.getPropellerVertexStart());
        const auto meshCount = uint32_t(scene.getMeshVertexCount());
        const auto dustStart = uint32_t(scene.getDustVertexStart());
        const auto total = uint32_t(vertices.size());
        const auto& moving = scene.getPropellerVertices();
        const auto partCount = uint32_t(std::max<std::size_t>(scene.getMovingPartCount(), 1));
        const auto glassStart = uint32_t(scene.getGlassVertexStart());
        const auto cutawayStart = uint32_t(scene.getCutawayVertexStart());
        const auto glassCount = cutawayStart - glassStart;
        frameVertices.assign(vertices.begin(), vertices.end());
        frameVertices.insert(frameVertices.end(), moving.begin(), moving.end());
        // Sub-frame 0 is now; the others look back over the camera's shutter span, at a jittered phase so the
        // moving parts never strobe into place. With neither motion blur nor a rolling shutter they are drawn
        // with the static scene. Each sub-frame draws every moving vertex twice (depth, then colour): many
        // moving parts get fewer sub-frames.
        const uint32_t subframes = std::clamp(
            uint32_t(subframeVertexBudget / (2.0 * double(std::max<std::size_t>(moving.size(), 1)))), minimumSubframes,
            propellerSubframes);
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
        uint32_t subframeCount = 0;
        float subframePhase = 0;
        const double interval = havePreviousState ? state.time_s - previousState.time_s : 0.0;
        if (span_s > 0 && interval > 0 && interval < 0.5 && previousState.model == state.model && !moving.empty()) {
            std::uniform_real_distribution<float> unit(0, 1);
            const float u = unit(shutterJitter);
            subframeCount = subframes;
            subframePhase = u;
            moments.resize(std::size_t(subframeCount) * partCount);
            // Each angle steps back at its speed, eased from now's to the previous frame's over the interval.
            const auto back = [&](float angle, float speed, float previousSpeed, double seconds, float f) {
                return angle - float(seconds) * (speed + 0.5f * (previousSpeed - speed) * f);
            };
            for (uint32_t k = 0; k < subframeCount; ++k) {
                const double fraction = k == 0 ? 0.0 : (k - 1 + u) / double(subframeCount - 1);
                const double seconds = span_s * fraction;
                const float f = float(std::min(1.0, seconds / interval));
                auto moment = state;
                moment.propellerAngle_rad = back(state.propellerAngle_rad, state.propellerSpeed_rad_s,
                                                 previousState.propellerSpeed_rad_s, seconds, f);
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
                for (int axis = 0; axis < 3; ++axis) {
                    moment.block.position_m[axis] += (previousState.block.position_m[axis] - state.block.position_m[axis]) * f;
                    moment.block.orientation_rad[axis] +=
                        (previousState.block.orientation_rad[axis] - state.block.orientation_rad[axis]) * f;
                }
                scene.getMovingPartTransforms(moment, partTransforms);
                for (uint32_t part = 0; part < partCount && part < partTransforms.size(); ++part) {
                    moments[std::size_t(k) * partCount + part] = {MatrixToFloatV(partTransforms[part]), float(fraction), {}};
                }
            }
        }
        const bool blurring = subframeCount > 1;
        previousState = state;
        havePreviousState = true;
        int width, height;
        glfwGetFramebufferSize(window.get(), &width, &height);
        if (width <= 0 || height <= 0) {
            return;
        }
        if (!frame || width != framebufferWidth || height != framebufferHeight) {
            resize(width, height);
            if (!frame) {
                return;
            }
        }
        check(device->waitForFences(*finished, VK_TRUE, forever), "Wait for Vulkan render");
        uint32_t index = 0;
        const auto acquisition = device->acquireNextImageKHR(*frame->swapchain, forever, *acquired, {}, &index);
        if (acquisition == vk::Result::eErrorOutOfDateKHR) {
            resize(width, height);
            return;
        }
        if (acquisition != vk::Result::eSuboptimalKHR) {
            check(acquisition, "Acquire Vulkan swapchain image");
        }

        const auto camera = cameraPush();
        if (glassCount > 0) {
            glassDrawOrder.clear();
            const auto& vp = camera.viewProjection.v;
            const Vector3 forward{vp[3], vp[7], vp[11]};  // clip-space w is camera depth
            for (uint32_t i = glassStart; i < cutawayStart; i += 3) {
                const Vector3 sum = Vector3Add(Vector3Add(vertices[i].position, vertices[i + 1].position),
                                               vertices[i + 2].position);
                glassDrawOrder.emplace_back(Vector3DotProduct(sum, forward), i);
            }
            std::ranges::sort(glassDrawOrder, std::ranges::greater{});
            auto out = frameVertices.begin() + glassStart;
            for (const auto& entry : glassDrawOrder) {
                out = std::copy_n(vertices.begin() + entry.second, 3, out);
            }
        }
        const auto bytes = frameVertices.size() * sizeof(EngineSceneVertex);
        ensureVertexCapacity(bytes);
        std::memcpy(device->mapMemory(*vertexMemory, 0, bytes), frameVertices.data(), bytes);
        device->unmapMemory(*vertexMemory);
        if (blurring) {
            const auto momentBytes = moments.size() * sizeof(PropellerMoment);
            ensureMomentCapacity(momentBytes);
            std::memcpy(device->mapMemory(*momentMemory, 0, momentBytes), moments.data(), momentBytes);
            device->unmapMemory(*momentMemory);
        }
        const auto& characterVertices = scene.getCharacterVertices();
        const auto* model = scene.getCharacterModel();
        const bool drawCharacter = characterReady && model && characterVertices.size() == model->vertices.size();
        if (drawCharacter) {
            std::memcpy(device->mapMemory(*characterVertexMemory, 0, characterVertexCapacity), characterVertices.data(),
                        characterVertexCapacity);
            device->unmapMemory(*characterVertexMemory);
        }
        const auto cameraStages = vk::ShaderStageFlagBits::eVertex | vk::ShaderStageFlagBits::eFragment;
        const CameraPush lampCamera{writeLighting(), camera.eye};
        command->reset();
        command->begin({vk::CommandBufferUsageFlagBits::eOneTimeSubmit});
        // The lamp's shadow map: everything opaque but the lamp itself, posed as it is now, and the engineer.
        const vk::ClearValue shadowClear(vk::ClearDepthStencilValue(1, 0));
        command->beginRenderPass({*shadowRenderPass, *shadowFramebuffer, {{0, 0}, {shadowMapSize, shadowMapSize}}, 1,
                                  &shadowClear},
                                 vk::SubpassContents::eInline);
        command->bindPipeline(vk::PipelineBindPoint::eGraphics, *shadowPipeline);
        command->bindVertexBuffers(0, *vertexBuffer, vk::DeviceSize(0));
        command->pushConstants(*pipelineLayout, cameraStages, 0, sizeof(lampCamera), &lampCamera);
        const auto casterStart = uint32_t(std::min<std::size_t>(scene.getShadowCasterStart(), meshCount));
        command->draw(dustStart - casterStart, 1, casterStart, 0);
        if (drawCharacter) {
            command->bindPipeline(vk::PipelineBindPoint::eGraphics, *characterShadowPipeline);
            command->bindVertexBuffers(0, *characterVertexBuffer, vk::DeviceSize(0));
            command->bindIndexBuffer(*characterIndexBuffer, 0, vk::IndexType::eUint32);
            const CharacterPush push{lampCamera.viewProjection, camera.eye, {}, {}, {}};
            command->pushConstants(*characterPipelineLayout, cameraStages, 0, sizeof(push), &push);
            for (const auto& primitive : model->primitives) {
                command->drawIndexed(primitive.indexCount, 1, primitive.firstIndex, 0, 0);
            }
        }
        command->endRenderPass();
        // A pale sky over the bay, seen through the open ends.
        const std::array clears{vk::ClearValue(vk::ClearColorValue(std::array{0.55f, 0.70f, 0.85f, 1.0f})),
                                vk::ClearValue(vk::ClearDepthStencilValue(1, 0))};
        command->beginRenderPass({*frame->sceneRenderPass, *frame->sceneFramebuffer, {{0, 0}, frame->extent}, clears},
                                 vk::SubpassContents::eInline);
        command->bindPipeline(vk::PipelineBindPoint::eGraphics, *frame->pipeline);
        command->bindDescriptorSets(vk::PipelineBindPoint::eGraphics, *pipelineLayout, 0, lightingSet, {});
        command->bindVertexBuffers(0, *vertexBuffer, vk::DeviceSize(0));
        command->pushConstants(*pipelineLayout, cameraStages, 0, sizeof(camera), &camera);
        command->draw(blurring ? propellerStart : meshCount, 1, 0, 0);
        if (dustStart > meshCount) {
            command->draw(dustStart - meshCount, 1, meshCount, 0);
        }
        if (total > cutawayStart) {
            command->draw(total - cutawayStart, 1, cutawayStart, 0);
        }
        if (drawCharacter) {
            drawCharacterPasses(*model, camera);
        }
        command->endRenderPass();
        const std::array transparentClear{
            vk::ClearValue(vk::ClearColorValue(std::array{0.0f, 0.0f, 0.0f, 0.0f})),
            vk::ClearValue(vk::ClearDepthStencilValue(1, 0))};
        if (glassCount > 0) {
            command->beginRenderPass({*frame->sceneRenderPass, *frame->glassFramebuffer, {{0, 0}, frame->extent},
                                      transparentClear}, vk::SubpassContents::eInline);
            const std::array glassSets{lightingSet, blurSet};
            command->bindDescriptorSets(vk::PipelineBindPoint::eGraphics, *glassPipelineLayout, 0, glassSets, {});
            command->bindVertexBuffers(0, *vertexBuffer, vk::DeviceSize(0));
            command->pushConstants(*glassPipelineLayout, cameraStages, 0, sizeof(camera), &camera);
            command->bindPipeline(vk::PipelineBindPoint::eGraphics, *frame->glassPipeline);
            command->draw(glassCount, 1, glassStart, 0);
            if (blurring) {
                command->bindPipeline(vk::PipelineBindPoint::eGraphics, *frame->glassDepthPipeline);
                command->draw(glassCount, 1, glassStart, 0);
            }
            command->endRenderPass();
        }
        // Each row's exposure window slides from the top row (further back) to the bottom row (more recent),
        // which skews and bends the blades; a global shutter (no readout) exposes every row alike. Each pixel
        // also shifts and stretches its window at random, a new pattern every frame, which dissolves the ghost
        // copies of the moving parts into fine grain; the less defined, the wider the shift.
        BlurPush blur{};
        blur.count = blurring ? subframeCount : 0;
        blur.phase = subframePhase;
        blur.seed = uint32_t(shutterJitter());
        blur.hasGlass = glassCount > 0;
        if (blurring) {
            blur.halfWidth = window_s / span_s;
            blur.jitter = jitter_s / span_s;
            blur.centreBottom = (1.6f * window_s + 0.5f * jitter_s) / span_s;
            blur.centreTop = blur.centreBottom + readout_s / span_s;
        }
        // The propeller and the moving internals compete in the same depth pre-pass at each shutter sample.
        if (blurring) {
            command->beginRenderPass({*frame->propellerRenderPass, *frame->propellerFramebuffer,
                                      {{0, 0}, frame->extent}, transparentClear}, vk::SubpassContents::eInline);
            const auto shotStages = vk::ShaderStageFlagBits::eVertex | vk::ShaderStageFlagBits::eFragment;
            const PropellerPush shot{camera.viewProjection, camera.eye, 0, blur.centreTop, blur.centreBottom,
                                     blur.halfWidth, blur.jitter, blur.seed, partCount, blur.hasGlass};
            const std::array shotSets{propellerSet, lightingSet};
            command->bindDescriptorSets(vk::PipelineBindPoint::eGraphics, *propellerPipelineLayout, 0, shotSets, {});
            command->bindVertexBuffers(0, *vertexBuffer, vk::DeviceSize(0));
            command->pushConstants(*propellerPipelineLayout, shotStages, 0, sizeof(shot), &shot);
            const vk::ClearAttachment depthClear(vk::ImageAspectFlagBits::eDepth, 0, vk::ClearDepthStencilValue(1, 0));
            const vk::ClearRect everywhere({{0, 0}, frame->extent}, 0, 1);
            const auto count = uint32_t(moving.size());
            for (uint32_t k = 0; k < subframeCount; ++k) {
                if (k > 0) {
                    command->clearAttachments(depthClear, everywhere);
                }
                command->pushConstants(*propellerPipelineLayout, shotStages, offsetof(PropellerPush, index),
                                       sizeof(uint32_t), &k);
                command->bindPipeline(vk::PipelineBindPoint::eGraphics, *frame->propellerDepthPipeline);
                command->draw(count, 1, total, 0);
                command->bindPipeline(vk::PipelineBindPoint::eGraphics, *frame->propellerPipeline);
                command->draw(count, 1, total, 0);
            }
            command->endRenderPass();
        }
        // Resolve static and moving coverage together; the environmental effects retain their translucent pass.
        command->beginRenderPass({*frame->presentRenderPass, *frame->framebuffers[index], {{0, 0}, frame->extent}},
                                 vk::SubpassContents::eInline);
        command->bindPipeline(vk::PipelineBindPoint::eGraphics, *frame->blurPipeline);
        command->bindDescriptorSets(vk::PipelineBindPoint::eGraphics, *blurPipelineLayout, 0, blurSet, {});
        command->pushConstants(*blurPipelineLayout, vk::ShaderStageFlagBits::eFragment, 0, sizeof(blur), &blur);
        command->draw(3, 1, 0, 0);
        if (glassStart > dustStart) {
            command->bindPipeline(vk::PipelineBindPoint::eGraphics, *frame->presentDustPipeline);
            command->bindDescriptorSets(vk::PipelineBindPoint::eGraphics, *pipelineLayout, 0, lightingSet, {});
            command->bindVertexBuffers(0, *vertexBuffer, vk::DeviceSize(0));
            command->pushConstants(*pipelineLayout, cameraStages, 0, sizeof(camera), &camera);
            command->draw(glassStart - dustStart, 1, dustStart, 0);
        }
        command->endRenderPass();
        command->end();
        device->resetFences(*finished);
        const vk::PipelineStageFlags waitStage = vk::PipelineStageFlagBits::eColorAttachmentOutput;
        const vk::SubmitInfo submit(1, &*acquired, &waitStage, 1, &*command, 1, &*frame->rendered[index]);
        queue.submit(submit, *finished);
        const vk::PresentInfoKHR present(1, &*frame->rendered[index], 1, &*frame->swapchain, &index);
        const auto presentation = queue.presentKHR(&present);
        if (presentation == vk::Result::eErrorOutOfDateKHR || presentation == vk::Result::eSuboptimalKHR
            || (presentation == vk::Result::eSuccess && acquisition == vk::Result::eSuboptimalKHR)) {
            resize(width, height);
        } else {
            check(presentation, "Present Vulkan engine view");
        }
    }
};

VulkanEngineView::VulkanEngineView(const std::filesystem::path& avatarPath, std::optional<bool> clothSkirt)
    : impl(std::make_unique<Impl>(avatarPath, clothSkirt)) {}
VulkanEngineView::~VulkanEngineView() = default;
bool VulkanEngineView::isOpen() const { return glfwWindowShouldClose(impl->window.get()) == GLFW_FALSE; }
void VulkanEngineView::draw(const EngineSceneState<float>& state, CFD_simulation* airflow) {
    impl->draw(state, airflow);
}
std::string VulkanEngineView::loadAvatar(const std::filesystem::path& path) {
    impl->pendingAvatar = path;
    impl->loadPendingAvatar();
    return impl->avatarError;
}
std::string VulkanEngineView::getAvatarName() const { return impl->scene.getAvatarName(); }

view_settings::Settings VulkanEngineView::getSettings() const {
    const auto& scene = impl->scene;
    view_settings::Settings settings;
    settings.camera = impl->camera;
    settings.smoke = {scene.getSmokeLines(), scene.getSmokeRakePosition(), scene.getSmokeRakeHorizontal(),
                      scene.getSmokeDiffusion(), scene.getSmokeNozzleSpacing()};
    settings.engineer = {scene.getEngineerEnabled(), scene.getEngineerFeet_m(), scene.getEngineerHeading_rad()};
    const auto& pose = scene.getFlowObstaclePose();
    settings.obstacle = {scene.getWing(), int(pose.type), pose.offset_m, pose.yaw_rad, pose.pitch_rad, pose.roll_rad};
    settings.xray = scene.getXRay();
    settings.xrayGroups = scene.getXRayGroups();
    settings.editor = scene.getEditor();
    return settings;
}

void VulkanEngineView::setSettings(const view_settings::Settings& settings) {
    auto& scene = impl->scene;
    const auto before = getSettings();
    impl->camera = {std::clamp(settings.camera.exposure_s, 0.0f, view_settings::maxExposure_s),
                    std::clamp(settings.camera.readout_s, 0.0f, view_settings::maxReadout_s),
                    std::clamp(settings.camera.definition, 0.0f, 1.0f)};
    scene.setSmokeLines(settings.smoke.enabled);
    scene.setSmokeRakePosition(settings.smoke.position);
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
    scene.setEditor(settings.editor);
    if (!settings.editor) {
        scene.setSelection(std::nullopt);
    }
    const auto& o = settings.obstacle;
    const auto& b = before.obstacle;
    if (o.type != b.type || o.offset_m != b.offset_m || o.yaw_rad != b.yaw_rad || o.pitch_rad != b.pitch_rad
        || o.roll_rad != b.roll_rad) {
        const int type = ((o.type % test_stand::flowObstacleTypeCount) + test_stand::flowObstacleTypeCount)
                         % test_stand::flowObstacleTypeCount;
        scene.setFlowObstaclePose({test_stand::FlowObstacleType(type), o.offset_m, o.yaw_rad, o.pitch_rad, o.roll_rad});
    }
    if (settings.smoke.enabled != before.smoke.enabled || settings.obstacle.enabled != before.obstacle.enabled
        || settings.xray != before.xray || settings.editor != before.editor) {
        impl->updateTitle();
    }
}

std::optional<engine_editor::PartRef> VulkanEngineView::getSelection() const { return impl->scene.getSelection(); }
void VulkanEngineView::setSelection(std::optional<engine_editor::PartRef> part) { impl->scene.setSelection(part); }

view_settings::Ranges VulkanEngineView::getRanges() const {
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
