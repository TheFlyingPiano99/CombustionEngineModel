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
    // Motion blur: the propeller, the only fast mover, is drawn at this many moments of every displayed frame.
    constexpr uint32_t propellerSubframes = 256;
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
    };
    static_assert(sizeof(BlurPush) <= 128, "Vulkan guarantees 128 bytes of push constants");

    // One propeller sub-frame for propeller_blur.vert/.frag: the camera, which moment, and the shutter.
    struct PropellerPush {
        float16 viewProjection;
        Vector4 eye;
        uint32_t index;
        float centreTop;
        float centreBottom;
        float halfWidth;
        float jitter;
        uint32_t seed;
    };
    static_assert(sizeof(PropellerPush) <= 128, "Vulkan guarantees 128 bytes of push constants");

    // A propeller sub-frame's transform and time, as propeller_blur.vert reads them (std430).
    struct PropellerMoment {
        float16 model;
        float time;
        float padding[3];
    };
    static_assert(sizeof(PropellerMoment) == 80);

    struct GpuTexture {
        vk::UniqueImage image;
        vk::UniqueDeviceMemory memory;
        vk::UniqueImageView view;
    };

    /*
        Everything but the propeller is drawn once into a floating point image and a depth image. With motion
        blur the propeller is then drawn at every sub-frame's moment into one accumulation image - each
        sub-frame weighted per pixel by the shutter, hidden behind the static scene's depth - and the blur pass
        lays that over the static scene into the swapchain image.
    */
    struct Swapchain {
        vk::Extent2D extent;
        vk::UniqueSwapchainKHR swapchain;
        std::vector<vk::UniqueImageView> colors;
        GpuTexture sceneColor, sceneDepth, propellerSum, propellerDepth;
        vk::UniqueRenderPass sceneRenderPass, propellerRenderPass, presentRenderPass;
        vk::UniquePipeline pipeline, dustPipeline;
        vk::UniquePipeline characterPipeline, outlinePipeline;
        vk::UniquePipeline propellerDepthPipeline, propellerPipeline;
        vk::UniquePipeline blurPipeline;
        vk::UniqueFramebuffer sceneFramebuffer, propellerFramebuffer;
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
    vk::UniqueShaderModule vertexShader, fragmentShader, dustFragmentShader;
    // The motion blur pass reads the static scene and the propeller's sum; the propeller's sub-frames read
    // their moments and the static scene's depth.
    vk::UniqueShaderModule fullscreenShader, blurShader, propellerVertexShader, propellerFragmentShader;
    vk::UniqueDescriptorSetLayout blurSetLayout, propellerSetLayout;
    vk::UniquePipelineLayout blurPipelineLayout, propellerPipelineLayout;
    vk::UniqueSampler blurSampler;
    vk::UniqueDescriptorPool blurPool;
    vk::DescriptorSet blurSet, propellerSet;
    vk::UniqueBuffer momentBuffer;
    vk::UniqueDeviceMemory momentMemory;
    std::array<PropellerMoment, propellerSubframes> moments{};
    vk::Format depthFormat = vk::Format::eD16Unorm;      // sampled by the propeller's sub-frames
    vk::Format propellerSumFormat = vk::Format::eR16G16B16A16Sfloat;
    view_settings::Camera camera;
    EngineSceneState<float> previousState;
    bool havePreviousState = false;
    std::minstd_rand shutterJitter{0x5EED};
    std::vector<EngineSceneVertex> frameVertices;  // the frame's scene, then the propeller at angle zero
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
    std::unique_ptr<Swapchain> frame;
    EngineScene scene;
    int framebufferWidth{}, framebufferHeight{};
    bool dragging = false;
    double previousMouseX{}, previousMouseY{};
    float azimuth = -0.83f;
    float elevation = 0.44f;
    float zoom = 13.0f;
    float standZoom = 13.0f;     // the default distance for the current engine's stand
    EngineSceneModel viewModel = EngineSceneModel::v8;
    bool focusEngineer = false;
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
        // F swaps the orbit between the engine and the engineer (the target glides over); K puts the cloth
        // skirt on the avatar or takes it off; W puts the flow obstacle into the airflow or takes it out and L
        // switches the smoke lines. The dashboard's dialogs set the camera's shutter and the rest.
        glfwSetKeyCallback(window.get(), [](GLFWwindow* handle, int key, int, int action, int) {
            if (action != GLFW_PRESS) return;
            auto& view = *static_cast<Impl*>(glfwGetWindowUserPointer(handle));
            if (key == GLFW_KEY_F) {
                view.focusEngineer = !view.focusEngineer;
                view.zoom = view.focusEngineer ? 6.0f : view.standZoom;
            } else if (key == GLFW_KEY_W) {
                view.scene.setWing(!view.scene.getWing());
                view.updateTitle();
            } else if (key == GLFW_KEY_L) {
                view.scene.setSmokeLines(!view.scene.getSmokeLines());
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
        pipelineLayout = device->createPipelineLayoutUnique({{}, 0, nullptr, 1, &camera});
        const auto load = [&](const char* path) {
            const auto code = readShader(path);
            return device->createShaderModuleUnique({{}, code.size() * sizeof(uint32_t), code.data()});
        };
        vertexShader = load("engine_scene.vert.spv");
        fragmentShader = load("engine_scene.frag.spv");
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

    void updateTitle() {
        std::string title = "Vulkan Engine View - drag to orbit, scroll to zoom, F: engine/engineer, W: flow obstacle "
                            + std::string(scene.getWing() ? "off" : "on") + ", L: smoke lines "
                            + std::string(scene.getSmokeLines() ? "off" : "on") + ", drop a .vrm file to change the engineer";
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

        const std::array blurBindings{
            vk::DescriptorSetLayoutBinding(0, vk::DescriptorType::eCombinedImageSampler, 1, vk::ShaderStageFlagBits::eFragment),
            vk::DescriptorSetLayoutBinding(1, vk::DescriptorType::eCombinedImageSampler, 1, vk::ShaderStageFlagBits::eFragment)};
        blurSetLayout = device->createDescriptorSetLayoutUnique({{}, uint32_t(blurBindings.size()), blurBindings.data()});
        const vk::PushConstantRange push(vk::ShaderStageFlagBits::eFragment, 0, sizeof(BlurPush));
        blurPipelineLayout = device->createPipelineLayoutUnique({{}, 1, &*blurSetLayout, 1, &push});

        const std::array propellerBindings{
            vk::DescriptorSetLayoutBinding(0, vk::DescriptorType::eStorageBuffer, 1, vk::ShaderStageFlagBits::eVertex),
            vk::DescriptorSetLayoutBinding(1, vk::DescriptorType::eCombinedImageSampler, 1, vk::ShaderStageFlagBits::eFragment)};
        propellerSetLayout = device->createDescriptorSetLayoutUnique(
            {{}, uint32_t(propellerBindings.size()), propellerBindings.data()});
        const vk::PushConstantRange shot(vk::ShaderStageFlagBits::eVertex | vk::ShaderStageFlagBits::eFragment, 0,
                                         sizeof(PropellerPush));
        propellerPipelineLayout = device->createPipelineLayoutUnique({{}, 1, &*propellerSetLayout, 1, &shot});

        blurSampler = device->createSamplerUnique(
            {{}, vk::Filter::eNearest, vk::Filter::eNearest, vk::SamplerMipmapMode::eNearest,
             vk::SamplerAddressMode::eClampToEdge, vk::SamplerAddressMode::eClampToEdge,
             vk::SamplerAddressMode::eClampToEdge, 0, VK_FALSE, 1, VK_FALSE, vk::CompareOp::eAlways, 0, 0});
        const std::array poolSizes{vk::DescriptorPoolSize(vk::DescriptorType::eCombinedImageSampler, 3),
                                   vk::DescriptorPoolSize(vk::DescriptorType::eStorageBuffer, 1)};
        blurPool = device->createDescriptorPoolUnique({{}, 2, uint32_t(poolSizes.size()), poolSizes.data()});
        const std::array setLayouts{*blurSetLayout, *propellerSetLayout};
        const auto sets = device->allocateDescriptorSets({*blurPool, uint32_t(setLayouts.size()), setLayouts.data()});
        blurSet = sets[0];
        propellerSet = sets[1];

        std::tie(momentBuffer, momentMemory) = hostBuffer(sizeof(moments), vk::BufferUsageFlagBits::eStorageBuffer);
        const vk::DescriptorBufferInfo momentInfo(*momentBuffer, 0, sizeof(moments));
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
        characterPipelineLayout = device->createPipelineLayoutUnique({{}, 1, &*characterSetLayout, 1, &push});
        characterSampler = device->createSamplerUnique(
            {{}, vk::Filter::eLinear, vk::Filter::eLinear, vk::SamplerMipmapMode::eLinear, vk::SamplerAddressMode::eRepeat,
             vk::SamplerAddressMode::eRepeat, vk::SamplerAddressMode::eRepeat, 0, VK_FALSE, 1, VK_FALSE,
             vk::CompareOp::eAlways, 0, VK_LOD_CLAMP_NONE});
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
                vk::SubpassDependency(0, VK_SUBPASS_EXTERNAL, Stage::eColorAttachmentOutput | Stage::eLateFragmentTests,
                                      Stage::eFragmentShader,
                                      Access::eColorAttachmentWrite | Access::eDepthStencilAttachmentWrite,
                                      Access::eShaderRead)};
            return device->createRenderPassUnique({{}, uint32_t(attachments.size()), attachments.data(), 1, &subpass,
                                                   uint32_t(dependencies.size()), dependencies.data()});
        };
        next->sceneRenderPass = renderPass(sceneFormat, true);
        next->propellerRenderPass = renderPass(propellerSumFormat, false);
        // The blur pass covers the whole swapchain image.
        const vk::AttachmentDescription presentAttachment(
            {}, color.format, vk::SampleCountFlagBits::e1, vk::AttachmentLoadOp::eDontCare, vk::AttachmentStoreOp::eStore,
            vk::AttachmentLoadOp::eDontCare, vk::AttachmentStoreOp::eDontCare, vk::ImageLayout::eUndefined,
            vk::ImageLayout::ePresentSrcKHR);
        const vk::SubpassDescription presentSubpass({}, vk::PipelineBindPoint::eGraphics, 0, nullptr, 1, &colorRef);
        const vk::SubpassDependency presentDependency(VK_SUBPASS_EXTERNAL, 0, Stage::eColorAttachmentOutput,
                                                      Stage::eColorAttachmentOutput, {}, Access::eColorAttachmentWrite);
        next->presentRenderPass = device->createRenderPassUnique({{}, 1, &presentAttachment, 1, &presentSubpass, 1,
                                                                  &presentDependency});

        next->pipeline = createScenePipeline(*next, *fragmentShader, false);
        next->dustPipeline = createScenePipeline(*next, *dustFragmentShader, true);
        next->characterPipeline = createCharacterPipeline(*next, *characterVertexShader, *characterFragmentShader,
                                                          vk::CullModeFlagBits::eNone);
        next->outlinePipeline = createCharacterPipeline(*next, *outlineVertexShader, *outlineFragmentShader,
                                                        vk::CullModeFlagBits::eFront);
        next->propellerDepthPipeline = createPropellerPipeline(*next, false);
        next->propellerPipeline = createPropellerPipeline(*next, true);
        const vk::PipelineVertexInputStateCreateInfo noInputs;
        next->blurPipeline = createPipeline(*next, *next->presentRenderPass, *fullscreenShader, *blurShader,
                                            *blurPipelineLayout, noInputs, vk::CullModeFlagBits::eNone, false, false);
        const auto framebuffer = [&](vk::RenderPass pass, const GpuTexture& color, const GpuTexture& depth) {
            const std::array views{*color.view, *depth.view};
            return device->createFramebufferUnique({{}, pass, uint32_t(views.size()), views.data(), next->extent.width,
                                                    next->extent.height, 1});
        };
        next->sceneFramebuffer = framebuffer(*next->sceneRenderPass, next->sceneColor, next->sceneDepth);
        next->propellerFramebuffer = framebuffer(*next->propellerRenderPass, next->propellerSum, next->propellerDepth);
        for (const auto image : device->getSwapchainImagesKHR(*next->swapchain)) {
            next->colors.push_back(imageView(image, color.format, vk::ImageAspectFlagBits::eColor));
            next->framebuffers.push_back(device->createFramebufferUnique(
                {{}, *next->presentRenderPass, 1, &*next->colors.back(), next->extent.width, next->extent.height, 1}));
            next->rendered.push_back(device->createSemaphoreUnique({}));
        }

        // Frames without motion blur skip the propeller pass, yet the blur pass's descriptor still names its
        // sum: give it a readable layout from the start.
        auto commands = device->allocateCommandBuffersUnique({*commandPool, vk::CommandBufferLevel::ePrimary, 1});
        const auto& setup = *commands.front();
        setup.begin({vk::CommandBufferUsageFlagBits::eOneTimeSubmit});
        const vk::ImageMemoryBarrier transition({}, Access::eShaderRead, Layout::eUndefined, Layout::eShaderReadOnlyOptimal,
                                                VK_QUEUE_FAMILY_IGNORED, VK_QUEUE_FAMILY_IGNORED, *next->propellerSum.image,
                                                {vk::ImageAspectFlagBits::eColor, 0, 1, 0, 1});
        setup.pipelineBarrier(Stage::eTopOfPipe, Stage::eFragmentShader, {}, {}, {}, transition);
        setup.end();
        queue.submit(vk::SubmitInfo(0, nullptr, nullptr, 1, &setup));
        queue.waitIdle();
        const std::array images{
            vk::DescriptorImageInfo(*blurSampler, *next->sceneColor.view, Layout::eShaderReadOnlyOptimal),
            vk::DescriptorImageInfo(*blurSampler, *next->propellerSum.view, Layout::eShaderReadOnlyOptimal),
            vk::DescriptorImageInfo(*blurSampler, *next->sceneDepth.view, Layout::eDepthStencilReadOnlyOptimal)};
        const std::array writes{
            vk::WriteDescriptorSet(blurSet, 0, 0, 1, vk::DescriptorType::eCombinedImageSampler, &images[0]),
            vk::WriteDescriptorSet(blurSet, 1, 0, 1, vk::DescriptorType::eCombinedImageSampler, &images[1]),
            vk::WriteDescriptorSet(propellerSet, 1, 0, 1, vk::DescriptorType::eCombinedImageSampler, &images[2])};
        device->updateDescriptorSets(writes, {});
        frame = std::move(next);
    }

    vk::UniquePipeline createPipeline(const Swapchain& target, vk::RenderPass renderPass, vk::ShaderModule vertex,
                                      vk::ShaderModule fragment, vk::PipelineLayout layout,
                                      const vk::PipelineVertexInputStateCreateInfo& inputs, vk::CullModeFlags cull,
                                      bool depthTested = true, bool translucent = false) const {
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
        // Translucent surfaces are depth tested against the opaque scene but leave the depth buffer alone.
        const vk::PipelineDepthStencilStateCreateInfo depth({}, depthTested, depthTested && !translucent,
                                                            vk::CompareOp::eLess);
        const auto channels = vk::ColorComponentFlagBits::eR | vk::ColorComponentFlagBits::eG
                              | vk::ColorComponentFlagBits::eB | vk::ColorComponentFlagBits::eA;
        const vk::PipelineColorBlendAttachmentState attachment =
            translucent ? vk::PipelineColorBlendAttachmentState(
                              VK_TRUE, vk::BlendFactor::eSrcAlpha, vk::BlendFactor::eOneMinusSrcAlpha, vk::BlendOp::eAdd,
                              vk::BlendFactor::eZero, vk::BlendFactor::eOne, vk::BlendOp::eAdd, channels)
                        : vk::PipelineColorBlendAttachmentState(VK_FALSE, {}, {}, {}, {}, {}, {}, channels);
        const vk::PipelineColorBlendStateCreateInfo blend({}, VK_FALSE, vk::LogicOp::eCopy, 1, &attachment);
        auto result = device->createGraphicsPipelineUnique({},
            {{}, uint32_t(shaderStages.size()), shaderStages.data(), &inputs, &triangles, nullptr, &region, &raster,
             &samples, &depth, &blend, nullptr, layout, renderPass});
        check(result.result, "Create engine graphics pipeline");
        return std::move(result.value);
    }

    vk::UniquePipeline createScenePipeline(const Swapchain& target, vk::ShaderModule fragment, bool translucent) const {
        const vk::VertexInputBindingDescription binding(0, sizeof(EngineSceneVertex), vk::VertexInputRate::eVertex);
        const std::array attribute{
            vk::VertexInputAttributeDescription(0, 0, vk::Format::eR32G32B32Sfloat, offsetof(EngineSceneVertex, position)),
            vk::VertexInputAttributeDescription(1, 0, vk::Format::eR32G32B32Sfloat, offsetof(EngineSceneVertex, normal)),
            vk::VertexInputAttributeDescription(2, 0, vk::Format::eR32G32B32A32Sfloat, offsetof(EngineSceneVertex, material))};
        const vk::PipelineVertexInputStateCreateInfo inputs({}, 1, &binding, uint32_t(attribute.size()), attribute.data());
        return createPipeline(target, *target.sceneRenderPass, *vertexShader, fragment, *pipelineLayout, inputs,
                              vk::CullModeFlagBits::eBack, true, translucent);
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
            vk::VertexInputAttributeDescription(2, 0, vk::Format::eR32G32B32A32Sfloat, offsetof(EngineSceneVertex, material))};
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
        }
        dragging = held;
        previousMouseX = x;
        previousMouseY = y;
        const auto standTarget = test_stand::layout(viewModel).cameraTarget_m;
        const Vector3 goal = focusEngineer ? scene.getEngineerFocus()
                                           : Vector3Scale({standTarget[0], standTarget[1], standTarget[2]},
                                                          test_stand::unitsPerMeter);
        target = Vector3Lerp(target, goal, 0.15f);
        const double aspect = double(frame->extent.width) / frame->extent.height;
        const float distance = zoom / float(std::min(1.0, aspect));
        const Vector3 eye = Vector3Add(target, {distance * std::cos(elevation) * std::cos(azimuth),
                                                distance * std::cos(elevation) * std::sin(azimuth),
                                                distance * std::sin(elevation)});
        const auto view = MatrixLookAt(eye, target, {0, 0, 1});
        const auto projection = MatrixPerspective(0.65, aspect, 0.10, distance + 40);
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
            zoom = focusEngineer ? 6.0f : standZoom;
        }
        const auto& vertices = scene.build(state, airflow);
        const auto propellerStart = uint32_t(scene.getPropellerVertexStart());
        const auto meshCount = uint32_t(scene.getMeshVertexCount());
        const auto dustStart = uint32_t(scene.getDustVertexStart());
        const auto total = uint32_t(vertices.size());
        const auto& propeller = scene.getPropellerVertices();
        frameVertices.assign(vertices.begin(), vertices.end());
        frameVertices.insert(frameVertices.end(), propeller.begin(), propeller.end());
        // Sub-frame 0 is now; the others look back over the camera's shutter span, at a jittered phase so the
        // blades never strobe into place. With neither motion blur nor a rolling shutter the propeller is drawn
        // with the static scene.
        // The shutter in seconds: each row's tent window has a half-width h (stretched by 0.8 to 1.6 per pixel,
        // about the exposure on average); the rows' windows lie the readout apart from the top row (furthest
        // back) to the bottom; each pixel shifts its window at random by up to half the jitter.
        const float readout_s = std::max(camera.readout_s, 0.0f);
        const float softness = 2.5f * (1 - std::clamp(camera.definition, 0.0f, 1.0f));
        float window_s = std::max(camera.exposure_s, 0.0f) / 1.2f;
        // A rolling shutter without motion blur still spreads each window over a couple of sub-frames.
        window_s = std::max(window_s, 1.5f * readout_s / (float(propellerSubframes - 1) - 1.5f * (3.2f + softness)));
        const float jitter_s = softness * window_s;
        const float span_s = readout_s + 3.2f * window_s + jitter_s;
        uint32_t subframeCount = 0;
        float subframePhase = 0;
        const double interval = havePreviousState ? state.time_s - previousState.time_s : 0.0;
        if (span_s > 0 && interval > 0 && interval < 0.5 && previousState.model == state.model && !propeller.empty()) {
            std::uniform_real_distribution<float> unit(0, 1);
            const float u = unit(shutterJitter);
            subframeCount = propellerSubframes;
            subframePhase = u;
            for (uint32_t k = 0; k < subframeCount; ++k) {
                const double fraction = k == 0 ? 0.0 : (k - 1 + u) / double(subframeCount - 1);
                const double back = span_s * fraction;
                const float f = float(std::min(1.0, back / interval));
                auto moment = state;
                const float speed = state.propellerSpeed_rad_s
                                    + 0.5f * (previousState.propellerSpeed_rad_s - state.propellerSpeed_rad_s) * f;
                moment.propellerAngle_rad = state.propellerAngle_rad - float(back) * speed;
                for (int axis = 0; axis < 3; ++axis) {
                    moment.block.position_m[axis] += (previousState.block.position_m[axis] - state.block.position_m[axis]) * f;
                    moment.block.orientation_rad[axis] +=
                        (previousState.block.orientation_rad[axis] - state.block.orientation_rad[axis]) * f;
                }
                moments[k] = {MatrixToFloatV(scene.getPropellerTransform(moment)), float(fraction), {}};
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

        const auto bytes = frameVertices.size() * sizeof(EngineSceneVertex);
        ensureVertexCapacity(bytes);
        std::memcpy(device->mapMemory(*vertexMemory, 0, bytes), frameVertices.data(), bytes);
        device->unmapMemory(*vertexMemory);
        if (blurring) {
            const auto momentBytes = subframeCount * sizeof(PropellerMoment);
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
        const auto camera = cameraPush();
        const auto cameraStages = vk::ShaderStageFlagBits::eVertex | vk::ShaderStageFlagBits::eFragment;
        command->reset();
        command->begin({vk::CommandBufferUsageFlagBits::eOneTimeSubmit});
        const std::array clears{vk::ClearValue(vk::ClearColorValue(std::array{0.12f, 0.17f, 0.24f, 1.0f})),
                                vk::ClearValue(vk::ClearDepthStencilValue(1, 0))};
        command->beginRenderPass({*frame->sceneRenderPass, *frame->sceneFramebuffer, {{0, 0}, frame->extent}, clears},
                                 vk::SubpassContents::eInline);
        command->bindPipeline(vk::PipelineBindPoint::eGraphics, *frame->pipeline);
        command->bindVertexBuffers(0, *vertexBuffer, vk::DeviceSize(0));
        command->pushConstants(*pipelineLayout, cameraStages, 0, sizeof(camera), &camera);
        command->draw(blurring ? propellerStart : meshCount, 1, 0, 0);
        if (dustStart > meshCount) {
            command->draw(dustStart - meshCount, 1, meshCount, 0);
        }
        if (drawCharacter) {
            drawCharacterPasses(*model, camera);
        }
        if (total > dustStart) {
            command->bindPipeline(vk::PipelineBindPoint::eGraphics, *frame->dustPipeline);
            command->bindVertexBuffers(0, *vertexBuffer, vk::DeviceSize(0));
            command->pushConstants(*pipelineLayout, cameraStages, 0, sizeof(camera), &camera);
            command->draw(total - dustStart, 1, dustStart, 0);
        }
        command->endRenderPass();
        // Each row's exposure window slides from the top row (further back) to the bottom row (more recent),
        // which skews and bends the blades; a global shutter (no readout) exposes every row alike. Each pixel
        // also shifts and stretches its window at random, a new pattern every frame, which dissolves the ghost
        // copies of the blades into fine grain; the less defined, the wider the shift.
        BlurPush blur{};
        blur.count = blurring ? subframeCount : 0;
        blur.phase = subframePhase;
        blur.seed = uint32_t(shutterJitter());
        if (blurring) {
            blur.halfWidth = window_s / span_s;
            blur.jitter = jitter_s / span_s;
            blur.centreBottom = (1.6f * window_s + 0.5f * jitter_s) / span_s;
            blur.centreTop = blur.centreBottom + readout_s / span_s;
        }
        if (blurring) {
            // Each sub-frame's propeller adds its weighted colour into one image; its own depth buffer is
            // cleared between sub-frames, so only the static scene's depth hides earlier moments' blades.
            const std::array sums{vk::ClearValue(vk::ClearColorValue(std::array{0.0f, 0.0f, 0.0f, 0.0f})),
                                  vk::ClearValue(vk::ClearDepthStencilValue(1, 0))};
            command->beginRenderPass(
                {*frame->propellerRenderPass, *frame->propellerFramebuffer, {{0, 0}, frame->extent}, sums},
                vk::SubpassContents::eInline);
            const auto shotStages = vk::ShaderStageFlagBits::eVertex | vk::ShaderStageFlagBits::eFragment;
            const PropellerPush shot{camera.viewProjection, camera.eye, 0, blur.centreTop, blur.centreBottom,
                                     blur.halfWidth, blur.jitter, blur.seed};
            command->bindDescriptorSets(vk::PipelineBindPoint::eGraphics, *propellerPipelineLayout, 0, propellerSet, {});
            command->bindVertexBuffers(0, *vertexBuffer, vk::DeviceSize(0));
            command->pushConstants(*propellerPipelineLayout, shotStages, 0, sizeof(shot), &shot);
            const auto propellerSize = uint32_t(propeller.size());
            const vk::ClearAttachment depthClear(vk::ImageAspectFlagBits::eDepth, 0, vk::ClearDepthStencilValue(1, 0));
            const vk::ClearRect everywhere({{0, 0}, frame->extent}, 0, 1);
            for (uint32_t k = 0; k < subframeCount; ++k) {
                if (k > 0) {
                    command->clearAttachments(depthClear, everywhere);
                }
                command->pushConstants(*propellerPipelineLayout, shotStages, offsetof(PropellerPush, index),
                                       sizeof(uint32_t), &k);
                command->bindPipeline(vk::PipelineBindPoint::eGraphics, *frame->propellerDepthPipeline);
                command->draw(propellerSize, 1, total, 0);
                command->bindPipeline(vk::PipelineBindPoint::eGraphics, *frame->propellerPipeline);
                command->draw(propellerSize, 1, total, 0);
            }
            command->endRenderPass();
        }
        command->beginRenderPass({*frame->presentRenderPass, *frame->framebuffers[index], {{0, 0}, frame->extent}},
                                 vk::SubpassContents::eInline);
        command->bindPipeline(vk::PipelineBindPoint::eGraphics, *frame->blurPipeline);
        command->bindDescriptorSets(vk::PipelineBindPoint::eGraphics, *blurPipelineLayout, 0, blurSet, {});
        command->pushConstants(*blurPipelineLayout, vk::ShaderStageFlagBits::eFragment, 0, sizeof(blur), &blur);
        command->draw(3, 1, 0, 0);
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
                      scene.getSmokeDiffusion()};
    settings.engineer = {scene.getEngineerEnabled(), scene.getEngineerFeet_m(), scene.getEngineerHeading_rad()};
    const auto& pose = scene.getFlowObstaclePose();
    settings.obstacle = {scene.getWing(), int(pose.type), pose.offset_m, pose.yaw_rad, pose.pitch_rad, pose.roll_rad};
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
    scene.setEngineerEnabled(settings.engineer.enabled);
    if (settings.engineer.feet_m != before.engineer.feet_m || settings.engineer.heading_rad != before.engineer.heading_rad) {
        scene.placeEngineer(settings.engineer.feet_m, settings.engineer.heading_rad);
    }
    scene.setWing(settings.obstacle.enabled);
    const auto& o = settings.obstacle;
    const auto& b = before.obstacle;
    if (o.type != b.type || o.offset_m != b.offset_m || o.yaw_rad != b.yaw_rad || o.pitch_rad != b.pitch_rad
        || o.roll_rad != b.roll_rad) {
        const int type = ((o.type % test_stand::flowObstacleTypeCount) + test_stand::flowObstacleTypeCount)
                         % test_stand::flowObstacleTypeCount;
        scene.setFlowObstaclePose({test_stand::FlowObstacleType(type), o.offset_m, o.yaw_rad, o.pitch_rad, o.roll_rad});
    }
    if (settings.smoke.enabled != before.smoke.enabled || settings.obstacle.enabled != before.obstacle.enabled) {
        impl->updateTitle();
    }
}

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
