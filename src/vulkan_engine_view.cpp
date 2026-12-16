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
    constexpr vk::DeviceSize vertexCapacity = 200'000 * sizeof(EngineSceneVertex);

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

    struct GpuTexture {
        vk::UniqueImage image;
        vk::UniqueDeviceMemory memory;
        vk::UniqueImageView view;
    };

    struct Swapchain {
        vk::Extent2D extent;
        vk::UniqueSwapchainKHR swapchain;
        std::vector<vk::UniqueImageView> colors;
        vk::UniqueDeviceMemory depthMemory;
        vk::UniqueImage depth;
        vk::UniqueImageView depthView;
        vk::UniqueRenderPass renderPass;
        vk::UniquePipeline pipeline;
        vk::UniquePipeline characterPipeline, outlinePipeline;
        std::vector<vk::UniqueFramebuffer> framebuffers;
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
    vk::UniquePipelineLayout pipelineLayout;
    vk::UniqueShaderModule vertexShader, fragmentShader;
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
            view.zoom = std::clamp(view.zoom * std::exp(float(-0.09 * delta)), 2.5f, 30.0f);
        });
        // F swaps the orbit between the engine and the engineer (the target glides over); K puts the cloth
        // skirt on the avatar or takes it off.
        glfwSetKeyCallback(window.get(), [](GLFWwindow* handle, int key, int, int action, int) {
            if (action != GLFW_PRESS) return;
            auto& view = *static_cast<Impl*>(glfwGetWindowUserPointer(handle));
            if (key == GLFW_KEY_F) {
                view.focusEngineer = !view.focusEngineer;
                view.zoom = view.focusEngineer ? 6.0f : 13.0f;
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
        vertexBuffer = device->createBufferUnique({{}, vertexCapacity, vk::BufferUsageFlagBits::eVertexBuffer});
        vertexMemory = allocate(device->getBufferMemoryRequirements(*vertexBuffer),
                                vk::MemoryPropertyFlagBits::eHostVisible | vk::MemoryPropertyFlagBits::eHostCoherent);
        device->bindBufferMemory(*vertexBuffer, *vertexMemory, 0);
        const vk::PushConstantRange camera(vk::ShaderStageFlagBits::eVertex | vk::ShaderStageFlagBits::eFragment,
                                           0, sizeof(CameraPush));
        pipelineLayout = device->createPipelineLayoutUnique({{}, 0, nullptr, 1, &camera});
        const auto load = [&](const char* path) {
            const auto code = readShader(path);
            return device->createShaderModuleUnique({{}, code.size() * sizeof(uint32_t), code.data()});
        };
        vertexShader = load("engine_scene.vert.spv");
        fragmentShader = load("engine_scene.frag.spv");
        characterVertexShader = load("character.vert.spv");
        characterFragmentShader = load("character.frag.spv");
        outlineVertexShader = load("character_outline.vert.spv");
        outlineFragmentShader = load("character_outline.frag.spv");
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
        std::string title = "Vulkan Engine View - drag to orbit, scroll to zoom, F: engine/engineer, "
                            "drop a .vrm file to change the engineer";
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
        constexpr auto depthFormat = vk::Format::eD16Unorm;
        next->depth = device->createImageUnique(
            {{}, vk::ImageType::e2D, depthFormat, {next->extent.width, next->extent.height, 1},
             1, 1, vk::SampleCountFlagBits::e1, vk::ImageTiling::eOptimal, vk::ImageUsageFlagBits::eDepthStencilAttachment});
        next->depthMemory = allocate(device->getImageMemoryRequirements(*next->depth), vk::MemoryPropertyFlagBits::eDeviceLocal);
        device->bindImageMemory(*next->depth, *next->depthMemory, 0);
        next->depthView = imageView(*next->depth, depthFormat, vk::ImageAspectFlagBits::eDepth);

        const std::array attachments{
            vk::AttachmentDescription({}, color.format, vk::SampleCountFlagBits::e1, vk::AttachmentLoadOp::eClear,
                vk::AttachmentStoreOp::eStore, vk::AttachmentLoadOp::eDontCare, vk::AttachmentStoreOp::eDontCare,
                vk::ImageLayout::eUndefined, vk::ImageLayout::ePresentSrcKHR),
            vk::AttachmentDescription({}, depthFormat, vk::SampleCountFlagBits::e1, vk::AttachmentLoadOp::eClear,
                vk::AttachmentStoreOp::eDontCare, vk::AttachmentLoadOp::eDontCare, vk::AttachmentStoreOp::eDontCare,
                vk::ImageLayout::eUndefined, vk::ImageLayout::eDepthStencilAttachmentOptimal)};
        const vk::AttachmentReference colorRef(0, vk::ImageLayout::eColorAttachmentOptimal);
        const vk::AttachmentReference depthRef(1, vk::ImageLayout::eDepthStencilAttachmentOptimal);
        const vk::SubpassDescription subpass({}, vk::PipelineBindPoint::eGraphics, 0, nullptr, 1, &colorRef, nullptr, &depthRef);
        const auto stages = vk::PipelineStageFlagBits::eColorAttachmentOutput | vk::PipelineStageFlagBits::eEarlyFragmentTests;
        const vk::SubpassDependency dependency(VK_SUBPASS_EXTERNAL, 0, stages, stages, {},
            vk::AccessFlagBits::eColorAttachmentWrite | vk::AccessFlagBits::eDepthStencilAttachmentWrite);
        next->renderPass = device->createRenderPassUnique({{}, uint32_t(attachments.size()), attachments.data(),
                                                           1, &subpass, 1, &dependency});
        next->pipeline = createScenePipeline(*next);
        next->characterPipeline = createCharacterPipeline(*next, *characterVertexShader, *characterFragmentShader,
                                                          vk::CullModeFlagBits::eNone);
        next->outlinePipeline = createCharacterPipeline(*next, *outlineVertexShader, *outlineFragmentShader,
                                                        vk::CullModeFlagBits::eFront);
        for (const auto image : device->getSwapchainImagesKHR(*next->swapchain)) {
            next->colors.push_back(imageView(image, color.format, vk::ImageAspectFlagBits::eColor));
            const std::array views{*next->colors.back(), *next->depthView};
            next->framebuffers.push_back(device->createFramebufferUnique(
                {{}, *next->renderPass, uint32_t(views.size()), views.data(), next->extent.width, next->extent.height, 1}));
            next->rendered.push_back(device->createSemaphoreUnique({}));
        }
        frame = std::move(next);
    }

    vk::UniquePipeline createPipeline(const Swapchain& target, vk::ShaderModule vertex, vk::ShaderModule fragment,
                                      vk::PipelineLayout layout, const vk::PipelineVertexInputStateCreateInfo& inputs,
                                      vk::CullModeFlags cull) const {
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
        const vk::PipelineDepthStencilStateCreateInfo depth({}, VK_TRUE, VK_TRUE, vk::CompareOp::eLess);
        const vk::PipelineColorBlendAttachmentState opaque(VK_FALSE, {}, {}, {}, {}, {}, {},
            vk::ColorComponentFlagBits::eR | vk::ColorComponentFlagBits::eG |
            vk::ColorComponentFlagBits::eB | vk::ColorComponentFlagBits::eA);
        const vk::PipelineColorBlendStateCreateInfo blend({}, VK_FALSE, vk::LogicOp::eCopy, 1, &opaque);
        auto result = device->createGraphicsPipelineUnique({},
            {{}, uint32_t(shaderStages.size()), shaderStages.data(), &inputs, &triangles, nullptr, &region, &raster,
             &samples, &depth, &blend, nullptr, layout, *target.renderPass});
        check(result.result, "Create engine graphics pipeline");
        return std::move(result.value);
    }

    vk::UniquePipeline createScenePipeline(const Swapchain& target) const {
        const vk::VertexInputBindingDescription binding(0, sizeof(EngineSceneVertex), vk::VertexInputRate::eVertex);
        const std::array attribute{
            vk::VertexInputAttributeDescription(0, 0, vk::Format::eR32G32B32Sfloat, offsetof(EngineSceneVertex, position)),
            vk::VertexInputAttributeDescription(1, 0, vk::Format::eR32G32B32Sfloat, offsetof(EngineSceneVertex, normal)),
            vk::VertexInputAttributeDescription(2, 0, vk::Format::eR32G32B32A32Sfloat, offsetof(EngineSceneVertex, material))};
        const vk::PipelineVertexInputStateCreateInfo inputs({}, 1, &binding, uint32_t(attribute.size()), attribute.data());
        return createPipeline(target, *vertexShader, *fragmentShader, *pipelineLayout, inputs,
                              vk::CullModeFlagBits::eBack);
    }

    vk::UniquePipeline createCharacterPipeline(const Swapchain& target, vk::ShaderModule vertex,
                                               vk::ShaderModule fragment, vk::CullModeFlags cull) const {
        const vk::VertexInputBindingDescription binding(0, sizeof(CharacterVertex), vk::VertexInputRate::eVertex);
        const std::array attribute{
            vk::VertexInputAttributeDescription(0, 0, vk::Format::eR32G32B32Sfloat, offsetof(CharacterVertex, position)),
            vk::VertexInputAttributeDescription(1, 0, vk::Format::eR32G32B32Sfloat, offsetof(CharacterVertex, normal)),
            vk::VertexInputAttributeDescription(2, 0, vk::Format::eR32G32Sfloat, offsetof(CharacterVertex, u))};
        const vk::PipelineVertexInputStateCreateInfo inputs({}, 1, &binding, uint32_t(attribute.size()), attribute.data());
        return createPipeline(target, vertex, fragment, *characterPipelineLayout, inputs, cull);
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
        const Vector3 goal = focusEngineer ? scene.getEngineerFocus() : Vector3{0.3f, 0, -1.2f};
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
        const auto& vertices = scene.build(state, airflow);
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

        const auto bytes = vertices.size() * sizeof(EngineSceneVertex);
        if (bytes > vertexCapacity) {
            throw std::runtime_error("Engine mesh exceeds its Vulkan vertex buffer");
        }
        std::memcpy(device->mapMemory(*vertexMemory, 0, bytes), vertices.data(), bytes);
        device->unmapMemory(*vertexMemory);
        const auto& characterVertices = scene.getCharacterVertices();
        const auto* model = scene.getCharacterModel();
        const bool drawCharacter = characterReady && model && characterVertices.size() == model->vertices.size();
        if (drawCharacter) {
            std::memcpy(device->mapMemory(*characterVertexMemory, 0, characterVertexCapacity), characterVertices.data(),
                        characterVertexCapacity);
            device->unmapMemory(*characterVertexMemory);
        }
        const auto camera = cameraPush();
        command->reset();
        command->begin({vk::CommandBufferUsageFlagBits::eOneTimeSubmit});
        const std::array clears{vk::ClearValue(vk::ClearColorValue(std::array{0.12f, 0.17f, 0.24f, 1.0f})),
                                vk::ClearValue(vk::ClearDepthStencilValue(1, 0))};
        command->beginRenderPass({*frame->renderPass, *frame->framebuffers[index], {{0, 0}, frame->extent}, clears},
                                 vk::SubpassContents::eInline);
        command->bindPipeline(vk::PipelineBindPoint::eGraphics, *frame->pipeline);
        command->bindVertexBuffers(0, *vertexBuffer, vk::DeviceSize(0));
        command->pushConstants(*pipelineLayout, vk::ShaderStageFlagBits::eVertex | vk::ShaderStageFlagBits::eFragment,
                               0, sizeof(camera), &camera);
        command->draw(uint32_t(vertices.size()), 1, 0, 0);
        if (drawCharacter) {
            drawCharacterPasses(*model, camera);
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
