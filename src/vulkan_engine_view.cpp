#include "vulkan_engine_view.hpp"
#include "engine_scene.hpp"
#include <algorithm>
#include <array>
#include <cstddef>
#include <cstring>
#include <fstream>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>
#include <vulkan/vulkan.hpp>
#define GLFW_INCLUDE_NONE
#include <GLFW/glfw3.h>

namespace {
    constexpr auto forever = std::numeric_limits<uint64_t>::max();
    constexpr vk::DeviceSize vertexCapacity = 24'000 * sizeof(EngineSceneVertex);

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

    struct Swapchain {
        vk::Extent2D extent;
        vk::UniqueSwapchainKHR swapchain;
        std::vector<vk::UniqueImageView> colors;
        vk::UniqueDeviceMemory depthMemory;
        vk::UniqueImage depth;
        vk::UniqueImageView depthView;
        vk::UniqueRenderPass renderPass;
        vk::UniquePipeline pipeline;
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
    std::unique_ptr<Swapchain> frame;
    EngineScene scene;
    int framebufferWidth{}, framebufferHeight{};
    bool dragging = false;
    double previousMouseX{}, previousMouseY{};
    float azimuth = -0.83f;
    float elevation = 0.44f;
    float zoom = 6.7f;

    Impl() {
        if (glfwInit() == GLFW_FALSE || glfwVulkanSupported() == GLFW_FALSE) {
            throw std::runtime_error("GLFW could not find a Vulkan loader and display backend");
        }
        glfwDefaultWindowHints();
        glfwWindowHint(GLFW_CLIENT_API, GLFW_NO_API);
        window.reset(glfwCreateWindow(850, 620, "Vulkan Engine View - drag to orbit, scroll to zoom", nullptr, nullptr));
        if (!window) {
            throw std::runtime_error("Could not open the Vulkan engine window");
        }
        glfwSetWindowSizeLimits(window.get(), 400, 300, GLFW_DONT_CARE, GLFW_DONT_CARE);
        glfwSetWindowUserPointer(window.get(), this);
        glfwSetScrollCallback(window.get(), [](GLFWwindow* handle, double, double delta) {
            auto& view = *static_cast<Impl*>(glfwGetWindowUserPointer(handle));
            view.zoom = std::clamp(view.zoom * std::exp(float(-0.09 * delta)), 3.2f, 13.0f);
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
    }

    ~Impl() {
        // Destructors must not throw, including when a device-lost error is unwinding draw().
        if (device) {
            vkDeviceWaitIdle(*device);
        }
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
        next->pipeline = createPipeline(*next);
        for (const auto image : device->getSwapchainImagesKHR(*next->swapchain)) {
            next->colors.push_back(imageView(image, color.format, vk::ImageAspectFlagBits::eColor));
            const std::array views{*next->colors.back(), *next->depthView};
            next->framebuffers.push_back(device->createFramebufferUnique(
                {{}, *next->renderPass, uint32_t(views.size()), views.data(), next->extent.width, next->extent.height, 1}));
            next->rendered.push_back(device->createSemaphoreUnique({}));
        }
        frame = std::move(next);
    }

    vk::UniquePipeline createPipeline(const Swapchain& target) const {
        const std::array shaderStages{
            vk::PipelineShaderStageCreateInfo({}, vk::ShaderStageFlagBits::eVertex, *vertexShader, "main"),
            vk::PipelineShaderStageCreateInfo({}, vk::ShaderStageFlagBits::eFragment, *fragmentShader, "main")};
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
        const vk::PipelineRasterizationStateCreateInfo raster(
            {}, VK_FALSE, VK_FALSE, vk::PolygonMode::eFill, vk::CullModeFlagBits::eBack,
            vk::FrontFace::eCounterClockwise, VK_FALSE, 0, 0, 0, 1);
        const vk::PipelineMultisampleStateCreateInfo samples({}, vk::SampleCountFlagBits::e1);
        const vk::PipelineDepthStencilStateCreateInfo depth({}, VK_TRUE, VK_TRUE, vk::CompareOp::eLess);
        const vk::PipelineColorBlendAttachmentState opaque(VK_FALSE, {}, {}, {}, {}, {}, {},
            vk::ColorComponentFlagBits::eR | vk::ColorComponentFlagBits::eG |
            vk::ColorComponentFlagBits::eB | vk::ColorComponentFlagBits::eA);
        const vk::PipelineColorBlendStateCreateInfo blend({}, VK_FALSE, vk::LogicOp::eCopy, 1, &opaque);
        auto result = device->createGraphicsPipelineUnique({},
            {{}, uint32_t(shaderStages.size()), shaderStages.data(), &inputs, &triangles, nullptr, &region, &raster,
             &samples, &depth, &blend, nullptr, *pipelineLayout, *target.renderPass});
        check(result.result, "Create engine graphics pipeline");
        return std::move(result.value);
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
        const double aspect = double(frame->extent.width) / frame->extent.height;
        const float distance = zoom / float(std::min(1.0, aspect));
        const Vector3 eye{distance * std::cos(elevation) * std::cos(azimuth),
                          distance * std::cos(elevation) * std::sin(azimuth), distance * std::sin(elevation)};
        const auto view = MatrixLookAt(eye, {-0.20f, 0, -0.15f}, {0, 0, 1});
        const auto projection = MatrixPerspective(0.65, aspect, 0.10, distance + 16);
        return {MatrixToFloatV(MatrixMultiply(view, projection)), {eye.x, eye.y, eye.z, 1}};
    }

    void draw(const EngineSceneState<float>& state) {
#ifdef ENGINE_VIEW_POLL_GLFW
        glfwPollEvents();
#endif
        if (glfwGetKey(window.get(), GLFW_KEY_ESCAPE) == GLFW_PRESS) {
            glfwSetWindowShouldClose(window.get(), GLFW_TRUE);
            return;
        }
        const auto& vertices = scene.build(state);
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

VulkanEngineView::VulkanEngineView() : impl(std::make_unique<Impl>()) {}
VulkanEngineView::~VulkanEngineView() = default;
bool VulkanEngineView::isOpen() const { return glfwWindowShouldClose(impl->window.get()) == GLFW_FALSE; }
void VulkanEngineView::draw(const EngineSceneState<float>& state) { impl->draw(state); }
