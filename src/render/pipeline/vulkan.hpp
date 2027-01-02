#pragma once
#include "frame.hpp"
#include <functional>
#include <optional>
#include <vulkan/vulkan.hpp>

namespace SimulatorSandbox::forward_plus {
// Bindings 0, 9 and 10 must refer to the same frame. With no blocks,
// lighting.glsl uses analytic cloud transmission and never reads the masks.
void recordCull(vk::CommandBuffer command,vk::Pipeline pipeline,vk::PipelineLayout layout,
                vk::DescriptorSet set,const Grid& grid,bool clouds);
}

namespace SimulatorSandbox::render {
struct DepthTargets {
    vk::RenderPass pass;
    vk::Framebuffer atlas;
    vk::Image fleet;
    std::span<const vk::UniqueFramebuffer> layers;
    vk::RenderPass preserve{};
};
struct DepthBindings {
    vk::Pipeline pipeline,characterPipeline;
    vk::PipelineLayout layout,characterLayout;
    vk::Buffer vertices,hall,skin,indices;
    vk::DeviceSize offset;
};
void prepareDepth(vk::CommandBuffer command,const DepthTargets& targets,const DepthPlan& plan);
bool cloudDispatch(const Environment& env);
void recordLighting(vk::CommandBuffer command,vk::Pipeline pipeline,vk::PipelineLayout layout,
                    vk::DescriptorSet set,const RenderFrame& frame);
struct RouteBinding {
    MeshId mesh;
    vk::Buffer buffer;
    vk::DeviceSize indices,prisms;
};
struct SceneryBindings {
    vk::Buffer models,indices,instances,traffic,blades,leaves;
    vk::Pipeline solid,plant,grass,canopy,vehicle;
    vk::Pipeline solidDepth,plantDepth,canopyDepth,vehicleDepth;
    std::span<const uint32_t> starts,sizes;
};
struct SceneBindings {
    DepthBindings common;
    SceneryBindings scenery;
    vk::RenderPass pass;
    vk::Framebuffer target;
    vk::DescriptorSet lights;
    vk::Pipeline opaque,terrain,prism,prismDepth,character,outline;
    std::span<const vk::DescriptorSet> materials;
    vk::Buffer trains,ground;
    vk::DeviceSize terrainIndices;
    bool indexed;
    std::span<const RouteBinding> routes;
};
void recordDepth(vk::CommandBuffer command,const DepthTargets& targets,const SceneBindings& bindings,
                 const RenderFrame& frame);
struct UiBindings {
    vk::PipelineLayout layout,items;
    vk::Buffer vertices,compass;
    std::array<vk::DescriptorSet,4> textures;
    vk::Pipeline print,panels,chrome,backdrop,inventory;
    vk::RenderPass printPass,inventoryPass;
    vk::Framebuffer paper,itemsTarget;
    vk::Extent2D printExtent;
    // Optional reference-only readback, immediately before final chrome.
    vk::Image captureImage{};
    vk::Buffer captureBase{};
};
struct ResolveBindings {
    vk::PipelineLayout glassLayout,exposureLayout,resolveLayout;
    vk::DescriptorSet blurSet,exposureSet;
    vk::Framebuffer glassTarget,internalTarget,rotorTarget,output;
    vk::RenderPass exposurePass,presentPass;
    vk::Pipeline glass,glassDepth,exposure,exposureDepth,resolve,hubDepth,particles;
};
struct TextureUpload {
    vk::Buffer source;
    vk::Image image;
    vk::Extent2D extent;
    uint32_t first=0,count=1,levels=1,planes=1;
    vk::DeviceSize offset=0;
    uint32_t pixelBytes=4;
};
void recordMipUpload(vk::CommandBuffer upload,vk::Buffer staging,vk::Image image,
                     uint32_t width,uint32_t height,uint32_t levels);
void recordUpload(vk::CommandBuffer command,const TextureUpload& upload);
void recordPrint(vk::CommandBuffer command,const UiBindings& ui,const RenderFrame& frame);
struct Submission {
    vk::Queue queue;
    vk::CommandBuffer command;
    vk::Fence done;
    vk::Semaphore acquired,rail,ready;
    vk::SwapchainKHR chain;
    uint32_t index;
    vk::Result present(double* submitted,double (*clock)()) const;
};
// These references are used only during recording. The owner keeps the
// underlying allocations alive until the submission fence signals.
struct FrameBindings {
    vk::Extent2D extent;
    const SceneBindings& scene;
    const DepthTargets& depth;
    const ResolveBindings& resolve;
    const UiBindings& ui;
    vk::Pipeline cull;
    vk::QueryPool timing;
    bool initializeDepth=false;
    std::optional<TextureUpload> ink,plants;
};
struct SceneHooks {
    std::function<void(uint32_t)> timestamp,checkpoint;
    std::function<void(bool)> measureRail;
};
// Validate before touching the primary command buffer. Leave it open
// for caller-owned output readback, probes and final submission.
void recordFrame(vk::CommandBuffer command,const RenderFrame& frame,const FrameBindings& gpu,
                 const SceneHooks& hooks,const std::function<void()>& depthReadback={});
void recordScene(vk::CommandBuffer command,const SceneBindings& gpu,const RenderFrame& frame,
                 const UiBindings& ui,const SceneHooks& hooks);
void recordResolve(vk::CommandBuffer command,const SceneBindings& scene,const ResolveBindings& gpu,
                   const UiBindings& ui,const RenderFrame& frame,vk::QueryPool timing);
}
