#include "capture.hpp"
#include "vulkan.hpp"
#include <algorithm>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iostream>

namespace SimulatorSandbox::render {
namespace {
struct Allocation {
    vk::UniqueDeviceMemory memory;
    vk::UniqueBuffer buffer;
    vk::UniqueImage image;
    vk::UniqueImageView view;
};
vk::UniqueShaderModule shader(vk::Device device,const std::filesystem::path& path) {
    std::ifstream in(path,std::ios::binary|std::ios::ate);
    const auto bytes=in.tellg();
    if(bytes<=0 || bytes>16*1024*1024 || bytes%4) throw std::runtime_error("Invalid shader "+path.string());
    std::vector<uint32_t> code(size_t(bytes)/4);
    in.seekg(0);
    if(!in.read(reinterpret_cast<char*>(code.data()),bytes)) throw std::runtime_error("Truncated shader");
    return device.createShaderModuleUnique({{},size_t(bytes),code.data()});
}
}

void replayImage(const PanelCapture& c,const GlobeCapture* globe,const char* shaders,const char* reference,uint32_t adapter) {
    if(globe) globe->validate();
    else c.validate();
    const auto instance=vk::createInstanceUnique(vk::InstanceCreateInfo{});
    const auto adapters=instance->enumeratePhysicalDevices();
    if(adapter==UINT32_MAX) {
        adapter=0;
        if(globe) {
            const auto match=std::find_if(adapters.begin(),adapters.end(),[&](vk::PhysicalDevice candidate) {
                const auto props=candidate.getProperties();
                return props.vendorID==globe->vendorId && props.deviceID==globe->deviceId;
            });
            if(match!=adapters.end()) adapter=uint32_t(match-adapters.begin());
        }
    }
    const auto gpu=adapters.at(adapter);
    const auto properties=gpu.getProperties();
    std::cout<<"Replay GPU "<<adapter<<" "<<properties.deviceName.data()<<" driver "<<properties.driverVersion<<'\n';
    const auto families=gpu.getQueueFamilyProperties();
    uint32_t family=0;
    while(family<families.size() && !(families[family].queueFlags&vk::QueueFlagBits::eGraphics)) ++family;
    if(family==families.size()) throw std::runtime_error("No graphics queue");
    const float priority=1;
    const vk::DeviceQueueCreateInfo info({},family,1,&priority);
    auto device=gpu.createDeviceUnique(vk::DeviceCreateInfo({},1,&info));
    const auto queue=device->getQueue(family,0);
    const auto props=gpu.getMemoryProperties();
    using Memory=vk::MemoryPropertyFlagBits;
    const auto allocate=[&](vk::MemoryRequirements req,vk::MemoryPropertyFlags flags) {
        for(uint32_t i=0;i<props.memoryTypeCount;++i)
            if((req.memoryTypeBits&(1u<<i)) && (props.memoryTypes[i].propertyFlags&flags)==flags)
                return device->allocateMemoryUnique({req.size,i});
        throw std::runtime_error("Unsupported replay memory type");
    };
    using Buffer=vk::BufferUsageFlagBits;
    const auto buffer=[&](size_t size,vk::BufferUsageFlags usage,const void* source=nullptr) {
        Allocation a;
        a.buffer=device->createBufferUnique({{},size,usage});
        a.memory=allocate(device->getBufferMemoryRequirements(*a.buffer),Memory::eHostVisible|Memory::eHostCoherent);
        device->bindBufferMemory(*a.buffer,*a.memory,0);
        if(source) {
            std::memcpy(device->mapMemory(*a.memory,0,size),source,size);
            device->unmapMemory(*a.memory);
        }
        return a;
    };
    using Image=vk::ImageUsageFlagBits;
    constexpr auto color=vk::ImageAspectFlagBits::eColor;
    constexpr auto depth=vk::ImageAspectFlagBits::eDepth;
    const auto image=[&](vk::Format format,uint32_t w,uint32_t h,vk::ImageUsageFlags use,uint32_t levels=1) {
        const auto aspect=format==vk::Format::eD32Sfloat ? depth : color;
        Allocation a;
        a.image=device->createImageUnique({{},vk::ImageType::e2D,format,{w,h,1},levels,1,vk::SampleCountFlagBits::e1,
                                          vk::ImageTiling::eOptimal,use|Image::eTransferDst|Image::eSampled});
        a.memory=allocate(device->getImageMemoryRequirements(*a.image),Memory::eDeviceLocal);
        device->bindImageMemory(*a.image,*a.memory,0);
        a.view=device->createImageViewUnique({{},*a.image,vk::ImageViewType::e2D,format,{},{aspect,0,levels,0,1}});
        return a;
    };
    constexpr auto format=vk::Format::eB8G8R8A8Srgb;
    const vk::Extent2D extent(c.width,c.height);
    auto mesh=buffer(c.geometry.size()*sizeof(PanelVertex),Buffer::eVertexBuffer,c.geometry.data());
    auto plateBytes=buffer(c.pixels.size(),Buffer::eTransferSrc,c.pixels.data());
    const size_t bytes=size_t(c.width)*c.height*4;
    auto output=buffer(bytes,Buffer::eTransferDst);
    auto plate=image(vk::Format::eR8G8B8A8Srgb,c.plateWidth,c.plateHeight,Image::eSampled);
    auto target=image(format,c.width,c.height,Image::eColorAttachment|Image::eTransferSrc);

    // The v1 material supports one blend/sampler combination. Validation
    // rejects any other state before creating the Vulkan device.
    auto sampler=device->createSamplerUnique({{},vk::Filter::eLinear,vk::Filter::eLinear,
        vk::SamplerMipmapMode::eLinear,vk::SamplerAddressMode::eRepeat,vk::SamplerAddressMode::eRepeat,
        vk::SamplerAddressMode::eRepeat,0,false,1,false,vk::CompareOp::eAlways,0,VK_LOD_CLAMP_NONE});
    constexpr auto sampled=vk::DescriptorType::eCombinedImageSampler;
    constexpr auto fragment=vk::ShaderStageFlagBits::eFragment,vertex=vk::ShaderStageFlagBits::eVertex;
    const vk::DescriptorSetLayoutBinding texture(0,sampled,1,fragment);
    auto descriptors=device->createDescriptorSetLayoutUnique({{},1,&texture});
    const vk::DescriptorPoolSize size(sampled,1);
    auto pool=device->createDescriptorPoolUnique({{},1,1,&size});
    const auto set=device->allocateDescriptorSets({*pool,1,&*descriptors}).front();
    using Layout=vk::ImageLayout;
    const vk::DescriptorImageInfo sampledPlate(*sampler,*plate.view,Layout::eShaderReadOnlyOptimal);
    device->updateDescriptorSets(vk::WriteDescriptorSet(set,0,0,1,sampled,&sampledPlate),{});
    const vk::PushConstantRange matrix(vertex,0,sizeof(float16));
    auto layout=device->createPipelineLayoutUnique({{},1,&*descriptors,1,&matrix});

    using Stage=vk::PipelineStageFlagBits;
    using Access=vk::AccessFlagBits;
    const vk::AttachmentDescription attachment({},format,vk::SampleCountFlagBits::e1,
        globe ? vk::AttachmentLoadOp::eDontCare : vk::AttachmentLoadOp::eLoad,vk::AttachmentStoreOp::eStore,vk::AttachmentLoadOp::eDontCare,
        vk::AttachmentStoreOp::eDontCare,globe ? Layout::eUndefined : Layout::eShaderReadOnlyOptimal,Layout::eTransferSrcOptimal);
    const vk::AttachmentReference ref(0,Layout::eColorAttachmentOptimal);
    const vk::SubpassDescription subpass({},vk::PipelineBindPoint::eGraphics,0,nullptr,1,&ref);
    std::vector<vk::SubpassDependency> deps{
        vk::SubpassDependency(VK_SUBPASS_EXTERNAL,0,Stage::eTransfer|Stage::eFragmentShader,Stage::eColorAttachmentOutput,
                              Access::eTransferWrite|Access::eShaderRead,Access::eColorAttachmentRead|Access::eColorAttachmentWrite),
        vk::SubpassDependency(globe ? 1u : 0u,VK_SUBPASS_EXTERNAL,Stage::eColorAttachmentOutput,Stage::eTransfer,
                              Access::eColorAttachmentWrite,Access::eTransferRead)};
    if(globe) deps.emplace_back(0,1,Stage::eColorAttachmentOutput,Stage::eColorAttachmentOutput,
                               Access::eColorAttachmentWrite,Access::eColorAttachmentRead|Access::eColorAttachmentWrite);
    const std::array subpasses{subpass,subpass};
    auto pass=device->createRenderPassUnique({{},1,&attachment,globe ? 2u : 1u,subpasses.data(),uint32_t(deps.size()),deps.data()});
    auto framebuffer=device->createFramebufferUnique({{},*pass,1,&*target.view,c.width,c.height,1});

    const std::filesystem::path dir(shaders);
    auto vs=shader(*device,dir/"workshop_ui.vert.spv"),fs=shader(*device,dir/"workshop_ui.frag.spv");
    const std::array stages{vk::PipelineShaderStageCreateInfo({},vertex,*vs,"main"),
                            vk::PipelineShaderStageCreateInfo({},fragment,*fs,"main")};
    const vk::VertexInputBindingDescription binding(0,sizeof(PanelVertex),vk::VertexInputRate::eVertex);
    const std::array attrs{vk::VertexInputAttributeDescription(0,0,vk::Format::eR32G32B32Sfloat,0),
                           vk::VertexInputAttributeDescription(1,0,vk::Format::eR8G8B8A8Unorm,offsetof(PanelVertex,paint))};
    const vk::PipelineVertexInputStateCreateInfo inputs({},1,&binding,2,attrs.data());
    const vk::PipelineInputAssemblyStateCreateInfo assembly({},vk::PrimitiveTopology::eTriangleList);
    const vk::Viewport viewport(0,0,float(c.width),float(c.height),0,1);
    const vk::Rect2D rect({},extent);
    const vk::PipelineViewportStateCreateInfo view({},1,&viewport,1,&rect);
    vk::PipelineRasterizationStateCreateInfo raster;
    raster.lineWidth=1;
    const vk::PipelineMultisampleStateCreateInfo samples({},vk::SampleCountFlagBits::e1);
    using Factor=vk::BlendFactor;
    using Channel=vk::ColorComponentFlagBits;
    const vk::PipelineColorBlendAttachmentState blend(true,Factor::eOne,Factor::eOneMinusSrcAlpha,vk::BlendOp::eAdd,
        Factor::eOne,Factor::eOneMinusSrcAlpha,vk::BlendOp::eAdd,Channel::eR|Channel::eG|Channel::eB|Channel::eA);
    const vk::PipelineColorBlendStateCreateInfo colors({},false,vk::LogicOp::eCopy,1,&blend);
    auto pipeline=device->createGraphicsPipelineUnique({},vk::GraphicsPipelineCreateInfo({},stages,&inputs,&assembly,
        nullptr,&view,&raster,&samples,nullptr,&colors,nullptr,*layout,*pass,globe ? 1u : 0u)).value;

    auto commands=device->createCommandPoolUnique({vk::CommandPoolCreateFlagBits::eResetCommandBuffer,family});
    const auto cmd=device->allocateCommandBuffers({*commands,vk::CommandBufferLevel::ePrimary,1}).front();
    UiBindings ui{};
    ui.layout=*layout;
    ui.vertices=*mesh.buffer;
    ui.textures[0]=set;
    ui.chrome=*pipeline;
    RenderFrame frame{};
    frame.width=c.width;
    frame.height=c.height;
    frame.id=c.frame;
    frame.device=c.device;
    frame.origin=c.origin;
    if(globe) frame.overlays.resize(2); // empty print and inventory backdrop
    frame.overlays.push_back({c.plate,{0,0,float(c.width),float(c.height)},c.vertices.first,c.vertices.count,c.projection});
    cmd.begin(vk::CommandBufferBeginInfo{});
    recordUpload(cmd,{*plateBytes.buffer,*plate.image,{c.plateWidth,c.plateHeight}});
    const auto submit=[&] {
        cmd.end();
        queue.submit(vk::SubmitInfo(0,nullptr,nullptr,1,&cmd));
        queue.waitIdle();
    };
    const auto readback=[&] {
        cmd.copyImageToBuffer(*target.image,Layout::eTransferSrcOptimal,*output.buffer,
            vk::BufferImageCopy(0,0,0,{color,0,0,1},{0,0,0},{c.width,c.height,1}));
        const vk::MemoryBarrier host(Access::eTransferWrite,Access::eHostRead);
        cmd.pipelineBarrier(Stage::eTransfer,Stage::eHost,{},host,{},{});
        submit();
    };
    if(globe) {
        const auto uploadSky=[&](const SkyImage& s) {
            auto staging=buffer(s.pixels.size(),Buffer::eTransferSrc,s.pixels.data());
            auto sky=image(vk::Format::eR8G8B8A8Srgb,s.width,s.height,Image::eTransferSrc,s.levels);
            recordMipUpload(cmd,*staging.buffer,*sky.image,s.width,s.height,s.levels);
            return std::pair(std::move(staging),std::move(sky));
        };
        auto [starBytes,stars]=uploadSky(globe->stars);
        auto [moonBytes,moon]=uploadSky(globe->moon);
        submit();

        // The globe has no casters. Its depth pass still clears the shared
        // atlas, and the scene pass clears reversed Z before resolve.
        constexpr auto z=vk::Format::eD32Sfloat;
        constexpr auto hdr=vk::Format::eR16G16B16A16Sfloat;
        auto shadow=image(z,1,1,Image::eDepthStencilAttachment);
        auto arrayView=device->createImageViewUnique({{},*shadow.image,vk::ImageViewType::e2DArray,z,{},{depth,0,1,0,1}});
        auto sceneColor=image(hdr,c.width,c.height,Image::eColorAttachment);
        auto sceneDepth=image(z,c.width,c.height,Image::eDepthStencilAttachment);
        const auto clearPass=[&](bool withColor) {
            const auto attachmentFor=[](vk::Format f,Layout finalLayout) {
                return vk::AttachmentDescription({},f,vk::SampleCountFlagBits::e1,vk::AttachmentLoadOp::eClear,
                    vk::AttachmentStoreOp::eStore,vk::AttachmentLoadOp::eDontCare,vk::AttachmentStoreOp::eDontCare,
                    Layout::eUndefined,finalLayout);
            };
            const std::array attachments{attachmentFor(hdr,Layout::eShaderReadOnlyOptimal),
                                         attachmentFor(z,Layout::eDepthStencilReadOnlyOptimal)};
            const vk::AttachmentReference zRef(withColor ? 1u : 0u,Layout::eDepthStencilAttachmentOptimal);
            const vk::SubpassDescription clear({},vk::PipelineBindPoint::eGraphics,0,nullptr,withColor ? 1u : 0u,
                                               &ref,nullptr,&zRef);
            const vk::SubpassDependency visible(0,VK_SUBPASS_EXTERNAL,
                Stage::eColorAttachmentOutput|Stage::eEarlyFragmentTests|Stage::eLateFragmentTests,Stage::eFragmentShader,
                Access::eColorAttachmentWrite|Access::eDepthStencilAttachmentWrite,Access::eShaderRead);
            return device->createRenderPassUnique({{},withColor ? 2u : 1u,&attachments[withColor ? 0 : 1],1,&clear,1,&visible});
        };
        auto shadowPass=clearPass(false),scenePass=clearPass(true);
        const std::array views{*sceneColor.view,*sceneDepth.view};
        auto shadowTarget=device->createFramebufferUnique({{},*shadowPass,1,&*shadow.view,1,1,1});
        auto sceneTarget=device->createFramebufferUnique({{},*scenePass,2,views.data(),c.width,c.height,1});

        // Bind the production motion_blur.frag interface. Unused exposures
        // alias scene colour. No local lights, rig data or masks are read.
        auto lighting=buffer(globe->lighting.size(),Buffer::eUniformBuffer,globe->lighting.data());
        auto map=buffer(globe->atlas.size()*4,Buffer::eStorageBuffer,globe->atlas.data());
        constexpr auto storage=vk::DescriptorType::eStorageBuffer,uniform=vk::DescriptorType::eUniformBuffer;
        using Binding=vk::DescriptorSetLayoutBinding;
        std::vector<Binding> textures,lights;
        for(uint32_t i=0;i<5;++i) textures.emplace_back(i,sampled,1,fragment);
        lights.emplace_back(0,uniform,1,fragment);
        for(uint32_t i:{1,4,5,6,8}) lights.emplace_back(i,sampled,1,fragment);
        for(uint32_t i:{2,7,9,10}) lights.emplace_back(i,storage,1,fragment);
        auto texturesLayout=device->createDescriptorSetLayoutUnique({{},textures});
        auto lightingLayout=device->createDescriptorSetLayoutUnique({{},lights});
        const std::array layouts{*texturesLayout,*lightingLayout};
        const vk::PushConstantRange blur(fragment,0,sizeof(BlurPush));
        auto resolveLayout=device->createPipelineLayoutUnique({{},2,layouts.data(),1,&blur});
        const std::array sizes{vk::DescriptorPoolSize(sampled,10),vk::DescriptorPoolSize(storage,4),
                               vk::DescriptorPoolSize(uniform,1)};
        auto resolvePool=device->createDescriptorPoolUnique({{},2,sizes});
        auto sets=device->allocateDescriptorSets({*resolvePool,layouts});
        vk::SamplerCreateInfo nearest{};
        auto unfiltered=device->createSamplerUnique(nearest);
        nearest.compareEnable=true;
        nearest.compareOp=vk::CompareOp::eLessOrEqual;
        auto compare=device->createSamplerUnique(nearest);
        const auto bindTexture=[&](int index,uint32_t slot,vk::Sampler filter,vk::ImageView resource,Layout state) {
            const vk::DescriptorImageInfo info(filter,resource,state);
            device->updateDescriptorSets(vk::WriteDescriptorSet(sets[index],slot,0,1,sampled,&info),{});
        };
        for(uint32_t i:{0,1,2,4}) bindTexture(0,i,*unfiltered,*sceneColor.view,Layout::eShaderReadOnlyOptimal);
        bindTexture(0,3,*unfiltered,*sceneDepth.view,Layout::eDepthStencilReadOnlyOptimal);
        bindTexture(1,1,*compare,*shadow.view,Layout::eDepthStencilReadOnlyOptimal);
        bindTexture(1,4,*sampler,*stars.view,Layout::eShaderReadOnlyOptimal);
        bindTexture(1,5,*sampler,*moon.view,Layout::eShaderReadOnlyOptimal);
        bindTexture(1,6,*unfiltered,*shadow.view,Layout::eDepthStencilReadOnlyOptimal);
        bindTexture(1,8,*compare,*arrayView,Layout::eDepthStencilReadOnlyOptimal);
        const vk::DescriptorBufferInfo ubo(*lighting.buffer,0,VK_WHOLE_SIZE),atlas(*map.buffer,0,VK_WHOLE_SIZE);
        device->updateDescriptorSets(vk::WriteDescriptorSet(sets[1],0,0,1,uniform,nullptr,&ubo),{});
        for(uint32_t i:{2,7,9,10})
            device->updateDescriptorSets(vk::WriteDescriptorSet(sets[1],i,0,1,storage,nullptr,&atlas),{});

        auto fullscreen=shader(*device,dir/"fullscreen.vert.spv"),resolve=shader(*device,dir/"motion_blur.frag.spv");
        const std::array skyStages{vk::PipelineShaderStageCreateInfo({},vertex,*fullscreen,"main"),
                                   vk::PipelineShaderStageCreateInfo({},fragment,*resolve,"main")};
        const vk::PipelineVertexInputStateCreateInfo empty;
        auto solid=blend;
        solid.blendEnable=false;
        const vk::PipelineColorBlendStateCreateInfo opaque({},false,vk::LogicOp::eCopy,1,&solid);
        auto skyPipeline=device->createGraphicsPipelineUnique({},vk::GraphicsPipelineCreateInfo({},skyStages,&empty,
            &assembly,nullptr,&view,&raster,&samples,nullptr,&opaque,nullptr,*resolveLayout,*pass)).value;

        frame.camera.globe=true;
        frame.camera.clusters.grid=forward_plus::Grid(c.width,c.height,0);
        frame.resolve.blur=globe->blur;
        frame.geometry.depth.reset(1,1,0);
        const DepthTargets shadows{*shadowPass,*shadowTarget,{},{}};
        SceneBindings scene{};
        scene.pass=*scenePass;
        scene.target=*sceneTarget;
        scene.lights=sets[1];
        ResolveBindings effects{};
        effects.resolveLayout=*resolveLayout;
        effects.blurSet=sets[0];
        effects.output=*framebuffer;
        effects.presentPass=*pass;
        effects.resolve=*skyPipeline;
        const auto skip=[](uint32_t){};
        recordFrame(cmd,frame,{extent,scene,shadows,effects,ui,{},{}},{skip,skip,[](bool){}});
        readback();
    } else {
        auto initial=buffer(bytes,Buffer::eTransferSrc,c.base.data());
        ui.print=*pipeline;
        ui.printPass=*pass;
        ui.paper=*framebuffer;
        ui.printExtent=extent;
        recordUpload(cmd,{*initial.buffer,*target.image,extent});
        recordPrint(cmd,ui,frame);
        readback();
    }
    std::vector<uint8_t> result(bytes);
    std::memcpy(result.data(),device->mapMemory(*output.memory,0,result.size()),result.size());
    device->unmapMemory(*output.memory);

    std::ifstream expected(reference,std::ios::binary);
    std::vector<uint8_t> live(result.size());
    if(!expected.read(reinterpret_cast<char*>(live.data()),live.size()) || expected.peek()!=std::char_traits<char>::eof())
        throw std::runtime_error("Missing or incorrectly sized live BGRA reference");
    int delta=0;
    size_t changed=0;
    for(size_t i=0;i<result.size();i+=4) {
        bool modified=false;
        for(size_t j=i;j<i+4;++j) {
            delta=std::max(delta,std::abs(int(result[j])-int(live[j])));
            modified|=result[j]!=(globe ? result[j-i] : c.base[j]);
        }
        changed+=modified;
    }
    std::cout<<(globe ? "Globe frame " : "Interface frame ")<<c.frame<<" vertices="<<c.vertices.count<<(globe ? " nonuniform_pixels=" : " changed_pixels=")<<changed
             <<" max_channel_delta="<<delta<<'\n';
    if(!changed || delta>1) throw std::runtime_error("Replay did not reproduce the live frame");
}
}
