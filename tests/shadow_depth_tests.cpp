// Compare the backend's retained and forced depth paths without a window.
// Both run the production scene and canopy shaders on the same inputs.
#include "render/pipeline/vulkan.hpp"
#include "render/pipeline/uniforms.hpp"
#include "render/shadow_probe.hpp"
#include "render/sun_shadows.hpp"
#include <filesystem>
#include <fstream>
#include <iostream>

using namespace SimulatorSandbox;
using namespace SimulatorSandbox::render;
namespace {
using Stage=vk::PipelineStageFlagBits;
using Access=vk::AccessFlagBits;
using Layout=vk::ImageLayout;
using Memory=vk::MemoryPropertyFlagBits;
using Usage=vk::BufferUsageFlagBits;
using Image=vk::ImageUsageFlagBits;
constexpr auto depth=vk::ImageAspectFlagBits::eDepth;
constexpr auto d32=vk::Format::eD32Sfloat;
constexpr auto sample=vk::SampleCountFlagBits::e1;
constexpr auto vertex=vk::ShaderStageFlagBits::eVertex,fragment=vk::ShaderStageFlagBits::eFragment;
constexpr auto tests=Stage::eEarlyFragmentTests|Stage::eLateFragmentTests;
constexpr auto writes=Access::eDepthStencilAttachmentWrite;
constexpr uint32_t scale=8;
constexpr uint32_t width=sun_shadow::atlasWidth/scale,height=sun_shadow::atlasHeight/scale;
struct Allocation {
    vk::UniqueDeviceMemory memory;
    vk::UniqueBuffer buffer;
    vk::UniqueImage image;
    vk::UniqueImageView view;
};
struct Atlas {
    Allocation shared,fleet;
    vk::UniqueFramebuffer target;
    std::array<vk::UniqueFramebuffer,1> layers;
};
void require(bool ok,const std::string& reason) {
    if(!ok) throw std::runtime_error(reason);
}

void exercise(vk::PhysicalDevice adapter,uint32_t family,const std::filesystem::path& dir,
              ShadowProbe& probe,uint64_t generation) {
    const float priority=1;
    const vk::DeviceQueueCreateInfo info({},family,1,&priority);
    auto device=adapter.createDeviceUnique(vk::DeviceCreateInfo({},1,&info));
    const auto queue=device->getQueue(family,0);
    const auto properties=adapter.getMemoryProperties();
    auto pool=device->createCommandPoolUnique({vk::CommandPoolCreateFlagBits::eResetCommandBuffer,family});
    const auto cmd=device->allocateCommandBuffers({*pool,vk::CommandBufferLevel::ePrimary,1}).front();
    const auto submit=[&] {
        cmd.end();
        queue.submit(vk::SubmitInfo(0,nullptr,nullptr,1,&cmd));
        queue.waitIdle();
    };
    const auto allocate=[&](vk::MemoryRequirements req,vk::MemoryPropertyFlags flags) {
        for(uint32_t i=0;i<properties.memoryTypeCount;++i)
            if((req.memoryTypeBits&(1u<<i)) && (properties.memoryTypes[i].propertyFlags&flags)==flags)
                return device->allocateMemoryUnique({req.size,i});
        throw std::runtime_error("No compatible Vulkan test memory");
    };
    const auto upload=[&](const Allocation& a,const void* bytes,size_t size) {
        std::memcpy(device->mapMemory(*a.memory,0,size),bytes,size);
        device->unmapMemory(*a.memory);
    };
    const auto buffer=[&](size_t size,vk::BufferUsageFlags usage,const void* data=nullptr) {
        Allocation a;
        a.buffer=device->createBufferUnique({{},size,usage});
        a.memory=allocate(device->getBufferMemoryRequirements(*a.buffer),Memory::eHostVisible|Memory::eHostCoherent);
        device->bindBufferMemory(*a.buffer,*a.memory,0);
        if(data) upload(a,data,size);
        return a;
    };
    const auto image=[&](uint32_t w,uint32_t h,bool alpha=false) {
        Allocation a;
        const auto format=alpha ? vk::Format::eR8G8B8A8Unorm : d32;
        const auto usage=alpha ? Image::eSampled|Image::eTransferDst :
                                 Image::eDepthStencilAttachment|Image::eTransferSrc|Image::eSampled;
        a.image=device->createImageUnique({{},vk::ImageType::e2D,format,{w,h,1},1,1,sample,vk::ImageTiling::eOptimal,usage});
        a.memory=allocate(device->getImageMemoryRequirements(*a.image),Memory::eDeviceLocal);
        device->bindImageMemory(*a.image,*a.memory,0);
        const auto type=alpha ? vk::ImageViewType::e2DArray : vk::ImageViewType::e2D;
        a.view=device->createImageViewUnique({{},*a.image,type,format,{},{alpha?vk::ImageAspectFlagBits::eColor:depth,0,1,0,1}});
        return a;
    };
    const auto makePass=[&](bool preserve) {
        const auto readable=Layout::eDepthStencilReadOnlyOptimal;
        const vk::AttachmentDescription desc({},d32,sample,preserve?vk::AttachmentLoadOp::eLoad:vk::AttachmentLoadOp::eClear,
            vk::AttachmentStoreOp::eStore,vk::AttachmentLoadOp::eDontCare,vk::AttachmentStoreOp::eDontCare,
            preserve?readable:Layout::eUndefined,readable);
        const vk::AttachmentReference attachment(0,Layout::eDepthStencilAttachmentOptimal);
        const vk::SubpassDescription subpass({},vk::PipelineBindPoint::eGraphics,0,nullptr,0,nullptr,nullptr,&attachment);
        const std::array deps{
            vk::SubpassDependency(VK_SUBPASS_EXTERNAL,0,Stage::eTransfer,tests,Access::eTransferRead,
                                  writes|Access::eDepthStencilAttachmentRead),
            vk::SubpassDependency(0,VK_SUBPASS_EXTERNAL,tests,Stage::eTransfer,writes,Access::eTransferRead)};
        return device->createRenderPassUnique({{},1,&desc,1,&subpass,2,deps.data()});
    };
    auto clear=makePass(false),load=makePass(true);
    const auto makeAtlas=[&] {
        Atlas a;
        a.shared=image(width,height);
        a.fleet=image(Rig::side,Rig::side);
        a.target=device->createFramebufferUnique({{},*clear,1,&*a.shared.view,width,height,1});
        a.layers[0]=device->createFramebufferUnique({{},*clear,1,&*a.fleet.view,Rig::side,Rig::side,1});
        return a;
    };
    auto cache=makeAtlas(),control=makeAtlas();

    // A one-texel leaf mask lets the test change material coverage independently
    // of vertex motion. Both passes sample it through plant_shadow.frag.
    auto mask=image(1,1,true);
    auto staging=buffer(4,Usage::eTransferSrc);
    auto sampler=device->createSamplerUnique(vk::SamplerCreateInfo{});
    const auto setMask=[&](uint32_t rgba) {
        upload(staging,&rgba,4);
        cmd.reset();
        cmd.begin(vk::CommandBufferBeginInfo{});
        recordUpload(cmd,{*staging.buffer,*mask.image,{1,1}});
        submit();
    };
    setMask(UINT32_MAX);
    constexpr auto ubo=vk::DescriptorType::eUniformBuffer,texture=vk::DescriptorType::eCombinedImageSampler;
    const std::array bindings{vk::DescriptorSetLayoutBinding(0,ubo,1,vertex),
                              vk::DescriptorSetLayoutBinding(3,texture,1,fragment)};
    auto sets=device->createDescriptorSetLayoutUnique({{},bindings});
    const std::array sizes{vk::DescriptorPoolSize(ubo,1),vk::DescriptorPoolSize(texture,1)};
    auto descriptors=device->createDescriptorPoolUnique({{},1,sizes});
    const auto set=device->allocateDescriptorSets({*descriptors,1,&*sets}).front();
    const vk::PushConstantRange range(vertex|fragment,0,sizeof(CameraPush));
    auto layout=device->createPipelineLayoutUnique({{},1,&*sets,1,&range});
    auto uniform=buffer(sizeof(LightingUniform),Usage::eUniformBuffer);
    const vk::DescriptorBufferInfo uniforms(*uniform.buffer,0,sizeof(LightingUniform));
    const vk::DescriptorImageInfo leaf(*sampler,*mask.view,Layout::eShaderReadOnlyOptimal);
    const std::array updates{vk::WriteDescriptorSet(set,0,0,1,ubo,nullptr,&uniforms),
                             vk::WriteDescriptorSet(set,3,0,1,texture,&leaf)};
    device->updateDescriptorSets(updates,{});

    const auto shader=[&](const char* file) {
        std::ifstream input(dir/file,std::ios::binary|std::ios::ate);
        const auto bytes=input.tellg();
        require(bytes>0 && bytes%4==0,"Missing shader "+std::string(file));
        std::vector<uint32_t> code(size_t(bytes)/4);
        input.seekg(0);
        require(bool(input.read(reinterpret_cast<char*>(code.data()),bytes)),"Truncated shader");
        return device->createShaderModuleUnique({{},size_t(bytes),code.data()});
    };
    auto mesh=shader("scene.vert.spv"),canopy=shader("scenery.vert.spv"),coverage=shader("plant_shadow.frag.spv");
    const auto pipeline=[&](bool leaves) {
        const uint32_t mode=5;
        const vk::SpecializationMapEntry entry(0,0,sizeof(mode));
        const vk::SpecializationInfo spec(1,&entry,sizeof(mode),&mode);
        const std::array stages{
            vk::PipelineShaderStageCreateInfo({},vertex,leaves?*canopy:*mesh,"main",leaves?&spec:nullptr),
            vk::PipelineShaderStageCreateInfo({},fragment,*coverage,"main")};
        constexpr auto perVertex=vk::VertexInputRate::eVertex;
        const std::array streams{
            vk::VertexInputBindingDescription(0,sizeof(SceneVertex),leaves?vk::VertexInputRate::eInstance:perVertex),
            vk::VertexInputBindingDescription(1,sizeof(Instance),perVertex)};
        constexpr auto xyz=vk::Format::eR32G32B32Sfloat,xyzw=vk::Format::eR32G32B32A32Sfloat;
        using Attribute=vk::VertexInputAttributeDescription;
        const std::array attrs{Attribute(0,0,xyz,0),Attribute(1,0,xyz,offsetof(SceneVertex,normal)),
            Attribute(2,0,xyzw,offsetof(SceneVertex,material)),
            leaves ? Attribute(3,1,xyzw,0) : Attribute(3,0,vk::Format::eR32Uint,offsetof(SceneVertex,part)),
            Attribute(4,1,xyzw,offsetof(Instance,sizeTint))};
        const vk::PipelineVertexInputStateCreateInfo inputs({},leaves?2u:1u,streams.data(),leaves?5u:4u,attrs.data());
        const vk::PipelineInputAssemblyStateCreateInfo assembly({},vk::PrimitiveTopology::eTriangleList);
        const vk::PipelineViewportStateCreateInfo view({},1,nullptr,1,nullptr);
        vk::PipelineRasterizationStateCreateInfo raster;
        raster.lineWidth=1;
        const vk::PipelineMultisampleStateCreateInfo samples({},sample);
        const vk::PipelineDepthStencilStateCreateInfo z({},true,true,vk::CompareOp::eLess);
        const vk::PipelineColorBlendStateCreateInfo blend;
        const std::array dynamicStates{vk::DynamicState::eViewport,vk::DynamicState::eScissor};
        const vk::PipelineDynamicStateCreateInfo dynamic({},dynamicStates);
        return device->createGraphicsPipelineUnique({},vk::GraphicsPipelineCreateInfo({},leaves?2u:1u,
            stages.data(),&inputs,&assembly,nullptr,&view,&raster,&samples,&z,&blend,&dynamic,*layout,*clear)).value;
    };
    auto solid=pipeline(false),plant=pipeline(true);

    std::array<SceneVertex,6> triangles{};
    triangles[0].position={-.9f,-.5f,.5f};
    triangles[1].position={-.4f,-.5f,.5f};
    triangles[2].position={-.6f,.2f,.5f};
    triangles[3].position={-.1f,-.6f,.25f};
    triangles[4].position={.5f,-.6f,.25f};
    triangles[5].position={.2f,.4f,.25f};
    const SceneVertex blade{{0,0,.4f},{0,.6f,0},{.18f,0,0,1}};
    std::array<Instance,4> tree{};
    tree.fill({{.5f,-.35f,0,0},{0,1,1,0}});
    const uint32_t indices[]{0,1,2,2,3,0};
    auto vertices=buffer(sizeof(triangles),Usage::eVertexBuffer);
    auto blades=buffer(sizeof(blade),Usage::eVertexBuffer,&blade);
    auto instances=buffer(sizeof(tree),Usage::eVertexBuffer,tree.data());
    auto corners=buffer(sizeof(indices),Usage::eIndexBuffer,indices);
    SceneBindings gpu{};
    gpu.common.pipeline=*solid;
    gpu.common.layout=*layout;
    gpu.common.vertices=*vertices.buffer;
    gpu.lights=set;
    gpu.scenery.models=*vertices.buffer;
    gpu.scenery.indices=*corners.buffer;
    gpu.scenery.blades=*blades.buffer;
    gpu.scenery.instances=*instances.buffer;
    gpu.scenery.canopyDepth=*plant;

    RenderFrame frame{};
    frame.device=generation;
    auto& env=frame.environment;
    env.skyColor.w=1;
    env.plants[0].w=env.plants[34].w=env.plants[66].w=1;
    auto& g=frame.geometry;
    std::vector<Rig> rigs(2),direct;
    for(uint32_t i=0;i<2;++i) {
        auto& rig=rigs[i];
        rig.id=i+1;
        rig.lantern=true;
        rig.count=6;
        for(auto& beam:rig.faces) beam.reach=8;
    }
    const ShadowBudget budget{1,12,12*256*256,ShadowBudget::layerBytes};
    require(schedule(rigs,direct,budget).faces==12,"Expected paired lanterns");
    bool extra=false;
    float wind=0,shift=0;
    const auto plan=[&] {
        auto& p=g.depth;
        p.reset(width,height,1);
        CameraPush camera{MatrixToFloatV(MatrixIdentity()),{0,0,0,-1},{8,0,wind,1}};
        p.begin(camera,{0,0,float(width),0},-1,-1);
        p.add(0,3);
        // Keep changing cascade payloads independent of the workshop lamp.
        for(int i=0;i<3;++i) {
            const auto level=sun_shadow::levels(1)[i];
            camera.viewProjection.v[12]=frame.id%2 ? .2f : .0f;
            p.begin(camera,{float(level.x/scale),float(width),float(level.side/scale),0},-1,i+1);
            p.add(0,3);
        }
        for(const auto& rig:rigs) for(unsigned j=0;j<rig.count;++j) {
            camera.viewProjection.v[12]=(rig.id==1 ? shift : .15f)+j*.02f;
            p.begin(camera,rig.faces[j].shadowTile,0,0);
            p.add(0,3);
            if(extra && rig.id==1 && !j) p.add(3,3);
        }
        require(p.valid(1),"Invalid test atlas layout");
    };
    constexpr size_t local=width*width+12*256*256;
    constexpr size_t capacity=local+width*(height-width);
    auto readback=buffer(capacity*sizeof(float),Usage::eTransferDst);
    const auto draw=[&](const Atlas& a) {
        cmd.reset();
        cmd.begin(vk::CommandBufferBeginInfo{});
        recordDepth(cmd,{*clear,*a.target,*a.fleet.image,a.layers,*load},gpu,frame);
        size_t used=0;
        // The probe stores local faces in submission order, followed here
        // by the three independently refreshed cascade rectangles.
        std::vector<vk::BufferImageCopy> shared,fleet;
        for(bool directional:{false,true}) for(const auto& view:g.depth.views) {
            if((view.scenery>0)!=directional) continue;
            const auto t=view.tile;
            const auto side=uint32_t(t.z);
            (view.layer<0 ? shared : fleet).push_back({used*4,0,0,{depth,0,0,1},
                                                        {int32_t(t.x),int32_t(t.y),0},{side,side,1}});
            used+=side*side;
        }
        require(used<=capacity && probe.texels==local,"Incorrect depth readback size");
        const auto copy=[&](vk::Image source,const auto& regions) {
            const vk::ImageSubresourceRange subresource(depth,0,1,0,1);
            const vk::ImageMemoryBarrier read(writes,Access::eTransferRead,Layout::eDepthStencilReadOnlyOptimal,
                Layout::eTransferSrcOptimal,VK_QUEUE_FAMILY_IGNORED,VK_QUEUE_FAMILY_IGNORED,source,subresource);
            cmd.pipelineBarrier(tests,Stage::eTransfer,{},{},{},read);
            cmd.copyImageToBuffer(source,Layout::eTransferSrcOptimal,*readback.buffer,regions);
            const vk::ImageMemoryBarrier restore(Access::eTransferRead,Access::eDepthStencilAttachmentRead|writes,
                Layout::eTransferSrcOptimal,Layout::eDepthStencilReadOnlyOptimal,VK_QUEUE_FAMILY_IGNORED,
                VK_QUEUE_FAMILY_IGNORED,source,subresource);
            cmd.pipelineBarrier(Stage::eTransfer,tests,{},{},{},restore);
        };
        copy(*a.shared.image,shared);
        copy(*a.fleet.image,fleet);
        cmd.pipelineBarrier(Stage::eTransfer,Stage::eHost,{},vk::MemoryBarrier(Access::eTransferWrite,Access::eHostRead),{},{});
        submit();
        std::vector<uint32_t> result(used);
        std::memcpy(result.data(),device->mapMemory(*readback.memory,0,used*4),used*4);
        device->unmapMemory(*readback.memory);
        return result;
    };
    std::vector<uint32_t> prior;
    const auto step=[&](std::string event,uint32_t expectedHits,bool expectChange) {
        ++frame.id;
        plan();
        upload(vertices,triangles.data(),sizeof(triangles));
        const auto lighting=packEnvironment(env);
        upload(uniform,&lighting,sizeof(lighting));
        const auto decisions=probe.track(frame,triangles,rigs,{0,0,0,8},1,1,1);
        require(decisions.unchanged==expectedHits,event+" unexpected hit count "+std::to_string(decisions.unchanged));
        size_t trial=0;
        for(auto& view:g.depth.views) if(view.scenery<=0) view.reuse=probe.trials.at(trial++).unchanged;
        const auto retained=draw(cache);
        for(auto& view:g.depth.views) view.reuse=false;
        const auto forced=draw(control);
        require(retained==forced,event+" depth differs from forced redraw");
        if(!prior.empty()) {
            require((std::memcmp(prior.data(),forced.data(),local*4)!=0)==expectChange,
                    event+" unexpected local depth change");
            require(std::memcmp(prior.data()+local,forced.data()+local,(forced.size()-local)*4)!=0,
                    event+" directional strip did not refresh");
        }
        probe.complete(std::span(retained).first(local));
        prior=forced;
        std::cout<<event<<" retained "<<expectedHits<<"/13, depth identical\n";
    };
    step(generation==1 ? "cold start" : "device recreation",0,false);
    step("warm",13,false);
    if(generation!=1) return;
    extra=true;
    step("caster enters",12,true);
    triangles[5].position.x+=.21f;
    step("pose",12,true);
    extra=false;
    step("caster leaves",12,true);
    shift=.08f;
    step("one lantern moves",7,true);
    g.scene.crowns[2].push_back({0,0,1,1});
    step("foliage enters",1,true);
    wind=1.5f;
    step("wind",1,true);
    env.impacts[0]={.5f,-.35f,1,0};
    env.impactAge[0]=.12f;
    step("impact",1,true);
    env.impactAge[0]=.28f;
    step("impact decay",1,true);
    env.plants[0].w=0;
    step("seasonal leaf drop",1,true);
    env.plants[0].w=1;
    step("leaf return",1,true);
    setMask(0);
    ++probe.alpha;
    step("cutout material",1,true);
    step("unchanged cutout",13,false);
    ++frame.origin;
    step("world rebase",0,false);
    rigs[0].id=3;
    step("slot reassignment",7,true);
    {
        auto replacement=makeAtlas();
        std::swap(cache.fleet,replacement.fleet);
        std::swap(cache.layers,replacement.layers);
    }
    ++probe.storage;
    step("new fleet storage generation",1,false);
    // End with exactly the next device's initial scene, so only device
    // identity prevents a false hit when the Vulkan resources are recreated.
    rigs[0].id=1;
    g.scene.crowns[2].clear();
    shift=0;
    frame.origin=0;
    step("reset scene",0,true);
}
}

int main(int argc,char** argv) try {
    if(argc!=2) throw std::invalid_argument("Expected the production SPIR-V directory");
    const auto instance=vk::createInstanceUnique(vk::InstanceCreateInfo{});
    bool ran=false;
    for(auto gpu:instance->enumeratePhysicalDevices()) {
        const auto families=gpu.getQueueFamilyProperties();
        uint32_t family=0;
        while(family<families.size() && !(families[family].queueFlags&vk::QueueFlagBits::eGraphics)) ++family;
        if(family==families.size() || !(gpu.getFormatProperties(d32).optimalTilingFeatures&
                                       vk::FormatFeatureFlagBits::eDepthStencilAttachment)) continue;
        std::cout<<gpu.getProperties().deviceName.data()<<'\n';
        ShadowProbe probe;
        probe.storage=1;
        exercise(gpu,family,argv[1],probe,1);
        exercise(gpu,family,argv[1],probe,2);
        ran=true;
    }
    return ran ? 0 : 77;
} catch(const std::exception& e) {
    std::cerr<<e.what()<<'\n';
    return 1;
}
