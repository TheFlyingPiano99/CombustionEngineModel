// Standalone Vulkan comparison. Run from the directory containing the SPIR-V files.
#include "packing.hpp"
#include "uniforms.hpp"
#include "probe.hpp"
#include "passes.hpp"
#include "vulkan.hpp"
#include <vulkan/vulkan.hpp>
#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <chrono>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <random>
#include <span>
#include <stdexcept>
#include <string>

namespace {
using namespace SimulatorSandbox;
using namespace forward_plus;
constexpr uint32_t maximum=16384;
constexpr auto colorFormat=vk::Format::eR32G32B32A32Sfloat;
constexpr auto color=vk::ImageAspectFlagBits::eColor;
constexpr auto depth=vk::ImageAspectFlagBits::eDepth;
constexpr auto transfer=vk::ImageLayout::eTransferSrcOptimal;
constexpr vk::Extent2D hdExtent(1920,1080);

struct Buffer {
    vk::UniqueDeviceMemory memory;
    vk::UniqueBuffer handle;
    vk::DescriptorBufferInfo info;
};
struct Image {
    vk::UniqueDeviceMemory memory;
    vk::UniqueImage handle;
    vk::UniqueImageView view;
};

enum class Receiver : uint32_t {profiles,opaque,glass,smoke,character,propeller,water,cloud,seams,denied,sunOnly,moonOnly};
struct Scene {
    const char* name;
    uint32_t count;
    bool shuffled=false, dense=false;
    Receiver receiver=Receiver::profiles;
    vk::Rect2D area(vk::Extent2D extent) const {
        return dense ? vk::Rect2D({int(extent.width/2-16),int(extent.height/2-16)},{32,32}) : vk::Rect2D({},extent);
    }
};
constexpr Scene scenes[]={
    {"empty",0},{"small",64},{"partial",4503},{"sparse",maximum},
    {"shuffled",maximum,true},{"overlap",maximum,false,true}
};

std::vector<Light> sources(Scene scene,const View& view) {
    std::vector<Light> lights(scene.count);
    const auto cols=uint32_t(std::ceil(std::sqrt(scene.count)));
    for(uint32_t i=0;i<scene.count;++i) {
        const auto coord=[&](uint32_t cell,float tangent) {
            return scene.dense ? 0.f : (2*(cell+.5f)/cols-1)*99*tangent;
        };
        // Use the real flame falloff for identical unshadowed point emitters.
        float gain=scene.dense ? 1.f/maximum : .1f;
        lights[i]={{coord(i%cols,view.right.w),coord(i/cols,view.down.w),99,2},
                   {gain,gain*.75f,gain*.5f},Light::flame};
    }
    if(scene.shuffled) {
        std::mt19937 rng(42);
        for(uint32_t i=scene.count;i>1;--i) std::swap(lights[i-1],lights[rng()%i]);
    }
    return lights;
}

vk::UniqueShaderModule shader(vk::Device device,const std::string& name) {
    std::ifstream file(name+".spv",std::ios::binary|std::ios::ate);
    if(!file || file.tellg()<=0 || file.tellg()%4) throw std::runtime_error("Invalid shader "+name);
    std::vector<uint32_t> code(size_t(file.tellg())/4);
    file.seekg(0);
    if(!file.read(reinterpret_cast<char*>(code.data()),code.size()*4))
        throw std::runtime_error("Could not read "+name);
    return device.createShaderModuleUnique({{},code.size()*4,code.data()});
}

// Read back once outside timing. At constant depth every pixel in a tile
// visits the same words. Weight partial tiles by their covered area.
void reportWork(const Scene& scene,const Grid& g,const uint32_t* masks,vk::Rect2D rect) {
    uint64_t fine=0,hits=0;
    uint32_t z=g.columns+g.rows+uint32_t(10*std::log2(101.));
    const auto covered=[](uint32_t tile,uint32_t start,uint32_t length) {
        auto lo=std::max(tile*Grid::tile,start);
        auto hi=std::min((tile+1)*Grid::tile,start+length);
        return hi>lo ? hi-lo : 0u;
    };
    for(uint32_t y=0;y<g.rows;++y) for(uint32_t x=0;x<g.columns;++x) {
        auto weight=covered(x,rect.offset.x,rect.extent.width)*covered(y,rect.offset.y,rect.extent.height);
        if(!weight) continue;
        auto slabData=[&](uint32_t slab){return masks+slab*g.blocks*Grid::words;};
        auto work=probe(g,slabData(x),slabData(g.columns+y),slabData(z));
        uint32_t expectedHits=0,expectedFine=0;
        for(uint32_t b=0;b<g.blocks;++b) {
            auto base=[&](uint32_t slab) {return masks+(slab*g.blocks+b)*Grid::words;};
            auto intersection=[&](uint32_t w) {return base(x)[w]&base(g.columns+y)[w]&base(z)[w];};
            auto words=intersection(0);
            expectedFine+=std::popcount(words);
            // Compare exact candidate sets word by word, including tail bits.
            for(unsigned w=1;w<Grid::words;++w) {
                auto bits=intersection(w);
                const auto first=b*1024+(w-1)*32;
                const auto count=std::min(32u,g.count-std::min(first,g.count));
                const auto valid=count==32 ? ~0u : (1u<<count)-1;
                const auto selected=words&(1u<<(w-1)) ? bits&valid : 0u;
                if(selected!=bits) throw std::runtime_error("Candidate ID mismatch");
                if(scene.count==1025) {
                    const uint32_t expected=first==32 ? 0x80000001u : first==992 ? 0x80000000u :
                                            first==1024 ? 1u : 0u;
                    if(bits!=expected) throw std::runtime_error("Unexpected analytical candidate ID");
                }
                expectedHits+=std::popcount(bits);
            }
        }
        if(work.fine!=expectedFine || work.candidates!=expectedHits)
            throw std::runtime_error("Debug probe disagrees with linear traversal");
        fine+=weight*work.fine;
        hits+=weight*work.candidates;
    }
    const double n=rect.extent.width*rect.extent.height;
    std::cerr<<scene.name<<" intersections/pixel: current="<<(scene.count+31)/32
             <<" summary="<<g.blocks<<" fine="<<fine/n<<" candidates="<<hits/n<<"\n";
}

// Independent sphere/slab test for the fixed +Z benchmark camera. Reconstruct
// every word, including summaries and padded tail bits, from the input lights.
void checkMasks(const View& view,std::span<const Light> lights,const uint32_t* masks) {
    const auto& g=view.grid;
    for(uint32_t slab=0;slab<g.slabs() && g.blocks;++slab) {
        const bool horizontal=slab<g.columns,depthSlice=slab>=g.columns+g.rows;
        const auto i=depthSlice ? slab-g.columns-g.rows : horizontal ? slab : slab-g.columns;
        const auto pixel=horizontal ? view.pixelSize.x : view.pixelSize.y;
        const auto tangent=horizontal ? view.right.w : view.down.w;
        const double lo=depthSlice ? std::exp2(i*.1)-1 : (2*(i*16.-1)*pixel-1)*tangent;
        const double hi=depthSlice ? std::exp2((i+1)*.1)-1 : (2*(i*16.+17)*pixel-1)*tangent;
        const double left=std::hypot(1.,lo),right=std::hypot(1.,hi);
        for(uint32_t b=0;b<g.blocks;++b) {
            std::array<uint32_t,Grid::words> expected{};
            for(uint32_t j=0;j<Grid::blockSize && b*Grid::blockSize+j<lights.size();++j) {
                const auto s=lights[b*Grid::blockSize+j].sphere;
                const double z=s.z-view.eye.z,r=s.w+.025;
                const double p=horizontal ? s.x-view.eye.x : s.y-view.eye.y;
                const bool hit=depthSlice ? z+r>=lo && (i==Grid::slices-1 || z-r<hi)
                                          : p>=z*lo-r*left && p<=z*hi+r*right;
                if(hit) {
                    expected[0]|=1u<<(j/32);
                    expected[1+j/32]|=1u<<(j%32);
                }
            }
            if(!std::equal(expected.begin(),expected.end(),masks+(slab*g.blocks+b)*Grid::words))
                throw std::runtime_error("CPU mask mismatch at slab "+std::to_string(slab)+" block "+std::to_string(b));
        }
    }
}

void benchmark(vk::PhysicalDevice adapter,uint32_t family,uint32_t ticks,int warmup,int pairs,bool verify,
               vk::Extent2D extent,bool rebase=false) {
    const auto width=extent.width,height=extent.height;
    const float priority=1;
    vk::DeviceQueueCreateInfo queueInfo({},family,1,&priority);
    auto device=adapter.createDeviceUnique(vk::DeviceCreateInfo({},1,&queueInfo));
    auto queue=device->getQueue(family,0);
    auto props=adapter.getProperties();
    std::cerr<<props.deviceName.data()<<" driver="<<props.driverVersion<<" timestamp_ns="
             <<props.limits.timestampPeriod<<" warmup="<<warmup<<" pairs="<<pairs<<"\n";
    uint64_t allocated=0,local=0;
    auto allocate=[&](vk::MemoryRequirements req,vk::MemoryPropertyFlags flags) {
        const auto mem=adapter.getMemoryProperties();
        for(uint32_t i=0;i<mem.memoryTypeCount;++i)
            if((req.memoryTypeBits&(1u<<i)) && (mem.memoryTypes[i].propertyFlags&flags)==flags)
            {
                allocated+=req.size;
                if(mem.memoryTypes[i].propertyFlags & vk::MemoryPropertyFlagBits::eDeviceLocal) local+=req.size;
                return device->allocateMemoryUnique({req.size,i});
            }
        throw std::runtime_error("Missing Vulkan memory type");
    };
    auto buffer=[&](size_t size,vk::BufferUsageFlags usage,bool local=false) {
        Buffer b;
        b.handle=device->createBufferUnique({{},size,usage});
        b.memory=allocate(device->getBufferMemoryRequirements(*b.handle),local ? vk::MemoryPropertyFlagBits::eDeviceLocal :
            vk::MemoryPropertyFlagBits::eHostVisible|vk::MemoryPropertyFlagBits::eHostCoherent);
        device->bindBufferMemory(*b.handle,*b.memory,0);
        b.info=vk::DescriptorBufferInfo(*b.handle,0,size);
        return b;
    };
    auto image=[&](vk::Extent2D size,vk::Format format,vk::ImageUsageFlags usage,vk::ImageAspectFlags aspect) {
        Image im;
        im.handle=device->createImageUnique({{},vk::ImageType::e2D,format,{size.width,size.height,1},1,1,
            vk::SampleCountFlagBits::e1,vk::ImageTiling::eOptimal,usage});
        im.memory=allocate(device->getImageMemoryRequirements(*im.handle),vk::MemoryPropertyFlagBits::eDeviceLocal);
        device->bindImageMemory(*im.handle,*im.memory,0);
        im.view=device->createImageViewUnique({{},*im.handle,vk::ImageViewType::e2D,format,{},{aspect,0,1,0,1}});
        return im;
    };
    auto target=image(extent,colorFormat,vk::ImageUsageFlagBits::eColorAttachment|
                      vk::ImageUsageFlagBits::eTransferSrc,color);
    const auto maskOffset=width*height*sizeof(Vector4);
    const auto maskBytes=Grid(width,height,maximum).bytes();
    auto output=buffer(maskOffset+maskBytes,vk::BufferUsageFlagBits::eTransferDst);
    // The full surface shader also declares a non-comparison blocker depth sampler.
    constexpr uint32_t atlasSide=64;
    auto dummy=image({atlasSide,atlasSide},vk::Format::eD32Sfloat,
                     vk::ImageUsageFlagBits::eSampled|vk::ImageUsageFlagBits::eTransferDst,depth);
    auto arrayView=device->createImageViewUnique({{},*dummy.handle,vk::ImageViewType::e2DArray,
        vk::Format::eD32Sfloat,{},{depth,0,1,0,1}});
    vk::SamplerCreateInfo samplerInfo;
    auto blockerSampler=device->createSamplerUnique(samplerInfo);
    samplerInfo.compareEnable=true;
    samplerInfo.compareOp=vk::CompareOp::eLessOrEqual;
    if(adapter.getFormatProperties(vk::Format::eD32Sfloat).optimalTilingFeatures &
       vk::FormatFeatureFlagBits::eSampledImageFilterLinear)
        samplerInfo.minFilter=samplerInfo.magFilter=vk::Filter::eLinear;
    auto sampler=device->createSamplerUnique(samplerInfo);
    auto uniform=buffer(sizeof(render::LightingUniform),vk::BufferUsageFlagBits::eUniformBuffer);
    auto lights=buffer(maximum*sizeof(Light),vk::BufferUsageFlagBits::eStorageBuffer);
    auto masks=buffer(maskBytes,vk::BufferUsageFlagBits::eStorageBuffer|vk::BufferUsageFlagBits::eTransferSrc,true);
    auto rigs=buffer(2*sizeof(VehicleUniform),vk::BufferUsageFlagBits::eStorageBuffer);
    constexpr auto storage=vk::DescriptorType::eStorageBuffer,ubo=vk::DescriptorType::eUniformBuffer,
                   sampled=vk::DescriptorType::eCombinedImageSampler;
    constexpr auto compute=vk::ShaderStageFlagBits::eCompute,frag=vk::ShaderStageFlagBits::eFragment;
    using Binding=vk::DescriptorSetLayoutBinding;
    const std::array bindings{Binding(0,ubo,1,compute|frag),Binding(1,sampled,1,frag),
        Binding(6,sampled,1,frag),Binding(7,storage,1,frag),Binding(8,sampled,1,frag),
        Binding(9,storage,1,compute|frag),Binding(10,storage,1,compute|frag)};
    auto layout=device->createDescriptorSetLayoutUnique({{},bindings});
    const std::array sizes{vk::DescriptorPoolSize(ubo,1),vk::DescriptorPoolSize(storage,3),
                           vk::DescriptorPoolSize(sampled,3)};
    auto pool=device->createDescriptorPoolUnique({{},1,sizes});
    auto set=device->allocateDescriptorSets({*pool,1,&*layout}).front();
    const vk::PushConstantRange fixture(frag,0,sizeof(Receiver));
    auto pipelineLayout=device->createPipelineLayoutUnique({{},1,&*layout,verify ? 1u : 0u,&fixture});
    constexpr auto readable=vk::ImageLayout::eShaderReadOnlyOptimal;
    const vk::DescriptorImageInfo lamp(*sampler,*dummy.view,readable),fleet(*sampler,*arrayView,readable);
    const vk::DescriptorImageInfo blocker(*blockerSampler,*dummy.view,readable);
    using Write=vk::WriteDescriptorSet;
    const std::array writes{Write(set,0,0,1,ubo,nullptr,&uniform.info),Write(set,1,0,1,sampled,&lamp),
        Write(set,6,0,1,sampled,&blocker),Write(set,7,0,1,storage,nullptr,&rigs.info),Write(set,8,0,1,sampled,&fleet),
        Write(set,9,0,1,storage,nullptr,&lights.info),Write(set,10,0,1,storage,nullptr,&masks.info)};
    device->updateDescriptorSets(writes,{});

    constexpr auto graphics=vk::PipelineBindPoint::eGraphics;
    const vk::AttachmentDescription attachment({},colorFormat,vk::SampleCountFlagBits::e1,
        vk::AttachmentLoadOp::eDontCare,vk::AttachmentStoreOp::eStore,vk::AttachmentLoadOp::eDontCare,
        vk::AttachmentStoreOp::eDontCare,vk::ImageLayout::eUndefined,transfer);
    const vk::AttachmentReference ref(0,vk::ImageLayout::eColorAttachmentOptimal);
    const vk::SubpassDescription subpass({},graphics,0,nullptr,1,&ref);
    // Synchronize the implicit final layout transition as well as color writes.
    const vk::SubpassDependency readback(0,VK_SUBPASS_EXTERNAL,vk::PipelineStageFlagBits::eColorAttachmentOutput,
        vk::PipelineStageFlagBits::eTransfer,vk::AccessFlagBits::eColorAttachmentWrite,vk::AccessFlagBits::eTransferRead);
    auto pass=device->createRenderPassUnique({{},1,&attachment,1,&subpass,1,&readback});
    auto framebuffer=device->createFramebufferUnique({{},*pass,1,&*target.view,width,height,1});
    auto cull=shader(*device,"cull"),vertex=shader(*device,verify ? "seam" : "fullscreen");
    auto computePipe=device->createComputePipelineUnique({},
        vk::ComputePipelineCreateInfo({},{{},compute,*cull,"main"},*pipelineLayout)).value;
    const auto graphicsPipeline=[&](const char* name,vk::ShaderModule vs,vk::PipelineLayout pipelineLayout,
                                    const vk::PipelineVertexInputStateCreateInfo& inputs) {
        auto fragment=shader(*device,name);
        const std::array stages{
            vk::PipelineShaderStageCreateInfo({},vk::ShaderStageFlagBits::eVertex,vs,"main"),
            vk::PipelineShaderStageCreateInfo({},frag,*fragment,"main")};
        vk::PipelineInputAssemblyStateCreateInfo assembly({},vk::PrimitiveTopology::eTriangleList);
        const vk::Viewport viewport(0,0,width,height,0,1);
        vk::PipelineViewportStateCreateInfo view({},1,&viewport,1,nullptr);
        const auto scissor=vk::DynamicState::eScissor;
        vk::PipelineDynamicStateCreateInfo dynamic({},1,&scissor);
        vk::PipelineRasterizationStateCreateInfo raster;
        raster.lineWidth=1;
        vk::PipelineMultisampleStateCreateInfo samples;
        vk::PipelineColorBlendAttachmentState outputState;
        outputState.colorWriteMask=vk::ColorComponentFlagBits::eR|vk::ColorComponentFlagBits::eG|
                                   vk::ColorComponentFlagBits::eB|vk::ColorComponentFlagBits::eA;
        vk::PipelineColorBlendStateCreateInfo blend({},false,vk::LogicOp::eCopy,1,&outputState);
        return device->createGraphicsPipelineUnique({},vk::GraphicsPipelineCreateInfo({},stages,
            &inputs,&assembly,nullptr,&view,&raster,&samples,nullptr,&blend,&dynamic,pipelineLayout,*pass)).value;
    };
    const auto pipeline=[&](const char* name) {
        return graphicsPipeline(name,*vertex,*pipelineLayout,{});
    };
    std::array pipes{pipeline(verify ? "linear_check" : "current"),
                     pipeline(verify ? "summary_check" : "summary"),vk::UniquePipeline{}};
    if(verify) pipes[2]=pipeline("brute");
    auto queries=device->createQueryPoolUnique({{},vk::QueryType::eTimestamp,3});
    auto commands=device->createCommandPoolUnique({vk::CommandPoolCreateFlagBits::eResetCommandBuffer,family});
    auto cmd=device->allocateCommandBuffers({*commands,vk::CommandBufferLevel::ePrimary,1}).front();
    auto submit=[&] {
        cmd.end();
        queue.submit(vk::SubmitInfo(0,nullptr,nullptr,1,&cmd));
        queue.waitIdle();
    };
    using Stage=vk::PipelineStageFlagBits;
    using Access=vk::AccessFlagBits;
    // Alternating lit and blocked 16-pixel columns. A shadow lookup
    // crossing into the next tile returns the opposite comparison.
    std::array<float,atlasSide*atlasSide> depthPixels{};
    for(size_t i=0;i<depthPixels.size();++i) depthPixels[i]=((i%atlasSide)/16)%2 ? 0.f : 1.f;
    auto depthSource=buffer(sizeof(depthPixels),vk::BufferUsageFlagBits::eTransferSrc);
    // All benchmark buffers and images remain alive together. The optional
    // profile verifier creates its own document resources after this point.
    if(!verify) std::cerr<<"extent="<<width<<'x'<<height<<" rebase="<<rebase
                         <<" allocated_bytes="<<allocated<<" local_bytes="<<local<<"\n";
    std::memcpy(device->mapMemory(*depthSource.memory,0,sizeof(depthPixels)),depthPixels.data(),sizeof(depthPixels));
    device->unmapMemory(*depthSource.memory);
    cmd.begin(vk::CommandBufferBeginInfo{});
    const auto dst=vk::ImageLayout::eTransferDstOptimal;
    const vk::ImageMemoryBarrier init({},Access::eTransferWrite,vk::ImageLayout::eUndefined,dst,
        VK_QUEUE_FAMILY_IGNORED,VK_QUEUE_FAMILY_IGNORED,*dummy.handle,{depth,0,1,0,1});
    cmd.pipelineBarrier(Stage::eTopOfPipe,Stage::eTransfer,{},{},{},init);
    cmd.copyBufferToImage(*depthSource.handle,*dummy.handle,dst,
        vk::BufferImageCopy(0,0,0,{depth,0,0,1},{0,0,0},{atlasSide,atlasSide,1}));
    const vk::ImageMemoryBarrier ready(Access::eTransferWrite,Access::eShaderRead,dst,readable,
        VK_QUEUE_FAMILY_IGNORED,VK_QUEUE_FAMILY_IGNORED,*dummy.handle,{depth,0,1,0,1});
    cmd.pipelineBarrier(Stage::eTransfer,Stage::eFragmentShader,{},{},{},ready);
    submit();

    if(verify) {
        // Replay the production print shader without a surface, swapchain
        // or UI toolkit. Position.z=2 samples the uploaded document plate.
        struct Point { Vector3 position; uint32_t uv; };
        const Point triangle[]={{{-1,1,2},0},{{3,1,2},0},{{-1,-3,2},0}};
        auto vertices=buffer(sizeof(triangle),vk::BufferUsageFlagBits::eVertexBuffer);
        std::memcpy(device->mapMemory(*vertices.memory,0,sizeof(triangle)),triangle,sizeof(triangle));
        device->unmapMemory(*vertices.memory);
        const std::array<uint8_t,4> ink{63,127,241,255};
        auto staging=buffer(ink.size(),vk::BufferUsageFlagBits::eTransferSrc);
        std::memcpy(device->mapMemory(*staging.memory,0,ink.size()),ink.data(),ink.size());
        device->unmapMemory(*staging.memory);
        auto plate=image({1,1},vk::Format::eR8G8B8A8Unorm,
                         vk::ImageUsageFlagBits::eTransferDst|vk::ImageUsageFlagBits::eSampled,color);
        const Binding texture(0,sampled,1,frag);
        auto paperSetLayout=device->createDescriptorSetLayoutUnique({{},1,&texture});
        const vk::DescriptorPoolSize size(sampled,1);
        auto paperPool=device->createDescriptorPoolUnique({{},1,1,&size});
        const auto paperSet=device->allocateDescriptorSets({*paperPool,1,&*paperSetLayout}).front();
        const vk::DescriptorImageInfo info(*blockerSampler,*plate.view,readable);
        device->updateDescriptorSets(Write(paperSet,0,0,1,sampled,&info),{});
        const vk::PushConstantRange matrix(vk::ShaderStageFlagBits::eVertex,0,sizeof(float16));
        auto paperLayout=device->createPipelineLayoutUnique({{},1,&*paperSetLayout,1,&matrix});
        const vk::VertexInputBindingDescription binding(0,sizeof(Point),vk::VertexInputRate::eVertex);
        const std::array attrs{
            vk::VertexInputAttributeDescription(0,0,vk::Format::eR32G32B32Sfloat,0),
            vk::VertexInputAttributeDescription(1,0,vk::Format::eR8G8B8A8Unorm,offsetof(Point,uv))};
        auto paperVS=shader(*device,"paper_vertex");
        auto paper=graphicsPipeline("paper_fragment",*paperVS,*paperLayout,
                                    {{},1,&binding,uint32_t(attrs.size()),attrs.data()});
        render::UiBindings ui{};
        ui.layout=*paperLayout;
        ui.vertices=*vertices.handle;
        ui.textures[0]=paperSet;
        ui.print=*paper;
        ui.printPass=*pass;
        ui.paper=*framebuffer;
        ui.printExtent=extent;
        render::RenderFrame page{};
        page.overlays.push_back({{},{},0,3,MatrixIdentity()});
        cmd.begin(vk::CommandBufferBeginInfo{});
        render::recordUpload(cmd,{*staging.handle,*plate.handle,{1,1}});
        cmd.setScissor(0,vk::Rect2D({},extent));
        render::recordPrint(cmd,ui,page);
        // No bindings should be needed for either form of skipped print.
        page.overlays.front().count=0;
        render::recordPrint(cmd,{},page);
        page.overlays.clear();
        render::recordPrint(cmd,{},page);
        const vk::BufferImageCopy copy(0,0,0,{color,0,0,1},{int(width/2),int(height/2),0},{1,1,1});
        cmd.copyImageToBuffer(*target.handle,transfer,*output.handle,copy);
        const vk::MemoryBarrier host(Access::eTransferWrite,Access::eHostRead);
        cmd.pipelineBarrier(Stage::eTransfer,Stage::eHost,{},host,{},{});
        submit();
        std::array<float,4> result{};
        std::memcpy(result.data(),device->mapMemory(*output.memory,0,sizeof(result)),sizeof(result));
        device->unmapMemory(*output.memory);
        for(size_t i=0;i<ink.size();++i)
            if(!(std::abs(result[i]*255-ink[i])<=.01f)) throw std::runtime_error("Incorrect offscreen print");
        std::cerr<<"Verified windowless document upload, print and skipped print\n";
    }

    std::cout<<"scene,lights,pixels,pair,mode,cull_ms,shade_ms,total_ms,pack_ms,host_ms,frame_ms\n"<<std::fixed<<std::setprecision(6);
    constexpr Scene samples[]={
        {"profiles",1025,false,true},{"opaque",1025,false,true,Receiver::opaque},
        {"glass",1025,false,true,Receiver::glass},{"smoke",1025,false,true,Receiver::smoke},
        {"character",1025,false,true,Receiver::character},{"propeller",1025,false,true,Receiver::propeller},
        {"water",1025,false,true,Receiver::water},{"cloud-cache",1025,false,true,Receiver::cloud},
        {"cloud-no-lights",0,false,true,Receiver::cloud},
        {"lantern-seams",0,false,true,Receiver::seams},{"denied",0,false,true,Receiver::denied},
        {"sun-no-local",0,false,true,Receiver::sunOnly},{"moon-no-local",0,false,true,Receiver::moonOnly}
    };
    float cachedTransmission=0;
    for(const Scene& scene:verify ? std::span<const Scene>(samples) : std::span<const Scene>(scenes)) {
        const float tangent=std::tan(PI/6);
        View view{Grid(width,height,scene.count),{0,0,0,Grid::tile},{1,0,0,tangent*width/height},
                  {0,1,0,tangent},{0,0,1,Grid::slices},{1.f/width,1.f/height},1,0};
        // Validate dependencies before any submission for this fixture.
        render::receiverPlan({extent.width,extent.height},{width,height},view.grid.bytes(),true);
        auto data=sources(scene,view);
        if(rebase) {
            view.eye={256,-128,32,Grid::tile};
            for(auto& light:data) {
                light.sphere.x+=view.eye.x;
                light.sphere.y+=view.eye.y;
                light.sphere.z+=view.eye.z;
            }
        }
        render::RenderFrame frame{};
        frame.camera.clusters=view;
        const bool cloud=scene.receiver==Receiver::cloud;
        const bool directional=scene.receiver==Receiver::sunOnly || scene.receiver==Receiver::moonOnly;
        const bool lantern=scene.receiver==Receiver::seams || scene.receiver==Receiver::denied;
        if(cloud || directional) {
            auto& env=frame.environment;
            env.skyColor={0,0,0,1};
            env.source={0,0,1,1};
            env.clouds={1,0,0,900};
            env.lod={1,50000,1,0};
        }
        auto u=render::packEnvironment(frame.environment);
        u.clusters=view;
        if(directional) {
            u.skyDirection={0,0,scene.receiver==Receiver::sunOnly ? 1.f : -1.f,1};
            u.moon={0,0,1,.0045f};
            u.sunEye={0,0,0,1};
            for(auto& level:u.sun) level={MatrixToFloatV(MatrixIdentity()),{0,0,32,8}};
        }
        if(lantern) {
            std::array<VehicleUniform,2> records{};
            records[0].lantern=1;
            records[0].shadowStrength=records[1].shadowStrength=scene.receiver==Receiver::seams ? 1.f : 0.f;
            for(int j=0;j<6;++j) {
                auto& b=records[0].faces[j];
                b.position={0,0,0,4};
                b.color={1,0,0,0};
                b.tile={float(j%2)*16,float(j/2)*16,16,0};
                b.viewProjection.v[12]=j%2 ? -1.f : 1.f;
                b.viewProjection.v[14]=.5f;
                b.viewProjection.v[15]=1;
            }
            auto& cone=records[1].faces[0];
            cone.position={0,0,0,4};
            cone.tile={16,48,16,0};
            cone.color={0,1,0,0};
            cone.viewProjection=MatrixToFloatV(MatrixIdentity());
            std::memcpy(device->mapMemory(*rigs.memory,0,sizeof(records)),records.data(),sizeof(records));
            device->unmapMemory(*rigs.memory);
        }
        if(verify && scene.count) {
            // Centre the four profiles on the exact ray of pixel (960,540).
            const float x=100*view.right.w/width,y=100*view.down.w/height;
            // Each of the first words has overlapping summaries but disjoint
            // X and Y bits for the centre tile. None may produce a hit.
            for(uint32_t i=0;i<scene.count;++i)
                data[i]={{i%2 ? 80.f : 0.f,i%2 ? 0.f : 80.f,99,5},{1,1,1},Light::flame};
            std::array<VehicleUniform,2> records{};
            records[0].lantern=1;
            for(int j=0;j<6;++j) {
                records[0].faces[j].position={x,y,99,4};
                records[0].faces[j].color={1,0,0,0};
            }
            auto& cone=records[1].faces[0];
            cone.position={x,y,99,4};
            cone.color={0,1,0,1};
            cone.viewProjection=MatrixToFloatV(MatrixIdentity());
            cone.tile.z=512;
            std::memcpy(device->mapMemory(*rigs.memory,0,sizeof(records)),records.data(),sizeof(records));
            device->unmapMemory(*rigs.memory);
            u.lampPosition={x,y,99,1};
            u.lampColor={0,0,.5f,0};
            u.lampAxis={0,0,1,0};
            data[32]={{x,y,99,4},{},0};
            data[63]={{x,y,99,4},{},8};
            data[1023]={{x,y,99,7},{},Light::workshop};
            data[1024]={{x,y,99,5},{0,0,1},Light::flame};
        }
        u.fleet={0,0,106.025f,verify && scene.count ? 2.f : 0.f};
        std::vector<Word4> packed;
        packed.reserve(data.size()*2);
        const auto area=scene.area(extent);
        const auto pixels=area.extent.width*area.extent.height;
        std::vector<Vector4> reference(pixels);
        for(int pair=-warmup;pair<pairs;++pair) for(int step=0;step<(verify ? 3 : 2);++step) {
            const int mode=verify ? step : step^((pair+warmup)%2);
            using Clock=std::chrono::steady_clock;
            const auto start=Clock::now();
            std::memcpy(device->mapMemory(*uniform.memory,0,sizeof(u)),&u,sizeof(u));
            device->unmapMemory(*uniform.memory);
            if(scene.count) {
                pack(packed,data);
                std::memcpy(device->mapMemory(*lights.memory,0,lights.info.range),packed.data(),packed.size()*sizeof(Word4));
                device->unmapMemory(*lights.memory);
            }
            const auto uploaded=Clock::now();
            cmd.begin(vk::CommandBufferBeginInfo{});
            cmd.resetQueryPool(*queries,0,3);
            cmd.writeTimestamp(Stage::eTopOfPipe,*queries,0);
            render::recordLighting(cmd,*computePipe,*pipelineLayout,set,frame);
            cmd.writeTimestamp(Stage::eBottomOfPipe,*queries,1);
            cmd.beginRenderPass({*pass,*framebuffer,area},vk::SubpassContents::eInline);
            cmd.bindPipeline(graphics,*pipes[mode]);
            cmd.bindDescriptorSets(graphics,*pipelineLayout,0,set,{});
            if(verify) cmd.pushConstants(*pipelineLayout,frag,0,sizeof(Receiver),&scene.receiver);
            cmd.setScissor(0,area);
            cmd.draw(verify ? 6 : 3,1,0,0);
            cmd.endRenderPass();
            cmd.writeTimestamp(Stage::eBottomOfPipe,*queries,2);
            bool check=pair==-warmup;
            if(check) {
                vk::BufferImageCopy copy(0,0,0,{color,0,0,1},{area.offset.x,area.offset.y,0},
                                         {area.extent.width,area.extent.height,1});
                cmd.copyImageToBuffer(*target.handle,transfer,*output.handle,copy);
                if(!mode && scene.count) {
                    const vk::MemoryBarrier written(Access::eShaderWrite,Access::eTransferRead);
                    cmd.pipelineBarrier(Stage::eComputeShader,Stage::eTransfer,{},written,{},{});
                    cmd.copyBuffer(*masks.handle,*output.handle,vk::BufferCopy(0,maskOffset,view.grid.bytes()));
                }
                const vk::MemoryBarrier host(Access::eTransferWrite,Access::eHostRead);
                cmd.pipelineBarrier(Stage::eTransfer,Stage::eHost,{},host,{},{});
            }
            cmd.end();
            queue.submit(vk::SubmitInfo(0,nullptr,nullptr,1,&cmd));
            const auto submitted=Clock::now();
            queue.waitIdle();
            const auto finished=Clock::now();
            if(check) {
                auto* result=static_cast<const Vector4*>(device->mapMemory(*output.memory,0,output.info.range));
                if(!mode) {
                    const auto masks=reinterpret_cast<const uint32_t*>(result+width*height);
                    if(!verify) checkMasks(view,data,masks);
                    reportWork(scene,view.grid,masks,area);
                }
                float peak=0;
                for(uint32_t i=0;i<pixels;++i) {
                    const auto p=result[i];
                    if(!std::isfinite(p.x+p.y+p.z) || p.w!=1) throw std::runtime_error("Invalid output");
                    peak=std::max(peak,p.x);
                    if(cloud) {
                        if(!(p.x>0 && p.x<.99f)) throw std::runtime_error("Missing cloud attenuation");
                        if(scene.count) cachedTransmission=p.x;
                        else if(p.y!=0 || p.z!=0 || std::abs(cachedTransmission-p.x)>.0001f)
                            throw std::runtime_error("Stale local light or changed cloud after empty grid");
                    }
                    if(lantern) {
                        const bool denied=scene.receiver==Receiver::denied;
                        const float expected=denied || (area.offset.x+i%32)%2==0 ? 1.f/3 : 0;
                        if(std::abs(p.x-expected)>.0001f || std::abs(p.y-(denied?8.f/13:0))>.0001f || p.z!=0)
                            throw std::runtime_error(std::string(scene.name)+" shadow or direct light mismatch");
                    }
                    if(directional && (p.x!=1 || p.y!=0 || !(p.z>0 && p.z<.99f)))
                        throw std::runtime_error(std::string(scene.name)+" lost directional or cloud shadows");
                    if(verify && scene.receiver==Receiver::profiles && i==16*32+16) {
                        // One lantern at d/reach=1/4, one axial cone and
                        // two .62 toon bands with gains .5 and 1.
                        if(std::abs(p.x-1.f/3)>.0001f || std::abs(p.y-8.f/13)>.0001f ||
                           std::abs(p.z-.93f)>.0001f) throw std::runtime_error("Analytic profile mismatch");
                    }
                    if(!mode) reference[i]=p;
                    else if(mode==2) {
                        auto close=[](float a,float b){return std::abs(a-b)<=.0001f+.001f*std::abs(b);};
                        auto a=reference[i];
                        if(!close(a.x,p.x) || !close(a.y,p.y) || !close(a.z,p.z))
                            throw std::runtime_error("Brute-force reference mismatch");
                    }
                    else if(std::memcmp(&reference[i],&p,sizeof(p)))
                        throw std::runtime_error("Output mismatch in "+std::string(scene.name)+" at "+std::to_string(i));
                }
                device->unmapMemory(*output.memory);
                if((peak>0)!=(cloud || directional || lantern || scene.count>0)) throw std::runtime_error("Unexpected illumination");
                if(mode) std::cerr<<scene.name<<" matched "<<pixels<<" pixels, peak R="<<peak<<"\n";
            }
            if(pair<0) continue;
            std::array<uint64_t,3> times{};
            if(device->getQueryPoolResults(*queries,0,3,sizeof(times),times.data(),sizeof(uint64_t),
                vk::QueryResultFlagBits::e64|vk::QueryResultFlagBits::eWait)!=vk::Result::eSuccess)
                throw std::runtime_error("No timestamp results");
            const auto ms=[&](int a,int b) {
                const auto mask=~uint64_t(0)>>(64-ticks);
                return double((times[b]-times[a])&mask)*props.limits.timestampPeriod/1e6;
            };
            std::cout<<scene.name<<','<<scene.count<<','<<pixels<<','<<pair<<','<<(mode?"summary":"current")
                     <<','<<ms(0,1)<<','<<ms(1,2)<<','<<ms(0,2)
                     <<','<<std::chrono::duration<double,std::milli>(uploaded-start).count()
                     <<','<<std::chrono::duration<double,std::milli>(submitted-start).count()
                     <<','<<std::chrono::duration<double,std::milli>(finished-start).count()<<'\n';
        }
    }
}
} // namespace

int main(int argc,char** argv) try {
    const bool verify=argc>=2 && std::string(argv[1])=="--verify";
    const bool check=argc>=2 && std::string(argv[1])=="--check";
    int warmup=argc>1 && !verify && !check ? std::stoi(argv[1]) : 2;
    int pairs=argc>2 && !verify && !check ? std::stoi(argv[2]) : 12;
    const int deviceArg=verify || check ? 2 : 3;
    size_t index=argc>deviceArg ? std::stoul(argv[deviceArg]) : 0;
    if(warmup<1 || pairs<1) throw std::runtime_error("Specify positive warm-up and measured pair counts");
    auto instance=vk::createInstanceUnique(vk::InstanceCreateInfo{});
    const auto adapter=instance->enumeratePhysicalDevices().at(index);
    const auto families=adapter.getQueueFamilyProperties();
    constexpr auto flags=vk::QueueFlagBits::eCompute|vk::QueueFlagBits::eGraphics;
    for(uint32_t i=0;i<families.size();++i) if((families[i].queueFlags&flags)==flags && families[i].timestampValidBits) {
        const auto ticks=families[i].timestampValidBits;
        if(check) {
            benchmark(adapter,i,ticks,1,0,false,hdExtent);
            benchmark(adapter,i,ticks,1,0,false,{1919,1079},true);
        } else benchmark(adapter,i,ticks,verify ? 1 : warmup,verify ? 0 : pairs,verify,hdExtent);
        return 0;
    }
    throw std::runtime_error("Need a graphics and compute queue with timestamps");
} catch(const std::exception& e) {
    std::cerr<<e.what()<<'\n';
    return 1;
}
