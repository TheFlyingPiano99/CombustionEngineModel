// Standalone Vulkan comparison. Run from the directory containing the SPIR-V files.
#include "packing.hpp"
#include "probe.hpp"
#include "passes.hpp"
#include "vulkan.hpp"
#include <vulkan/vulkan.hpp>
#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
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
constexpr uint32_t width=1920, height=1080, maximum=16384;
constexpr auto colorFormat=vk::Format::eR32G32B32A32Sfloat;
constexpr auto color=vk::ImageAspectFlagBits::eColor;
constexpr auto depth=vk::ImageAspectFlagBits::eDepth;
constexpr auto transfer=vk::ImageLayout::eTransferSrcOptimal;
constexpr vk::Extent2D extent(width,height);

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

struct Scene {
    const char* name;
    uint32_t count;
    bool shuffled=false, dense=false;
    vk::Rect2D area() const {
        return dense ? vk::Rect2D({int(width/2-16),int(height/2-16)},{32,32}) : vk::Rect2D({},extent);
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
void reportWork(const Scene& scene,const Grid& g,const uint32_t* masks) {
    auto rect=scene.area();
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

void benchmark(vk::PhysicalDevice adapter,uint32_t family,uint32_t ticks,int warmup,int pairs,bool verify) {
    const float priority=1;
    vk::DeviceQueueCreateInfo queueInfo({},family,1,&priority);
    auto device=adapter.createDeviceUnique(vk::DeviceCreateInfo({},1,&queueInfo));
    auto queue=device->getQueue(family,0);
    auto props=adapter.getProperties();
    std::cerr<<props.deviceName.data()<<" driver="<<props.driverVersion<<" timestamp_ns="
             <<props.limits.timestampPeriod<<" warmup="<<warmup<<" pairs="<<pairs<<"\n";
    auto allocate=[&](vk::MemoryRequirements req,vk::MemoryPropertyFlags flags) {
        const auto mem=adapter.getMemoryProperties();
        for(uint32_t i=0;i<mem.memoryTypeCount;++i)
            if((req.memoryTypeBits&(1u<<i)) && (mem.memoryTypes[i].propertyFlags&flags)==flags)
                return device->allocateMemoryUnique({req.size,i});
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
    constexpr auto maskOffset=width*height*sizeof(Vector4);
    const auto maskBytes=Grid(width,height,maximum).bytes();
    auto output=buffer(maskOffset+maskBytes,vk::BufferUsageFlagBits::eTransferDst);
    // Shadow and rig descriptors must be valid even though the fixture uses only flames.
    auto dummy=image({1,1},vk::Format::eD32Sfloat,vk::ImageUsageFlagBits::eSampled,depth);
    auto arrayView=device->createImageViewUnique({{},*dummy.handle,vk::ImageViewType::e2DArray,
        vk::Format::eD32Sfloat,{},{depth,0,1,0,1}});
    vk::SamplerCreateInfo samplerInfo;
    samplerInfo.compareEnable=true;
    auto sampler=device->createSamplerUnique(samplerInfo);
    auto uniform=buffer(16384,vk::BufferUsageFlagBits::eUniformBuffer);
    auto lights=buffer(maximum*sizeof(Light),vk::BufferUsageFlagBits::eStorageBuffer);
    auto masks=buffer(maskBytes,vk::BufferUsageFlagBits::eStorageBuffer|vk::BufferUsageFlagBits::eTransferSrc,true);
    auto rigs=buffer(2*sizeof(VehicleUniform),vk::BufferUsageFlagBits::eStorageBuffer);
    constexpr auto storage=vk::DescriptorType::eStorageBuffer,ubo=vk::DescriptorType::eUniformBuffer,
                   sampled=vk::DescriptorType::eCombinedImageSampler;
    constexpr auto compute=vk::ShaderStageFlagBits::eCompute,frag=vk::ShaderStageFlagBits::eFragment;
    using Binding=vk::DescriptorSetLayoutBinding;
    const std::array bindings{Binding(0,ubo,1,compute|frag),Binding(1,sampled,1,frag),
        Binding(7,storage,1,frag),Binding(8,sampled,1,frag),
        Binding(9,storage,1,compute|frag),Binding(10,storage,1,compute|frag)};
    auto layout=device->createDescriptorSetLayoutUnique({{},bindings});
    const std::array sizes{vk::DescriptorPoolSize(ubo,1),vk::DescriptorPoolSize(storage,3),
                           vk::DescriptorPoolSize(sampled,2)};
    auto pool=device->createDescriptorPoolUnique({{},1,sizes});
    auto set=device->allocateDescriptorSets({*pool,1,&*layout}).front();
    auto pipelineLayout=device->createPipelineLayoutUnique({{},1,&*layout});
    constexpr auto readable=vk::ImageLayout::eShaderReadOnlyOptimal;
    const vk::DescriptorImageInfo lamp(*sampler,*dummy.view,readable),fleet(*sampler,*arrayView,readable);
    using Write=vk::WriteDescriptorSet;
    const std::array writes{Write(set,0,0,1,ubo,nullptr,&uniform.info),Write(set,1,0,1,sampled,&lamp),
        Write(set,7,0,1,storage,nullptr,&rigs.info),Write(set,8,0,1,sampled,&fleet),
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
    const auto pipeline=[&](const char* name) {
        auto fragment=shader(*device,name);
        const std::array stages{
            vk::PipelineShaderStageCreateInfo({},vk::ShaderStageFlagBits::eVertex,*vertex,"main"),
            vk::PipelineShaderStageCreateInfo({},frag,*fragment,"main")};
        vk::PipelineVertexInputStateCreateInfo inputs;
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
            &inputs,&assembly,nullptr,&view,&raster,&samples,nullptr,&blend,&dynamic,*pipelineLayout,*pass)).value;
    };
    std::array pipes{pipeline("current"),pipeline("summary"),vk::UniquePipeline{}};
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
    cmd.begin(vk::CommandBufferBeginInfo{});
    const vk::ImageMemoryBarrier init({},Access::eShaderRead,vk::ImageLayout::eUndefined,readable,
        VK_QUEUE_FAMILY_IGNORED,VK_QUEUE_FAMILY_IGNORED,*dummy.handle,{depth,0,1,0,1});
    cmd.pipelineBarrier(Stage::eTopOfPipe,Stage::eFragmentShader,{},{},{},init);
    submit();

    std::cout<<"scene,lights,pixels,pair,mode,cull_ms,shade_ms,total_ms\n"<<std::fixed<<std::setprecision(6);
    constexpr Scene samples[]={{"profiles",1025,false,true}};
    for(const Scene& scene:verify ? std::span<const Scene>(samples) : std::span<const Scene>(scenes)) {
        const float tangent=std::tan(PI/6);
        View view{Grid(width,height,scene.count),{0,0,0,Grid::tile},{1,0,0,tangent*width/height},
                  {0,1,0,tangent},{0,0,1,Grid::slices},{1.f/width,1.f/height},1,0};
        // Validate dependencies before any submission for this fixture.
        render::receiverPlan({extent.width,extent.height},{width,height},view.grid.bytes(),true);
        auto data=sources(scene,view);
        auto* u=static_cast<char*>(device->mapMemory(*uniform.memory,0,uniform.info.range));
        std::memset(u,0,uniform.info.range);
        std::memcpy(u,&view,sizeof(view));
        // std140 offset of Lighting.fleet in lighting.glsl. z bounds the light depth.
        if(verify) {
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
            const Vector4 lamp[]={{x,y,99,1},{0,0,.5f,0},{0,0,1,0}};
            std::memcpy(u+160,lamp,sizeof(lamp));
            data[32]={{x,y,99,4},{},0};
            data[63]={{x,y,99,4},{},8};
            data[1023]={{x,y,99,7},{},Light::workshop};
            data[1024]={{x,y,99,5},{0,0,1},Light::flame};
        }
        const Vector4 bounds{0,0,106.025f,verify ? 2.f : 0.f};
        std::memcpy(u+560,&bounds,sizeof(bounds));
        device->unmapMemory(*uniform.memory);
        if(scene.count) {
            std::vector<Word4> packed;
            pack(packed,data);
            std::memcpy(device->mapMemory(*lights.memory,0,lights.info.range),packed.data(),packed.size()*sizeof(Word4));
            device->unmapMemory(*lights.memory);
        }
        const auto area=scene.area();
        const auto pixels=area.extent.width*area.extent.height;
        std::vector<Vector4> reference(pixels);
        for(int pair=-warmup;pair<pairs;++pair) for(int step=0;step<(verify ? 3 : 2);++step) {
            const int mode=verify ? step : step^((pair+warmup)%2);
            cmd.begin(vk::CommandBufferBeginInfo{});
            cmd.resetQueryPool(*queries,0,3);
            cmd.writeTimestamp(Stage::eTopOfPipe,*queries,0);
            recordCull(cmd,*computePipe,*pipelineLayout,set,view.grid,false);
            cmd.writeTimestamp(Stage::eBottomOfPipe,*queries,1);
            cmd.beginRenderPass({*pass,*framebuffer,area},vk::SubpassContents::eInline);
            cmd.bindPipeline(graphics,*pipes[mode]);
            cmd.bindDescriptorSets(graphics,*pipelineLayout,0,set,{});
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
            submit();
            if(check) {
                auto* result=static_cast<const Vector4*>(device->mapMemory(*output.memory,0,output.info.range));
                if(!mode) reportWork(scene,view.grid,reinterpret_cast<const uint32_t*>(result+width*height));
                float peak=0;
                for(uint32_t i=0;i<pixels;++i) {
                    const auto p=result[i];
                    if(!std::isfinite(p.x+p.y+p.z) || p.w!=1) throw std::runtime_error("Invalid output");
                    peak=std::max(peak,p.x);
                    if(verify && i==16*32+16) {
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
                if((peak>0)!=(scene.count>0)) throw std::runtime_error("Unexpected illumination");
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
                     <<','<<ms(0,1)<<','<<ms(1,2)<<','<<ms(0,2)<<std::endl;
        }
    }
}
} // namespace

int main(int argc,char** argv) try {
    const bool verify=argc==2 && std::string(argv[1])=="--verify";
    int warmup=argc>1 && !verify ? std::stoi(argv[1]) : 2;
    int pairs=argc>2 ? std::stoi(argv[2]) : 12;
    size_t index=argc>3 ? std::stoul(argv[3]) : 0;
    if(warmup<1 || pairs<1) throw std::runtime_error("Specify positive warm-up and measured pair counts");
    auto instance=vk::createInstanceUnique(vk::InstanceCreateInfo{});
    const auto adapter=instance->enumeratePhysicalDevices().at(index);
    const auto families=adapter.getQueueFamilyProperties();
    constexpr auto flags=vk::QueueFlagBits::eCompute|vk::QueueFlagBits::eGraphics;
    for(uint32_t i=0;i<families.size();++i) if((families[i].queueFlags&flags)==flags && families[i].timestampValidBits) {
        benchmark(adapter,i,families[i].timestampValidBits,verify ? 1 : warmup,verify ? 0 : pairs,verify);
        return 0;
    }
    throw std::runtime_error("Need a graphics and compute queue with timestamps");
} catch(const std::exception& e) {
    std::cerr<<e.what()<<'\n';
    return 1;
}
