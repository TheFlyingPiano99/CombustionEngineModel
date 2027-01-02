// Run the actual Forward+ culler without creating a window or a swapchain.
#include "render/pipeline/packing.hpp"
#include "render/forward_plus.hpp"
#include <vulkan/vulkan.hpp>
#include <array>
#include <cstring>
#include <fstream>
#include <iostream>
#include <stdexcept>

using namespace SimulatorSandbox;

namespace {
using namespace forward_plus;
struct Buffer {
    vk::UniqueDeviceMemory memory;
    vk::UniqueBuffer buffer;
    vk::DescriptorBufferInfo info;
};

void checkMasks(const View& view,const std::vector<Light>& lights,const uint32_t* masks) {
    const auto& g=view.grid;
    for(uint32_t slab=0;slab<g.slabs();++slab) for(uint32_t b=0;b<g.blocks;++b) {
        const auto* base=masks+(slab*g.blocks+b)*Grid::words;
        uint32_t summary=0;
        for(unsigned j=0;j<32;++j) {
            if(base[j+1]) summary|=1u<<j;
            const auto first=b*1024+j*32;
            for(unsigned bit=0;bit<32;++bit) {
                const auto id=first+bit;
                bool hit=false;
                if(id<lights.size()) {
                    // This test camera looks along +X, screen right is -Y,
                    // screen down is -Z. Work in metres relative to the eye.
                    const auto s=lights[id].sphere;
                    const float z=(s.x-view.eye.x)/view.unit,r=s.w/view.unit+.025f;
                    if(slab<g.columns+g.rows) {
                        const bool x=slab<g.columns;
                        const auto tile=x ? slab : slab-g.columns;
                        const float pos=x ? view.eye.y-s.y : view.eye.z-s.z;
                        const float tangent=x ? view.right.w : view.down.w;
                        const float pixel=x ? view.pixelSize.x : view.pixelSize.y;
                        const float lo=(2*(tile*16.f-1)*pixel-1)*tangent;
                        const float hi=(2*(tile*16.f+17)*pixel-1)*tangent;
                        hit=pos/view.unit>=z*lo-r*std::hypot(1.f,lo) &&
                            pos/view.unit<=z*hi+r*std::hypot(1.f,hi);
                    } else {
                        const auto i=slab-g.columns-g.rows;
                        const float lo=std::exp2(i*.1f)-1,hi=std::exp2((i+1)*.1f)-1;
                        hit=z+r>=lo && (i==Grid::slices-1 || z-r<hi);
                    }
                }
                if(hit!=bool(base[j+1]&(1u<<bit)))
                    throw std::runtime_error("Wrong slab "+std::to_string(slab)+" for light "+std::to_string(id));
            }
        }
        if(summary!=base[0]) throw std::runtime_error("Incorrect nonempty-word summary");
    }
}

void run(vk::PhysicalDevice adapter,uint32_t family,const char* path,uint32_t count) {
    const float priority=1;
    const vk::DeviceQueueCreateInfo queueInfo({},family,1,&priority);
    auto device=adapter.createDeviceUnique(vk::DeviceCreateInfo({},1,&queueInfo));
    const auto queue=device->getQueue(family,0);
    const auto memory=adapter.getMemoryProperties();
    const auto makeBuffer=[&](size_t size,vk::BufferUsageFlags usage,const void* initial=nullptr) {
        Buffer result;
        result.buffer=device->createBufferUnique({{},size,usage});
        const auto req=device->getBufferMemoryRequirements(*result.buffer);
        const auto flags=vk::MemoryPropertyFlagBits::eHostVisible|vk::MemoryPropertyFlagBits::eHostCoherent;
        uint32_t type=0;
        while(type<memory.memoryTypeCount && (!(req.memoryTypeBits&(1u<<type)) ||
              (memory.memoryTypes[type].propertyFlags&flags)!=flags)) ++type;
        if(type==memory.memoryTypeCount) throw std::runtime_error("No coherent test buffer memory");
        result.memory=device->allocateMemoryUnique({req.size,type});
        device->bindBufferMemory(*result.buffer,*result.memory,0);
        result.info=vk::DescriptorBufferInfo(*result.buffer,0,size);
        auto* dst=device->mapMemory(*result.memory,0,size);
        if(initial) std::memcpy(dst,initial,size);
        else std::memset(dst,0xff,size); // catch unwritten words and stale bits
        device->unmapMemory(*result.memory);
        return result;
    };
    // Thousands of coincident bulbs exceed a typical fixed list. Include
    // a partial block, a near-plane crossing, behind-camera and distant lights.
    constexpr uint32_t width=1919,height=1079;
    const View view{Grid(width,height,count),{100,-60,18,16},{0,-1,0,1.1f},{0,0,-1,.62f},
                    {1,0,0,128},{1.f/width,1.f/height},3.f,0};
    std::vector<Light> lights(count);
    for(uint32_t i=0;i<count;++i) {
        constexpr Vector4 cases[]={{164,-60,18,5},{98,-60,18,6},{-10,32,12,8},{290,-202,74,14},
                                   {290,125,-85,8},{47000,-60,18,3},{146,500,40,1},{109,-60,18,76}};
        lights[i].sphere=cases[i>=8 && i<3080 ? 0 : (i+1)%std::size(cases)];
    }
    const auto uniform=makeBuffer(sizeof(view),vk::BufferUsageFlagBits::eUniformBuffer,&view);
    // Keep descriptors valid even when no work is submitted. The sentinel
    // must survive the empty frame and match the last partial block's end.
    std::vector<Word4> packed;
    pack(packed,lights);
    const auto sources=makeBuffer(std::max<size_t>(1,lights.size())*sizeof(Light),
                                  vk::BufferUsageFlagBits::eStorageBuffer,count ? packed.data() : nullptr);
    const auto masks=makeBuffer(view.grid.bytes()+4,vk::BufferUsageFlagBits::eStorageBuffer);
    constexpr auto storage=vk::DescriptorType::eStorageBuffer,ubo=vk::DescriptorType::eUniformBuffer;
    constexpr auto compute=vk::ShaderStageFlagBits::eCompute;
    const std::array bindings{vk::DescriptorSetLayoutBinding(0,ubo,1,compute),
        vk::DescriptorSetLayoutBinding(9,storage,1,compute),vk::DescriptorSetLayoutBinding(10,storage,1,compute)};
    auto layout=device->createDescriptorSetLayoutUnique({{},3,bindings.data()});
    const std::array sizes{vk::DescriptorPoolSize(ubo,1),vk::DescriptorPoolSize(storage,2)};
    auto pool=device->createDescriptorPoolUnique({{},1,2,sizes.data()});
    const auto set=device->allocateDescriptorSets({*pool,1,&*layout}).front();
    const std::array writes{vk::WriteDescriptorSet(set,0,0,1,ubo,nullptr,&uniform.info),
        vk::WriteDescriptorSet(set,9,0,1,storage,nullptr,&sources.info),
        vk::WriteDescriptorSet(set,10,0,1,storage,nullptr,&masks.info)};
    device->updateDescriptorSets(writes,{});
    auto pipelineLayout=device->createPipelineLayoutUnique({{},1,&*layout});
    std::ifstream file(path,std::ios::binary|std::ios::ate);
    if(!file || file.tellg()<=0) throw std::runtime_error("Missing Forward+ shader");
    std::vector<uint32_t> code(size_t(file.tellg())/4);
    file.seekg(0);
    file.read(reinterpret_cast<char*>(code.data()),code.size()*4);
    auto shader=device->createShaderModuleUnique({{},code.size()*4,code.data()});
    auto pipeline=device->createComputePipelineUnique({},vk::ComputePipelineCreateInfo({},
        vk::PipelineShaderStageCreateInfo({},compute,*shader,"main"),*pipelineLayout)).value;
    auto commands=device->createCommandPoolUnique({{},family});
    auto cmd=device->allocateCommandBuffers({*commands,vk::CommandBufferLevel::ePrimary,1}).front();
    cmd.begin({vk::CommandBufferUsageFlagBits::eOneTimeSubmit});
    cmd.bindPipeline(vk::PipelineBindPoint::eCompute,*pipeline);
    cmd.bindDescriptorSets(vk::PipelineBindPoint::eCompute,*pipelineLayout,0,set,{});
    if(count) cmd.dispatch(view.grid.slabs(),view.grid.blocks,1);
    const vk::MemoryBarrier ready(vk::AccessFlagBits::eShaderWrite,vk::AccessFlagBits::eHostRead);
    cmd.pipelineBarrier(vk::PipelineStageFlagBits::eComputeShader,vk::PipelineStageFlagBits::eHost,{},ready,{},{});
    cmd.end();
    queue.submit(vk::SubmitInfo(0,nullptr,nullptr,1,&cmd));
    queue.waitIdle();
    const auto* result=static_cast<const uint32_t*>(device->mapMemory(*masks.memory,0,view.grid.bytes()+4));
    if(result[view.grid.bytes()/4]!=0xffffffffu) throw std::runtime_error("Mask overrun");
    checkMasks(view,lights,result);
    device->unmapMemory(*masks.memory);
    std::cout<<adapter.getProperties().deviceName.data()<<": "<<count<<" lights, "<<view.grid.slabs()
             <<" slabs, "<<view.grid.bytes()<<" mask bytes\n";
}
} // namespace

int main(int argc,char** argv) try {
    if(argc!=2) return 1;
    auto instance=vk::createInstanceUnique(vk::InstanceCreateInfo{});
    bool tested=false;
    for(auto adapter:instance->enumeratePhysicalDevices()) {
        auto families=adapter.getQueueFamilyProperties();
        for(uint32_t i=0;i<families.size();++i) if(families[i].queueFlags&vk::QueueFlagBits::eCompute) {
            for(uint32_t count:{0,1,31,32,33,1023,1024,1025,4503,16384})
                run(adapter,i,argv[1],count);
            tested=true;
            break;
        }
    }
    return tested ? 0 : 77;
} catch(const vk::IncompatibleDriverError&) {
    return 77;
} catch(const std::exception& e) {
    std::cerr<<e.what()<<'\n';
    return 1;
}
