#pragma once
#include "railway/upload.hpp"
#include <vulkan/vulkan.hpp>
#include <optional>

namespace SimulatorSandbox::trains {
inline std::optional<uint32_t> transferFamily(vk::PhysicalDevice adapter) {
    auto families=adapter.getQueueFamilyProperties();
    for(uint32_t i=0;i<families.size();++i) {
        auto flags=families[i].queueFlags;
        if((flags&vk::QueueFlagBits::eTransfer) &&
           !(flags&(vk::QueueFlagBits::eGraphics|vk::QueueFlagBits::eCompute))) return i;
    }
    return {};
}

// One instance per device. Join the worker and drain the device before destruction.
// The worker alone records the transfer commands. Graphics holds its Slice until
// the graphics fence, so a staging slot and its command buffer retire together.
class RailwayBuffers final: public Transfer {
    vk::Device device;
    vk::Queue queue;
    vk::UniqueDeviceMemory hostMemory,localMemory;
    vk::UniqueBuffer host,local;
    vk::UniqueCommandPool pool;
    struct Slot {
        vk::UniqueCommandBuffer commands;
        vk::UniqueFence fence;
        vk::UniqueSemaphore visible;
        std::atomic_bool consumed=false;
    };
    std::array<Slot,3> slots;
public:
    std::shared_ptr<Upload> upload;
    vk::Buffer vertices() const {return local?*local:*host;}
    RailwayBuffers(vk::PhysicalDevice adapter,vk::Device dev,uint32_t graphics,
                   std::optional<uint32_t> family):device(dev) {
        auto memory=adapter.getMemoryProperties();
        auto bind=[&](vk::Buffer buffer,vk::MemoryPropertyFlags flags,bool preferLocal=false) {
            auto req=device.getBufferMemoryRequirements(buffer);
            for(int priority=preferLocal;priority>=0;--priority) {
                auto wanted=flags;
                if(priority) wanted|=vk::MemoryPropertyFlagBits::eDeviceLocal;
                for(uint32_t i=0;i<memory.memoryTypeCount;++i) {
                    if(!(req.memoryTypeBits&(1u<<i)) || (memory.memoryTypes[i].propertyFlags&wanted)!=wanted) continue;
                    try {
                        auto allocation=device.allocateMemoryUnique({req.size,i});
                        device.bindBufferMemory(buffer,*allocation,0);
                        return allocation;
                    } catch(const vk::OutOfDeviceMemoryError&) {
                        req.memoryTypeBits&=~(1u<<i);
                    }
                }
            }
            throw std::runtime_error("No suitable memory for railway buffers");
        };
        using Usage=vk::BufferUsageFlagBits;
        using Flags=vk::MemoryPropertyFlagBits;
        host=device.createBufferUnique({{},Upload::capacity,family?Usage::eTransferSrc:Usage::eVertexBuffer});
        // Only coherent mappings are selected. No non-coherent flush is required.
        hostMemory=bind(*host,Flags::eHostVisible|Flags::eHostCoherent,!family);
        if(family) {
            queue=device.getQueue(*family,0);
            std::array<uint32_t,2> sharing{graphics,*family};
            vk::BufferCreateInfo info({},Upload::capacity,Usage::eVertexBuffer|Usage::eTransferDst);
            // The ring has independent ranges in use by both queues simultaneously.
            if(graphics!=*family) info.setSharingMode(vk::SharingMode::eConcurrent).setQueueFamilyIndices(sharing);
            local=device.createBufferUnique(info);
            localMemory=bind(*local,Flags::eDeviceLocal);
            pool=device.createCommandPoolUnique({vk::CommandPoolCreateFlagBits::eResetCommandBuffer,*family});
            auto commands=device.allocateCommandBuffersUnique({*pool,vk::CommandBufferLevel::ePrimary,uint32_t(slots.size())});
            for(size_t i=0;i<slots.size();++i) {
                slots[i].commands=std::move(commands[i]);
                slots[i].fence=device.createFenceUnique({});
            }
        }
        auto p=static_cast<std::byte*>(device.mapMemory(*hostMemory,0,Upload::capacity));
        upload=std::make_shared<Upload>(std::span(p,Upload::capacity),family?this:nullptr);
    }
    ~RailwayBuffers() override {
        upload->retire();
        device.unmapMemory(*hostMemory);
    }
    void copy(size_t index,std::span<const Range> dirty) override {
        auto& slot=slots[index];
        // An unpublished frame can leave a signaled binary semaphore behind.
        if(!slot.consumed.exchange(false)) slot.visible=device.createSemaphoreUnique({});
        device.resetFences(*slot.fence);
        auto cmd=*slot.commands;
        cmd.reset();
        cmd.begin({vk::CommandBufferUsageFlagBits::eOneTimeSubmit});
        for(auto region:dirty)
            cmd.copyBuffer(*host,*local,vk::BufferCopy(region.offset,region.offset,region.bytes));
        cmd.end();
        queue.submit(vk::SubmitInfo(0,nullptr,nullptr,1,&cmd,1,&*slot.visible),*slot.fence);
    }
    bool complete(size_t index) const override {
        return vkGetFenceStatus(device,*slots[index].fence)==VK_SUCCESS;
    }
    void draw(vk::CommandBuffer command,const Slice& slice) const {
        if(slice.generation!=upload->generation) return;
        auto range=[&](const auto& data) {
            if(!data.count) return;
            command.bindVertexBuffers(0,vertices(),vk::DeviceSize(data.offset));
            command.draw(data.count,1,0,0);
        };
        if(slice.scenery) range(*slice.scenery);
        range(slice);
    }
    // Render-thread only, exactly once per newly consumed transfer.
    vk::Semaphore acquire(const Slice& slice) {
        if(!local || slice.generation!=upload->generation) return {};
        auto& slot=slots.at(slice.index);
        if(slot.consumed.exchange(true)) return {};
        return *slot.visible;
    }
};
}
