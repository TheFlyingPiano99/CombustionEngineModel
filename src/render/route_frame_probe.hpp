#pragma once
#include "common/image.hpp"
#include "common/geometry.hpp"
#include <vulkan/vulkan.hpp>
#include <filesystem>
#include <fstream>

namespace SimulatorSandbox {

// Optional fixed-camera readback for the hidden route comparison. Copy
// before present and read after the existing submission fence. No desktop
// capture or extra wait is needed, even for consecutive frames.
struct RouteFrameProbe {
    std::filesystem::path directory;
    vk::UniqueDeviceMemory memory;
    vk::UniqueBuffer buffer;
    std::vector<vk::Image> images;
    vk::Extent2D extent{};
    std::string file;
    unsigned liveFrames=0;
    unsigned pressureDeferrals=0;
#ifdef ENGINE_ROUTE_PREVIEW
    struct View {
        std::shared_ptr<const route_inspection::Snapshot> fixture;
        Vector3 eye,forward;
        std::string name;
    };
    std::vector<View> views;
    size_t view=0;
    void loadCases(const std::filesystem::path& root);
#endif
    bool enabled() const {return !directory.empty();}
    bool terrainOnly() const {return enabled() && liveFrames==4;}

    // Deny the first allocation for two independent reasons before
    // allowing the same candidate to proceed on the next frame.
    void constrain(std::uint64_t& host,std::uint64_t& device) {
        // The scheduler may replace queued requests before any worker
        // claims them. Count actual completions on the submission thread.
        if(!enabled() || pressureDeferrals>=2) return;
        if(pressureDeferrals==0) host=0;
        else device=0;
    }

    void save(vk::Device device,const std::filesystem::path& compare={}) {
        if(file.empty()) return;
        const auto count=size_t(extent.width)*extent.height;
        auto* src=static_cast<const Color*>(device.mapMemory(*memory,0,4*count));
        std::vector<Color> pixels(src,src+count);
        device.unmapMemory(*memory);
        for(auto& c:pixels) {std::swap(c.r,c.b);c.a=255;}
        if (!media::writePng(file.c_str(), int(extent.width), int(extent.height), pixels.data()))
            throw std::runtime_error("Cannot save route frame");
        file.clear();
        if(!compare.empty()) {
            std::ifstream input(compare,std::ios::binary);
            if(!input) throw std::runtime_error("Missing reference capture");
            const std::vector<unsigned char> png{std::istreambuf_iterator<char>(input),{}};
            const auto prior=media::decodeImage(png);
            if(!prior.pixels || prior.width!=int(extent.width) || prior.height!=int(extent.height))
                throw std::runtime_error("Reference capture extent changed");
            static_assert(sizeof(Color)==4);
            const auto* bytes=reinterpret_cast<const unsigned char*>(pixels.data());
            int error=0;
            for(size_t i=0;i<4*count;++i) error=std::max(error,std::abs(int(bytes[i])-prior.pixels[i]));
            std::fprintf(stderr,"[capture] max_channel_delta=%d\n",error);
            if(error>1) throw std::runtime_error("Reference capture exceeded one code value");
        }
    }

    void capture(vk::CommandBuffer cmd,unsigned index,std::uint64_t frame,bool live,size_t pending,size_t cuts) {
        if(!enabled() || liveFrames>=5 || (!live && !pending && !terrainOnly())) return;
        const std::string stage=terrainOnly() ? "terrain" : live ? "published" : "upload";
        file=(directory/(std::to_string(frame)+"-"+stage+".png")).string();
        std::fprintf(stderr,"[route-frame] frame=%llu stage=%s pending_bytes=%zu cut_strokes=%zu\n",
            static_cast<unsigned long long>(frame),stage.c_str(),pending,cuts);
        readback(cmd,index);
        if(live || terrainOnly()) ++liveFrames;
    }

    void readback(vk::CommandBuffer cmd,unsigned index) {
        using Stage=vk::PipelineStageFlagBits;
        using Access=vk::AccessFlagBits;
        using Layout=vk::ImageLayout;
        constexpr auto colour=vk::ImageAspectFlagBits::eColor;
        const auto src=images.at(index);
        const vk::ImageMemoryBarrier read(Access::eColorAttachmentWrite,Access::eTransferRead,
            Layout::ePresentSrcKHR,Layout::eTransferSrcOptimal,VK_QUEUE_FAMILY_IGNORED,VK_QUEUE_FAMILY_IGNORED,
            src,{colour,0,1,0,1});
        cmd.pipelineBarrier(Stage::eColorAttachmentOutput,Stage::eTransfer,{},{},{},read);
        const vk::BufferImageCopy copy(0,0,0,{colour,0,0,1},{0,0,0},{extent.width,extent.height,1});
        cmd.copyImageToBuffer(src,Layout::eTransferSrcOptimal,*buffer,copy);
        const vk::ImageMemoryBarrier present(Access::eTransferRead,{},Layout::eTransferSrcOptimal,
            Layout::ePresentSrcKHR,VK_QUEUE_FAMILY_IGNORED,VK_QUEUE_FAMILY_IGNORED,src,{colour,0,1,0,1});
        const vk::MemoryBarrier host(Access::eTransferWrite,Access::eHostRead);
        cmd.pipelineBarrier(Stage::eTransfer,Stage::eHost|Stage::eBottomOfPipe,{},host,{},present);
    }
};

} // namespace SimulatorSandbox
