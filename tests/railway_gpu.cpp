#include "railway_fixture.hpp"
#include "railway/runtime.hpp"
#include "render/railway_upload.hpp"
#include "common/frame_monitor.hpp"
#include "workshop/scene_units.hpp"
#include <fstream>
#include <functional>
#include <iostream>

using namespace SimulatorSandbox;

namespace {
using namespace trains;
using Clock=std::chrono::steady_clock;
double ms(Clock::time_point start) {
    return std::chrono::duration<double,std::milli>(Clock::now()-start).count();
}
double cpuMs() {
    return performance::workerCounters().cpu_ns*1e-6;
}
void check(bool good,const char* message) {
    if(!good) throw std::runtime_error(message);
}
template<class F> void eventually(F predicate) {
    auto begin=Clock::now();
    while(!predicate()) {
        check(ms(begin)<10000,"railway replay timed out");
        std::this_thread::sleep_for(std::chrono::microseconds(200));
    }
}

// Use the engine's exact range bindings, with a colourless pass for measuring
// vertex fetch, triangle processing and coverage independently of the swapchain.
struct Probe {
    vk::Device device;
    vk::Queue queue;
    vk::UniqueRenderPass pass;
    vk::UniqueFramebuffer target;
    vk::UniquePipelineLayout layout;
    vk::UniquePipeline pipeline;
    vk::UniqueCommandPool pool;
    vk::UniqueCommandBuffer command;
    vk::UniqueQueryPool pixels,times;
    vk::UniqueFence fence;
    bool validation;
    double period;
    uint64_t mask;
    static constexpr vk::Extent2D extent{320,180};

    Probe(vk::PhysicalDevice adapter,vk::Device dev,uint32_t family,bool validate):
        device(dev),queue(dev.getQueue(family,0)),validation(validate) {
        vk::SubpassDescription subpass;
        pass=device.createRenderPassUnique({{},0,nullptr,1,&subpass});
        target=device.createFramebufferUnique({{},*pass,0,nullptr,extent.width,extent.height,1});
        vk::PushConstantRange range(vk::ShaderStageFlagBits::eVertex,0,16);
        layout=device.createPipelineLayoutUnique({{},0,nullptr,1,&range});
        auto shader=[&](const char* path) {
            std::ifstream in(path,std::ios::binary|std::ios::ate);
            check(in.good(),"missing railway probe shader");
            std::vector<uint32_t> code(size_t(in.tellg())/4);
            in.seekg(0);
            in.read(reinterpret_cast<char*>(code.data()),code.size()*4);
            return device.createShaderModuleUnique({{},code.size()*4,code.data()});
        };
        auto vs=shader("railway_probe.vert.spv"),fs=shader("railway_probe.frag.spv");
        vk::PipelineShaderStageCreateInfo stages[]={
            {{},vk::ShaderStageFlagBits::eVertex,*vs,"main"},{{},vk::ShaderStageFlagBits::eFragment,*fs,"main"}};
        vk::VertexInputBindingDescription binding(0,sizeof(SceneVertex),vk::VertexInputRate::eVertex);
        vk::VertexInputAttributeDescription position(0,0,vk::Format::eR32G32B32Sfloat,0);
        vk::PipelineVertexInputStateCreateInfo inputs({},1,&binding,1,&position);
        vk::PipelineInputAssemblyStateCreateInfo assembly({},vk::PrimitiveTopology::eTriangleList);
        vk::Viewport viewport(0,0,extent.width,extent.height,0,1);
        vk::Rect2D rect({0,0},extent);
        vk::PipelineViewportStateCreateInfo view({},1,&viewport,1,&rect);
        vk::PipelineRasterizationStateCreateInfo raster;
        raster.lineWidth=1;
        vk::PipelineMultisampleStateCreateInfo samples;
        vk::GraphicsPipelineCreateInfo info({},2,stages,&inputs,&assembly,nullptr,&view,&raster,&samples,
                                            nullptr,nullptr,nullptr,*layout,*pass);
        pipeline=device.createGraphicsPipelineUnique({},info).value;
        pool=device.createCommandPoolUnique({vk::CommandPoolCreateFlagBits::eResetCommandBuffer,family});
        auto cmds=device.allocateCommandBuffersUnique({*pool,vk::CommandBufferLevel::ePrimary,1});
        command=std::move(cmds.front());
        fence=device.createFenceUnique({});
        pixels=device.createQueryPoolUnique({{},vk::QueryType::eOcclusion,1});
        auto bits=adapter.getQueueFamilyProperties()[family].timestampValidBits;
        if(bits) {
            period=adapter.getProperties().limits.timestampPeriod*1e-6;
            mask=~uint64_t{}>>(64-bits);
            times=device.createQueryPoolUnique({{},vk::QueryType::eTimestamp,2});
        }
    }
    struct Sample {double render,gpu; uint64_t covered;};
    Sample run(RailwayBuffers& buffers,const Slice* slice,Vec focus,
               const std::function<void()>& whilePending={}) {
        vk::UniqueSemaphore gate;
        if(validation && whilePending) {
            vk::SemaphoreTypeCreateInfo timeline(vk::SemaphoreType::eTimeline);
            gate=device.createSemaphoreUnique(vk::SemaphoreCreateInfo{}.setPNext(&timeline));
        }
        auto cmd=*command;
        device.resetFences(*fence);
        cmd.reset();
        cmd.begin({vk::CommandBufferUsageFlagBits::eOneTimeSubmit});
        cmd.resetQueryPool(*pixels,0,1);
        if(times) {
            cmd.resetQueryPool(*times,0,2);
            cmd.writeTimestamp(vk::PipelineStageFlagBits::eTopOfPipe,*times,0);
        }
        cmd.beginRenderPass({*pass,*target,{{0,0},extent}},vk::SubpassContents::eInline);
        cmd.beginQuery(*pixels,0,{});
        cmd.bindPipeline(vk::PipelineBindPoint::eGraphics,*pipeline);
        constexpr auto u=test_stand::unitsPerMeter;
        float camera[]={float(focus.x)*u,float(focus.y)*u,float(focus.z)*u,70*u};
        cmd.pushConstants(*layout,vk::ShaderStageFlagBits::eVertex,0,16,camera);
        auto start=cpuMs();
        if(slice) buffers.draw(cmd,*slice);
        auto semaphore=slice?buffers.acquire(*slice):vk::Semaphore{};
        double render=cpuMs()-start;
        cmd.endQuery(*pixels,0);
        cmd.endRenderPass();
        if(times) cmd.writeTimestamp(vk::PipelineStageFlagBits::eBottomOfPipe,*times,1);
        cmd.end();
        // The extra timeline wait is test-only. Hold graphics until the
        // worker submits its next slot, even on a very fast GPU.
        vk::Semaphore waits[]={gate?*gate:semaphore,semaphore};
        vk::PipelineStageFlags stages[]={vk::PipelineStageFlagBits::eVertexInput,vk::PipelineStageFlagBits::eVertexInput};
        uint32_t n=uint32_t(bool(gate))+uint32_t(bool(semaphore));
        uint64_t values[]={1,0};
        vk::TimelineSemaphoreSubmitInfo timeline(n,values);
        vk::SubmitInfo submission(n,waits,stages,1,&cmd);
        if(gate) submission.setPNext(&timeline);
        queue.submit(submission,*fence);
        if(whilePending) {
            auto release=[&]{if(gate) device.signalSemaphore({*gate,1});};
            try {whilePending();}
            catch(...) {release(); device.waitIdle(); throw;}
            release();
        }
        check(device.waitForFences(*fence,true,10000000000ull)==vk::Result::eSuccess,"graphics timeout");
        auto read=[&](vk::QueryPool pool,uint32_t n,uint64_t* out) {
            check(device.getQueryPoolResults(pool,0,n,n*8,out,8,vk::QueryResultFlagBits::e64)==vk::Result::eSuccess,
                  "missing railway metrics");
        };
        uint64_t stamps[2],covered;
        read(*pixels,1,&covered);
        if(times) read(*times,2,stamps);
        return {render,times?((stamps[1]-stamps[0])&mask)*period:-1,covered};
    }
};

struct Samples {
    std::vector<double> data;
    double p95() {
        std::ranges::sort(data);
        return data.at(size_t(std::ceil(data.size()*.95))-1);
    }
};
double resident() {return performance::residentMiB().value_or(NAN);}
std::shared_ptr<const Slice> replay(RailwayBuffers& buffers,Probe& probe,int count,
                                    const std::shared_ptr<const Slice>& stale) {
    railway_fixture::District district(false);
    auto& track=district.track;
    Simulation::Input input;
    input.network=std::make_shared<Network>(graph(track),track.curves,track.turnouts,track.contacts);
    input.upload=buffers.upload;
    RailwayWorker worker;
    std::shared_ptr<const Simulation::Visual> frame;
    auto& upload=*input.upload;
    if(stale) {
        check(!stale->ready() && !buffers.acquire(*stale),"old device transfer accepted");
        check(probe.run(buffers,stale.get(),{-205,0,15}).covered==0,"old device slice drew");
    }
    uint64_t tick=0;
    auto submit=[&] {
        input.utc+=1./60;
        tick+=2;
        auto start=cpuMs();
        worker.submit(input,1./60);
        return cpuMs()-start;
    };
    auto receive=[&] {
        // Pace the harness outside measured regions. The engine consumes the
        // latest compatible publication once per frame without polling.
        eventually([&]{auto f=worker.frame(input.revision);return f && f->tick==tick;});
        auto start=cpuMs();
        frame=worker.frame(input.revision);
        return cpuMs()-start;
    };
    auto next=[&] {
        auto main=submit();
        return main+receive();
    };
    // Serve the departure dwell outside visual range. Start the camera pass
    // with an accelerating train, so each detail mode exercises its integrator.
    input.eye={5000,0,15};
    input.revision=1;
    for(int second=1;second<=12;++second) {
        input.utc=second;
        worker.submit(input,1);
        tick+=120;
        eventually([&]{auto f=worker.frame(1);return f && f->tick==tick;});
    }
    input.eye={-205,0,15};
    std::array<std::shared_ptr<const Slice>,3> held;
    next();
    held[0]=frame->slice;
    check(held[0] && held[0]->ready(),"transfer published prematurely");
    // Wait only for CPU submission here. Transfer completion may depend on
    // graphics progress when the test stages on a single software queue.
    auto overlap=probe.run(buffers,held[0].get(),input.eye,[&] {
        auto before=upload.bytes.load();
        submit();
        eventually([&]{return upload.bytes>before;});
    });
    check(overlap.covered>0,"empty train during overlap");
    receive();
    held[1]=frame->slice;
    next();
    held[2]=frame->slice;
    for(auto& lease:held) check(lease && lease->ready(),"transfer published prematurely");
    check(probe.run(buffers,held[0].get(),input.eye).covered>0,"duplicate semaphore wait");
    ++input.revision;
    auto initialDrops=upload.dropped.load();
    worker.submit(input,1./60);
    tick+=2;
    eventually([&]{return upload.dropped>initialDrops;});
    check(worker.control()->tick==tick && !worker.frame(2),"stale rendering or stalled safety");
    check(!worker.control(1) && worker.control(2) && worker.control(2)->atlas.train,
          "stale or stalled railway atlas");
    held={};
    std::cout<<"stalled_frames="<<upload.dropped-initialDrops<<" safety_tick="<<worker.control()->tick<<'\n';
    for(auto mode:{"baseline","near","far","point"}) {
        Samples main,render,gpu,physics,geometry;
        bool baseline=std::string_view(mode)=="baseline";
        auto level=std::string_view(mode)=="far"?Train::Detail::far:
                   std::string_view(mode)=="point"?Train::Detail::point:Train::Detail::near;
        uint64_t before=0,dropped=0,steps=0;
        double memory=0,halfway=0;
        auto updates=[&] {return baseline?uint64_t{}:frame->bodySteps+frame->pointSteps+frame->farSteps;};
        for(int i=-12;i<count;++i) {
            if(i==0) {before=upload.bytes;memory=resident();dropped=upload.dropped;steps=updates();}
            if(i==count/2) halfway=resident();
            double x=-205+10*std::sin(i*.1);
            input.eye={x,level==Train::Detail::near?20.:level==Train::Detail::far?300.:5000.,12};
            auto cpu=baseline?0.:next();
            if(!baseline) check(frame->detail==level,"camera LOD");
            auto sample=probe.run(buffers,baseline?nullptr:frame->slice.get(),{x,0,0});
            if(!baseline && level==Train::Detail::near) check(sample.covered>0,"empty near frame");
            if(i<0) continue;
            main.data.push_back(cpu);
            render.data.push_back(sample.render);
            gpu.data.push_back(sample.gpu);
            physics.data.push_back(baseline?0:frame->simulationMs);
            geometry.data.push_back(baseline?0:frame->geometryMs);
        }
        auto bytes=upload.bytes-before;
        if(level==Train::Detail::point) check(!bytes,"hidden geometry uploaded");
        std::cout<<mode<<" p95_ms main="<<main.p95()<<" render="<<render.p95()<<" simulation="<<physics.p95()
            <<" geometry="<<geometry.p95()<<" gpu="<<gpu.p95()<<" bytes/frame="<<bytes/count
            <<" updates="<<updates()-steps<<" drops="<<upload.dropped-dropped
            <<" rss_delta_MiB="<<resident()-memory<<" latter_half_MiB="<<resident()-halfway<<'\n';
    }
    input.eye={-205,0,15};
    next();
    check(bool(frame->slice),"no device retirement sample");
    return frame->slice;
}

std::atomic_uint errors=0;
VKAPI_ATTR VkBool32 VKAPI_CALL report(VkDebugUtilsMessageSeverityFlagBitsEXT severity,
                                      VkDebugUtilsMessageTypeFlagsEXT,
                                      const VkDebugUtilsMessengerCallbackDataEXT* data,void*) {
    if(severity&VK_DEBUG_UTILS_MESSAGE_SEVERITY_ERROR_BIT_EXT) ++errors;
    std::cerr<<data->pMessage<<'\n';
    return VK_FALSE;
}
struct ValidationLog {
    vk::Instance instance;
    VkDebugUtilsMessengerEXT handle{};
    ~ValidationLog() {
        if(handle) reinterpret_cast<PFN_vkDestroyDebugUtilsMessengerEXT>(
            instance.getProcAddr("vkDestroyDebugUtilsMessengerEXT"))(instance,handle,nullptr);
    }
};
}
int main(int argc,char** argv) try {
    bool validate=argc>3 && std::string_view(argv[3])=="--validate";
    check(argc<=3 || (argc==4 && validate),"usage: railway_gpu_tests [samples [runs [--validate]]]");
    const char* layers[]={"VK_LAYER_KHRONOS_validation"};
    const char* extensions[]={VK_EXT_VALIDATION_FEATURES_EXTENSION_NAME,VK_EXT_DEBUG_UTILS_EXTENSION_NAME};
    auto sync=vk::ValidationFeatureEnableEXT::eSynchronizationValidation;
    vk::ValidationFeaturesEXT features(1,&sync);
    vk::InstanceCreateInfo info;
    vk::ApplicationInfo app;
    app.apiVersion=VK_API_VERSION_1_2;
    if(validate) info.setPApplicationInfo(&app).setPEnabledLayerNames(layers)
                     .setPEnabledExtensionNames(extensions).setPNext(&features);
    auto instance=vk::createInstanceUnique(info);
    ValidationLog log{*instance};
    if(validate) {
        VkDebugUtilsMessengerCreateInfoEXT config{};
        config.sType=VK_STRUCTURE_TYPE_DEBUG_UTILS_MESSENGER_CREATE_INFO_EXT;
        config.messageSeverity=VK_DEBUG_UTILS_MESSAGE_SEVERITY_WARNING_BIT_EXT | VK_DEBUG_UTILS_MESSAGE_SEVERITY_ERROR_BIT_EXT;
        config.messageType=VK_DEBUG_UTILS_MESSAGE_TYPE_VALIDATION_BIT_EXT | VK_DEBUG_UTILS_MESSAGE_TYPE_PERFORMANCE_BIT_EXT;
        config.pfnUserCallback=report;
        auto create=reinterpret_cast<PFN_vkCreateDebugUtilsMessengerEXT>(instance->getProcAddr("vkCreateDebugUtilsMessengerEXT"));
        check(create && create(*instance,&config,nullptr,&log.handle)==VK_SUCCESS,"cannot monitor Vulkan validation");
    }
    bool tested=false;
    for(auto adapter:instance->enumeratePhysicalDevices()) {
        auto families=adapter.getQueueFamilyProperties();
        for(uint32_t graphics=0;graphics<families.size();++graphics) {
            if(!(families[graphics].queueFlags&vk::QueueFlagBits::eGraphics)) continue;
            auto dedicated=transferFamily(adapter);
            auto count=argc>1?std::clamp(std::stoi(argv[1]),1,180):6;
            auto runs=argc>2?std::clamp(std::stoi(argv[2]),1,10):1;
            std::cout<<adapter.getProperties().deviceName.data()<<" samples="<<count<<"\n";
            std::shared_ptr<const Slice> previous;
            std::shared_ptr<Upload> retired;
            // Recreate each mode in place under validation, in addition to
            // the normal mapped-to-staged transition.
            for(bool stage:{false,true}) for(int epoch=0;epoch<(validate?2:1);++epoch) {
                float priority=1;
                std::vector<vk::DeviceQueueCreateInfo> queues{{{},graphics,1,&priority}};
                if(stage && dedicated) queues.emplace_back(vk::DeviceQueueCreateFlags{},*dedicated,1,&priority);
                vk::DeviceCreateInfo deviceInfo({},uint32_t(queues.size()),queues.data());
                vk::PhysicalDeviceTimelineSemaphoreFeatures timeline(true);
                if(validate) deviceInfo.setPNext(&timeline);
                auto device=adapter.createDeviceUnique(deviceInfo);
                // Only the test serializes staging on the graphics queue when no
                // independent family exists. Production selects the mapped path.
                std::optional<uint32_t> family;
                if(stage) family=dedicated.value_or(graphics);
                RailwayBuffers buffers(adapter,*device,graphics,family);
                Probe probe(adapter,*device,graphics,validate);
                check(!previous || previous->generation!=buffers.upload->generation,"device reused generation");
                if(retired) {
                    SceneVertex vertex{};
                    check(!retired->put(std::span(&vertex,1)),"retired mapping accepted an upload");
                }
                retired=buffers.upload;
                std::cout<<(stage?(dedicated?"dedicated":"staged single queue"):"mapped")
                         <<" capacity="<<Upload::capacity*(stage?2:1)<<'\n';
                try {
                    for(int i=0;i<runs;++i) {
                        auto last=replay(buffers,probe,count,previous);
                        std::cout<<"pass="<<i+1<<" rss_MiB="<<resident()<<'\n';
                        previous.reset();
                        if(i==runs-1) previous=std::move(last);
                    }
                } catch(...) {device->waitIdle(); throw;}
                device->waitIdle();
            }
            check(!previous->ready(),"destroyed device still ready");
            tested=true;
            break;
        }
        if(tested && !validate) break;
    }
    if(validate) std::cout<<"synchronization_validation_errors="<<errors.load()<<'\n';
    if(errors) return 1;
    return tested?0:77;
} catch(const vk::IncompatibleDriverError&) {
    return 77;
} catch(const std::exception& e) {
    std::cerr<<e.what()<<'\n';
    return 1;
}
