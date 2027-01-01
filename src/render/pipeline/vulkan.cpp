#include "vulkan.hpp"

void SimulatorSandbox::forward_plus::recordCull(vk::CommandBuffer command,vk::Pipeline pipeline,vk::PipelineLayout layout,
                              vk::DescriptorSet set,const Grid& grid,bool clouds) {
    if(!grid.blocks) return;
    command.bindPipeline(vk::PipelineBindPoint::eCompute,pipeline);
    command.bindDescriptorSets(vk::PipelineBindPoint::eCompute,layout,0,set,{});
    command.dispatch(grid.slabs()+(clouds ? cloudSamples/32 : 0),grid.blocks,1);
    const vk::MemoryBarrier ready(vk::AccessFlagBits::eShaderWrite,vk::AccessFlagBits::eShaderRead);
    command.pipelineBarrier(vk::PipelineStageFlagBits::eComputeShader,
                            vk::PipelineStageFlagBits::eFragmentShader,{},ready,{},{});
}
