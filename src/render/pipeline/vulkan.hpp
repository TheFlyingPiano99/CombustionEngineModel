#pragma once
#include "lighting.hpp"
#include <vulkan/vulkan.hpp>

namespace SimulatorSandbox::forward_plus {
// Bindings 0, 9 and 10 must refer to the same frame. With no blocks,
// lighting.glsl uses analytic cloud transmission and never reads the masks.
void recordCull(vk::CommandBuffer command,vk::Pipeline pipeline,vk::PipelineLayout layout,
                vk::DescriptorSet set,const Grid& grid,bool clouds);
}
