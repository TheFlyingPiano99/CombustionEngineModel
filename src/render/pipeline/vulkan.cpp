#include "vulkan.hpp"
#include <stdexcept>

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

namespace SimulatorSandbox::render {
bool cloudDispatch(const Environment& env) {
    const auto c=env.clouds;
    return env.source.z>.12f && (c.x>0 || c.y>0 || c.z>0);
}

void recordLighting(vk::CommandBuffer command,vk::Pipeline pipeline,vk::PipelineLayout layout,
                    vk::DescriptorSet set,const RenderFrame& frame) {
    forward_plus::recordCull(command,pipeline,layout,set,frame.camera.clusters.grid,cloudDispatch(frame.environment));
}

void prepareDepth(vk::CommandBuffer command,const DepthTargets& targets,const DepthPlan& plan) {
    // All subresources of a sampled view must have a valid layout.
    const auto capacity=uint32_t(targets.layers.size());
    if(plan.layers>=capacity) return;
    const vk::ImageMemoryBarrier readable({},vk::AccessFlagBits::eShaderRead,vk::ImageLayout::eUndefined,
        vk::ImageLayout::eDepthStencilReadOnlyOptimal,VK_QUEUE_FAMILY_IGNORED,VK_QUEUE_FAMILY_IGNORED,
        targets.fleet,{vk::ImageAspectFlagBits::eDepth,0,1,plan.layers,capacity-plan.layers});
    command.pipelineBarrier(vk::PipelineStageFlagBits::eTopOfPipe,vk::PipelineStageFlagBits::eFragmentShader,
                            {},{},{},readable);
}

namespace {
constexpr auto graphics=vk::PipelineBindPoint::eGraphics;
constexpr auto stages=vk::ShaderStageFlagBits::eVertex | vk::ShaderStageFlagBits::eFragment;

// Both views use the original buffer offsets and winding. Depth ranges
// include only raised surfaces and structures selected by the uploader.
void recordGround(vk::CommandBuffer cmd,const SceneBindings& gpu,const FrameGeometry& geometry,
                  const GroundDraw& draw,const SceneHooks* hooks=nullptr,bool nearField=false) {
    if(!draw.routes.count && !draw.terrain.count) return;
    if(hooks) hooks->checkpoint(nearField?8:10);
    const auto routes=std::span(geometry.routes).subspan(draw.routes.first,draw.routes.count);
    using Kind=RouteDraw::Kind;
    bool prisms=false;
    const RouteBinding* previous=nullptr;
    for(const auto& batch:routes) {
        const auto& binding=gpu.routes[batch.binding];
        if(binding.mesh!=batch.mesh) throw std::logic_error("Stale route buffer binding");
        const bool prism=batch.kind==Kind::prism;
        if(prism!=prisms) {
            cmd.bindPipeline(graphics,prism ? (hooks ? gpu.prism : gpu.prismDepth)
                                            : (hooks ? gpu.opaque : gpu.common.pipeline));
            prisms=prism;
            previous=nullptr;
        }
        if(previous!=&binding) {
            cmd.bindVertexBuffers(0,binding.buffer,prism ? binding.prisms : vk::DeviceSize(0));
            if(!prism) cmd.bindIndexBuffer(binding.buffer,binding.indices,vk::IndexType::eUint32);
            previous=&binding;
        }
        const auto [first,count]=batch.vertices;
        if(batch.kind==Kind::pavement) cmd.drawIndexed(count,batch.instances.count,first,0,batch.instances.first);
        else cmd.draw(count,batch.instances.count,first,batch.instances.first);
    }
    if(hooks) {
        hooks->checkpoint(nearField?9:11);
        cmd.bindPipeline(graphics,gpu.terrain);
    } else if(prisms) cmd.bindPipeline(graphics,gpu.common.pipeline);
    if(!draw.terrain.count) return;
    cmd.bindVertexBuffers(0,gpu.ground,vk::DeviceSize(0));
    if(gpu.indexed) cmd.bindIndexBuffer(gpu.ground,gpu.terrainIndices,vk::IndexType::eUint32);
    // Water is first on equal depth. Shadows use only the solid ground.
    const bool water=hooks && geometry.scene.water;
    for(auto [first,count]:std::span(geometry.scene.terrain).subspan(draw.terrain.first,draw.terrain.count)) {
        if(gpu.indexed) cmd.drawIndexed(count,water?2:1,first,0,water?1:0);
        else cmd.draw(count,water?2:1,first,water?1:0);
    }
}

void recordScenery(vk::CommandBuffer cmd,const SceneBindings& gpu,const FrameGeometry& geometry,size_t group) {
    const auto& scene=geometry.scene;
    const auto& buffers=gpu.scenery;
    const bool depth=group>=2;
    const auto& vehicles=scene.vehicles[group];
    const auto& models=geometry.scenery[group];
    const auto& crowns=scene.crowns[group];
    const bool leaves=group==0 && scene.leafCount;
    if(vehicles.empty() && models.empty() && crowns.empty() && !leaves) return;
    if(depth) cmd.bindDescriptorSets(graphics,gpu.common.layout,0,gpu.lights,{});
    cmd.bindVertexBuffers(0,buffers.models,vk::DeviceSize(0));
    cmd.bindIndexBuffer(buffers.indices,0,vk::IndexType::eUint32);
    vk::Pipeline bound{};
    const auto bind=[&](vk::Pipeline pipeline) {
        if(bound==pipeline) return;
        cmd.bindPipeline(graphics,pipeline);
        bound=pipeline;
    };
    if(!vehicles.empty()) cmd.bindVertexBuffers(1,buffers.traffic,vk::DeviceSize(0));
    for(const auto& draw:vehicles) {
        bind(depth ? buffers.vehicleDepth : draw.card ? buffers.solid : buffers.vehicle);
        cmd.drawIndexed(draw.indices.count,draw.instances.count,draw.indices.first,0,draw.instances.first);
    }
    if(!models.empty()) cmd.bindVertexBuffers(1,buffers.instances,vk::DeviceSize(0));
    for(const auto& draw:models) {
        using Kind=InstanceDraw::Kind;
        const bool plant=draw.kind==Kind::plant;
        bind(depth ? (plant ? buffers.plantDepth : buffers.solidDepth)
                   : (plant ? buffers.plant : draw.kind==Kind::grass ? buffers.grass : buffers.solid));
        const auto model=draw.mesh.slot;
        cmd.drawIndexed(buffers.sizes[model],draw.instances.count,buffers.starts[model],0,draw.instances.first);
    }
    for(const auto& crown:crowns) {
        bind(depth ? buffers.canopyDepth : buffers.canopy);
        cmd.bindVertexBuffers(0,buffers.blades,vk::DeviceSize(crown.blades));
        cmd.bindVertexBuffers(1,buffers.instances,vk::DeviceSize(crown.trees));
        for(uint32_t first=0;first<crown.count;first+=ScenePlan::crownGroup) {
            const auto count=std::min(ScenePlan::crownGroup,crown.count-first);
            cmd.drawIndexed(6*count,crown.retained,scene.crownIndices,int32_t(first*4),0);
        }
    }
    if(leaves) {
        cmd.bindVertexBuffers(0,buffers.models,vk::DeviceSize(0));
        bind(buffers.plant);
        cmd.bindVertexBuffers(1,buffers.leaves,vk::DeviceSize(0));
        cmd.drawIndexed(scene.leaves.count,scene.leafCount,scene.leaves.first,0,0);
    }
}

void drawUi(vk::CommandBuffer command,const UiBindings& ui,vk::Pipeline pipeline,const Overlay& draw) {
    if(!draw.count) return;
    const auto matrix=MatrixToFloatV(draw.transform);
    command.bindPipeline(graphics, pipeline);
    command.bindVertexBuffers(0, ui.vertices, vk::DeviceSize(0));
    command.bindDescriptorSets(graphics, ui.layout, 0, ui.textures[0], {});
    command.pushConstants(ui.layout, vk::ShaderStageFlagBits::eVertex, 0, sizeof(matrix), &matrix);
    command.draw(draw.count,1,draw.first,0);
}

void drawInventory(vk::CommandBuffer command,const UiBindings& ui,const RenderFrame& frame) {
    command.bindPipeline(graphics,ui.inventory);
    render::TextureId texture{};
    render::MeshId mesh{};
    for(const auto& item:frame.geometry.inventory) {
        if(mesh!=item.mesh) {
            mesh=item.mesh;
            command.bindVertexBuffers(0,mesh.slot ? ui.compass : ui.vertices,vk::DeviceSize(0));
        }
        if(texture!=item.texture) {
            texture=item.texture;
            command.bindDescriptorSets(graphics,ui.items,0,ui.textures.at(texture.slot),{});
        }
        command.pushConstants(ui.items,vk::ShaderStageFlagBits::eVertex,0,sizeof(ItemTransform),&item.transform);
        command.draw(item.vertices.count,1,item.vertices.first,0);
    }
}

void recordCharacter(vk::CommandBuffer cmd,const SceneBindings& gpu,const RenderFrame& frame) {
    const auto& parts=frame.geometry.character;
    if(parts.empty()) return;
    const auto& common=gpu.common;
    const auto& camera=frame.geometry.scene.nearView.camera;
    const auto projection=MatrixToFloatV(frame.camera.nearProjection);
    auto eye=camera.eye;
    eye.w=frame.camera.nearPlane;
    cmd.bindVertexBuffers(0,common.skin,vk::DeviceSize(0));
    cmd.bindIndexBuffer(common.indices,0,vk::IndexType::eUint32);
    cmd.bindPipeline(graphics,gpu.character);
    cmd.bindDescriptorSets(graphics,common.characterLayout,1,gpu.lights,{});
    for(const auto& part:parts) {
        cmd.bindDescriptorSets(graphics,common.characterLayout,0,gpu.materials[part.material.slot],{});
        const CharacterPush push{projection,eye,part.base,part.shade,part.emissive};
        cmd.pushConstants(common.characterLayout,stages,0,sizeof(push),&push);
        cmd.drawIndexed(part.indices.count,1,part.indices.first,0,0);
    }
    cmd.bindPipeline(graphics,gpu.outline);
    for(const auto& part:parts) {
        const auto c=part.outline;
        if(!(c.w>0)) continue;
        const CharacterPush push{projection,{eye.x,eye.y,eye.z,c.w},{},{c.x,c.y,c.z,0},{}};
        cmd.pushConstants(common.characterLayout,stages,0,sizeof(push),&push);
        cmd.drawIndexed(part.indices.count,1,part.indices.first,0,0);
    }
}
}

void recordScene(vk::CommandBuffer cmd,const SceneBindings& gpu,const RenderFrame& frame,const UiBindings& ui,const SceneHooks& hooks) {
    const auto& common=gpu.common;
    const auto& scene=frame.geometry.scene;
    const vk::Extent2D extent{frame.width,frame.height};
    const std::array clears{vk::ClearValue(vk::ClearColorValue(std::array{.55f,.70f,.85f,1.f})),
                            vk::ClearValue(vk::ClearDepthStencilValue(0,0))};
    // Reversed Z puts the near range above the far range. Neither view
    // samples the attachments, so both can share the original depth clear.
    cmd.beginRenderPass({gpu.pass,gpu.target,{{0,0},extent},clears},vk::SubpassContents::eInline);
    const auto world=[&](const WorldDraw& view,bool far) {
        if(frame.camera.globe) {
            hooks.checkpoint(7);
            hooks.timestamp(4);
            hooks.checkpoint(12);
            hooks.timestamp(5);
            return;
        }
        const float boundary=frame.camera.boundary;
        cmd.bindPipeline(graphics,gpu.opaque);
        cmd.bindDescriptorSets(graphics,common.layout,0,gpu.lights,{});
        cmd.bindVertexBuffers(0,common.vertices,common.offset);
        cmd.setViewport(0,vk::Viewport{0,0,float(frame.width),float(frame.height),
                                      far?0.f:boundary,far?boundary:1.f});
        cmd.pushConstants(common.layout,stages,0,sizeof(view.camera),&view.camera);
        if(!far) {
            const auto end=scene.opaque.count;
            uint32_t first=0;
            if(scene.hallCount) {
                if(scene.hallFirst) cmd.draw(scene.hallFirst,1,0,0);
                cmd.bindVertexBuffers(0,common.hall,vk::DeviceSize(0));
                cmd.draw(scene.hallCount,1,0,0);
                cmd.bindVertexBuffers(0,common.vertices,common.offset);
                first=scene.hallFirst;
            }
            if(end>first) cmd.draw(end-first,1,first,0);
            if(scene.trains[0].count || scene.trains[1].count) {
                hooks.measureRail(true);
                for(const auto& train:scene.trains) if(train.count) {
                    cmd.bindVertexBuffers(0,gpu.trains,vk::DeviceSize(train.offset));
                    cmd.draw(train.count,1,0,0);
                }
                cmd.bindVertexBuffers(0,common.vertices,common.offset);
                hooks.measureRail(false);
            }
            if(scene.afterTrain.count) cmd.draw(scene.afterTrain.count,1,scene.afterTrain.first,0);
        }
        if(!far) hooks.checkpoint(7);
        recordGround(cmd,gpu,frame.geometry,view.ground,&hooks,!far);
        if(!far) hooks.timestamp(4);
        hooks.checkpoint(far?13:12);
        recordScenery(cmd,gpu,frame.geometry,far?1:0);
        if(!far) hooks.timestamp(5);
    };
    if(!frame.camera.globe) world(scene.farView,true);
    hooks.timestamp(3);
    world(scene.nearView,false);
    recordCharacter(cmd,gpu,frame);
    for(size_t i=1;i+2<frame.overlays.size();++i) drawUi(cmd,ui,ui.panels,frame.overlays[i]);
    cmd.endRenderPass();
}


void recordMipUpload(vk::CommandBuffer upload,vk::Buffer staging,vk::Image image,
                     uint32_t width,uint32_t height,uint32_t levels) {
    const auto barrier = [&](uint32_t level, uint32_t count, vk::ImageLayout from, vk::ImageLayout to,
                             vk::AccessFlags fromAccess, vk::AccessFlags toAccess, vk::PipelineStageFlags fromStage,
                             vk::PipelineStageFlags toStage) {
        const vk::ImageMemoryBarrier transition(fromAccess, toAccess, from, to, VK_QUEUE_FAMILY_IGNORED,
                                                VK_QUEUE_FAMILY_IGNORED, image,
                                                {vk::ImageAspectFlagBits::eColor, level, count, 0, 1});
        upload.pipelineBarrier(fromStage, toStage, {}, {}, {}, transition);
    };
    using Layout = vk::ImageLayout;
    using Access = vk::AccessFlagBits;
    using Stage = vk::PipelineStageFlagBits;
    barrier(0, levels, Layout::eUndefined, Layout::eTransferDstOptimal, {}, Access::eTransferWrite,
            Stage::eTopOfPipe, Stage::eTransfer);
    upload.copyBufferToImage(staging, image, Layout::eTransferDstOptimal,
                             vk::BufferImageCopy(0, 0, 0, {vk::ImageAspectFlagBits::eColor, 0, 0, 1}, {0, 0, 0},
                                                 {width, height, 1}));
    int32_t w = int32_t(width), h = int32_t(height);
    for (uint32_t level = 1; level < levels; ++level) {
        barrier(level - 1, 1, Layout::eTransferDstOptimal, Layout::eTransferSrcOptimal, Access::eTransferWrite,
                Access::eTransferRead, Stage::eTransfer, Stage::eTransfer);
        const int32_t nw = std::max(1, w / 2), nh = std::max(1, h / 2);
        const vk::ImageBlit blit({vk::ImageAspectFlagBits::eColor, level - 1, 0, 1},
                                 {vk::Offset3D{0, 0, 0}, vk::Offset3D{w, h, 1}},
                                 {vk::ImageAspectFlagBits::eColor, level, 0, 1},
                                 {vk::Offset3D{0, 0, 0}, vk::Offset3D{nw, nh, 1}});
        upload.blitImage(image, Layout::eTransferSrcOptimal, image, Layout::eTransferDstOptimal,
                         blit, vk::Filter::eLinear);
        barrier(level - 1, 1, Layout::eTransferSrcOptimal, Layout::eShaderReadOnlyOptimal, Access::eTransferRead,
                Access::eShaderRead, Stage::eTransfer, Stage::eFragmentShader);
        w = nw;
        h = nh;
    }
    barrier(levels - 1, 1, Layout::eTransferDstOptimal, Layout::eShaderReadOnlyOptimal, Access::eTransferWrite,
            Access::eShaderRead, Stage::eTransfer, Stage::eFragmentShader);
}

void recordUpload(vk::CommandBuffer cmd,const TextureUpload& upload) {
    using Layout=vk::ImageLayout;
    using Access=vk::AccessFlagBits;
    using Stage=vk::PipelineStageFlagBits;
    constexpr auto color=vk::ImageAspectFlagBits::eColor;
    const auto& [source,image,extent,first,count,levels,planes,start,pixelBytes]=upload;
    const vk::ImageSubresourceRange range(color,0,levels,first,count);
    const vk::ImageMemoryBarrier write({},Access::eTransferWrite,Layout::eUndefined,Layout::eTransferDstOptimal,
        VK_QUEUE_FAMILY_IGNORED,VK_QUEUE_FAMILY_IGNORED,image,range);
    cmd.pipelineBarrier(Stage::eTopOfPipe,Stage::eTransfer,{},{},{},write);
    std::vector<vk::BufferImageCopy> copies;
    copies.reserve(count*levels);
    auto offset=start;
    for(uint32_t layer=first;layer<first+count;++layer) {
        for(uint32_t level=0;level<levels;++level) {
            const uint32_t w=planes*(extent.width>>level),h=extent.height>>level;
            copies.push_back({offset,0,0,{color,level,layer,1},{0,0,0},{w,h,1}});
            offset+=vk::DeviceSize(w)*h*pixelBytes;
        }
    }
    cmd.copyBufferToImage(source,image,Layout::eTransferDstOptimal,copies);
    const vk::ImageMemoryBarrier read(Access::eTransferWrite,Access::eShaderRead,Layout::eTransferDstOptimal,
        Layout::eShaderReadOnlyOptimal,VK_QUEUE_FAMILY_IGNORED,VK_QUEUE_FAMILY_IGNORED,image,range);
    cmd.pipelineBarrier(Stage::eTransfer,Stage::eFragmentShader,{},{},{},read);
}

void recordPrint(vk::CommandBuffer cmd,const UiBindings& ui,const RenderFrame& frame) {
    if(frame.overlays.empty() || !frame.overlays.front().count) return;
    cmd.beginRenderPass({ui.printPass,ui.paper,{{0,0},ui.printExtent}},vk::SubpassContents::eInline);
    drawUi(cmd,ui,ui.print,frame.overlays.front());
    cmd.endRenderPass();
}

vk::Result Submission::present(double* submitted,double (*clock)()) const {
    // All pointers in the Vulkan structs stay on the submitting thread.
    const vk::Semaphore waits[]={acquired,rail};
    const vk::PipelineStageFlags stages[]={vk::PipelineStageFlagBits::eColorAttachmentOutput,
                                           vk::PipelineStageFlagBits::eVertexInput};
    queue.submit(vk::SubmitInfo(rail?2:1,waits,stages,1,&command,1,&ready),done);
    if(submitted) *submitted=clock();
    const vk::PresentInfoKHR presentInfo(1,&ready,1,&chain,&index);
    return queue.presentKHR(&presentInfo);
}

void recordResolve(vk::CommandBuffer command,const SceneBindings& scene,const ResolveBindings& gpu,
                   const UiBindings& ui,const RenderFrame& frame,vk::QueryPool timing) {
    const auto& plan=frame.resolve;
    const auto& camera=plan.camera;
    const auto& blur=plan.blur;
    const auto& common=scene.common;
    const vk::Extent2D extent{frame.width,frame.height};
    const auto setRange=[&](vk::PipelineLayout layout) {
        command.setViewport(0,vk::Viewport{0,0,float(extent.width),float(extent.height),frame.camera.boundary,1.f});
        command.pushConstants(layout,stages,0,sizeof(camera),&camera);
    };
    const std::array transparentClear{
        vk::ClearValue(vk::ClearColorValue(std::array{0.0f, 0.0f, 0.0f, 0.0f})),
        vk::ClearValue(vk::ClearDepthStencilValue(0, 0))};
    if (plan.glass.count > 0) {
        command.beginRenderPass({scene.pass, gpu.glassTarget, {{0, 0}, extent},
                                  transparentClear}, vk::SubpassContents::eInline);
        const std::array glassSets{scene.lights, gpu.blurSet};
        command.bindDescriptorSets(graphics, gpu.glassLayout, 0, glassSets, {});
        command.bindVertexBuffers(0, common.vertices, common.offset);
        command.bindPipeline(graphics, gpu.glass);
        setRange(gpu.glassLayout);
        command.draw(plan.glass.count, 1, plan.glass.first, 0);
        if (plan.moving()) {
            command.bindPipeline(graphics, gpu.glassDepth);
            command.draw(plan.glass.count, 1, plan.glass.first, 0);
        }
        command.endRenderPass();
    }
    const auto drawExposure = [&](vk::Framebuffer target, uint32_t count, uint32_t firstVertex,
                                  uint32_t vertexCount, uint32_t base, uint32_t parts, float halfWidth) {
        if (!count) return;
        command.beginRenderPass({gpu.exposurePass, target,
                                  {{0, 0}, extent}, transparentClear}, vk::SubpassContents::eInline);
        const auto shotStages = vk::ShaderStageFlagBits::eVertex | vk::ShaderStageFlagBits::eFragment;
        const PropellerPush shot{camera.viewProjection, camera.eye, 0, blur.centreTop, blur.centreBottom,
                                 halfWidth, blur.jitter, blur.seed, parts, blur.hasGlass};
        const std::array shotSets{gpu.exposureSet, scene.lights};
        command.bindDescriptorSets(graphics, gpu.exposureLayout, 0, shotSets, {});
        command.bindVertexBuffers(0, common.vertices, common.offset);
        command.pushConstants(gpu.exposureLayout, shotStages, 0, sizeof(shot), &shot);
        const vk::ClearAttachment depthClear(vk::ImageAspectFlagBits::eDepth, 0, vk::ClearDepthStencilValue(0, 0));
        const vk::ClearRect everywhere({{0, 0}, extent}, 0, 1);
        for (uint32_t k = 0; k < count; ++k) {
            if (k > 0) {
                command.clearAttachments(depthClear, everywhere);
            }
            const auto momentIndex = base + k;
            command.pushConstants(gpu.exposureLayout, shotStages, offsetof(PropellerPush, index),
                                   sizeof(uint32_t), &momentIndex);
            command.bindPipeline(graphics, gpu.exposureDepth);
            command.draw(vertexCount, 1, firstVertex, 0);
            command.bindPipeline(graphics, gpu.exposure);
            command.draw(vertexCount, 1, firstVertex, 0);
        }
        command.endRenderPass();
    };
    const auto exposureStamp=[&](uint32_t slot) {
        if(timing)
            command.writeTimestamp(vk::PipelineStageFlagBits::eBottomOfPipe,timing,slot);
    };
    exposureStamp(7);
    drawExposure(gpu.internalTarget, blur.internalCount, plan.internals.first, plan.internals.count,
                 0, plan.parts, blur.internalHalfWidth);
    exposureStamp(8);
    drawExposure(gpu.rotorTarget, blur.count, plan.rotor.first, plan.rotor.count,
                 blur.internalCount * plan.parts, 1, blur.halfWidth);
    exposureStamp(9);
    // Resolve static and moving coverage together; the environmental effects retain their translucent pass.
    command.beginRenderPass({gpu.presentPass, gpu.output, {{0, 0}, extent}},
                             vk::SubpassContents::eInline);
    command.bindPipeline(graphics, gpu.resolve);
    const std::array atmosphereSets{gpu.blurSet, scene.lights};
    command.bindDescriptorSets(graphics, gpu.resolveLayout, 0, atmosphereSets, {});
    command.pushConstants(gpu.resolveLayout, vk::ShaderStageFlagBits::eFragment, 0, sizeof(blur), &blur);
    command.draw(3, 1, 0, 0);
    command.nextSubpass(vk::SubpassContents::eInline);
    const bool maskHub = plan.hub.count>0;
    if (maskHub || plan.particles.count) {
        command.bindDescriptorSets(graphics, common.layout, 0, scene.lights, {});
        command.bindVertexBuffers(0, common.vertices, common.offset);
        setRange(common.layout);
        // The posed hub is a depth mask only. The blades remain transparent
        // to smoke at speed; a resolved rotor already wrote opaque depth.
        if (maskHub) {
            command.bindPipeline(graphics, gpu.hubDepth);
            command.draw(plan.hub.count, 1, plan.hub.first, 0);
        }
    }
    if (plan.particles.count) {
        command.bindPipeline(graphics, gpu.particles);
        uint32_t first=plan.particles.first;
        const auto end=first+plan.particles.count;
        if(plan.indexCount) {
            const auto plume=plan.exhaust.first;
            if(plume>first) command.draw(plume-first,1,first,0);
            command.bindIndexBuffer(common.vertices,common.offset+plan.indexOffset,vk::IndexType::eUint32);
            command.drawIndexed(plan.indexCount,1,0,int32_t(plume),0);
            first=plume+plan.exhaust.count;
        }
        if(end>first) command.draw(end-first,1,first,0);
    }
    auto chromePipeline=ui.chrome;
    if(plan.inventory) {
        command.endRenderPass();
        command.beginRenderPass({ui.inventoryPass, ui.itemsTarget,
                                  {{0, 0}, extent}, transparentClear}, vk::SubpassContents::eInline);
        chromePipeline = ui.backdrop;
        if(frame.overlays.size()>=2) drawUi(command,ui,chromePipeline,frame.overlays[frame.overlays.size()-2]);
        drawInventory(command,ui,frame);
    }
    if(ui.captureBase) {
        // Preserve the actual pre-overlay colour from this submission.
        // Resume with the load pass used for inventory, keeping the same
        // chrome blend state and discarding only its scratch depth.
        command.endRenderPass();
        using Layout=vk::ImageLayout;
        using Stage=vk::PipelineStageFlagBits;
        using Access=vk::AccessFlagBits;
        const auto color=vk::ImageAspectFlagBits::eColor;
        const vk::ImageSubresourceRange range(color,0,1,0,1);
        const vk::ImageMemoryBarrier copy(Access::eColorAttachmentWrite,Access::eTransferRead,
            Layout::ePresentSrcKHR,Layout::eTransferSrcOptimal,VK_QUEUE_FAMILY_IGNORED,
            VK_QUEUE_FAMILY_IGNORED,ui.captureImage,range);
        command.pipelineBarrier(Stage::eAllGraphics,Stage::eTransfer,{},{},{},copy);
        command.copyImageToBuffer(ui.captureImage,Layout::eTransferSrcOptimal,ui.captureBase,
            vk::BufferImageCopy(0,0,0,{color,0,0,1},{0,0,0},{frame.width,frame.height,1}));
        const vk::ImageMemoryBarrier restore(Access::eTransferRead,
            Access::eColorAttachmentRead|Access::eColorAttachmentWrite,
            Layout::eTransferSrcOptimal,Layout::ePresentSrcKHR,VK_QUEUE_FAMILY_IGNORED,
            VK_QUEUE_FAMILY_IGNORED,ui.captureImage,range);
        const vk::MemoryBarrier host(Access::eTransferWrite,Access::eHostRead);
        command.pipelineBarrier(Stage::eTransfer,Stage::eHost|Stage::eAllGraphics,{},host,{},restore);
        command.beginRenderPass({ui.inventoryPass,ui.itemsTarget,{{0,0},extent},transparentClear},
                                vk::SubpassContents::eInline);
        chromePipeline=ui.backdrop;
    }
    if(!frame.overlays.empty()) drawUi(command,ui,chromePipeline,frame.overlays.back());
    command.endRenderPass();
}

namespace {
void validateFrame(const RenderFrame& frame,const FrameBindings& gpu) {
    if(!frame.width || !frame.height || gpu.extent.width!=frame.width || gpu.extent.height!=frame.height)
        throw std::invalid_argument("scene / target - extent mismatch");
    const auto& grid=frame.camera.clusters.grid;
    const forward_plus::Grid expected(frame.width,frame.height,uint32_t(frame.lights.size()));
    if(grid.count!=frame.lights.size() || grid.columns!=expected.columns || grid.rows!=expected.rows ||
       grid.blocks!=expected.blocks)
        throw std::invalid_argument("cull / grid - incompatible frame");
    if(!frame.geometry.depth.valid(gpu.depth.layers.size()))
        throw std::invalid_argument("depth / atlas - invalid layer or caster range");
    for(const auto& view:frame.geometry.depth.views)
        if(view.reuse && (!gpu.depth.preserve || (view.layer>=0 && gpu.initializeDepth)))
            throw std::invalid_argument("depth / reuse - uninitialized target");
    const auto& p=frame.resolve;
    if(bool(p.glass.count)!=bool(p.blur.hasGlass))
        throw std::invalid_argument("resolve / glass - inconsistent producer");
    if((p.blur.count && !p.rotor.count) || (p.blur.internalCount && (!p.internals.count || !p.parts)))
        throw std::invalid_argument("resolve / shutter - missing moving vertices");
    if(!gpu.scene.target || !gpu.scene.pass || !gpu.scene.lights || (!frame.camera.globe && !gpu.scene.opaque))
        throw std::invalid_argument("scene / opaque - missing binding");
    if(grid.blocks && !gpu.cull) throw std::invalid_argument("cull / masks - missing pipeline");
    if(!gpu.depth.pass || !gpu.depth.atlas)
        throw std::invalid_argument("depth / atlas - missing attachment");
    if(!gpu.resolve.output || !gpu.resolve.presentPass || !gpu.resolve.resolve)
        throw std::invalid_argument("resolve / output - missing attachment or pipeline");
    if(p.glass.count && (!gpu.resolve.glassTarget || !gpu.resolve.glass))
        throw std::invalid_argument("glass / colour - missing attachment or pipeline");
    if((p.blur.count && !gpu.resolve.rotorTarget) || (p.blur.internalCount && !gpu.resolve.internalTarget))
        throw std::invalid_argument("shutter / exposure - missing attachment");
    if(!frame.overlays.empty() && frame.overlays.front().count && !gpu.ui.paper)
        throw std::invalid_argument("print / paper - missing attachment");
    if(p.inventory && !gpu.ui.itemsTarget)
        throw std::invalid_argument("inventory / output - missing attachment");
    for(const auto& item:frame.geometry.inventory)
        if(item.texture.slot>=gpu.ui.textures.size() || item.mesh.slot>1)
            throw std::invalid_argument("inventory / item - unknown resource");
}
}

void recordFrame(vk::CommandBuffer command,const RenderFrame& frame,const FrameBindings& gpu,
                 const SceneHooks& hooks,const std::function<void()>& depthReadback) {
    validateFrame(frame,gpu);
    command.reset();
    command.begin({vk::CommandBufferUsageFlagBits::eOneTimeSubmit});
    if(gpu.initializeDepth) prepareDepth(command,gpu.depth,frame.geometry.depth);
    if(gpu.ink) recordUpload(command,*gpu.ink);
    if(gpu.timing) {
        command.resetQueryPool(gpu.timing,0,10);
        hooks.timestamp(0);
    }
    hooks.checkpoint(14);
    recordLighting(command,gpu.cull,gpu.scene.common.layout,gpu.scene.lights,frame);
    hooks.timestamp(1);
    recordPrint(command,gpu.ui,frame);
    if(gpu.plants) recordUpload(command,*gpu.plants);
    recordDepth(command,gpu.depth,gpu.scene,frame);
    hooks.timestamp(2);
    recordScene(command,gpu.scene,frame,gpu.ui,hooks);
    if(depthReadback) depthReadback();
    recordResolve(command,gpu.scene,gpu.resolve,gpu.ui,frame,gpu.timing);
}

void recordDepth(vk::CommandBuffer command,const DepthTargets& targets,const SceneBindings& bindings,
                 const RenderFrame& frame) {
    const auto& gpu=bindings.common;
    const auto& plan=frame.geometry.depth;
    const vk::ClearValue clear(vk::ClearDepthStencilValue(1,0));
    const auto draw=[&](const DepthView& view,bool partial) {
        const auto tile=view.tile;
        if(partial) {
            // Clear the entire allocation including the guard band.
            const vk::ClearAttachment reset(vk::ImageAspectFlagBits::eDepth,0,vk::ClearDepthStencilValue(1,0));
            const vk::ClearRect bounds({{int32_t(tile.x),int32_t(tile.y)},{uint32_t(tile.z),uint32_t(tile.z)}},0,1);
            command.clearAttachments(reset,bounds);
        }
        command.bindPipeline(graphics,gpu.pipeline);
        command.setViewport(0,vk::Viewport{tile.x,tile.y,tile.z,tile.z,0,1});
        command.setScissor(0,vk::Rect2D{{int32_t(tile.x),int32_t(tile.y)},{uint32_t(tile.z),uint32_t(tile.z)}});
        command.bindVertexBuffers(0,gpu.vertices,gpu.offset);
        command.pushConstants(gpu.layout,stages,0,sizeof(view.camera),&view.camera);
        for(const auto& draw:std::span(plan.draws).subspan(view.casters.first,view.casters.count)) {
            if(draw.hall) command.bindVertexBuffers(0,gpu.hall,vk::DeviceSize(0));
            command.draw(draw.vertices.count,1,draw.vertices.first,0);
            if(draw.hall) command.bindVertexBuffers(0,gpu.vertices,gpu.offset);
        }
        if(view.terrain.count) recordGround(command,bindings,frame.geometry,view.ground);
        if(view.scenery>=0) recordScenery(command,bindings,frame.geometry,2+view.scenery);
        if(!view.character) return;
        command.bindPipeline(graphics,gpu.characterPipeline);
        command.bindVertexBuffers(0,gpu.skin,vk::DeviceSize(0));
        command.bindIndexBuffer(gpu.indices,0,vk::IndexType::eUint32);
        const CharacterPush push{view.camera.viewProjection,view.camera.eye,{},{},{}};
        command.pushConstants(gpu.characterLayout,stages,0,sizeof(push),&push);
        for(const auto& part:frame.geometry.character)
            command.drawIndexed(part.indices.count,1,part.indices.first,0,0);
    };
    // Empty shared targets still need a clear and layout transition.
    // A fully retained layer needs neither a render pass nor a clear.
    size_t first=0;
    for(int32_t layer=-1;layer<int32_t(plan.layers);++layer) {
        size_t end=first,retained=0;
        while(end<plan.views.size() && plan.views[end].layer==layer)
            retained+=plan.views[end++].reuse;
        if(!retained || retained<end-first) {
            const auto target=layer<0 ? targets.atlas : *targets.layers[layer];
            const auto w=layer<0 ? plan.width : Rig::side,h=layer<0 ? plan.height : Rig::side;
            command.beginRenderPass({retained ? targets.preserve : targets.pass,target,{{0,0},{w,h}},1,&clear},
                                    vk::SubpassContents::eInline);
            for(size_t i=first;i<end;++i)
                if(!plan.views[i].reuse && !plan.views[i].denied) draw(plan.views[i],retained!=0);
            command.endRenderPass();
        }
        first=end;
    }
}
}
