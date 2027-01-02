# Proposal

## Why

Passing Through already clusters local lights, but each shaded fragment still scans a word for every 32 sources within the lighting depth range. Scene code also packs shadow tiles and the Vulkan view reads live game and streaming state, so changes to either producer can reach deep into rendering.

## What Changes

- Give the renderer an immutable frame and versioned resource updates through a small, independently testable interface. Keep the existing application view as the adapter for simulation, streaming, UI and window events.
- Separate frame planning, resource lifetime and Vulkan pass recording. Preserve native fullscreen recovery, the two reversed-Z ranges, transparent lighting, current materials and asynchronous route publication.
- Scale clustered Forward+ to a repeatable 16,384-light workload. Skip empty groups of lights, retain every contributing source within capacity and report overload explicitly.
- Use the same light bounds to prioritize local shadow maps. Limit depth work and memory independently of the light count, reuse valid maps and keep direct light when no map fits. Preserve the separate Sun and Moon cascades.
- Target an average of 70 rendered FPS outdoors with scheduled rail traffic. Cull off-camera geometry, reuse unchanged distant train uploads and overlap normal presentation with scene preparation. Reduce the outer directional shadow range above a 60 FPS target.
- Skip sleepers and ground-level roads and tracks in directional and local shadow maps. Keep their visible geometry and shadow reception, and retain elevated structures and existing train rendering.
- Capture versioned mesh bytes, textures and material state for independent, windowless replay. Verify a live interface pass first and retain full-scene comparison as an independent qualification step.
- Compare images, CPU time, GPU pass times and memory with the current renderer before enabling optimizations.

## Capabilities

### New Capabilities

- `render-frame` — Stable frame submission, pass dependencies, resource ownership and recovery.
- `clustered-lighting` — Conservative light selection, scalable traversal and measurable behavior under load.
- `shadow-scheduling` — Receiver-aware shadow selection, bounded updates and safe reuse.

### Modified Capabilities

- `route-streaming` — Retain fitted sleeper geometry in the colour pass and omit it from shadow casting.

## Impact

The migration covers `VulkanEngineView::Impl`, `EngineScene` extraction, route upload integration, light and shadow helpers, Vulkan shaders, CMake targets, tests and `--debug-fps`. It keeps the public application entry points, Vulkan feature baseline, FBX assets, world data and saved games compatible. No new runtime dependency is planned.

See the [design](design.md) for the shadow investigation and rollout criteria and the [tasks](tasks.md) for the implementation sequence.
