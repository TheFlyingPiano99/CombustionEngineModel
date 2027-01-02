# Design

## Context

At `dff3433` the project already ships clustered Forward+. The change extends that path. See the [proposal](proposal.md) and the [frame](specs/render-frame/spec.md), [lighting](specs/clustered-lighting/spec.md) and [shadow](specs/shadow-scheduling/spec.md) contracts.

| Existing code | Consequence for the design |
| --- | --- |
| `src/render/vulkan_engine_view.cpp` combines scene queries, streaming, UI, device resources and command recording. | Moving functions to new files while retaining an `EngineScene&` would leave the dependency intact. |
| `EngineScene::Lighting::addVehicle` packs 1024² layers. `forward_plus::collect` addresses a source by rig and face or a special lamp/flame value. | A light's identity currently depends on scene grouping. Changes to atlas layout can reach the game. |
| `forward_plus.comp` writes 32 mask words and one summary per slab and block. `clusteredLight` in `lighting.glsl` reads every populated-range word, ignoring the summary. | The masks are conservative and already tested. Sparse traversal can improve without a new list allocator. |
| `tests/forward_plus_tests.cpp` checks masks for 4,503 lights. `tests/engine_scene_tests.cpp` checks 750 cars and lighting fades. | These cover selection and collection. Neither measures the cost or output of fragment shading. |

## Goals / Non-Goals

Make it possible to render a recorded frame with no game linked, change a loader without editing Vulkan code and measure lighting and shadow work independently. Keep the existing Vulkan baseline, art direction, material rules and display behavior. Exclude new light placement, changes to simulation or streaming policy, a second graphics API, ray tracing and a mandatory depth prepass.

## Decisions

### 1. Put extraction on the application side

Use three narrow CMake targets with one-way dependencies. The application links the backend at composition time. An independent replay executable supplies the same input. Give the renderer subdirectory a standalone configure path so replay can build without fetching application dependencies.

```text
Game / EngineScene / published world / UI
                  |
         application adapters        replay fixture
                  |                       |
                  +---------> render_api <+
                                  |
                             render_core
                                  |
                            render_vulkan
                                  |
                        supplied surface / offscreen
```

Arrows show data flow. In the build, `render_vulkan` depends on `render_core`, which depends on `render_api` and pure math. Limit the renderer's include roots to its own sources and audited value types such as `common/geometry.hpp`. Check transitive includes and target links in CI. Keep GLFW ownership, input, editor, gameplay, audio, FBX binding, weather sampling, world queries and recovery policy in the application. Supply a platform surface through a backend initialization interface. Convert UI draws to geometry, texture IDs and clip rectangles.

| Input or result | Ownership and contents |
| --- | --- |
| `RenderFrame` | Immutable frame ID, origin generation, scene units per metre, displayed camera basis, near/split/far projections, extent, time, environment, material parameters, instance transforms, bounds, draw ranges, light records and overlays. Include off-screen caster candidates and animation inputs. |
| Resource updates | Typed mesh, texture and material IDs with generation, content revision, origin where applicable and immutable payloads. Share large static assets by handle. Frame storage owns dynamic arrays through completion. No borrowed producer spans, callbacks or Vulkan handles. |
| Completion events | Ready, deferred, failed and retired IDs, device generation, checkpoints and statistics. The adapter decides publication, retries and user messages. |

Keep `VulkanEngineView` as the application façade. Extract only after a coherent simulation and publication boundary. The adapter converts world-specific terrain, water, route coverage, plant wind and vehicle poses into render data. Passes may interpret a visual material or deformation, never a game entity, tile job or map service. Pass scene scale to shadow math to remove the `workshop/test_stand.hpp` dependency in `sun_shadows.hpp`. A live scene interface with virtual getters would still couple recording to producer timing and lifetime.

#### Versioned resource capture

Keep the existing text fixtures readable. Add an opt-in binary capture at the final interface pass boundary. Save the original draw range and transform, vertex bytes, sampled texture, blend and sampling material, and the colour attachment immediately before the draw. Each resource has a typed slot, generation, device, origin and revision. Resolve each reference against the exact captured version before GPU allocation. Check counts, byte lengths, format, extent and draw bounds. Reject truncated payloads and stale or missing references.

A standalone Vulkan client restores the input attachment, uploads the recorded resources and runs the same interface shaders and draw recorder without a surface, game or streaming service. Keep the final reference pixels separate and compare them only after readback. Require at least one changed pixel and at most one code value of error per channel. This isolates the final interface draw. Full-scene replay must additionally reconstruct the upstream passes from their own resources and frame history.

### 2. Separate publication from GPU lifetime

Keep the three route upload lanes and their real-camera eligibility in the adapter. They request fresh allocations through a restricted upload interface, fill them without the render queue or command pool and return versioned tickets. Poll at the frame boundary after the previous submission fence. Reject obsolete device, origin, revision or view eligibility. The adapter commits the ready handles with their corresponding paint cuts, contact and traffic revision before extraction. No GPU readiness event can independently change physics. Retain the last compatible publication or existing fallback on delay. Destination preload alone grants no upload rights.

Use a generation-checked resource table. Reserve replacement and live bytes together against existing process and device budgets. Bind complete replacements only after successful creation and upload. Retain old objects until their last submission fence signals. Start with the existing single submission fence to limit migration risk. On device loss, cancel and join upload workers before teardown, invalidate device tickets and caches, then rebuild from retained CPU payloads or request resubmission through events. The application owns the bounded retry and fullscreen window. A zero extent suspends submission until extent-dependent targets and the grid can be rebuilt together.

### 3. Plan the frame before recording commands

Use a small ordered list of typed passes with declared reads, writes, load/store behavior and subresource ranges. Validate imports, prior writes, extents and optional fallbacks before recording. Compile declarations into Vulkan barriers and render-pass dependencies on the existing graphics/compute queue. A general graph scheduler, transient aliasing and asynchronous compute add synchronization costs without measured need.

| Stage | Work and visibility requirements |
| --- | --- |
| Prepare | Resolve immutable handles, build draw and caster batches, choose lights and shadow assignments, pack uniforms and flush non-coherent uploads. |
| Compute | Build masks, and cloud transmission when applicable. Make compute writes visible to every fragment consumer. Keep cloud storage disjoint from masks and use the analytic fallback when no grid exists. |
| Depth | Record scheduled local updates and directional cascades. Transition written depth layers from depth attachment writes to comparison and blocker reads. Maintain valid layouts for unused bound layers. |
| Scene | Keep far and near reversed-Z ranges in the same render pass. Reuse shared vertex patterns for color and depth. Preserve current character, scenery, emissive and cutout behavior. |
| Resolve and present | Preserve glass, shutter exposures, water and motion resolve, particles, inventory and UI order. Make scene color and depth readable before sampling. Present or return the offscreen target. |

Declare auxiliary print and plant atlas updates before their consumers. Keep stable pass names for timestamps and device-loss checkpoints. Validate with synchronization validation enabled, including frames that skip optional stages.

### 4. Scale the existing masks and compact local data

Represent point and spot sources with a stable ID, position, range, direction, cone/profile, color, receiver mask, shadow policy and optional group ID. Convert traffic, stock lamps, workshop and flame falloff in the adapter. Keep sky lighting outside this list. Split hot culling bounds from shading parameters and store optional projection and shadow data separately. Preserve the asymmetric headlight fan and bias even without a shadow tile. A point source has one light record regardless of its six depth views. Validate layout, offsets and array strides against compiled SPIR-V, including shared uniform prefixes and bindings 7, 9 and 10 during migration.

Keep 16-pixel columns and rows, 128 logarithmic slices and 1,024 sources per block. Use the same view depth, padded influence bounds and clamped slice function for both frusta and all receivers. An opaque depth minimum or maximum could discard transparent receivers. Dense per-cluster lists would need new allocation and overflow paths.

At 1920 × 1080 there are 120 + 68 + 128 = 316 slabs. Mask bytes equal `slabs × ceil(N / 1024) × 33 × 4`, excluding the 65,536-byte cloud region.

| Admitted lights | Mask bytes | Current word intersections per in-range fragment | Proposed block summary intersections |
| ---: | ---: | ---: | ---: |
| 4,503 | 208,560 | 141 | 5 |
| 16,384 | 667,392 | 512 | 16 |

These counts predict memory accesses. GPU speed remains to be measured. Intersect the three summaries per block. For each flagged word intersect the actual masks, then evaluate only matching bits in ascending order. A common summary bit can represent three different lights, so it never proves a hit. For 16,384 lights with one flagged word this costs 16 summary intersections plus one word intersection. In a fully overlapping scene it costs 16 plus 512 and all lights still contribute.

Keep uniform bounded loops over blocks, valid words and bits, with guards on zero summaries, empty words and the final partial block. Commit `d0face0` replaced variable-length bit walks and explicitly mentions helper invocations. Preserve that constraint, use explicit-LOD or gradient shadow reads and test triangle edges across vendors. Benchmark the existing linear path for small and dense sets. Keep it selectable for comparison and fallback. Measure spatial grouping by projected position and depth with stable ID ties only if the sorting cost and summation error pass the same gates.

Validate finite inputs and compute sizes in checked 64-bit arithmetic before narrowing. Bound dispatch dimensions, shader indices, buffer ranges and allocation growth by device limits and available bytes. Reserve a valid empty binding. On pressure reuse capacity, prioritize protected sources then projected influence with stable ID ties, and count rejected IDs by reason. Build the grid from admitted sources only. Never truncate an individual cluster.

### 5. Use Forward+ for shadow sampling and scheduling

**Sampling already benefits.** `clusteredLight` filters local sources before `spotLight`, `lanternLight` or `workshopLight` performs a comparison. Reject by receiver class, distance, facing, cone and valid assignment before filtering. The mask optimization mostly reduces traversal work. It saves no additional comparison taps for lights that the existing exact tests already reject.

**Map production needs a separate decision.** Today `prepareFleetShadows` sizes an array by rig count and recording clears each used layer and draws every assigned face. Exceeding the layer limit throws. GPU masks describe potential light influence. They cannot establish receiver occupancy or identify casters between a receiver and its light. Reading them back for same-frame CPU scheduling would stall submission.

1. Before recording, project the same padded light bounds against the displayed view to estimate tile coverage and depth overlap. Reject only proven misses. Treat camera-inside, near-plane crossings and uncertain bounds conservatively. Do not rely on an opaque depth buffer. Build caster sets in light space from all eligible batches, including off-screen occluders, with the current caster exclusions and deformation.
2. Keep powered lights active through the owner's mesh and billboard range. Orient beams using the vehicle pose even as its billboard turns toward the camera. Fade only shadows over the last 20% of their range (workshop 80 m, lantern 120 m, truck mesh distance). AI lights and exhaust flames remain shadow-free. Rank eligible groups by explicit importance, projected area times fade, then stable ID. Give a resident assignment a 10% score bonus within its class to resist small camera movements.
3. Start with configurable test budgets of eight 1024² fleet layers (32 MiB at D32), 32 local face updates and 8,388,608 updated texels per frame including the workshop square. Charge the fixed shared 2048 × 3072 workshop/cascade image separately to device memory (24 MiB at D32). Use actual allocation sizes including padding, spares and replacements. Reduce budgets to device limits. These are starting settings for qualification. A 2048² lamp update consumes half the texel allowance. Six 256² lantern faces consume 393,216 texels and six updates. Admit whole groups, charging only dirty faces for valid partial refreshes. If a group cannot fit, clear its shadow reference and retain its direct light.
4. Cache local depth by stable light and face ID, projection, resolution, slot generation, device/origin generation and intersecting caster revisions. Include transforms, mesh and alpha material changes, wind, skinning, time-dependent deformation, additions and removals. Maintain spatial cell revisions covering both old and new bounds. Unknown changes force refresh. A camera move alone can reuse light-space depth if selected casters and all depth inputs still match. Only ramp in refreshed assignments with valid content. Never fade through invalid depth.
5. Preserve shared content with a load/store depth pass and scissored tile clears including guard texels. Initialize fresh layers before loading them. Keep comparison taps inside each face. This applies both to paired lanterns and the workshop square when the adjacent cascade strip refreshes. Commit cache validity after successful execution. Keep three texel-snapped directional cascades, padded caster volumes and cloud attenuation outside local budgets. The outer range follows the selected frame-rate target as described below.

A full shadow map per visible local source scales with face count even when no fragment samples it. A virtual page system would introduce residency tracking and page fault recovery. First measure the simpler bounded scheduler. Face and texel budgets cap updates, while caster complexity can still dominate elapsed GPU time.

### 6. Outdoor frame budget

The World menu offers targets from 15 to 70 FPS. The default 70 FPS corresponds to a mean frame budget of 14.29 ms. The controller holds detail from 69 through 72 FPS and recovers above 72. At targets above 60 FPS the outer directional map fades from 192 to 240 m. At 60 or below it fades from 480 to 600 m. Preserve the 24 m and 120 m maps, caster padding, directional lighting and cloud attenuation. Reclassify cached casters on range changes. Compare traversal and shadow reuse variants at identical ranges.

Classify route faces while solving each sheet, using the same ground, approach and deck roles that produce bridge geometry. Keep raised rail heads and webs, deck faces, girders, piers and guards eligible. Omit ground pavement, ballast, flush markings, ground rail components, sleepers and their clips from every shadow view. A sleeper stays excluded even on a bridge. Ground elevation above sea level is irrelevant. Keep the terrain, trains, colour pass, shadow reception and contact geometry unchanged.

Carry these flags through cell clipping. The upload worker merges consecutive caster ranges in the selected colour buffer. Each light intersects those ranges with its own visible groups. Empty ranges cost no shadow draws. This preserves the winding and original offsets of raised prisms without duplicating GPU geometry. Retain two-sided shadow rasterization for thin sheets.

During ordinary inspection the application can build the next CPU scene while a worker submits and presents one frame. Collect the result before fence reuse or reacquisition. Keep the synchronous path for driving jobs, travel acknowledgements, explicit pacing, capture and detailed diagnostics. Cull terrain in each view using bounds for solid ground and projected water. Intersect visible spans with the requested rows. Skip hidden workshop details without stopping simulation. Reuse unchanged distant railway uploads for less than 50 ms between 20 Hz steps with the same revision, ring, pose, lighting and visibility. Moving switches require fresh geometry.

At commit `81c1caf` two 15-second moving samples per lighting condition averaged **77.0 FPS at noon** and **71.7 FPS at 22:00** on an RTX 3050 Ti Laptop GPU. These were 1920 × 1080 Release runs using summary traversal, a hidden mailbox window, 750 traffic residents, scheduled trains and detail 1.0. Daytime p95 frame times were 18.78 and 18.41 ms. Nighttime p95 was 20.18 and 20.96 ms. Long frames remained. Each launch logged two failed HTTP requests and used the packaged star catalogue. These outdoor samples measure rendered throughput. The paired hardware qualification below remains outstanding.

Reproduce with the [loaded outdoor comparison](../../../../docs/railway.md) using `outside` and `outside-night`. Omit `--debug-fps` for throughput. Use separate runs for pass timings. Record presentation mode, detail and traffic counts when comparing results.

## Risks / Trade-offs

- **Extraction costs and accidental coupling** → Reuse immutable geometry, measure bytes and CPU extraction time, and build replay against restricted include paths. No full world copy per frame.
- **Sparse traversal loses on dense views** → Use identical input order for comparisons, measure both modes and retain the linear variant where faster. Do not introduce a per-pixel light cap.
- **Cached shadows leak or flicker** → Compare with forced redraw for the same assignments. Stress streaming, shared layers and moving vegetation. Disable reuse for uncertain casters and log invalidations.
- **An exhausted budget changes appearance** → Expose counts and reasons, keep direct illumination when shadows are denied and test recovery to full capacity. Local shadow availability under pressure is the intentional visual trade-off.

## Migration Plan

1. Capture the current implementation as a reference using deterministic frames. Introduce the contract and adapter alongside it. Move lifetime management and passes one group at a time, retaining the current light and depth algorithms until replay matches.
2. Compare the bounded summary traversal with the linear variant. Then compare shadow scheduling with forced redraw under identical assignments. Switch these independently. A failed gate keeps the corresponding reference mode active. Preserve hard resource limits in both modes.
3. After qualification remove duplicate scene queries and legacy packing from the application. Keep reference modes in tests and diagnostics. No persisted data migration is needed. Roll back extraction by reverting the affected integration step before removing the old path.

### Qualification

Use the same Release build settings, recorded camera, seed, resources, frame history, resolution and device for each pair. Exercise zero, small, 4,503 and 16,384 lights at 1080p, odd extents and native display size. Include a sparse night drive, a concentrated intersection, a tiny fully overlapping receiver, a windy dock with paired lanterns, workshop glass, distant terrain, rebases and the globe. Compare integer masks and selected IDs exactly against independent CPU evaluation. Compare pre-tone-map linear RGB with a brute-force shader on small targets using per-channel absolute error ≤ 0.0001 plus 0.001 times reference magnitude. Compare unchanged final captures within one 8-bit code value per channel with time and random inputs frozen. Check shadow depth against forced redraw and require zero stale samples and validation errors.

For the sparse benchmark, place a front-facing plane at 100 m and distribute 128 × 128 point lights on a parallel plane at 99 m. Place each center at the middle of its projected grid cell with a 2 m radius and a 60° vertical field of view. Use row-major IDs and repeat with a fixed, recorded shuffle to reveal ordering sensitivity. Both paths receive identical records. Use a central 32 × 32 pixel target for the coincident stress case. Keep intensity low enough to avoid saturation.

For performance use one integrated and one discrete GPU with timestamps. Warm up 120 frames, record 600 frames per run and repeat three times. Report median and p95 CPU extraction, GPU cull, scene shading, shadow and total frame times, memory peaks, mask reads, map hits, invalidations, faces, texels and caster draws. Collect detailed counters in separate runs to avoid perturbing timings. Label missing GPU timestamps and skipped Vulkan tests explicitly.

Proposed enabling criteria use the median of each run's p95. Compare traversal variants with identical shadow settings. Require at least 15% lower combined culling and scene shading time on the row-major sparse 16,384-light replay, no more than 5% total GPU or CPU frame regression on small, shuffled and dense replays, and zero local depth redraws after warm-up for a static, fully funded scene. Compare shadow GPU time separately on static and moving scenes. Publish hardware, drivers and paired results before claiming a speedup.
