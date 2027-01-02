# Renderer components

Build the isolated targets and run the CPU checks from the repository root.

```sh
cmake -S src/render/pipeline -B build/render
cmake --build build/render
ctest --test-dir build/render --output-on-failure
build/render/render_replay src/render/pipeline/sample.frame
```

`render_api` exposes owned values and pure math. `render_core` owns admission, placement, fixture input and resource tracking. `render_vulkan` records light masks, cloud transmission, the fragment visibility barrier, shadow depth, opaque views, texture transfers, glass and shutter passes, water and motion resolve, particles, inventory, UI and queue presentation. The executable supplies the Vulkan loader. CMake rejects extra linked targets and scans the headers, including the shared geometry header, for dependencies outside this boundary.

The application adapter owns the live scene, visibility selection, CPU preparation, device, resident storage, image acquisition and presentation scheduling. The standalone reader exercises resource references and frame data. Pixel comparisons use the [offscreen Vulkan client](../../../tools/forward_plus/README.md). Standalone Vulkan replay reconstructs a complete globe frame and can also isolate the final interface draw in other scenes.

## Ownership and coordinates

Submit by value. Passing an lvalue copies the arrays. Moving a frame transfers its storage and the producer must relinquish mutable aliases. Retain the immutable snapshot through the last submission fence. Mesh, material and texture slots have distinct types. Increment generation on slot reuse and revision on content replacement. Bind only the exact device, origin, generation and revision.

`Resources` runs on the submission thread. A replacement needs room for both allocations, including any retired storage. Its factory must finish the allocation and upload before publishing. Failed attempts leave the old entry intact. Mark each use with its submission fence, then call `complete` with the highest contiguous completed fence. Device replacement requires a new table. The application still owns cancellation and joining of upload workers.

Frames use scene units, seconds and an explicit units-per-metre scale. Positions and bounds share the displayed origin. Camera forward gives positive view depth, right is positive screen X and down is positive framebuffer Y. A sphere stores centre XYZ and radius. Beam reach uses scene units, near distance uses metres and cone half angles use radians. Near and far reversed-Z frusta share the mask grid.

## Packing lights

Use [uniforms.hpp](uniforms.hpp) for the std140 scene block. Start with `packEnvironment`, then call `packLamp` and `packRigs` with the admitted sources and their assigned shadow tiles. The application supplies the route footprint, cascade transforms, atlas offsets and contact field. After funding depth updates, collect the final light records once, call `packClusters` with the current drawable dimensions and use [packing.hpp](packing.hpp) for the bounds and shading streams. Upload the final uniform, vehicle and source buffers once. Keep the same grid in the frame and uniform.

The offscreen comparison client and depth tests include this same layout. The PTGL format has fixed offsets and size checks, so incompatible changes require a version change.

## Recording a frame

The application passes the prepared frame and current device bindings to `recordFrame` in [vulkan.hpp](vulkan.hpp). The binding references live only for that call. Their Vulkan resources must remain valid until the completion fence. The backend checks the drawable extent, light grid, shadow layers, required targets, optional shutter and glass inputs and inventory slots before resetting the primary command buffer. The application provides timing and diagnostic hooks. The optional split-depth readback runs between the opaque scene and glass.

The recorder starts the primary buffer and leaves it open after the final output pass for capture and profiling transfers. The application ends it and selects synchronous or queued presentation. Queue work takes a copy of the submission handles and uses no frame arrays. A standalone client can supply an offscreen output, append its own transfer and submit without a window.

## Live frame extraction

The application resolves the displayed pose after terrain publication and rebasing. It constructs the selection matrix, both reversed-Z ranges and their eye-relative variants from that pose. The environment snapshot includes sky and weather, wave phases, cloud grids, vegetation, building fades and terrain coverage. Streaming lookahead never substitutes for the displayed eye.

The [geometry adapter](../geometry_adapter.hpp) packs body and wheel poses, caster bounds, scenery ranges, character materials, route ranges and inventory transforms. The application swaps the completed skin into frame storage after joining the skin job. Colour, outline and shadow draws share the same primitive ranges. The frame holds inventory and panel commands in draw order. Large static meshes and vegetation instance buffers stay resident. Before command recording, the adapter selects route and terrain ranges for each camera and light frustum.

The [lighting adapter](../forward_plus.hpp) assigns each source an application domain, owner and mount. The mount follows the physical bulb even as other bulbs switch off. A lantern has one ID across its six shadow cameras and its unshadowed representation. Flame owners follow exhaust routes. The railway owner follows the service, including when a distant geometry slice is reused. The compact GPU address can change every frame. Receiver masks follow the existing shader profiles and require no additional GPU storage.

## Route allocation tickets

The submission thread issues a [ticket](upload.hpp) per district, cell or refresh job. A ticket identifies the device, route origin, destination mesh and previous allocation. A worker fills a private buffer or a retired spare. The worker has no access to the render queue, scene or live resource table. The submission thread checks the completed write against the current slot, camera and immutable source before adopting the buffer. A late refresh cannot replace a newer generation. The application rechecks the district immediately before staging it for the scene, which publishes its drawing, paint cuts, contact data and traffic together.

Run `ctest --test-dir build/railway -C Release -R '^(route_ground|route_release)$' --output-on-failure` for the CPU checks. On Windows, `./tests/Test-RoutePaint.ps1 -Build build/railway/Release` captures the district transition after separate host and device memory deferrals. The hidden capture can wait up to 240 seconds for a cold district and the last readback. The comparison windows keep their original durations.

## Fixture format

`render_replay` reads whitespace-separated records until EOF. Each header is followed by the declared draws, then the declared flames. IDs and revisions are decimal. The fixture camera is at zero, looking along +Z with +Y down, a 90 degree vertical field of view and one unit per metre. Meshes use translation only. The reader reports resource revisions, draw and light counts and required mask bytes. Fixtures contain references, with no external asset loading.

```text
frame-v1 frame device origin width height seconds drawCount lightCount
draw meshSlot generation revision materialSlot generation revision first count x y z radius
flame x y z boundingRadius red green blue
```

## Replay a captured interface draw

The binary PTUI v1 format uses little-endian 32-bit counts and 64-bit frame, device, origin and revision numbers. Each typed key contains a slot and generation plus a device, origin and revision. The header stores the mesh, plate, input attachment and material keys, their draw references, sampling and blend modes, draw range and projection. Payloads follow in order. The vertex stream uses three floats and four packed paint bytes per vertex. The plate uses RGBA8 sRGB and the loaded attachment uses BGRA8 sRGB. Only premultiplied blending and linear repeat sampling are supported in this version.

The reader checks the version and all references, bounds vertices to 4,194,304, caps each image at 8,192 per side and 16,777,216 pixels, and rejects truncated or trailing bytes. The standalone client creates no surface or swapchain. It loads the captured input attachment, replays the final interface geometry through the production panel shaders, and reads back the result. It opens the separate live BGRA reference only after rendering. At least one pixel must change and each channel must stay within one 8-bit value of the reference.

Run the [automated interface comparison](../../../tools/forward_plus/README.md#verify-the-interface-without-a-window) for two independent live captures and replays. The captured colour input includes earlier passes. This test isolates the interface pass and leaves independent reconstruction of the world and lighting as a separate check.

## Replay a complete globe frame

[Run the globe comparison](../../../tools/forward_plus/README.md#verify-the-globe-without-a-window) with the shaders from the live build. A globe frame has no local lights, shadow casters, shutter history, character, workshop panels or inventory. The exporter rejects incompatible draws. The scene and shadow targets begin with clears. The replay uses the same frame recorder, fullscreen resolve, camera basis, weather, globe tiles, star and Moon mip chains, and final interface draw. Only inactive descriptor slots use placeholder bindings. This fixture does not exercise a lit 3D drive or workshop.

The little-endian PTGL v1 stream begins with the PTUI v1 overlay fields, vertex stream and plate under the PTGL magic. The background key identifies the output of the resolve pass. There are no background pixels in the file. The next fields are the 64-bit device, origin and frame revisions, 32-bit Vulkan vendor and device IDs, 104 bytes of resolve push constants and the 11,408-byte lighting uniform. Each sky texture header holds 32-bit width, height and mip count, in stars then Moon order. The payload contains the aerial atlas (144 tags and 144 tiles of 128 × 128 packed words) followed by the two RGBA8 sRGB base levels. The captured uniform relocates the aerial atlas to word zero. Both sky maps are bounded to 8192 × 4096 and use either one level or a complete linear blit chain. Changes to these shader layouts require a format revision.

The live reference is a separate BGRA8 sRGB file. Replay checks every channel after GPU readback, requires a nonuniform image and permits at most one code value of difference. Use the same GPU and driver for the qualification run.

## Local lighting

The live adapter validates powered sources and checks dispatch, storage and shader limits before assigning shadow maps. When constrained, it keeps the workshop source first, then ranks vehicle groups and flames by priority, apparent size and identity. Normal frames preserve input order during admission. Traffic keeps its physical beams at billboard range and consumes no shadow depth. A denied shadow leaves the direct source intact.

The starting fleet budget in `planLighting` is eight 1024 × 1024 D32-equivalent layers, 32 face draws and 8,388,608 face texels. A funded workshop map consumes one face and 4,194,304 texels. Two lanterns can share a layer. Resident IDs get a 10% score bonus. Sky cascades and cloud attenuation run independently. The face counter excludes clears and the fleet memory estimate excludes driver padding and transient replacement storage. Normal gameplay refreshes all admitted faces every frame. The [shadow history check](../../../tools/forward_plus/README.md#check-local-shadow-history) tests which maps could be reused while still forcing every draw.

## Shadow history

Each candidate needs a matching light owner, domain, mount and face, projection and position, slot rectangle and layer, backing allocation generation, device and coordinate origin. The last completed submission supplies the comparison. A cancelled frame drops history. A denied tile leaves the next frame with no assignment. Cascades never enter the local history.

The diagnostic adapter compares dynamic vertex and skinned streams byte for byte per distinct range and tracks terrain, uploaded routes, scenery batches, wind and plant alpha changes. Traffic instances use overlapping 16 m cells. Changes dirty the old and new occupied cells, including removals and pose changes within one cell. A change anywhere in an uploaded scenery batch conservatively invalidates lights using that batch. Missing or unbounded inputs force redraw. The adapter compares every predicted hit with actual depth values after the submission fence. The snapshot copies and GPU readback run only in diagnostic mode. Each local face includes foliage impact motion, leaf coverage, elevation blend inputs and the sampled atlas revision. With reuse enabled, the scheduler reserves storage first and charges face and texel budgets only for dirty tiles. A rejected update invalidates the entire group and leaves its direct lighting intact. The depth recorder skips denied faces. See the [budget and motion tests](../../../tools/forward_plus/README.md#check-moving-casters-and-budget-limits) for diagnostics. The offline reuse fixture checks preservation against the same previous samples. It deliberately refreshes the first six lantern faces once to exercise mixed clear and load behavior.

## Diagnostics

Start the game with `--debug-fps` to print the submitted, admitted, invalid and capacity-rejected source counts. The mask byte count excludes the reserved 65,536 bytes of cloud transmission. The shadow line reports the current fleet selection. GPU timestamps cover the cull, shadow, far, near, scenery and post passes. A missing sample prints `timestamps unavailable`.

The diagnostic copy runs after the final timestamp. At the next submission fence, the CPU reads the column, row and logarithmic depth slab for the centre pixel at 100 m. This probe reports the previous frame's potential linear word tests, coarse block tests, fine word tests and surviving candidates for the same sample. It uses no scene-depth read and does not estimate a whole-frame total. An empty grid needs no transfer. For area-weighted work on a plane, run `compare_lights`.

The ordered pass validator checks declared input ranges, extents and prior writes in offscreen replay. A skipped input must be omitted by its consumer or imported with a valid fallback. The validation result describes layout changes. The live backend still emits its own barriers.

## Route uploads

Each of the three upload lanes receives a [ticket](upload.hpp) for an unpublished mesh allocation. The submission thread issues a fresh generation even when a worker can reuse a retired buffer. A refresh also names its previous allocation. Completion must still match the device, route origin, source, live slot and camera view. The worker can write private memory and return a result. Only the submission thread can install the result.

Run `tests/Test-RoutePaint.ps1 -Build build/railway/Release` to exercise host and device pressure on the 750 m window with simultaneous cell uploads. The test requires consecutive Vulkan readbacks across publication. Set `ENGINE_TEST_ROUTE_TIMINGS=1` for CPU stage durations and the completed district status. The capture waits up to 240 seconds without extending the two measurement windows.

## Light and depth passes

`recordLighting` reads the installed grid and cloud inputs from one frame. It skips dispatch on an empty grid. A sun elevation component above 0.12 and nonzero cloud cover enable the cloud region of the same dispatch. The compute-to-fragment barrier covers both outputs. The offscreen lighting comparison calls the same entry point.

The adapter builds a `DepthPlan` before recording. Each view holds its camera, tile, caster ranges, terrain rows, scenery selection and character visibility. `prepareDepth` makes spare layers readable when storage is new. `recordDepth` clears the shared workshop and directional atlas, then clears once per occupied fleet layer. Consecutive faces can share a layer. The renderer rejects a missing, repeated out-of-order or out-of-bounds layer before drawing. The renderer uses common terrain and scenery recorders for camera and light views. When reuse is enabled for verification, unchanged layers skip the pass. Mixed layers load the existing depth attachment and clear only dirty tile rectangles. The shared atlas can preserve a workshop square while refreshing the directional strip. New storage always uses the clear pass before a tile can be retained.

## Opaque scene and route shadows

The renderer draws far and near geometry in one render pass with a single depth clear. The far viewport ends at the reversed-Z boundary where the near viewport starts. Opaque vertices use eye-relative transforms. The globe, avatar and transparent draws retain the normal view projection. The near view inserts the resident hall and train ranges among animated vertices, then draws terrain, scenery, skin and outlines. The backend draws the prepared workshop panels after the avatar and outlines.

The route worker tags deck and approach triangles from the solved sheet. It tags raised rails, girders, guards and piers separately from ground surfaces, paint, sleepers and clips. After clipping, the upload worker coalesces the surviving casters into spans within the original GPU buffer. Before selecting any light view the adapter removes whole uploads with no caster spans from the light candidate list. Mixed uploads intersect the spans with the visible groups for each local light and directional cascade. Excluded geometry has no shadow draw commands. It retains its colour, depth, contact geometry and shadow reception.

## Transfers, transparency and presentation

1. After the frame fence, stage any new book artwork. Copy it before using the page texture. The print pass draws into its own paper target only when the submitted print range is nonempty. The plant upload covers at most four layers per frame in the inactive bank. Each transfer moves its touched subresources to transfer destination and then to fragment-readable layout. Switch banks only after the final upload fence.
2. Finish the opaque pass before sampling scene colour and depth. Draw glass only when its range is nonempty. A moving exposure also needs the glass depth draw. The internal mechanism and rotor accumulate in separate targets, clearing depth between moments. Their offsets refer to one moment buffer. The application supplies the frozen camera, shutter interval, random seed and front-to-back order.
3. The first output subpass resolves water, sky, opaque surfaces, glass and moving layers. Empty glass and exposure inputs are disabled in the resolve constants. The second subpass masks the hub when required, then draws unindexed and indexed particles in order.
4. An open inventory loads the resolved output into a separate pass and draws the backdrop, held items and final interface. Otherwise the interface finishes the output pass. Overlay order is print, workshop panels, inventory backdrop and interface.
5. The application selects an acquired image and owns the frame fence. The queue submission waits for that image at colour output and for an optional train transfer at vertex input. The image-specific semaphore orders presentation. Offscreen clients submit their command buffers directly and read their output without acquiring or presenting images.

## Resize and device loss

The [drawable](recovery.hpp) tracks both the requested window size and the installed Vulkan extent. A zero width or height suspends drawing. The next valid extent rebuilds the attachments even if the window returned to its original size. The frame carries both device and extent generations. Its projection and Forward+ grid use the installed extent. A resize keeps compatible route tickets.

On device loss the application requests cancellation before joining the three upload lanes. A mapped worker releases its private destination. The replacement device gets a fresh generation, so a transfer from the failed device cannot become visible. The same draw call retries with the pending drive input if submission has yet to consume it. A completed scene update gets zero additional elapsed time on retry. The existing limit of three losses within 1,800 presented frames still applies.

Run `tests/Test-LiveContinuity.ps1 -Build build/railway/Release` for the hidden recovery check and add `-Visible` for fullscreen. The scripted check uses a triangle through the normal route writer and pauses after half the bytes reach mapped Vulkan memory. It injects a device loss during truck startup and another during driving. The trace must show cancellation and worker shutdown, a new generation and the same frame and tick at replay, with the original window and display mode preserved.

## Upload and recovery sequence

1. After the previous submission fence signals, the application drains completed route transfers. It checks display eligibility and the current candidate before adopting a district, cell or refresh. Deferred transfers retain the published data. The scene controls publication of contacts and coverage.
2. The lighting adapter retains coherent point and beam data for the frame. It reserves valid descriptors, then grows bound buffers transactionally. A failed replacement leaves its previous descriptor intact. Admission runs again against the available storage. Shadow assignment follows and caster selection uses that same selection.
3. Compute writes the cluster masks and optional cloud region. Its write-to-read dependency precedes fragment consumers. Shadow passes clear each funded fleet layer once. Both lanterns sharing a layer finish before it becomes readable.
4. A device loss records the operation, device, session, frame and simulation tick, plus the last available GPU checkpoints. The application preserves its window, driving clock and pending controls. Teardown joins the route upload pool before releasing device objects. A replacement starts with fresh lighting buffers, assignments and probe state.
5. The interactive application offers retry or cancellation when reconstruction fails or three losses occur within 1,800 presented frames. The benchmark exits on failed reconstruction. To check that path, set `ENGINE_TEST_REBUILD_FAILURE=1` for `PassingThrough --engine-road-recover`. Its expected result is a nonzero exit with a `rebuild failed` diagnostic identifying the adapter, driver, frame and operation. Leave the variable unset for normal recovery.
