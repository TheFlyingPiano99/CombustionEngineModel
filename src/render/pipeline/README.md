# Renderer components

Build the isolated targets and run the CPU checks from the repository root.

```sh
cmake -S src/render/pipeline -B build/render
cmake --build build/render
ctest --test-dir build/render --output-on-failure
build/render/render_replay src/render/pipeline/sample.frame
```

`render_api` exposes owned values and pure math. `render_core` owns admission, placement, fixture input and resource tracking. `render_vulkan` records mask and cloud compute and the fragment visibility barrier. The executable supplies the Vulkan loader. CMake rejects extra linked targets and scans the headers, including the shared geometry header, for dependencies outside this boundary.

The application adapter still owns the live scene, draw recording, uploads, device and presentation. The standalone reader exercises resource references and frame data. Pixel comparisons use the [offscreen Vulkan client](../../../tools/forward_plus/README.md). Full-scene replay and migration of the other passes remain in progress.

## Ownership and coordinates

Submit by value. Passing an lvalue copies the arrays. Moving a frame transfers its storage and the producer must relinquish mutable aliases. Retain the immutable snapshot through the last submission fence. Mesh, material and texture slots have distinct types. Increment generation on slot reuse and revision on content replacement. Bind only the exact device, origin, generation and revision.

`Resources` runs on the submission thread. A replacement needs room for both allocations, including any retired storage. Its factory must finish the allocation and upload before publishing. Failed attempts leave the old entry intact. Mark each use with its submission fence, then call `complete` with the highest contiguous completed fence. Device replacement requires a new table. The application still owns cancellation and joining of upload workers.

Frames use scene units, seconds and an explicit units-per-metre scale. Positions and bounds share the displayed origin. Camera forward gives positive view depth, right is positive screen X and down is positive framebuffer Y. A sphere stores centre XYZ and radius. Beam reach uses scene units, near distance uses metres and cone half angles use radians. Near and far reversed-Z frusta share the mask grid.

## Fixture format

`render_replay` reads whitespace-separated records until EOF. Each header is followed by the declared draws, then the declared flames. IDs and revisions are decimal. The fixture camera is at zero, looking along +Z with +Y down, a 90 degree vertical field of view and one unit per metre. Meshes use translation only. The reader reports resource revisions, draw and light counts and required mask bytes. Fixtures contain references, with no external asset loading.

```text
frame-v1 frame device origin width height seconds drawCount lightCount
draw meshSlot generation revision materialSlot generation revision first count x y z radius
flame x y z boundingRadius red green blue
```

## Local lighting

The live adapter validates powered sources and checks dispatch, storage and shader limits before assigning shadow maps. When constrained, it keeps the workshop source first, then ranks vehicle groups and flames by priority, apparent size and identity. Normal frames preserve input order during admission. Traffic keeps its physical beams at billboard range and consumes no shadow depth. A denied shadow leaves the direct source intact.

The starting fleet budget in `planLighting` is eight 1024 × 1024 D32-equivalent layers, 32 face draws and 8,388,608 face texels. A funded workshop map consumes one face and 4,194,304 texels. Two lanterns can share a layer. Resident IDs get a 10% score bonus. Sky cascades and cloud attenuation run independently. The face counter excludes clears and the fleet memory estimate excludes driver padding and transient replacement storage. There is no depth reuse yet. All admitted faces refresh every frame.

## Diagnostics

Start the game with `--debug-fps` to print the submitted, admitted, invalid and capacity-rejected source counts. The mask byte count excludes the reserved 65,536 bytes of cloud transmission. The shadow line reports the current fleet selection. GPU timestamps cover the cull, shadow, far, near, scenery and post passes. A missing sample prints `timestamps unavailable`.

The diagnostic copy runs after the final timestamp. At the next submission fence, the CPU reads the column, row and logarithmic depth slab for the centre pixel at 100 m. This probe reports the previous frame's potential linear word tests, coarse block tests, fine word tests and surviving candidates for the same sample. It uses no scene-depth read and does not estimate a whole-frame total. An empty grid needs no transfer. For area-weighted work on a plane, run `compare_lights`.

The ordered pass validator checks declared input ranges, extents and prior writes in offscreen replay. A skipped input must be omitted by its consumer or imported with a valid fallback. The validation result describes layout changes. The live backend still emits its own barriers.

## Upload and recovery sequence

1. After the previous submission fence signals, the application drains completed route transfers. It checks display eligibility and the current candidate before adopting a district, cell or refresh. Deferred transfers retain the published data. The scene controls publication of contacts and coverage.
2. The lighting adapter retains coherent point and beam data for the frame. It reserves valid descriptors, then grows bound buffers transactionally. A failed replacement leaves its previous descriptor intact. Admission runs again against the available storage. Shadow assignment follows and caster selection uses that same selection.
3. Compute writes the cluster masks and optional cloud region. Its write-to-read dependency precedes fragment consumers. Shadow passes clear each funded fleet layer once. Both lanterns sharing a layer finish before it becomes readable.
4. A device loss records the operation, device, session, frame and simulation tick, plus the last available GPU checkpoints. The application preserves its window, driving clock and pending controls. Teardown joins the route upload pool before releasing device objects. A replacement starts with fresh lighting buffers, assignments and probe state.
5. The interactive application offers retry or cancellation when reconstruction fails or three losses occur within 1,800 presented frames. The benchmark exits on failed reconstruction. To check that path, set `ENGINE_TEST_REBUILD_FAILURE=1` for `PassingThrough --engine-road-recover`. Its expected result is a nonzero exit with a `rebuild failed` diagnostic identifying the adapter, driver, frame and operation. Leave the variable unset for normal recovery.
