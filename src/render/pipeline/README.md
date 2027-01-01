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
