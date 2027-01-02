# Forward+ lighting comparison

Run the game's [compute shader](../../src/shaders/forward_plus.comp) and [local lighting](../../src/shaders/lighting.glsl) on an offscreen plane. Compare linear word traversal with bounded block summaries using the same inputs and draw. New game builds use summaries by default. Configure with `-DENGINE_FORWARD_PLUS_SUMMARY=OFF` for the linear fallback. Existing CMake builds retain their cached choice.

For native game scenes, see the [offline reference report, images and comparison commands](results/reference/README.md).

## Compare native traversal modes

Run the two modes from the same Release binary and resource directory. Supply the executable, a `glslc` compiler or compatible wrapper and a fresh output directory. The script creates separate packages, builds every shader that includes `lighting.glsl` and checks that the two scene shaders differ. The installed files are left untouched.

```sh
python tools/forward_plus/paired_replay.py build/railway/Release/PassingThrough.exe build/vulkan-local/glslc.cmd build/paired-check
python tools/forward_plus/paired_replay.py build/railway/Release/PassingThrough.exe build/vulkan-local/glslc.cmd build/paired-time --timings --scene night-drive intersection
```

Run the first command with synchronization validation enabled. Disable layers before timing. The default scenes include the frozen workshop, a 64-car night drive, dock, globe and a junction with four queues of 16 cars. The timing command alternates which mode runs first across three runs per adapter. Every subsequent capture is compared with that scene's initial linear image on the same adapter. The report checks light counts, shadow faces and mask sizes. Use `--gpu discrete` or `--gpu integrated` to restrict the run to one adapter class.

For a fallback check, capture the dock in both packages with all local depth budgets set to zero. Then allow six face updates per frame with reuse and compare the warmed image with the fully funded baseline.

```sh
python tools/forward_plus/reference.py build/paired-check/linear/Release/PassingThrough.exe build/zero-linear --scene dock --gpu discrete --shadow-budget 0 0 0
python tools/forward_plus/reference.py build/paired-check/summary/Release/PassingThrough.exe build/zero-summary --scene dock --gpu discrete --shadow-budget 0 0 0 --compare build/zero-linear/run-1
python tools/forward_plus/reference.py build/paired-check/summary/Release/PassingThrough.exe build/limited --scene dock --gpu discrete --shadow-budget 1 6 393216 --shadow-reuse --compare build/paired-check/discrete/dock/run-1/linear
```

## Measure the moving outdoor camera

From the packaged Release directory, run the following in PowerShell with validation disabled. Repeat each fixed-detail run twice. The loaded camera moves outside after the workshop warm-up. Read the outdoor window from the comparison line in each log. Set `ENGINE_TEST_ROUTE_REFRESH=1` for the large district refresh counts.

```powershell
$env:ENGINE_TEST_WORKSHOP_COMPARE='loaded'
$env:ENGINE_PRESENT_MODE='mailbox'
foreach ($scene in 'outside','outside-night','adaptive','adaptive-night') {
    $env:ENGINE_TEST_HANGAR_EXIT=$scene
    ./PassingThrough.exe --engine-baseline 2> "$scene.err"
    Select-String -Path "$scene.err" -SimpleMatch '[comparison] outside'
}
```

## Check optional passes

Use the hidden workshop fixture with a fixed exposure interval, a spinning propeller and the inventory open. The capture must include glass, rotor samples, inventory geometry and UI. Compare it with the same options on the previous build. The standard frozen workshop provides the shutter-off case.

```sh
python tools/forward_plus/reference.py build/railway/Release/PassingThrough.exe build/railway/optional-before --optional-passes
# Rebuild with the changes to check.
python tools/forward_plus/reference.py build/railway/Release/PassingThrough.exe build/railway/optional-after --optional-passes --compare build/railway/optional-before/run-1
```

The standalone Vulkan verification also uploads a document plate and draws the production workshop UI shaders into an offscreen attachment. It checks the sampled pixel and executes both skipped-print cases with empty bindings. Its Vulkan instance requests no surface extensions and the device needs no swapchain.

## Verify the interface without a window

Configure the renderer independently, then use an existing game build for the live input and compiled shaders. The script runs the hidden game fixture and the standalone windowless renderer twice. Use a fresh output directory so a previous capture cannot mask a missing file.

```sh
cmake -S src/render/pipeline -B build/pipeline-standalone -DBUILD_TESTING=ON
cmake --build build/pipeline-standalone --config Release
ctest --test-dir build/pipeline-standalone -C Release --output-on-failure
python tools/forward_plus/reference.py build/railway/Release/PassingThrough.exe build/railway/interface-check --optional-passes --verify-ui build/pipeline-standalone/Release/render_replay.exe build/railway/share/PassingThrough/shaders
```

Use `--scene workshop` in place of `--optional-passes` to check the smaller HUD. Use `--capture-ui` alone with either fixture to save the inputs for later replay. From the repository root, replay a single saved draw with the following command. Append a zero-based Vulkan adapter index if needed.

```sh
build/pipeline-standalone/Release/render_replay.exe --interface build/railway/interface-check/run-1/interface.ptui build/railway/share/PassingThrough/shaders build/railway/interface-check/run-1/interface.bgra
```

## Verify the globe without a window

Use the standalone build above. The following command records two offline globe frames and compares the live images against the original reference. Each run also reconstructs the whole frame from its own [PTGL resources](../../src/render/pipeline/README.md#replay-a-complete-globe-frame) without a surface or game process. Allow about 320 MB of free space for both runs.

```sh
python tools/forward_plus/reference.py build/railway/Release/PassingThrough.exe build/railway/globe-check --compare tools/forward_plus/results/reference --verify-globe build/pipeline-standalone/Release/render_replay.exe build/railway/share/PassingThrough/shaders
```

Replay one recorded frame with the command below. The default uses the first matching Vulkan vendor and device ID, falling back to adapter zero when no device matches. An optional trailing adapter index overrides that selection. Check the printed device and driver when comparing results across machines.

```sh
build/pipeline-standalone/Release/render_replay.exe --globe build/railway/globe-check/run-1/globe.ptgl build/railway/share/PassingThrough/shaders build/railway/globe-check/run-1/globe.bgra
```

## Check local shadow history

Run the offline fixture with forced redraw and the optional depth comparison enabled.

```sh
python tools/forward_plus/reference.py build/railway/Release/PassingThrough.exe build/railway/history-check --shadow-history --compare tools/forward_plus/results/reference
```

The workshop lamp and two six-face dock lanterns exercise separate shadow targets. The night drive and globe have no funded local faces. Each predicted hit must have identical depth samples to the completed predecessor for that slot. The report lists the final unchanged and forced face counts. GPU readback and CPU comparison add significant overhead, so exclude these runs from performance measurements. The `shadow_probe` and `render_pipeline` tests independently exercise caster changes, spatial invalidation, storage replacement, origin and device transitions and rejection of an incorrect hit.

To exercise the opt-in load and clear path, repeat the comparison against the forced-redraw output.

```sh
python tools/forward_plus/reference.py build/railway/Release/PassingThrough.exe build/railway/reuse-check --shadow-reuse --compare build/railway/history-check/run-1
```

The dock fixture redraws one lantern on frame three while preserving the other six faces on the same layer. The script checks the readback and requires all static local faces to be reused in the last twelve dock and workshop frames. Directional shadows always refresh. This setting is restricted to the offline fixture.

## Check moving casters and budget limits

Build `shadow_depth_tests` and `shadow_probe_tests` in the application build. The windowless depth test uses the production recorder, scene and canopy shaders and separate retained and forced D32 images. It tests all available graphics adapters that support the depth format. It compares all occupied pixels, including the three directional rectangles on a reduced shared atlas and both lanterns at their original resolution. The test changes caster geometry, wind, impacts, seasonal leaf retention, alpha coverage, light projection, origin and slot ownership. It replaces the fleet image and recreates the logical device while keeping the previous CPU history.

```sh
ctest --test-dir build/railway -C Release -R "^(shadow_depth|shadow_probe|render_pipeline)$" --output-on-failure
python tools/forward_plus/reference.py build/railway/Release/PassingThrough.exe build/railway/dock-check --shadow-motion --shadow-failure --compare build/railway/history-check/run-1
python tools/forward_plus/reference.py build/railway/Release/PassingThrough.exe build/railway/zero-check --shadow-budget 0 0 0
```

The hidden dock run injects a failed second-layer allocation on frame 5. The first two lanterns must keep their maps and the denied third lantern must retain its direct light. Frames 7–18 move one lantern, then frame 19 restores its pose. Each of these thirteen frames must update six faces and 393,216 texels, leaving the neighbouring six faces intact.

`--shadow-budget LAYERS FACES TEXELS` overrides the offline limits. Use values from zero up to the defaults of 8, 32 and 8,388,608 respectively. Compare images with the same lights casting shadows in the final frame. For example, the dock with `--shadow-reuse --shadow-budget 1 6 393216` updates one lantern per frame and retains both after warm-up. Compare it with the fully funded forced reference. Forced redraw with that six-face limit can only shadow one lantern. The per-frame `[shadow-work]` report separates updated and reused faces, updated texels, caster draw calls, fleet layers and allocated bytes. It distinguishes frustum misses, invalid layouts, layer, byte, face and texel limits and failed allocations. The CSV records per-run peaks. A valid fallback descriptor still requires one backing layer when no fleet faces are assigned.

## Time local shadows

Use a Release build with validation disabled. Run the forced reference first, then compare reuse on the same adapter. Repeat with `--gpu integrated`. For the moving case, pass `--shadow-motion` to both commands and use fresh output directories. Omit `--shadow-motion` for the stationary dock or use `--scene workshop` to exercise the lamp.

```sh
python tools/forward_plus/reference.py build/railway/Release/PassingThrough.exe build/railway/forced --timings --scene dock --gpu discrete
python tools/forward_plus/reference.py build/railway/Release/PassingThrough.exe build/railway/retained --timings --scene dock --gpu discrete --shadow-reuse --compare build/railway/forced/run-1
```

The timing path publishes history after the frame fence without mapping or copying depth. It suppresses detailed shadow counters and the deliberate partial refresh on frame three. Motion advances on each warm-up and sample frame using the same index on both paths. The final image transfer follows the 600 samples. Each of three runs uses 120 warm-up frames. Compare the median of the three p95 values for each metric. The shadow interval includes directional depth and any print or plant atlas updates. The remaining GPU intervals separate the opaque scene, character and glass, two shutter passes and final resolve and output. CPU extraction includes display selection, uploads, light packing and caster extraction. It excludes the frame fence, image acquisition and command recording. Check diagnostics separately with the commands above.

## Check the reversed-Z boundary

Use the native night drive on the same GPU and driver for both builds. The optional split check moves the boundary to 48 m for this fixture so both frusta contribute. Each run saves the final colour image and a 1920 × 1080 float32 opaque depth buffer before glass. The second command compares colour through the native reference harness and checks every depth byte. Both commands repeat the capture twice. The normal runtime keeps its configured split and performs no diagnostic copy.

```sh
python tools/forward_plus/reference.py build/railway/Release/PassingThrough.exe build/railway/split-before --split-check
# Rebuild the runtime with the changes to check.
python tools/forward_plus/reference.py build/railway/Release/PassingThrough.exe build/railway/split-after --split-check --compare build/railway/split-before/run-1
```

## Reproduce the comparison

Use CMake 3.20+, a C++20 compiler, Vulkan headers and loader, glslc and Python 3. Run from the repository root with a Vulkan device supporting graphics, compute and timestamps. No window, assets or network access are needed.

```sh
cmake -S tools/forward_plus -B build/light-comparison -DCMAKE_BUILD_TYPE=Release
cmake --build build/light-comparison --config Release
cd build/light-comparison
./compare_lights --verify
./compare_lights --check 0
./compare_lights 3 24 0 > results.csv 2> checks.log
python3 ../../tools/forward_plus/summarize.py results.csv
```

With a multi-configuration generator, invoke `./Release/compare_lights` from the same directory. The positional arguments are warm-up pairs, timed pairs and zero-based Vulkan device index. Check the process exit code and the selected device in `checks.log` before interpreting the CSV. Keep each run separate. To collect longer hardware samples use `120 600` and repeat three times per device. Keep resolution, driver and power settings fixed and other workloads idle.

For a qualification series redirect each process to a separate CSV and its stderr to a matching `.log` file. Use the same stem, for example `run-1.csv` and `run-1.log`. Run `python ../../tools/forward_plus/qualify.py run-1.csv run-2.csv run-3.csv > stages.csv` to validate the series. The report lists each run's stage medians, nearest-rank p95 and logical mask intersections per pixel. The console reports the median of each group of three p95 values. The command returns a nonzero status if a threshold fails or the logs lack CPU timings.

## What is measured

- Each sample rebuilds the light masks, makes them visible to the fragment shader and draws one triangle to an RGBA32F attachment. The empty case skips compute. A pair renders both versions and the first version alternates each pair.
- Vulkan timestamps bracket compute and the color pass. The total is measured from the first to the last timestamp. Per-stage timings can overlap on hardware. Host setup, submission waits, readback and comparisons are outside the GPU timestamps.
- CPU timings start with packing and uploading the current records. `pack_ms` ends at upload, `host_ms` at queue submission and `frame_ms` at queue completion. The last interval includes GPU waiting. Record generation, readback, query retrieval and CSV output occur outside those intervals. Allocation totals include the live Vulkan buffers and images, including readback buffers, with the driver’s padding. Device-local bytes are a subset.
- `--check` runs all six scenes at 1920 × 1080 and 1919 × 1079. The odd-sized pass translates both eye and sources. A CPU sphere test checks every slab, mask word, summary bit and padded tail against the GPU. It uses no timing samples.
- During the first warm-up pair the harness compares all rendered channels bit for bit, rejects non-finite results and checks for illumination in every nonempty case. It reads back the current masks once to count logical word intersections and candidates per pixel at the plane depth. Driver-level memory transactions can differ.
- The receiver is at 100 m in a 1920 × 1080 viewport with a 60° vertical field of view. Unshadowed point emitters at 99 m use the existing flame profile with a 2 m bounding radius. Distributed sources fill a square grid in row order, leaving the last row partial when necessary. The shuffled scene permutes the same 128 × 128 grid with a fixed seed of 42.
- The overlap test places all emitters on the view axis. Only a central 32 × 32 scissor is shaded. The culler still covers the full viewport. Compare modes within this case only.
- The benchmark isolates local lighting. It excludes shadow-map generation and sampling, sky, transparent layers, scene preparation, material overdraw, streaming and presentation. See the [results](../../docs/forward-plus-comparison.md) and [full renderer qualification plan](../../openspec/changes/archive/2027-01-02-isolate-forward-plus-renderer/design.md#qualification).


## Profile verification

`--verify` draws a two-triangle rectangle with a shared diagonal edge. The central 32 × 32 samples compare linear and summary traversal bit for bit and both against a shader that loops over all 1,025 sources. Only IDs 32, 63, 1,023 and 1,024 should survive the three masks. The other sources produce common summary bits with disjoint fine bits. The test checks the exact surviving IDs and linear RGB before tone mapping.

At the central sample the point lantern has six views but contributes once, with red intensity 1/3. The axial reflector contributes green 8/13. The workshop cone and flame each reach the 0.62 toon band with blue gains 0.5 and 1, yielding 0.93. All four are unoccluded. The remaining samples use the absolute and relative tolerances in the renderer design.

Pass a zero-based Vulkan device index after `--verify` to select an adapter. For example, `./Release/compare_lights --verify 1` runs the second adapter in a multi-configuration build.

The verification shaders exercise the game's painted surfaces for opaque objects and propellers, the shared glass and smoke tint with different pigments, character lighting and vehicle-only water reflections. The brute-force variant applies each receiver's expected scale and fill independently. Two cloud checks sample the same point under a low cloud deck, first with a populated light grid and then with zero local lights and the previous buffers still bound. The second draw must retain the traced attenuation and report zero residual local illumination. Additional draws probe cube-face seams against alternating lit and occluded depth tiles, denied lights and directional Sun and Moon shadows with no local shadow budget.

On the Radeon 660M and RTX 3050 Ti, each of the thirteen fixtures passed both comparisons at all 1,024 samples under synchronization validation. Cloud transmission at the grid origin was 0.0383847 before and after removing the lights. These tests cover lighting contributions before blending. They do not measure performance.

For synchronization checks set `VK_INSTANCE_LAYERS=VK_LAYER_KHRONOS_validation` and `VK_LAYER_ENABLES=VK_VALIDATION_FEATURE_ENABLE_SYNCHRONIZATION_VALIDATION_EXT` and inspect both output streams. Timing runs should omit the layers.
