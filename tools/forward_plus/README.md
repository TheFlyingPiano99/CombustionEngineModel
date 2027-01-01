# Forward+ lighting comparison

Run the game's [compute shader](../../src/shaders/forward_plus.comp) and [local lighting](../../src/shaders/lighting.glsl) on an offscreen plane. Compare the current word traversal with the proposed block summaries using the same inputs and draw. The game defaults to linear traversal. Configure the application with `-DENGINE_FORWARD_PLUS_SUMMARY=ON` to opt into the same bounded summary shader.

## Reproduce the comparison

Use CMake 3.20+, a C++20 compiler, Vulkan headers and loader, glslc and Python 3. Run from the repository root with a Vulkan device supporting graphics, compute and timestamps. No window, assets or network access are needed.

```sh
cmake -S tools/forward_plus -B build/light-comparison -DCMAKE_BUILD_TYPE=Release
cmake --build build/light-comparison --config Release
cd build/light-comparison
./compare_lights --verify
./compare_lights 3 24 0 > results.csv 2> checks.log
python3 ../../tools/forward_plus/summarize.py results.csv
```

With a multi-configuration generator, invoke `./Release/compare_lights` from the same directory. The positional arguments are warm-up pairs, timed pairs and zero-based Vulkan device index. Check the process exit code and the selected device in `checks.log` before interpreting the CSV. Keep each run separate. To collect longer hardware samples use `120 600` and repeat three times per device. Keep resolution, driver and power settings fixed and other workloads idle.

## What is measured

- Each sample rebuilds the light masks, makes them visible to the fragment shader and draws one triangle to an RGBA32F attachment. The empty case skips compute. A pair renders both versions and the first version alternates each pair.
- Vulkan timestamps bracket compute and the color pass. The total is measured from the first to the last timestamp. Per-stage timings can overlap on hardware. Host setup, submission waits, readback and comparisons are outside the timed span.
- During the first warm-up pair the harness compares all rendered channels bit for bit, rejects non-finite results and checks for illumination in every nonempty case. It reads back the current masks once to count logical word intersections and candidates per pixel at the plane depth. Driver-level memory transactions can differ.
- The receiver is at 100 m in a 1920 × 1080 viewport with a 60° vertical field of view. Unshadowed point emitters at 99 m use the existing flame profile with a 2 m bounding radius. Distributed sources fill a square grid in row order, leaving the last row partial when necessary. The shuffled scene permutes the same 128 × 128 grid with a fixed seed of 42.
- The overlap test places all emitters on the view axis. Only a central 32 × 32 scissor is shaded. The culler still covers the full viewport. Compare modes within this case only.
- The benchmark isolates local lighting. It excludes shadow-map generation and sampling, sky, transparent layers, scene preparation, material overdraw, streaming and presentation. See the [results](../../docs/forward-plus-comparison.md) and [full renderer qualification plan](../../openspec/changes/isolate-forward-plus-renderer/design.md#qualification).


## Profile verification

`--verify` draws a two-triangle rectangle with a shared diagonal edge. The central 32 × 32 samples compare linear and summary traversal bit for bit and both against a shader that loops over all 1,025 sources. Only IDs 32, 63, 1,023 and 1,024 should survive the three masks. The other sources produce common summary bits with disjoint fine bits. The test checks the exact surviving IDs and linear RGB before tone mapping.

At the central sample the point lantern has six views but contributes once, with red intensity 1/3. The axial reflector contributes green 8/13. The workshop cone and flame each reach the 0.62 toon band with blue gains 0.5 and 1, yielding 0.93. All four are unoccluded. The remaining samples use the absolute and relative tolerances in the renderer design.

For synchronization checks set `VK_INSTANCE_LAYERS=VK_LAYER_KHRONOS_validation` and `VK_LAYER_ENABLES=VK_VALIDATION_FEATURE_ENABLE_SYNCHRONIZATION_VALIDATION_EXT` and inspect both output streams. Timing runs should omit the layers.
