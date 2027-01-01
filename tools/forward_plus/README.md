# Forward+ lighting comparison

Run the game's [compute shader](../../src/shaders/forward_plus.comp) and [local lighting](../../src/shaders/lighting.glsl) on an offscreen plane. Compare the current word traversal with the proposed block summaries using the same inputs and draw. Only the comparison target defines `FORWARD_PLUS_SUMMARY`. The application keeps its existing traversal.

## Reproduce the comparison

Use CMake 3.20+, a C++20 compiler, Vulkan headers and loader, glslc and Python 3. Run from the repository root with a Vulkan device supporting graphics, compute and timestamps. No window, assets or network access are needed.

```sh
cmake -S tools/forward_plus -B build/light-comparison -DCMAKE_BUILD_TYPE=Release
cmake --build build/light-comparison --config Release
cd build/light-comparison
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
