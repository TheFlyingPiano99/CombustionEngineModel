# Forward+ lighting performance comparison

New configurations enable the bounded summary traversal. Set `-DENGINE_FORWARD_PLUS_SUMMARY=OFF` to restore linear traversal. Changing the option rebuilds the shaders. Existing builds retain their cached setting. Local shadow reuse stays confined to the reference fixture because its extra CPU work outweighed the GPU savings in the dock measurements.

## Traversal qualification

The [RTX measurements](../tools/forward_plus/results/rtx3050ti-host.csv) and [Radeon measurements](../tools/forward_plus/results/radeon660m-host.csv) include the per-frame CPU cost of packing and uploading the sources, recording commands and queue submission. Each entry below gives linear → summary time in milliseconds, using the median of three p95 values from 600 pairs after 120 warm-up pairs. The host column stops at submission. The frame column also includes the wait for GPU completion. The timestamps measure only culling and shading. See [measurement details](../tools/forward_plus/README.md#what-is-measured).

| GPU | Scene | GPU p95 | Host p95 | Frame p95 |
| --- | --- | ---: | ---: | ---: |
| RTX | empty | 0.184 → 0.185 | 0.082 → 0.081 | 0.385 → 0.391 |
| RTX | small | 0.161 → 0.160 | 0.088 → 0.089 | 0.380 → 0.384 |
| RTX | partial | 4.334 → 1.299 | 0.247 → 0.257 | 4.861 → 1.750 |
| RTX | sparse | 14.863 → 3.016 | 0.442 → 0.440 | 15.563 → 3.817 |
| RTX | shuffled | 17.780 → 12.978 | 0.439 → 0.446 | 18.537 → 13.788 |
| RTX | overlap | 8.915 → 8.917 | 0.432 → 0.430 | 9.668 → 9.675 |
| Radeon | empty | 0.340 → 0.339 | 0.075 → 0.076 | 0.556 → 0.567 |
| Radeon | small | 0.508 → 0.479 | 0.092 → 0.091 | 0.694 → 0.710 |
| Radeon | partial | 12.618 → 4.243 | 0.325 → 0.319 | 13.153 → 4.823 |
| Radeon | sparse | 48.238 → 11.571 | 0.667 → 0.663 | 49.216 → 12.496 |
| Radeon | shuffled | 50.907 → 37.303 | 0.605 → 0.628 | 51.709 → 38.196 |
| Radeon | overlap | 5.313 → 5.263 | 0.336 → 0.347 | 6.168 → 6.085 |

Both devices cleared the sparse threshold of a 15% reduction and stayed within the 5% regression limit on the small, shuffled and overlapping tests. The RTX used 70,472,160 bytes of explicit buffer and image allocations and the Radeon used 68,670,256 bytes. Both modes reuse the same allocations. These numbers cover the offscreen test, including readback. The native application reports its device-local peak separately.

The display's native extent was 1920 × 1080. Under synchronization validation both adapters passed all six scenes at that extent and at 1919 × 1079 with the eye and lights translated together. Every slab word, summary and tail bit matched the independent CPU test. Both traversals produced identical floating-point pixels, including the 32 × 32 overlap crop.

## Native night scenes

The [native runs](../tools/forward_plus/results/native-traversal.csv) use the same Release executable, seed, camera and assets. Only the shader variant changes. Both the [night drive](../tools/forward_plus/results/reference/night-drive.png) and the [intersection](../tools/forward_plus/results/intersection.png) have 64 cars and 300 local lights. The intersection concentrates four queues on flat test terrain. Both cameras are fixed, with no streaming or local shadow faces. Each cell gives the median of three p95 measurements in milliseconds, linear → summary. The peak covers both variants. CPU draw includes FIFO waits, so use GPU timestamps to compare rendering work.

| GPU | Scene | CPU extraction | CPU draw | GPU scene | GPU total | Peak local bytes |
| --- | --- | ---: | ---: | ---: | ---: | ---: |
| RTX | night-drive | 0.835 → 0.778 | 8.776 → 8.695 | 2.542 → 2.459 | 3.905 → 3.709 | 1,077,018,624 |
| RTX | intersection | 0.845 → 0.940 | 8.694 → 8.690 | 6.490 → 6.442 | 7.521 → 7.362 | 1,077,018,624 |
| Radeon | night-drive | 1.191 → 1.222 | 21.299 → 20.304 | 11.845 → 11.197 | 20.073 → 18.966 | 946,638,640 |
| Radeon | intersection | 1.103 → 1.084 | 31.942 → 31.807 | 25.134 → 24.930 | 30.630 → 30.520 | 946,638,640 |

The [separate validation runs](../tools/forward_plus/results/native-validation.csv) cover the workshop, night drive, dock, globe and intersection on each adapter at 1920 × 1080. All ten comparisons matched exactly under synchronization validation. The 20 timed comparisons against the initial linear captures also matched exactly. No timestamps were missing. The native tests and offscreen workload use different numbers and arrangements of lights, so the sparse stress result does not predict the frame rate of a drive.

## Loaded outdoor camera

The [moving-camera runs](../tools/forward_plus/results/outdoor.csv) use the RTX, 1920 × 1080, mailbox presentation, fixed full detail, 750 traffic residents and summary traversal throughout. Each row gives the mean FPS and the two frame-time percentiles from separate 15-second outdoor windows. The second build caches stationary exterior wall plates and allows a spare district upload buffer to grow by up to one eighth within the source and memory limits. The final revision includes the expanded size of compact district details when calculating that allowance. Both revised builds log refreshes of at least 16 MiB and whether they used the spare buffer. Streaming, worker load and driver stalls vary between runs.

| Build | Local time | Mean FPS | p95 ms by run | p99 ms by run |
| --- | --- | ---: | ---: | ---: |
| Original | 12:00 | 60.5 | 23.3 / 23.4 | 86.5 / 85.4 |
| Original | 22:00 | 61.2 | 28.7 / 22.6 | 77.8 / 81.9 |
| First revision | 12:00 | 64.1 | 23.6 / 19.5 | 76.6 / 44.4 |
| First revision | 22:00 | 63.1 | 21.2 / 24.6 | 82.2 / 70.7 |
| Final | 12:00 | 57.8 | 23.4 / 24.1 | 78.3 / 86.3 |
| Final | 22:00 | 63.9 | 22.3 / 22.1 | 71.4 / 81.0 |

The corrected reserve increased reuse from 50 of 124 large refreshes (40%) to 62 of 126 (49%). Full-detail noon FPS fell from the original 60.5 to 57.8, while night FPS rose from 61.2 to 63.9. These runs do not establish an overall outdoor speedup. With adaptive detail enabled on the same path, one noon run reached 60.4 FPS (p95 23.55 ms, p99 76.84 ms) and one night run reached 64.2 FPS (p95 20.82 ms, p99 75.19 ms). Both missed 70 FPS.

A separate diagnostic night drive with synchronous submission averaged about 6 ms of GPU work. Light culling took 0.05 ms on average, with about 3,200 lights. CPU queue submission took 4.71 ms at the median and 14.95 ms at p95. Scenery preparation reached 6.63 ms at p95. A distant railway sample used 0.20 ms for scene preparation. These are overlapping intervals from the diagnostic run. Normal playback can overlap submission with scene preparation.

## Earlier GPU-only measurements

The [NVIDIA RTX 3050 Ti Laptop GPU](../tools/forward_plus/results/rtx3050ti.csv) used driver 2588573696. The [AMD Radeon 660M](../tools/forward_plus/results/radeon660m.csv) used driver 8388918. Each linked CSV contains six scenes, three runs and both modes, with culling, shading, total GPU time and logical mask intersections.

The table reports the median of the three run p95 values in milliseconds. Each Release run alternated traversal order for 120 warm-up pairs and 600 measured pairs per scene. All six scenes matched bit for bit in the untimed comparison on each run. The shaded area was 1920 × 1080 except for the central 32 × 32 overlap test. See the [reproduction steps](../tools/forward_plus/README.md#reproduce-the-comparison).

| Layout | RTX linear | RTX summary | Change | Radeon linear | Radeon summary | Change |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Empty | 0.150 | 0.151 | +0.5% | 0.338 | 0.339 | +0.2% |
| 64 | 0.160 | 0.159 | -0.4% | 0.524 | 0.478 | -8.8% |
| 4,503 | 4.297 | 1.294 | -69.9% | 12.908 | 4.314 | -66.6% |
| 16,384 ordered | 14.759 | 3.004 | -79.6% | 44.222 | 10.397 | -76.5% |
| 16,384 shuffled | 17.629 | 12.864 | -27.0% | 49.333 | 36.401 | -26.2% |
| 16,384 overlapping | 8.861 | 8.866 | +0.1% | 5.306 | 5.263 | -0.8% |

At 16,384 lights, each linear lookup checks 512 fine words. Grid order reduces that to 16 summary words and about 7.12 fine words on average. Shuffling increases the fine count to 270.59 while leaving the number of candidate lights unchanged. Full overlap still requires all 512 fine words. Both adapters passed the 15% sparse GPU improvement criterion for this draw. The traversal benchmark excludes CPU extraction, presentation, shadow rendering, streaming and the rest of the scene. The full-frame and CPU criteria remain separate.

## Dock shadows

The [per-run dock measurements](../tools/forward_plus/results/dock-shadows.csv) include CPU extraction, CPU draw time, GPU stages, peak device-local usage and final image differences. The [timing commands](../tools/forward_plus/README.md#time-local-shadows) select a hidden 1920 × 1080 window and the summary traversal Release build. Each row gives the median of three p95 measurements in milliseconds, from forced redraw to reuse. Both runs use the same camera and seed. The moving case shifts one lantern along the vertical axis every frame while the other stays in place. The reference clock and simulated wind are frozen.

| GPU | Lanterns | Shadow GPU | CPU extraction | Total GPU | CPU draw including waits |
| --- | --- | ---: | ---: | ---: | ---: |
| RTX | static | 1.033 → 0.333 | 1.359 → 2.182 | 5.110 → 4.458 | 8.594 → 8.715 |
| RTX | moving | 1.006 → 0.665 | 1.792 → 2.744 | 5.174 → 4.824 | 8.648 → 8.960 |
| Radeon | static | 6.532 → 2.451 | 3.077 → 4.813 | 30.349 → 30.254 | 31.902 → 32.826 |
| Radeon | moving | 6.553 → 4.601 | 3.001 → 4.371 | 29.679 → 29.019 | 31.130 → 31.855 |

Each run settles the atlas, warms up for 120 frames and samples 600 frames. Forced runs precede reuse runs. The comparison uses the final frame after the sample window. The CPU draw interval includes acquisition, fence waits and presentation with FIFO pacing. The shadow interval includes directional depth. The timing runs omit validation, light mask sampling, depth transfers and detailed shadow counters.

In separate validation runs on the RTX, the dock initially drew 12 local faces with 63 caster draws and 786,432 texels. Moving one lantern refreshed six faces with 32 draws and 393,216 texels. Static reuse eventually required zero local draws and texels. With a six-face update limit, both lanterns became resident over two frames. All final images matched forced redraw for the same resident lights. Both GPUs also passed the windowless retained-depth tests and receiver comparisons under synchronization validation.

### Frame cost and fallback behavior

All 20 comparisons with the first forced image of the corresponding adapter and motion case matched exactly. Peak device-local use was 1,077,018,624 bytes on the RTX and 946,638,640 bytes on the Radeon in both modes. Shadow reuse reduced GPU depth work but increased CPU extraction in all four cases. Static Radeon GPU p95 ranged from 29.730 to 35.428 ms with reuse. This scene remains above the 14.29 ms frame budget for 70 FPS on that adapter.

The largest measured interval on the stationary Radeon dock was final resolve and output. Its median across the three forced-run medians was 9.91 ms, against 1.72 ms on the RTX. This includes water, cloud composition, particles and UI. The timestamps do not isolate individual effects. The preceding character and glass interval took 4.06 ms on the Radeon and 0.80 ms on the RTX. The CSV separates both intervals and the two shutter passes.

Keep shadow reuse restricted to the reference fixture. The adapter checks submitted geometry bytes to detect changes, and lower shadow time did not translate into a lower p95 CPU draw interval. Compare producer-supplied geometry revisions against this byte comparison before replacing it.

In separate validation checks on the RTX, a zero local shadow budget kept both dock lights and rendered no local faces in either traversal. With one layer and six updates per frame, reuse drew at most 393,216 texels and issued at most 32 caster draws per frame. After two frames both lanterns were resident. The final image matched fully funded linear redraw. The moving lantern test also recovered from an injected allocation failure and matched the reference after the motion stopped. All seven fallback image comparisons had zero channel difference.

## Split storage results

The application already uses clustered Forward+. These paired timings compare linear traversal with block summaries on the split storage layout in `0d168cd`. Both versions read the same bounds, shading records and masks. Every checked pixel matched bit for bit.

Each row reports milliseconds for one mask build and one lighting draw with llvmpipe. Change is the percentage difference between medians. Negative values favor summary traversal.

| Light layout | Linear median | Summary median | Change | Linear p95 | Summary p95 | Pairs faster with summaries |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Empty | 3.00 | 3.31 | +10.2% | 3.06 | 3.38 | 0/24 |
| 64 in grid order | 9.35 | 8.09 | -13.5% | 22.80 | 20.95 | 22/24 |
| 4,503 in grid order | 319.97 | 98.09 | -69.3% | 360.29 | 123.30 | 24/24 |
| 16,384 in grid order | 915.08 | 206.56 | -77.4% | 1,030.84 | 253.46 | 24/24 |
| 16,384 shuffled | 1,091.34 | 778.61 | -28.7% | 1,176.68 | 848.74 | 24/24 |
| 16,384 overlapping | 69.15 | 71.53 | +3.4% | 76.77 | 83.75 | 5/24 |

The full-screen rows shade 1920 × 1080 pixels. The overlapping case uses a 32 × 32 crop. The empty case exits before either traversal runs. A short build overlapped the start of this run, so treat the small workloads with particular caution. Each row used three warm-up pairs and 24 measured pairs. The device is a software Vulkan implementation. The hardware results above supersede this exploratory run.

[Split storage timestamps](../tools/forward_plus/results/llvmpipe-split.csv) · [Output checks](../tools/forward_plus/results/llvmpipe-split.txt) · [Verification report](forward-plus-verification.md)

## Original interleaved buffer results

These measurements used the original interleaved source buffer at commit `c9693f5`. The current branch separates hot bounds and shading records and fixes synchronization for untimed readback. The figures below describe the earlier layout. Compare traversal modes within each run. These separate runs do not isolate the effect of changing the buffer layout.

Times are milliseconds for one mask build and one offscreen lighting draw on a CPU Vulkan implementation. Lower is better. Change compares the two medians.

| Light layout | Current median | Summary median | Change | Current p95 | Summary p95 | Pairs faster with summaries |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| 0 lights | 5.25 | 5.67 | +7.9% | 7.78 | 11.63 | 2/24 |
| 64 lights | 11.28 | 10.44 | −7.4% | 27.66 | 11.37 | 23/24 |
| 4,503 in grid order | 272.56 | 86.75 | −68.2% | 330.37 | 102.32 | 24/24 |
| 16,384 in grid order | 940.28 | 202.25 | −78.5% | 1,032.97 | 241.21 | 24/24 |
| 16,384 shuffled | 1,092.77 | 830.36 | −24.0% | 1,178.18 | 902.85 | 24/24 |
| 16,384 overlapping, 32 × 32 crop | 62.69 | 63.12 | +0.7% | 65.96 | 80.94 | 7/24 |

All distributed cases shade 1920 × 1080 pixels. The overlap case shades only 1,024 central pixels with the full grid, so compare times within that row only. Both variants return early with zero lights. The 0.41 ms difference in that control cannot be attributed to executing summary checks.

Most of the difference comes from shading. At 16,384 ordered lights the median draw fell from 931.66 to 193.25 ms. The two runs of the identical culling shader took 9.70 and 9.05 ms. Timings for each stage and the total are summarized independently.

## Why source order matters

The compute shader already stores a 32-bit summary for every 1,024-light block of each horizontal, vertical and depth mask. A summary bit indicates that some light in a particular 32-light word intersects that slab. The new traversal first intersects the three summaries, then tests only the indicated words. Different lights can set the same summary bit on different axes, so the exact word test remains necessary.

| Scene | Current words per pixel | Summary checks | Detailed words after summary | Candidate lights per pixel |
| --- | ---: | ---: | ---: | ---: |
| 64 lights | 2 | 1 | 0.10 | 0.10 |
| 4,503 lights | 141 | 5 | 3.92 | 7.58 |
| 16,384 in grid order | 512 | 16 | 7.12 | 27.82 |
| Same lights shuffled | 512 | 16 | 270.59 | 27.82 |
| 16,384 overlapping | 512 | 16 | 512 | 16,384 |

These are pixel-weighted averages from the actual culling masks. Adjacent lights sharing a word make it easier to reject the whole word. Shuffling changes which lights share a word while leaving the same number of candidates. In the overlap case the summary adds work and rejects nothing. Both variants use the same mask storage, including 667,392 bytes for 16,384 lights at 1080p.

## Scope and reproducibility

The benchmark uses the [existing compute shader](../src/shaders/forward_plus.comp), the [shared local-light function](../src/shaders/lighting.glsl) and a single offscreen plane. It compares the traversal from `237fecb` with `FORWARD_PLUS_SUMMARY`. The emitters all use the same unshadowed point-light profile. There is no spatial sort cost in these timings. The scene inputs are already ordered or shuffled.

The environment exposed no physical GPU. Mesa 25.0.7 ran Vulkan on llvmpipe with LLVM 19.1.7, an AMD EPYC 9V74 host and a four-CPU quota. The Release build used GCC 14.2 and glslc 2025.2. Each scene used three warm-up pairs followed by 24 measured pairs with alternating order. The first pair checked all output pixels. Timestamps exclude readback. The p95 is the 23rd sorted sample of 24, so individual outliers can move it appreciably.

The experiment does not measure game FPS, shadow maps or the proposed renderer separation. The [historical workshop trace](workshop-rendering-performance.md#reusing-workshop-geometry-and-panel-meshes) also identified CPU scene preparation as a bottleneck. A faster light loop alone cannot establish that the game meets its frame budget.

[Reproduction commands](../tools/forward_plus/README.md) · [Raw timestamps](../tools/forward_plus/results/llvmpipe.csv) · [Output checks](../tools/forward_plus/results/llvmpipe.txt) · [Hardware qualification plan](../openspec/changes/archive/2027-01-02-isolate-forward-plus-renderer/design.md#qualification)
