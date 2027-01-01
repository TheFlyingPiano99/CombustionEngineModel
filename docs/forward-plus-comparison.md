# Forward+ lighting performance comparison

## Split storage results

The application already uses clustered Forward+. These paired timings compare the default linear traversal with the optional block summaries on the split storage layout in `0d168cd`. Both versions read the same bounds, shading records and masks. Every checked pixel matched bit for bit.

Each row reports milliseconds for one mask build and one lighting draw with llvmpipe. Change is the percentage difference between medians. Negative values favor summary traversal.

| Light layout | Linear median | Summary median | Change | Linear p95 | Summary p95 | Pairs faster with summaries |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Empty | 3.00 | 3.31 | +10.2% | 3.06 | 3.38 | 0/24 |
| 64 in grid order | 9.35 | 8.09 | -13.5% | 22.80 | 20.95 | 22/24 |
| 4,503 in grid order | 319.97 | 98.09 | -69.3% | 360.29 | 123.30 | 24/24 |
| 16,384 in grid order | 915.08 | 206.56 | -77.4% | 1,030.84 | 253.46 | 24/24 |
| 16,384 shuffled | 1,091.34 | 778.61 | -28.7% | 1,176.68 | 848.74 | 24/24 |
| 16,384 overlapping | 69.15 | 71.53 | +3.4% | 76.77 | 83.75 | 5/24 |

The full-screen rows shade 1920 × 1080 pixels. The overlapping case uses a 32 × 32 crop. The empty case exits before either traversal runs. A short build overlapped the start of this run, so treat the small workloads with particular caution. Each row used three warm-up pairs and 24 measured pairs. The device is a software Vulkan implementation. Keep the linear default until integrated and discrete GPU qualification is complete.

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

[Reproduction commands](../tools/forward_plus/README.md) · [Raw timestamps](../tools/forward_plus/results/llvmpipe.csv) · [Output checks](../tools/forward_plus/results/llvmpipe.txt) · [Hardware qualification plan](../openspec/changes/isolate-forward-plus-renderer/design.md#qualification)
