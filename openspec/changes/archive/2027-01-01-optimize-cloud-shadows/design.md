# Design

## Context

The visible sky and surface shadows use the same wind-driven density field. The renderer caches transmission on a 128 × 128 grid with 8 m spacing. Outside the grid, at grazing angles or at unsuitable elevations, it integrates each shadow ray directly. The original sampling budget depended on the distance along the ray to the cloud layer.

## Goals / Non-Goals

Reduce the cost of shadow rays on distant scenery while preserving the visible sky, nearby detail and existing grid. The `prioritize-visible-scenery` change owns depth pass eligibility and billboard selection. Weather, sun and local shadow maps, and the camera split remain outside this change.

## Decisions

### Reuse the existing sample transitions

In `src/shaders/lighting.glsl`, use the larger of the original path midpoint distance and a distance derived from the receiver. For receiver distance `d` in metres and the active light's vertical direction component `z`, the latter is `min(8 * d, max(11000, 50000 * (z - 0.08)))`. Compute it once per shadow ray. Sky rays in `src/shaders/motion_blur.frag` pass zero.

The original integration progressively merges adjacent samples and weights them by the length they represent. The distance term lets the same transitions work for a nearby cloud layer over a distant surface.

| Transition | Receiver distance | Effect of light angle |
| --- | --- | --- |
| Eight to four samples | 625–1,375 m | Available at all angles |
| Four to two samples | 1,875–3,250 m | Starts above z = 0.38, fully available at z = 0.60 |

The original path distance can still reduce the budget earlier. Keep the middle noise frequency tied to the cloud layer distance so the broad shadow shapes follow the sky. A fixed two-sample budget made shallow-angle shadows too bright in testing. Adding more grids would increase memory and dispatch work.

### Compare incremental GPU cost

Use matched clear and 1% low-cloud blocks within each warmed drive. Subtract the clear mean from the cloudy mean, then compare the difference across builds. Both runs used 728 frames per condition at 1920 × 1080 on the RTX 3050 Ti Laptop GPU. See [the benchmark and quality checks](../../../../docs/workshop-rendering-performance.md#cloud-shadow-sampling-by-distance).

| Added GPU time with 1% low cloud | Original sampling | Distance-based sampling |
| --- | ---: | ---: |
| Far pass | 1.942 ms | 0.774 ms |
| All six GPU intervals | 2.961 ms | 1.802 ms |

The separate warmed Release drive averaged 76.26 FPS. Its 95th percentile frame took 21.78 ms, so the results leave a sustained 60 FPS floor unproven.

## Risks / Trade-offs

- **Distant shadow edges can shift.** A temporary Vulkan test sampled 16,384 points per condition on two GPUs. Near rays matched the reference. Beyond 3,250 m the largest change in mean transmission was 1.31 percentage points. The largest mean absolute difference across individual points was 5.43 percentage points. The [moving camera check](../../../../docs/workshop-rendering-performance.md#moving-camera-cloud-shadow-check) found no broad flash or shadow gap at either sun angle. Small local brightness changes near the river at low sun varied between passes.
- **Streaming and weather affect timing.** Report the frame window, cloud coverage and district publications. Separate cold pipeline compilation from warmed rendering.
