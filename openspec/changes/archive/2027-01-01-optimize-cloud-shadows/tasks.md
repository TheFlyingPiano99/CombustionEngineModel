# Tasks

## 1. Reduce cloud shadow sampling

- [x] 1.1 Apply receiver distance only to shadow rays in `lighting.glsl`. Verify that the visible sky passes zero for the distance term and that the Release shaders compile.
- [x] 1.2 Limit merging at shallow angles. Compare near and distant transmission with the original sampling at light direction Z values of 0.14, 0.38 and 0.90 on the Radeon 660M and RTX 3050 Ti Laptop GPU. Record the results in `docs/workshop-rendering-performance.md`.
- [x] 1.3 Reuse the single 128 × 128 grid. Confirm that clear weather skips cloud integration, the buffer allocation and dispatch layout remain unchanged and the Release `forward_plus` test passes.

## 2. Verify performance and appearance

- [x] 2.1 Compare the cloudy-minus-clear GPU timings before and after the change. Verify a lower incremental far-pass cost with matched 1% low-cloud blocks and document the separate warmed Release drive.
- [x] 2.2 Move the camera across both sampling transitions and the depth split under broken clouds at low and high light angles. Check the final image for sudden brightness changes, flicker or lost shadows on terrain and billboards. Record the outcome in the performance report.
