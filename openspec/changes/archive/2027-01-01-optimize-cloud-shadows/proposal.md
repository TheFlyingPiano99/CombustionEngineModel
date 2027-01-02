# Proposal

## Why

With 1% low cloud cover, the far pass spent an extra 1.94 ms per frame on the road benchmark. A distant hillside under a low cloud layer could still need eight shadow samples per fragment, competing with the 16.67 ms frame budget at 60 FPS.

## What Changes

- Reduce cloud shadow sampling progressively with camera distance while keeping cloud shadows visible on terrain and billboards.
- Preserve nearby shadow detail and visible cloud rendering. Retain more samples for shallow light angles where the rays travel farther through a cloud layer.
- Reuse the existing cloud grid and GPU passes. Compare clear and cloudy frames under matched conditions and check for visible changes during camera movement.

## Capabilities

### New Capabilities

- `cloud-shadows` defines how the renderer samples cloud transmission for surfaces at different ranges and light angles.

### Modified Capabilities

None.

## Impact

The implementation uses the shared shader in `src/shaders/lighting.glsl` and the sky path in `src/shaders/motion_blur.frag`. The related `prioritize-visible-scenery` change determines which surfaces receive cloud shadows. This change leaves scene selection, graphics settings, buffer sizes and weather data unchanged. The performance report in `docs/workshop-rendering-performance.md` records the measurements.
