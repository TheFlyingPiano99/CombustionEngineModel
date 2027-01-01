# Proposal

## Why

During a delivery, repeated scenery selection competes with the 16.67 ms frame budget at 60 FPS. A change to one model can move every following instance in the upload. The route queue also spends time on tiles behind the driver while visible tiles at similar ranges wait.

## What Changes

- Give buildings and vegetation independent persistent workers. Share road dispatch logic with map objects, grass blocks, signs and crossing furniture.
- Keep the first 100 m in exact distance order. In each subsequent 100 m band prefer tiles intersecting the camera cone, then use distance. Refresh waiting work when the driver turns.
- Halve each side of the road and railway curve work tiles. Each atlas tile has four independently scheduled children, with continuous alignments across their boundaries.
- Reuse stable detail decisions and upload only changed blocks within reserved model slices. Preserve placement, population ranges, caster selection and collision data.
- Limit the far colour pass to terrain, its mapped water and billboards. Keep existing cloud shadows on them. Reserve 3D objects, geometry shadows and canopy self-shadowing for the near colour pass.
- Use road and rail paint wherever the far pass omits route geometry, even inside the normal upload disk.

## Capabilities

### New Capabilities

- `scenery-streaming` covers independent scenery workers, coherent publication, incremental selection and upload, and which objects and shadows appear in each depth range.

### Modified Capabilities

- `route-streaming` replaces strict nearest-first dispatch beyond the immediate area with bounded visibility preference for preparation and upload. It also defines the smaller curve grid, its F8 status and far terrain paint.

## Impact

The separate [cloud shadow optimisation](../2027-01-01-optimize-cloud-shadows/proposal.md) covers sampling cost and quality for the surfaces selected here.

The route scheduler, scene and terrain workers, Vulkan instance packing and route uploads change together. Tests cover claim order, turning, cancellation, placement and incremental updates. Release measurements compare frame times and scenery CPU cost on the same road benchmark. Persisted routes, saves and graphics settings keep their existing formats.
