# Design

## Context

The road and rail pipeline already separates claims, preparation and GPU publication. Source paint occupies zoom 13 atlas pages. Camera motion can change the priority of pending work without changing the map inputs. Scenery uses a separate host-visible instance buffer and must be coherent with its terrain and shadow selection.

## Goals / Non-Goals

Keep the nearest area ready and reduce work on the presentation thread. Allow camera turns to influence the next claim. Preserve source zoom, atlas format, elevation sampling, geometry preload radii and simulation contact order. This change does not add occlusion queries or alter player detail settings.

## Decisions

### Share priority calculations and isolate execution

Use the route scheduler with separate pending sets and cancellation tokens. Each scene lazily owns one building thread and one vegetation thread. The background terrain snapshot owns its own pair so a long placement job cannot hold up foreground selection. The caller handles signs, crossings and moving objects while those lanes run. Snapshot work reads immutable inputs. Only the current epoch can publish. Jobs that borrow live arrays finish before return, including exceptional exits. Sharing one pool across snapshots would let a long woodland job delay a visible frame.

### Protect the nearest band

Rank by the 100 m band of the nearest footprint edge, visibility outside band zero, squared distance, then existing tie rules. A global visible-first queue could defer a tile under a reversing truck. Exact distance alone rarely produces ties. The band size matches one geometry tile and bounds how far visibility can move a candidate forward. Keep an atomic snapshot under the focus mutex of position, direction, cone and projected scale. Convert north to decreasing Mercator Y. A bounding circle conservatively includes tile edges. A turn invalidates the waiting scores. Claimed work keeps its owner. The cone estimates horizontal visibility and ignores occlusion.

### Split curve work without dividing a fitted path

A curve job covers two elevation tiles per side. Group source ways by child and share each full alignment fit across children. Splitting the spline itself would change tangents at seams. Assign each paint interval to the child containing its midpoint, retaining the full phase history and every affected bin. The last child merges the four ordered streams by way and sample, rebases indices, restores layer metadata and resolves crossings across the entire page. The parent stays compatible with existing textures and coverage cuts. F8 projects the child centres. The 200 m and 100 m downstream grids are unchanged.

### Keep updates incremental

Merge placement in source order. Store detail choices in runs of 64. Movement plus the largest threshold change bounds each distance change. Re-evaluate when the bound reaches the smallest clearance in a run. Recheck frustum eligibility and fades, retain off-screen shadow casters and invalidate support caches when terrain moves. Reuse the forest when only buildings change. Carry detail decisions across a skyline delivery only for byte-identical patches on the same terrain. Track building and vegetation revisions separately so moving vehicle cards and gates can update without repacking either static layer. A changed light, depth split, camera turn outside the guard or slice overflow forces a full repack.

Reserve a slice per model including tree crown data. Compare 128-instance blocks to a CPU mirror and copy changed blocks to disjoint regions of one coherent Vulkan mapping. Join before unmapping. Rebuild all slices on overflow. A contiguous stream with no spare space would move unrelated draws when one count changed.

### Draw terrain and billboards in the far pass

Bound mesh transitions by the active camera split with room for object extent and camera motion. Select cards before the split, including on fixed-point depth buffers with a shorter near range. Submit only billboard batches and terrain with its mapped water in the far colour pass. Clip cards crossing the split in both frusta. Skip solid objects, individual canopy blades, glass, particle geometry and route mesh draws there. Render road and railway curves on terrain and ignore near mesh coverage for those fragments. Leave upload, contact and separate caster passes independent of the colour draw filter.

Use the existing reversed depth boundary to bypass cascade, local shadow and canopy depth lookups in the far pass. Terrain and cards share a single 128 × 128 cloud grid. No additional grid, texture fetch or shadow pass is needed.

The [cloud shadow design](../2027-01-01-optimize-cloud-shadows/design.md) describes how distance and light angle affect sampling independently of the depth split.

## Risks / Trade-offs

- A short depth range can cut through a loaded route or a detailed object. Exercise the fixed and floating depth splits and ensure the distant representation remains visible. Compare clear and cloudy frames separately because cloud cover changes GPU cost.

- Smaller jobs add dispatch and merge overhead. Compare split output with an unpartitioned reference, including bins, phases and overpasses. Measure driving separately from cold curve preparation.
- Worker snapshots and CPU mirrors consume memory. Keep the two worker lanes lazy, release temporary child data after assembly and use a single live GPU instance buffer.
- Adaptive ranges and 2 m view reuse can mask boundary bugs. Test steps beyond the guard in both mesh and card regions. Check changes of quality, camera direction, terrain support and asset eviction.
- A mean above 60 FPS can hide stalls. Report the 95th percentile frame time and identify the benchmark window and injected stall separately.

## Migration Plan

Rebuild the application and dependent tests together. No persistent data migration is needed. Roll back the scheduling, packing and draw-offset changes together to retain matching buffer layouts.
