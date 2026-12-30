# Proposal

## Why

Independent road, rail and bridge meshes can disagree at the very places wheels cross between them. The placement algorithm in `docs/world_generation/road_placement_algorithm.md` gives the simulator one way to decide which paths meet, how they approach a junction and where its surface lies.

## What Changes

- **Completely replace the pavement generation and rendering algorithm.** `docs/world_generation/road_placement_algorithm.md` supersedes every previous pavement-rendering choice, including the current implementation, earlier design documents and discarded experiments. Rework the full path from vector inputs through the final rendered and drivable surface. Retire superseded pavement paths from production once the replacement passes its checks.
- Request and use the highest available native road and railway network level of detail (LOD) only where the corresponding high-detail terrain elevation has already loaded. Keep coarser coverage elsewhere and upgrade each area as its terrain becomes ready.
- Build smooth road and rail curves from the source vectors and the terrain geometry already produced by the simulator. The terrain system alone owns elevation interpolation and subdivision. Read its ground heights, normals and triangles for placement, cross-slope correction and full-width clearance.
- Resolve tagged spans, water crossings, partial water approaches and pronounced valleys before testing oriented volumes. Let physical intersections distinguish shared lanes, crossings, elevated junctions and rail turnouts.
- **No rejection rules at any generation stage.** Record every physical intersection of the extruded rectangles. Their height is the only allowance for elevation differences. Preserve curves, short shared intervals and contacts through fitting, both outline unions, height assignment, triangulation and publication. Resolve numerical discrepancies and missing edge references locally without losing geometry or changing connectivity.
- Resolve height and orientation along the curves first. Union connected footprints by level. Round by configurable outward growth across outline samples, then perform a second Boolean union within each existing connection. This can close an internal gap but must never connect previously unconnected segments. Carry the continuous surface through ramps and bridge decks.
- Use one forward pass per stage and balanced triangulation. Avoid iterative refinement and repeated height relaxation. Only corner growth may use a few predetermined steps. Keep the sharp and final merged boundaries available for comparison.
- Separate each placement step in code. Give each step a stable, independently testable result that later steps can read without modifying it. When a calculation or parameter changes, rerun that step and only the work that depends on it.
- Expose the placement algorithm’s configurable parameters in F8. Let the player tune them in place and see the updated geometry from the same camera, with clear feedback while work is pending.
- Run all production and inspection placement calculations on background workers. Reuse compatible inputs, intermediate calculations and completed geometry across requests. Keep rendering and simulation responsive during generation, cache misses and eviction.
- Place lane markings, rails, sleepers, supports and safety railings on the resolved geometry. Use the same result for vehicle contact and derive the routing graph from the same connections.
- Paint roads and railways as 2D ground textures only where their corresponding 3D geometry is unavailable. Switch each section from paint to geometry in the same frame, independently for roads and railways, at every display LOD.
- Add four selectable in-world debug views. Show the tested road and railway volumes with detected intersections, the sharp unified outlines, the rounded unified outlines and the triangulated fill. Let the player compare these stages from the same camera position.

## Capabilities

### New Capabilities

- `transport-curves` covers source geometry, terrain clearance, bank limits and continuous bridge profiles.
- `route-intersections` covers three-dimensional contact, inspection of the tested volumes and hits, shared approaches, rail priority, turnouts and routing connectivity.
- `road-and-rail-surfaces` covers planar outlines, surface elevation, physical detail, wheel support and inspection of both outline stages and the triangulated fill.
- `route-streaming` covers stage contracts, selective recalculation, live F8 controls, local generation, consistent publication and transitions between map textures and geometry.

### Modified Capabilities

None. No existing OpenSpec capability specifies pavement rendering. The existing engine runtime and fullscreen requirements continue to apply.

## Impact

The change spans map decoding, read-only access to existing terrain geometry, scene generation, road and rail contact, traffic data, Vulkan scenery and terrain painting. It requires geometry and live driving tests. Polygon union, triangulation and the surface solve need bounded CPU and memory use on the terrain worker. The proposal leaves the predictive engines and workshop rendering optimisations intact.
