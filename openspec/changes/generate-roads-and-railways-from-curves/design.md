# Design

## Context

`docs/world_generation/road_placement_algorithm.md` governs the complete pavement rework. Its sequence and the four capability specifications supersede previous pavement choices. The document repeats step numbers, so references below use stage names.

The restored renderer builds bridge panels in `bridges.inl`, cuts road ways around decks in `roads.inl` and fits crossing rails to road height in `railways.inl`. Traffic builds sampled links separately. The terrain shader uses distance to a road patch as a proxy for coverage. Tests in `tests/engine_scene_tests.cpp` even expect some nearby ends to snap. These are migration points. Their results cannot serve as reference answers for the new geometry.

## Goals / Non-Goals

**Goals**

- Establish the contacts and the complete approaches on curves before constructing any finished pavement. Make every stage inspectable on a small reproducible map extract.
- Keep one physical representation for drawing, driving and fitting details. Give routing only the information it needs.
- Scale work with the local area that changed. Keep the terrain worker, rendering optimisations and foreground scheduling intact.

**Non-goals**

- No general longitudinal grade limiter, proximity snapping of roads, terrain reshaping to fit roads, mandatory sidewalks, new train simulation or change to engine physics.
- No compatibility requirement for the old pavement tessellation, generator switches, materials layout or bridge top meshes. Existing unrelated systems retain their interfaces where practical.

## Decisions

### Placement stages and their outputs

Use the stage names below to disambiguate repeated step numbers in the [placement algorithm](../../../docs/world_generation/road_placement_algorithm.md). Give each operation a named function or module with typed read-only inputs, its own parameters and an independently testable result. The worker schedules these operations. It never embeds a second implementation for F8. A stage may use private mutable scratch space. Once complete, its result belongs to that input revision and remains immutable. Share unchanged storage across results.

| Step | Operation | Result available to later steps |
| --- | --- | --- |
| 1–2 | Read the terrain system’s published mesh | Ground triangles, normals, coverage and elevation revision |
| 3 | Decode eligible vectors and water | Ordered ways with source IDs, attributes and coverage, plus water boundaries |
| 4 | Fit centreline and sample ground | Stations, tangents and original perpendicular frames before bank limits |
| 5 | Limit cross-slope | Banked frames and full-width ribbons by mode |
| 6 | Measure clipping | Penetration intervals, witnesses and minimum vertical lifts |
| 7 | Apply and ease lifts | Cleared curves with updated frames |
| 8 | Identify spans, then fit their profiles | Span evidence and common deck constraints, then elevated curves with approach and structural roles |
| 9 | Extrude rectangles | Exact oriented sections to test |
| 10 | Detect intersections | Original hit records with both stations and closest points |
| 11 | Group hits | Shared intervals, isolated contacts and local folds referencing those records |
| 12 | Resolve normals | Shared plane directions and fixed rail frames |
| 13 | Reconcile elevations | Height and grade constraints on each traversal |
| 14, railway points | Resolve turnouts | Through-track references and branch endpoint and tangent constraints |
| 14, transitions | Fit approaches | Resolved curves, frames and events with original contact identities |
| 14, traffic | Build directed connectivity | Permitted links, curve references and lengths |
| 15 | Union eligible footprints | Sharp loops, holes, levels and contributors |
| 16 | Grow corners | Outward additions relative to the sharp loops |
| 16a | Merge growth by existing connection and level | Final planar loops, holes and contributors |
| 17, heights | Assign boundary elevations | Contours with elevations and fixed constraints |
| 17a | Triangulate, solve and check clearance | Constrained topology, then solved vertices, normals and verified faces |
| 18, details | Fit markings and track | Decals, rail heads, web and sleeper geometry |
| 17, supports | Construct foundations and bridge members | Exposed sides, girders and piers |
| 18, railings | Apply clearance and opening rules | Guard runs on eligible exposed edges |

Keep the outputs of the constraint steps distinct even when one direct solve applies them together. A later correction produces a new result and leaves its inputs intact. Original detections, the sharp union and the final planar loops remain valid after fitting, growth and height assignment respectively. Validate the guarantees of each step at its boundary. Checks preserve the no-rejection and single-pass rules.

Use a dependency graph per local area. Key each result by the revisions of the inputs it actually reads, its effective parameters and its calculation version. Include relevant neighbouring spans and junctions. Keep request order separate from those keys. A new request number alone invalidates no calculation. Retain the active area's intermediate results while tuning within the existing memory budget. Defer work under pressure and report it in F8.

Resume at the first changed operation on each affected branch. For example, a lift distance edit reuses clipping measurements. A corner edit consumes the retained sharp union. Traffic branches from resolved curves and events, so the traffic graph survives any outline-only change. Build drawing and wheel support from the same solved faces. Reuse unchanged coverage and graph references when assembling the next complete publication. Record per-stage build and reuse counts and result identities so tests can prove which work ran.

### 1. Start with existing terrain geometry and source vectors

Use the terrain stream’s actual loaded high-detail elevation coverage as the prerequisite for requesting and using the highest network LOD. Check each local area, including border regions, against the terrain tiles available to that scene revision. A planned tile, a camera distance threshold or a filled-in coarse terrain mesh cannot establish readiness. Match geographic coverage and the terrain system’s fine-detail classification because elevation and vector providers can use different numeric zoom scales.

The current general map window supplies routes while the finer detail-only decoder in `src/world/map_tile.hpp` selects buildings and aeroways. In eligible areas use provider and layer metadata to select the finest native transportation vectors independently for roads and railways. Enlarged parent data adds no native detail. Outside eligible areas keep coarser route coverage or map textures. Never raise terrain demand to unlock network detail.

Track terrain coverage and revision alongside network type, source revision, native zoom and spatial coverage. Apply the same eligibility check to cache reads, generation and publication. Re-evaluate on elevation arrival or eviction even when the camera is stationary. A vector tile spanning several terrain tiles can supply fine geometry only within the eligible footprint. Defer junctions that need missing ground data. Discard stale work and switch to compatible coverage together with terrain changes.

Within eligible areas, choose the finest valid cached coverage per network when offline. Respect valid empty coverage so removed features cannot reappear from a parent tile. At mixed zoom boundaries, clip parent contributions to uncovered areas and preserve continuations exactly once. When finer coverage becomes eligible, invalidate affected intervals and dependent junctions, including mixed road and rail contacts, and apply the existing publication rules.

Decode the original transportation vectors alongside water polygons in `src/world/map_tile.hpp` before reducing them to texture strokes or bridge cuts. Retain source identity where available, ordered geometry, type, width, bridge and vertical ordering hints, direction and traffic rules. Deduplicate provider margins using matching source intervals and tile cuts. A nearest-end search can join parallel streets, so only reconstruct demonstrable continuations. Keep input keys stable across load order.

Use local metric coordinates with double precision for geometric operations. The terrain system already performs subdivision, interpolation and stitching. The terrain interpolation step in the placement document is satisfied by consuming this existing geometry. Take a read-only view of the terrain revision being built together with the routes. Keep all terrain generation in the terrain system.

Follow the existing triangle traversal in `EngineScene::gradeRoads` in `roads.inl`. Use the terrain vertices, `nativeVertices()` and `terrainIndices()`, including the stitch triangles and the non-indexed terrain layout when applicable. Read ground heights and normals from the corresponding solid surface. Use `solidHeightAt` where it matches that surface and the actual supporting triangle at seams. Water levels remain a separate bridge input. If required geometry is unavailable, defer the affected placement under the existing streaming rules.

**No rejection rules at any stage.** Preserve every input route and every physical contact through generation, drawing, support and routing. Numerical predicates, attribution, sampling and diagnostics must never decide whether geometry survives. Resolve discrepancies locally without changing which routes meet, losing holes or mixing levels.

Set physical sampling distances before constructing the geometry. Use one forward pass per stage and validate the result independently. Do not iterate placement, mesh subdivision or elevation smoothing to convergence. Only corner growth may use a few fixed steps. Leave terrain subdivision and the elevation raster entirely to the terrain system.

Fit smooth piecewise curves with fixed mapped endpoints, bounded lateral departure and adaptive sampling through bends. Store distance along the curve, position, unit tangent, up, half-width, source interval and role. Project the terrain normal onto the plane perpendicular to the tangent, normalize and transport the previous frame through degeneracies. Clamp signed bank about the tangent using separate mode settings. Measure width in that frame. A tilted ribbon has a smaller projected width than its physical width.

### 2. Solve terrain clearance and bridges on intact curves

Intersect each ribbon facet with the underlying terrain triangles in plan. For two linear facets, the maximum penetration occurs at a vertex of the clipped overlap. Record that vertical deficit and its affected interval. Refine the curve there and extend the lift each way by arc length with weight `1 - 3t² + 2t³` for normalized distances from zero to one, zero beyond. Combine simultaneous clearance bounds by maximum to avoid stacking corrections. Rebuild frames and verify the full width after changes. Centreline checks alone miss narrow ridges.

Combine tagged spans, vertical ordering, wet intervals and pronounced valley candidates in distance order. Resolve each physical span once, including fragments ending over water. Group adjoining elevated branches by actual source continuity and compatible crossing evidence. A shoreline tie is local to the same structure. Its common height must satisfy every incident clearance, including girder depth. Independent per-way rises can overshoot at a fork. Keep distinct stacked structures separate.

Measure a span across joined map fragments. Use a short arch with reduced rise or a level middle with tangent-matched S approaches. Fit both ends to ground height and grade with smooth endpoint derivatives. Extend the approach along the original curve when needed. Test the underside against water or the lower route and check ramp edges against terrain. Use a level crossing of a qualifying valley, retaining the terrain below. Mark span, arch and approach intervals for later structural detail.

Configure minimum horizontal approach lengths for short and long bridges and the maximum longitudinal slope of bridge approaches. Measure absolute rise over horizontal distance along the curve. Size each approach independently after reconciling deck heights, allowing for the ground grade and the peak derivative of the S-curve. On flat ground a cubic smoothstep requires a run of at least 1.5 times the rise divided by the slope limit. Apply the same rule to adjoining approach ways. Preserve the deck height and connections when the available run is constrained. This setting does not change ordinary terrain-following grades.

Treat widths, clearance profiles, short-span classification and valley thresholds as explicit simulation settings. The document gives no universal regulatory table. Seed fixtures from the repository's existing mode widths and bank limits, 40 m short-span split and 10 m wide-water clearance example. These are provisional test inputs, with the selected values recorded for each fixture. Test both sides of each cutoff. Do not copy the existing rise equation as an acceptance rule.

### 3. Record local contacts before changing approaches

Keep every confirmed hit in the tested snapshot. A ribbon can fold over its inside edge as it bends forward. Treat that fold as a single traversal if the intervening arc is within the combined half-widths and every centreline segment and tangent advances along the chord of that part of the bend. Check the shorter arc across the seam of a closed curve. A loop that turns back and crosses itself still has two traversals. Equal endpoint directions alone cannot establish continuity.

Show local folds as hollow orange diamonds in F8. Keep their footprint in the surface union. A fold creates no extra approach constraint or traffic connection and may disappear when fitting changes the sampling. Continue checking contact identity and extent for real junctions.

Sweep rectangles centred on the lifted curves, initially 2 m total height. Use spatial bins for candidate pairs and a narrow test of locally subdivided swept solids. Include every tag and nonadjacent pairs on one curve. Ignore the shared face of neighbouring sections. Store both curve distances, contact extent and the original frame pair. Keep these records separate from later mesh diagnostics.

The physical width comes from the ribbon. The rectangle height supplies the only allowance for elevation differences. Broad-phase rejection requires proof of separation. Record every actual hit. No minimum overlap length, area, width ratio, sample count, angular cutoff, lateral tolerance, endpoint distance or tag may discard one. Numerical safeguards for degenerate calculations must not act as spatial filters.

Group the recorded pairs on both traversals. Keep the entire common interval of consecutive side-by-side sections, however short and in either travel direction. An isolated crossing can span many section pairs. Keep its original hits too. Validate at multiple sample spacings. Compare the same source intervals before and after fitting without demanding identical group counts, classifications or lengths. A changed extent cannot cancel the surrounding surface. Preserve the original records for inspection. Keep connectivity local to the original contacts so a subsequent fit or outline merge cannot connect an unrelated crossing.

At an isolated contact, normalize the sum of the original unit normals, with one vote per participating traversal. For road and rail, hold the railway frame and height fixed. For a common lane plane with normal n through point A, raise a lower point B vertically by `dot(n, A - B) / n.z`. Solve all incident constraints together before spreading corrections. At a railway turnout, move only the terminating branch end onto the through track and align its tangent in travel direction.

Fit height derivatives on the original horizontal curve so that the tangent lies in the shared plane. For a horizontal unit direction d the required grade is `-dot(n.xy, d) / n.z`. This preserves a common normal where separately projecting it onto old tangents would break agreement. Blend back to the untouched curve with compact support, initially 5 m on either side, outside a shared run only. Reconcile overlapping transition windows together. Recheck clearance, orthogonality and contact consistency after refitting. Resolve competing constraints at shared sites in the same pass, retaining every participating curve and contact.

Derive graph nodes and directed segment lengths from the resolved events. Keep source references to sample pose separately. A crossing of modes permits physical interaction without a route transfer. Shared pavement preserves individual lane directions and turn rules. Replace proximity-based routing links where they contradict recorded connectivity.

### 4. Build the planar outline before any pavement triangles

Partition at contacts, common runs and stable approach cross-sections. Maintain local level identity and explicit permitted overlaps for each piece. Project the resolved full-width ribbons into plan and perform a robust polygon union only among eligible pieces. Within an authorized overlap, ignore remaining vertical differences. Carry the contributing edge intervals alongside the resulting boundary, including holes. Use a local arrangement at stacked locations so a third connecting branch cannot authorize an unrelated crossing.

Treat each Boolean boundary as geometry in its own right. An exact source match is optional. Recover missing edge references by projection onto the contributing ribbons of the same connected part and level. Use that same part for height assignment if the local blending weights vanish. Search radii and grid precision must never act as acceptance thresholds. Carry both boundaries through inspection and the final one through triangulation.

Keep the sharp union as a testable intermediate. Use configurable growth or curvature reduction over physical distances along the outline. Move or replace every affected vertex, including intermediate samples. Limit additions to the locally authorized region. The [placement algorithm](../../../docs/world_generation/road_placement_algorithm.md) lists candidate methods. No particular method or radius is required.

Perform a second Boolean union after rounding, independently for each already connected part at its own level. Preserve the local contact partition even if the routes connect elsewhere. Rebuild outer loops and surviving holes. Growth may consume internal gaps, but must never touch a previously disconnected segment, obstruct an unrelated opening or add a routing edge. Verify that subtracting the final surface from the sharp one leaves nothing. Check connectivity separately from the number of holes.

### 5. Set boundary heights, then span the interior

At each boundary sample, project to the contributing resolved ribbon edges at that level. Interpolate edge height by station, weighting the nearest relevant edge of each local traversal with a compact smooth falloff in plan, initially 5 m. Normalize weights and respect fixed approach and rail data. Carry provenance through grown corners, subdividing the return if needed to keep valid contributors. Fix matching heights at holes and shared cross-sections. Averaging all nearby mesh vertices would bias the answer toward denser inputs.

Distribute interior sites evenly by physical distance. Constrain the final perimeter, surviving holes, shared seams, rail lines and approach cross-sections. Maintain height and bank through the approaches and retain intermediate heights on long climbs. Dense outline samples must not propagate into the interior. Construct the triangulation once without successive refinement passes. Interpolate the prescribed heights as a discrete membrane by direct calculation, without iterative relaxation.

Check the outline against terrain before building the interior. Apply any required curve correction together and verify the resulting boundary. Combine interior clearance constraints from actual overlaps in one pass and verify every face against the original terrain. Preserve fixed heights and shared normals. Require planar reproduction, bounded residual, valid winding, coverage, surviving holes and matching join heights. Report the affected location and correct discrepancies at their source without dropping the surface.

### 6. Derive details, rendering and contact from one surface

Use the final triangles and their spatial index for pavement rendering and wheel heights. Select the physically reachable level using vehicle position and contact history. Preserve paint per source lane as surface attributes. Fit sleepers, rails, turnout geometry and crossings to the solved formation with the running face fixed at crossings. Keep gauge and rail-head offsets explicit. Carry the same top surface onto bridges. Generate girders, piers, foundations and railing runs from structural roles and exposed perimeter segments. Split railings at the 0.5 m ground-clearance threshold and stop them across openings. Exclude lower transport and navigation envelopes from support placement.

Build immutable, versioned local results on background workers. Include a neighbourhood beyond each output boundary sufficient for curve fitting, contacts and transitions. Follow bridge spans to their known ends or defer the affected span. Pin matching boundary samples across adjacent builds. Publish GPU buffers, per-mode texture coverage, contact data and traffic references together after upload. Preserve valid support through vehicle crossings. Discard stale generations. A radius alone cannot represent a missing street next to a loaded railway.

Keep decoding, terrain queries, geometry construction, triangulation, support indexing and graph preparation off the rendering and simulation threads. Foreground work consists of submitting input handles, polling completed work without waiting, bounded uploads and switching compatible results. Use the existing terrain worker or a bounded background queue with cancellation at stage boundaries. Coalesce identical requests in flight. Moving the camera within valid coverage, toggling inspection or selecting another debug stage must reuse the same computation.

Cache immutable vector inputs, prepared curves and completed local results by their dependencies. Track source and terrain revisions, local frame, coverage and neighbour inputs, and the settings used by each stage. Reuse unaffected work across requests. Invalidate downstream results only where dependencies changed, including connected bridge approaches. Never serve stale ground, contacts or geometry from a cache hit. Charge retained, in-flight and upload bytes against the existing budgets, evict unused entries first and preserve pinned live results. Record cache hits, misses, cancellations, build counts and retained bytes for regression checks.

Treat 2D road and rail paint as a fallback for sections without published 3D coverage. Track the source way and covered intervals for each mode, including elevated spans. Suppress the matching ground stroke before compositing route textures so a bridge cannot erase an independent route underneath. Pending geometry leaves the existing representation in place. Change coverage and draw data in the same frame on publication or eviction. A change in camera distance or display LOD alone cannot re-enable paint under a loaded mesh. Pavement markings on the 3D surface remain visible.

### 7. Inspect geometry at the stage that produced it

Use F8 during play or free camera to cycle through Normal → Tested volumes → Sharp outlines → Rounded outlines → Triangulated fill → Normal. Start in Normal. Show the stage name and relevant legend. Preserve camera controls and pose on each switch. Suppress the finished route surfaces, corresponding map paint and decorative details in the inspection area so they cannot conceal the selected geometry. Keep terrain for context and draw occluded diagnostic lines faintly so the lower edges remain legible.

| View | Data captured | Display |
| --- | --- | --- |
| Tested volumes | Exact full-width, bank-corrected and elevated volumes and hit records immediately after the narrow intersection test, before grouping, shared normals, height reconciliation or turnout edits | Draw each rectangular section and its longitudinal edges. Use cyan for roads, violet for railways and orange diamonds at detected contacts. Highlight both participating intervals in orange while retaining the base colours. Show the configured height. |
| Sharp outlines | Output loops of the planar union immediately before corner rounding | Trace the complete outer and inner contours, with no seams between joined strips. |
| Rounded outlines | Final loops after growth and the second Boolean union, before assigning heights | Compare with the sharp view at the same camera pose. Check surviving holes, closed internal gaps and the separation between disconnected routes. |
| Triangulated fill | Final constrained surface vertices and indices after elevation and clearance checks, before markings, sleepers, rails, foundations or structural details | Shade face interiors lightly and draw every triangle edge, including interior diagonals, in contrast. Leave holes empty. |

The outlines are planar at capture time. Give both views the same display-only elevation reference per local level, sampled from the resolved ribbons, so a bridge and its underpass stay distinguishable. Preserve the exact plan coordinates. Show both closest positions for a contact when distinct, linking the pair visually. Draw markers only from confirmed hits. Never derive them from projected outlines, joined graph nodes or the final mesh.

Keep immutable diagnostic data for the inspected area keyed to the published source revision. Capture the original tested sections before any in-place edits. If a capture was not retained, request it on the worker from matching inputs and report pending or unavailable data until it matches. Switching views must never change solver settings or feed display geometry back into physics. Reuse the published fill buffers where possible and bound extra memory and uploads. Retire debug-only storage after use and skip diagnostic draws in normal play.

### 8. Tune placement in F8

Provide an in-program parameter panel in all four inspection views. Group controls by the owning operation in the [route streaming specification](specs/route-streaming/spec.md). Use one typed settings snapshot for both inspection and normal generation. Initialize the panel from the effective settings, including any startup overrides. Convert percentages to absolute rise/run and total collider height to half-height once at the input boundary. Give terrain lift, intersection transitions, corner growth and boundary blending separate fields even when their defaults coincide. In particular, split the shared `reach` passed through `buildPrepared` and remove its implicit coupling to corner growth.

Send each valid edit to the background worker and coalesce rapid edits. Show the requested values separately from the values behind the visible geometry until publication. Keep the camera and selected view fixed during refresh. If the selected stage is unaffected, retain its geometry and identify the affected view to inspect. Switching views or leaving and reopening F8 preserves the current session’s settings and never triggers a settings change on its own.

Keep the last compatible publication during generation, upload or a deferred wheel handoff. Only a complete result for the latest inputs and settings can become current. Update the displayed parameter values, diagnostic geometry and normal scene consumers together. A late completion may not revert the controls or the scene.

## Risks / Trade-offs

- [Nearly coincident edges and thin triangles] → Use robust predicates, shared seam coordinates, locally chosen spacing and explicit tests for holes, duplicate coverage and degenerate facets.
- [Competing heights at a short fork] → Resolve a common height for the shared site and preserve both approaches. Keep the source intervals available for inspection.
- [A dense network grows into a city-wide solve] → Bound work by local patches, share fixed borders, instrument peak scratch space and count old and pending GPU allocations together.
- [Appearance hides a contact discontinuity] → Compare triangle coverage, wheel paths and daylight views independently, including lower decks under elevated turns.
- [Workshop cost obscures the outdoor comparison] → Compare matched Release workloads, report workshop timing separately and keep the existing runtime qualification criteria.

## Migration Plan

1. Capture small offline source fixtures and the current renderer's performance baseline. Test the new curve, collision and boundary stages separately before enabling final rendering.
2. Exercise complete local results in an isolated Release build against analytic fixtures and real map extracts. Validate the whole replacement through drawing, traffic and tyre contact.
3. Switch production to the new path for every high-detail route. Remove superseded generators, their switches, incompatible test expectations and redundant buffers. Keep 2D route textures solely for uncovered sections and preserve unrelated rendering optimisations.
4. If rollout fails, revert the integrated change to the known source revision. Do not ship a permanent second pavement implementation or silently mix generations.
