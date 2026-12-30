# Tasks

## 1. Establish independent reference cases

- [x] 1.1 Add an offline CTest target for road placement with synthetic terrain, source vectors and water boundaries. Verify it runs without a network connection and reports failing source IDs and positions.
- [x] 1.2 Record reproducible inputs for a dense junction, a branching riverside ramp, parallel rail bridges and a grade-separated loop. Document fixture provenance and replay commands, then verify the same input hashes on repeat.
- [x] 1.3 Record a matched Release baseline for the workshop and outdoor views with active traffic and audio. Save build identity, resolution, camera poses, timing, memory and upload bytes so the comparison can be repeated after replacement.

## 2. Build transport curves on the existing terrain mesh

- [x] 2.1 Gate requests and use of the finest road and railway vectors on already loaded high-detail elevation for each area. Test pending elevation with cached fine vectors, partial coverage, different layer maxima, a fine-only side street and turnout, enlarged parent tiles and offline selection. Verify no premature fine requests or use.
- [x] 2.2 Preserve source polylines, route attributes and water polygons through map decoding. Compare cached and direct decoding, reversed tile arrival and mixed-zoom margins for identical ordered ways without duplicate parent features.
- [x] 2.3 Reuse the terrain worker’s existing ground geometry for road and rail heights, normals and full-width clearance. Compare against the actual indexed, stitched and non-indexed ground triangles. Verify that route refinement leaves terrain vertices and indices unchanged and invokes no separate terrain subdivision or raster reconstruction.
- [x] 2.4 Fit continuous metric curves with distance, tangent and up-vector data. Verify bends, loops, source reversals and close unrelated road ends, including unchanged horizontal endpoint coordinates.
- [x] 2.5 Add independently configurable road and rail bank limits and physical widths. Document units and defaults. Verify orthogonality, true ribbon width and unchanged longitudinal climb on a steep hillside.
- [x] 2.6 Prevent road and railway ribbons from clipping into the ground. After cross-slope correction, check the full width of each 2D ribbon against the existing terrain triangles, including between curve samples. Record each clipping section and raise the curve by the minimum vertical distance needed to clear it. Ease the lift smoothly to zero in both directions along the curve over a configurable distance (default 5 m). Test a ridge under one edge, a peak inside the ribbon and overlapping lifts. Verify that no part of the ribbon remains below ground, each lift reaches zero at its cutoff and the terrain stays unchanged.

## 3. Elevate spans before collecting contacts

- [x] 3.1 Combine tagged, ordered, wet and valley intervals on intact curves. Document the span and valley settings and test threshold neighbours, partly submerged ends and a single span with multiple reasons for elevation.
- [x] 3.2 Implement the short arch and long level span with S approaches. Measure underside clearance and height and tangent continuity at every join on asymmetric banks, including a tagged dry equivalent.
- [x] 3.3 Reconcile compatible shoreline branches and shared ramp heights. Replay a fork with reversed way order and verify neither branch overshoots, doubles its rise or leaves an exposed deck end.
- [x] 3.4 Recheck the swept width after elevation and identify ramp, span and foundation intervals. Verify the complete descent at both road edges and both running rails against the displayed terrain.
- [x] 3.5 Make minimum approach lengths and maximum bridge approach slope configurable. Test both directions on short and long road and railway spans at different slope settings. Verify peak rise per horizontal metre, smooth joins, unchanged deck clearance and continuity onto an adjoining approach way.

## 4. Resolve physical intersections and routing

- [x] 4.1 Add spatial candidate lookup and oriented rectangular sweeps. Verify the default 2 m total height, configurable reach, tilted close passes, self-intersections and exclusion of ordinary neighbouring faces. Record both closest curve positions.
- [x] 4.2 Record all physical intersections without extra discard rules. Use rectangle height as the sole elevation allowance. Verify short and diverging side-by-side overlaps, a shallow crossing, reversed travel, different sampling densities and vertical separation. Check that length, width, angle and lateral offset thresholds cannot drop a contact.
- [x] 4.3 Solve shared normals, common-plane elevations and compact approach transitions before meshing. Test banked parallel lanes, three neighbouring junctions, reversed order, unmodified overlap interiors and fixed rail priority.
- [x] 4.4 Fit the end and tangent of each terminating rail branch to its through track. Verify both input directions and ensure a through crossing and neighbouring road ends remain unsnapped.
- [x] 4.5 Revalidate solved frames and clearance. Verify that a change in contact extent or classification preserves the original detections and both curves through triangulation without creating unrelated connections. Inject incompatible constraints and verify bounded termination, a location-specific diagnostic and no invalid result.
- [x] 4.6 Build directed connectivity and curve lengths separately from pose sampling. Verify one-way traffic, restricted turns, traffic following a bend and absence of transfers between levels or transport modes.
- [x] 4.7 Capture the actual tested sections and hit records before any contact adjustment. Draw road and rail wireframes, colour-coded markers and the legend. Compare recorded corners and both hit positions on a banked crossing, an elevated non-contact, a self-crossing and an extended overlap.
- [x] 4.8 Replace iterative refinement in curve sampling, ribbon clearance and contact fitting with single-pass calculations. Verify stage counts on ridges, banked junctions and dense curves. Preserve clearance, contact identities and rail heights. Only corner growth may use a few predetermined steps.

## 5. Construct the final outlines

- [x] 5.1 Select and integrate robust polygon operations and constrained triangulation. Record the dependency and license decision and verify offline builds and fixtures with near-coincident edges, holes and narrow turns.
- [x] 5.2 Union eligible full-width footprints in plan before assigning pavement heights. Export the sharp boundary with contributing interval IDs and verify one lower junction, a separate upper return and an intact central island.
- [x] 5.3 Apply adjustable outward growth across sampled vertices and merge again inside each existing connected part and level. Test physical extent at different sample densities, tangent continuity, containment by geometric difference, unchanged approach widths, closure of an internal hole, a surviving island and a disconnected segment within the growth distance.
- [x] 5.4 Interpolate boundary heights from contributing ribbon edges with configurable radial falloff. Verify grown corners, holes, two nearby intersections, no overhead influence and invariance to source order and redundant samples.
- [x] 5.5 Add separate sharp and post-merge rounded outline modes. Compare displayed coordinates against each stage’s loops on an acute turn, a traffic island and a stacked crossing. Verify a common camera and display-height reference with no internal seams.
- [x] 5.6 Enforce the no-rejection rule for sharp and rounded edges without exact source matches. Verify that lost attribution and zero blending weights preserve the complete boundary, same-level heights, contacts and triangulated fill.

## 6. Solve and verify the continuous surface

- [x] 6.1 Construct a balanced constrained triangulation in one pass with shared edge samples across joins. Verify interior spacing beside a densely sampled boundary, coverage, winding, surviving holes and absence of duplicate or degenerate faces on each level.
- [x] 6.2 Compute the membrane heights directly without iterative relaxation. Document tolerances and resource limits. Verify fixed approach and rail constraints, planar reproduction and decreasing error across independent runs at different target spacings.
- [x] 6.3 Enforce terrain clearance inside facets and recompute boundary violations from the curve stage. Test a narrow interior peak and an infeasible input against the unchanged terrain mesh.
- [x] 6.4 Feed rendering and tyre support from the same solved triangles. Compare independent wheel-track samples across acute junctions, downhill ramps and stacked decks, including points close to thin triangle edges. Check for holes and duplicate faces independently of highest-hit queries.
- [x] 6.5 Add the triangulated fill mode using the solved vertices and indices. Compare displayed faces and edges to the mesh and inspect a sloping junction from above and beside it for holes, missing diagonals or duplicate fills.

## 7. Fit details to the resolved geometry

- [x] 7.1 Project lane-specific markings onto the solved surface. Check both lane identities through shared pavement and ensure markings never create competing contact surfaces.
- [x] 7.2 Fit sleepers, rails, turnouts and embedded crossings to the formation. Measure gauge, sleeper seating, running-face continuity and road contact on an angled, banked crossing.
- [x] 7.3 Generate foundations, piers and bridge members around the continuous surface. Inspect an exposed junction, a river fork and an underpass for floating lips, duplicate tops or blocked clearance.
- [x] 7.4 Follow exposed perimeter segments with railings and leave branch mouths open. Test at 0.49 m, 0.50 m and 0.51 m above ground and across a branched ramp.
- [x] 7.5 Update the road and rail technical illustrations and verification notes. Check dimensions against the generated crossing and document the distinct curve, sharp outline, rounded outline and solved surface views.
- [x] 7.6 Connect the four modes to F8 and document the cycle, colours and capture stages. Verify fixed-camera switching, continued free flight, clear visibility of the selected stage and restoration of normal graphics without changing support or routes.

## 8. Stream and replace the production renderer

- [x] 8.1a Keep production and inspection placement calculations on background workers. Hold a pending build and verify that rendering and simulation continue, requests coalesce, and no foreground path runs placement or waits for it.
- [x] 8.1b Cache evaluated inputs, prepared curves and completed results within the memory budgets. Verify reuse across camera motion and F8 toggles, selective invalidation on input or setting changes, bounded eviction and rejection of stale completions. Record hits, builds, cancellations and retained bytes.

The Release `route_ground` test holds the placement thread while eight scene and simulation updates run with F8 off. It verifies one job, unchanged support, cache hits for terrain and vectors, selective reuse after one road changes, reuse after a corner setting changes, stale cancellation and eviction with a zero cache allowance. These checks cover the CPU worker and its 32 MiB cache. GPU handoff, process and device pressure, and live presentation remain separate checks below.

- [x] 8.1 Build bounded local results on a background route worker using the published terrain, with shared borders and cancellation. Replay reversed tile arrival, a long span crossing the worker boundary and stale completions after camera movement. With a stationary camera, load and evict fine elevation while network requests are pending. Verify only eligible areas upgrade, late results cannot override current coverage and no routes duplicate or lose support.

The Release placement suite covers reversed tile arrival, mixed elevation readiness, duplicate source margins and shared edge samples. The scene test moves a local window over a long tagged bridge, compares deck support in the overlap, then evicts and reloads fine elevation during a pending network update without moving the observer. Both workshop replays and seven offline camera locations also produced complete CPU results. See `tests/road_placement/README.md`.

- [x] 8.2 Publish drawing, support, routing and texture coverage together. Defer a replacement under a moving truck and verify no lost contact, wrong-level selection or route discontinuity.

### Stage boundaries and live F8 tuning

- [x] 8.2a Map each named placement operation in the design to a callable code boundary. Declare typed inputs, local parameters, results and guarantees. Test that a downstream operation can run from a saved input without mutating it or invoking earlier operations.
- [x] 8.2b Separate curve tracing, bank limits, clipping measurements, lift smoothing and span profiles. Preserve the measured penetrations when the lift distance changes. Test independent road and railway bank and bridge slope limits.
- [x] 8.2c Separate extrusion, detection, grouping, frame and height constraints, turnouts, transition fitting and routing. Verify that transition edits preserve the original volumes and hits and that collider height edits reuse the elevated curves.
- [x] 8.2d Separate sharp union, growth, second union, boundary heights, triangulation, solve and detail generation. Split shared smoothing settings and prove that later operations leave earlier contours and routing intact.
- [x] 8.2e Cache immutable stage results by actual inputs, calculation version and local settings. Instrument builds, reuse and result identities. Compare each single-parameter edit and a changed stage implementation with a clean build. Assert zero upstream and unrelated rebuilds, including unchanged values and independent areas.
- [x] 8.2f Add the parameter panel from the route-streaming specification to all four F8 views. Verify units, defaults, startup overrides, validation and independent editing of each applicable control without restarting or moving the camera.
- [x] 8.2g Connect live edits to worker scheduling and publication. Test rapid changes, late completions, memory deferral and occupied wheels. Compare the four views at a fixed camera, verify the displayed settings match the visible revision and confirm normal play retains the accepted result.

The offline `route_ground` fixture exercises all eleven controls through the same panel and worker as F8. At a fixed camera it compares incremental outlines, fill and detail buffers against cold builds, checks stage counters and tests a new boundary calculation revision. It exercises late upload completion and moves a wheel off a changed corner before accepting the new revision. These checks cover CPU publication and the four inspection views. Normal driving still uses the existing renderer until the release checks below.

### Renderer integration and qualification

- [ ] 8.3 Use 2D ground paint only for route sections without published 3D geometry. Test separate road and rail arrivals, partial coverage, a bridge above another route and LOD changes. Inspect the terrain paint pass and consecutive daylight frames during upload and eviction. Verify no paint beneath its matching mesh, no missing sections and no suppression of unrelated routes.
- [ ] 8.4 Account for temporary solve memory and pending uploads against the existing process and device budgets. Force each limit independently and verify safe deferral with working controls and no partial publication.
- [ ] 8.5 Verify that diagnostic capture follows the published revision during streaming. Force a late result and memory pressure, check pending and unavailable indications, then disable inspection and confirm debug-only buffers retire and debug draws cease.
- [ ] 8.6 Exercise the complete replacement in an isolated Release build. Compare the offline source cases to daylight road-level and overhead views, driving across every arm and checking the recorded surface and contact traces.
- [ ] 8.7 Switch every high-detail production route to the new renderer and remove superseded pavement builders, contact fallbacks, options and redundant buffers. Replace contradictory snapping and crossing tests with the new contracts. Audit call sites and verify a clean Release build with no old pavement path selectable.

## 9. Verify the integrated release

- [ ] 9.1 Run the new placement suite plus the existing scene, terrain cache, lighting and workshop UI regressions. Run the validated two-lap hangar exit flight and retain the results separately from visible FPS measurements.
- [ ] 9.2 Repeat the matched visible workshop and outdoor measurements with the panel handoff checks. Report frame percentiles, CPU stages, upload bytes, peak memory, audio counters and differences from the baseline.
- [ ] 9.3 Run the existing native fullscreen driving and stand qualification windows with active world systems. Report each window against the engine-runtime criteria and distinguish pre-existing workshop shortfalls from new regressions.
- [ ] 9.4 Record the integration evidence, remaining failures and the source revision for rollback. Verify that rollback restores the baseline without leaving an alternate pavement renderer in the shipping configuration.

### Interim worker verification on 30 December 2026

The Release build passed `road_placement`, `route_ground`, `terrain_cache`, `forward_plus`, `engine_scene` and `workshop_ui`. The hidden Vulkan inspection recorded one completed job across all four F8 views. The hidden, muted hangar flight with full scenery and synchronization validation crossed both exits on each lap. Terrain advanced from revision 1 to 2 and traffic from 0 to 750. The flight logged three WinHTTP 12152 errors and no Vulkan validation error or device loss. The production renderer still owns normal driving. Repeat the flight with audio enabled after integration and keep the visible qualification separate.
