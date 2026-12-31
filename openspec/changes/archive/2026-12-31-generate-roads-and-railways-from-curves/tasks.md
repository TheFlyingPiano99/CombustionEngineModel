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

- [x] 4.1 Add spatial candidate lookup and oriented rectangular sweeps. Verify the original 2 m total height, configurable reach, tilted close passes, self-intersections and exclusion of ordinary neighbouring faces. Record both closest curve positions.
- [x] 4.2 Record all physical intersections without extra discard rules. Use rectangle height as the sole elevation allowance. Verify short and diverging side-by-side overlaps, a shallow crossing, reversed travel, different sampling densities and vertical separation. Check that length, width, angle and lateral offset thresholds cannot drop a contact.
- [x] 4.3 Solve shared normals, common-plane elevations and compact approach transitions before meshing. Test banked parallel lanes, three neighbouring junctions, reversed order, unmodified overlap interiors and fixed rail priority.
- [x] 4.4 Fit the end and tangent of each terminating rail branch to its through track. Verify both input directions and ensure a through crossing and neighbouring road ends remain unsnapped.
- [x] 4.5 Revalidate solved frames and clearance. Verify that a change in contact extent or classification preserves the original detections and both curves through triangulation without creating unrelated connections. Treat approach deficits of every magnitude as local corrections. Test sub-micrometre and larger deficits, including a wide road on a fixed rail plane. Verify retained contacts, unchanged running faces and cleared pavement in one fit. A location-specific diagnostic must never reject a route or area.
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

- [x] 8.2 Publish drawing, support, routing and texture coverage together. Install completed replacements immediately under moving and parked trucks. Verify upward contact correction, unchanged velocity and correct deck selection.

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

- [x] 8.3 Use 2D ground paint only for route sections without published 3D geometry. Test separate road and rail arrivals, partial coverage, a bridge above another route and LOD changes. Inspect the terrain paint pass and consecutive daylight frames during upload and eviction. Verify no paint beneath its matching mesh, no missing sections and no suppression of unrelated routes.
- [x] 8.4 Account for temporary solve memory and pending uploads against the existing process and device budgets. Force each limit independently and verify safe deferral with working controls and no partial publication.
- [x] 8.5 Verify that diagnostic capture follows the published revision during streaming. Force a late result and memory pressure, check pending and unavailable indications, then disable inspection and confirm debug-only buffers retire and debug draws cease.
- [x] 8.6 Exercise the complete replacement in an isolated Release build. Compare the offline source cases to daylight road-level and overhead views, driving across every arm and checking the recorded surface and contact traces.
- [x] 8.6a Build and reuse a district graph from resident vectors, splice in local resolved geometry and contacts, and exercise a real 2 km destination without expanding detailed pavement.
- [x] 8.6b Retain compatible intermediate and finished windows across movement. Test revisits, invalidation, pinned results and camera-aware eviction under pressure.
- [x] 8.6c Rebuild the interactive preview and check actual traffic in the validated full-detail hangar flight.
- [x] 8.6d Follow the detached camera across districts. Verify normal geometry and F8 load at the destination, including when a vehicle remains on the original pavement.
- [x] 8.6e Preload 250 m of road and railway geometry around the camera after the first local publication. Test the wider coverage, cache reuse, movement and the switch in F8 and normal view.
- [x] 8.6f Profile placement on cached workshop and dense city tiles at 90 m and 250 m. Reduce the dominant cost and compare geometry and contact counts.
- [x] 8.6g Preload with terrain in the main menu. Prepare traffic and horizontal curves over all resident route tiles. Keep surface construction local and reuse results on entry.
- [x] 8.6h Draw texture-only road and rail sections from those shared curves. Test bends, distant tiles, empty local coverage and partial paint suppression during upload and withdrawal.
- [x] 8.6i Simplify interior triangulation with a single local cavity fill per site. Verify constraints, holes, spacing, terrain clearance, contacts and timing on the same fixtures.
- [x] 8.6j Insert a curves-only view before Tested volumes in F8. Check the five views and return to normal without moving the camera.
- [x] 8.6k Set the initial intersection transition to 8 m each way. Check that lift and boundary blend remain independent at 5 m.
- [x] 8.6l Set the initial collider to 3 m total height. Test centred and banked contacts, separation and the railway running plane.
- [x] 8.6m Curve both road and railway strokes at first tile paint. Show these same centrelines in F8 throughout the terrain preload, including while district assembly and nearby placement are pending. Verify distant bends and the transition to local coverage.
- [x] 8.6n Make each completed F8 stage inspectable independently during placement, reuse and upload. Verify switching views during travel and preserve atomic publication for driving.
- [x] 8.6o Space road railing posts evenly along each connected exposed edge, including slopes and closed loops. Keep openings clear and test independence from mesh subdivision.
- [x] 8.6p Prevent height spikes next to fixed railway crossings and repair unstable road and railway orientations locally. Preserve tested contacts, F8 stages and finished geometry. Replay the affected 250 m windows.
- [x] 8.6q Try district-wide road and railway placement through sharp outlines. Share horizontal fits and a dedicated low-priority worker for distant curves and outlines. Check menu preload, F8, cache reuse, cancellation and 250 m local continuation.
- [x] 8.6r Pin nearby roads and railways through camera movement and pressure, preload overlapping detail before handoff and follow terrain cache priorities. Test motion, F8, upload delay, memory pressure and travel.
- [x] 8.6s Replace the district-wide sharp experiment with three worker threads and three reusable caches. Publish curves and terrain paint district-wide, sharp placement within 1,000 m and renderable geometry within 500 m. Verify radius limits, handoff, retention and pressure.
- [x] 8.6t Read F8 curves and sharp outlines from their worker caches. Preserve completed stages during refresh and fine results across terrain LOD drops or missing elevation. Verify continuity and rebuild the interactive Release.
- [x] 8.6u Retain GPU windows through travel, draw uncovered portions of older meshes, reuse completed uploads and reclaim only on allocation pressure. Remove the forced-unload frame test and check continuous coverage.
- [x] 8.6v.1 Profile the 500 m job, index insertion faces and collider pairs, simplify rectangular sections on straights and turns, and verify the interactive mesh against the placement and clearance tests.
- [x] 8.6v.2 Move corner growth and the second union to the 1,000 m outline worker. Retain the sharp inspection view, cache rounded sheets for geometry and verify reuse after travel and during edits.
- [x] 8.6v.3 Use spatial hashing for wheel support, avoid redundant terrain queries and build the interactive preview.
- [x] 8.6w Enable bounded parallel curve fitting, paint preparation, outline cells, sheet triangulation and wheel support tiles. Dispatch nearest eligible work first, allow out-of-order cache writes and preserve contact ordering.
- [x] 8.6x Use one shared scheduler to refresh pending route priorities during travel and cancel obsolete work in all three stages. Verify changed dispatch order, cancellation and retention of published data.
- [x] 8.6y Follow the active camera, keep advancing full-detail solves through the next refresh trigger and publish without waiting for wheels to clear. Raise a penetrating truck to reachable pavement contact.
- [x] 8.6y.1 Inspect pending tiles in F8. Per-layer state markers supersede the earlier rank labels.
- [x] 8.6z Expand rounded preparation to 1,500 m and finished geometry to 1,000 m. Halve outline and support tile sizes to 200 m and 32 m. Reduce mesh and corner density and anchor sleeper spacing to the original alignment. These radii supersede earlier preview measurements.
- [x] 8.6z.1 Read the live camera before each job claim. Remove the 32 ms refresh interval and verify ordering without a clock advance.
- [x] 8.6z.2 Use three workers per layer to claim one nearest eligible job at a time from unordered pools. Verify exclusive claims and display per-layer F8 state without queue numbers. Hand available work between workers without a render or simulation tick.
- [x] 8.6z.3 Replace district-wide and camera-window readiness checks with per-job upstream dependencies. Publish independently reusable curve, outline and geometry results. Keep only genuinely coupled seams and junctions together.
- [x] 8.6z.4 Hold an unrelated western outline unfinished and verify eastern geometry reaches its cache before release. Repeat for curves feeding outlines. Withhold a required neighbouring junction input and verify only dependent work waits, then resumes without a frame or physics tick.
- [x] 8.6z.5 Limit normal GPU uploads to the nearest 500 m and retain full CPU geometry, contact and F8 triangulation. Check boundary triangles, detail selection, remapping and empty uploads.
- [x] 8.6z.6 Retain F8 tile states across batches. Distinguish missing upstream results in purple from ready work in grey, active work in orange and finished tiles in green.
- [x] 8.6z.7 Refresh pending eligibility on a common 100 ms deadline in all three layers. Preserve immediate camera priority, independent dependencies and exclusive claims.
- [x] 8.6z.8 Keep the F8 grid visible through empty batches. Retain known waiting footprints and distinguish cached results from active replacements. Check the grid and resident geometry through a terrain LOD change.
- [x] 8.6z.9 Draw retained and independently completed third-layer triangles using the same frame selection as the green F8 tiles. Verify early normal cell upload and support before the combined window completes.
- [x] 8.6z.10 Dispatch and publish 100 m geometry tiles, each with sixteen 25 m collision buckets. Verify wheel contact across signed grid boundaries and check early render publication.
- [x] 8.6z.11 Default to a lean three-output route cache, retain full diagnostics by build flag and add a geometry tile map over unchanged normal rendering. Verify both cycles and cache contents.
- [x] 8.6z.12 Move district, tile and camera refresh uploads to a dedicated Vulkan worker. Verify the frame handoff, memory deferral, travel and synchronization validation.
- [x] 8.6z.13 Instance fitted railway sleepers and solid rail and bridge members in colour and shadow passes. Verify geometry cache and upload sizes, placement and coverage.
- [x] 8.6z.14 Dispatch uploads across three lanes with the shared nearest-eligible scheduler. Verify unique claims, cancellation, out-of-order completion and independent CPU and GPU residency.

Release 8.6z.10 tested independent western and eastern inputs in both handoffs. The 1 km replay produced 73 early cells, 196,904 faces and 292,306 prism instances, including 88,956 sleeper sections. The instance records occupy 32,738,272 bytes compared with 463,012,704 bytes expanded. In the validated single-uploader travel replay, both runs drew 83,340 destination pavement faces. Instancing reduced the upload from 307,256,536 to 47,983,576 bytes and worker time from 1,200.60 to 232.05 ms. Both reached geometry status and normal rendering.

- [x] 8.6z.15 Set outline preload to 1,000 m and geometry preload to 750 m. Preserve the 500 m GPU selection, camera priorities and cache protections.
- [x] 8.6z.16 Add GPU upload status to both F8 cycles. Check available, claimed and transferred states against the selected faces and verify the ordinary scene remains visible.
- [x] 8.6z.17 Expose short and long bridge height in F8. Check profile invalidation and replacement upload eligibility after a settings edit at a stationary camera.

- [x] 8.6z.18 Set the long bridge clearance default to 5 m and the GPU upload radius to 750 m. Keep the 1 m short bridge default and check the expanded coverage table and camera boundary.

- [x] 8.6z.19 Free out-of-range GPU slots automatically. Test the far clipping plane, boundary overlap and the 750 m disk, retaining CPU results.

- [x] 8.7 Switch every high-detail production route to the new renderer and remove superseded pavement builders, contact fallbacks, options and redundant buffers. Replace contradictory snapping and crossing tests with the new contracts. Audit call sites and verify a clean Release build with no old pavement path selectable.

## 9. Verify the integrated release

- [x] 9.1 Run the new placement suite plus the existing scene, terrain cache, lighting and workshop UI regressions. Run the validated two-lap hangar exit flight and retain the results separately from visible FPS measurements.
- [x] 9.2 Repeat the matched visible workshop and outdoor measurements with the panel handoff checks. Report frame percentiles, CPU stages, upload bytes, peak memory, audio counters and differences from the baseline.
- [x] 9.3 Run the existing native fullscreen driving and stand qualification windows with active world systems. Report each window against the engine-runtime criteria and distinguish pre-existing workshop shortfalls from new regressions.
- [x] 9.4 Record the integration evidence, remaining failures and the source revision for rollback. Verify that rollback restores the baseline without leaving an alternate pavement renderer in the shipping configuration.

### Final rollout on 31 December 2026

See the [rollout report](../../../../docs/world_generation/curve-placement-rollout.md) for the measurements and unresolved performance issues. The production renderer uses curve placement for all high-detail routes. The final outline, geometry and upload radii are 1,000 m, 750 m and 750 m. Short and long bridge height default to 1 m and 5 m. The GPU status view follows the CPU geometry map.

The completed verification work records failures and incomplete measurements. It does not certify performance. Driving missed 60 FPS in all windows, the stand lost fullscreen focus and the view comparison lacked the reference traffic workload. Loaded measurements at the final radius, pressure-probe confirmation, audio listening and unattended refresh repeatability remain follow-up work. Older measurements below reflect the settings at the time.

### Interim worker verification on 30 December 2026

The isolated Windows Release with `ENGINE_ROUTE_PREVIEW=ON` also draws the new meshes outside F8. Production was still separate in that run. The daylight workshop replay deferred process and device allocations independently, then captured consecutive frames through upload, publication, eviction and restoration. Each publication displayed 17,957 faces and suppressed 24 matching strokes. A terrain-only frame confirmed the paint cuts. The F8 replay showed pending, all four stages on revision 4 and zero inspection vertices on return to normal. The peak temporary solve allocation was 2,746,072 bytes. All 45 cached replays produced complete local results after the approach clearance change. See [the replay guide](../../../../tests/road_placement/README.md).

Task 8.6 covered the four offline cases with 12 daylight views, 31,918 support samples and 44 stock-truck passes over the directed road arms. The first low views exposed depth fighting on flat pavement. After adjusting camera depth separation at grazing angles, all 4,800 sampled road pixels stayed clear of terrain. The road and rail surfaces retained the same contact traces.

Tasks 8.6a through 8.6c closed the preview's traffic gap. The original local-only run recorded zero vehicles across 1,359 samples. The district preview supplied 12,295 directed lanes while fitting two or three local runs. All second-turn samples reported 750 vehicles with the original 2 km requirement. The validated flight recorded five traffic builds and thirteen mesh publications. One earlier flight exposed a 0.00000239 m deficit on a pinned edge. The clearance pass now corrects those vertices and preserves the faces. The repeated flight logged no placement failure.

The route cache now has a 256 MiB allowance within the process budget. The workshop and city replays retained 50,596,264 and 74,277,949 bytes respectively. The worker tests verify exact window reuse across terrain recentering, unchanged input restoration, selective source edits and a one-entry pressure eviction. The area behind the camera was reclaimed before a more distant visible area.

### Interactive preview 8.6w

The curve cache covers the loaded terrain, the rounded outline cache admits work within 1,000 m, and finished geometry preloads within 500 m. Each stage dispatches closest eligible work first. Keep prior results visible while replacements are pending. Count a refreshed outline cell as ready only when its parameters, inputs and terrain revision match.

With the simulator closed, the cached 500 m city expansion took 5.487 and 4.192 s on 8.6v and 4.657 and 4.496 s on 8.6w. The workshop expansion took 4.313 and 3.697 s on 8.6v and 3.710 and 3.666 s on 8.6w. Runs alternated in V-W-W-V order. Both versions produced 191,711 city faces and 127,266 workshop faces, with matching way, section and contact counts. These small samples exclude upload and do not establish a guaranteed latency under live load. Placement, route ground and release tests passed.

### Interactive preview 8.6v

The second worker now publishes rounded sheets within 1,000 m. Each sheet retains its original sharp contour. The third worker consumes the rounded result at boundary height assignment within 500 m. This supersedes the earlier sharp-only handoff. Neither window expiry nor a change of viewing direction removes the last compatible result.

In the 500 m cached city replay centred at 47.4678, 19.0752, both Release runs produced 334 ways, 10,549 tested rectangular sections and 191,711 pavement faces. The earlier baseline had 44,536 sections and 532,047 faces. The total went from 24.57 and 26.66 s to 5.72 and 7.41 s. Triangulation dropped from a 9.46 s average to 1.29 and 1.56 s. Corner rounding including inspection took 0.94 and 1.18 s on the outline worker. The separate workshop replay completed 236 ways with 7,708 sections and 127,266 faces in 6.62 s. These times cover the 500 m expansion after the starter, exclude GPU upload, and vary with concurrent work. The five-second target remains open.

The original 32-step face walk sometimes crossed a hole or a disconnected island. Its fallback examined 1.16 billion faces in the profiled city expansion. The temporary face index reduced the cost without changing the mesh in the controlled comparison. The 12 m section hash and single allocation for hit records reduced three dense intersection sweeps from 562 to 489 ms with matching hit order, stations and fold classifications. Subsequent simplification changes the tested sections and their contact counts.

The support lookup benchmark ran 200,000 probes on two overlapping sloped decks with a 0.5 m grid. Two passes averaged 2.90 s on the old 8 m ordered grid and 0.49 s on the 2 m spatial hash. Deck selection matched. Four probes at shared edges selected a neighbouring face, with height differences below 1e-15 m. These measurements do not measure rendered frame rate.

Release tests for placement, ground and route publication passed. In the Vulkan daylight replay, frame 2002 retained all terrain paint during upload. Frames 2003–2007 kept 48 cuts continuously after publication.

### Interactive previews 8.6t and 8.6u

The Release streaming fixture compares the F8 curve atlas with the uncut worker result and reads the sharp outlines before upload. It lowers terrain detail, removes fine elevation during a network update and restores it. The original high-detail mesh, graph and inspection results remain available. On a return to the same elevation data, the two newly approached ways use their prepared traces despite the changed terrain revision.

The renderer keeps previous GPU windows after handoff. The fixture verifies three overlapping meshes after travel and under a one-byte workspace allowance. A separate request for memory releases one eligible distant window. The daylight test no longer forces an unload during steady viewing. The 8.6u replay showed zero cuts on upload frames 276–277, then kept 48 cuts continuously on published frames 278–281 and the terrain-only readback on frame 282.

The 8.6u Vulkan travel replay loaded 500 m with traffic in the menu. After the jump it kept the first district resident, published a 90 m starter and then a 526,232-face destination window at 500 m. Two GPU windows remained resident. All five F8 views and normal rendering reached that same complete publication. The 500 m city job took 120.2 seconds and the full mesh reached the screen about 154 seconds after the jump under shared load. Six of 28 eligible sharp cells had finished by the end of the run. The replay verifies handoff and retention. It does not establish a performance target or full sharp coverage.

### Interactive preview 8.6s

Task 8.6s supersedes the district-wide sharp experiment and the earlier 250 m geometry target. The current preload targets are the entire loaded terrain for pre-intersection curves, 1,000 m for sharp outlines and 500 m for renderable geometry.

The Release streaming fixture verified three distinct worker threads, shared access to a horizontal fit, diagonal radius checks, and a 500 m publication containing seven local road and rail runs. The crossing at approximately 545 m was initially outside the geometry disk. Moving 100 m towards it with inspection off reused both prepared ways without any new trace builds. The fixture also exercised overlap, a delayed GPU handoff, parked tyre support, cache pressure and return travel.

### Interactive preview 8.6r

The Release fixture preloaded three cells with inspection disabled. Approaching the next crossing by 100 m reused both newly needed ways with zero new curve traces. At 400 m the sharp union continued into the normal rounded mesh and published with the parked vehicle still supported. A further 70 m movement preserved the prior publication during upload. With the reusable cache allowance reduced to one byte, the nearby results stayed pinned and the full working data was released. Repeating the visit with F8 off reused the compact sharp result and reproduced the original triangle indices.

The final 8.6r hidden Vulkan flight reached 250 m with traffic in the menu in 15.76 s. The destination displayed 210,878 faces in all five inspection stages and normal rendering. The trace ended with three of 2,856 candidate cells resident and a fourth in progress. There were 65 individual way reuses across the two workers and no direct whole-window promotion on this jump. Two WinHTTP errors occurred. The replay ran concurrently with an interactive session, so it does not establish a timing improvement.

### Interactive preview 8.6q

The menu fixture retained the published mesh and traffic while all three road and rail cells reached sharp. A 400 m flight reused the matching sharp union after the terrain revision changed. The worker test checked that new district curves take priority over a queued cell while a local consumer can obtain its fit independently.

The hidden Vulkan flight reached 250 m with traffic in the menu in 14.06 s. At the destination the replay showed all five inspection views and normal rendering with 210,878 faces. One of 2,856 candidate cells was resident at 79.85 s and a second was in progress. This checks incremental loading only. The first run during compilation missed the curve-view timing check. The repeat passed and logged two WinHTTP 12156 errors. The final change reuses matching local traces in overlapping cells. All three offline Release suites passed after that change. The Vulkan replay preceded that last optimization.

### Interactive preview 8.6o

The railing test divided a 10.6 m sloped bend into five 2.12 m bays. Splitting, reversing and reordering the pieces gave the same post positions. A closed loop had a single post at its seam.

Two cached 250 m replays exposed an excessive lift beside a fixed railway plane. Width and distance were valid on the affected samples. After bounding the free guide correction, the workshop replay at 47.4330, 19.0430 produced 70 runs, 202 contact groups and 96,570 faces. The replay at 47.4692, 19.0769 produced 158 runs, 468 groups and 218,510 faces. Neither needed a frame repair. The offline suite separately exercises local orientation repair and retention of contacts through the finished surface.

The 8.6o Vulkan travel replay to 47.4692, 19.0769 published the full 250 m window and showed all five F8 stages and normal rendering with 218,258 faces. It logged two WinHTTP errors (12156), no frame repairs and no graphics validation errors. The three Release tests passed.

### Interactive preview 8.6m

The preview launcher selects `CombustionEngineModel-8.6m.exe`. The first decoded road and railway strokes matched the district samples in the distant bend fixture. The sliced upload test inspected all five completed stages before normal publication.

The hidden Vulkan travel replay loaded 250 m and traffic in the main menu at 17.48 s. The first sampled frame after travel already had terrain curves. Relative to the jump, the first observed local volumes appeared at 13.96 s, sharp outlines at 14.85 s, rounded outlines at 15.46 s and fill at 17.23 s. The first normal 90 m publication appeared at 19.56 s. All five views and normal rendering passed at 250 m with 210,885 triangles. The replay logged two WinHTTP errors (12156) and no Vulkan validation errors.

The 250 m expansion took 30.62 s on the worker, including 7.33 s of triangulation, 4.66 s of height solving and clearance, and 4.45 s of rounding. The district cache lookup took 0.007 ms. Other processes were active during this run. These figures describe observed availability and worker costs under load.

### Interactive preview 8.6e

The main menu and both camera modes share the route worker. A distant fixture more than 9 km from the camera checked both road and rail texture records against the sampled curves and the road graph. A separate crossing fixture checked reuse of the district and unchanged traces during the 90 m to 250 m expansion. It also checked the five F8 stages and the parked truck's support through travel and return.

The dominant cost in the original 250 m city replay was triangulation, at 39.86 s of 45.46 s. With spatial edge lookup and local cavity fill the same inputs took 1.58 s for triangulation and 6.76 s in total, retaining 464 contact groups and 210,386 faces. These runs held the old settings constant. See the [timing procedure and workshop comparison](../../../../tests/road_placement/README.md).

With the full district curves, 3 m collider and 8 m transitions, the cached city expansion took 7.37 s and produced 210,604 faces and 464 contact groups. The workshop expansion took 5.16 s and produced 108,625 faces and 233 groups. These individual worker timings exclude GPU upload. The isolated Release passed `road_placement`, `route_ground` and `route_release`.

The hidden Vulkan flight with synchronization validation reached 250 m and 64,115 traffic lanes in the main menu at 17.46 s. After jumping to the dense district at 12 s on the flight clock, the first observed 90 m publication was at 27.63 s and the 250 m publication at 56.72 s. All five inspection modes and normal rendering used 210,885 faces. The final sample reported 750 vehicles. No graphics validation errors occurred. The log recorded two WinHTTP errors (12156). The muted audio stream reported 12 underruns at the last frame and 13 on shutdown.

The expansion took 28.02 s of worker elapsed time under live load. Triangulation took 6.17 s, the height solve and clearance 4.43 s and detail generation 2.96 s. The district cache hit took 0.01 ms. These measurements include scheduling delays and do not establish interactive frame-rate qualification. In a separate daylight replay, the paint remained visible during upload, 48 strokes were cut at publication and the same sequence repeated after eviction.

At this earlier measurement the interactive preview and production renderer still had separate build configurations. The earlier traffic result below belongs to the production renderer.

The Release build passed `road_placement`, `route_ground`, `terrain_cache`, `forward_plus`, `engine_scene` and `workshop_ui`. The hidden Vulkan inspection recorded one completed job across all four F8 views. The hidden, muted hangar flight with full scenery and synchronization validation crossed both exits on each lap. Terrain advanced from revision 1 to 2 and traffic from 0 to 750. The flight logged three WinHTTP 12152 errors and no Vulkan validation error or device loss. The production renderer still owns normal driving. Repeat the flight with audio enabled after integration and keep the visible qualification separate.
