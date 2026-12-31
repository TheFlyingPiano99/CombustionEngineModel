# Offline placement cases

These are hand-authored metric inputs derived from the reported junction and bridge failure patterns. They are independent of any generator output. IDs are local to the fixtures. Each file supplies two explicit ground triangles in counterclockwise XYZ order, optional closed water boundary XY pairs, and road or rail records with ID, full width in metres, bridge flag, layer and ordered XY pairs. Water level is zero. Coordinates are local east, north and up in metres.

| Case | What to inspect |
| --- | --- |
| dense-junction | Seven ways, two close junctions, acute turns and a short shared run |
| riverside-fork | A partial water approach and a tagged branch join a through span over a lower bank road |
| parallel-rail-bridges | Opposite source directions, two parallel decks, a lower track and a road |
| grade-separated-loop | The return crosses the outgoing road at the same XY and connects to it elsewhere |

Run from the repository root with the existing disconnected build tree. Repeat the last two commands to compare the four SHA-256 values with the pinned inputs and replay the cases.

```powershell
cmake --build build/stable --config Release --target road_placement_tests
cmake -P tests/road_placement/check-inputs.cmake
ctest --test-dir build/stable -C Release -R '^road_placement$' -V
```

For a negative control run `./build/stable/Release/road_placement_tests.exe --inject-failure`. It must exit with 1 and locate source 202 at (10, 51).

### Isolated Release replay

The `route_release_tests` target loads the same four inputs through curve fitting, span profiles, junctions, the filled mesh, drawing, traffic and details. It follows both tyre or rail paths at intervals of at most 0.25 m, using previous height to stay on the correct level. A stock truck then drives for one second on each directed road arm, with all four wheel contacts checked every 1/60 s. The optional CSV records source, side, station, position, support height, sheet and face.

For daylight comparisons configure the Vulkan test build with `ENGINE_ROUTE_PREVIEW=ON`. The hidden replay raises each flat test scene and its cameras together by 200 m to isolate the geometry from city scenery. The application uploads the packed result through its normal publication path. The script records an overhead view and two low views per case. The latter include the deck and the crossing underneath on all three multilevel cases.

```powershell
./build/route-review/Release/route_release_tests.exe tests/road_placement build/route-review/contacts.csv
./tests/Test-RoutePaint.ps1 -Build build/route-review/Release -Cases
```

| Case | Source ways | Contacts | Pavement faces | Support samples | Truck runs |
| --- | ---: | ---: | ---: | ---: | ---: |
| Dense junction | 7 | 12 | 9,690 | 6,466 | 20 |
| Riverside fork | 4 | 3 | 13,387 | 7,498 | 10 |
| Parallel rail bridges | 4 | 0 | 15,576 | 10,872 | 2 |
| Grade-separated loop | 4 | 3 | 13,193 | 7,082 | 12 |

With the initial fixed depth bias, green ground showed through flat pavement even though the wheel traces were continuous. The worst low view had 923 green samples out of 960 inside the lane. The vertex shader now increases the depth separation at grazing angles. Markings and flush steel receive priority over the road. This changes only camera depth, leaving the surface vertices, shadows and contact heights intact. The repeat run gave zero green samples in each of the five low road views. The script checks the central strip in those views and saves all twelve images for inspection.

For comparison with real OpenFreeMap transportation and water features, these local Budapest MVT extracts are preserved separately in the ignored build cache. They are optional and have no bearing on the offline test result. Check them with `Get-FileHash build/landing-13-4529-2865.bin,build/landing-13-4530-2865.bin` before using them. A fresh provider response may differ.

| Cache file | SHA-256 |
| --- | --- |
| landing-13-4529-2865.bin | 5447A313E30E13C7BE097F34E16A678EA16D21B82116E89FF7DA2198FE0ED2DD |
| landing-13-4530-2865.bin | CB639EDCC42AB69B1EBCE26627C0E1909518D4B7BF88AEB5ECDCC525BC59FCFA |

Use `./build/stable/Release/road_placement_tests.exe tests/road_placement build` for the additional two-tile replay in both orders. These general map inputs yielded 3,717 road polylines, 90 railway polylines and 18 water features. Fine-only streets and turnouts are covered by the synthetic vector tile tests.

## Terrain and curve settings

The clearance regression measures 0.0000004 m, 0.00005 m and larger deficits on isolated approaches and beside a banked railway. All magnitudes use the same local correction. A shared track retains its running plane. The road perimeter and the free pavement between it and the track must clear the terrain. The test checks the final triangles, original contacts and a single contact fit.

The `route_ground` test reads the indexed outer mesh, native patch, stitches and unindexed ground from a real offline scene build. Run `ctest --test-dir build/stable -C Release -R '^(road_placement|route_ground)$' -V` after building both test executables. All placement distances and full widths are in metres. The ground lookup uses solid bed height and the normal from each existing vertex.

| Setting | Default |
| --- | --- |
| Road profile | 9 m, maximum bank 0.098 rise/run |
| Railway profile | 4 m, maximum bank 0.10 rise/run |
| Road width by class | 14 motorway/trunk, 11 primary/secondary, 10 tertiary/busway, 7 service or track on hard surfaces, 4 service or track on soft surfaces, 6 other soft surfaces |
| Source width | A valid explicit width takes precedence over the class default |
| Maximum sample spacing / control point departure / chord error | 1 m / 0.35 m / 0.02 m |
| Local terrain lift | 5 m each way along the incoming curve. Combine overlapping bounds by maximum and check the new ribbon again. |

These are simulation settings in `world::routes::Settings`. Bank is measured in the plane perpendicular to travel. The local limit rotates the frame about the tangent and leaves the longitudinal grade unchanged.

## Plan and elevation tests

The polygon adapter uses a one-micrometre grid in local coordinates. The sharp union retains holes. A corner has a target radius of 2.5 m. The rounded outline replaces the samples between tangencies with a rational quadratic arc. The arc follows the available lengths of both approaches and shrinks near openings, cuts and neighbouring corners. On a right angle, a full 2.5 m fillet starts and ends 2.5 m from the corner. The display and boundary interpolation use the resolved edge planes and a smooth 5 m radial falloff. Each local traversal contributes once. Approach cuts and rail constraints are fixed. The [Clipper2 notes](../../third_party/clipper2/README.md) describe the offline dependency and input limits.

Set `ENGINE_ROUTE_CORNER_RADIUS_M` before starting the interactive preview to override `Refinement::cornerRadius` in metres. The range is 0 through 20, with 0 disabling rounding. Invalid values use the default. The tangent distance is limited to 10 m independently of boundary blending. For example, to inspect a 4 m radius in PowerShell, run

```powershell
$env:ENGINE_ROUTE_CORNER_RADIUS_M='4'
./build/curve-preview/Release/CombustionEngineModel.exe
Remove-Item Env:ENGINE_ROUTE_CORNER_RADIUS_M
```

The constrained mesh defaults to 1.5 m maximum edge length. A single scan places staggered rows at a pitch of 75% of the edge limit, skipping sites near fixed edges. Constrained Bowyer–Watson insertion connects the new site directly to its local cavity perimeter. A proposed diagonal through an existing pin leaves the original pair of triangles in place. One cut list handles remaining overlong diagonals. The final audit checks edge lengths and coverage.

Coincident endpoints on the same sheet share a pin. The cleared rim determines boundary height. Inside the sheet a rail pin takes priority over road guides, and equal-priority endpoint contributions share their mean height. A guide whose endpoints project onto one rim pin is already represented. Distinct short guides retain both ends.

The membrane uses linear finite elements with signed cotangent weights. A direct sparse LDLᵀ solve eliminates free vertices in minimum-degree order and back-substitutes once. It stores each eliminated row as packed coefficients and releases its map nodes immediately. The maximum absolute free-row residual must be at most 1e-8. A failed solve leaves the input heights unchanged.

Before triangulation, test every outline segment against existing terrain. Apply one combined curve correction where needed, including a 3 mm allowance for the change in the fitted plane, and check the new boundary. Once the boundary clears, test the vertices of each overlap between solved and terrain faces. Interior penetration above one micrometre produces lower bounds on the affected free vertices. Apply their maximum at each vertex once and verify every face again. Record any unresolved geometry on loaded terrain as an implementation defect.

The second union is scoped to the original connected sheet. For an enclosed hole the preview uses a conservative disk-fit test. It can close a void when the width, height or area is too small to hold the configured disk and no independent way occupies it. Compare the same 6 m square hole with a 2.5 m and a 3.5 m radius. The first leaves an island and the second closes it. Repeat with a separate way inside at the same level and 6 m higher. Both must retain a gap.

The placement test perturbs all free heights, checks a sloping plane to 0.000001 m at three spacings, and checks decreasing error against the harmonic field `x² − y²` as both the boundary and interior are refined. The island test measures missing and excess area independently of the wheel query.

## Reading the inspection views

The tested volumes show contacts before the approaches change height or bank. The outlines and fill use the final contact extents on those same traversals. The extruded rectangles determine contact. No width-based minimum length, angle cutoff or lateral dead band applies. The placement regressions check that a 3.99 m shared run stays shared after levelling opposite grades, a grazing bank contact can disappear after alignment and a raised approach stays separate from a nearby overpass. All three must reach triangulation. Only contacts supported by both sweeps may join routes.

The [placement and crossing drawings](../../docs/world_generation/curve-placement.svg) show the four stages schematically. Run `tests/Inspect-RouteFill.ps1` after building the Release tests to render the actual offline fork and upper deck from above and beside them.

The default CMake setting `ENGINE_ROUTE_LEAN_CACHE=ON` keeps the three worker outputs. Retain the pre-intersection curves, rounded sheets with their contributing sections and resolved frame data, and final indexed geometry with its details and collision buckets. Discard tested rectangles and hit markers, intermediate sharp contours (including those nested in rounded sheets), growth patches, temporary solver meshes and the per-face F8 lookup after use. A tile key is sufficient for geometry status. Rebuild transient inputs from the nearest compatible output when an edit needs them.

From normal view, press F8 for curves, rounded outlines, geometry status, GPU upload status and finally normal rendering alone. Both status views keep ordinary 3D rendering, texture coverage and wheel support. They hide the placement controls and diagnostic lines. Geometry status reports the 750 m CPU preload. GPU upload status uses the 750 m draw disk and the same 100 m tiles. Grey means available for transfer, orange means an upload lane has claimed the work, and green means a completed Vulkan buffer contains selected faces for that tile. A hollow square has no known eligible upload. A pending replacement takes precedence over the existing green marker while the old mesh remains visible.

The step 8 bridge height controls set the clearance above the fitted ground or obstacle reference for short arched spans (1 m) and long spans (5 m). Girder depth, the arch crown and any shared deck constraints still apply. A valley-only crossing retains its fitted profile. Start with `ENGINE_ROUTE_SHORT_BRIDGE_HEIGHT_M` or `ENGINE_ROUTE_BRIDGE_HEIGHT_M` to override the defaults.

Changing any placement setting schedules the affected stages at the current camera, including third-layer changes that can reuse rounded outlines. Keep compatible results until a replacement is ready. Make each new geometry revision inside the display disk eligible for upload even if an older revision already covers the same tile. Discard stale transfer completions. Switch rendering, terrain paint and support together.

Configure with `-DENGINE_ROUTE_LEAN_CACHE=OFF` for full diagnostics. Insert tested volumes and sharp outlines after curves and triangulated fill after rounded outlines. Both builds end the cycle with geometry status, GPU upload status and normal rendering.

| F8 cycle | What to check |
| --- | --- |
| Curves before contacts | Cyan road and violet railway centrelines show the elevated paths before intersection adjustments, with no rectangles or contact markers. |
| Tested volumes (full diagnostics) | Cyan roads and violet railways show the full 3 m extrusion after bank and bridge adjustments. Orange diamonds mark confirmed contacts before refitting. A centre dot identifies a loop crossing. Hollow diamonds show local folds where a single bend overlaps its inside edge. An orange line follows a shared interval. |
| Sharp outlines (full diagnostics) | Cyan outer boundaries and yellow holes trace the planar union. Check for an unbroken approach and the absence of internal seams. |
| Rounded outlines | Compare the final merged loops from the same camera. Small internal gaps may close. Check that larger islands and unrelated passages stay open. |
| Triangulated fill (full diagnostics) | Light edges show the actual diagonals on the solved, shaded faces. Look from the side to distinguish two stacked levels. |
| Geometry status | Confirm that only the geometry tile map is added to the normal driving scene. |
| GPU upload status | Check the 750 m renderer map for available, uploading and uploaded tiles. |
| Normal | The tile map disappears. Camera movement, tyre support and routing continue throughout the cycle. |

During play or free flight, press F8 once per enabled row. While the placement worker prepares a matching capture, the label reads **Pending** and the ordinary scene remains visible. **Unavailable** indicates that the selected stage could not be produced. A failed surface can still have a valid volume capture.

### Editing placement at a fixed camera

The **Placement** panel appears on the left in each diagnostic view except the two status views. Click its heading to collapse it. Click **−** or **+** for one step. Click a value to replace it, then press **Enter** to apply or **Esc** to cancel. A rejected entry leaves the current request intact. The step numbers refer to the [placement algorithm](../../docs/world_generation/road_placement_algorithm.md).

**Requested** shows the session settings. **Shown** follows the geometry on screen, including during a replacement. **Deferred** indicates resource pressure. Leaving and reopening inspection keeps the settings. Session edits do not change the startup environment.

| Step | Control and default | First operation to repeat |
| --- | --- | --- |
| 5 | Road bank 9.8%, railway bank 10% | Limit frames for the edited mode |
| 7 | Lift 5 m each way | Smooth the measured penetrations |
| 8 | Short bridge height 1 m and long bridge height 5 m | Refit the affected bridge profiles |
| 8 | Short approach 32 m, long approach 125 m, road and rail slope 12% each | Fit applicable bridge profiles |
| 9 | Total collider height 3 m (up to 1000 m) | Extrude 1.5 m along each direction of the local up-vector at the default |
| 14 | Transition 8 m each way | Fit the intersection constraints. For ground roads rising to bridge level, extend this minimum as needed for the road approach slope. |
| 16 | Corner radius 2.5 m | Grow the sharp union. Zero disables growth and 20 m is the upper limit |
| 17 | Boundary blend 5 m | Assign elevations to the final loops |

For a repeatable comparison, start at a junction in **Rounded outlines**. Set the corner radius to zero and wait for **Shown** to catch up. Compare against **Sharp outlines**, then increase the radius again. **Tested volumes** should stay fixed. A total height edit should change the tested rectangles while keeping the centrelines in place.

### Replaying placement stages in code

The worker in `src/render/route_capture.cpp` uses these same operations for F8 and the streaming replay. Inputs and outputs use local metres. The worker keeps completed results through const handles. Functions taking mutable scratch geometry operate on private copies.

| Steps | Entry points | Result for the next operation |
| --- | --- | --- |
| 1–3 | `TriangleView`, `Ground::add`, `collect` | Indexed terrain, source ways, water and coverage |
| 4–7 | `traceCurve`, `limitBank`, `inspect`, `smoothLift` | Pre-limit stations, banked ribbon, measured witnesses, verified cleared curve |
| 8 | `spans`, `plan`, `elevate`, `Window::runs` | Evidence, deck constraints, complete profiles, then local cuts |
| 9–11 | `extrude`, `intersections`, `group` | Ordered sections, hits indexed into those sections, groups indexed into the hits |
| 12–14 | `fitTurnouts`, `junctionFrames`, `junctionHeights`, `transitions`, `graph` | Branch fits, common directions, height constraints, resolved events, directed links |
| 15–16a | `outlines`, `growCorners`, `mergeGrowth` | Sharp sheets, additions per sheet, final loops and contributors |
| 17–17a | `heights`, `anchors`, `refine`, `membrane`, `clearTerrain` | Boundary elevations and pins, constrained mesh, solved and checked faces |
| 18 | `trackDetails`, `markings`, `structures`, `railings` | Track, paint, foundations, bridge members and eligible guards |

Use `EngineScene::routeStatistics().stages` to compare builds, hits and result revisions by `Stage`. `invalidateRouteStage` changes the calculation version without changing the displayed control values. The offline tests replay growth from a saved sharp union and compare incremental edits with cold builds.

### Background placement checks

The workers read the terrain and source tiles through immutable handles. Each layer has three execution lanes. When a lane finishes, it claims the closest eligible unclaimed tile using the current camera position. A missing input only blocks work within its influence. Movement changes eligibility without evicting cached CPU results. Completed replacements take over when ready. Under memory pressure, eviction starts with distant off-camera results.

The offline `route_ground` test blocks the worker before placement and runs eight foreground scene and vehicle updates. It checks that one request stays pending, that F8 can remain off, and that stale results cannot replace current work. It also checks a one-road edit, a change to corner growth, and cache eviction. The test exercises the CPU scene pipeline. GPU presentation, audio continuity and the switch to replacement geometry have separate live checks.

Run `./tests/Inspect-RouteViews.ps1 -Capture` for the visible fullscreen daylight check with sound. Keep the simulator focused. The camera returns to the same overhead pose for each switch and moves between switches. The script records stage changes in `build/stable/route-views.err` and saves the simulator window as `route-views-<step>.png` when a view is ready. This is a functional check. Use the separate workshop measurement script for FPS.

The first interactive Release preview passed this check with `-Build build/curve-preview/Release -Capture` at 1920 × 1080 in fullscreen Vulkan with audio enabled. All four views used terrain revision 7. The updated preview captured all four views on revision 10 and returned to zero inspection vertices. The benchmark then reported a display, visibility or focus change, so the second run is useful for visual comparison only. The script exercises the same cycle as F8 through the test harness. In this preview, normal graphics, wheel contact and traffic still use the existing routes.

### Preload and worker timings

In the interactive route preview the main menu requests the full 750 m window as terrain arrives. The same full window is requested immediately during travel. The free-camera status shows the published radius. Run `tests/Test-RouteTravel.ps1 -Build build/route-review/Release` to check menu preload, a flight to another district, the enabled F8 modes and normal rendering.

### Progressive F8 inspection

Launch `Start-Route-Preview.cmd` from the repository root. Check for `ROUTE PREVIEW 8.7.3` in the free-camera status. Fly to a different district with the first F8 view selected. `CURVES BEFORE CONTACTS` shows the curve worker's uncut road and railway strokes across the loaded terrain, even under the active mesh. Press F8 again for rounded outlines, geometry status, GPU upload status and normal rendering.

A camera window covers the 750 m disk targeted for CPU geometry. Ready cells can triangulate and cache their sheets independently while other cells are still fitting curves or rounding outlines. The upload still combines matching paint and wheel support.

The curve worker publishes pre-intersection paths for every loaded district tile. The outline worker uses these paths through corner rounding within 1,000 m. `ROUNDED n/m` counts resident results among eligible route cells intersecting that disk. Waiting in the main menu gives all three workers a head start. Each cell covers 200 m square with a 50 m fitting margin. Missing terrain or memory pressure can keep the count below the total. Tested volumes and both outline views include the surrounding prepared cells. Inspect sharp and rounded contours before upload. Lowering terrain LOD or temporarily losing fine elevation must leave the high-detail route results visible until replacements arrive. The geometry worker reads the rounded cache and builds boundary heights, pavement, rails and other details within 750 m. A 64 m movement triggers overlapping replacement.

In full diagnostics, the triangulation map and F8 wireframe use the same set of indexed faces for each frame. Group faces into 100 m tiles by centroid. A green cell must contain drawable faces. A completed scheduling task or contact index alone cannot turn it green. Use the current complete fill, then retained meshes, then independent geometry cells for uncovered cells. Draw each cell once.

Split each 200 × 200 m outline cell into four independently claimed 100 × 100 m geometry tiles. The third worker uses this grid for processing, cache publication, F8 rectangles and rendering. Solve a connected sheet shared by siblings once. Use a 750 m radius for both CPU geometry and GPU uploads. Their readiness and retention remain independent.

Each geometry tile owns a 4 × 4 grid of 25 × 25 m collision buckets. Index a crossing triangle in every bucket it touches, preserving draw order. Use floor division at negative coordinates and assign exact boundaries to the positive side. Collision indexing requires no additional tile layer.

The third worker packs the pavement, rail details, markings, structures and wheel index into an immutable cell result. Offer all eligible cells in the 750 m display disk to the three nearest-first upload lanes, even while the combined 750 m solve is running. Publish its support and suppress its texture only after upload succeeds. Limit each geometry tile to its 100 m square. Keep the 50 m overlap for calculation. A complete window takes precedence over temporary cells where they overlap. Keep district traffic independent of these local uploads.

A batch is one layer's current set of eligible jobs. On the first scheduling pass after 100 ms, rebuild that set from the latest inputs. Recheck camera distance on every claim and handle new dependencies immediately. Never sleep until the next interval. Preserve active claims, finished cache entries and the previous compatible geometry throughout refresh. A previously omitted job can enter again when the camera returns.

Keep the 750 m geometry cache on the CPU for wheel contact and optional F8 triangulation. For normal rendering, select the nearest 750 m horizontally around the camera. Include boundary triangles, remap their vertex indices and select detail triangles for markings and fitted instances for sleepers, rail and bridge members. Refresh the selection after 16 m of camera travel or a change of publication. Clip fragments at the selected radius and use the original curved paint beyond it. Release distant GPU copies after the frame fence. Rebuild them from retained CPU data on return.

In F8, show a north-up tile map around the camera. Purple (UPSTREAM) means a necessary earlier result is missing. Grey (WAITING) means ready to claim. Orange (PROCESSING) means claimed. Green (FINISHED) means completed. Keep the camera grid visible even when the worker publishes no jobs for several seconds. Hollow cells have no confirmed workload and do not enter the counters. Preserve known waiting cells across a temporary empty handoff. A retained result stays green while its replacement is queued. Add an orange dot during active recalculation. Draw from the curve cache, prepared outlines and full resident CPU geometry even while another batch is being assembled. The curve view reads the curve worker. Tested volumes, sharp outlines and rounded outlines read the outline worker. Triangulation reads the geometry worker, including sheet triangulation and the support index. For overlapping jobs, processing takes precedence over waiting. For a first load, a tile is finished when all its contributing jobs for the displayed step have finished. The map shows worker state independently of GPU upload. Do not display queue numbers.

Fly across the district while work is pending, then reverse direction. Check that the nearest eligible cells get priority after the turn. Cells outside the outline disk should stop building, while completed pavement and wheel support stay available during replacement.

Fly across a crossing with F8 off. Move 70–100 m and wait for an upload. The original detail should remain visible while the next window builds. The `route_ground` fixture checks the shifted approach, separate worker threads, radial limits, normal mesh publication and a one-byte cache allowance. Set `ENGINE_TEST_ROUTE_TRACE=1` to see prepared-way reuse during overlapping solves.

The tile decoder can prepare provisional curves before adjacent tiles are available. Joined paths share their fitted knots and handles between district paint, routing and overlapping placement cells. A terrain change can require new heights and contact checks. An unchanged resolved sweep can reuse its sharp union.

The travel replay records `[stage-ready]` alongside `[travel]`. In the dense destination check for terrain curves with `local=0`, completed outlines with `fill=0`, and completed fill with `active=0`. The active flag tracks normal publication. The offline `route_ground` test also compares the first decoded road and railway bend to the joined district strokes over 9 km away, then exercises the enabled views during upload.

### Railing spacing and fixed railway crossings

`road_placement` checks equally spaced posts over a 10.6 m sloped bend, changes the ordering and subdivision of the pieces and checks a loop seam. It also checks a 2 mm terrain deficit on either side of a fixed railway plane, a short transition that previously inverted the road normal, and a complete crossing through both outlines and fill.

For the two cached areas that previously developed height spikes, run the following from the repository root in PowerShell. Timings enable the 750 m expansion. Check for the final `Preload ways` line and a successful exit in both runs.

```powershell
$env:ENGINE_TEST_ROUTE_TIMINGS='1'
$env:ENGINE_TEST_ROUTE_TRACE='1'
build/route-verify/Release/route_ground_tests.exe --workshop build/stable/route-local 47.4330 19.0430
build/route-verify/Release/route_ground_tests.exe --workshop build/stable/route-474678 47.4692 19.0769
Remove-Item Env:ENGINE_TEST_ROUTE_TIMINGS,Env:ENGINE_TEST_ROUTE_TRACE
```

### Timing procedure

Set `$env:ENGINE_TEST_ROUTE_TIMINGS='1'` for the two cached `--workshop` replays below. The first total measures the initial window, and the second measures the additional work for the larger window. These are elapsed times on the placement worker. They exclude scene startup and GPU upload. Clear the variable after the replay with `Remove-Item Env:ENGINE_TEST_ROUTE_TIMINGS`.

The following single Release runs used the original 2 m collider and 5 m transition to isolate the triangulation changes. The comparison combines spatial edge lookup, hashed adjacency and direct cavity fill.

| Replay | Triangulation before | Triangulation after | Worker before | Worker after |
| --- | ---: | ---: | ---: | ---: |
| Workshop 90 m | 178 ms | 57 ms | 1.22 s | 1.08 s |
| Workshop 250 m | 3,283 ms | 512 ms | 7.50 s | 4.83 s |
| City 90 m | 723 ms | 109 ms | 1.94 s | 1.14 s |
| City 250 m | 39,855 ms | 1,585 ms | 45.46 s | 6.76 s |

The 250 m city runs both produced 165 ways, 17,707 tested sections, 464 contact groups and 210,386 faces. The initial workshop run finished generation but its synthetic truck held the smaller publication. The timed harness now keeps that truck outside the upload area. The occupied crossing test exercises real wheel support separately.

With the full preload, 3 m total collider and 8 m transitions, a separate Release replay measured 1.54 s for the initial workshop window and 5.16 s for its expansion, including 0.59 s of triangulation. The city replay measured 1.64 s and 7.37 s respectively, including 1.63 s of triangulation in the expansion. A larger collider can change which surfaces touch, so face and contact counts from other settings are not reference outputs for these defaults.

For an offline replay of the workshop, put the original tile bytes in a directory with filenames `<zoom>-<x>-<y>.bin`. Use the 3 × 3 Terrarium neighbourhood around 15/18117/11467 and its z13 and z14 vector parents. With these files in `build/stable/route-local`, run the following from the repository root.

```powershell
build/stable/Release/route_ground_tests.exe --workshop build/stable/route-local
build/stable/Release/route_ground_tests.exe --workshop-default build/stable/route-local
```

The first command uses the V12 with a 3.3 m propeller. The second uses the default workshop setup. Both passed on the cached tiles with 17 ways and 16 displayed contact groups, including local folds. After removing the extra contact cutoffs the V12 capture contained 1,677 sections and 18,920 triangles. The default capture contained 1,666 sections and 18,898 triangles. Earlier captures used 64,021 and 63,618 triangles respectively. The traced V12 replay took about 3.5 s compared with 10.6 s before the changes. These are individual offline runs including scene setup.

Set `ENGINE_TEST_ROUTE_TRACE=1` for failure coordinates and the distances and directions of self-contacts. The regular offline suite creates its own crossing and checks the five F8 transitions, camera projection, support and terrain revision without a local tile cache.

To replay a reported F8 position, append latitude and longitude in degrees. Use the same tile layout centred on the camera. The first example uses the neighbourhood of 15/18120/11462. The second uses the workshop tiles. Each capture requires sharp outlines, rounded outlines and a nonempty triangulated drawing.

```powershell
build/stable/Release/route_ground_tests.exe --workshop build/stable/route-474678 47.4678 19.0752
build/stable/Release/route_ground_tests.exe --workshop build/stable/route-local 47.4330 19.0430
```

### Worker replay results

Run `./tests/road_placement/replay-windows.ps1 -Build build/stable` from the repository root with both cached neighbourhoods available. Each of the 43 cameras and both workshop configurations starts a fresh process. The script checks for incomplete curves as well as missing mesh or district data. It writes one log per run under `build/stable/route-replays`. Select a subset with `-Group District`, `-Group Outer` or `-Group Workshop`.

The three regression cases at the start of the sweep cover a short projected guide at 47.46780, 19.07400 and dense districts at 47.46840, 19.07520 and 47.46805, 19.07505. The latter two previously stopped on reaching 4,502 and 4,511 stations. The offline test also checks 25 parallel roads with caching disabled and injects an allocation failure on the worker. After memory pressure the next request uses the latest camera and disables optional cache copies for that build.

The 30 December 2026 Release replays required both a filled mesh and a complete set of traffic, structure, track and paint data. The counts below come from independent cold starts. Both workshop configurations produced 17 local runs, 20 contacts and 17,957 faces.

| Latitude | Longitude | Local runs | Contacts | Pavement triangles |
| ---: | ---: | ---: | ---: | ---: |
| 47.46780 | 19.07520 | 37 | 74 | 38,232 |
| 47.46785 | 19.07525 | 45 | 89 | 43,668 |
| 47.46775 | 19.07515 | 36 | 71 | 35,633 |
| 47.46780 | 19.07480 | 35 | 78 | 36,871 |
| 47.46750 | 19.07520 | 37 | 60 | 27,417 |
| 47.46790 | 19.07550 | 45 | 94 | 49,180 |
| 47.43300 | 19.04300 | 24 | 93 | 21,402 |
| 47.46780 | 19.07400 | 21 | 47 | 24,877 |
| 47.46840 | 19.07520 | 63 | 153 | 61,177 |
| 47.46805 | 19.07505 | 52 | 119 | 56,526 |

On 30 December 2026 all 33 initial replays and 12 additional outer positions completed with sharp and rounded outlines, filled pavement and district data. The trace reported no incomplete curve during initial terrain sampling or clearance. Across these overlapping windows the worker tested 116,904 sections and emitted 1,380,340 faces. These totals count repeated scenery once per run.

The longest synthetic bridge has both ends outside the local window. The worker indexes the existing terrain triangles along the full alignment, resolves the approach heights and only then extracts the local stations. The test compares wheel support at the same point before and after the camera moves. Another test evicts the fine elevation during a pending network update and reloads it at the same camera pose.

### Frame publication

Production and interactive builds use the same curve placement and terrain paint. Configure with `-DBUILD_TESTING=ON -DENGINE_ROUTE_PREVIEW=ON` for the extra replay fixtures and status text.

Three Vulkan upload lanes claim the nearest eligible district, 100 m tile or camera refresh through the same scheduler as generation. Each writes a private host-visible coherent allocation. The render thread polls completions after the frame fence and validates the result before publication. Completed cells can appear in any order. Sleepers and solid rail and bridge members use fitted prism instances for colour and shadows.

GPU residency covers the 750 m draw disk. A newer slice may cover an old one completely. The renderer retires obsolete buffers after the last frame fence, including buffers outside the disk or beyond its 256 coverage slots. A retained CPU mesh can be uploaded again on return. The daylight replay checks uninterrupted publication and matching paint cuts on consecutive frames.

The Release `route_ground` test splits the upload inside the first vertex, just before the indices and inside the final index. It compares all bytes to the worker result. A truck with the stock engine starts at 6 m/s on the lower crossing. For ten 1/60 s physics steps the test offers an incompatible bridge, checks forward movement and vertical speed, and compares each tyre height to the original packed triangles. Once clear, it checks the new graph, paint, support above and below the bridge and uninterrupted fine coverage through elevation eviction and a terrain LOD downgrade. This test uses host memory for the upload. The paint test separately covers overlapping roads on two levels, a railway, partial coverage and a full transport slot.

### Paint coverage checks

The offline slot test decodes two coincident primary roads with IDs 71 and 72. ID 71 spans two segments. Applying its coverage must leave ID 72 unchanged, and restoring the slot must reproduce the original transport words. The preview rebuilds the selected transport bins from the same decoded ways as the meshes. It uses way indices and fractional source stations because IDs and shapes can change between zoom levels. Tests cover a partial bridge, the separate railway, coincident routes and repeated restoration.

A separate Linux llvmpipe check ran the terrain shader's `transportation` function in a compute harness. It sampled a partial road, its uncovered continuation, a railway and a bridge over a second road at pixel footprints of 0.1, 0.5 and 2 metres. All three runs gave the same results.

| Change to the transport slot | Ground paint still visible at the four sample locations |
| --- | --- |
| Initial | All four |
| Publish the first road section | Continuation, railway, stacked roads |
| Publish the railway | Continuation, stacked roads |
| Publish the bridge | Continuation, lower road |
| Publish the lower road | Continuation |
| Evict all coverage | All four |

The Linux software Vulkan scene replay timed out before publication. The Windows Vulkan Release completed the daylight replay on 30 December 2026. Run `./tests/Test-RoutePaint.ps1 -Build build/route-verify/Release` from the repository root to record the PNGs and frame log. The script first forces process and device memory deferral on separate frames. The current check requires uninterrupted publication for four consecutive frames, followed by one terrain-only capture that retains all cuts. It does not force the renderer to evict a valid upload.

### Hidden Vulkan inspection

The interactive preview also completed the hidden F8 cycle with `ENGINE_TEST_WORKSHOP_COMPARE=routes` and `--engine-baseline`. The loader showed pending, then one placement supplied all four views on terrain revision 4. Peak solve scratch was 2,746,072 bytes. Returning to normal released the inspection CPU array and emitted zero inspection vertices. The GPU used the existing shared UI buffer on this run. An allocation enlarged for inspection retires at the frame fence. The offline streaming tests exercise late completion, unavailable data, memory deferral and recovery. Hidden runs do not establish visible frame rates.

### District traffic and retained windows

Run `./tests/Test-HangarExit.ps1 -Build build/route-verify/Release -Validate -FullDetail -RequireTraffic` to require traffic at the second turn as well as startup terrain, both exits, active audio and synchronization validation. Set `ENGINE_TEST_ROUTE_TRACE=1` to compare district lane counts with detailed local runs. The earlier preview used only the local mesh for planning and recorded zero vehicles across 1,359 samples.

The `route_ground` fixture plans a trip through a fitted local interval onto a distant tile without allowing a turn onto an overpass. It checks the destination against the 2 km straight-line rule. Camera tests visit an area behind the viewer and a more distant visible area, then lower the budget by one byte to force one eviction. They also check unchanged returns, changed vector content, reloaded equivalent inputs, cancellation and pinned publication.

On 30 December 2026 the full-detail preview completed both laps in 48.03 s with 1,580 samples, active audio and zero starvation. The second turn had 750 vehicles on terrain revision 2. The trace reported 6,587 road curves, 12,295 lanes and two or three local runs. It showed no placement or Vulkan validation failure. Peak local GPU usage was 1,101,721,600 bytes. WinHTTP reported 12156 twice. The local run records are `build/route-verify/district-flight.csv` and `build/route-verify/district-flight.err`.

The `curve-recovery` Release on 30 December 2026 used one completed job for all four F8 views on revision 4 and returned to zero inspection vertices. The hidden, muted run sampled a process peak of 2,191,331,328 bytes. This check covers the inspection workflow. Visible frame times and actual GPU memory pressure require separate runs.

The worker preview was run with `ENGINE_TEST_WORKSHOP_COMPARE=routes` and `--engine-baseline` on 30 December 2026. Its hidden, muted 1920 × 1080 Vulkan window started at local noon. The first request showed pending while terrain was loading. One completed placement supplied all four views on terrain revision 3. The volume, sharp, rounded and fill views emitted 46,548, 5,514, 5,886 and 94,167 inspection vertices respectively. Normal view emitted zero. The retained memory estimate was 28,027,296 bytes, including 4,295,043 bytes of active data. The sampled process peak was 2,201,554,944 bytes.

This run checks worker reuse and inspection draws. It cannot establish visible presentation rate, audio continuity or the production replacement. The benchmark logs the placement counters only on inspection state changes. The executable and local logs are under `build/curve-worker`.

The separate 48-second hangar exit flight used `ENGINE_TEST_HANGAR_EXIT=full`, `--engine-baseline --debug-fps` and the Khronos validation layer with synchronization validation enabled. Audio was muted. Both laps reached x below −40 m and above 30 m at full detail. The first turn used startup revision 1 with no traffic. The second used revision 2 with 750 traffic entries. The process peaked at 2,262,163,456 bytes and the GPU log reported a peak of 1,095,233,536 local bytes. Three WinHTTP 12152 errors appeared during streaming. The flight finished without a graphics validation error or a device loss. The audio checks in `tests/Test-HangarExit.ps1` remain outstanding.

The banked crossing in `route_ground` uses a 4% transverse grade and a road crossing the railway at about 63.4 degrees. The test measures 1,435 mm between running faces, 70 mm across each head and 75 mm of sleeper thickness. The bed lies 210 mm vertically below the running plane on open track. The crossing fills to that plane with zero nominal step. Tyre samples at 1 mm spacing must agree with the plane within 0.2 mm. The same test follows the terminating branch to both running faces of the through track.

## Span settings

`BridgeSettings` uses metres for distances and rise per horizontal metre for `maxApproachSlope`. A span shorter than 40 m horizontally uses a short arch with 1 m minimum underside clearance, a 0.8 m crown and at least 32 m for each approach where space permits. Longer spans use 10 m clearance, a minimum 125 m approach and a level centre. Both allow 0.75 m of structure below the wearing surface. A depression at least 6 m below both shoulders with horizontal width at most 80 m qualifies for a level valley bridge. Overlapping mapped, positive-layer, wet and valley intervals retain all their reasons and receive a single profile.

The placement worker reads these optional settings once at initialization. Set them in the shell that starts the simulator.

| Environment variable | Default | Meaning |
| --- | ---: | --- |
| `ENGINE_ROUTE_CORNER_RADIUS_M` | 2.5 | Fillet radius in metres from 0 to 20 |
| `ENGINE_ROUTE_BRIDGE_MAX_SLOPE_PERCENT` | 12 | Maximum approach slope in percent for both modes |
| `ENGINE_ROUTE_BRIDGE_APPROACH_M` | 125 | Minimum horizontal run on each side of a long span |
| `ENGINE_ROUTE_SHORT_BRIDGE_APPROACH_M` | 32 | Minimum horizontal run on each side of a short span |

With the default slope, the cubic transition for a 10.75 m rise on flat ground uses 134.375 m per side. Setting the slope to 8 uses 201.5625 m. The profile uses the available length if a source way ends too soon. In that case the peak grade can exceed the requested value to keep the ground and deck connected. The road placement suite measures both directions of travel, both modes, short and long spans and an adjoining approach way.
