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

For comparison with real OpenFreeMap transportation and water features, these local Budapest MVT extracts are preserved separately in the ignored build cache. They are optional and have no bearing on the offline test result. Check them with `Get-FileHash build/landing-13-4529-2865.bin,build/landing-13-4530-2865.bin` before using them. A fresh provider response may differ.

| Cache file | SHA-256 |
| --- | --- |
| landing-13-4529-2865.bin | 5447A313E30E13C7BE097F34E16A678EA16D21B82116E89FF7DA2198FE0ED2DD |
| landing-13-4530-2865.bin | CB639EDCC42AB69B1EBCE26627C0E1909518D4B7BF88AEB5ECDCC525BC59FCFA |

Use `./build/stable/Release/road_placement_tests.exe tests/road_placement build` for the additional two-tile replay in both orders. These general map inputs yielded 3,717 road polylines, 90 railway polylines and 18 water features. Fine-only streets and turnouts are covered by the synthetic vector tile tests.

## Terrain and curve settings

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

The constrained mesh defaults to 1.5 m maximum edge length. A single scan places staggered rows at a pitch of 75% of the edge limit, skipping sites near fixed edges. Local Delaunay updates preserve the constraints. A proposed diagonal through an existing pin leaves the original pair of triangles in place. One cut list handles remaining overlong diagonals. The final audit checks edge lengths and coverage.

Coincident endpoints on the same sheet share a pin. The cleared rim determines boundary height. Inside the sheet a rail pin takes priority over road guides, and equal-priority endpoint contributions share their mean height. A guide whose endpoints project onto one rim pin is already represented. Distinct short guides retain both ends.

The membrane uses linear finite elements with signed cotangent weights. A direct sparse LDLᵀ solve eliminates free vertices in minimum-degree order and back-substitutes once. It stores each eliminated row as packed coefficients and releases its map nodes immediately. The maximum absolute free-row residual must be at most 1e-8. A failed solve leaves the input heights unchanged.

Before triangulation, test every outline segment against existing terrain. Apply one combined curve correction where needed, including a 3 mm allowance for the change in the fitted plane, and check the new boundary. Once the boundary clears, test the vertices of each overlap between solved and terrain faces. Interior penetration above one micrometre produces lower bounds on the affected free vertices. Apply their maximum at each vertex once and verify every face again. Record any unresolved geometry on loaded terrain as an implementation defect.

The second union is scoped to the original connected sheet. For an enclosed hole the preview uses a conservative disk-fit test. It can close a void when the width, height or area is too small to hold the configured disk and no independent way occupies it. Compare the same 6 m square hole with a 2.5 m and a 3.5 m radius. The first leaves an island and the second closes it. Repeat with a separate way inside at the same level and 6 m higher. Both must retain a gap.

The placement test perturbs all free heights, checks a sloping plane to 0.000001 m at three spacings, and checks decreasing error against the harmonic field `x² − y²` as both the boundary and interior are refined. The island test measures missing and excess area independently of the wheel query.

## Reading the inspection views

The tested volumes show contacts before the approaches change height or bank. The outlines and fill use the final contact extents on those same traversals. The extruded rectangles determine contact. No width-based minimum length, angle cutoff or lateral dead band applies. The placement regressions check that a 3.99 m shared run stays shared after levelling opposite grades, a grazing bank contact can disappear after alignment and a raised approach stays separate from a nearby overpass. All three must reach triangulation. Only contacts supported by both sweeps may join routes.

The [placement and crossing drawings](../../docs/world_generation/curve-placement.svg) show the four stages schematically. Run `tests/Inspect-RouteFill.ps1` after building the Release tests to render the actual offline fork and upper deck from above and beside them.

| F8 cycle | What to check |
| --- | --- |
| Tested volumes | Cyan roads and violet railways show the full 2 m extrusion after bank and bridge adjustments. Orange diamonds mark confirmed contacts before refitting. A centre dot identifies a loop crossing. Hollow diamonds show local folds where a single bend overlaps its inside edge. An orange line follows a shared interval. |
| Sharp outlines | Cyan outer boundaries and yellow holes trace the planar union. Check for an unbroken approach and the absence of internal seams. |
| Rounded outlines | Compare the final merged loops from the same camera. Small internal gaps may close. Check that larger islands and unrelated passages stay open. |
| Triangulated fill | Light edges show the actual diagonals on the solved, shaded faces. Look from the side to distinguish two stacked levels. |
| Normal | Finished graphics return. Camera movement, tyre support and routing continue throughout the cycle. |

During play or free flight, press F8 once per row. While the placement worker prepares a matching capture, the label reads **Pending** and the ordinary scene remains visible. **Unavailable** indicates that the selected stage could not be produced. A failed surface can still have a valid volume capture.

### Editing placement at a fixed camera

The **Placement** panel appears on the left in each F8 view. Click its heading to collapse it. Click **−** or **+** for one step. Click a value to replace it, then press **Enter** to apply or **Esc** to cancel. A rejected entry leaves the current request intact. The step numbers refer to the [placement algorithm](../../docs/world_generation/road_placement_algorithm.md).

**Requested** shows the session settings. **Shown** follows the geometry on screen, including while a worker, upload or wheel contact delays a replacement. **Deferred** indicates resource pressure or a wheel contact that would change level. Leaving and reopening inspection keeps the settings. Session edits do not change the startup environment.

| Step | Control and default | First operation to repeat |
| --- | --- | --- |
| 5 | Road bank 9.8%, railway bank 10% | Limit frames for the edited mode |
| 7 | Lift 5 m each way | Smooth the measured penetrations |
| 8 | Short approach 32 m, long approach 125 m, road and rail slope 12% each | Fit applicable bridge profiles |
| 9 | Total collider height 2 m (up to 1000 m) | Extrude 1 m along each direction of the local up-vector at the default |
| 14 | Transition 5 m each way | Fit the intersection constraints |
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

The worker receives read-only handles to the drawn terrain and source tiles. Once it has indexed the local triangles it releases the terrain handles. A single job builds a 90 m half-width window. Moving up to 30 m along either axis reuses the result while its inputs are unchanged. Reopening F8 uses the same result. A new job can reuse the terrain index within 45 m of its centre, the decoded network, and unchanged curves. The default cache allowance is 32 MiB. Active geometry can remain visible when the cache allowance drops to zero.

The offline `route_ground` test blocks the worker before placement and runs eight foreground scene and vehicle updates. It checks that one request stays pending, that F8 can remain off, and that stale results cannot replace current work. It also checks a one-road edit, a change to corner growth, and cache eviction. The test exercises the CPU scene pipeline. GPU presentation, audio continuity and the switch to replacement geometry have separate live checks.

Run `./tests/Inspect-RouteViews.ps1 -Capture` for the visible fullscreen daylight check with sound. Keep the simulator focused. The camera returns to the same overhead pose for each switch and moves between switches. The script records stage changes in `build/stable/route-views.err` and saves the simulator window as `route-views-<step>.png` when a view is ready. This is a functional check. Use the separate workshop measurement script for FPS.

The first interactive Release preview passed this check with `-Build build/curve-preview/Release -Capture` at 1920 × 1080 in fullscreen Vulkan with audio enabled. All four views used terrain revision 7. The updated preview captured all four views on revision 10 and returned to zero inspection vertices. The benchmark then reported a display, visibility or focus change, so the second run is useful for visual comparison only. The script exercises the same cycle as F8 through the test harness. In this preview, normal graphics, wheel contact and traffic still use the existing routes.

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

The isolated `ENGINE_TEST_WORKSHOP_COMPARE=routes` replay uploads up to 2 MiB per frame. The worker packs markings, track details and structures separately from the contact triangles. The renderer submits the completed buffer identity before the next scene build. After terrain updates, the scene validates the candidate and compares all four wheel contacts before changing the traffic input, support, F8 snapshot and paint coverage. The renderer switches buffers after the previous submission retires. Normal driving stays on the existing renderer until the release checks and cutover.

The Release `route_ground` test splits the upload inside the first vertex, just before the indices and inside the final index. It compares all bytes to the worker result. A truck with the stock engine starts at 6 m/s on the lower crossing. For ten 1/60 s physics steps the test offers an incompatible bridge, checks forward movement and vertical speed, and compares each tyre height to the original packed triangles. Once clear, it checks the new graph, paint, support above and below the bridge and withdrawal on elevation eviction. This test uses host memory for the upload. The paint test separately covers overlapping roads on two levels, a railway, partial coverage and a full transport slot.

### Paint coverage checks

The offline slot test decodes two coincident primary roads with IDs 71 and 72. ID 71 spans two segments. Applying its coverage must leave ID 72 unchanged, and restoring the slot must reproduce the original transport words. Tiles without source IDs still use the geometric match by mode, level, direction and position.

A separate Linux llvmpipe check ran the terrain shader's `transportation` function in a compute harness. It sampled a partial road, its uncovered continuation, a railway and a bridge over a second road at pixel footprints of 0.1, 0.5 and 2 metres. All three runs gave the same results.

| Change to the transport slot | Ground paint still visible at the four sample locations |
| --- | --- |
| Initial | All four |
| Publish the first road section | Continuation, railway, stacked roads |
| Publish the railway | Continuation, stacked roads |
| Publish the bridge | Continuation, lower road |
| Publish the lower road | Continuation |
| Evict all coverage | All four |

The compute check isolates the terrain paint pass. A separate hidden test executable allowed software Vulkan on Linux for a synthetic crossing with a flat DEM. The 640 × 360 replay timed out before the first frame. At 320 × 180 the first frame took 290.939 s and the worker reported a 3,204-vertex mesh. The 330 s timeout expired before the renderer logged publication. Consecutive daylight frames from the scene renderer during upload and eviction remain required for task 8.3.

### Hidden Vulkan inspection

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
