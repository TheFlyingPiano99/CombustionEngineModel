# Curve placement rollout

The 31 December 2026 Windows Release (8.7.3) puts ordinary driving, the menu, free flight and F8 on the same road and railway pipeline. The default cache stores pre-intersection curves, rounded outlines and finished geometry. `ENGINE_ROUTE_LEAN_CACHE=OFF` adds diagnostic intermediates. `ENGINE_ROUTE_PREVIEW=ON` with testing enabled adds the interactive build marker and deterministic daylight fixtures. Neither switch selects a different pavement renderer.

The final radii are 1,000 m for rounded outlines, 750 m for geometry and 750 m for GPU selection. The short and long bridge height defaults are 1 m and 5 m respectively. Curves and district routing still cover the loaded terrain. The default F8 cycle ends with separate geometry and GPU status views. Grey GPU tiles are available, orange tiles are uploading and green tiles have a completed upload. Changing the short or long bridge height refits affected profiles. New settings can supersede an old mesh without camera motion.

## Shared scheduling and curve tiles

The scheduler checks the latest camera position and direction before it assigns waiting jobs. It groups eligible work by distance to the nearest edge in 100 m bands. Below 100 m, the nearest job wins even behind the driver. In each subsequent band, work intersecting the horizontal camera cone goes first, then distance decides. Turning reprioritizes pending work. Existing claims retain their owners.

Road and rail curves and paint now use zoom 14 work tiles. Each covers two by two zoom 15 elevation tiles. F8 shows four child centres per zoom 13 source tile. A way crossing a child boundary keeps one shared horizontal fit. Each stroke belongs to the child containing its midpoint and keeps its original marking phase. The final child merges the page in source order before testing level crossings. Downloads and published textures retain their original sizes.

Building and vegetation workers use the same dispatch rules. Grass preparation, signs and crossing furniture each keep a separate pending set. The scenery workers also prepare disjoint instance batches for the next draw. A model can grow within its reserved slice without relocating other models. A CPU mirror identifies unchanged blocks of 128 instances.

## GPU residency and transfer

Three Vulkan upload lanes claim work from the same camera-aware scheduler as geometry generation. A lane owns one district, tile or refresh at a time. The scheduler replaces unclaimed jobs when the camera turns, moves or the eligible geometry changes. Each lane selects a 750 m slice, builds its compact vertex, index and instance data, then writes a private host-visible coherent Vulkan allocation. Memory admission and allocation are serialized. The lanes do not submit commands to the graphics queue.

The upload worker bounds groups of 256 triangles or 128 prism instances. The camera tests these bounds and batches consecutive visible groups. The worker also records consecutive shadow casters within the same upload. Ground-only uploads skip light selection entirely. On mixed tiles, each light intersects its visible groups with the caster ranges. This keeps raised decks and rails, girders, guards and piers while omitting ground surfaces, paint, ground rails and all sleepers and clips. Refreshes can reuse one retired buffer from the same active district after its frame fence signals. The renderer releases the spare when the district leaves the view or changes, or when device memory runs low. Set `ENGINE_TEST_ROUTE_REFRESH=1` to log large refresh times and buffer reuse without tracing the geometry solver.

After the previous frame fence, the render thread consumes completed transfers, rechecks their sources and updates the draw list and coverage together. Obsolete allocations are released by a retirement worker. The 750 m disk, the camera far clipping plane, superseded revisions, full coverage by a newer district and the 256 GPU coverage slots govern GPU residency. CPU cache pressure is separate. A missing GPU slice does not qualify as an uploaded district. The shader restores terrain paint where the current frame has no uploaded owner.

The offline route release test counts eligible triangles before any light frustum tests. The dense junction excludes all 14,183 route triangles. The parallel railway bridges retain 96,344 of 290,558 triangles and exclude all 6,584 fitted sleeper sections. These counts describe the fixture geometry. Frame time also depends on camera position, light coverage and GPU load.

The earlier matched single-lane comparison had 83,340 destination pavement faces before and after instancing. Fitted prism instances for sleepers and other solid members reduced the upload from 307,256,536 to 47,983,576 bytes and worker elapsed time from 1,200.60 to 232.05 ms. The 1 km CPU replay retained 292,306 instances in 32,738,272 bytes, including 88,956 sleeper sections, compared with 463,012,704 bytes for expanded vertices. These figures measure instancing. They do not measure scaling from one to three lanes.

## Verification outside the performance runs

The final 8.7.3 focused checks passed for road placement, route ground and Vulkan forward lighting. The route ground test includes tangent and excluded footprints, horizontal and vertical far planes, upload status transitions and bridge defaults. The river fork now checks the joined elevation against configured clearance plus girder depth.

The following earlier tests used a 500 m GPU radius and a 10 m long bridge default. The 8.7.1 Release passed all seven CTest targets in 212.90 s with two test slots. These were `road_placement`, `route_ground`, `route_release`, `scene`, `terrain_cache`, `forward_plus` and `workshop_ui`. The lane regression filled three workers, changed eligibility while they were occupied and released one. The new closest job completed before older work, with no stale or duplicate claims.

The hidden daylight replay produced all 12 fixture images. Across five low views, none of 4,800 sampled pixels showed ground through the pavement. The full-detail hangar flight crossed both exits on each of two laps and used streamed terrain on the second turn. Vulkan synchronization validation reported no errors. Sampled local GPU use peaked at 1,120,006,144 bytes. The flight did not require traffic. These runs overlapped compilation and do not establish frame rates.

The 8.7.2 route-ground regression passed in isolation and later failed its refresh check while another simulator ran. The same test has an eight-second polling limit. The failure message did not distinguish a timeout from an invalid result. The subsequent 8.7.3 run with no interactive simulator passed in 17.76 seconds. The 8.7.1 daylight pressure probe also failed to observe both forced memory deferrals in one run. That probe counted an early tile as the district and stopped capturing before the district handoff. The [pressure probe](../../src/render/pipeline/README.md#route-uploads) now waits for district publication and counts completed deferrals. The two benchmark windows remain unchanged.

The 750 m workshop replay exposed a second failure before GPU admission. A through track moved 3.27 m during turnout fitting. Moving only the branch tip left a rail seat outside the triangulated bed. The final fit now distributes the shift along the branch, retaining the original sleeper dimensions, rail gauge and support checks. In the daylight rerun with Vulkan synchronization validation, independent host and device pressure each deferred the district once. Frame 288 had 65,534,128 bytes pending and zero paint cuts. Frame 289 published 108,860 faces and 3,369 cuts. The next three frames retained the cuts before the terrain-only readback. These frames verify publication timing.

## Visible measurements

The [reference run](curve-placement-baseline.md) used the same RTX 3050 Ti Laptop GPU and 1920 × 1080 native fullscreen. Both used mailbox, three images, no pacing, noon, live audio and the fixed comparison views. The current monitor reported 120 Hz versus the reference's 60 Hz. FPS counts successful presents. The driver may replace mailbox frames before scanout. Two WinHTTP 12156 errors occurred at startup. The measurements do not isolate the effect of this change.

The cold trace spent 33.52 s in its first frame and missed the workshop interval. The next 44 s trace completed both intervals before the district traffic graph became active. With no traffic yet, the workshop measured 29.434 FPS over 441 frames and outside measured 40.559 FPS over 608 frames. Their p95 / p99 / worst frame times were 47.199 / 120.582 / 486.439 ms and 26.529 / 29.438 / 172.208 ms. Neither window recorded a device underrun. Peak paged bytes, working set and sampled Vulkan local use were 3,202,764,800, 2,118,533,120 and 1,147,334,656 bytes. The separate panel run passed all console, desk and radio handoffs with 165, 181 and 168 selected frames, 174 with no selection and 409, 448 and 460 reused frames. It recorded one audio underrun at shutdown.

The following trace compares the first completed 8.7.1 run with the recorded baseline. It includes startup work. The baseline had 750 traffic residents throughout, so these changes do not quantify a like-for-like rendering regression.

| View | Baseline FPS | Startup FPS | Change | Dynamic vertex bytes | Panel bytes/frame | Mean build / setup / traffic / machinery / effects / panel copy / record and upload / GPU ms |
| --- | ---: | ---: | ---: | ---: | ---: | --- |
| Workshop | 38.389 | 29.434 | −8.955 | 10,486,642,020 | ≈627,000 | 22.30 / 6.89 / 0.00 / 6.59 / 2.15 / 0.72 / 4.22 / 19.02 |
| Outside | 83.187 | 40.559 | −42.628 | 3,409,435,392 | ≈118,000 | 2.73 / 0.02 / 0.00 / 0.02 / 0.02 / 0.75 / 1.10 / 21.55 |

The reference already missed 60 FPS in the workshop and reported 22 device underruns at shutdown. The outdoor view had exceeded 60 FPS. Relative to the reference, the startup trace increased mean GPU time by 6.94 ms inside and 11.48 ms outside. Peak working set rose by 1,069,707,264 bytes. The outdoor loss and memory increase warrant controlled profiling.

The optional `-WaitForTraffic` comparison waits for 750 residents before timing the camera views. The startup trace above did not meet that condition. A fully loaded repeat on the final 750 m GPU radius remains outstanding.

## Native live windows

The [live continuity protocol](../engines/live-stability.md) uses 30 seconds of warmup and three consecutive 120-second windows for each predictive workload. Both workloads use live audio, native fullscreen and adaptive scenery. Frames below 60 FPS, skipped simulation time or missing traffic can each fail qualification. No listening verdict was supplied.

| Workload and end time | FPS | p95 / p99 / worst frame ms | Misses | Simulation deficit s | Dispatch p95 ms | Minimum queue ms | Device underruns |
| --- | ---: | --- | ---: | ---: | ---: | ---: | ---: |
| Road 150 s | 35.76 | 37.01 / 44.66 / 209.83 | 4,283 | 0.226 | 25.85 | 50 | 0 |
| Road 270 s | 25.99 | 44.26 / 58.44 / 420.50 | 3,120 | 0.420 | 31.00 | 50 | 0 |
| Road 390 s | 26.06 | 41.48 / 49.81 / 140.87 | 3,127 | 0.079 | 28.33 | 62.5 | 0 |

All three driving windows failed. Traffic first appeared at 86.33 s, after publication of a 28,256,544-byte district with 52,788 pavement faces. Traffic reached 250 residents at the adaptive detail floor of 0.2. The road solver reached 500 µs steps and skipped 2.191 s cumulatively. There were zero device underruns or starvation events, but the vehicle channel bridged 23,184 samples at 24 kHz (0.966 s). This is not a clean listening result.

Both stand attempts started in native visible fullscreen with audio. The renderer aborted on a desktop focus, visibility or display change after about 7 s and 63 s. The second trace reached 250 traffic residents. The continuity analyzer reported **incomplete** for the stand windows ending at 150, 270 and 390 s. None is a pass. No simulator was forcibly closed and the desktop focus checks stayed enabled.

## What remains slow or unverified

- **Generation latency.** The 8.7.2 synchronization-validated trip reached a 750 m district and a traffic graph in the main menu at 23.00 s. The camera jumped to the dense district at 12 s on the travel clock. The first recorded destination cell upload followed the 36.24 s sample, about 24 s after the jump. There were 86 cell uploads before the combined publication, which was current by 83.60 s. The five-second generation goal remains open. The trip overlapped compilation and part of an interactive session, so it cannot establish a controlled improvement or regression from the old radius.
- **Where the time went.** The combined 750 m worker reported 66.26 s. The longest individual timings during the destination solve were 27.55 s for curves, 26.61 s for district preparation, 11.82 s for transitions, 9.20 s for bridges and paint, 7.20 s for rounding, 6.72 s for details and 3.76 s for triangulation. These wall times overlap across lanes and include waits. They cannot be summed or interpreted as exclusive CPU time. Separate queue delay, dependency waits, thread CPU and repeated curve work on a quiet machine before choosing the next optimization.
- **Upload stutter.** The 47,310,792-byte destination buffer took 664.64 ms on an upload lane. All 83,283 pavement faces remained present across curves, rounded outlines, geometry status, GPU status and normal rendering. A worker duration does not measure a frame stall. Correlate allocation, host writes, frame fence waits, coverage changes and draw submission with individual slow frames. A combined district is still one claim. Three lanes can transfer independent sources in parallel but do not divide that single upload. No matched test isolates the speedup of three lanes.
- **Audio and desktop conditions.** The muted travel replay recorded 136 device underruns. This is diagnostic information only. The visible workloads must be evaluated separately. Repeat the comparisons with matched refresh, terrain cache, traffic, audio and no competing simulator or compiler. Live listening is still unverified.
- **Latency versus retention.** Determine how much working memory the retained CPU meshes, compact instances and temporary geometry require over extended travel. Measure return trips separately from first visits. A GPU retirement alone should require only a re-upload. It should never force regeneration of the cached CPU tile.

## Reproduction

The final interactive executable is `build/route-verify/Release/PassingThrough-8.7.3.exe` (SHA-256 `8DAE983B8149C1E4D465C58E964C7428DAA7C24C1E2E280533C586F60828244A`). Use the matching shader build. This revision increases the coverage table to 256 slots, tests each source against the 750 m disk and camera far plane, and removes retired GPU entries while retaining CPU geometry. The final focused checks do not replace the longer qualification runs.

The earlier 500 m upload replay used `build/route-verify/Release/PassingThrough-8.7.2.exe` (SHA-256 `2438C75D9A03C33947F668C3C33012CFA77B51CC95DDEFE351E499AB16A22845`). The separate production build was configured from a clean directory with testing off and rebuilt after the radius and F8 updates. Run from the repository root with the desktop free for the visible workloads.

```powershell
ctest --test-dir build/route-integration -C Release -R '^(road_placement|route_ground|route_release|terrain_cache|forward_plus|scene|workshop_ui)$' --output-on-failure
./tests/Test-RouteTravel.ps1 -Build build/route-review/Release
./tests/Test-RoutePaint.ps1 -Build build/route-review/Release
./tests/Test-RoutePaint.ps1 -Build build/route-review/Release -Cases
./tests/Test-HangarExit.ps1 -Build build/route-review/Release -Validate -FullDetail
./tests/Measure-WorkshopViews.ps1 -Build build/route-review/Release -Trace -Name repeat
./tests/Measure-WorkshopViews.ps1 -Build build/route-review/Release -Trace -WaitForTraffic -Name repeat
./tests/Measure-WorkshopViews.ps1 -Build build/route-review/Release -CyclePanels -Name repeat
```

See the [live measurement commands](../engines/live-stability.md) for driving and stand workloads. Use the same executable for both.

## Rollback verification

The reference is commit `f867504a6c311591a6ababc466807e3ca0483494`. Exporting that revision with `git -c core.autocrlf=false archive` to an isolated build directory and checking every extracted Git blob against the commit tree reproduced all 615 tracked files byte for byte. The export contains the previous road builder and no curve capture implementation. No working tree files were reverted. For rollback, build that source revision in a separate clean tree. The existing stable executable has since changed and its SHA-256 differs from the recorded baseline. This verifies source restoration only, without claiming byte-identical binaries or a repeated baseline performance run.
