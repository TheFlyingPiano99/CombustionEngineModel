# Railway services

This mixed service represents Prussian practice around 1913–14. The FBX files are original models. The Blender studies show the [assembled engine](screenshots/rail-t93.jpg), the [coach and freight stock](screenshots/rail-stock.jpg) and the [station and platform](screenshots/rail-station.jpg). The station is an original period design. The two clock faces follow the service clock, including its UTC offset. The entrance apron bridges the gap between the curved platform and the upright hall. The shelters leave the double doors clear.

| Catalogue | Prototype | Length over buffers (m) | Width envelope (m) | Height (m) | Axles from centre (m), positive forward | Working mass (t) |
|---|---|---:|---:|---:|---|---:|
| rail-t93 | Prussian T 9.3, Halle 7081, 1′C | 10.70 | 3.10 | 4.20 | −2.75, −1.10, 0.55, 3.25 | 56.9 |
| rail-c3 | Prussian third-class C3, six compartments | 12.30 | 3.12 | 4.28 | −3.75, 0, 3.75 | 17.7 |
| rail-a2 | DWV A2, covered with raised brake cabin | 9.60 | 3.10 | 4.265 | −2.25, 2.25 | 9.7 |
| rail-a1 | DWV A1, open | 8.80 | 3.12 | 2.253 | −2.00, 2.00 | 9.8 |
| rail-a4 | DWV A4, stake with handbrake | 12.20 | 3.10 | 4.265 | −3.25, 3.25 | 11 |

## Inspect a train

Open the field atlas from the Tab inventory or press M in free flight or aboard a vehicle. A teal steam locomotive marks the active service. The red station halls mark scheduled stops and other matched stations. Hover over a station for its name. Drag to pan and use the wheel to zoom.

Click the locomotive icon to lower the map and glide toward the train. The camera follows the same engine through curves, stops and reversals. The dispatcher continues to run the service. Inspection provides no driving, switch or recovery controls.

Press Esc during the glide or while following to fly freely from the current view. Press C to return to the vehicle or workshop. If the service ends, the camera releases into free flight.

## Sources and interpretation

* The [T 9.3 works elevation](https://commons.wikimedia.org/wiki/File:Pr_T9.3_Konstruktionszeichnung.jpg) specifies the 1,650 + 1,650 + 2,700 mm axle intervals, 1,350 mm drivers, 1,000 mm leading wheel, 2,500 mm boiler centre, 4,200 mm overall height and 450 × 630 mm cylinders. The [photograph of Halle 7081](https://de.wikipedia.org/wiki/Datei:WP_Preu%C3%9Fische_T_9-3_-_Halle_7081.jpg) informs the open cab, steps, coal bunker, pipework and tank plate. Use the [class data](https://de.wikipedia.org/wiki/Preu%C3%9Fische_T_9#T_9.3) for the loaded and adhesive masses, pressure, speed and indicated power. The axle group's offset, rod length, valve linkage and tank outline are scaled estimates. The livery is an interpretation.
* The [C3 preserved at Heilbronn](https://commons.wikimedia.org/wiki/File:Preuss_Abteilwagen_C3_P9030010.JPG) shows number 1254, six third-class doors, the small end cabin, clerestory, step board and unequal window spacing. The C3 dimensions and mass are simulator estimates. The car is not a measured restoration of 1254.
* The [covered wagon in Röll's railway encyclopedia, Fig. 1](https://de.wikipedia.org/wiki/Datei:Zeichnung_Gedeckter_G%C3%BCterwagen_Deutscher_Staatsbahnwagenverband_aus_R%C3%B6ll_Eisenbahnenzyklop%C3%A4die.png) gives the brake cabin, 8,300 mm underframe, sliding door, 3,495 mm roof, wheelbase and 9.7 t tare. The A2 omits the diagonal end reinforcements added in the 1930s.
* The [DWV type descriptions](https://de.wikipedia.org/wiki/G%C3%BCterwagen_der_Verbandsbauart) give the A1 and A4 lengths and wheelbases. The A1 has metre-high walls and twin doors spanning 1.5 m. The A4 has 18 wooden stakes and a pointed underframe truss. Its cabin uses the A2 pattern. Secondary fittings, width envelopes and A1/A4 masses are estimates.

## Mechanical drawing conventions

Use metres, +X towards the smokebox, +Y left and +Z up. The engine's main rod runs from the middle coupled axle to the crosshead. The outside Heusinger gear uses a simplified return crank, rocking link, radius rod and combination lever. The driving pins are quartered. The slide is constrained to its guide, accounting for the lateral and vertical offset to the actual wheel pin. The cylinder-force estimate uses 85% effective pressure, a 12 bar boiler, 323 kW cap, 45 t adhesive weight and 65 km/h limit.

Use metre-diameter wheels on unpowered vehicles. All ends have side buffers centred 1.05 m above rail level at ±0.875 m and a central screw link. Through-piped automatic air braking across the entire consist is a gameplay assumption. Early DWV wagons also ran with handbrakes alone or unbraked. The straight clearance check reserves 1.65 m either side and 4.4 m above the running plane. The deck is 1.23 m above rail level.

## Track generation

The original route generator owns the rail fit whether or not ENGINE_RAILWAY is enabled. Both streaming and local placement sample the shared curve. The top inside edges of the two rail heads lie 717.5 mm either side of the centre along the banked lateral axis. The gauge check cuts both inner triangle edges with the plane normal to travel, including between vertices on an S-bend. The target is 1,435 mm with a 1 mm mesh tolerance. The route_ground test also checks the 650 mm sleeper grid and flush crossing surface.

## Routing and worker ownership

The curve, placement and geometry workers keep their existing F8 responsibilities. Step 4 of [the original placement algorithm](world_generation/road_placement_algorithm.md) owns the fit. Local and district traffic products retain an immutable rail view alongside the road lanes. Only the turnout at the particular contact grants a diverging exit. A diamond remains a conflict without a turn.

A railway worker takes snapshots of those publications and advances in 1/120 second units. A newer camera sample replaces a pending sample while retaining its elapsed time. The scene can consume safety decisions independently of a finished drawing. A service retains the directed intervals used by the tail. Compare source identities and physical endpoints before accepting a new publication. If the source order reverses, reflect the source parameter and validate every selected exit. Withhold entry on a broken connection. The active service retains switch locks and crossing holds. A partial replacement of the network limits movement to the connected interval still confirmed around the train. The stopping target is five metres before an unknown exit. Both directions of a physical line use one section key. A pair of intersecting rail sources identifies a shared diamond conflict. The dispatcher requests exit space before entry and keeps a five-metre tail margin. A wreck retains its locks until recovery. The worker currently runs one scheduled service at a time. The dispatcher tests exercise competing movements with separate service IDs.

## Operating a service

The ordered stock entries in [services.xml](../assets/railway/services.xml) run from the positive end to the negative end. Repeat a model to add another vehicle. Set `reversed="true"` to face it towards the negative end. Keep at least one tank engine. Use a new service ID after changing wagon order because the saved cargo association uses the service and the one-based car position. The A1 and A4 support loose crates. Their deck frames follow the suspended body, including angular velocity at the load. A supported crate contributes 35 kg. The scene sends the full set of crate IDs and wagon assignments with a sequence number. The worker applies each change once and returns the accepted sequence, simulation tick, rejected IDs and close deck poses independently of GPU uploads. The scene alone integrates loose crates. When a deck leaves close range, the crate retains its last local pose and its weight stays on the train. Reattachment waits for a matching acknowledgement. A rejected wagon or a build with railway services disabled restores the crate on the ground at its last geographic checkpoint. Saves with rail cargo use version 2. Truck and boat saves retain version 1.

The speed is in m/s. A two-metre speed profile combines signed source speed limits and curvature. A sliding minimum covers the whole train and a forward and backward pass reserves braking distance in both directions. The stopping controller also accounts for grade, brake propagation and load.

Stop fractions increase along the bound line and locate the nominal centre of the train. In the demo each marker can move up to 60 m to find safe platform clearance. The platform modules follow the track at both ends of each metre. Berths avoid known conflicts, turnout hardware, bridges and tunnels. The clearance test sweeps a C3's axle chord and overhang along the proposed platform. It allows up to 400 mm of lateral offset with a 2.1 m platform setback. Departures use HH:MM:SS from the start of the repeating interval, with the configured offset in seconds applied to UTC. The return run reflects departures around the last stop. Dwell uses elapsed simulation seconds. The packaged service repeats every ten minutes, with a 12 s minimum dwell at Valmont, 14 s at Rosenau and 18 s at Lindenhof.

Click the lever within 12 m or press **Y** to operate the nearest stand. Blades travel 135 mm in 0.8 s. The tie bar, lever and quarter-turn target follow the throw. “Points locked by train” means the approaching train or its tail still holds the route. “Points already moving” means the previous throw must finish first. “Point detector failed” means the position cannot be confirmed and the train must wait.

A continuous 0.18 s of over 90% unloading on one side or lateral acceleration above 65% of the local normal gravity triggers emergency braking and loss of guidance. The detached wheelset follows the vehicle under gravity and coupler forces. Ground contact uses the local formation plane and sliding friction. This approximation omits collisions with scenery beyond the formation. Once stationary, press **Shift + Y** to rerail on a confirmed clear route. Nearby protected crossings must be closed and road traffic clear. The vehicle keeps its load and wheel phase.

Set `ENGINE_RAILWAY_SERVICE=live` before launch to run [live.xml](../assets/railway/live.xml). The default demonstration runs on its packaged timetable. In live mode the worker waits for three safely spaced sites on one reversible path. For a specific stop, add `station="node/1234"` or a way or stop-area relation ID to its XML stop. A blank selector takes the next compatible site. Live positions replace fractions when the service first binds. Later updates cannot move the occupied train. Clock changes affect scheduled departures, while minimum dwell always uses elapsed simulation time. After returning to the origin the next departure waits for the next repeat boundary. Use increasing times across midnight, such as `24:05:00`.

Station data © [OpenStreetMap contributors](https://www.openstreetmap.org/copyright), ODbL. The default Overpass endpoint is https://overpass-api.de/api/interpreter. Set `ENGINE_RAILWAY_OVERPASS` to an HTTPS interpreter URL to use another provider, or to an empty value for offline use. The provider queries a zoom-12 area, limits replies to 2 MiB, spaces requests by two minutes and caches successful responses in railway.sqlite for 24 hours. An expired response can be used after a failed download. The demonstration stops remain available when live records cannot be matched safely.

## Detail and exhaust

* Near stock uses suspended FBX bodies and independent axle frames. The solver advances at 120 Hz.
* Distant visible stock uses directional traffic atlas views. The reduced longitudinal solver advances at 20 Hz.
* Beyond the drawing radius plus the half-length and exit margin, one point advances along the retained path at 5 Hz. The service keeps its direction, timetable, load, braking state and travelled distance. The returning wheel phases include that distance. Normal travel skips per-car integration, plume construction and train uploads. A lateral acceleration estimate over 3.8 m/s² at the front, centre or tail promotes the train to a full wheel-load check. The worker stores up to 35 point samples covering seven seconds of motion, wind, fire and steam to rebuild the plume on return. Visible station and switch scenery can still draw separately.

A crossing keeps the last reported road clearance when scenery unloads. Its logical controller still performs the two-second warning and four-second closing cycle. An obstruction or an acknowledgement from a different network revision prevents entry until current clearance is confirmed. A manual closure remains independent of a train hold.

To reuse the plume, keep a `clouds::Cloud` per emitter. Supply a `clouds::Source` in metres with world-space origin, ejection velocity and wind in m/s, lifetime in seconds, initial width, heat, moisture, flow and colour. Call `advance(source, dt, far)` once per update. Use `rebase(transform)` to move the parcel history with a change of origin. Set flow to zero to let the existing parcels disperse. Call `mesh(source, far, surface)` to reuse an indexed surface. A transported transverse frame connects adjacent rings. The final quarter of each parcel's life tapers the radius and density.

The stack uses up to 96 twelve-sided rings, or 2,280 triangles. The reduced surface retains up to 24 six-sided rings, or 276 triangles. Four exhaust beats per driver revolution modulate the stack. Two drain outlets per cylinder alternate near the dead centres during low-speed starts. A separate safety plume lifts at 12 bar and reseats below 11.4 bar.

## Replaying the railway checks

Run the following from the configured build directory with railway traffic enabled. The station tests replay synthetic Overpass responses locally. They require no credentials or network access.

```sh
cmake --build . --target railway_tests railway_scene_tests railway_gpu_tests fbx_model_tests scene_tests
ctest --output-on-failure -R '^(railway|railway_scene|railway_gpu|fbx_models|scene)$'
```

* `railway` checks the same return schedule at 120, 20 and 5 Hz. It also checks a 32-vehicle brake application, load transfer, derailment, recovery and a delayed return across midnight.
* `railway_scene` checks both point settings, station groups, cache expiry, a broken connection, stale gate reports and repeated camera returns after an unseen reversal. Set `ENGINE_RAILWAY_CAPTURE` to an existing directory to save the worker's raw `SceneVertex` triangle lists. They contain the train, station, point hardware and plumes. The renderer adds terrain, rail surfaces, traffic cards, shadows and light beams separately.
* `fbx_models` checks dimensions, required parts and atlas source meshes. `scene` checks directional views after a wagon repaint.

The worker uses three 9 MiB mapped ranges for moving geometry and two 7 MiB ranges for stationary geometry. Multiple draws share a range for platforms and seated turnouts until the network, visibility, names, marker positions, lighting or switch settings change. Clock hands and moving linkages stay in the moving batch. A turnout that cannot fit in the stationary range stays in the moving batch as a complete unit. A slot held by an in-flight frame cannot be rewritten. When all slots are leased the worker skips the new visual update and still publishes safety decisions. On a single graphics queue the worker writes coherent vertex memory directly. A dedicated transfer family adds a device-local copy of the ring. Concurrent buffer sharing lets the two families read and write different ranges. The worker submits dirty ranges on its own queue and polls a fence before publication. A binary semaphore makes the writes visible to vertex input on first use. Both the scene revision and the device generation must match. The worker reuses its CPU triangle storage between frames.

The district replay in `railway_scene` runs the packaged schedule and a separate replay with synthetic station records published after startup. A motorist crosses first. A delivery driver follows the route planner's itinerary, stops at the barrier and finishes after release. A separate stress case runs a second train through the same dispatcher, injects a lateral overload on a loaded A4 and holds all three upload leases. It checks diamond protection, refusal of unsafe recovery and resumption after clearance. The second train is a test fixture. The game still dispatches one scheduled consist.

## Measuring railway frame time

Run the Release game with `ENGINE_TEST_HANGAR_EXIT=full` and `--engine-baseline --debug-fps` to record a 48-second camera replay at local noon. Set `ENGINE_TEST_HANGAR_EXIT=night` for the same full-detail route at 22:00 local time with vehicle lights. Repeat with `ENGINE_TEST_NO_TRAINS=1` to skip the scheduled train worker and its uploads while retaining track generation and road traffic. This switch applies only to baseline runs. Unset it for subsequent railway measurements.

For a loaded comparison, set `ENGINE_TEST_WORKSHOP_COMPARE=loaded` as well. The comparison waits for 750 traffic residents and prints a `[comparison-start]` timestamp. The outdoor measurement covers seconds 28 through 43 relative to that timestamp. Omit `--debug-fps` for normal rendering costs. Each `[comparison]` line reports average FPS and the 95th and 99th percentile frame times in milliseconds. Use a separate diagnostic run for the per-frame CSV, GPU timestamps and lighting readbacks. Use `ENGINE_TEST_HANGAR_EXIT=full` or `night` for the fixed outdoor view. Use `outside` or `outside-night` to move along a 138 m path outside the hangar during the second half. The two moving modes lock scenery detail at 1.0. Use `adaptive` or `adaptive-night` for the same route with live scenery adjustments. In loaded comparisons, adaptation starts on the outdoor leg so the warm-up can reach 750 vehicles. The exit log samples the detail factor and traffic count every 60 frames. Lower detail can reduce distant traffic. Without the loaded comparison, these moving modes start outdoors immediately. Set `ENGINE_PRESENT_MODE=mailbox` to match the normal display mode. Verify the actual mode in the swapchain log.

Configure the build with `-DENGINE_FORWARD_PLUS_SUMMARY=ON` to skip empty groups of lights. Keep the same setting across day and night when comparing frame rates.

Use the CSV wall clock to compare the same camera intervals. Check the traffic counts and railway detail before comparing frames. The `[railway]` log gives worker timings and cumulative transfer bytes. Worker times overlap scene construction and should be reported separately from frame time.

The railway worker can reuse a distant train's current upload between its 20 Hz simulation steps. It still publishes a new safety state at each advance. Camera motion of at least one metre, changed lights, moving points, a different upload ring or a new revision invalidate reuse. The maximum reuse interval is 50 ms.

### Outdoor check after route upload and turnout changes

The Release build with summary traversal enabled ran one 15-second moving sample per lighting condition on an RTX 3050 Ti Laptop GPU. Both runs used a hidden 1920 × 1080 mailbox window, full detail, 750 traffic residents and scheduled trains. The 750 m district published before each measurement.

| Local time | Frames | Mean FPS | p95 frame time | p99 frame time |
| --- | ---: | ---: | ---: | ---: |
| Noon | 1,127 | 75.15 | 19.00 ms | 68.61 ms |
| 22:00 | 1,085 | 72.29 | 20.13 ms | 71.34 ms |

Both means exceeded 70 FPS. The slowest frames still exceeded the 14.29 ms target. These samples cover one discrete GPU. The [paired replay protocol](../openspec/changes/archive/2027-01-02-isolate-forward-plus-renderer/design.md#qualification) requires separate comparisons on integrated and discrete hardware.

## Measuring upload costs

Run `./railway_gpu_tests 120` from the build directory to profile the first graphics adapter. With a multi-configuration Windows build, run `.\Release\railway_gpu_tests.exe 120` from that directory so the probe can find its shaders. The replay creates separate devices for mapped and staged uploads. It selects a transfer-only family where available. On a device with only one queue the test serializes staged submissions on the graphics queue.

For synchronization checks, run `./railway_gpu_tests 24 2 --validate` with the Khronos validation layer available. This mode enables synchronization validation, reports errors through a debug messenger and fails the run on a validation error. It uses Vulkan 1.2 timeline semaphores to hold graphics work pending while the worker submits another upload. Only the validation harness needs this feature.

The validation run recreates each type of device on every graphics adapter. It checks that retired mappings reject writes and that stale slices cannot poll destroyed fences, provide a semaphore or draw geometry. The replay draws a completed slice twice, holds all three upload leases and changes the scene revision. It checks that safety advances and the old revision stays hidden when the next visual update cannot get a slot. After the leases are released, an occlusion query checks that the close train draws again. An empty pass supplies the baseline. Each detail level gets 12 warm-up frames followed by the requested number of samples at a simulated 60 Hz. The camera moves along the line at offsets of 20, 300 and 5,000 metres after departure.

The probe measures CPU time for worker submission and snapshot acquisition on the main thread and for range binding, draw recording and semaphore acquisition on the render thread. It times simulation and geometry separately on the railway worker. Vulkan timestamps cover a 320 × 180 colourless pass with the real triangle batches. This excludes the game's lighting, terrain, traffic atlas and post-processing. The harness waits between samples to make runs deterministic. Those pacing waits and the graphics fence are outside the measured CPU intervals. In the simulator, enable the frame monitor to log `[railway]` samples with scene, render and worker timings, detail, update counts, cumulative bytes, ring capacity and dropped frames.

### Reference run

The command `./railway_gpu_tests 120 3` repeats the pass three times per device. The figures below are the highest p95 across those passes. This run used an AMD EPYC 9V74 cloud CPU, Debian 13, Clang 19 with `-O0 -DNDEBUG`, Mesa llvmpipe with LLVM 19.1.7 and the shader cache disabled. Other tests ran concurrently. Validation was off for profiling. All times are milliseconds. Simulation and geometry are elapsed worker times. GPU is the interval between Vulkan timestamps on a software rasterizer.

| Path | Detail | Main CPU | Render CPU | Simulation | Geometry and upload | GPU | Mean bytes per frame |
|---|---|---:|---:|---:|---:|---:|---:|
| Mapped | Empty | 0 | 0.0004 | 0 | 0 | 0.328 | 0 |
| Mapped | Near | 0.0223 | 0.0039 | 0.0660 | 4.171 | 17.033 | 8,788,269 |
| Mapped | Far | 0.0792 | 0.0024 | 0.0585 | 0.325 | 6.902 | 193,710 |
| Mapped | Point | 0.0133 | 0.0004 | 0.0067 | 0.0036 | 0.227 | 0 |
| Staged | Empty | 0 | 0.0004 | 0 | 0 | 0.183 | 0 |
| Staged | Near | 0.0189 | 0.0036 | 0.0482 | 4.011 | 13.232 | 8,788,269 |
| Staged | Far | 0.0195 | 0.0024 | 0.0246 | 0.156 | 3.491 | 193,710 |
| Staged | Point | 0.0115 | 0.0004 | 0.0066 | 0.0038 | 0.183 | 0 |

Both measured CPU sections stayed under the 1 ms p95 target. The near pass integrated five bodies 240 times each. The far pass advanced 40 times with 97.8% fewer uploaded bytes. The point advanced ten times and uploaded zero bytes. Each forced stall dropped one visual update while safety advanced to tick 1448. No steady sample dropped an update. Neither consumer calls a railway completion wait. The test measures isolated submission and drawing costs and does not establish a whole-game frame budget.

Upload allocations stayed at 41 MiB mapped or 82 MiB staged. Process resident memory at the end of each pass measured 127.13, 111.30 and 111.34 MiB mapped and 148.64, 148.64 and 148.57 MiB staged. No sustained increase appeared across these three passes. Process totals include the driver and CPU working storage.

### Hardware synchronization checks

The Windows Release build ran `railway_gpu_tests.exe 24 2 --validate` with Khronos validation 1.4.321 on an AMD Radeon 660M and an NVIDIA GeForce RTX 3050 Ti Laptop GPU. Both adapters exposed a dedicated transfer family. Each also ran the mapped fallback with only a graphics queue requested. Across 16 replays on eight logical devices, validation reported zero errors. Every forced stall dropped one visual update while safety reached tick 1448. No steady sample dropped an update.
