# Tasks

## 1. Geodesic flight model

- [x] 1.1 Pin GeographicLib's standalone C geodesic source and checksum for 3D and test targets in CMake. Include the license notice and verify a clean configure and cached rebuild.
- [x] 1.2 Add a deterministic double-precision route sampler under `src/world`. Test reference distances, intermediate points and bearings for local, date-line, polar, antipodal and coincident routes in `engine_scene_tests`.
- [x] 1.3 Add the turn, distance-based duration, eased motion, peak and high-start descent from the design. Test the timing table, stationary turn, shortest yaw, zero endpoint speeds and equal-time poses at 30, 60 and 144 FPS including a delayed frame.

## 2. Camera and scene integration

- [x] 2.1 Capture the displayed pose in `VulkanEngineView` and convert local, remote and miniature globe views into flight starts. Test round trips for each view, including nonzero terrain datum and orbital height.
- [x] 2.2 Drive `EngineScene` from geographic samples with safe rebasing. Distinguish frame changes from destructive resets in `main.cpp`. Test a single step spanning several frames of reference, a return near home and a switch back to manual control without losing geographic tiles or orientation.
- [x] 2.3 Integrate travel time, tangent orientation, velocity, listener and observer updates. Test pause and resume, manual movement, look, camera exit, orbit, vehicle selection and replacement with no stale velocity or pending arrival.
- [x] 2.4 Resolve the vertical path against the local land or water surface. Test high ground, deep water, delayed refinement and player takeover, checking the 1 m position and clearance tolerances with resolved terrain.
- [x] 2.5 Ease the outdoor arrival view to 10 degrees below horizontal. Cover short, long, orbital and vertical approaches and check for a pitch jump on the last frame.

## 3. Destination terrain

- [x] 3.1 Expose the active destination through `StreamingView` and merge its bounded keys into download priorities in `streamTerrain`. Use fake fetchers to verify requests during the stationary turn, deduplication, current-view priority and persistence across fast and space replans.
- [x] 3.2 Separate delivery from download demand in `TileStream` and `residency::handoff`. Extend `terrain_cache_tests` with colliding atlas slots, a visible tile becoming preload-only and promotion back to visible without a second fetch.
- [x] 3.3 Feed cached destination elevation into the approach. Test coarse, missing and late data, including completion on schedule and smooth correction when the rendered surface becomes authoritative.
- [x] 3.4 Withdraw superseded hints on arrival, interruption and replacement. Test delayed A–B–A responses, reuse of departure tiles with ample memory and ordinary eviction under a small shared budget. Document these cache semantics in the README's Streaming world section.
- [x] 3.5 Separate the CPU preload camera from the rendered eye. Schedule the destination terrain, scenery and all three route layers at selection in the correct arrival frame. Keep Vulkan scheduling tied to the real camera.
- [x] 3.6 Test remote CPU geometry completion with a stationary observer, no GPU publication, and reuse of the terrain buffer and route result at handoff. Verify that preparation leaves the active workshop unchanged.

## 4. Menu routing and workshop arrival

- [x] 4.1 Route confirmed searches and workshop controls to a single travel request. Extend `workshop_ui_tests` and control tests for keyboard and mouse selection, invalid input, cancelled search, named hangars, wraparound and the current hangar.
- [x] 4.2 Replace immediate transfer in `main.cpp` with one completion after the 50 m view is presented. Test zero swaps for a place, cancellation, replacement or failed setup, and exactly one swap for a completed transfer even after repeated polls.
- [x] 4.3 Preserve the existing stand and berth lifecycle and seed the interior camera and listener from the arrival pose. Verify a round trip restores engine, vehicle, radio and drawing state, and visually check roof crossings and the interior glide.
- [x] 4.4 Update the README's World controls and fast travel description. Check it against both menu paths, including timing, manual interruption, 50 m arrival and the subsequent hangar entry.

## 5. End-to-end verification

- [x] 5.1 Run the configured build and `ctest --test-dir build --output-on-failure -R '^(engine_scene|workshop_ui|terrain_cache)$'`. Record results and investigate regressions.
- [x] 5.2 Exercise a nearby search, Budapest to Singapore, a return to the departure area and a globe departure. Record durations, peak heights, final clearances, frame times, audio continuity and cache reuse. Repeat with slow terrain and a cancelled hangar approach to verify responsive controls and no delayed transfer.

## Verification

The Linux Vulkan application built successfully. All three requested CTest suites passed in 527.76 s. The focused route tests can also be run with `./build/engine_scene_tests engines --world-travel`.

The following results use simulated time at 60 Hz with a 550 m surface. Peak heights are absolute. The return flight allowed one second of stationary correction for late terrain.

| Route | Flight time | Peak height | Final clearance |
| --- | ---: | ---: | ---: |
| Nearby, 981 m | 5.14 s | 688 m | 50.00 m |
| Budapest to Singapore | 14.93 s | 43,353 m | 50.00 m |
| Singapore to Budapest, delayed height | 14.93 s | 43,353 m | 49.99 m |
| Globe to Budapest | 14.88 s | 16,422,600 m at departure | 50.00 m |

A separate headless check ran the application controls and transfer loop with synthetic frame presentation. It confirmed pause and resume, manual takeover, orbit, camera exit, selection and cancellation without a delayed transfer. Both hangar approaches reached 50 m in that run. The original engine, receiver tuning and edited drawing returned on the second transfer. The scene tests also verified vehicle restoration. Cache tests covered reuse without refetching, eviction under pressure and stale responses.

### Workshop entry and real-time checks

A CPU rasterization of the V8 workshop mesh using the flight and camera motion code showed the 1.6 s glide from 50 m to the engine. At 60 Hz the roof fade covered frames 68–72, with full coverage at frame 70. Departure through the open end remained visible. The UI tests now distinguish the openings from the gables, walls and roof. The CPU check used flat shading and omitted Vulkan post-processing.

Initial headless setup intervals of 4.57 s outbound and 5.73 s on return included stand construction and waiting for the old airflow solver. The application now prepares a single destination in the background and retires the detached solver separately. The active engine and vehicle change only after a presented arrival. The revised application built, and the focused travel, UI and cache tests passed.

A second application run used wall-clock time, synthetic presentation, a 12 ms minimum loop delay and a simulated audio output queue. It withheld destination elevation estimates until the last 0.3 s of each approach. The committed trip sequence restored the engine, receiver and edited drawing. Both preparations were ready at handoff. The intervals from consuming arrival to updating the listener were 0.753 s outbound (including 0.687 s for the first berth) and 0.026 s on return. Cancelling a third hangar trip after 11 s left the home stand active for the remaining 5 s of observation. The shared cache reported 103 reuses and zero evictions.

| Phase | Flight time | Median loop interval | 95th percentile |
| --- | ---: | ---: | ---: |
| Budapest to Singapore | 14.93 s | 37.3 ms | 182.7 ms |
| Nearby search | 5.25 s | 18.5 ms | 113.4 ms |
| Globe to Budapest | 14.60 s | 18.1 ms | 68.2 ms |
| Cancelled approach | 11 s before takeover | 33.3 ms | 101.0 ms |

This run omitted the terrain mesh. Endpoint heights above its temporary flat surface were 50.00, 70.66 and 146.67 m respectively. The latter two used late geographic elevation estimates. The simulated 24 kHz and 48 kHz queues had maximum gaps of 122 ms and 567 ms. The software Vulkan renderer failed to present its first frame within 480 s.

### Windows Release verification

The user confirmed running and testing the interactive executable. The Windows Release suites for route generation, terrain caching, the engine scene and workshop UI all passed. The route test built a distant terrain mesh and road and rail geometry while the observer remained at home, then verified reuse at handoff. The focused flight tests passed again after the 10-degree arrival pitch adjustment.

Task 5.2 closes on the combined automated results and user-reported manual testing. The manual run supplied no route-by-route measurements or separate listening assessment. Live frame pacing, rendered clearance and audible continuity therefore remain unquantified.
