# Tasks

## 1. Geodesic flight model

- [ ] 1.1 Pin GeographicLib's standalone C geodesic source and checksum for 3D and test targets in CMake. Include the license notice and verify a clean configure and cached rebuild.
- [ ] 1.2 Add a deterministic double-precision route sampler under `src/world`. Test reference distances, intermediate points and bearings for local, date-line, polar, antipodal and coincident routes in `engine_scene_tests`.
- [ ] 1.3 Add the turn, distance-based duration, eased motion, peak and high-start descent from the design. Test the timing table, stationary turn, shortest yaw, zero endpoint speeds and equal-time poses at 30, 60 and 144 FPS including a delayed frame.

## 2. Camera and scene integration

- [ ] 2.1 Capture the displayed pose in `VulkanEngineView` and convert local, remote and miniature globe views into flight starts. Test round trips for each view, including nonzero terrain datum and orbital height.
- [ ] 2.2 Drive `EngineScene` from geographic samples with safe rebasing. Distinguish frame changes from destructive resets in `main.cpp`. Test a single step spanning several frames of reference, a return near home and a switch back to manual control without losing geographic tiles or orientation.
- [ ] 2.3 Integrate travel time, tangent orientation, velocity, listener and observer updates. Test pause and resume, manual movement, look, camera exit, orbit, vehicle selection and replacement with no stale velocity or pending arrival.
- [ ] 2.4 Resolve the vertical path against the local land or water surface. Test high ground, deep water, delayed refinement and player takeover, checking the 1 m position and clearance tolerances with resolved terrain.

## 3. Destination terrain

- [ ] 3.1 Expose the active destination through `StreamingView` and merge its bounded keys into download priorities in `streamTerrain`. Use fake fetchers to verify requests during the stationary turn, deduplication, current-view priority and persistence across fast and space replans.
- [ ] 3.2 Separate delivery from download demand in `TileStream` and `residency::handoff`. Extend `terrain_cache_tests` with colliding atlas slots, a visible tile becoming preload-only and promotion back to visible without a second fetch.
- [ ] 3.3 Feed cached destination elevation into the approach. Test coarse, missing and late data, including completion on schedule and smooth correction when the rendered surface becomes authoritative.
- [ ] 3.4 Withdraw superseded hints on arrival, interruption and replacement. Test delayed A–B–A responses, reuse of departure tiles with ample memory and ordinary eviction under a small shared budget. Document these cache semantics in the README's Streaming world section.

## 4. Menu routing and workshop arrival

- [ ] 4.1 Route confirmed searches and workshop controls to a single travel request. Extend `workshop_ui_tests` and control tests for keyboard and mouse selection, invalid input, cancelled search, named hangars, wraparound and the current hangar.
- [ ] 4.2 Replace immediate transfer in `main.cpp` with one completion after the 50 m view is presented. Test zero swaps for a place, cancellation, replacement or failed setup, and exactly one swap for a completed transfer even after repeated polls.
- [ ] 4.3 Preserve the existing stand and berth lifecycle and seed the interior camera and listener from the arrival pose. Verify a round trip restores engine, vehicle, radio and drawing state, and visually check roof crossings and the interior glide.
- [ ] 4.4 Update the README's World controls and fast travel description. Check it against both menu paths, including timing, manual interruption, 50 m arrival and the subsequent hangar entry.

## 5. End-to-end verification

- [ ] 5.1 Run the configured build and `ctest --test-dir build --output-on-failure -R '^(engine_scene|workshop_ui|terrain_cache)$'`. Record results and investigate regressions.
- [ ] 5.2 Exercise a nearby search, Budapest to Singapore, a return to the departure area and a globe departure. Record durations, peak heights, final clearances, frame times, audio continuity and cache reuse. Repeat with slow terrain and a cancelled hangar approach to verify responsive controls and no delayed transfer.
