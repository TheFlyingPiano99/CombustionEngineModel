# Tasks

## 1. Railway fixtures and FBX contract

- [x] 1.1 Register railway CTest targets and an enable switch in CMake. Capture passing road, delivery and route inspection baselines with rail services disabled.
- [x] 1.2 Build a deterministic three-stop fixture with a graded S-bend, adjacent tiles, turnout, diamond, overpass and gated crossing. Verify identical source IDs and expected contacts under reversed loading.
- [x] 1.3 Document the reference drawings, dimensions, valve gear, brake types and clearance envelopes for the selected locomotive and four wagon types. Check wheelbase, coupling height and loading gauge against the fixture.
- [x] 1.4 Extend the FBX export, import and resource catalogue for railway assets. Document names and deformation bindings in `docs/fbx-models.md` and verify `fbx_models` catches a missing part and preserves paint and transforms on round trip.

## 2. Continuous track geometry

- [x] 2.1 Fit constrained railway transitions in the world curve stage. Add `route_curve_tests.cpp` checks for matching derivatives, grade, cant and curvature at straight, reverse-bend and tile joins.
- [x] 2.2 Publish arc length, canonical source distance and a transported track frame. Verify matching support points in both directions after clipping and origin changes.
- [x] 2.3 Fit branch endpoints to the through frame during contact resolution. Exercise reversed sources and a constrained bend in `route_ground_tests.cpp` and verify no source route disappears.
- [x] 2.4 Sweep procedural rail profiles along the solved formation and place FBX sleepers and fittings from the same frames. Verify sleeper phase, flush crossings and shared seam geometry on the actual emitted mesh.
- [x] 2.5 Implement error-controlled subdivision and an independent triangle section gauge test. Measure 1,435 ± 1 mm at and between samples on curves, bridges, banks and seams and document the measurement method.

## 3. Shared traffic network and worker ownership

- [x] 3.1 Retain rail intervals in the district pass and expose a rail view through `trafficNetwork()` for all publication paths. Test district-only, local-only and mixed routes alongside unchanged delivery and ambient road trips.
- [x] 3.2 Key legal movements and conflicts by physical contact. Add route planning cases for a turnout and diamond on the same pair, grade separation, access restrictions, crossings and dead ends.
- [x] 3.3 Add the dedicated railway worker with fixed simulation ticks, revision-tagged input and separate safety and visual outputs. Verify startup, cancellation, stale input and shutdown under a delayed consumer.
- [x] 3.4 Retain traversed intervals, locks and source mappings across splices. Replay a long consist over a reversed tile refresh and verify no tail jump, duplicated reservation or entry into uncertain track.
- [x] 3.5 Document the route and thread ownership contract and confirm F8 and production placement use the same solved routes without waiting on trains.

## 4. Points, dispatch and crossings

- [x] 4.1 Generate stock rails, blades, closure rails, frog and check rails procedurally. Fit FBX timbers and operating mechanisms to them. Test both gauges, flange gaps and seam ownership without any FBX rail files.
- [x] 4.2 Connect lever picking and dispatcher commands to one point state machine. Verify linked motion, target indication, failed throws and refusal while occupied. Document the control and refusal messages.
- [x] 4.3 Implement block reservations, opposing movement arbitration, clear exits and tail release. Test contested single lines, diamond conflicts, reversing and wreck occupancy with scripted trajectories.
- [x] 4.4 Integrate crossing requests, closed and road-clear acknowledgements and protected manual overrides in `level_crossings.inl`. Extend scene tests for a stuck gate, stale reply and two independent train holds.

## 5. Rolling stock and mechanics

- [x] 5.1 Add ordered vehicle definitions, orientation, unique IDs, coupler attachments and spawn checks. Test a lone locomotive, a middle locomotive, reversed mixed stock, repeated long consists and insufficient berth length.
- [x] 5.2 Model the tank engine and articulated running gear in FBX. Check reference dimensions and named pivots in the importer and inspect painted metal, cab and boiler detail close up.
- [x] 5.3 Create the FBX coach, covered wagon, open wagon and stake wagon with wheels, springs, buffers and links. Verify each model against the catalogue and inspect assembled coupling clearances.
- [x] 5.4 Fit axle and bogie poses to the path history and animate signed wheel travel, pistons, rods and valve gear. Test crank closure, quartering, full turns, stops, slip and reverse curves.
- [x] 5.5 Add FBX lamps and directional lighting. Capture night and day reversals showing correct illumination and end markers.

## 6. Vehicle dynamics and cargo

- [x] 6.1 Implement boiler pressure, firing, steam demand, tractive effort, grip and resistance. Compare equal-power loaded and empty starts, gradients and wheel slip in repeatable runs.
- [x] 6.2 Solve articulated couplings, buffer compression and brake propagation. Test force balance, slack, brake delay, stopping distance and long-train convergence at different step sizes.
- [x] 6.3 Integrate suspension, hunting and wheel loads. Verify bounded sway, bounce, yaw, roll and pitch on straight, banked and irregular track at several loads and speeds.
- [x] 6.4 Add loss of contact, free motion, ground collision, emergency braking and safe recovery. Document thresholds and verify safe and excessive speed replays on the same curve.
- [x] 6.5 Connect wagon frames to delivery deck motion and payload mass. Extend delivery physics tests for steady cargo, sliding, tipping and release velocity on a turning wagon.
- [x] 6.6 Implement tick-based load transfers and versioned carrier persistence. Test derailment, reattachment, unloaded wagon recovery and older truck and boat saves for lost or duplicated crates.

## 7. Stations and automatic services

- [x] 7.1 Add cancellable, throttled station and platform requests with cache validation and expiry. Document provider setup and attribution and test overlapping responses, timeouts, rate limits and stale cache fallback.
- [x] 7.2 Resolve station groups and stop markers on compatible rail intervals. Verify duplicate removal, correct levels, curved platforms, ambiguous matches and late refreshes with recorded data.
- [x] 7.3 Create and fit FBX station modules, canopies, signs, lamps and platform sections. Inspect period detail and accented names and test clearances against long vehicles, roads and points.
- [x] 7.4 Package a three-stop XML return timetable and live station template. Document composition, departure, dwell and time conventions and test malformed services, missing stops and clock edits across midnight.
- [x] 7.5 Drive trains automatically from speed and authority envelopes. Verify an on-time and delayed round trip with stops within one metre, minimum dwell, crossing protection and terminal reversal.
- [x] 7.6 Bind new services during play. Replay a recorded district arrival and verify a valid route starts without restarting while an unsafe match stays pending with a visible reason.

## 8. Reusable plume generation

- [x] 8.1 Implement bounded particle advection, wind, heat, turbulence and source history. Document the emitter API and verify a stationary chimney and moving source across origin changes.
- [x] 8.2 Build a connected indexed surface with transported rings and fading. Test finite geometry, connectedness and bounded storage over sustained emission and shutdown.
- [x] 8.3 Feed stack flow, soot, valve-timed cylinder jets and pressure relief from the engine. Compare phase traces and captures for pulling, coasting, closed drains and stationary safety lift.
- [x] 8.4 Reduce distant particle and ring counts while preserving history. Measure triangle and sample reductions and inspect a continuous white plume through repeated detail transitions.

## 9. Rendering and GPU delivery

- [x] 9.1 Extend the directional traffic atlas and transitions for FBX stock. Test a long train straddling the cutoff and verify a replacement FBX changes the regenerated views.
- [x] 9.2 Add reduced distant integration and hazard promotion. Compare identical near and far replays for update counts, departure sequence, braking, cargo ownership, derailment and wheel phase on return.
- [x] 9.3 Implement shared static buffers, dirty batches and bounded worker-owned upload slots. Verify upload counters and no in-flight overwrite with delayed completion.
- [x] 9.4 Implement worker transfer queue synchronization and the single-queue mapped buffer path. Run Vulkan validation through device recreation, stale revisions and slot exhaustion on both paths.
- [x] 9.5 Add per-thread timings, resource counters and a repeatable camera replay. Document hardware and compare p95 CPU cost, GPU cost, bytes, memory growth and railway waits against the design targets.
- [x] 9.6 Add a single simulation point per loaded train wholly beyond drawing distance. Document the three detail levels and verify one advancing state per train with zero steady per-wagon updates, plume builds or train uploads outside visual range.
- [x] 9.7 Retain shared rail intervals and logical crossing controllers independently of scenery. Unload the camera district and verify continued travel, braking at a missing link, automatic resumption and full-length protection through a turnout and crossing.
- [x] 9.8 Restore vehicles and visible exhaust from the current point and path history. Replay a hidden station stop and reversal, then repeatedly cross the visibility boundary. Verify service identity, timing, position, cargo, wheel phase and no duplicated events.

## 10. Integrated acceptance

- [x] 10.1 Run the packaged offline trip and a streamed station replay while road traffic and deliveries cross the district. Verify automatic operation, point indication, gate release and the existing road and delivery test suites.
- [x] 10.2 Run installation checks and a Blender edit and reload of wagon, lever and canopy assets. Verify complete FBX coverage, independent procedural rails and unchanged gauge on both switch settings.
- [x] 10.3 Replay a busy station with multiple trains, a blocked crossing, a loaded derailment and delayed uploads. Verify protected occupancy and uninterrupted rendering, then check shutdown, recovery and disabled-service rollback with an older save.

## 11. Field atlas and train inspection

- [x] 11.1 Publish a service pose and deduplicated station positions independently of visual uploads. Test distant movement, stale snapshots and slot exhaustion.
- [x] 11.2 Draw distinct train and station pins on the field atlas. Verify projection, overlapping stops, train selection and drag cancellation.
- [x] 11.3 Glide from the displayed pose and follow the selected locomotive in read-only mode. Verify motion, reversal, exit and target loss. Document the controls and run regression tests.
