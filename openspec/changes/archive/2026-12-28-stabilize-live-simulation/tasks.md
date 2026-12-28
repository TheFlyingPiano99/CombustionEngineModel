# Tasks

## 1. Reproduce the failures

- [ ] 1.1 Freeze the Release configuration, terrain, controls and load sequences in [the measurement protocol](design.md). Publish baseline startup, driving and stand traces with any early exits marked incomplete.
- [x] 1.2 Correlate frame, physics tick, GPU checkpoints and solver failures by session and timestamp. Verify an injected failure of each kind remains distinguishable in the logs.

## 2. Handle startup errors

- [x] 2.3 Inject an engine startup error in a host test. Verify that the host stops the failed drive, reports replay inputs and supports a cold predictive restart without exiting. Document recovery controls.
- [ ] 2.4 Inject a fault partway through a coupled interval. Verify every member stays at the last consistent boundary without publishing a partial update or repeating sound events.

## 3. Preserve fullscreen and isolate GPU loss

- [x] 3.1 Separate window ownership from graphics resources. Trace monitor association and dimensions throughout visible launch, stand use and two injected losses during cranking and driving. Check hidden runs stay hidden.
- [ ] 3.2 Bound rebuild attempts and preserve session state. Inject persistent failure and verify safe pause, usable diagnostics, retry and clean exit with no smaller window or duplicate tick.
- [x] 3.3 Add validation and checkpoints around terrain, geometry, uploads and synchronization. Record controlled comparisons and isolate the failing workload before selecting a renderer fix.
- [x] 3.4 Correct the identified graphics fault and document the evidence. Repeat the reproducer at full detail with validation and verify clean output and no device loss.

## 4. Improve responsiveness

- [x] 4.1 Move coupled vehicle stepping to a simulation worker with timestamped inputs and bounded snapshots. Inject a 100 ms presentation stall and verify continued progress and parity with synchronous replay.
- [ ] 4.2 Exercise audio, camera, input, pause, recovery, engine changes and shutdown under load. Verify ordered events, bounded queues and no stale state or deadlock. Document ownership and timing counters.
- [x] 4.3 Profile predictive and stand costs. Exercise overload and recovery under the live frame budget. Verify timely fidelity reduction and restoration, report physical differences against reference replay and confirm protected settings remain fixed.
- [ ] 4.4 Optimize measured rendering costs. Compare frame timings on the same route and check that tuning introduces no new visible LOD popping.
- [ ] 4.5 Maintain bounded playback reserves independently of frame timing. Document queue and latency limits. Verify zero producer starvation and device underruns from entry through cranking, loaded operation and graphics recovery, including a 100 ms presentation delay.
- [ ] 4.6 Smooth audio boundaries during buffer changes, resampling, camera cuts, engine switches, pause and recovery. Check captured waveforms and listening tests for clicks, pops, gaps and stale repeats. Verify an injected discontinuity is detected.

- [x] 4.7 Connect the vehicle and launch exhaust feeds to workshop synthesis. Keep fresh samples first, bridge shortages with lightweight audio replay and test continuation across a missing block.
- [x] 4.8 Lengthen the background engine recordings and smooth loop boundaries. Record the separate player and ambient playback policies.

## 5. Verify the integrated application

- [ ] 5.1 Repeat cold start, stop and restart sequences on the T4 and stand, including simulated graphics loss during startup. Verify fullscreen continuity, correct solver identity, stable operation and cold predictive restart without a solver switch.
- [ ] 5.2 Publish three measured windows per live workload against the [runtime criteria](specs/engine-runtime/spec.md). Include frame deadline misses, input and sound latency, queue minima, and fidelity changes. Verify allowed adaptation can pass and skipped active time, audio starvation, audible clicks or missing evidence fail. Keep rollout qualification separate.
- [x] 5.3 Exercise the timing analyzer with predictive stand and road traces. Verify it rejects a mismatched solver, a wrong step, starvation, device underruns, clicks and missing windows.

## Evidence and limits

- [Startup, worker and recovery checks](../../../../docs/engines/live-stability.md) cover injected startup failure, cold restart, hidden recovery and the 100 ms presentation delay. Cold restart alone does not demonstrate atomic recovery of a partially advanced fleet.
- The visible injection log (`build/stable/continuity-recovery-visible.err`) retained one 1920 by 1080 fullscreen handle through two renderer rebuilds at 115.3 and 662.2 RPM. Persistent failure remains open.
- The [hangar exit comparisons](../../../../docs/engines/live-stability.md#hangar-exits-and-truck-startup-on-2026-12-28) reproduced device loss with startup terrain and a stopped truck. The [two-lap route](../../../../tests/Test-HangarExit.ps1) passed in fullscreen and under hidden synchronization validation after separating terrain shading, bounding light indexing and guarding empty maps. The [full-detail retest](../../../../docs/engines/live-stability.md#full-detail-retest) passed with no device loss or validation errors.
- [Vehicle synthesis](../../../../docs/engines/live-scene-audio.md) and [background playback](../../../../docs/engines/live-presentation.md) document queue sizes, replay limits and the longer recordings. The [boat tests](../../../../tests/boat_tests.cpp) check measured exhaust, throttle response, ignition cut and preservation of the live audio feed on an invalid refit. The [timing fixtures](../../../../tests/Test-LiveMeasurements.ps1) exercise rejection rules. They cannot establish an audible pass.
- The [visible measurements](../../../../docs/engines/predictive-installations.md) include a smooth interactive drive and an interrupted V12 stand retry averaging 29.8 FPS over the common foreground interval. Listener feedback applies only to the material heard. Neither workload has three qualifying live windows. Leave tasks 4.4 through 4.6 and 5.2 open.
