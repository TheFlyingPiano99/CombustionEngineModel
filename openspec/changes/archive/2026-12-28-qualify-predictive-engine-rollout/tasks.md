# Tasks

## 10. Integrated qualification and live rollout

The project owner requested predictive-only player engines on 2026-12-28. The [rollout requirements](specs/engine-rollout/spec.md) separate installation from qualification. Earlier measurements below describe the builds tested at the time. The old T4 exception and solver switches no longer apply.

- [ ] 10.3 Run the [protected workload protocol](design.md) with active world systems. Publish three measured windows per case with actual load, distributions, fidelity, simulation time, backlog and audio counters. Qualify each case independently.

  - Road and towing in gear with the OM 352.
  - Loaded V12 stand sweep with competing vehicles.
  - Single-V12 flight with changing altitude, inflow and pitch.
  - Four-V12 flight with independent controls and a fuel cut.
  - Crowded airfield with four protected engines and competing machinery.

- [x] 10.4 Run the full Release regression suite on one candidate and record every result.
- [x] 10.5 Install the predictive-only executable and verify the T4 and all 14 workshop drawings on the installed host.
- [x] 10.6 Assemble the predictive drive from component drawings. Test all 14 stock engines, a changed piston mass, a wired accessory, a different crank inertia, reduction gearing and a stopped incomplete assembly.
- [x] 10.7 Run the four garage models, including petrol and diesel starting, towing in both directions, recovery and reselection. Check the active drive and measured exhaust.
- [x] 10.8 Verify predictive launch operation at startup, after spawning and on workshop transfers. Check pull start, wet idle, throttle, ignition cut, exhaust and successful and rejected refits.
- [x] 10.9 Remove live legacy selection. Reject a mixed solver trace and verify that changing an audio source cannot select a different physics solver.
- [ ] 10.10 Complete the applicable numerical comparisons. If engine cost prevents real time, retain the original failure, declare a workload-specific accuracy budget and compare the revised profile against the unchanged reference. Repeat the affected tests and all three windows.
- [x] 10.11 Repeat the protected smoke runs on the installed build and report the active solver throughout. Keep incomplete and failed results visible.

## Current installation evidence

The [final installed smoke test](../../../../docs/engines/predictive-installations.md#installed-protected-smoke-test-on-2026-12-28) reported predictive stand and truck solvers throughout all 428 samples. The protected truck missed real time and left 495,695 vehicle samples unfilled despite zero device underruns. Tasks 10.3 and 10.10 remain open.

The 2026-12-28 Release candidate `EA90CD5F1960AAA0FA2601DED075051019943F289CDB15D686E931A584CBCBA6` passed all 11 CTest cases, the separate driving checks and the hidden Vulkan installation test. The report retains the original acceleration timing miss and the limitation of the synthetic cold V8 coast test.

The [installation report](../../../../docs/engines/predictive-installations.md) records the current coverage. The [assembly tests](../../../../tests/engine_replay_tests.cpp) and [boat tests](../../../../tests/boat_tests.cpp) check component behavior independently of rendering. [Scene checks](../../../../tests/engine_scene_tests.cpp) cover workshop transfers, garage selection and a second launch. The [host script](../../../../tests/Test-LiveRoad.ps1) checks a hidden Vulkan installation. None of these tests establishes the protected performance results.

## Evidence carried forward from 10.3

The [original single-V12 rig](../../../../docs/engines/single-flight.md) advanced 42.464–46.378 s in 120 s. The [revised worker](../../../../docs/engines/worker-cost.md) passed all three 120 s windows after 30 s warm-ups with unchanged 2 ms lag and zero skipped engine or airflow time. Peak lag reached 50.04 ms and one measured playback underrun occurred. The adaptive flight profile used 0.613% less fuel than the full float reference. Four-engine performance work is deferred. Road and towing, stand, maximum-flight and crowded-airfield qualification remain open.

The [input response trials](../../../../docs/engines/worker-latency.md) also passed all three windows with zero skipped engine or airflow time. Median recovery improved from 165 to 54 ms among recovered changes. One of 144 changes remained behind at the next input. Overall peak lag reached 111 ms. The two interactive V12 comparisons showed fuel errors of −0.173% and −0.274% and work errors of +0.177% and +0.255%. These deviations are accepted for this interactive configuration. Independent qualification and the other workloads remain open.

In two completed [scheduling comparisons](../../../../docs/engines/worker-stalls.md), both above-normal single-V12 workers advanced 120 s in 120 s with 2 ms final lag and less than 15 ms peak lag. Normal workers peaked at 125 and 250 ms, with one ending 54 ms behind. Audio queue waits followed the largest peak. The rig defaults to above-normal worker priority on Windows. The third pair was stopped early and excluded. Matrix qualification remains open.

The [protected truck and stand smoke test](../../../../docs/engines/truck-entry.md) recorded 3.250 s of road simulation in 14.521 s and 5.423 s of stand simulation in 10.992 s. Both retained all wall demand. Peak truck backlog was 16.427 s. Neither meets the real-time target. The interactive time-skipping runs are excluded from qualification.

The [follow-up protected run](../../../../docs/engines/driving-continuity.md) on 2026-12-28 retained all demand and replayed zero stand audio. The truck advanced 3.250 s in 14.736 s and the stand 5.540 s in 10.912 s. Both remain below real time.

## Earlier candidate checks for 10.3 and 10.4

The [all-installation candidate](../../../../docs/engines/predictive-installations.md) was initially available with `--predictive-all`. All 11 Release cases passed. Additional checks covered the three petrol cars on fixed and interactive grids, T4 driving and towing in both directions, predictive launch idle and shutdown, and 14 motored stand drawings with cold legacy reassembly. An edited V8 started from rest. These checks cover only part of 10.4. At that stage the five protected workloads remained open and the defaults had not changed.

The [V12 timing and player engine checks](../../../../docs/engines/live-v12-budget.md) include all 11 passing Release cases, predictive cold starts and driving for three petrol cars, fixed T4 driving and towing, and 14 motored brake fixtures. The isolated 400 µs V12 stayed within the declared numerical limits and finished three short traces without estimated backlog. The visible road run averaged 52.47 FPS with skipped time. That build still lacked complete launch and workshop coverage and the five integrated reports.

## Evidence carried forward from 10.5

The project owner approved an early rollout for the T4 only on 2026-12-27. The [live truck](../../../../docs/engines/live-road.md) then defaulted to the predictive OM 352 with a temporary cold rollback option. Both cold installs, driving, towing, recovery and rejection of a mixed solver trace passed. With the scene regression running concurrently the rendered road window advanced 3.120 s in 14.716 s, skipping zero time. This early exception covered only the truck.

The owner requested skippable interactive time. The [startup checks](../../../../docs/engines/truck-entry.md) passed after the near-rest crank fix, including negative rotation under tow, a normal rendered start and a simulated Vulkan device loss during cranking. The renderer recovered once at 107.8 rpm and the truck reached 701.1 rpm. Actual driver recovery remains unverified. Protected runs still reject live pacing, skipped time and legacy fallback.

A later manual start ended with a second Vulkan device loss. The [dedicated GPU trials](../../../../docs/engines/gpu-start.md) now exercise the cab transition and held P handler. On the RTX 3050 Ti, normal cranking reached 500 rpm in 5.834 s. The same GPU recovered at 104 rpm in the injected test and reached 500 rpm in 17.988 s from first cranking. Driver reset recovery and sustained real-time operation remain unverified.

On 2026-12-28 the owner prioritized live driving performance over accuracy. Two [rendered T4 runs](../../../../docs/engines/driving-performance.md) reached 96.3% and 97.7% of real time at 41.9 and 48.4 FPS over the final 20 s, using 24 cells and steps up to 500 µs. Both skipped time and recorded audio underruns. The protected workload matrix and other hosts were still open at that point.

The [live pacing and exhaust trials](../../../../docs/engines/driving-continuity.md) measured 97.2–99.96% of real time during sustained driving. No audio underruns occurred in the three driving windows. Entry still recorded one to four underruns, and the latest runs rendered 26–35 FPS. Stand exhaust replay is counted separately and excluded from protected tests. The scene and fuel-composition regression suites passed.

The [switching checks](../../../../docs/engines/engine-switching.md) found 24 cells and a constant 500 µs tick over 234,892 sustained T4 steps. The six isolated starts recorded zero gas replay and no post-setup mesh changes. Cold predictive and legacy installation, driving, towing in both directions, mixed-trace rejection and the Release engine_document, engine_replay and boat suites passed. Those checks covered the early T4 exception only.
