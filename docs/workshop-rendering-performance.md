# Workshop rendering follow-up

**Status** Open. The workshop optimisations and their benchmarks survive the rollback of unified pathway generation. Historical measurements below include retired generator modes. The 60 presented FPS requirement remains in force.

## Baseline

On 28 December 2026, `./tests/Test-HangarExit.ps1 -Build ./build/stable/Release -Visible` ran with audio enabled at local noon in native 1920 × 1080 fullscreen on the RTX 3050 Ti Laptop GPU. The test flew through both doors on each of two laps. It used the existing outdoor generator. Release executable SHA-256 was `5E1232E1D4239F682926DEBB552CB1D22FBBCDF9DEA0B8FCF215ADFCACF903AB`.

The 48 s run averaged 26.81 FPS and had a 276.30 ms worst frame. The smoke test includes a deliberate 150 ms stall near the end. The application reported zero device underruns, no lost Vulkan device, zero skipped stand time and 1,069,924,352 bytes peak local GPU use. It reduced scenery quality to 0.20. Completing the exit checks does not qualify the sustained driving or stand workloads.

| CPU stage in the scene log | Mean over 1,289 samples |
| --- | ---: |
| Setup | 7.54 ms |
| Workshop machinery and launch preparation | 6.67 ms |
| Effects | 4.49 ms |
| Boats | 2.54 ms |
| Slipway, crossing gates and road traffic update | 0.13 ms |

These timings include main-thread work and waits. The roads measurement excludes asynchronous terrain generation and Vulkan upload. It cannot establish the total cost of pathway generation.

## Loaded stand

The same build ran `--measure-live-stand --benchmark-audio --debug-fps --visible-benchmark` at local noon with traffic and streaming. It exited after 365.215 seconds with no reported cause for the early stop. The last window requires 390 seconds. Rerun after investigation.

| Time after start | FPS | Frame p95 / p99 / worst | Stand time deficit | Minimum queue | Result |
| --- | ---: | --- | ---: | ---: | --- |
| 30–150 s | 29.23 | 39.20 / 42.07 / 62.36 ms | 0.054 ms | 62.5 ms | Failed FPS |
| 150–270 s | 27.50 | 41.19 / 44.98 / 72.47 ms | 0.289 ms | 62.5 ms | Failed FPS |
| 270–390 s | — | — | — | — | Incomplete |

Both completed windows recorded zero audio starvation events and device underruns, a fixed 400 microsecond predictive step and zero stand replay. There was no reported PCM clipping. Audible continuity remains unverified. Peak process commit was 2,272,653,312 bytes and peak Vulkan local use was 1,061,011,456 bytes. These measurements show a frame rate problem within both memory budgets. They cannot rule out memory issues in other workloads.

## Flight with background pathway solving

The 28 December repeat added `-District` to the two-lap daylight flight. The renderer still drew the existing outdoor scene. Release binary `FCA05B322D51410039C216042D8BF514DDA42015FEEFAE596FE51ED6F6E857D4` solved nine map tiles and 64 elevation rasters once in 1,259.72 ms on a worker. Detail dropped from 1 to 0.20. The flight averaged 26.09 FPS, with a 288.26 ms worst frame and peak local GPU use of 1,071,038,464 bytes. The logs showed no device loss, underruns or PCM clipping. This run predates the rail-head checks. Both flight measurements remain below the 60 FPS target.

## Flight with fitted street intervals

On 29 December 2026 the daylight `-InPlace` flight completed two laps through both doors in 48.02 s. Release binary `2A6C0914D0E08AC8FE4977F12B659BB6E05039C43EA4CD1683680CF4E424BCF1` averaged 26.86 FPS. Frame times were 47.942 ms at p95, 58.507 ms at p99 and 194.954 ms worst. Peak local GPU usage was 1,145,106,432 bytes. The flight logged no device loss, underruns or PCM clipping. The terrain worker accepted 54 of 80 proposed street spans and the scene reported 1,296 changed mesh rings with no missing support.

The flight remains below the 60 FPS gate. This measures the whole scene. The similar results across these flights do not isolate the cost of the new street code.

## Comparing the workshop and a nearby street

The user reported roughly 17 FPS indoors and 80 FPS outdoors. On 29 December 2026, the daylight street camera reproduced the slow workshop view. The camera switched to a street about 204 m from the workshop at 19.365 seconds. This test used native 1920 × 1080 Vulkan fullscreen, audio and generated surfaces in build `656034084B46B52C7C308E811467D5B88D6BDF6F0CAA323B532E23BF480ED6A4`. It predates the junction embankment fix.

| Mean in the same run | Workshop, 2–12 s | Street, 22–44 s |
| --- | ---: | ---: |
| Presented FPS from mean frame time | 16.0 | 47.0 |
| Frame | 62.34 ms | 21.28 ms |
| CPU scene build | 28.68 ms | 8.21 ms |
| Setup within build | 11.16 ms | 5.21 ms |
| Machinery within build | 6.29 ms | 0.02 ms |
| Effects within build | 6.17 ms | 0.02 ms |
| Road update within build | 0.33 ms | 0.31 ms |
| Scene vertices | 820,966 | 201,165 |
| GPU timestamp span | 49.24 ms | 14.20 ms |
| Near geometry before scenery | 17.10 ms | 5.93 ms |
| GPU work after near scenery | 28.66 ms | 1.28 ms |

The GPU and CPU overlap. The rows within each total must not be added to it. The early window includes streaming. The workshop still averaged 16.5 FPS at 12–18 s. The two views differ in location, orientation and visible objects. The outdoor peak of 80 FPS remains unverified. The road update omits background solving and uploads.

The same build completed both laps of the exit flight in 48.005 s at 25.19 FPS with p95/p99 of 53.036/69.583 ms. Both doors are within the 80 m workshop interior range. The scripted flight only travels from −74 m to +64 m along the hall axis, so it cannot isolate the cost of switching off interior geometry at distance.

## Investigation

1. Split GPU timing after near scenery into the character, workshop displays, propeller, resolve, transparency and UI passes. Measure the separate CPU costs inside setup, mesh construction, effects and staging. Compare stationary views looking toward and away from the workshop on both sides of 80 m after streaming settles.
2. Profile repeated workshop geometry creation, per-frame worker startup, vertex copying and exposure passes. Check which work remains necessary for shadows and reflections outside the hangar.
3. Recheck both exits and the loaded stand with normal traffic, streaming and audio. Keep native resolution and the full qualification windows. Preserve workshop animation, continuity of visible geometry and interaction latency.

## Fixed camera comparison on 29 December 2026

The requested frame budgets are 16.67 ms inside and 12.50 ms outside. Run the following sequentially with the app closed. Each test uses native visible fullscreen, audio, local noon, the same stand workload and full object ranges. The external camera is about 204 m from the stand. The two 15 s windows start at 4 and 28 s. The camera moves at 22 s regardless of district readiness. Run without `-Trace` to suppress frame CSV and renderer diagnostics. The two window summaries remain enabled.

```powershell
./tests/Measure-WorkshopViews.ps1 -Trace
./tests/Measure-WorkshopViews.ps1
./tests/Read-WorkshopViewTimes.ps1 -Base build/stable/view-cost-trace
```

The last command reads an existing trace. It reports mean milliseconds for the two windows and decimal MB of dynamic scene data, including any exhaust indices, per submission. GPU query results arrive one frame later and are matched by submission number.

The current benchmark uses the original road and rail generator. In the historical results, local used that generator, solve added a district worker and fitted also published new surfaces into the live network.

| Test build and mode | Workshop FPS | Outside FPS |
|---|---:|---:|
| DBA36F6E local, traced | 15.93 | 46.84 |
| DBA36F6E fitted, traced | 16.17 | 47.81 |
| DBA36F6E fitted, aggregate only | 16.34 | 48.76 |

These are individual measurements on the RTX 3050 Ti Laptop GPU at 1920 × 1080 with mailbox presentation. The small differences are within the variation seen between runs. Detailed frame logging requires a debug benchmark. The measurements do not rule out a slow interactive console. On the earlier C13DA558 release the two-lap hangar flight averaged 27.04 FPS with debug enabled and 26.36 FPS with it off. Its default stand view took 36.60 ms per frame over seconds 4–19. That executable did not log a controlled noon start. The different scene lighting and route prevent treating its GPU times as an isolated change in generator cost.

| Mean time in ms on DBA36F6E | Workshop fitted | Outside fitted |
|---|---:|---:|
| Frame | 61.84 | 20.92 |
| CPU scene build | 29.41 | 8.78 |
| Setup within build | 11.90 | 5.27 |
| Road and traffic update within build | 0.45 | 0.36 |
| Machinery within build | 6.36 | 0.02 |
| Effects within build | 5.30 | 0.02 |
| Previous GPU fence and pathway publication | 17.84 | 2.21 |
| CPU recording and uploads | 9.83 | 5.67 |
| GPU near pass before scenery | 17.16 | 5.95 |
| GPU rotor exposure | 26.83 | 0.00 |

The GPU overlaps CPU work. The wait is part of the frame time. The 26.83 ms measured at the close-up camera includes lighting on the moving blades. With the local generator the same pass took 26.77 ms. The background district took 3.47 s once, of which 2.67 s went to reconciling profiles at crossings. That latency delays publication and does not recur on every frame.

### Results after optimization

The renderer computes cloud transmission over a 128 × 128 light-space footprint using 8 m spacing and 64 KiB of extra storage in the existing light buffer. It projects receivers along the Sun or Moon direction, interpolates nearby taps and blends back to ray tracing near the edge, with altitude and at low light angles. Cloud shadows are an approximation in the cached area. Blade geometry, exposure timing and all 256 rotor samples remain in place. Check moving cameras, cloud boundaries and grazing light visually.

The stand stops advancing its visual effects beyond the existing 80 m interior range. The engine simulation, traffic and weather keep running. Cable constraints reuse the stand dimensions. The cable and exhaust jobs overlap, with transparent geometry assembled in the original order. In DB678814, distant passive panel meshes refreshed every 250 ms. The renderer keeps its coherent vertex buffer mapped and fills unused space before the previous frame completes only when the two ranges do not overlap. It waits for the fence before reusing occupied space.

| Test build and mode | Workshop FPS | Outside FPS |
|---|---:|---:|
| 52A003FA fitted, traced, first optimization pass | 25.50 | 59.88 |
| DB678814 fitted, traced | 26.94 | 78.50 |
| DB678814 fitted, aggregate only | 28.02 | 81.91 |
| DB678814 local, aggregate only | 27.30 | 82.28 |

These are short loaded-stand measurements at 75% throttle. Live cloud cover changed between builds. The two final aggregate runs both reported low and middle layer fractions of 0.16 and 0.20 after weather arrived. Neither generator comparison shows a large sustained difference. Per-frame diagnostics cost about 1 FPS in the hangar and 3 FPS outside in the last pair, subject to run-to-run variation. The aggregate-only mode suppresses frame records and timing queries together. It cannot isolate disk writes from profiling overhead.

| Mean in the DB678814 fitted trace | Workshop | Outside |
|---|---:|---:|
| Frame | 37.12 ms | 12.74 ms |
| Scene build | 23.67 ms | 3.35 ms |
| Setup within build | 6.62 ms | 0.03 ms |
| Road and traffic update within build | 0.45 ms | 0.38 ms |
| Machinery within build | 6.67 ms | 0.02 ms |
| Effects within build | 4.73 ms | 0.02 ms |
| Panel preparation and early vertex copy | 3.70 ms | 1.09 ms |
| Command recording and remaining uploads | 5.92 ms | 1.01 ms |
| Dynamic vertex data | 34.76 MB | 8.85 MB |
| GPU timestamp span | 12.98 ms | 10.04 ms |
| Rotor exposure within GPU span | 5.18 ms | 0 ms |

The outdoor stream fit in unused space on every sampled frame. The indoor stream needed the whole buffer. The next CPU work is to keep fixed engine, stand and hangar vertices resident on the GPU and update the pose, changing materials and particle data independently. The entire indoor GPU span is already below the 16.67 ms frame budget in this view. The CPU build alone exceeds it.

The first launch after recompiling the shaders took 43.8 s to produce a frame. Both sampling windows were empty and the script rejected it. The next launch took about 1.2 s for the first frame. Cold-start behavior still needs investigation. The DB678814 synchronization validation flight crossed both doors twice with nine district-stable detail changes and no logged device loss, validation errors or audio underruns. Validation overlapped compilation and is excluded from FPS comparisons. The DB678814 fitted trace also recorded zero device underruns. Sustained performance, audible continuity, and cold-start reliability remain open.

## Reusing workshop geometry and panel meshes

Build `952006BF` keeps the rigid building in a separate Vulkan vertex buffer shared by the color and shadow passes. Layout and footing revisions trigger an upload after the previous submission finishes. An unchanged vertex count alone cannot identify a valid mesh. The wall plates, cables and other moving parts remain dynamic.

The stand exhaust and smoke rake share vertices around each ring. Their index stream preserves the end seam, triangle winding, blend order and breaks between streaks. It travels in the same fenced allocation as the other frame data. A local comparison of the two ways of generating smoke tubes expanded 14,355 shared vertices to all 73,920 original vertices across 57 inputs and matched the triangle list byte for byte.

Scenery and traffic already use instanced meshes. The building appears once in each relevant view, so a reusable mesh suffices. The shape and material of each smoke ring vary. Indexing preserves those variations with the existing shader. The next candidates for instancing are repeated rigid engine parts with the same geometry and finish. Keeping the engine shell in its local frame would also avoid transforming it on the CPU every frame. Any such change needs consistent transforms in depth, lamp, sun, headlight and color passes. X-ray views, moving mechanisms and changing pipe temperatures need separate handling.

Each visible station repaints on every selected frame and once on losing focus. Inactive console refresh is capped at 8 Hz and inactive drafting desk and radio refresh at 4 Hz. Beyond 80 m passive refresh is capped at 2 Hz. Returning to close range forces an immediate update. Input, simulation and sound continue independently. The renderer reuses unchanged panel ranges unless the buffer grows or an earlier panel changes the offset.

Run `./tests/Measure-WorkshopViews.ps1 -CyclePanels` to test the handoffs. This moves the camera, so its FPS is excluded from fixed-view comparisons. The panel test on `952006BF` covered 155 selected console frames, 194 desk frames and 190 radio frames. All selected and first deselected frames refreshed. The three panels reused their meshes on 500, 516 and 520 frames respectively.

| Visible fullscreen Release build and mode | Workshop FPS | Outside FPS |
|---|---:|---:|
| 4F11797E fitted, traced, indexed exhaust only | 31.45 | 95.27 |
| 4F11797E fitted, aggregate only | 33.89 | 101.68 |
| 952006BF fitted, traced, indexed rake and exhaust | 36.12 | 95.67 |
| 952006BF fitted, aggregate only | 40.41 | 101.58 |
| 952006BF local, aggregate only | 40.91 | 100.29 |

The final fitted trace is `build/stable/shared-fitted-trace`. Weather is live. The first cloud layer fraction settled at 0.01 in the final fitted aggregate run and 0.16 in the final local and traced runs. This limits attribution of small differences. The final three fixed-view runs reported zero device underruns and no PCM clipping. The intermediate 4F11797E aggregate run reported 19 underruns on the 48 kHz workshop mix. The cause remains unconfirmed. The short repeats do not establish audible continuity or sustained qualification.

| Mean in the 952006BF fitted trace | Workshop | Outside |
|---|---:|---:|
| Frame | 27.69 ms | 10.45 ms |
| Scene build | 19.06 ms | 2.73 ms |
| Setup | 5.50 ms | 0.02 ms |
| Road and traffic update | 0.44 ms | 0.34 ms |
| Machinery | 6.71 ms | 0.02 ms |
| Effects | 1.21 ms | 0.02 ms |
| Panel preparation and early vertex copy | 0.62 ms | 0.65 ms |
| Command recording and remaining uploads | 4.08 ms | 0.62 ms |
| GPU timestamp span | 12.48 ms | 8.27 ms |
| Rotor exposure | 4.95 ms | 0 ms |
| Dynamic scene upload including indices | 23.51 MB | 5.61 MB |
| Physical panel bytes copied per frame | 0.551 MB | 0.067 MB |
| Physical panel bytes drawn per frame | 2.468 MB | 2.467 MB |

Panel data uses complete 120-frame blocks inside the two windows, covering 480 and 1,320 frames respectively. Panel uploads are separate from the dynamic scene upload. The building costs about 3.24 MB per revision. The 60 FPS indoor gate remains open. Scene preparation alone takes more than the 16.67 ms available. The outside view exceeds 80 FPS in this test.

The final native synchronization validation flight crossed both doors twice with 12 detail changes and peak local GPU use of 1,123,282,944 bytes. It reported no Vulkan errors, device loss, underruns or PCM clipping. The panel cycle run alongside the scene regression reported 13 underruns on the 48 kHz mix. Concurrent runs are excluded from performance comparisons.

The isolated panel repeat refreshed all 160 console, 198 desk and 196 radio selection frames and passed the handoff checks. Both audio streams reported zero clipping and no underruns. This repeat does not establish a cause for the earlier dropouts. The final six Release tests passed, including the scene and pathway view tests. An intermediate pathway view binary built during a scene layout edit had a heap failure. Recompiling the test translation unit resolved the failure in both subsequent runs.
