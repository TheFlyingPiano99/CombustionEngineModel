# Workshop rendering follow-up

**Status** Open. The workshop optimisations and their benchmarks survive the rollback of unified pathway generation. Historical measurements below include retired generator modes. The 60 presented FPS requirement remains in force.

## Budapest delivery, 1 January 2027

These are short interactive Release measurements at native 1920 × 1080 fullscreen on the RTX 3050 Ti Laptop GPU. Each run used a copy of the active delivery, the default adaptive range and `--debug-fps`. The test saves ended with the crate at its saved site and no carrier. Performance with a crate on the moving truck remains unverified.

Wait for the district publication before entering the workshop. Leave the engine in its initial X-ray view, cycle four stations with F for the Jobs board, and use T from the engine station for the truck. Allow each camera to settle before timing it. Each stationary sample below covers about 8.6 seconds of complete reporting intervals. Rates use presented frames divided by elapsed time.

| View | Original FPS | After route culling and workshop changes | Original shadow time | New shadow time |
| --- | ---: | ---: | ---: | ---: |
| Engine | 23.1 | 63.4 | 28.25 ms | 4.40 ms |
| Jobs board | 23.4 | 60.7 | 28.22 ms | 4.49 ms |
| Parked T4 | 43.5 | 82.9 | 10.30 ms | 3.81 ms |

The renderer submitted the whole uploaded road district to both camera depth ranges, the sun cascades and each local shadow face. The nearby launch lantern alone uses six faces. Grouping consecutive triangles and instances on the upload worker allows each view to skip geometry outside its own clip planes. This preserves triangle order and coverage layers and leaves wheel contacts unchanged. With only this change, the scene averaged 47.8 FPS and spent 14.9 ms on CPU scene preparation.

The workshop now prepares the lamp, machinery, hangar services, character and vehicles concurrently. The engine view spent 9.8 ms on CPU scene preparation in the repeat. In `[scene-ms]`, machinery now includes the wait for the lamp and engine and the cost of combining the meshes. Vulkan waits for the character immediately before uploading it. A large opaque vertex copy can overlap other frame preparation. Use total frame time when comparing versions because the worker times overlap.

### Driving and frame time spikes

The first drive after those changes averaged 68.2 FPS over 16.7 seconds up to 28 km/h. A repeat with staging capacity reserved from the previous slice averaged 69.8 FPS. All four half-second intervals below 60 FPS on that repeat included a 49–51 MB road buffer refresh. The worker runs asynchronously, so its elapsed time does not measure a stall on the render thread.

The final drive reused one retired Vulkan buffer for nine of ten large refreshes. The route and speed differed from the earlier drives. Intervals reporting at least 1 km/h averaged 65.0 FPS. Those at 40–49.5 km/h averaged 55.3 FPS, with a worst frame of 170 ms. At the higher speeds the truck simulation often took 6–8 ms per frame and scenery selection and upload took another 1–3 ms. These measurements do not identify the cause of the single longest frame. A sustained 60 FPS floor remains open.

The separate 32-second `--engine-road-live --debug-fps` run went from 74.7 to 80.1 FPS overall, with zero reported audio underruns. This benchmark starts before road publication, runs at lower speeds and skips loading the delivery save.

### Shared scenery scheduler and smaller curve jobs

The following 32-second Release runs used the isolated road profile above, with solver tracing disabled. Each includes startup and the benchmark's deliberate stall. The first 6 seconds are excluded only from the last two columns. CPU scenery time covers selection, uploads and falling leaves. GPU time sums the six logged GPU intervals.

| Run | Overall FPS | 95th percentile frame | Frames over 16.67 ms | Mean GPU | Mean scenery CPU | 99th percentile scenery CPU | FPS from 6–32 s | Mean scenery CPU from 6–32 s |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| Before this change | 80.1 | 22.33 ms | 10.0% | 6.64 ms | 0.425 ms | 9.59 ms | 85.5 | 0.458 ms |
| Separate workers and incremental updates | 67.1 | 23.49 ms | 20.0% | 9.96 ms | 0.400 ms | 6.01 ms | 70.6 | 0.438 ms |
| Repeat | 69.8 | 21.29 ms | 16.7% | 9.82 ms | 0.372 ms | 6.10 ms | 73.1 | 0.406 ms |

Heavy scenery updates became cheaper. They also occurred more often. From 6–32 seconds, 111 frames originally spent over 1 ms on scenery, averaging 8.82 ms on those frames. The final runs had 144 and 135 such frames at 5.05 and 5.53 ms respectively.

Overall throughput fell. The far GPU pass increased from 1.54 ms to 3.33–3.34 ms on average, the largest measured GPU change. Those runs used live weather. The cloud test below reproduced a change of this size with the same scheduler. Both final runs reported zero audio underruns. Peak speed was below 15 km/h. These runs do not establish a sustained 60 FPS floor or performance on a fast delivery.

District publication occurred at 30.17 seconds before the change and at 24.94 seconds in the first final run. The repeat had no district publication within 32 seconds. This event includes decoding, fitting, geometry and upload. The timing varies with streamed inputs and does not isolate curve job latency. The split paint test separately verifies the four child jobs and compares every stroke and spatial bin with the unsplit source.

### Distant scenery and cloud cost

The road test used a temporary diagnostic build at 1920 × 1080 on the RTX 3050 Ti Laptop GPU. Each 128-frame cycle requested 32 frames of clear sky, 64 frames at 1% low cloud and 32 more clear frames. Middle and high cover stayed at zero. The test excluded the first 512 frames, incomplete cycles and two frames at either end of each 32-frame block. GPU time sums the six timestamp intervals. The comparison within a run isolates cloud cover better than comparing drives with live weather.

The warmed runs share 13 complete cycles after warm-up, giving 728 samples per condition per build. Small differences between builds can also reflect streamed scenery and how soon a district publishes.

| Renderer | Clear far pass | Far pass at 1% | Clear total GPU | Total GPU at 1% |
| --- | ---: | ---: | ---: | ---: |
| Shared scheduler before the far pass change | 1.589 ms | 3.610 ms | 7.652 ms | 10.801 ms |
| Terrain and billboards in the far pass | 1.514 ms | 3.456 ms | 6.418 ms | 9.379 ms |
| Distance-based cloud shadow sampling | 1.551 ms | 2.325 ms | 6.726 ms | 8.528 ms |

With no clouds the shader returns immediately. Even 1% cover enables cloud transmission. Outside the 128 × 128 grid with 8 m spacing, distant fragments trace the light path through cloud layers. The original sun cascades already stopped at 600 m. The controlled result explains how GPU cost could rise while CPU scenery updates got cheaper. It cannot establish the exact weather on every earlier frame.

The far colour pass now draws terrain with mapped water and billboard batches. Terrain paint represents roads and rails beyond the split. The near colour pass keeps mesh detail and receiver shadows. Far terrain and cards keep the same cloud transmission but skip sun and local shadow maps and canopy depth taps. The cloud grid, sampling budget and shadow passes are unchanged.

The unmodified Release executable with the new far pass averaged **81.48 FPS** in a separate 32-second warmed road run. Mean GPU time was 6.37 ms, including 1.49 ms for the far pass. The 95th percentile frame took 19.87 ms and 8.9% of frames exceeded 16.67 ms. From 6–32 seconds it averaged 86.29 FPS with a 17.72 ms 95th percentile. The run peaked at 14.6 km/h, logged zero audio underruns and had no district publication. It does not establish a sustained 60 FPS minimum. The initial cold launch spent 47.7 seconds in the first frame and was excluded from the warmed results.

### Cloud shadow sampling by distance

A low cloud layer used to cost up to eight samples per pixel even on distant hills. The shader now merges shadow samples as the receiver recedes. It keeps the original sampling within 625 m and reaches four samples at 1,375 m. For high light angles the second transition ends at 3,250 m with two samples. Shallow angles retain more samples to cover the longer horizontal path. Sky rays, the single grid and the number of GPU passes remain unchanged.

On the same road test the added far-pass time for 1% cover fell from 1.942 to 0.774 ms (60%). Across all six GPU intervals the added cost fell from 2.961 to 1.802 ms (39%). These figures compare cloudy and clear blocks within each run. They exclude cold pipeline compilation.

A temporary Vulkan compute test compared the new ray integration with the original sampling at 16,384 points on a 140 m grid. It tested clear, 1%, 40%, mixed and overcast skies with a 900 m low cloud base and light direction Z values of 0.14, 0.38 and 0.90 on the Radeon 660M and RTX 3050 Ti Laptop GPU. Rays within 625 m matched the reference. Beyond 3,250 m the largest change in mean transmission was 1.31 percentage points. The largest mean absolute difference across individual points was 5.43 percentage points. Distant shadow edges can shift. The moving camera check below covers the final image.

The separate warmed Release drive averaged 76.26 FPS with a 21.78 ms 95th percentile and 12.0% of frames above 16.67 ms. The far pass averaged 1.49 ms. This drive included a district publication at 27.34 s, which the earlier 81.48 FPS drive did not. The different streaming workloads and live weather limit comparisons of overall FPS. The first cold frame took 47.1 seconds.

### Moving camera cloud shadow check

Cloud shadows stayed visible across terrain and districts with building and vegetation billboards on both sides of the 3,200 m depth split. The sampled frames showed no broad flash, repeated flicker across the scene or missing band of shadow. Small local brightness changes remained visible along the riverbank at low sun.

A temporary capture build used the Release shaders on the RTX 3050 Ti Laptop GPU. The free camera moved back from a fixed point beside the Danube in Budapest, from 500 to 3,500 m. Distances refer to the centre target. Objects elsewhere in the frame cross each threshold at different times. Both runs used 37% low cloud at 1,500 m with fixed drift offset and no upper layers. Simulated local times on 21 June were 06:30 and 12:45, with solar elevations of about 14.5° and 66°.

Each run captured 94 final 1920 × 1080 frames including one-metre steps from 2 m before to 2 m after each threshold. The table gives the largest absolute change in mean brightness between adjacent one-metre samples, using encoded luma on a 0–255 scale over rows 216 through 1,007 to exclude the HUD.

| Target distance | Low sun | High sun |
| --- | ---: | ---: |
| 625 m | 0.065 | 0.216 |
| 1,375 m | 0.014 | 0.022 |
| 1,875 m | 0.131 | 0.016 |
| 3,200 m | 0.049 | 0.017 |
| 3,250 m | 0.004 | 0.009 |

Another 81 captures repeated three crossings in both directions. The largest initial change at 626–627 m coincided with the building billboard count rising from 61,271 to 69,005. After warm-up, the change at that step was at most 0.018. At low sun near 1,875 and 3,200 m, some 24 × 24 pixel patches changed by up to 15 levels. The changes varied between passes. These images do not isolate their cause.

At five fixed distances per angle, the low layer was enabled, disabled and restored while overall cloud cover stayed constant. At 3,251 m, 24.6% of the patches at high sun and 42.1% at low sun were more than ten levels darker with the layer present, averaging the two enabled frames. These comparisons show shading across the view but cannot identify each receiver individually.

The local gallery at `build/play-delivery/perf/cloud-traverse/index.html` groups the 188 moving frames and 30 fixed controls. Repeat captures are in `build/play-delivery/perf/cloud-repeat/`. Synchronous readback and PNG writes slowed the capture build. The FPS overlay during capture cannot measure normal gameplay speed, and sampled frames cannot rule out brief flicker between captures.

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
