# CPU scene preparation and vehicle exhaust

## What changed

The [scene stage analyzer](../../tests/Measure-SceneStages.ps1) matches the frame IDs emitted by the Vulkan view with the timestamps in the live trace. It calculates percentiles for each CPU stage and reports each stage's mean on the slowest 5% of complete frame intervals. The default selection starts at 12 seconds to isolate sustained driving. The full route also includes entry, cranking, cold terrain loading and an injected 150 ms delay.

The slowest 5% of frames in the initial driving sample averaged 62.61 ms. Scene preparation accounted for 41.74 ms and the road stage for 33.08 ms. Each replacement of streamed building footprints invalidated the traffic obstacle index. [Traffic scenery](../../src/car/traffic.hpp) now stores cell heads and links in contiguous arrays. The 4,300 m obstacle cutoff, 24 m cells, within-cell order, vehicle population policy, geometry and LOD selection are unchanged. The renderer still sees immutable snapshots. A regression fixture compares ordered obstacle queries with the original sparse grid at cell boundaries, negative coordinates, overlapping objects and the edges of the loaded region.

## Player sound

The T4 samples the change in signed exhaust mass at each predictive integration step. Legacy cars and the launch use the workshop's pressure recorder with the installed tailpipe connections. The two-stroke launch uses one revolution per cycle and road vehicles use two. The [vehicle feed](../../src/audio/vehicle_exhaust.hpp) hands the mixer a single summed outlet signal at 24 kHz. A new ignition session gets a new feed. No simulation object is read on the mixer thread.

The [vehicle mixer](../../src/audio/vehicle_engine_sound.hpp) uses the workshop's ExhaustRadiation and EngineAudioSynthesis with the same 100 per kPa gain, spatial filters, compressor, room response and stereo limiter. It mixes the resulting stereo exhaust once into the existing 24 kHz vehicle and ambience output. The stationary workshop has its own 48 kHz output and separate bank positions. Air propeller, inertia starter and blower effects are disabled on the vehicle channel. Ambient traffic retains its inexpensive pulse voices.

The vehicle feed starts with 33 ms of measurements and holds up to 200 ms, separately from the output device. Every 10 ms block consumes fresh flow first. A player vehicle uses the latest cycle for a missing tail, with a 250 ms cutoff. A cranking engine or an incomplete cycle uses up to 20 ms of recent measurements. Fresh input takes priority on the next read. The stand uses 5 ms refills when the device reserve is low. The automatic gas replay mode used in some flight experiments is independent of audio and stays off on the player road path.

An unattended truck or boat can replay up to two seconds before fading to silence. The stand also uses the longer recording while driving, aboard the boat or using the free camera. Ambient traffic generates its own firing cadence and has no recording to loop.

Each exhaust mixer keeps a fixed ring of the latest two seconds plus 10 ms of lead-in. Only original pressure samples enter the ring. A speed change over 6% from the start of the current segment or a return to cranking restarts accumulation for the longer loop. The mixer uses as many whole cycles as fit at the current RPM. The last 10 ms blend into the lead-in before the first cycle, with one shared cursor for both banks. All transitions use weighted averages to stay within the source peaks. A 3 ms ramp handles entry, return to fresh samples and vehicle timeout.

The first vehicle trial used a 125 ms feed and required a full cycle at 400 RPM or more. An extended frame during cranking left 4,703 samples unfilled and 216 overwritten with zero reported device underruns. This prompted the short cranking fallback and larger bounded feed. The road analyzer rejects missing vehicle telemetry, unfilled samples and overwrites on fullscreen runs.

## Sound checks

The [scene tests](../../tests/engine_scene_tests.cpp) fed the last 200 ms of actual exhaust from each road engine through the stereo mixer. They check finite, bounded, non-silent output with no replay while data is available, a bridge after the feed is empty and a fade on source removal. The values below are linear stereo RMS at a fixed listener position. Different RPM and loads prevent interpreting their ratios as accuracy comparisons.

| Installation | RPM | Stereo RMS |
| --- | ---: | ---: |
| T4 predictive live | 1,954 | 0.06380 |
| T4 predictive 20 µs | 1,947 | 0.06138 |
| Austin Seven legacy | 2,070 | 0.03511 |
| Fiat 508 S legacy | 2,945 | 0.04235 |
| Mercedes 170 V legacy | 3,335 | 0.05308 |
| Austin Seven predictive test | 1,471 | 0.01003 |
| Fiat 508 S predictive test | 2,102 | 0.01540 |
| Mercedes 170 V predictive test | 2,500 | 0.01273 |

The [boat test](../../tests/boat_tests.cpp) checked a one-revolution cycle and nonzero outlet flow at idle. The synthetic mixer test covers an empty block during cranking, a half-full block, protected mode, overflow accounting and a cold installation. The stand tests check bank alignment and the join back to live exhaust. These automated checks cannot establish whether the player hears a click.

## Visible road comparison

The four muted Release runs used the same scripted T4 route on the RTX 3050 Ti Laptop GPU, driver identifier 2588573696, in monitor-bound 1920 × 1080 fullscreen. The stand V12 remained active. Streamed terrain and the resident fleet varied. These are short diagnostic runs with a deliberate delay, not the three protected windows. The [stage breakdown](live-scene-stages.csv) uses complete intervals beginning at or after 12 s. Full-route FPS uses presents divided by total wall time. Full-route frame percentiles use consecutive presentation timestamps.

| Trace and build | Full FPS | Full p95 / p99 ms | Driving FPS | Driving scene mean / p95 ms | Traffic at end |
| --- | ---: | ---: | ---: | ---: | ---: |
| scene-before 208318F7 | 51.59 | 51.85 / 67.72 | 55.15 | 6.40 / 38.15 | 590 |
| scene-flat 38E767B9 | 54.80 | 48.78 / 55.86 | 59.79 | 4.10 / 9.37 | 578 |
| scene-audio B69B3C19 | 54.90 | 49.16 / 55.98 | 59.73 | 3.73 / 8.88 | 569 |
| scene-refill 0BDFBD75 | 55.03 | 49.59 / 55.23 | 59.99 | 3.73 / 9.01 | 569 |

Replacing the traffic index alone reduced the peak road stage from 51.05 to 9.83 ms. The largest change to the detail scale was −0.05 in each trace with no upward oscillation. The final detail scale increased from 0.749 to 0.854. Route identity, distance boundaries and traffic retention passed the scene tests. These counters do not establish that no object visibly popped. Individual frame inspection remains open.

Final executable SHA-256 `0BDFBD75A00958A2865C81C8EFEAB6685A6DC704865B3C736679C93F6AB1D889`. All 11 Release CTest cases passed, as did the separate predictive petrol, fixed T4 and synthetic analyzer checks. The final run presented 1,762 frames in 32.021 s. It used 680,353 measured vehicle samples and 5,567 fallback samples (232 ms, 0.81%), with zero overwritten and zero unfilled samples. The stand replayed 2.925 s separately. Minimum sampled stand reserve was 50 ms, with zero reported producer starvations or device underruns. Muted playback leaves audible continuity unverified.

The final run missed the full-route 60 FPS target, skipped 0.338 s of road time and 2.936 s of stand time, and exceeded 16.67 ms on 573 intervals. In sustained driving, the slowest 5% of frames averaged 51.47 ms with 3.70 ms in scene preparation. The last three reporting intervals averaged 4.23–5.78 ms waiting on the Vulkan fence. Per-frame presentation, fence and GPU timings are needed to attribute the remaining delays. Predictive rollout remains on hold.

## Reproduction

For the [sound-on comparison](live-presentation.md), add `--benchmark-audio` to the launch command. Use the same switch on long listening runs. Without it, scripted runs remain muted.

Run the Release application from the project root. The following diagnostic opens a muted fullscreen window and uses streamed scenery.

```powershell
./build/stable/Release/CombustionEngineModel.exe --engine-road-live --visible-benchmark --debug-fps > build/stable/route.csv 2> build/stable/route.err
./tests/Measure-SceneStages.ps1 -Path build/stable/route.csv -DisplayLog build/stable/route.err
ctest --test-dir build/stable -C Release --output-on-failure --parallel 3
./build/stable/Release/engine_scene_tests.exe engines --predictive-petrol
./tests/Test-LiveMeasurements.ps1 -Build build/stable
```
