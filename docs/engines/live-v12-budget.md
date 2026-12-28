# V12 timing and player engine checks

The Release build with SHA-256 `4CB1A6DC59D9B1BA18D823F0BE3A2E37DD2365F23734BE59CF2EB320541D04DE` keeps the experimental predictive T4 and existing defaults elsewhere. The stock V12 on the live workshop stand still uses the legacy solver. Its worker now measures how much wall time a batch requires and can combine two or three 40 µs intervals under load.

## Workshop worker

The [controller](../../src/engine/stand_budget.hpp) samples batches over at least 20 ms of simulated time. It keeps 40 µs during cranking, outside 1200–3050 RPM and during rapid speed changes. After 100 ms of steady operation, cost above 80% of simulated time permits one step up in stride per observation. Sustained headroom for 500 ms restores one accuracy level when the projected cost at that level is below 60%. The worker waits for whole groups when it is ahead. Remaining demand stays on the base grid. The existing live overload limit and skip counters still apply.

No-skip runs, other stock engines and custom or rebuilt installations retain the base grid. The stand timing rows report the selected interval, cumulative combined steps and number of changes. [Controller tests](../../tests/live_continuity_tests.cpp) exercise overload, restoration and overspeed. The [stand probe](../../tests/stand_cost.cpp) separately requests adaptation on a protected worker and verifies a maximum 40 µs interval, zero scaled steps and zero skipped time.

## Matched load sweep

The probe begins at 1200 RPM with mixture 0.8, fuel pump and ignition enabled and radiator open. Throttle is 75% for three seconds, 55% for two and 85% for one. It compares each second against 40 µs integration. The live screening limits are 2% for mean RPM and 5% each for integrated shaft work, fuel use and mean exhaust pressure. These are engineering comparisons against the existing solver. They provide no independent validation of physical accuracy.

| Profile | Wall time for 6 s | Seconds within all limits |
| --- | ---: | ---: |
| 40 µs reference | 6.065 s | 6/6 |
| Adaptive | 3.871 s | 6/6 |
| 80 µs | 2.992 s | 5/6 |
| 100 µs | 2.356 s | 5/6 |
| 125 µs | 2.130 s | 4/6 |
| 200 µs | 1.299 s | 0/6 |

The [per-second results](live-v12-stand.csv) label adaptive rows with tick zero. The probe supplies 12 ms of simulated worker cost per 10 ms of demand to make the decisions repeatable. Wall times are measured separately and include sampling. The maximum absolute adaptive differences were 0.191% in mean RPM, 2.683% in work, 1.857% in fuel and 1.470% in mean pressure. All fixed coarser alternatives failed at least one acceleration interval. During the last three seconds the adaptive calculation took 1.179 s versus 3.319 s at 40 µs.

## Fullscreen road comparison

The [short route](live-stability.md) runs the loaded workshop V12 alongside the predictive T4. All three builds used muted 1920 × 1080 fullscreen on the same laptop with X-Plane closed. These runs include entry, cranking and an injected 150 ms delay. Traffic and streamed terrain varied. Percentiles use consecutive frame timestamps after the first frame.

| Build | FPS | p95 / p99 ms | Stand s / wall s | Stand rate over final 20 s | Road skip s | Underruns | Traffic at end |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| F615A910, earlier fixed stand | 49.95 | 59.44 / 70.50 | 17.803 / 32.073 | 60.11% | 0.230 | 1 | 596 |
| 0DE77054, adaptive | 50.83 | 57.18 / 73.32 | 30.118 / 32.027 | 99.89% | 0.401 | 0 | 576 |
| 4CB1A6DC, whole groups | 52.47 | 55.47 / 67.24 | 31.856 / 32.055 | 100.00% | 0.128 | 0 | 583 |

The last run presented 1,682 frames. The stand changed stride seven times, skipped 0.197 s cumulatively and spent 51.3% of the final 20 s in worker batches. The minimum sampled exhaust reserve was 50 ms, with zero producer starvations and no measured cycle replay. Muted output cannot establish click-free sound. The run missed 60 FPS and the zero-skip requirement. It does not qualify a sustained workload.

In the final reporting interval, CPU scene preparation took 8.14 ms, truck simulation averaged 4.76 ms and peaked at 18.98 ms, scenery took 1.08 ms and GPU fence waits averaged 1.14 ms. Work overlaps across threads. The next rendering investigation should time the individual scene preparation stages and compare the slowest frames on the same route.

## Predictive V12 cost

The [isolated predictive comparison](../../tests/interactive_cost.cpp) covers 3,750 successive 2 ms exchanges, including exhaust synthesis and propeller loads. It excludes the Vulkan renderer, playback hardware and CFD worker. The original reference uses 180 duct cells, 20 µs integration and no gas replay. Its mean cost was 11.924 ms per exchange in the paired adaptive run. The adaptive solver averaged 1.498 ms, with total work +0.177%, fuel −0.173%, thrust impulse +0.076% and a maximum speed difference of 3.45 RPM. The probe supplies sustained demand rather than using timing overhead to choose a resolution.

The reference missed the 2 ms budget. For the next trials I used 48 cells at a fixed step and no replay. Limits declared before testing were 1% for integrated work, fuel, thrust impulse and maximum relative RPM error, and 5% for mean exhaust pressure. The 200 µs trial averaged 2.257 ms and missed 2,447 of 3,750 intervals. Its reference averaged 13.214 ms. Errors were +0.095% work, −0.200% fuel, +0.039% thrust impulse, 0.164% maximum relative RPM difference and +0.027% mean pressure. It failed the timing screen. No qualification setting or live predictive default was changed.

With the same limits and cell count, the next fixed trial used eight 250 µs steps per exchange. The reference averaged 11.830 ms. Work changed by +0.231%, fuel by −0.097%, thrust impulse by +0.105% and mean pressure by +0.016%. The largest speed difference was 5.27 RPM or 0.264%. The two repeats matched all recorded physical fields at every exchange. The second run exceeded the mean budget and finished an estimated 196 ms behind.

The next evenly divisible step was 400 µs, five steps per exchange. The reference averaged 13.550 ms. Work changed by +0.539%, fuel by +0.145%, thrust impulse by +0.260% and mean pressure by −0.108%. Maximum speed difference reached 10.88 RPM or 0.556%. All three runs matched on recorded physical fields and cleared the estimated backlog by the end. This is a candidate for integrated trials only. Peak backlog reached 111 ms in isolation and the three short trials exclude contention from the rest of the world.

| Fixed step and trial | Mean per 2 ms | Exchanges over 2 ms out of 3,750 | Estimated peak backlog | Estimated final backlog |
| --- | ---: | ---: | ---: | ---: |
| 200 µs | 2.257 ms | 2,447 | 1,025.54 ms | 968.94 ms |
| 250 µs, first | 1.986 ms | 1,881 | 249.94 ms | 1.08 ms |
| 250 µs, second | 2.045 ms | 2,210 | 304.99 ms | 196.28 ms |
| 250 µs, third | 1.994 ms | 1,803 | 239.62 ms | 1.73 ms |
| 400 µs, first | 1.955 ms | 2,065 | 111.15 ms | 0.00 ms |
| 400 µs, second | 1.735 ms | 1,348 | 34.49 ms | 0.00 ms |
| 400 µs, third | 1.774 ms | 1,541 | 27.28 ms | 0.00 ms |

The [timing script](../../tests/Measure-EngineCost.ps1) estimates a serial worker's backlog by adding each elapsed cost, subtracting 2 ms and flooring at zero after each exchange. Spare time can clear earlier delays. These estimates exclude host scheduling and trace output. The isolated screen checks mean cost and final backlog against one exchange. A pass cannot qualify the integrated workload.

## Predictive installation checks

The [14 drawing checks](live-motored-stock.csv) held a predictive shaft at 1200 RPM for 100 ms and compared a freshly reloaded legacy assembly with an untouched one before and after cranking. The first fixture used a stationary charge at an imposed running speed. Ten drawings left the valid temperature range. Using the solver's motored charge for this rotating brake fixture passed all 14. This does not test predictive self-start on the stand or the marine propeller in water.

The [passenger car test](live-petrol.csv) installed each petrol drawing on its own chassis with 20 µs predictive integration. It used the real starter for 1.3 s at 20% pedal, then selected first gear, released the brake and requested 80% pedal for two seconds. The Austin Seven reached 1.97 m/s, Fiat 508 S 3.45 m/s and Mercedes 170 V 4.19 m/s. All three fired, used fuel and moved while the legacy assembly remained at time zero. These tests use an explicit fixed-grid installation. Interactive passenger cars retain legacy physics.

All 11 Release CTest cases passed. The fixed-grid T4 advanced 150,000 driving ticks and 40,000 ticks in each towing direction, all at 20 µs. The separate hidden startup and graphics recovery check restored the renderer twice at 130.9 and 683.8 RPM on the same window and reported zero producer starvations or device underruns. Rebuilding the renderer still cost 13.79 s of skipped road time during the fault test.

## Reproduction

Run from the project root using a configured Release build. The last command opens the fullscreen window.

```powershell
cmake --build build/stable --config Release --target ALL_BUILD stand_cost --parallel 3
ctest --test-dir build/stable -C Release --output-on-failure
./build/stable/Release/stand_cost.exe engines
./build/stable/Release/engine_replay_tests.exe engines --stock-qualification
./build/stable/Release/engine_scene_tests.exe engines --predictive-petrol
./build/stable/Release/engine_scene_tests.exe engines --predictive-road-fixed
./tests/Measure-EngineCost.ps1 -Interactive -CompareFull -Build build/stable
./tests/Measure-EngineCost.ps1 -Interactive -CompareFull -FixedLive -Build build/stable
./tests/Measure-EngineCost.ps1 -Interactive -CompareFull -FixedLive -FixedTickUs 250 -Build build/stable
./tests/Measure-EngineCost.ps1 -Interactive -CompareFull -FixedLive -FixedTickUs 400 -Build build/stable
./build/stable/Release/CombustionEngineModel.exe --engine-road-live --visible-benchmark --debug-fps
```
