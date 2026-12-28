# Single V12 worker cost

See [input response measurements](worker-latency.md) for the next version.

The [earlier rendered trials](single-flight.md) advanced 42.464–46.378 s
during each 120 s window. The short run completed 5.42 s in 20 s.
The diagnostic below separates CPU work that ran together in those trials.

## Isolating the cost

The first instrumented run measured the original adaptive worker on the
sea-level stage for 2.5 simulated seconds. Timings are wall microseconds
per 2 ms exchange. Each interval includes synthesis with no playback
device and copies of the annular loads. This profile excludes rendering
and CFD. The controller receives a fixed 3 ms demand so the probes never
decide when resolution changes. All values are simulation measurements.

| Phase | Original sea-level mean (µs) |
| --- | ---: |
| Gas step limits | 62 |
| Nozzle flow | 631 |
| Interior duct transport and recovery | 670 |
| Boundary flux posting | 270 |
| Final state recovery and synchronization | 380 |
| Cylinder motion and combustion | 511 |
| Accessory and thermal services | 700 |
| Shaft mechanics | 137 |
| Blade loads | 52 |
| Audio | 124 |
| Wake publication | 0.42 |
| Total including history and other work | 3612 |

A 2 ms exchange took 29.39 shaft steps and 107.24 gas substeps on
average. The gas network alone took about the whole interval. The
circuit solve also ran on every shaft step. Wake publication was cheap
on this worker. The separate cost of consuming those loads matters in
the integrated run.

## Changes

* In adaptive free running, accumulate crank travel and time between
  electrical solves. Continue charging the previous generator torque
  to the shaft on each step. Solve at the first tick reaching 1 ms,
  before a control change and at the end of each request. Starter duty
  and field changes still get immediate solves.
* Under overload a free propeller can shed one mesh level and one tick
  level per 2 ms exchange. Refinement still needs 60 ms of spare time.
  The tick ceiling is 200 µs and predicted travel is limited to 3.5°.
  Preserve crank sample alignment, valve and ignition events, and
  immediately restore the 20 µs reference grid on control changes.
* Vectorize eight float species in two four-wide operations on MSVC x64.
  Keep eight-lane AVX thermodynamic recovery with runtime detection.
  Skip closed links and use bounded approximations to isentropic flow
  in adaptive free running. The tests compare the enthalpy drop and
  sonic pressure ratio with double-precision expressions.
* The rendered single-engine rig uses a one-way stationary workshop
  wake. The blades integrate each annulus every tick. CFD receives
  averaged loads about every 16 ms. It uses one lane and a 28 × 24 × 18
  grid (12,096 cells, original target 271,585). This reduces spatial
  detail. The propeller still uses prescribed flight inflow. These wake
  settings do not transfer to a coupled test stand.
* At the two-cell floor under adaptive free running with float, limit
  the Courant number to 0.6 and aggregate withdrawal from a donor
  to 12% per substep. Keep both the local signal-speed bound with
  taper correction and the shared inventory check. The fixed reference
  and finer resolution use the original limits (0.4 and 8% on nonsmooth
  flow). This is an accuracy tradeoff. The isolated 0.4 and 8% pilot
  used 84 substeps per exchange and changed fuel by −0.241%.
* The rig now begins each exchange at the beginning of its interval
  and publishes no earlier than its end. The budget controller includes
  any inherited lag. The playback worker expands both exhaust banks
  from their shared timeline and runs the synthesizer and device writes.
  A full queue of 32 batches applies backpressure. Every submitted
  sample must render, including a possible final batch that completed
  late. Draining the queue gives no credit on the engine clock.

## Three-stage numerical comparison

The [new phase profile](worker-phases.csv) covers 3,750 exchanges over
7.5 simulated seconds. The stages use the same three sets of altitude,
inflow and commanded pitch as the [flight fixture](single-flight.md).
The [full reference](worker-full.csv) keeps 180 cells and 20 µs throughout.
The isolated profile still synthesizes audio inline for cost attribution.
It uses the default 2 ms blade exchange and no CFD or device. Timings
include probe overhead. The first sea-level profile and these three-stage
profiles have different durations and operating points.

The adaptive profile averaged 1.821 ms versus 16.549 ms for the full
reference. It took 12.14 shaft steps and 58.40 gas substeps per
exchange. The [paired trace comparison](worker-comparison.csv) measures
total shaft work −0.149%, metered fuel −0.613% and thrust impulse −0.095%
against the fixed float reference. Maximum absolute differences at
corresponding 2 ms endpoints were 2.94 rpm, 0.0146 V and 0.00000531 of
battery capacity. The fuel discrepancy exceeds the 0.2% work and fuel
target used in the separate held-speed qualification. This flight check
cannot qualify the coarsened physics or establish agreement with a real
engine.

## Timing protocol

Use the [original fixture and timing rules](single-flight.md) on the same
Ryzen 5 6600H, Balanced power scheme, x64 Release build, cached terrain
and hidden Vulkan workshop. The 20 s diagnostic switches input every
0.9 simulated seconds. The 150 s runs use 2.5 s stages. Each long result
counts only releases in the final 120 wall seconds. The first 30 s
still contribute to accumulated lag. The limit is a 2 ms final backlog
and at most 2 ms change over the measured window. The trace must have
all three stages, real traffic, active terrain, advancing CFD, a live
audio device, no skipped engine time and no reported CFD skips.
The engine clock cannot pass a missed deadline by waiting after the test.
Audio underruns, peak queue depth, interval overruns and peak lag are
reported separately. A pass at the window boundary does not guarantee
completion of every interval within 2 ms.

A first short prototype with the original wake grid advanced 17.354 s
in 20 s while the CFD solver skipped about 14.78 s. A smaller two-lane
wake removed the skips but the engine completed 16.204 s. With the
revised gas caps and one-lane averaged wake, inline playback reached
19.796 s. Those development runs motivated the bounded audio worker
and the additional wake accounting. The changes were combined, so
these results do not isolate the effect of any single change.

## Active-world results

**The single V12 sustained real time in all three measured windows.**
The [results](worker-flight.csv) include 60,000 consecutive exchanges per
window. Each started and finished with 2 ms of lag. All runs used terrain
signature 15308813183863026811, 49 elevation tiles, 22 vector tiles and
750 peak traffic entities. No engine interval or CFD time was skipped.
The earlier solver advanced 42.464–46.378 s in the same wall interval.
The changed wake grid, scheduling and adaptive limits all contribute to
the new result.

| Run | Simulated / wall (s) | Mean (ms) | p95 (ms) | p99 (ms) | Over 2 ms | Peak lag (ms) | Frame p95 (ms) | Audio underruns |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 1 | 120 / 120 | 1.664 | 2.068 | 2.423 | 4714 | 50.040 | 36.13 | 1 |
| 2 | 120 / 120 | 1.629 | 2.041 | 2.394 | 3876 | 37.651 | 36.09 | 0 |
| 3 | 120 / 120 | 1.664 | 2.068 | 2.430 | 4609 | 43.361 | 35.84 | 0 |

All three runs rendered 3,750,001 exhaust samples per bank including
warm-up and the final queued batch. A device underrun occurred at about
70.09 s in run 1 and another during warm-up at 17.59 s in run 3.
The measured engine time excludes asynchronous playback. It includes
queue submission and any wait when the queue is full.

The worker spent 119.29–119.32 s at 48 cells and replayed 11.06–11.46 s
per window. Full mesh and base tick were restored 48 times per window,
at every stage change. These exchanges averaged 13.55–13.94 ms. All
three peak delays occurred within 76 simulated milliseconds of a stage
change. The next latency work should focus on the cost of restoring and
coarsening the mesh after a control change. The isolated phase timings
include compiler activity elsewhere on the host. The three timed runs
were performed sequentially after compilation and testing finished.

The [four-engine cruise regression](worker-four.csv) exercised replay
on every shaft, fuel cutoff and windmilling on shaft two, with 141 group
deadline misses in 1,274 exchanges. It used the prior fixed float cruise
trace as reference. Measured actuator positions differed by at most
0.00000037 rad. These are outputs of the rate-limited manual actuator.
The analyzer checks each trace against the drawing's actuator rate and
bounds rounding per tick plus CSV precision. A deliberately corrupted
pitch increment was rejected. This regression does not qualify the
maximum flight workload.

The normal flight result applies to this motored-start V12 with prescribed
flight inputs in the rendered workshop. It does not cover an aircraft
trajectory, live streaming of terrain, cold starting, fixed-resolution
operation or the remaining protected workloads. Ordinary live hosts keep
their existing solver pending the numerical and workload checks.

## Reproduce

Start in a separate clean source copy. Use the [worker manifest](worker-candidate.tsv), PowerShell 7, an x64
Release build and the same cached workshop terrain. Compare runs only
when their local terrain signatures match. Run the jobs sequentially.

```powershell
git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-driving.patch
git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-gpu.patch
git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-pacing.patch
git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-live.patch
git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-stalls.patch
git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-latency.patch
git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-worker.patch
tests/Test-EngineCandidate.ps1 -Worker
cmake --build build --config Release --parallel 5
ctest --test-dir build -C Release --output-on-failure
tests/Measure-EngineCost.ps1 -Interactive -Instrument -CompareFull
build/Release/CombustionEngineModel.exe --engine-flight-rig-single > build/worker-short.csv
tests/Measure-SingleFlight.ps1 -Path build/worker-short.csv
foreach ($i in 1..3) {
    build/Release/CombustionEngineModel.exe --engine-flight-rig-single-long > "build/worker-final-$i.csv"
    if ($LASTEXITCODE) { throw "Run $i failed" }
}
tests/Measure-SingleFlight.ps1 -Long -Path build/worker-final-1.csv,build/worker-final-2.csv,build/worker-final-3.csv
```

The phase probe writes time series and summaries beneath
`build/engine-batch-interactive-float-phases` with file suffixes for the
adaptive trace, full reference and comparison. Leave off `-Instrument`
to time the same isolated workload without internal probes. The
[previous report](single-flight.md) includes the reverse patch to
restore the preceding solver and its trace format in a separate copy.

