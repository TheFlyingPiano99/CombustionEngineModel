# Single V12 in the active workshop world

See the [worker profile](worker-cost.md) and [input response measurements](worker-latency.md) for subsequent results.

This is the original normal-flight case of [task 10.3](../../openspec/changes/archive/2026-12-28-qualify-predictive-engine-rollout/tasks.md).
It exercises one predictive shaft in a rendered flight-load rig. It has
prescribed flight inputs and no aircraft trajectory. Ordinary driving,
the workshop stand and the aircraft host keep their previous behavior.

## Fixture

The [rig](../../src/app/single_flight_rig.hpp) starts the stock V12 at
180 rad/s in the motored state. The independent worker has a 2 ms budget
and stays in the protected adaptive mode. It honors the same 20–80 µs
tick and 180–48 cell range as the [four-engine rig](tick-scaling.md).
Each of the following stages lasts 2.5 simulated seconds, repeating in order.
Throttle stays at 45% and mixture at 85%.

| Altitude (m) | Inflow (m/s) | Commanded pitch offset (rad) |
| ---: | ---: | ---: |
| 0 | 20 | 0 |
| 1000 | 30 | 0.04 |
| 2000 | 40 | 0.08 |

The propeller sees the prescribed inflow and local air properties.
The CFD worker receives the actual forces on each propeller annulus.
This coupling is one-way because the workshop wake is stationary.
The display reads the same predictive crank, propeller, pressures and
temperatures. Only completed intervals count. The cold geometry assembly
and the parked truck are checked for unintended engine advancement.

Both exhaust banks feed the audio synthesizer at 25 kHz with the playback
device open and master gain at zero. A slow solver leaves gaps in playback.
Frame measurements include the Vulkan presentation and world work.
The per-interval cost measures elapsed time on the protected worker,
including exhaust synthesis, load publication and scheduling. It excludes
time waiting for a deadline, rendering and the separate CFD worker.
The adaptive controller measures its own motor work inside that interval.

## Measurement

Windows, Ryzen 5 6600H, Balanced power scheme, x64 Release build using
Visual Studio 2026. A hidden 1920 × 1080 Vulkan window used the default
view. Windows reported both a Radeon 660M and a GeForce RTX 3050 Ti Laptop
GPU. The [source manifest](single-candidate.tsv) includes the rig, analysis,
engine, audio, airflow and terrain code. Before starting the timer the
rig loaded 49 local elevation tiles and 22 local vector tiles. The terrain
signature includes tile coordinates and source bytes. The view builds
the stationary terrain and advances traffic during the run. There is no
streaming flight across new terrain.

Each independent run uses 30 wall seconds of warm-up followed by 120 s
of measurement. Warm-up backlog stays on the clock. The analyzer counts
every completed exchange in the window. It rejects missing simulation
intervals, invalid load or tick data, replay across a stage change, and
different local terrain inputs between runs. It reports deadline overruns
separately from accumulated lag. A run must finish within one interval of
wall time without accumulating lag or discarding time. No work after
150 s counts toward the result.

## Results

**The single-engine rig missed the real-time requirement in every run.**
The [measured traces summarized here](single-flight.csv) have the same
terrain signature, 750 peak traffic entities, all three load stages and
zero skipped engine intervals. Terrain revision stayed at 1 after the
initial load. End lag includes roughly 19 s accumulated during warm-up.

| Run | Simulated s in 120 s | End lag (s) | Mean / p95 / p99 worker (ms) | Over 2 ms | Frame p95 / p99 (ms) | Underruns |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| 1 | 42.464 | 97.146 | 5.65 / 12.51 / 21.37 | 21227 of 21232 | 51.33 / 59.06 | 304 |
| 2 | 44.252 | 94.990 | 5.42 / 11.44 / 20.56 | 22122 of 22126 | 50.03 / 54.94 | 289 |
| 3 | 46.378 | 92.372 | 5.17 / 11.53 / 19.44 | 23184 of 23189 | 45.98 / 51.44 | 258 |

The worker was busy for 119.94–119.95 s in each 120 s window.
[Process CPU samples](single-cpu.csv) cover shorter windows within the
trials. They measure all application threads together using the change
in Windows process CPU seconds divided by elapsed time. Sampling began
partway through the first run. These figures cannot isolate engine CPU
time. The per-interval worker timings above are elapsed durations.

| Run | At 48 cells (sim s) | Replay (sim s) | Fresh at 48 cells (ms) | Replay at 48 cells (ms) | 180 cells and 20 µs (ms) |
| --- | ---: | ---: | ---: | ---: | ---: |
| 1 | 35.36 | 5.185 | 4.86 | 3.99 | 21.31 |
| 2 | 37.10 | 5.341 | 4.69 | 3.83 | 20.57 |
| 3 | 38.69 | 5.691 | 4.46 | 3.61 | 19.29 |

All three runs reached 80 µs. The two 48-cell means compare intervals
spent entirely in fresh integration or entirely in replay. Mixed intervals
still contribute to the overall means. Full resolution includes transient
input changes. The rows compare different operating conditions within a
run and cannot isolate a causal speedup. Even the fastest replay mean
exceeded the budget by 80%. Increasing replay coverage alone is unlikely
to close that gap. The next performance measurement should separate
cylinder and shaft integration, gas transfers, propeller work, exhaust
synthesis and airflow publication at the two-cell floor.

The [short check](single-check.csv) is a diagnostic only. The remaining
road and towing, stand, maximum-flight and crowded-airfield cases still
need integrated qualification. The four-engine slowdown is deferred.
The live switch remains gated.

## Reproduction

Use a separate source copy to restore this earlier version. Run PowerShell 7
from the repository root with the workshop terrain in
the local application cache. Run the hidden Vulkan jobs in sequence on
an otherwise idle host. The short form uses a 20 s diagnostic window and
0.9 s input stages. It cannot qualify as a long run.

```powershell
git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-driving.patch
git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-gpu.patch
git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-pacing.patch
git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-live.patch
git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-stalls.patch
git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-latency.patch
git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-worker.patch
git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-single.patch
tests/Test-EngineCandidate.ps1 -Single
cmake --build build --config Release --target CombustionEngineModel engine_replay_tests
ctest --test-dir build -C Release -R '^engine_replay$' --output-on-failure
build/Release/CombustionEngineModel.exe --engine-flight-rig-single > build/single-check.csv
tests/Measure-SingleFlight.ps1 -Path build/single-check.csv
foreach ($i in 1..3) {
    build/Release/CombustionEngineModel.exe --engine-flight-rig-single-long > "build/single-long-$i.csv"
    if ($LASTEXITCODE) { throw "Run $i failed" }
}
tests/Measure-SingleFlight.ps1 -Long -Path build/single-long-1.csv,build/single-long-2.csv,build/single-long-3.csv
```
