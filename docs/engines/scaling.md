# Progressive duct scaling

Interactive predictive engines scale automatically. Both `--engine-flight-rig`
and `--engine-flight-rig-cruise` use float with automatic AVX gas recovery
on supported CPUs. The older `--engine-flight-rig-mesh` command aliases the
cruise run. The [scheduler](../../src/engine/engine_scheduler.hpp) measures
each independent shaft's processing time against its budget (2 ms in the rig).
An engine running forward with ignition
and fuel enabled moves down one level per 60 ms of consecutive overload.
It moves up one level per 60 ms below 80% of budget. A change of direction
starts a fresh window. The short rig changes inputs every 24 ms, so it
stays at full resolution. Coupled loads and explicit full-resolution runs
retain their original mesh. The live world still uses legacy physics.

The first reduction uses the [previous 1/38 m target](mesh.md).
Each subsequent reduction removes one cell from every duct still above
two. The target count is computed from the first coarser mesh each time,
so a step back restores exactly the previous counts.

| Time under continuous overload | Cells per intake | Cells per exhaust | Stock V12 | Four V12s |
|---:|---:|---:|---:|---:|
| 0 ms | 8 | 7 | 180 | 720 |
| 60 ms | 8 | 6 | 168 | 672 |
| 120 ms | 7 | 5 | 144 | 576 |
| 180 ms | 6 | 4 | 120 | 480 |
| 240 ms | 5 | 3 | 96 | 384 |
| 300 ms | 4 | 2 | 72 | 288 |
| 360 ms | 3 | 2 | 60 | 240 |
| 420 ms | 2 | 2 | 48 | 192 |

Each change conservatively transfers gas and clears incompatible replay
history. At the minimum, further misses leave the mesh alone so phase
learning can finish. Changes in inputs, ownership, coupling, explicit
full mode or a rejected replay restore the original resolution. The
regression test exercises the entire ladder in both directions and cuts
fuel 57 µs into a request at the two-cell limit.

## Accuracy at the minimum

The 1.32 s held V12 comparison at 2,000 rpm reached 48 cells and entered
replay twice, reusing 240.04 ms of gas exchange. Against a 180-cell full
float run, maximum sampled cylinder pressure deviation was 2.11%.
Indicated work changed by −0.336%, metered fuel by −0.348% and gas-to-wall
heat by −0.222%. All three cumulative differences exceeded the 0.2%
limit. The benchmark reports `within_v12_limits=0`. The thermal ledger
residual was 1.46 × 10⁻⁹ J.

In the separate [one-metre pulse test](mesh.md#numerical-tests), directly
switching from 40 to two cells and back gave worst float errors of
20.04% in arrival time and 85.27% in reflected amplitude over 204 switch
pairs. These exceed the 2% and 10% limits. This severe pulse test uses
two cells across an entire metre. The shorter stock runners have different physical cell lengths. Use fixed
resolution for wave-sensitive analysis.

## Rendered four-engine measurement before the default changed

All four engines reached 48 cells at 420 ms and stayed there for 1,040
frames. The first flight input change at 2.5 s restored 180 cells each.
All four replayed some phase history and engine two windmilled with zero
metered fuel after cutoff. The [capture summary](scaling-results.csv)
compares each shaft with the earlier full float reference under the
[same inputs](adaptive.md). Maximum sampled speed difference was 5.86 rpm.
Maximum absolute differences across engines were 0.356% in cumulative
absorbed work and 0.566% in metered fuel.

The x64 Release run on the Ryzen 5 6600H averaged 9.56 ms per 2 ms of
simulated time through the final protected worker completion before drawing.
The 95th percentile was 15.37 ms. Frames at 48 cells averaged 8.74 ms.
All 1,274 deadlines were missed. The earlier [168-cell policy](mesh-variable.csv)
averaged 15.36 ms. That is a comparison across separate runs. Each level
occurs at different engine speeds and stages of replay.

## Default cruise verification

These measurements used the [interactive candidate](interactive-candidate.tsv).
For this exact version use a separate clean copy, apply
`git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-driving.patch`, then
`git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-gpu.patch`, then
`git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-pacing.patch`, then
`git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-live.patch`, then
`git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-stalls.patch`, then
`git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-latency.patch`, then
`git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-worker.patch`, then
`git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-single.patch`, then
`git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-tick.patch` followed by
`git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-road.patch` followed by
`git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-interactive.patch`
and verify with `tests/Test-EngineCandidate.ps1 -Interactive`. The later
[road candidate](predictive-road.md) corrects rounding in fresh gas transport.

The [default cruise result](interactive-results.csv) matched the earlier
opt-in run across 5,096 engine records at printed precision, excluding
worker time, deficit and presentation counters. All four shafts reached
48 cells after 420 ms of overload, spent 1,040 frames at the minimum and
returned to 180 cells for the input changes. The short default run retained
180 cells for all 36 frames. No special mesh flag was used.

On the Ryzen 5 6600H, the default cruise group averaged 10.36 ms per
2 ms interval, with p95 of 16.89 ms and p99 of 22.27 ms. All 1,274
intervals missed the deadline. The [compatibility report](compatibility.md)
describes the live workloads and remaining qualification gaps.

## Reproduce

Run the [current candidate](continuity-candidate.tsv) from the project root
in PowerShell 7. Run the two rig captures separately. For the historical
[scaling experiment](scaling-candidate.tsv), use a separate clean copy,
apply `git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-driving.patch`, then
`git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-gpu.patch`, then
`git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-pacing.patch`, then
`git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-live.patch`, then
`git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-stalls.patch`, then
`git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-latency.patch`, then
`git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-worker.patch`, then
`git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-single.patch`, then
`git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-tick.patch`,
then `git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-road.patch`,
then `git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-interactive.patch`
then `git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-scaling.patch`,
verify with `tests/Test-EngineCandidate.ps1 -Scaling` and use
`--engine-flight-rig-mesh` for the second capture.

```powershell
tests/Test-EngineCandidate.ps1
cmake --build build --config Release --target engine_replay_tests CombustionEngineModel
ctest --test-dir build -C Release -R '^engine_replay$' --output-on-failure
build/Release/engine_replay_tests.exe engines --mesh-waves
build/Release/engine_replay_tests.exe engines --mesh-budget
$app = 'build/Release/CombustionEngineModel.exe'
& $app --engine-flight-rig-cruise-full > build/full.csv
& $app --engine-flight-rig-cruise > build/scaling.csv
tests/Measure-FlightRig.ps1 -Cruise -Path build/scaling.csv -FullFloat build/full.csv
```
