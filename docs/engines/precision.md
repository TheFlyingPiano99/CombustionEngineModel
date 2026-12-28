# Single-precision V12 experiment

This experiment used double as the default. The [adaptive runtime](adaptive.md)
now uses float. Float reduced mean four-engine processing
time by 16.0% on this machine. It still required 6.66 times the 2 ms budget,
and the difference in cylinder pressure grew over the longer replay. The
[rendered float rig](flight-rig-float.csv) is available for further trials.

## Timing

Windows, Ryzen 5 6600H, MSVC x64 Release, AVX enabled. Each V12 used
25 mm target spacing, a 20 µs tick, the same motored initial condition and
the [prescribed flight inputs](runtime.md#batched-gas-exchange). The float
drawing, gas cells, combustion and propeller used 32-bit values. The code
retains higher precision for the shaft integration, work, impulse and
time accounting. AVX processes eight floats or four doubles at a time.
The existing scalar solver handles unsupported processors and failed groups.

[Rendered measurements](precision-rendered.tsv) cover the four workers
through the final protected completion. Drawing follows the timed work.
Every run presented 36 frames and missed all 36 deadlines. Engine two
windmilled with zero metered fuel during the cut. The default double
records matched the previous double build at printed precision.

| Order | Gas precision | Mean ms | p95 ms | Total for 72 ms |
|---|---|---:|---:|---:|
| 1 | Double | 16.17 | 22.15 | 582.08 ms |
| 2 | Float | 13.39 | 15.22 | 482.03 ms |
| 3 | Float | 13.23 | 15.74 | 476.34 ms |
| 4 | Double | 15.54 | 18.22 | 559.38 ms |

The [isolated probe](precision-final.tsv) ran engine one alone. Medians of
five 72 ms histories after one warm-up were 465.27 and 388.90 ms for double
and 361.62 and 343.98 ms for float, in the same order as the rendered
runs. Scalar float took 502.05 ms. Timing varied across series. These
short tests cannot qualify sustained operation with an active world.

## Numerical differences

The [72 ms comparison](precision-drift.tsv) uses engine 0 for the isolated
probe and 1–4 for the rendered rig. The [one-second comparison](precision-hold.tsv)
extends the last control and ambient conditions on engine one. Both use
2 ms samples. Pressure is cylinder one at equal elapsed time. It includes
the effect of any difference in crank phase. Instantaneous differences
are maxima over the samples. Cumulative fuel, wall heat and summed
propeller work are compared at the end of each run.

| Float relative to double | 72 ms | 1 s |
|---|---:|---:|
| Largest absolute speed difference | 0.0165 rpm | 0.0651 rpm |
| Largest relative pressure difference | 0.0227% | 0.8576% |
| Metered fuel | +0.0038% | +0.0103% |
| Burned fuel | +0.0020% | +0.0034% |
| Gas-to-wall heat | −0.0069% | −0.0099% |
| Absorbed work | +0.0016% | +0.0073% |

The batched and scalar float traces were byte-identical for both lengths.
The Release replay suite checked the hot and cold vector branches directly,
partial batches, interval crossings, negative mass, diesel startup and
the existing balance tests. Cross-precision differences measure numerical
sensitivity only. Neither precision has qualified the integrated workload
matrix or resolved the [Packard validation gap](naca-audit.md).

## Reproduce

Use PowerShell 7 from the project root on an AVX-capable x64 computer.
To reproduce the historical binary, use a separate clean copy, apply
`git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-driving.patch`, then
`git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-gpu.patch`, then
`git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-pacing.patch`, then
`git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-live.patch`, then
`git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-stalls.patch`, then
`git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-latency.patch`, then
`git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-worker.patch`, then
`git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-single.patch`, then
`git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-tick.patch`,
`git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-road.patch`,
`git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-interactive.patch`,
`git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-scaling.patch`,
`git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-mesh.patch`,
`git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-adaptive.patch`
then
`git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-precision.patch`
and verify the [source manifest](precision-candidate.tsv) before rebuilding.
On the current build omit the patches and `-Precision`, and use
`--engine-flight-rig-double` for the full double run.
For timing, repeat the two rendered commands in reverse order with new
capture names. Keep builds and other tests idle during measurement.

```powershell
tests/Test-EngineCandidate.ps1 -Precision
cmake -S . -B build
cmake --build build --config Release --target engine_replay_tests CombustionEngineModel
ctest --test-dir build -C Release -R '^engine_replay$' --output-on-failure
tests/Measure-EngineCost.ps1
tests/Measure-EngineCost.ps1 -Float
tests/Measure-EngineCost.ps1 -Float -Scalar
build/Release/CombustionEngineModel.exe --engine-flight-rig > build/double.csv
build/Release/CombustionEngineModel.exe --engine-flight-rig-float > build/float.csv
tests/Measure-FlightRig.ps1 -Path build/double.csv
tests/Measure-FlightRig.ps1 -Path build/float.csv
tests/Compare-EnginePrecision.ps1 -DoubleRig build/double.csv -FloatRig build/float.csv
foreach ($name in 'batch','batch-float','scalar-float') {
    & "build/engine-$name.exe" engines "build/$name-hold.csv" --hold
    if ($LASTEXITCODE) { throw "$name failed" }
}
tests/Compare-EnginePrecision.ps1 -Hold -DoubleTrace build/batch-hold.csv -FloatTrace build/batch-float-hold.csv -ScalarFloatTrace build/scalar-float-hold.csv
```
