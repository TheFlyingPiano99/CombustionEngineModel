# Predictive engine compatibility and workload checks

Windows x64 Release, Ryzen 5 6600H, 2026-12-27. The [interactive
candidate](interactive-candidate.tsv) passed all ten CTest suites and the
extended startup run. **None of the five integrated predictive workloads
has qualified for live use.** This historical run used legacy float
assemblies on the road and stand. The [current T4 rollout](live-road.md)
uses predictive physics under a separate exception. The rendered
predictive rig uses four independent workers
and defaults to float with automatic AVX gas recovery, adaptive replay and
[progressive duct scaling](scaling.md).

## Regression results

| Coverage | Result |
| --- | --- |
| Stock drawings and startup | All 14 drawings passed the document and geometry checks. Extended starts passed for the OM 352, Packard, GAA, Allison, Continental and Jacobsen. The V8, V12 and 50 cc engines reached their first powered points. |
| Fuel and audio | Fuel composition, workshop sound and volume, radio stream and replay sampling tests passed. The live audio device remained open with playback muted. Underruns are reported below. |
| Boat, vehicles and scene | The canal launch, truck control changes, pushing a neutral vehicle, trailer, scene, lighting and terrain cache checks passed. |
| Design desk | Workshop UI and drawing round trips passed. |
| Predictive replay | Cold start, timing, scheduling, coupled towing, adaptive mesh recovery and rollback checks passed. The headless tow check covers 80 ms and 4,000 diesel ticks. |

From rest at a 20 µs tick, the predictive float OM 352 first burned fuel
at 100.84 ms, passed 600 rpm at 209.06 ms and reached 684.07 rpm at
550 ms. Double gave 100.84 ms, 209.10 ms and 684.24 rpm respectively.

The [rollback test](../../tests/engine_replay_tests.cpp) ran each predictive
engine under a deliberately impossible budget until it had metered fuel and
reduced its duct count. It then discarded the running assembly and reloaded
the original XML for a cold legacy assembly. Time, tank mass, rpm and all
volume pressures matched a fresh legacy assembly exactly before and after
50 ms of cranking. The OM 352 reached 238.716 rpm and the V12 reached
183.045 rpm. Rollback requires a cold reload. No hot charge, thermal state
or phase history transfers between solvers.

## Output changes

The standard cruise produced the same printed physical outputs and replay
decisions as the earlier opt-in run. Full float and double short runs matched
their [float](flight-rig-float.csv) and [double](flight-rig-batch.csv) references.
Compared with full float, [default cruise](interactive-results.csv) differed by
up to 5.86 rpm, 0.356% in absorbed work and 0.566% in metered fuel. The
[held V12 and acoustic checks](scaling.md#accuracy-at-the-minimum) still
exceed numerical limits at the two-cell floor. The [Packard audit](naca-audit.md)
still shows 402–403 kW simulated against 820–821 kW measured.

## Active world diagnostic

The [48 s Vulkan run](compatibility-world.csv) used the [legacy baseline
script](physics-baseline.md#live-workload) with live terrain, airflow and
up to 677 traffic entities. Both windows recorded zero discarded time.
Simulation lag grew in both windows. Frame times include world rendering.

| Legacy window | Wall s | Simulated s | Peak lag s | Frame p95 / p99 ms | Audio underruns |
| --- | ---: | ---: | ---: | ---: | ---: |
| V12 stand, 8–19 s | 10.864 | 5.629 | 9.391 | 126.50 / 178.28 | 28 |
| OM 352 driving, 26–41 s | 14.761 | 6.630 | 11.789 | 183.36 / 231.70 | 37 |

After the injected stall the driving frame took 243.062 ms. The chassis
advanced 66 ms and backlog increased by 177.063 ms, including the fractional
chassis remainder. This accounts for the frame within logging precision.
The analyzer also checked both historical captures with their discard policy
and rejected a copy of the current trace with 10 ms removed from backlog.

## Qualification gaps

These gaps describe the interactive candidate. The subsequent
[road preflight](predictive-road.md) added mount reactions and a separate
predictive truck installation. The later [single-V12 rig](single-flight.md)
ran in the active world and missed the deadline in all three trials.
The table below describes the earlier interactive candidate.

| Required case | Evidence and remaining gap |
| --- | --- |
| Road | The live truck drove with legacy physics. Predictive towing ran headlessly. The live chassis needs integrated mount force and moment plus engine block pose. The predictive shaft currently supplies shaft and propeller loads without those mount reactions. |
| Stand | The live legacy V12 ran at a fixed throttle. The predictive stand still needs the scripted load sweep with nearby interactive vehicles. |
| Single V12 | The rig drove four propellers. An isolated single-engine run in the active world remains outstanding. |
| Four V12s | The predictive rig exercised independent throttles and a windmilling fuel cut. It missed 1,274 of 1,274 deadlines before drawing, averaging 10.36 ms per 2 ms interval, without the competing world. |
| Crowded airfield | Scheduler tests cover threshold crossings. The integrated scene still needs the surrounding running aircraft and vehicles. |

A repeatable local world and predictive host connections are needed before
the [workload protocol](../../openspec/changes/archive/2026-12-28-qualify-predictive-engine-rollout/design.md)
can measure each case with a 30 s warm-up and three 120 s timed runs.
Keep the live switch gated on physical accuracy and protected timing.

## Reproduce

To restore the measured build in a clean copy, apply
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
and verify with `tests/Test-EngineCandidate.ps1 -Interactive` before rebuilding.
For current results run from the root with PowerShell 7 and an x64 Release build. Run the
[flight rig commands](scaling.md#reproduce) separately from other workloads.

```powershell
tests/Test-EngineCandidate.ps1
ctest --test-dir build -C Release --parallel 3 --output-on-failure
$root = (Get-Location).Path
Push-Location (New-Item -ItemType Directory -Path ("build/cold-" + [guid]::NewGuid())).FullName
try {
    & "$root/build/Release/engine_document_tests.exe" "$root/engines" --cold-starts
} finally { Pop-Location }
build/Release/CombustionEngineModel.exe --engine-baseline > build/compat-world.csv
tests/Measure-EngineBaseline.ps1 -Path build/compat-world.csv
```
