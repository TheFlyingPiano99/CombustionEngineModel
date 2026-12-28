# Live Danube T4 rollout

See [driving settings](driving-performance.md) and [timing and audio](driving-continuity.md)
for the current live behavior. The [entry trials](truck-entry.md) document
the earlier startup and recovery checks.

Ordinary Vulkan launches now use the predictive OM 352 for the initial
T4, every newly visited hangar, vehicle bay replacements and trucks
spawned in free camera. Check the **PREDICTIVE** label next to the clutch
on the driving HUD. The shift hint reads the active clutch. Switching
vehicles keeps each installation with its vehicle.

The car retains one predictive drive and its assembled layout. Invalid installations report an error. A failed spawn leaves the prior vehicle in place.

## Qualification exception

On 2026-12-27 the project owner approved making predictive driving
the default for the T4 before numerical and integrated performance
qualification. The [earlier automatic tick comparison](tick-scaling.md)
found a −0.386% drive fuel difference relative to fixed ticks. Road
simulation can lag substantially. The engine is experimental. The
[qualification criteria](../../openspec/changes/archive/2026-12-28-qualify-predictive-engine-rollout/design.md)
remain in force for reports and other hosts.

The [current defaults](predictive-installations.md) also enable predictive physics for the passenger cars, launch and all 14 hangar engines.
The predictive flight rigs remain separate. The [road drive](predictive-road.md)
retains its 2 ms chassis exchange. A cold installation starts with 72 duct
cells. Live driving selects 24 cells and steps up to 500 µs. The protected
road smoke test uses 72 cells and steps up to 200 µs. The separate fixed
reference uses 72 cells and 20 µs steps. Explicit recovery with Home
stops both shafts, releases the clutch and clears the previous momentum
used for mount loads. The engine retains its fuel, crank phase, thermal
state and simulation clock. Leaving the driver's seat still allows
back-driving in gear.

## Original rollout verification

The Windows x64 Release cold checks reported 72 duct cells in the
default T4 and a legacy installation with the rollback flag. Both
started at zero simulated time. The powered flat-road test started on
the battery, reached 2.55 m/s and consumed 2.77 g of fuel in 3 simulated
seconds. The separate 0.8 s tow absorbed 2.98 kJ of work without fuel.
Both tests verified recovery, shaft motion and zero elapsed time on the
unused legacy assembly.

The [rendered smoke test](live-road-smoke.csv) used 677 peak traffic
entities with terrain, airflow and muted playback active. The scene
regression ran concurrently. These measurements describe a functional
smoke test under load. They do not qualify real-time performance.

| Window | Solver | Wall s | Simulated s | Skipped s | Audio underruns |
| --- | --- | ---: | ---: | ---: | ---: |
| Stand | Legacy | 10.839 | 5.638 | 0 | 31 |
| Road | Predictive | 14.716 | 3.120 | 0 | 39 |

The truck fell behind even with ticks reaching 200 µs. During the
injected stall, 66 ms of progress plus 336.996 ms of additional backlog
accounted for the 402.997 ms frame to logging precision. Replacing a
single predictive solver label with legacy in the trace caused the
analyzer to reject it.

## Reproduce

In a separate source copy, from the repository root in PowerShell 7, with the [source manifest](live-candidate.tsv)
and a configured Windows Vulkan build, run the following commands.

```powershell
git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-driving.patch
git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-gpu.patch
git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-pacing.patch
git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-live.patch
tests/Test-EngineCandidate.ps1 -Live
cmake --build build --config Release --target CombustionEngineModel engine_scene_tests --parallel 5
ctest --test-dir build -C Release -R '^engine_scene$' --output-on-failure
tests/Test-LiveRoad.ps1 -World
```

Omit `-World` for the cold installation, driving and towing checks alone. The setup check uses `--check-road-host` in a hidden Vulkan window. Both `--engine-road-predictive` and `--engine-baseline` run the protected predictive workload. For the preceding version, follow the
[worker measurements](worker-stalls.md#reproduce) in a separate copy.
