# Automatic physics tick scaling

The [tick candidate](tick-candidate.tsv) enables variable ticks by default
for interactive predictive engines. Fixed-step qualification, explicit
full simulation and the ordinary legacy vehicle path keep their clocks.
All measurements below are simulations. The controls are numerical
comparisons, not measured engine data.

## Timing policy

The [controller](../../src/engine/tick_budget.hpp) uses measured engine
cost per coupling interval. On the truck the budget is the length of
that interval. Each engine has its own controller. After 60 ms of
simulated time consistently over budget, it moves one level up. After
60 ms consistently below 80% of budget, it moves one level down.
Intermediate readings break the streak. A level can also drop immediately
when the current speed would imply more than 2.5° of crank rotation per
step. The 20 µs base interval remains available at every speed.

The road levels are 20, 40, 80, 100 and 200 µs. The V12 rig stops at
80 µs. These limits and the dwell are engineering choices, not calibrated
physical constants. Each nominal interval divides the 2 ms coupling window.
A timed input can split a step, including between base ticks. The clock
then rejoins the original grid and carries any unused fraction across
requests and ownership transfers. The cycle solver still resolves valve,
injection and ignition edges and substeps the duct flow for stability.
The host receives integrated impulses and work for the whole window.

Cranking runs at 20 µs. Changing ignition, starter, gear connection or
crossing zero throttle restores the truck's base tick. The coupled
truck retains 72 cells. The rig can change duct resolution separately,
down to two cells per duct. Changes to its controls or loads, a rejected
replay or a handoff restore full resolution and the base tick.

## OM 352 on the truck chassis

The same [road procedure](predictive-road.md) starts cold, shifts into
first after 2 s and drives for 1 s at 75% pedal. A separate 0.8 s pull
tows the truck in third with the ignition off. These are paired Release
runs on one host. Elapsed engine times vary with machine load, which
can also change the tick history.

| Measurement | Drive fixed | Drive automatic | Tow fixed | Tow automatic |
| --- | ---: | ---: | ---: | ---: |
| Engine time (s) | 8.63342 | 4.87266 | 1.45800 | 0.924914 |
| Steps | 150000 | 88155 | 40000 | 30550 |
| Longest tick (µs) | 20 | 200 | 20 | 40 |
| Time above 20 µs (s) | 0 | 2.024 | 0 | 0.378 |
| Final engine speed (rpm) | 1946.60 | 1948.58 | 437.525 | 437.377 |
| Final truck speed (m/s) | 2.54881 | 2.54706 | 2.22829 | 2.22781 |
| Fuel drawn (g) | 2.77679 | 2.76607 | 0 | 0 |
| Shaft work (J) | 7900.22 | 7892.00 | −2982.88 | −2984.84 |
| Peak mount roll torque (N·m) | 1540.60 | 1540.60 | 997.637 | 996.393 |

Engine time fell 43.6% driving and 36.6% towing. Both runs still took
longer than simulated time. Drive speed changed by −0.069%, work by
−0.104% and fuel by −0.386%. Both tows stayed in gear and consumed no fuel.

The [rendered world run](tick-world.csv) advanced 2.796 s in 14.588 s
of wall time during the road window. It used 27230 ticks, including
2.676 s of simulation above 20 µs. No time was discarded. Lag peaked at
16.90 s, frame p95 was 472 ms and the window had 39 audio underruns.
The [earlier fixed run](predictive-road-world.csv) advanced 2.144 s
in 14.466 s. Traffic differed (608 versus 677 peak vehicles), so use
the paired headless runs for the direct cost comparison.

## V12 replay and timing

In the first rendered cruise run, an 80 µs ceiling prevented all four
free shafts from qualifying for replay. A separate simulation with a
40 µs ceiling and continuous overload also gave zero replay time on all
four. Sampling after an entire coarse step lets two cycles reach the
same sample at different crank angles. This matters when comparing
rapidly changing cylinder pressures.

The free shaft now predicts the angle of the next of 128 samples per
cycle. It can shorten a combined step to the first base tick at or
beyond that angle. A shortened step can be 60 µs. The constant-speed
dynamometer uses the budget controller without phase alignment. The replay acceptance
limits are unchanged.

The [automatic cruise](tick-cruise.csv) and [full float control](tick-cruise-full.csv)
use the same 1274 intervals of 2 ms. Each has 2.5 s of steady controls
followed by two 24 ms changes in altitude and inflow. Engine 2 windmills
with fuel cut in the last stage. Both stages restore 20 µs and 180 cells.
All four automatic engines reached 48 cells and entered replay twice,
with no rejections. Replay time ranged from 130 to 192 ms per engine.

| Four-engine group | Fixed full float | Automatic |
| --- | ---: | ---: |
| Steps per engine | 127400 | 38950–39158 |
| Mean group time (ms) | 17.292 | 4.985 |
| p95 (ms) | 20.245 | 12.610 |
| Minimum (ms) | 10.400 | 2.139 |
| Missed 2 ms deadlines | 1274 | 1274 |

The group mean fell 71.2%. This comparison includes duct coarsening,
replay and slower wall updates as well as tick changes. The fixed control
and road runs predate the change to free-shaft sample alignment, which
only runs on a scaled timed shaft. Group timing covers the protected
engine work and excludes drawing. The largest speed difference was
6.00 rpm. Across engines the largest absolute differences in integrated
propeller impulse, thrust impulse, absorbed work and metered fuel were
0.149%, 0.130%, 0.229% and 0.584%. The CSV delta columns cover the
entire run. Its last four load columns cover only the final 24 ms.

In a separate 1.32 s simulation at 2000 rpm, the [held V12](tick-held.csv)
averaged 4.475 ms per 2 ms against 14.813 ms fixed. It replayed 240.16 ms
and refreshed twice. Peak cylinder pressure error was 2.480%. Accumulated
work, metered fuel and wall heat changed by −0.283%, −0.409% and −0.066%.
Work and fuel exceed the 0.2% limit. The benchmark reports this with
`within_v12_limits=0`. One early run under concurrent load also failed
the replay and balance check. Both isolated repeats passed that check
and showed the same numerical deviations.

**Real-time qualification remains open.** The short road and flight
runs still miss their budgets. They do not cover the protected workload
matrix or validate the model against measured engine data.

## Longer tick experiments

An isolated road probe forced each interval after 0.9 s of the drive
or 0.06 s of the tow. It bypassed automatic selection and the crank
angle cap to expose the effect of longer intervals. The duct mesh stayed
fixed. Each row is one run. Small timing differences can be noise.

| Tick (µs) | Drive engine time (s) | Speed (m/s) | Work (J) | Tow engine time (s) | Peak tow roll torque (N·m) |
| ---: | ---: | ---: | ---: | ---: | ---: |
| 20 | 7.525 | 2.54881 | 7900.22 | 1.228 | 997.64 |
| 200 | 4.111 | 2.54499 | 7882.03 | 0.531 | 987.89 |
| 250 | 3.658 | 2.54453 | 7880.61 | 0.595 | 985.18 |
| 400 | 3.648 | 2.54248 | 7870.99 | 0.519 | 977.30 |
| 500 | 3.672 | 2.54055 | 7859.66 | 0.475 | 972.06 |
| 1000 | 3.143 | 2.52803 | 7782.37 | 0.440 | 947.72 |
| 2000 | 3.028 | 2.47259 | 7400.18 | 0.452 | 914.22 |

Even a single tick per chassis interval did not bring the powered
drive below 3 s. It reduced shaft work by 6.33% and peak towing torque
by 8.36%. The default retains the 200 µs ceiling and crank angle limit.

A separate four-V12 probe used the first 2.5 s of the cruise fixture
without rendering. It forced sustained overload for the controller,
kept the 2.5° crank limit and aligned ticks to phase samples. Measured
process times include startup. Each row gives the median of three runs.

| Ceiling (µs) | Time (s) | Steps per engine | Replay per engine (ms) |
| ---: | ---: | ---: | ---: |
| 80 | 6.432 | 36533–36732 | 94–166 |
| 100 | 5.868 | 30741–30914 | 94–192 |
| 200 | 5.753 | 29930–30199 | 94–192 |

All four engines replayed at each ceiling. Above about 2083 rpm the
angle bound excludes a 200 µs step. Going from 80 to 100 µs saved 8.8%
in this probe. A 200 µs ceiling saved another 2.0% relative to 100 µs.
Neither setting met real time. These probes exclude the final transients
and do not establish numerical qualification. The rendered path retains
80 µs. The two-cell floor stays in place. Eight-lane float AVX recovery
batches cells across ducts on supported processors.

## Reproduction

To reproduce the original timings from the current source,
first run `git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-driving.patch`, then
`git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-gpu.patch`, then
`git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-pacing.patch`, then
`git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-live.patch`, then
`git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-stalls.patch`, then
`git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-latency.patch`, then
`git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-worker.patch`, then
`git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-single.patch`, then
`git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-tick.patch`
in a separate clean copy. Use `tests/Test-EngineCandidate.ps1 -Tick`
in place of the first command below.

Run in PowerShell 7 from the repository root with an x64 Release build.
Run each benchmark separately. The rendered commands require Vulkan.

```powershell
tests/Test-EngineCandidate.ps1
cmake --build build --config Release --target engine_scene_tests engine_replay_tests CombustionEngineModel
build/Release/engine_scene_tests.exe engines --predictive-road-fixed
build/Release/engine_scene_tests.exe engines --predictive-road
build/Release/engine_replay_tests.exe engines --mesh-budget
build/Release/CombustionEngineModel.exe --engine-road-predictive > build/tick-world.csv
tests/Measure-EngineBaseline.ps1 -Path build/tick-world.csv -PredictiveRoad
build/Release/CombustionEngineModel.exe --engine-flight-rig-cruise-full > build/tick-cruise-full.csv
build/Release/CombustionEngineModel.exe --engine-flight-rig-cruise > build/tick-cruise.csv
tests/Measure-FlightRig.ps1 -Path build/tick-cruise-full.csv -Cruise
tests/Measure-FlightRig.ps1 -Path build/tick-cruise.csv -Cruise -FullFloat build/tick-cruise-full.csv
```
