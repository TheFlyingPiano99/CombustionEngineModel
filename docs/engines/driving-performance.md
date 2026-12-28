# Live T4 driving performance

On 2026-12-28 the [Release build](driving-candidate.tsv) ran the truck at
96–98% of real time in two NVIDIA trials. The previous build reached 13%.
These are interactive measurements with time skipping enabled. The
protected real-time workload and full rollout remain open.

## What changed

The last two renderer reports in the baseline showed 64–68 ms of CPU
scene work and only 0.01–0.02 ms waiting on the GPU fence. The chase
view now avoids updating workshop panels and rebuilding visual effects
and equipment outside the view. It can also omit an offscreen parked
boat. The last two reports from each final run showed 4.5–6.3 ms of
CPU scene work. These are end samples, not whole-run averages.

Live driving uses 24 gas cells (two per duct), multirate updates and
engine steps of up to 500 µs within each 2 ms chassis exchange. A
9-degree crank limit at the current speed reduces the step at high rpm.
Control transitions, near-rest motion and reverse rotation retain
20 µs steps. The solver still splits events and handles gas stability
internally. A healthy solver can carry up to 50 ms of delayed work into
later frames. Excess demand goes to the skipped-time counter.

## Rendered trials

Windows x64 Release, Ryzen 5 6600H, GeForce RTX 3050 Ti, local world cache.
Each hidden Vulkan run exercised the cab transition, held P through the
input handler, engaged a gear, applied 75% throttle and included a 150 ms
stall. Cranking starts at the first frame with engine steps and ends
at the first sample at or above 500 rpm. Driving statistics use the first
frame at or after 12 s through the end at about 32 s. Real time is
simulated road time divided by elapsed wall time in this interval.

| [Summary row](driving-performance.csv) | Cranking (s) | FPS | Frame p95 (ms) | Real time | Skipped (s) | Audio underruns |
|---|---:|---:|---:|---:|---:|---:|
| rt-before | 7.30 | 7.1 | 188.4 | 13.4% | 17.39 | 53 |
| rt-first | 1.12 | 20.2 | 77.2 | 76.9% | 4.62 | 58 |
| rt-driving | 0.80 | 41.9 | 39.6 | 96.3% | 0.73 | 56 |
| rt-repeat | 0.83 | 48.4 | 33.4 | 97.7% | 0.45 | 55 |

The intermediate run used a 3.5-degree limit and discarded delays
immediately. The final runs also reduced work on the parked boat and
workshop panels. Different distances and traffic loads limit direct
comparison. Peak traffic rose from 608 to 750. Across each complete
trial the truck skipped 1.27 and 1.37 s respectively, down from 27.01 s.
Audio still underruns. Both final trials completed without device loss.
They do not establish fullscreen stability or explain earlier GPU resets.

## Numerical comparison

The separate pavement test ran three simulated seconds from a cold
start through first gear with identical inputs and no time skipping.

| Quantity | Fixed, 72 cells | Live, 24 cells |
|---|---:|---:|
| Engine busy time (s) | 8.665 | 0.691 |
| Engine steps | 150000 | 6480 |
| Idle rpm at 2 s | 673.7 | 686.8 |
| Final rpm | 1946.6 | 1954.2 |
| Final speed (m/s) | 2.54881 | 2.54500 |
| Fuel used (g) | 2.77679 | 2.77401 |
| Shaft work (J) | 7900.22 | 7906.87 |
| Peak mount roll torque (N·m) | 1540.6 | 1511.4 |

Engine work took about one twelfth as long. Final speed differed by
−0.15% and shaft work by +0.08%. Idle speed and peak mount torque
differed by about 2%. These differences apply only to this short test.
Both towing directions passed, including reverse crank rotation.

## Reproduce

In a separate source copy, use the configured Release build with other simulator sessions closed.
Run each command sequentially and repeat the last two with a fresh name.
For the earlier build see [dedicated GPU trials](gpu-start.md).

```powershell
git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-driving.patch
tests/Test-EngineCandidate.ps1 -Driving
cmake --build build --config Release --target CombustionEngineModel engine_scene_tests --parallel 3
ctest --test-dir build -C Release -R '^engine_scene$' --output-on-failure
build/Release/engine_scene_tests.exe engines --predictive-road
build/Release/engine_scene_tests.exe engines --predictive-road-fixed
build/Release/CombustionEngineModel.exe --debug-fps --engine-road-live >build/rt-driving.csv 2>build/rt-driving.err
tests/Measure-EngineBaseline.ps1 -Path build/rt-driving.csv -PredictiveRoad -LiveEntry
```
