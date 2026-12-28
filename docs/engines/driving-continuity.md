# Live T4 timing and workshop exhaust

The [December 28 build](continuity-candidate.tsv) keeps the 24-cell,
500 µs driving profile from the [first driving trials](driving-performance.md).
The truck now keeps up to 30 ms of unused solver budget. This lets one
interruption pass without immediately cutting the next frame's allowance.
Sustained overload still cuts the allowance. Each frame can request at
most 65 ms of simulation and defer at most 50 ms.

The workshop stand advances only about ten simulated seconds in twenty
seconds of driving. Its exhaust recording supplies the same duration of
audio. While the player is driving and the queue falls below 75% of its
priming target, the mixer can insert one recent four-stroke exhaust cycle
per incoming chunk, crossfading both banks together. The period comes
from the current stand rpm. Playback requires enough fresh history and a
stand speed between 1,000 and 12,000 rpm. The original pressure recording,
vehicle sounds and engine clocks are independent of this extra audio.

## Interactive results

The [summary CSV](driving-continuity.csv) compares 32 s hidden Vulkan
runs on the Ryzen 5 6600H and RTX 3050 Ti. Each trial used live entry,
a held P key state and a 150 ms stall. The table covers the interval
from the first sample at or after 12 s to the last sample. All trials
kept the audio device open. Stand replay measures added input duration
before the audio rate correction. Only road simulation counts toward
the real-time percentage.

| Run | FPS | Frame p95 (ms) | Real time | Road skip (s) | Stand sim (s) | Stand replay (s) | Underruns |
|---|---:|---:|---:|---:|---:|---:|---:|
| Previous A | 41.9 | 39.6 | 96.3% | 0.73 | 10.48 | 0 | 56 |
| Previous B | 48.4 | 33.4 | 97.7% | 0.45 | 9.96 | 0 | 55 |
| Live A | 26.2 | 96.5 | 98.2% | 0.40 | 10.44 | 9.47 | 0 |
| Live B | 30.7 | 87.6 | 97.2% | 0.57 | 10.70 | 9.26 | 0 |
| Live C | 34.8 | 71.8 | 99.96% | 0.00 | 11.68 | 8.34 | 0 |

All three live runs reached 500 rpm in 0.80–0.83 s from first cranking.
The third run advanced 19.998 s in 20.005 s with no skips in that window.
Across the full 32 s trials the truck skipped 2.70, 1.72 and 0.55 s.
The runs still recorded four, two and one underruns respectively
between the initial sample and the driving window. The diagnostic uses
muted playback with the actual audio device. This checks queue continuity
but cannot measure the audibility of the loop seam.

All three new live trials rendered fewer frames. At the final sample the
active terrain cache held 92–95 MiB, up from 64–69 MiB. Over the last
30 renderer reports, median CPU scene time rose from 4.8–5.8 ms to
9.5–14.7 ms and the GPU far pass rose from 1.2 ms to 4.4–4.6 ms.
The terrain inputs and workload were not identical. These measurements
do not establish the cause of the frame-rate difference.

## Protected smoke test

The [protected trace summary](driving-protected.csv) records a 72-cell
predictive truck with a peak step of 200 µs. The truck simulated 3.250 s
in 14.736 s and reached 16.233 s of peak backlog. The legacy stand
simulated 5.540 s in 10.912 s. Both retained all wall demand. Audio replay
was zero. Both windows missed real time, leaving qualification open.

## Reproduce

Run these commands sequentially with the local world cache and no other
simulator session. Use a fresh trace name for each live repeat.

```powershell
tests/Test-EngineCandidate.ps1
cmake --build build --config Release --target CombustionEngineModel engine_scene_tests fuel_composition_tests --parallel 3
ctest --test-dir build -C Release -j 2 -R '^(engine_scene|fuel_composition)$' --output-on-failure
build/Release/CombustionEngineModel.exe --debug-fps --engine-road-live >build/cont-live.csv 2>build/cont-live.err
tests/Measure-EngineBaseline.ps1 -Path build/cont-live.csv -PredictiveRoad -LiveEntry
build/Release/CombustionEngineModel.exe --debug-fps --engine-road-predictive >build/cont-protected.csv 2>build/cont-protected.err
tests/Measure-EngineBaseline.ps1 -Path build/cont-protected.csv -PredictiveRoad
```
