# Does switching slow the engine down?

**The truck showed no sustained switching.** The V12 briefly exceeded
its 2 ms budget on some mesh changes. Ordinary fresh solves dominated
total time in both measured V12 runs. The current controls remain enabled.

## Live Danube T4

The [six rendered traces](road-samples.csv) cover the [first driving build](driving-performance.md),
the [audio and timing build](driving-continuity.md) and another run of that
same build on 2026-12-28. All sampled frames reported 24 duct cells.
From 12 s to the end of each run, all 234,892 engine ticks were 500 µs.
The sum of scaled tick durations equals the tick count times the maximum
allowed tick in each trace. Even a single shorter tick would lower the sum.

[PredictiveDrive](../../src/car/predictive_drive.hpp) selects the driving
mesh once per installation. It advances the predictive shaft directly.
The automatic gas replay logic in [TimedShaft](../../src/engine/timed_shaft.hpp)
is used in the flight rig. Repeating workshop audio during driving does
not replay the truck's gas state. The additional 32 s run reached 500 rpm
in 0.802 s from first cranking. During the final 19.997 s the truck simulated
19.612 s, skipped 0.396 s and recorded one audio underrun.

### Isolated timestep comparison

The [pavement probe](road-switching.csv) used the Release libraries and
the same battery start, first gear and 75% pedal as the road regression.
It ran for 5,000 chassis exchanges of 2 ms per trial. In a separate build
copy, the control used the existing overload branch every exchange
(`roadStride=25`, `spare={}`). This held the coarse setting while
preserving the startup, control-change and crank-angle limits. The
production sources stayed unchanged. The trial order was adaptive,
control, control, adaptive, adaptive, control.

| Quantity | Adaptive | Coarse control |
|---|---:|---:|
| Engine busy time, median per 10 s | 2.439 s | 2.399 s |
| Range | 2.175–2.761 s | 2.305–2.441 s |
| Changes of step including control events | 7–12 | 7 |
| Mesh changes after setup | 0 | 0 |
| Gas replay time | 0 s | 0 s |

Initial mesh selection took 14–43 µs. The 1.6% median difference is
small relative to the spread. Even the first two runs, with identical
step counts and outputs, differed by 0.32 s. Three trials per setting
cannot establish a repeatable advantage.

## Single V12

The [exchange breakdown](flight-switching.csv) uses the two previously
recorded [above-normal worker traces](worker-stalls.md). Each measured
window contained 60,000 exchanges over 120 s after a 30 s warm-up.
Intervals with a changed cell count also changed the tick. The totals
include the actual physics performed during each exchange. They are
upper bounds on time spent switching within those exchanges.

| Type of exchange | Run 1 count | Run 1 solve time | Run 2 count | Run 2 solve time |
|---|---:|---:|---:|---:|
| Mesh and tick change | 124 | 0.783 s | 108 | 0.770 s |
| Replay boundary or mixed interval | 338 | 0.536 s | 349 | 0.575 s |
| Steady replay | 5,845 | 7.984 s | 5,844 | 8.248 s |
| Fresh integration | 53,693 | 86.432 s | 53,699 | 89.365 s |

Mesh-change intervals peaked at 16.3 ms. They can cause a short pause,
but they accounted for less than 1% of measured solver time in each run.
Replay boundaries averaged 1.58–1.65 ms. Fresh integration averaged
1.61–1.66 ms and steady replay 1.37–1.41 ms. These are observations
at different operating points. The [held-speed comparison](adaptive.md)
separately compares replay with full integration at the same inputs.

## Inspect another trace

Use the workload validators first. The switching diagnostic analyzes
timing and does not qualify a workload.

```powershell
tests/Measure-EngineBaseline.ps1 -Path build/cont-final.csv -PredictiveRoad -LiveEntry
tests/Measure-EngineSwitching.ps1 -Path build/cont-final.csv
tests/Measure-EngineSwitching.ps1 -Path build/stalls-protected-1.csv,build/stalls-protected-2.csv
```
