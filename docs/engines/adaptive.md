# Adaptive float engine simulation

The predictive flight rig uses float gas states, combustion, drawing and
propeller values. Shaft speed, crank angle, work and wall energy retain
double precision. The engine clock uses integer nanoseconds. The live
world still uses the legacy assembly. See [runtime](runtime.md) for the
remaining road and towing integration work.

## When the solver switches

A protected independent engine can set `EngineScheduler::Request::adaptive`.
The scheduler retains its priority and measures the cost of the selected
mode. The engine makes the decision at each physics tick using its own
[phase history](runtime.md#returning-to-full-detail). It needs at least four
full cycles to verify repeatability across alternating cycles. The charge
check uses gas network inventory. Liquid fuel in the wall film and spray
continues to accumulate, evaporate and participate in the balance independently.

During replay the engine integrates sampled signed mass and jet impulse per
radian over the actual crank travel. Each donor supplies live species and
enthalpy. The gas network still limits withdrawals and checks valve openings.
The solver reconstructs the duct field from live totals at the end of each
event interval or after four smaller transfers, whichever comes first.
Short ducts share SIMD lanes. A failed reconstruction leaves the scratch
field uncommitted and triggers a retry per duct with full integration for
any failing duct. Live cylinder chemistry, kinematics, friction, propeller
loads and electrical state continue throughout. The renderer reads that
same shaft and its current cylinder states.

Full integration resumes at a control or load change, a change in ambient
conditions, a speed or charge mismatch, reversal, or a switch of owner.
Mechanical coupling forces full integration. After two cycles of replay
the engine retrains on new full steps. Samples never train on replay.
`replayed_us` counts accepted replay intervals. The entry and refresh
counters record automatic transitions, and rejections count failures
during an attempted replay step. Explicit input resets are separate.

## Thermal intervals

Every gas step computes heat flux at the current gas pressure, temperature,
volume, velocity and exposed area. The metal receives the opposite energy
on that step. Only the metal temperature used as feedback is held between
updates. It refreshes when the next step would exceed 0.5 ms or the
accumulated energy difference reaches 0.02 K times wall heat capacity.
The oil and coolant circuit retains its 2 ms default interval. Displayed
wall temperature includes all deposits. The sampling limits and replay
duration are engineering settings checked against a full simulation.
They have no independent experimental calibration.

## Held V12 comparison

Three [Release trials](adaptive-held.csv) used the same motored V12 at
2,000 rpm, 45% throttle, 85% mixture command, sea level and 20 m/s
inflow. Each adaptive step and full float reference step covered the
same interval. Both used the same 25 mm mesh target, fitted propeller
and 20 µs tick. The reference recalculates wall feedback at every step.
The comparison covers 1.32 s and samples all twelve cylinder pressures
at 2 ms intervals. It checks numerical drift against the solver.
Experimental engine accuracy remains a [separate question](naca-audit.md).

| Mode | Median of three mean durations per 2 ms |
|---|---:|
| Full float reference | 12.344 ms |
| Adaptive, learning only | 12.446 ms |
| Adaptive, replay only | 9.261 ms |
| Adaptive, entire run | 11.549 ms |

Each trial alternated the adaptive and reference calls on one thread.
The two component timings exclude mixed intervals. The entire adaptive
run includes them. On the Ryzen 5 6600H, replay intervals took 25.0%
less wall time and the whole run took 6.4% less. The engine entered replay
three times and refreshed three times. It reused 360.02 ms of gas flow,
27.27% of the total. Running full steps to learn history carries a cost.

| Quantity | Adaptive relative to full float |
|---|---:|
| Largest sampled pressure difference before first replay | 0.00609% |
| Largest sampled pressure difference overall | 1.1741% |
| Final cumulative indicated work | −0.01159% |
| Metered fuel | −0.00434% |
| Gas-to-wall heat | −0.00181% |

Cylinder one updated its wall feedback 2,641 times over 66,000 outer
ticks. The thermal balance residual was 3.55 × 10⁻⁹ J. Spark counts
matched. Separate copies changed fuel, load or atmosphere 57 µs into
a 100 µs request during replay. Each replayed exactly 57 µs. The suite
also checks rapid wall cooling, coupling, explicit full mode and handoff.

## Four rendered V12s

The 36-frame full float and double runs matched their respective saved
physical outputs at printed precision. All three short modes presented
36 frames and missed 36 deadlines. The adaptive run used no replay.
Measured means were 13.68 ms for adaptive, 13.54 ms for full float and
17.24 ms for double.

Each long run presented 1,274 frames. The table compares the
[adaptive results](adaptive-cruise.csv) with the [full float run](adaptive-cruise-full.csv).
The group times run through the last protected worker completion before
drawing. The 2 ms deadline was missed in every frame.

| Mode | Mean | p95 | Total for 2.548 s |
|---|---:|---:|---:|
| Full float | 16.28 ms | 18.34 ms | 20.74 s |
| Adaptive float | 15.62 ms | 18.14 ms | 19.90 s |

Each engine entered replay twice after accelerating under its own propeller
load. The speed column is the largest absolute difference at equal 2 ms
sample times. The work and fuel columns compare sums over the entire run.
The unprefixed impulse, work and fuel fields in the CSV cover the final
24 ms cutoff stage only.

| Engine | Replay | Speed difference | Propeller work | Metered fuel |
|---|---:|---:|---:|---:|
| 1 | 188.58 ms | 0.1612 rpm | +0.00294% | +0.00537% |
| 2 | 132.44 ms | 0.0435 rpm | +0.00072% | −0.00010% |
| 3 | 167.92 ms | 0.0465 rpm | −0.00020% | −0.00346% |
| 4 | 191.86 ms | 0.0801 rpm | −0.00089% | −0.00420% |

Replay stopped at the first change in flight inputs. Engine two metered
zero fuel during cutoff and received 3.65 kJ from its propeller. The
other engines kept metering fuel. The observed 4.0% reduction in group
time is from one paired run and is sensitive to worker scheduling. Most
of the run was spent accelerating or learning. This test remains well
outside real time and does not qualify the integrated world workloads.

## Reproduce

Run from the root with PowerShell 7 and MSVC x64 Release. Keep the
workloads separate when timing. The short default run exercises transients
and wall sampling. Its 72 ms duration is too short for verified replay.
The extended run holds the first stage for 2.5 s before the two 24 ms
changes in altitude, inflow, pitch and fuel. These are prescribed boundary
conditions. No aircraft trajectory is inferred.

```powershell
git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-driving.patch
git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-gpu.patch
git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-pacing.patch
git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-live.patch
git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-stalls.patch
git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-latency.patch
git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-worker.patch
git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-single.patch
git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-tick.patch
git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-road.patch
git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-interactive.patch
git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-scaling.patch
git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-mesh.patch
git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-adaptive.patch
tests/Test-EngineCandidate.ps1 -Adaptive
cmake --build build --config Release --target engine_replay_tests CombustionEngineModel
ctest --test-dir build -C Release -R '^engine_replay$' --output-on-failure
1..3 | ForEach-Object { build/Release/engine_replay_tests.exe engines --adaptive }
$app = 'build/Release/CombustionEngineModel.exe'
& $app --engine-flight-rig > build/short.csv
& $app --engine-flight-rig-float > build/float.csv
& $app --engine-flight-rig-double > build/double.csv
tests/Measure-FlightRig.ps1 -Path build/short.csv
tests/Measure-FlightRig.ps1 -Path build/float.csv -Reference docs/engines/flight-rig-float.csv
tests/Measure-FlightRig.ps1 -Path build/double.csv -Reference docs/engines/flight-rig-batch.csv
& $app --engine-flight-rig-cruise-full > build/full.csv
& $app --engine-flight-rig-cruise > build/cruise.csv
tests/Measure-FlightRig.ps1 -Cruise -Path build/full.csv
tests/Measure-FlightRig.ps1 -Cruise -Path build/cruise.csv -FullFloat build/full.csv
```

The [source manifest](adaptive-candidate.tsv) covers this candidate.
Apply the patches only in a separate clean copy. For the [current solver](scaling.md)
omit the patches and the `-Adaptive` switch. The current cruise run
also uses [progressive duct scaling](scaling.md).
See the [precision experiment](precision.md) to reproduce the previous build.
