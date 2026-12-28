# Variable duct resolution

The current [progressive controller](scaling.md) can reach two cells
per duct. The measurements below describe the first 168-cell experiment.

The stock [V12](../../engines/v12.xml) has **180 finite-volume duct cells**
in the predictive simulation. There are twelve intake runners of about
195.7 mm with eight cells each and twelve profiled exhaust runners of
about 154.7 mm with seven each. Four such engines use 720 cells.
The 0D chambers and reservoirs are separate. A gas substep can update all
these cells more than once per outer tick.

For each unique runner the [assembly](../../src/gas/runner_network.hpp)
uses the larger of two and the length divided by target spacing rounded
up. The spacing target is 25 mm. Several valves can share a runner.
Counts below come from the assembled float drawings. The legacy world
uses a different gas model.

| Stock drawing | Runners | Cells |
|---|---:|---:|
| 170v | 8 | 38 |
| allison-v1710-f3r | 24 | 192 |
| balilla | 8 | 34 |
| canal-launch | 3 | 24 |
| continental-r975-c4 | 18 | 324 |
| danube-t4 | 16 | 144 |
| ford-gaa | 16 | 128 |
| jacobsen-ge12b | 3 | 13 |
| om352 | 12 | 72 |
| packard-v1650-7 | 24 | 204 |
| seven | 8 | 32 |
| two-stroke | 3 | 24 |
| v12 | 24 | 180 |
| v8 | 16 | 144 |

## Opt-in policy

The `--engine-flight-rig-mesh` experiment uses the [adaptive float solver](adaptive.md)
and observes the previous worker cost separately for each shaft. After
60 ms of consecutive misses of the 2 ms budget, a forward-running engine
with fuel pump and ignition enabled can switch to a 1/38 m spacing target.
This changes each exhaust from seven cells to six and leaves the intakes
at eight. The total becomes 168 per engine or 672 for four. Sustained
cost below 80% of budget for 60 ms restores the original grid. These are
experimental control settings. The default rig retains 180 cells and its
existing automatic phase replay.

Inputs take precedence over a pending reduction. Changing controls,
shaft load, ambient conditions or propeller commands restores the original
mesh. So do takeover, full mode and explicit mechanical coupling. The
test checks a fuel cut, load step and air change 57 µs into a request.
The solver discards the old phase history whenever cell indices change.
Once new full cycles demonstrate repeatability it can replay again.
Wall-clock measurements can change the switch times across machines.
Use the fixed mesh for reproducible reference runs.

The [duct transfer](../../src/gas/duct.hpp) integrates overlapping physical
volumes using the original bore profile and limited linear reconstruction.
It transfers species, tracer, axial momentum and total energy including
kinetic energy. The last overlap receives the remainder. Gas states and
the stability limit are recomputed from the new geometry. All replacement
ducts are built before any end states are published. The drawing and 3D
geometry stay fixed. Refinement cannot recreate a lost pressure wave.

## Numerical tests

A [hot exhaust pulse](duct-validation.md) travels through a one-metre
closed duct starting at 40 cells with a 20 µs tick cap. Coarsening occurs
at 0.1–1.7 ms and restoration at 1.8–2.9 ms in 0.1 ms increments.
Each row reports the worst absolute errors across 204 pairs of times,
compared with the 640-cell double reference at 0.5 µs. The existing
limits are 2% for timing and 10% for amplitude. The first row is the
fixed control. V12 counts show what the same spacing would select on the
engine. The pulse is an isolated test of wave propagation.

| Target mm | V12 cells | Float time | Float amplitude | Double amplitude |
|---|---:|---:|---:|---:|
| 25.00 | 180 | 0.28% | 4.14% | 4.19% |
| 26.32 | 168 | 0.88% | 9.84% | 9.80% |
| 32.26 | 144 | 0.88% | 10.11% | 11.21% |
| 33.33 | 132 | 0.88% | 11.88% | 11.60% |
| 50.00 | 96 | 0.88% | 18.70% | 18.62% |

The V12 held at 2,000 rpm for 1.32 s switched from 180 to 168 cells,
then spent 360.02 ms in replay across three entries. Compared with full
float integration at 180 cells, peak sampled cylinder pressure differed
by 1.35%, cumulative indicated work by −0.0261%, metered fuel by −0.0037%
and wall heat by +0.0152%. Mean time per 2 ms was 11.02 ms versus
12.28 ms. That comparison includes both replay and mesh changes.
The thermal balance residual was −1.69 × 10⁻⁹ J.

## Four-engine results

A paired x64 Release run on the Ryzen 5 6600H used the same adaptive
float solver, independent workers and input history. The [fixed run](mesh-fixed.csv)
went first, followed by the [variable run](mesh-variable.csv). All four
shafts switched at 60 ms, each used 168 cells for 1,220 frames and
returned to 180 cells at the first input change at 2.5 s. Engine two
windmilled with zero metered fuel during cutoff. Each run presented
1,274 frames and missed all 1,274 protected deadlines.

| Duct mesh | Mean per 2 ms | p95 | Total for 2.548 s |
|---|---:|---:|---:|
| Fixed 180 | 15.85 ms | 17.92 ms | 20.19 s |
| Variable 180–168 | 15.36 ms | 17.55 ms | 19.57 s |

The observed 3.1% reduction includes mesh transfers and the cost of
relearning phase history. The timing window ends at the last protected
worker completion before drawing. The CSV differences use the same
[full float run](adaptive-cruise-full.csv) as the earlier adaptive study.
With resizing, the largest speed difference was 0.482 rpm. Per-engine
total absorbed work and metered fuel differed by at most 0.029% and
0.020% respectively. These are numerical comparisons, with no external
engine measurements in this test.

## What limits the gas step

A separate instrumented full float pass at 2,000 rpm counted 67,562
gas intervals over 1.32 s on the 180-cell mesh. Of 198,137 network
substeps, 67,562 finished their interval. For each of the other 130,575
substeps the probe compared the accepted duration with the shortest
intake and exhaust stability bounds after the joint withdrawal check.
The 8% donor withdrawal limit shortened 97,186 steps, exhaust wave speed
limited 33,389 and the intake wave bound never set the shortest step.
These counts describe the frequency of each limit, not CPU time.

**Historical assessment.** This experiment used an opt-in mesh. A single paired
run cannot establish a repeatable 3.1% gain. The 168-cell setting leaves
little margin in the acoustic test and the four workers still take about
7.7 times the 2 ms budget. Further reductions need stronger protection
for travelling waves. The next performance experiment should profile
the cost of advancing the entire network when one donor limits the
interval. Try subcycling only the affected branches while synchronizing
shared transfers and retaining the withdrawal and stability limits.

## Reproduce

Use the [source manifest](mesh-candidate.tsv) with the x64 Release build
in a separate clean copy.
Run timing captures separately. Each rendered command advances four V12s
for 2.548 s under the [prescribed flight inputs](adaptive.md). The full
float capture supplies the common numerical reference.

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
tests/Test-EngineCandidate.ps1 -Mesh
cmake --build build --config Release --target engine_replay_tests CombustionEngineModel
ctest --test-dir build -C Release -R '^engine_replay$' --output-on-failure
build/Release/engine_replay_tests.exe engines --mesh-waves
build/Release/engine_replay_tests.exe engines --mesh-budget
$app = 'build/Release/CombustionEngineModel.exe'
& $app --engine-flight-rig-cruise-full > build/full.csv
& $app --engine-flight-rig-cruise > build/fixed.csv
& $app --engine-flight-rig-mesh > build/mesh.csv
tests/Measure-FlightRig.ps1 -Cruise -Path build/fixed.csv -FullFloat build/full.csv
tests/Measure-FlightRig.ps1 -Cruise -Path build/mesh.csv -FullFloat build/full.csv
```
