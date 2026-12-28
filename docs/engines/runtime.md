# Engine time and load exchange

The [adaptive float runtime](adaptive.md) is the default in the predictive
flight rig. That report describes the current modes and measurements.
The [progressive mesh controller](scaling.md) adjusts duct resolution
under sustained load. See the [original experiment](mesh.md) for stock
cell counts. The [compatibility report](compatibility.md) covers cold
rollback, live workload measurements and the original qualification gaps.
The [live T4](live-road.md) uses the [predictive truck](predictive-road.md)
for all driving sessions.
The [driving measurements](driving-performance.md) cover the live T4 optimization.
The [follow-up trials](driving-continuity.md) separate workshop exhaust playback
from simulated time and test recovery from short stalls.
The [switching measurements](engine-switching.md) separate mesh and
tick changes from replay and fresh integration on the truck and V12.
The [variable physics tick](tick-scaling.md) adjusts the interactive
road and flight intervals under sustained load.
The [single-engine benchmark](single-flight.md) measures one predictive
V12 in the active workshop world with cached terrain and audio playback.

The stand, vehicle and predictive test rig advance through
[Timeline](../../src/engine/engine_timeline.hpp). Each assembly has its
own simulation clock in integer nanoseconds. An owner supplies an absolute
time and a sequence of controls and external loads. A generation counter
invalidates a previous owner even when the engine returns to the same host.
Equal-time commands run in submission order. Inserting a command before
the last requested time or before another queued command is an error.

A presentation request between physical ticks leaves the fraction on the
clock. A change of physical input inside a tick splits the step at its
timestamp. The next interval ends on the original grid. The predictive
shaft uses a 20 µs base grid. Interactive motors can combine grid steps
while retaining splits for angular events, replay sampling and the duct
stability bound. The legacy stand uses a 40 µs grid. The predictive T4
uses the variable road tick. Cold rollback selects the original 125 µs
truck interval. The grid stays with the engine during a handoff.
These are different numerical configurations. Compare like grids when
checking host invariance.

The stand worker processes bounded batches of whole intervals. Live use
allows 20 ms of catch-up and discards excess whole ticks of wall demand.
Protected runs retain late work. Timing instrumentation reports the backlog
separately from skipped time. Stopping the worker joins it before transferring ownership.
A vehicle submits throttle, ignition, starter and applied torques at its
chassis boundary. The 2 ms chassis step uses integrated reaction force and
moment divided by the duration. [Interactive pacing](truck-entry.md)
limits wall demand according to measured cost. Only the protected road
benchmark retains the full debt to serve on later frames.

The load exchange sums signed crank and shaft impulses on the engine in
N·m·s, propeller torque impulse in N·m·s, thrust and mount forces in N·s
and mount moments in N·m·s. Output work is positive for energy absorbed by
the load. The vehicle uses only the integrated mount loads on its body.
Applying the external shaft torque again to that body would double count
the drivetrain interaction.

## Regression checks

Run the Release `engine_replay` test. The predictive two-stroke receives
the same control and load changes under 347, 1321 and 2000 µs host requests.
The test compares phase, angular speed, pressure, work and metered fuel
at each of 30 common boundaries. Two events split ticks, two share a
timestamp and a handoff occurs with an interval partly outstanding.
The test requires exactly 3002 advances through 60 ms and checks the
analytical integrals of the applied torques. A legacy truck test sums
each mount sample independently, transfers the same running engine to the
stand and back, and checks for lost or duplicated time.

The [historic baseline](physics-baseline.md) predates the shared clock.
These headless checks establish timing and bookkeeping only. They do
not establish real-time performance under an integrated workload.

## Playback

The [exhaust stream](../../src/engine/exhaust_stream.hpp) stores pairs
of timestamped observations. The producer counts the uniform output
samples bracketed by each pair and limits storage to the recording
capacity. The audio thread interpolates pressure, total signed mass flow
and first-bank flow after releasing the engine state lock. Overflow
advances the sample index and increases the loss counter. It cannot
delay the next physics tick. Changing sample rate restarts the consumer
and recorder while the engine continues running.

The predictive rig observes pressure just inside the terminal outlets,
weighted by open area, and signed mass passing the outlets over each
physics interval. Each independent open stub contributes once. The
legacy stand retains its mean internal pressure and connection flow
measurement locations.

The renderer takes the engine time at frame start and interpolates
crank and propeller motion between the surrounding snapshots. Endpoint
angular speeds resolve complete turns and set the derivatives of the
cubic interpolation. The drawing's slider-crank or articulated linkage
and cam laws determine piston and valve positions at the displayed
phase. Resetting or replacing the assembly breaks the history.

The replay compares muted runs with 25 kHz playback and a 25 to 48 kHz
switch followed by muting. It checks every shared boundary for identical
pressure, crank phase, work and metered fuel, including irregular snapshot
requests and an angular wrap. These checks do not measure device latency.

## Flight load rig

[EngineWorkers](../../src/engine/engine_workers.hpp) owns a bounded pool
of reusable threads. One job advances either an independent engine to the
requested host boundary or a group of coupled shafts. At each coupling
boundary the load law sees all shaft speeds from the same time. Results
stay in submission order. A duplicate engine, stale lease or misaligned
coupling schedule fails before the first engine advances.

The headless rig uses the V12 drawing, including its propeller inertia,
governor, airfoil and blade elements. Each propeller updates its own wake.
The propeller torque enters the shaft equation once, with the opposite
sign to a resisting load. A positive aerodynamic torque and negative
absorbed work indicate that the airflow drives the engine.

In the 60 ms regression the four engines start at 180 rad/s with motored
charges. Each has a separate throttle. After 40 ms the second engine
cuts mixture, ignition and pump with 95 m/s axial inflow. In the last
20 ms the propeller delivered 8.907 kJ and 114.47 N·m·s to that shaft.
The four engines metered 656.09, 0, 693.30 and 702.15 mg over that interval.
The results at every 2 ms boundary agreed exactly for one, two and four
workers. The first engine reproduced its solo result. An additional
two-shaft fixture checked equal, opposite impulses every 100 µs.
This is a numerical coupling check with prescribed inflow. It does not
qualify a rendered flight or real-time workload.

## Cycle averages and parked engines

[CycleAverage](../../src/engine/cycle_average.hpp) samples a complete
speed-controlled cycle. It records brake work, heat received by the
thermal circuit and metered fuel per radian, plus the time mean of
reflected inertia. The shaft advances under the mean engine torque and
the current load. Angular travel determines work and fuel. The test
controller's contribution is separate. With the pump off only fuel
already in the bowl is available.

The sample belongs to one assembly at one operating point. Rebuilding
the drawing invalidates it. A changed gear, mixture, throttle, ignition,
pump, generator, cooling air speed or attached inertia needs another
sample. The model cannot resolve fuel exhaustion or a reversal within
an averaged interval. Its rate estimates are local. Sustained changes
of speed and temperatures need new full-cycle data.

In the Release replay, run six complete motored-initialized firing cycles,
sample the seventh and predict the eighth with 2 ms averaged intervals.
Use double precision, a 25 mm mesh target, 20 µs full steps, throttle 0.65,
mixture 0.85, 20 m/s cooling air and a 1 N·m resisting load. The comparison
uses the next full cycle at the same speed. Each absolute relative error
must be below 5%.

| Drawing | rpm | Full brake J | Work error | Heat error | Fuel error |
|---|---:|---:|---:|---:|---:|
| Two-stroke | 3000 | 10.5935 | 2.428% | 0.051% | 0.634% |
| OM 352 | 1500 | 1986.735 | 1.197% | 0.768% | <0.001% |
| V12 | 1500 | 24793.105 | 0.282% | 0.359% | <0.001% |

These are internal comparisons. They give no evidence of agreement
with a physical engine or of accuracy during a transient.

### Limits of one-cycle data

The same fixed-speed experiment also compared successive inventories
at the same crank angle. During cycle eight the two-stroke's internal
charge lost 22.006 mg and gained 7.839 J. These are inventory changes in
an open system. They do not measure conservation error. By cycle 120
the changes were −0.00136 mg and +0.00056 J. Using a periodic gas state
during early operation would erase the transient even where the mean
work comparison passed.

Before the [outlet correction](naca-audit.md), a separate check held the Jacobsen at 3000 rpm for 120 revolutions
with the same controls, load, cooling and motored initialization. The
simulation alternated between firing and non-firing revolutions. The
following values compare the final two revolutions at two resolutions.

| Step µs | Revolution | Burned mg | Brake work J | Charge change mg | Charge energy change J |
|---:|---:|---:|---:|---:|---:|
| 20 | 119 | 2.121 | 21.138 | −28.263 | 16.592 |
| 20 | 120 | 0 | −4.592 | 28.261 | −16.591 |
| 10 | 119 | 2.117 | 21.068 | −28.006 | 16.504 |
| 10 | 120 | 0 | −4.594 | 28.004 | −16.504 |

This behavior has no matching engine measurement. Either revolution
alone gives a misleading prediction of the next. The two-revolution
mean at 20 µs was +8.273 J per revolution. The pair still needs its
firing order and crank angle to restore a mid-cycle combustion state.
The single-cycle approximation is unsuitable for this operating point.

At 1500 rpm the V12 took 0.812 s of wall time to replay one 80 ms
cycle in a separate Release probe that also evaluated the local mean
and tracked pressure and inertia at each step. Waiting for that replay
on a 2 ms seat change would miss the deadline. None of these probes
qualifies a live fidelity transition.

## Returning to full detail

The [phase history](../../src/engine/phase_history.hpp) is an alternative
to the single operating-point comparison above for engines that can
change owners. It samples the running solver at 128 positions per engine
cycle. A ring holds two cycles. Each slot contains the latest full
sample and the average of that sample with its predecessor two cycles
earlier. Thus a firing and a non-firing revolution occupy distinct slots.
The history belongs to that engine. A reduced run never trains itself.

Enable tracking on the timed shaft and pass its `averageReady()` flag to
the scheduler. Acquiring a complete pair and verifying the following
pair requires at least four cycles. Until then keep full detail. Compare
every sampled phase to the corresponding earlier phase. The admission
limits are 1% in speed, 0.2% in gas network mass, 600 J/kg of gas
in total energy difference, 8% in each cylinder pressure and 5% in
burned mass per cycle, including non-firing cycles. These are engineering
guards for this approximation. They do not establish measurement accuracy.

At reduced detail integrate signed connection mass and jet impulse per
radian over the actual crank travel. Respect live valve closures, reed
direction and joint withdrawal limits. The donor supplies its current
species, tracer and enthalpy. Interpolate the average duct profile in
crank angle. Scale each species to the duct's current amount, distribute
the tracer difference over available fresh or spent material, then
distribute the energy residual by mass. The change in axial momentum
contributes to the duct wall impulse. Only the duct distribution and
connection rates use history. Piston work, injection, flame propagation,
phase events, fuel supply, bearings, battery and heat exchange still
evolve on the original timeline.

Reject stale controls and non-forward motion. During reduced operation,
check speed within 2%, charge mass within 2%, charge energy within
6000 J/kg and cylinder pressures within 12% of the reference. If the
profile fails the gas-property or tracer checks, advance that duct by
the full solver. Invalidate the history on rejection. The timed shaft
reports elapsed averaged time separately. A change of owner or mechanical
coupling selects full fidelity before advancing. There is no state load,
catch-up replay or artificial torque at the transition.

Run `build/Release/engine_replay_tests.exe engines --handoff`. The
Release test checks a 57 µs fuel cutoff, two consecutive reduced cycles,
multiple takeovers between ticks, and the first controlled tick against
an independent full step from the same state. It requires identical
switch snapshots, a maximum additional impulse of 10⁻¹⁰ N·m·s, mass
error below 10⁻¹² kg and energy error below 10⁻⁷ J. The test retains the
simulated circuits, including their fluid fills, as one assembly. It
does not add damage or fluid leakage models to the predictive rig.

The following pairs are milligrams burned in consecutive cycles in
the Release test. The complete reference starts from the same evolved
state as the reduced trajectory. The diesel pressure and injection
events use two revolutions per cycle. The two premix drawings use one.

| Drawing | Cycles | Reduced mg | Full mg | Gas energy residual J |
|---|---|---|---|---:|
| Jacobsen 3000 rpm | 20, 21 | 1.27466, 1.27320 | 1.27829, 1.27950 | −1.09 × 10⁻¹² |
| Jacobsen 4000 rpm | 20, 21 | 0, 1.85323 | 0, 1.86366 | 3.45 × 10⁻¹² |
| Two-stroke | 41, 42 | 1.58807, 1.58836 | 1.58765, 1.58767 | 6.31 × 10⁻¹² |
| OM 352 | 8, 9 | 177.018, 177.019 | 177.019, 177.019 | −6.73 × 10⁻¹¹ |

Across the two reduced cycles the OM 352 battery fraction rose by
0.00001649 and its thermal circuit stored another 6014.93 J. The
largest difference between the fuel supply decrease and the metered
amount was 4.81 × 10⁻¹⁵ kg. The tank retains rounding remainders between
small pump withdrawals. The first resumed ticks matched their full
references exactly. These results cover the tested operating points only.

Passive cooling requires the crank, impeller and output to be stopped
with the output disconnected. It advances trapped gas, walls, the bearing
and cooling circuits in intervals up to 250 ms. A 30 s parked test starts
the bearing at 90 °C. It checks heat retention and rejection, unchanged
fuel and phase and zero firing. A connected shaft cannot take this path.

## Scheduling independent engines and coupled groups

The [scheduler](../../src/engine/engine_scheduler.hpp) takes one request
per independent engine or synchronized group. Retain its history with
the assembly. The active stand, controlled vehicle and mechanical
connections take precedence immediately. A towed engine in gear remains
coupled with its ignition off. Civilian traffic stays with the traffic
host. Only inactive, stopped and isolated groups qualify for passive
cooling. A new assembly without an average runs at full detail while
acquiring data. The plan exposes this count as `awaitingSample`.
Protected independent shafts default to `adaptive` for automatic sampling,
reuse and [budget-driven mesh changes](scaling.md). Coupled groups and
explicit full-resolution checks always take full steps.

The remaining candidates must fit both the aggregate spare budget and
a worker's remaining time. Order them by minimum dwell, increasing
distance, lower measured cost and input order. Allow a larger distance
for leaving full detail than for entering it. The host chooses both
distances and the dwell time. A budget shortfall can demote optional
work. The first cost observation sets elapsed worker time per simulated
second. Each later observation gets one quarter weight, independently
for each group and mode. Wall time includes contention.

Compare the predicted protected and total completion times with actual
elapsed time. The protected measurement ends when the last protected
group finishes. The report retains individual costs and positive
deadline overruns. Counters accumulate changes, missed windows and
outstanding time, crediting any later spare time. Inspect the deficit
and miss count even if the outstanding time falls to zero.

The headless replay tests twelve requests, including four controlled
engines, with known duration inputs, 50 and 65 m thresholds and 100 ms
dwell. A separate two-worker run uses an intentionally impossible 1 ns
budget. It reported all 40 misses while processing all 4000 diesel ticks
in 80 ms of simulated time. The fuel-cut OM 352 received 2618.75 J from
the tow shaft and did −429.13 J of gas work. The reduced single metered
9.50 mg, the parked single cooled and traffic received zero engine jobs.
This tests overload reporting. The live world has separate qualification
requirements.

## Rendered flight load rig

From the repository root in PowerShell, run the Vulkan Release build.
The command opens a hidden workshop window with the stand camera and
displays the first of four simulated V12s. It records all four. A frame
counts only after Vulkan accepts the presentation. The drawing supplies
the geometry. Crank and propeller angles, blade pitch, piston position,
valve lift and cylinder readings follow the first predictive shaft.

```powershell
build/Release/CombustionEngineModel.exe --engine-flight-rig-double > build/flight-rig.csv
./tests/Measure-FlightRig.ps1 -Path build/flight-rig.csv
```

The [rig](../../src/app/flight_rig.hpp) starts the four coupled
engine–propeller assemblies at 180 rad/s with motored charges. The
historical runs used double precision, a 25 mm mesh target and 100 steps of 20 µs per frame.
Each group has its own propeller, wake, fuel supply and controls.
The four workers report at a common 2 ms boundary. In each of three
12-frame stages, prescribe air at 0, 1000 and 2000 m respectively.
The [atmosphere model](../../src/common/atmosphere.hpp) supplies gas
boundary pressure and temperature, radiator conditions, propeller
density and sound speed. Only open gas reservoirs change instantly.
These pressure steps exercise the interface independently of aircraft
motion. They do not represent a physical climb in 72 ms.

Axial inflow starts at 20, 22, 24 and 26 m/s. Increase it by 10 m/s
per stage and command collective offsets of 0, 0.04 and 0.08 rad.
Record actual pitch after the actuator responds. At 48 ms command
95 m/s on engine two and cut its mixture, ignition and fuel pump.
Use signed propeller torque impulse on the shaft in N·m·s, axial thrust
impulse in N·s and work absorbed by the propeller in J. The trace
also records the engine worker duration and protected group deadline
deficit in µs. A successful coupling check does not qualify a real-time
flight workload, audio, terrain streaming or an aircraft simulation.

Both Release trials presented all 36 frames. Across 144 engine records,
RPM, pitch, fuel, impulses and work agreed at printed precision. The
final stage totals over 24 ms were as follows.

| Engine | Propeller N·m·s | Thrust N·s | Absorbed J | Fuel mg |
|---|---:|---:|---:|---:|
| 1 | −46.93 | 72.62 | 3632.83 | 540.38 |
| 2 | 132.89 | −123.98 | −10382.00 | 0 |
| 3 | −40.72 | 58.64 | 3152.17 | 597.30 |
| 4 | −37.51 | 52.32 | 2904.14 | 615.87 |

Both trials missed all 36 protected deadlines. With a concurrent replay
test the four-engine group averaged 28.07 ms per 2 ms interval. With
the replay stopped it averaged 30.54 ms, range 11.91–38.84 ms, nearest
rank p95 37.46 ms. This covers scheduling and engine work through the
last protected completion, before drawing the frame. The first run
took 1.011 s of protected work and the second 1.099 s for 72 ms of
simulation. The rig passed its coupling checks and failed real time.

After the [flow and clearance corrections](naca-audit.md), the same
Release rig presented all 36 frames. The cut engine received 10.434 kJ
from the propeller and metered no fuel in the last stage. The protected
group again missed 36 of 36 deadlines. It used 959.21 ms for 72 ms of
simulation, averaging 26.64 ms per 2 ms interval, with a range of
14.88–31.51 ms and p95 of 30.98 ms. This short preflight still excludes
the competing world workloads.

## Full-detail performance check

On the Ryzen 5 6600H, Windows x64 Release, the optimized four-engine rig
used **818.79 ms of protected work for 72 ms of simulation**. All 36
intervals missed the 2 ms deadline. The group mean dropped by 14.6%.
This measurement ends at the last protected completion before drawing.

| Vulkan run | Mean ms | Range ms | p95 ms | Misses | Presents |
|---|---:|---:|---:|---:|---:|
| [Revised](flight-rig-revised.csv) | 26.64 | 14.88–31.51 | 30.98 | 36/36 | 36 |
| [Optimized](flight-rig-faster.csv) | 22.74 | 13.52–27.52 | 26.76 | 36/36 | 36 |

All 144 input and physics rows matched at printed precision. Engine two
still windmilled with zero metered fuel after cutoff. One short capture
per build cannot characterize sustained throughput or background load.

The [single-engine probe](../../tests/engine_cost.cpp) repeats engine one's
history on one thread. Each trial starts from the same motored state and
times only the 36 advances, with 100 double-precision 20 µs ticks each.
It discards the first trial and records its trajectory. The [timing samples](solver-cost.tsv)
include five subsequent trials per series. The first pair ran the revised
solver first and the repeat pair reversed the order.

| Series | Revised median ms | Optimized median ms | Reduction |
|---|---:|---:|---:|
| First | 713.615 | 631.833 | 11.5% |
| Repeat | 758.702 | 702.152 | 7.5% |

In the separate instrumented trials nearest each median, duct time fell
from 417.41 to 324.01 ms and post-transfer state recovery from 85.54 to
72.16 ms. Probe overhead is included. Even eliminating the entire duct
phase alone would leave over 300 ms of other work in this 72 ms replay.

The network now reuses each duct's stability scan within the same substep.
The reflected wall flux evaluates only the surviving momentum component.
For temperatures inside the lower NASA interval the solver tries the
same Newton steps using just the required coefficients and reuses the
final heat capacity. Near the endpoints or after an excursion it restarts
the bracketed inversion with the original guess. Mesh, timestep, event
splits and stability limits are unchanged.

The Release replay suite matched the full inversion across the species
and mixture sweep and rejected energies immediately outside the supported
range. The 17-digit single-engine traces matched byte for byte, as did
the brake comparison, 70 nominal bench rows and six observation-window
rows. These replays retain the [known measurement discrepancies](naca-audit.md).

### Reproduction

Use PowerShell 7 at the project root in a separate clean copy. Restore
the [scalar build](reproduce-performance.patch) before configuring MSVC x64 Release.
The [performance manifest](performance-candidate.tsv) covers the
solver, drawings and probes. To reproduce the earlier baseline use a
separate copy with the [revised solver restored](naca-audit.md#reproduce-the-current-runs)
and verify it with `-Revised`. Run each build separately without concurrent jobs.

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
git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-precision.patch
git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-batch.patch
git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-performance.patch
tests/Test-EngineCandidate.ps1 -Performance
cmake -S . -B build
cmake --build build --config Release --target engine_replay_tests CombustionEngineModel
ctest --test-dir build -C Release -R '^engine_replay$' --output-on-failure
tests/Measure-EngineCost.ps1
tests/Measure-EngineCost.ps1 -Instrument
Get-FileHash build/engine-cost*-trace.csv
build/Release/CombustionEngineModel.exe --engine-flight-rig > build/rig-check.csv
tests/Measure-FlightRig.ps1 -Path build/rig-check.csv -Reference docs/engines/flight-rig-revised.csv
```

The single-engine trace SHA-256 on this build was
`FDED265498D896ECAB795C1FD48AF6F4AFDC9C1FB03380E92579CB5CA615E0C8`.
The rig checker reports exact group elapsed times from positive deficits
only when every deadline was missed. A zero deficit cannot distinguish an
early finish from an on-time finish.

## Batched gas exchange

The four-engine group took **15.41 and 15.44 ms per 2 ms interval** on
the Ryzen 5 6600H with MSVC x64 Release. This is a 32% reduction from
the preceding 22.74 ms capture. Both runs still missed every deadline
and took about 7.7 times the budget before drawing. The rig presented
36 frames per run. All 288 engine records agreed with the previous
inputs and physical outputs at printed precision.

| Rendered capture | Mean ms | Range ms | p95 ms | Total for 72 ms | Misses |
|---|---:|---:|---:|---:|---:|
| [Previous](flight-rig-faster.csv) | 22.74 | 13.52–27.52 | 26.76 | 818.79 ms | 36/36 |
| [Batched](flight-rig-batch.csv) | 15.41 | 10.11–17.73 | 17.40 | 554.91 ms | 36/36 |
| [Repeat](flight-rig-batch-repeat.csv) | 15.44 | 8.41–18.27 | 18.23 | 555.67 ms | 36/36 |

### Execution order

The single-engine flight history triggered 3,675 calls to the gas network,
9,791 internal steps and 1,762,380 duct cell updates. Each runner has just
seven or eight cells. The [network](../../src/gas/exchange_network.hpp)
now computes the conservative fluxes in their original order and queues
independent cells across runners. It finishes all states before using the
interior pressure waves to limit nozzle flow. A second batch handles the
posted transfers before the network publishes its next boundary snapshot.
The mesh, valve events, 20 µs tick, stability limits and precision are unchanged.

The [AVX kernel](../../src/gas/state_batch.cpp) groups four double-precision
cells by polynomial interval. Each has its own composition, temperature,
Newton bracket and convergence check. A converged lane holds its first
accepted result. The group commits only after all four succeed. A branch
crossing, invalid inventory or poorly conditioned solve sends the original
group to the scalar solver, which retains its range and mass checks.
In this build, incomplete groups, single precision, unsupported targets
and dry air below 200 K use the scalar path. The later [precision
experiment](precision.md) also batches single precision. The AVX build flag applies only to the kernel.
No physical state is averaged and no timestep is skipped.

### Isolated measurements

Each [series](batch-timing.tsv) used one warm-up and five timed histories
with no concurrent builds or other tests. The previous binary ran first
and last around two batched series to expose timing variation. The scalar
control uses the new scheduling code with vector recovery disabled.

| Series | Solver | Median per 72 ms | Median µs per tick |
|---|---|---:|---:|
| 1 | Previous | 684.39 ms | 190.11 |
| 2 | Batched | 373.30 ms | 103.70 |
| 3 | Batched | 368.78 ms | 102.44 |
| 4 | Previous | 553.65 ms | 153.79 |
| 5 | Scalar control | 579.73 ms | 161.04 |
| 6 | Batched with timing probes | 412.95 ms | 114.71 |

In the median instrumented trial, duct work took 154.37 ms, the nozzles
68.34 ms, cylinders 60.58 ms and recovery after transfers 34.79 ms.
Even the work outside the duct phase exceeded the entire 72 ms budget.
The next design question is how to reduce the number of repeated network
updates while preserving shared boundary transfers and finite wave speeds.

### Verification and reproduction

The full-precision trace hashes for all six series matched the previous
hash above. The Release replay tests exercised both vector branches and
compared the entire state of five connected runners after each of 30
advances, including endpoint snapshots, transfers and wall impulse. They
also tested mixed liquids and gases, temperature interval crossings,
partial groups and negative mass. The diesel brake comparison and both
Packard replays were byte-identical to the previous solver. The known
[power discrepancy](naca-audit.md) remains.

Use the [batch manifest](batch-candidate.tsv) and PowerShell 7 from
the project root in a separate clean copy. For the previous binary follow the [scalar build
instructions](#reproduction) in a separate copy.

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
git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-precision.patch
git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-batch.patch
tests/Test-EngineCandidate.ps1 -Batch
cmake -S . -B build
cmake --build build --config Release --target engine_replay_tests CombustionEngineModel
ctest --test-dir build -C Release -R '^engine_replay$' --output-on-failure
tests/Measure-EngineCost.ps1 -Scalar
tests/Measure-EngineCost.ps1
tests/Measure-EngineCost.ps1 -Instrument
Get-FileHash build/engine-scalar-trace.csv,build/engine-batch-trace.csv,build/engine-batch-phases-trace.csv
build/Release/CombustionEngineModel.exe --engine-flight-rig > build/rig-batch.csv
tests/Measure-FlightRig.ps1 -Path build/rig-batch.csv -Reference docs/engines/flight-rig-faster.csv
```

These are short solver and coupling tests. No integrated workload has
qualified. The road host still consumes integrated engine mount forces
and moments from the legacy assembly. The predictive shaft currently
reports shaft and propeller impulses without those mount reactions.
The integrated benchmark needs that connection before it can measure
the predictive drivetrain under road and towing loads.
