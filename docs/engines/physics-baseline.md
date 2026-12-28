# Legacy engine physics baseline

**Result:** both the V12 stand and the driven truck discarded simulation time in
two Release runs. The truck ran at 54% and 49% of wall speed while moving, even
before the injected stall. These are measurements of the old timing paths,
not qualification of a new solver or a prediction of four-engine performance.

## Live workload

Use the Release Vulkan application with `--engine-baseline` and redirect
standard output to a fresh CSV. The hidden, desktop-sized window still renders
the world. The program uses default audio preferences, mutes playback without
closing the device, and does not save these preferences. Filter for lines
beginning with `baseline,` (including the header). From the repository root,
run [Measure-EngineBaseline.ps1](../../tests/Measure-EngineBaseline.ps1) with
`-Path <capture.csv> -HistoricalDiscard` to regenerate the original summary.
For [current readings](compatibility.md), omit `-HistoricalDiscard`. The current
clock retains excess time in the driving backlog. A successful trace check
does **not** mean real time was met.

The [driver](../../src/app/main.cpp) spins the stock V12 to 1,200 rpm with the
propeller attached, magnetos and fuel pump on, throttle 0.75, mixture 0.8 and
radiator open. The [road script](../../src/render/vulkan_engine_view.cpp) takes
the first truck at 20 s, cranks until 22 s, shifts to first and releases the
parking brake at 23 s, applies 0.75 throttle until 42 s, then brakes. The
stand continues operating. The host sleeps for 150 ms after the first frame
starting at or after 44 s and stops after 48 s. Neither measurement window
includes this deliberately late frame.

Measurements on 2026-12-27: Windows, Ryzen 5 6600H, Balanced power scheme,
Visual Studio 18 2026 Release with Vulkan, base revision `f054a2d` plus the
baseline instrumentation. No concurrent build. Live terrain/cache and network
inputs varied. The device was open in all windows; a hidden window is not a
test of the full foreground sound mix. Both engines used the legacy float
model: adaptive stand batches and 16 engine ticks per 2 ms chassis step.

| Run / measured engine | Wall s | Sim s | Skipped s | Peak backlog ms | Busy s | Mean µs/tick | Frame p95 / p99 ms | Underruns |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| 1 / stand | 10.965 | 10.387 | 0.706 | 113.61 | 9.386 | 90.36 | 98.04 / 118.18 | 6 |
| 2 / stand | 10.937 | 10.496 | 0.419 | 36.59 | 9.439 | 89.94 | 132.14 / 152.19 | 4 |
| 1 / truck | 14.802 | 7.930 | 6.872 | 94.87 | 4.368 | 68.85 | 169.26 / 179.31 | 1 |
| 2 / truck | 14.757 | 7.214 | 7.542 | 95.00 | 4.296 | 74.44 | 180.94 / 194.46 | 1 |

Peak traffic was 716 and 677, respectively. Terrain revisions advanced from
0 to 5 and 0 to 4, during startup and stand operation, not during the road
windows. Airflow advanced 10.37 / 10.47 s on the stand and 14.66 / 14.73 s
on the road. Truck speed exceeded 4 m/s in both runs. The injected frames
took 236.399 and 234.168 ms. The [driving clock](../../src/car/frame_pacing.hpp)
discarded exactly the excess above 65 ms within logging precision: 171.399
and 169.168 ms. This cap also explains the large road deficit without a stall.

Use the first and last frame starts inside [8,19] s for the stand and [26,41] s
for the truck. Difference cumulative counters, excluding the first frame's
duration. Percentiles use nearest rank. Busy means elapsed time inside engine
batches including contention, **not** exclusive CPU time. Backlog is the latest
completed worker batch's pending time including elapsed work, or the driving
clock's deferred time plus fractional chassis remainder. Peak is sampled, not
a bound. Underruns count drained WinMM queues or ALSA EPIPE events across all
devices, including reopened streams.

The road clock consumes frame-start intervals; the independent stand and airflow
are sampled after drawing. The original captures used frame-start timestamps,
so stand deltas can differ from wall time by a batch and frame latency. The
extended trace also reports post-draw sample time, audio rate and the frame
after the injected stall. Do not equate any discrepancy to discarded time:
use the explicit skip counters.

For **qualification**, not this short diagnostic, fix the power profile,
graphics, terrain inputs and physical resolution; warm up 30 s, then measure
three 120 s windows per [workload](../../openspec/changes/archive/2026-12-28-qualify-predictive-engine-rollout/design.md).
Record actual engine/fidelity histories, step and frame distributions, deadline
misses, total CPU use, competing load and underruns. Require zero protected
skips or demotions, no sustained backlog growth, and simulated time within
one host interval of wall time at the boundary, with no post-run catch-up.
Stand, road including towing, single and four-V12 flight loads, and the crowded
airfield must each pass separately. Label a flight-load rig as a rig.

## Deterministic replay

Run the Release CMake test `engine_replay`. Its
[fixture](../../tests/engine_replay_tests.cpp) makes two independent cold
assemblies per drawing, clears the historical reference before the first
assembly, then reloads the second from disk. None of the three drawings
contains a historical rating record. No power or torque target is loaded.
The disconnected clutch, fuel pump and installed magnetos are set before
the first tick. All other electrical systems start switched off.

Use float (24 significant binary digits) and a nominal 20 µs tick. The first
5,000 ticks and next 7,500 use 101.325 kPa and 15 °C; the last 5,000 use
98 kPa and 20 °C. Each cell below is throttle / mixture / imposed crank rpm.

| Drawing | 0–0.10 s | 0.10–0.25 s | 0.25–0.35 s |
|---|---|---|---|
| [Single](../../engines/two-stroke.xml) | .45 / .80 / 3000 | .85 / .80 / 3600 | .35 / .75 / 3000 |
| [OM 352](../../engines/om352.xml) | .35 / 1 / 1200 | .85 / 1 / 1800 | .45 / 1 / 1500 |
| [V12](../../engines/v12.xml) | .45 / .80 / 1500 | .85 / .80 / 2100 | .35 / .75 / 1800 |

Reset speed at the start of **each** tick. Sum the pre-step effective inertia
times the post-step speed change relative to that imposed speed. Positive
impulse means the brake must remove angular momentum. This excludes imposed
speed jumps; it is not an observed steady brake torque or propeller output.
The logged pressure and burned fuel are for the first chamber, whereas
consumption is for the whole engine. Compare elapsed time, angle, speed,
pressure, both fuel quantities and impulse exactly on the same build at
every tick, not just at these rounded checkpoints.

| Engine | Tick | Angle rad | Speed rad/s | Pressure kPa | Fuel g | Burned g | Impulse N·m·s |
|---|---:|---:|---:|---:|---:|---:|---:|
| Single | 5000 | 3.1439 | 314.1580 | 107.8619 | 0.0158 | 0.0105 | 0.58870 |
| Single | 12500 | 3.1464 | 376.9896 | 110.0494 | 0.0462 | 0.0247 | 1.20330 |
| Single | 17500 | 3.1480 | 314.1580 | 106.4181 | 0.0591 | 0.0321 | 1.61574 |
| OM 352 | 5000 | 0.0000 | 125.6627 | 6799.3242 | 0.1076 | 0.0068 | 2.38310 |
| OM 352 | 12500 | 3.1427 | 188.5022 | 244.4927 | 0.7123 | 0.1190 | 47.13161 |
| OM 352 | 17500 | 0.0013 | 157.0785 | 123.3581 | 0.8972 | 0.1430 | 58.12840 |
| V12 | 5000 | 3.1443 | 157.1008 | 298.1620 | 2.3324 | 0.1527 | 208.50595 |
| V12 | 12500 | 4.7180 | 219.9346 | 173.5560 | 7.6990 | 0.3693 | 434.35053 |
| V12 | 17500 | 4.7197 | 188.5272 | 107.3762 | 10.0978 | 0.5848 | 575.56643 |

Both runs agreed at all 52,500 paired ticks. Live wall time is deliberately
excluded from this equality test. No cross-platform bitwise guarantee is made.

## Balance convention

For each named boundary and interval the [ledger](../../src/gas/control_volume_balance.hpp)
forms **final − initial − signed transfers**. Positive enters the volume.
Internal flow is posted with opposite signs at the two ends; fixed reservoirs
are external. Flow carries gas-phase species and energy, not liquid droplets.
Impeller work is added on the receiving side. Reaction consumes fuel and
oxygen, produces their combined mass in products, and releases the heating
value once. Group all fuel phases for the species check. Include axial
momentum and bulk kinetic energy for moving gas; the legacy lumped volumes
store neither. Pressure and wall impulses must be supplied as external terms
when applicable.

For the double-precision small-volume fixtures, require each absolute residual
to be at most its absolute allowance plus 1e-10 times the sum of absolute
postings for that quantity. Absolute allowances: 1e-14 kg for total mass and
each species, 1e-12 N·s for impulse and 1e-9 J for energy. These check
roundoff-scale closure, not model accuracy. A missing receiving entry must
identify the receiver and [0,20] µs interval even though the total mass of
the two physical volumes still balances.

### Motored-cycle reference

Use two turns starting at BDC, 160 rad/s, a 1.5 N·m motor, no friction,
no underside pressure and no valves. Stroke 90 mm, piston area 0.006 m²,
clearance 60 cm³, rod 180 mm, reciprocating mass 0.65 kg, crank inertia
0.12 kg·m². Start with 0.65 g inert gas and a 400 J/K wall at 320 K.
Compare insulation with a 10/s gas-wall relaxation rate. Choose each time
step to give the same crank increment under the legacy end-speed update.

Let W be trapezoidal pressure times volume change before wall relaxation,
S be the sum of start-of-step pressure torque times angle change, and Q be
heat into the gas inferred from the wall's loss. The gas, linkage and inertia
residuals are ΔU + W − Q, S − W and ΔKE − S − 1.5 × 4π, respectively.
KE includes the piston. Require each absolute residual to shrink to ≤65%
of its previous value plus 1e-8 J per refinement, and finish within 1e-4 J
for gas and 0.3 J for each mechanical residual.

Measured legacy residuals in joules from Release CTest
(`ctest --test-dir build -C Release -R "^engine_replay$" -V`).
All eight double-precision runs passed the refinement checks and matched
the independent adiabatic and two-body relaxation calculation to the digits shown.

| Steps | Insulated inertia | Conducting gas | Conducting linkage | Conducting inertia |
|---:|---:|---:|---:|---:|
| 1000 | −0.20928 | −0.001229 | 0.009859 | −0.17474 |
| 2000 | −0.10464 | −0.000307 | 0.004567 | −0.08738 |
| 4000 | −0.05232 | −0.000077 | 0.002193 | −0.04369 |
| 8000 | −0.02616 | −0.000019 | 0.001074 | −0.02185 |

The symmetric insulated cycle cancels gas and linkage work to roundoff.
It does **not** cancel the shaft integrator's first-order kinetic energy loss.

## Calibration and held-out evidence

The replay above is a software regression, not a validation dataset.
Treat the [OM 352](om352.md) brake points at 1,600 and 2,800 rpm and any
observation used to select parameters as calibration only. Keep the existing
[Packard stand check](packard-v1650-7.md) separate from brake measurements.
Reserve unused NACA cooling-test points for a frozen model only where the
installation, ambient conditions, fluids, operating point, shaft location
and averaging window can be matched. Record source, units, uncertainty and
limits before comparison. Report fuel, shaft, pressure and thermal errors
individually; leave missing or incompatible data unqualified. No held-out
point is scored by this baseline.
