# Duct validation and cost

## Closed rig

Run Release CTest `engine_replay` with `-V`. The finite-volume solver uses
ideal-gas sound speed from the local mixture, reflecting end states and
pressure forces on tapered walls. The air-pulse peaks returned at 2.878 and 5.745 ms for
0.5 and 1 m ducts. Both must be positive and within 2% of 2L/a. The
travel-time ratio must be within 0.04 of two. Integrate wall impulse and
include kinetic energy when checking the conservation ledger.

Short connections use a frozen local heat capacity ratio over a substep.
Use the [isentropic relations](https://www.grc.nasa.gov/www/k-12/airplane/isentrop.html)
and the [sonic flow limit](https://www.grc.nasa.gov/www/k-12/airplane/mflchk.html)
with the source stagnation state. The discharge coefficient scales mass
flow. Evaluate simultaneous branches before moving any charge. Limit the
common step to withdrawing 8% of any donor mass through those connections.
A reed blocks negative transfers. A passive tracer tags upstream mass once.

The fixed-speed fixture motors one V12 cylinder for two four-stroke cycles
and the Jacobsen for two two-stroke cycles at 300 rad/s. The other V12
cylinders are isolated. Close external boundaries. Initialize air at 420 K
and 1 kg/m³ except for the Jacobsen's 1050 K chamber and 1.25 kg/m³
crankcase. The gas energy residual including both sides of the piston
was below 1e-10 J in magnitude for both fixtures. Net tagged mass through
the exhaust valve or port was 0.635 g and 0.0551 g respectively. The
fired-cycle revision below gave 0.456 g and 0.0456 g on the same fixtures.
These are motored fixtures with artificial initial states. They establish
conservation and transport, without predicting fuel consumption.

## Original hot exhaust resolution study

Use a one-metre, 0.002 m² closed pipe at 1100 K and 0.32 kg/m³. Mass
fractions are 73% nitrogen, 14% carbon dioxide and 13% steam. Superpose a
0.1% Gaussian density pulse with standard deviation 0.1 m at the left wall.
Track the largest reflected excess pressure at that end between 1.5 and
2.4 acoustic transits. Compare time and amplitude individually to the
3.125 mm mesh with a 1 µs cap. The predeclared limits are 2% in time and
10% in pressure. The reference peak was 87.30 Pa at 3.047 ms.

Windows Release, 2026-12-27. The measured interval is approximately 3.66 ms
of simulated time. Elapsed cost includes the probe, excludes initialization
and was measured with another test running. The reference cost 236 ms.
Use the cell update count as the deterministic cost comparison in CTest.

| Cell mm | Step cap µs | Substeps | Time error | Peak error | Wall ms | Both limits |
|---:|---:|---:|---:|---:|---:|---|
| 50 | 20 | 183 | −0.23% | −58.0% | 0.51 | Fail |
| 50 | 10 | 366 | −0.23% | −60.9% | 1.27 | Fail |
| 25 | 20 | 366 | −0.23% | −41.4% | 2.16 | Fail |
| 25 | 10 | 366 | −0.23% | −43.7% | 3.77 | Fail |
| 12.5 | 20 | 549 | +0.02% | −24.1% | 10.69 | Fail |
| 12.5 | 10 | 732 | +0.02% | −25.2% | 10.80 | Fail |
| 6.25 | 20 | 1098 | +0.02% | −8.1% | 37.62 | Pass |
| 6.25 | 10 | 1098 | +0.02% | −8.8% | 33.90 | Pass |

A coarse grid can return a wave on time while severely damping its amplitude.
No candidate in this experiment showed both numerical agreement and real
time. The 6.25 mm result is relative to the specified finer mesh only.

## Revised solver

The original flux applied the full local wave speed as numerical viscosity.
The [duct update](../../src/gas/duct.hpp) now uses a four-point flux for
small disturbances. On a linear acoustic characteristic it reduces to cubic
upwind interpolation. It computes a single transfer at each face and uses
the same transfer for both cells. Reflection reverses mass and energy flux
and preserves momentum flux. Uniform species and tracer fractions allow
all constituents to share the total mass transfer and one mixture polynomial.
Temperature and heat capacity are still evaluated for each cell.

Use the four-point update only for constant section, at least four cells,
uniform composition and fresh fraction, pressure and density spreads below
5% of their respective minima and maximum speed below 2.5% of the fastest
signal. Cap the Courant number at 0.75 there. All other states use the
two-point update with a 0.4 cap and an area correction. The original viscosity
started at the larger of the advective speed and squared signal speed times dt/dx.
Pressure and velocity jumps increase it up to the local Lax–Friedrichs limit.
These are numerical safeguards. They do not model physical viscosity.
Mixing invalidates shared coefficients for the rest of the duct's lifetime.

The old 320-cell reference itself damped the wave. Keep the 2% timing and
10% pressure gates, checking both 320 cells at 1 µs and 640 at 0.5 µs
with the revised solver. Independently require the finer reference to agree
with the small-signal return time 2L/a within 0.2% and the initial pressure
perturbation within 1%. It returned 106.69 Pa at 3.0485 ms. CTest also
requires the 25 mm, 20 µs case to take at most 8000 cell updates.

Seven consecutive Windows Release replays on 2026-12-27, with the
same hot pulse and time window. Wall times are median [minimum, maximum]
in milliseconds. Errors use the 640-cell reference.

| Cell mm | Cap µs | Time error | Peak error | Wall ms | Both limits |
|---:|---:|---:|---:|---:|---|
| 50 | 20 | +0.38% | −19.92% | 0.386 [0.221, 0.444] | Fail |
| 25 | 20 | −0.28% | −4.19% | 0.781 [0.432, 1.046] | Pass |
| 25 | 10 | +0.05% | −5.39% | 1.431 [1.335, 2.045] | Pass |
| 25 | 5 | +0.05% | −5.87% | 3.076 [2.767, 3.996] | Pass |
| 12.5 | 20 | +0.19% | −0.66% | 2.903 [2.777, 4.049] | Pass |
| 6.25 | 20 | −0.04% | −0.09% | 8.531 [8.144, 11.776] | Pass |

At the 20 µs cap the coarsest passing mesh now needs 40 × 183 = 7320
cell updates. The previous coarsest passing case needed 160 × 1098 =
175680 updates under the original reference. That is a 24-fold reduction
in updates. The two timing studies had different background workloads.
This result covers one isolated hot duct. It does not qualify the entire
engine, a mixed exhaust stream or a rendered workload for real time.

## Fired-cycle revision

The [petrol sweep](petrol-combustion.md) exposed two additional numerical
errors. A passive nozzle between small volumes could overshoot pressure
equilibrium. The two-point flux could also change its diffusion coefficient
when an otherwise identical interval was split at an event. The latter
changed residual dilution and the jet contribution to combustion speed.

The mixed or steep-flow update now uses the larger of advection speed
and 0.4 times signal speed before applying the jump correction. This is
the minimum linear scalar viscosity for stability at the scheme's maximum
Courant number. It retains numerical diffusion at smaller steps. The smooth
acoustic update and its qualification limits are unchanged.

Restrict all simultaneous valve apertures at a duct end to its physical
section in proportion to open area. Estimate how much mass would equalize
subsonic pressure using the adiabatic pressure change per unit mass in
each finite endpoint. Include the pressure change from the advancing
duct interior in the available head. Limit the common parcel before
posting it to either side. CTest checks a 0.1% pressure offset between
two 10 cm³ cells and requires the residual to fall below 1% of the
original head in 20 µs.
