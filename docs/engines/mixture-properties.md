# Predictive charge properties

Use kilograms, kelvin, pascals and joules. The [mixture](../../src/gas/mixture_properties.hpp)
uses the first five NASA7 coefficients in the
[Cantera NASA gas database](https://github.com/Cantera/cantera/blob/main/data/nasa_gas.yaml)
for N2, O2, CO2, H2O, C8H18 isooctane and C7H16 n-heptane. The two
polynomials give cp/R in 200–1000 and 1000–6000 K. Multiply by
8314.462618 J/(kmol K) divided by molecular mass in kg/kmol, then mass
weight the results. Only gas contributes to the mixture gas constant.
Compute cv by subtracting that constant from cp.

Integrate cp with a shared enthalpy reference at 298.15 K and enforce
continuity at 1000 K. The liquid fuel reference is zero. Gas-phase fuel
carries 307 kJ/kg for isooctane and 365 kJ/kg for heptane. Liquid heat
capacities are 2120 and 2240 J/(kg K) respectively. These four constants
are inherited from the [legacy fuel model](../../src/gas/fuel_composition.hpp).
Treat them as estimates for droplets, with no phase-equilibrium claim at
temperature extremes. Do not add formation enthalpies. Reaction must post
the liquid lower heating value once. Internal energy is h − RT. A bounded
Newton iteration with bisection fallback recovers temperature. Reject
nonpositive total mass and negative species. Mixtures with any fuel,
liquid or products retain the 200–6000 K interval.

## Dry air during a cold start

A sealed cylinder initially at TDC can expand its small, cold inventory
below 200 K before exhaust opening. For nitrogen and oxygen alone, use
the NIST Shomate coefficients for [nitrogen](https://webbook.nist.gov/cgi/cbook.cgi?ID=C7727379&Mask=1&Units=SI)
and [oxygen](https://webbook.nist.gov/cgi/cbook.cgi?ID=C7782447&Mask=1)
from 100 K to the 200 K join. Integrate cp and cp/T relative to 200 K,
then subtract R ln(T₂/T₁) for the constant-volume thermal entropy change.
This keeps the enthalpy and entropy references continuous. Reject lower
temperatures. Any positive amount of a different species disables this
extension. Cold liquid inside the diesel injector remains separate from
the cylinder gas until it evaporates.

The Release test checks both precisions at every whole kelvin, compares
cp at 150 K and integrated enthalpy and entropy against separate midpoint
quadrature at 0.01 K spacing, and expands and recompresses a dry charge
across the join. Rejecting invalid compositions and temperatures is also
part of the regression.

## Independent checks

The Release engine replay checks pure phases and a mixed parcel at every
whole kelvin in that interval in float and double. Recovery tolerance is
32 machine epsilons times temperature. Independent molar cp samples below
use the Shomate fits in the NIST Chemistry WebBook for
[nitrogen](https://webbook.nist.gov/cgi/cbook.cgi?ID=C7727379&Mask=1&Units=SI)
and [carbon dioxide](https://webbook.nist.gov/cgi/cbook.cgi?ID=C124389&Mask=1&Units=SI).
Require relative agreement within 1% for each sample.

| K | N₂ J/(mol K) | CO₂ J/(mol K) |
|---|---:|---:|
| 300 | 29.1248 | 37.2176 |
| 1000 | 32.6917 | 54.3047 |
| 2500 | 36.6154 | 61.4651 |

## Phase 3 comparison

Run Release CTest `engine_replay` with `-V`. On the Windows baseline machine
on 2026-12-27 the insulated [phase 1](physics-baseline.md) motored test took
0.794 µs per step at 8000 steps with a gas residual of −3.39e-11 J. The new
nitrogen charge followed the same two turns at the same crank increments.
Integrate cv/T between endpoints, solve Δs = 0, and compare the internal
energy change with independent trapezoidal pressure work. At 8000 steps
this took 0.284 µs per step and left −2.17e-10 J. The new figure excludes
shaft integration. The small residual accumulates roundoff in a symmetric
cycle. Require absolute residual ≤ 1e-8 J plus 1e-10 of gross work and
absolute net work below 1e-7 J.

The V12 timing experiment repeats the phase 1 brake recording twice more
with the same legacy gas and crank equations, once at fixed steps and once
split at prescribed brake phase events. The recording resets speed at host
ticks only. Integrate the prescribed speed to locate event boundaries. Actual
crank speed can deviate within a tick. Each monotone interval owns its final
boundary and excludes its starting boundary. Supply separate intervals at
a direction change. A stationary interval advances time without crossings.

The 17,500 ticks took 35.93 and 34.44 µs/tick respectively, excluding assembly.
Splitting produced 17,880 steps and 513 individual boundaries including
coincident events. Split minus fixed at 0.35 s gave −3.23e-12 s elapsed,
−1.43e-5 rad wrapped crank angle, +0.00317 kPa chamber pressure,
−1.31e-7 kg fuel and +0.02409 N·m·s brake impulse. Require elapsed
difference below 1e-8 s and continued firing. Other differences are diagnostic.
These single-run elapsed costs cannot establish a speedup or qualify real time.
The V12 comparison isolates event subdivision. Fired variable-property
predictions depend on the later exchange and combustion stages.
