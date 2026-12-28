# OM 352 cold-start and cylinder heat balance

The predictive replay starts all six cylinders from the [original drawing](../../engines/om352.xml)
with a stationary crank at zero degrees. Cylinder one starts at top dead
center with approximately 70 mg of 298.15 K air. No precompression, temperature
floor or previously running state is supplied. This is a room-temperature
cold start on an unloaded crank, with the lift pump on, the fuel rack at
idle and the gallery initially full. It is an isolated simulation test.

Run the Release CTest `engine_replay` with `-V` and look for `cold_start`
and `overrun`. The start fixture uses the drawing's linear starter curve
of 720 N·m at stall and zero at 340 rpm. The starter disengages on reaching
340 rpm. The shaft solver uses work from the same interval, 0.84 kg·m²
crank inertia, the six moving piston masses, journal and piston friction,
and the fitted pumps and generator. The independent starter drive still
uses the prescribed torque curve without starter battery sag. The output
is disconnected. The earlier test used the previous interval's gas torque
and 0.12 N·m·s drawing drag on a rigid crank.

## Gas and wall model

[The wall solver](../../src/gas/cylinder_wall.hpp) uses a finite bulk
metal temperature per cylinder. The [Hohenberg correlation](https://doi.org/10.4271/790825)
in [SI units with pressure in bar](https://hrcak.srce.hr/file/152879#page=9)
gives the estimated surface coefficient in W/(m² K).

```text
h = 130 V^(-0.06) p_bar^0.8 T^(-0.4) (mean piston speed + 1.4)^0.8
```

V is instantaneous cylinder volume in m³, gas temperature is in K and
mean piston speed in m/s is twice stroke times revolutions per second.
Sample exposed head, piston and liner area at the interval midpoint. When
both petrol zones exist they share the area by instantaneous volume fraction.
Apply the correlation to each zone with common cylinder pressure.

Use drawing wall capacity when supplied, 3000 J/K per cylinder here.
Infer effective depth from capacity divided by full area, solid density
and specific heat. For absent capacity estimate it from the 4 mm liner
used by the layout mass model. The default liner estimates are 7200 kg/m³,
460 J/(kg K) and 45 W/(m K). Put half the metal depth divided by conductivity
in series with 1/h. Solve the coupled heat exchanges implicitly at fixed
geometry using the secant internal heat capacity between wall and gas.
Post the same signed joules to gas and the opposite to metal before the
next interval. Account for piston work separately. The shaft replay
couples the metal to oil and coolant every 2 ms. The legacy wall
rate and fitted hot-wall correction are excluded.

The correlation is extrapolated during starting and deep expansion.
No measured validity envelope for this engine, or low-temperature heat-flux
data, accompanies the drawing. Thermal results remain estimates. A sealed
test relaxes dry air starting at 150 K and 950 K against a 300 K finite
wall. Equilibrium is checked against an independent energy root in both
precisions. A separate two-zone test places the metal between the gas
temperatures and checks simultaneous heat flow in opposite directions.

## Why the cold charge mattered

The original insulated calculation reached the former 200 K property limit
at 43.94 ms. Enabling heat exchange alone delayed this to 47.08 ms at
20 µs and 47.09 ms at 10 µs. Cylinder one had absorbed about 0.682 J.
Since its gas was still dry, [nitrogen and oxygen data down to 100 K](mixture-properties.md#dry-air-during-a-cold-start)
allow the simulation to continue without extrapolating the fuel properties.

These replays use the complete exhaust profiles, including the two
separately drawn collectors. The resulting bank volumes are 1.554 and
2.501 L. All gas starts at the density of the cold drawing.

| Step | Minimum cylinder 1 K | Heat from wall 1 by 47 ms, J | First reaction ms | Reached 600 rpm ms |
|---:|---:|---:|---:|---:|
| 20 µs | 140.438 | 0.661211 | 100.84 | 209.10 |
| 10 µs | 140.439 | 0.661347 | 100.83 | 209.03 |

Require agreement within 0.2 K, 0.01 J, 0.5 ms and 1 ms respectively.
Account for separate liner friction and cooling when measuring heat from
wall one. The finer test now runs to 0.30 s to include the 600 rpm crossing.
The longer 20 µs run reached 684 rpm at 0.55 s, within 10% of the
700 rpm idle setting. The earlier rigid-crank test reached 600 rpm in
175.76 ms and 718 rpm at 0.55 s. The two step sizes test numerical consistency.
These times have no matched starting measurements.

At 20 µs the single-precision replay first fired at 100.84 ms, reached
600 rpm at 209.06 ms and reached 684.07 rpm at 0.55 s. Starting at rest
can move a piston by less than one representable volume increment. For
single-precision homogeneous charges with |ΔV/V| below 0.001, interpolate
the volume increment in double precision and compute work as
p ΔV / (1 + γ ΔV / (2 V)). This is the local isentropic expansion to
second order with γ frozen at the starting state after heat input.
Post the same work to the chamber and shaft. This avoids interpreting
roundoff in a difference of gas energies as an initial crank impulse.
The host test also drives the crank from +0.005 rad/s through zero
with a −450 N·m load and checks dissipation in the reversing interval.

## Back-drive check

Drive the crank from a prescribed wheel speed through third gear and the
truck's final drive at 1600 crank rpm. Disable the pump halfway through
the delivery window. No further fuel leaves the gallery. The residual
spray and vapor supplied 26.706 mg of fuel that burned during the rest of the
pulse and the next 720°. Over the following 720°, gas work was −477.8 J
and mean wheel reaction including friction and accessories was −1248.4 N·m. This
fixed-ratio test excludes clutch slip and transmission losses.

## Diesel delivery and reaction assumptions

The [pump data and original calibration](om352.md) give the sources for
the 53.44 mg full dose and 18° advance. The drawing estimates a 26° pulse,
cetane 50, air-to-fuel delivery limit 18, 0.33 ms spray and 1.25 ms mixing
scales. The [spray model](../../src/gas/diesel_spray.hpp) integrates the
traversed lobe angle over a 720° cycle and limits each increment by rack
position, available oxygen and gallery inventory. The rack opens toward
idle below 700 rpm and closes linearly from 2800 to 3020 rpm. The lift
pump replenishes the gallery at up to its drawing rate.

Liquid stays local until evaporated. The evaporation rate increases linearly
from zero at 400 K to the inverse spray time at 700 K and above. Integrate
reciprocal delay in a closed cylinder with vapor and oxygen from 650 K
and 4 bar absolute. The [legacy estimate](../../src/gas/fuel_composition.hpp)
is 1 ms × (50 / cetane) × (30 bar / p) × exp[4800 K × (1/T − 1/800 K)].
At unity switch to mixing-limited oxidation for the remainder of the step.
Scale mixing rate by oxygen mass fraction relative to 23%, capped at
unity. Limit each reaction by available vapor and oxygen. Opening a valve
ends induction and flame activity. Escaping vapor is included in exhaust.
These are engineering assumptions without an independently validated range.
The [heptane surrogate](mixture-properties.md) supplies 44.6 MJ/kg,
including the common liquid reference. The legacy 42.6 MJ/kg calibration
does not enter this accounting.

## Five-cycle calibration windows with complete exhaust profiles

After the [outlet and clearance corrections](naca-audit.md), the Release diesel
sweep at 20 µs produced 27,691.74 J at 1600 rpm and 19,060.64 J at 2800 rpm.
At 10 µs these totals were 27,688.84 J and 19,035.61 J respectively.
The largest absolute energy balance error was below 4.44 × 10⁻¹⁰ J.
All delivery, burn, work and peak pressure
comparisons passed the original 3% limit. Concurrent builds affected wall
time, so this run is excluded from performance comparisons.

## Earlier five-cycle windows with lumped exhaust capacities

Run `build/Release/engine_replay_tests.exe engines --diesel`. Use the
25 mm target mesh, double precision, full rack and imposed speed. Initialize
at 540° with the trapped charge reconstructed from intake closure. Settle
for five cycles and measure the next five. This is separate from the
stationary start above. The Windows Release run used the
[baseline machine](physics-baseline.md). Timing excludes loading and
settling. Peak pressure is absolute in the first cylinder.

| rpm | Step µs | Delivered mg | Burned mg | Net fuel out mg | Stored change mg | Peak MPa | Elapsed ms | µs/tick |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 1600 | 20 | 1346.003 | 1321.623 | 24.383 | −0.00234 | 7.087 | 1093.8 | 58.33 |
| 1600 | 10 | 1346.444 | 1321.914 | 24.532 | −0.00230 | 7.065 | 1443.2 | 38.49 |
| 2800 | 20 | 1038.852 | 954.355 | 84.502 | −0.00449 | 4.185 | 674.8 | 62.98 |
| 2800 | 10 | 1038.354 | 953.537 | 84.822 | −0.00433 | 4.163 | 886.2 | 41.36 |

Add chemical energy and signed net inlet enthalpy, then subtract wall
gain, change in gas energy including duct motion, and gas work. All
columns below are joules over five 720° cycles. The largest absolute
residual before rounding was 2.12 × 10⁻¹⁰ J.

| rpm | Step µs | Chemical | Net enthalpy in | Wall gain | Gas energy change | Indicated work |
|---:|---:|---:|---:|---:|---:|---:|
| 1600 | 20 | 58944.37 | −23263.91 | 11744.89 | 0.373 | 23935.20 |
| 1600 | 10 | 58957.38 | −23288.54 | 11736.45 | 0.376 | 23932.01 |
| 2800 | 20 | 42564.23 | −20636.87 | 7820.92 | 0.136 | 14106.30 |
| 2800 | 10 | 42527.75 | −20632.82 | 7810.01 | 0.139 | 14084.78 |

The 20 µs results differed from 10 µs by at most 0.05% in delivery,
0.09% in burned fuel, 0.16% in work and 0.54% in peak pressure. Each
passed the 3% timestep screen. At 20 µs the runs took 2.92 and 3.15
times simulated time. The 2800 rpm case also lost about 8% of its
delivered fuel to the gas boundary. These discrepancies need further
investigation before live use. Indicated work cannot be compared directly
to the historical brake ratings.
