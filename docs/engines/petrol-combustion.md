# Spark-ignition replay

The [crank-driven cycle](../../src/engine/fired_cycle.hpp) uses the cold
assembly's resolved cylinder, ports, runners and plug coordinates. The
stand and vehicles still use the legacy path during qualification. This
comparison isolates the gas solver at imposed speed. Work here means total
gas expansion work, including compression, pumping and underside work.
The compressor receives external shaft energy credited to its discharge
gas. The results omit bearings, wall heat transfer and accessories.
The published sweep explicitly selects insulated walls for reproducibility.
The default solver and ignition regressions now use
[finite wall heat exchange](cold-start.md#gas-and-wall-model).

## From spark to exhaust

[TwoZone](../../src/gas/two_zone.hpp) moves a proportional slice of the
unburned charge including its volume and internal energy. The slice reacts
up to its oxygen or isooctane vapor limit using the same
[energy reference](mixture-properties.md) as the rest of the network.
For two occupied zones, solve both first laws simultaneously using the
mean of initial and final pressure for boundary work. The common final
pressure is the sum of each zone's mRT divided by total volume. Internal
boundary work cancels. Empty zones carry no minimum mass. A lone zone
uses the reversible displacement calculation. The solver rejects a step
outside its temperature range.

[Flame travel](../../src/gas/petrol_flame.hpp) uses a circular bore and a
flat equivalent chamber of height V divided by piston area. The fronts
are spheres in initially uniform charge coordinates. Each advances by
the local laminar speed plus a turbulent velocity. Use analytic spherical
segments before wall contact or overlap. Otherwise integrate the union of
axial intervals over 512 equal-area disk samples, including delayed sparks
and recessed or protruding plug tips. The change in covered volume fraction
estimates the newly entrained mass fraction. Keep the highest fraction
already reached as the piston moves. This is a geometric approximation
that neglects local advection, squish and distortion of the flame.

The laminar portion reacts on crossing. Turbulently entrained mixture
relaxes with time constant eddy length divided by laminar speed, following
the [eddy-burning hypothesis of Blizard and Keck](https://doi.org/10.4271/740191).
Their single-cylinder experiments covered 1000–3200 rpm, 30–110° advance
and equivalence ratios of 0.7–1.5. Here the turbulence estimate combines
mean piston speed and 8% of the mass-weighted intake jet speed in quadrature.
The characteristic eddy length is the smaller of 1% bore and 10% gap.
These are uncalibrated construction estimates. No validated range exists
for them or for extrapolating this closure to multiple plugs and scavenging.

Use the [Metghalchi–Keck isooctane correlation and dilution factor](https://bu.edu.eg/portal/uploads/Engineering%2C%20Shoubra/Mechanical%20Engineering/2511/crs-14278/Files/Lec.%204%20Turbulent%20Premixed%20and%20Non-Premixed%20Flames.pdf#page=13).
For equivalence ratio φ relative to the available oxygen, multiply
0.2632 − 0.8472(φ − 1.13)² m/s by (T/298 K) raised to 2.18 − 0.8(φ − 1),
pressure in atmospheres raised to −0.16 + 0.22(φ − 1), and 1 − 2.1Y.
Y is the mass fraction of previously reacted gas at closure. A nonpositive
speed or dilution factor extinguishes propagation. The underlying
[measurements](https://james-keck-memorial-collection.unibs.it/ThesisAdvisor/Thesis-Metghalchi-1977.pdf)
span 298–750 K, 0.4–40 atm and φ of 0.8–1.5. Continue the formula outside
that envelope and flag extrapolation. A 20% residual fraction is an
additional conservative warning threshold.

For an unlit combustible charge from 650 K, integrate reciprocal
[Douaud–Eyzat delay](https://www.sciencedirect.com/science/article/pii/S0016236115009667)
until unity. Use 17.68 ms × (ON/100)^3.402 × (p/atm)^−1.7 × exp(3800 K/T).
The [octane range is 80–100](https://purehost.bath.ac.uk/ws/portalfiles/portal/187918956/Thesis_Karl_Giles_20180511_.pdf#page=51).
Below 50 use the legacy tangent in log delay. After induction, consume
mixture on the eddy timescale. This predicts bulk ignition without
resolving knock or cool flames. Opening a valve or port mixes the zones at
fixed total energy and quenches any remaining flame. Carry unreacted fuel
and the fresh tracer into gas exchange. This may underestimate late burning.

The metering model uses the [drawing's jet and venturi law](../../src/gas/injection_system.hpp),
positive throttle flow, fuel density, mixture, available bowl inventory and
rated pump flow. The [legacy evaporation estimate](../../src/gas/fuel_composition.hpp)
supplies a 10 ms relaxation time and boiling curve for a stationary inlet
film at the throttle outlet. Only evaporated fuel travels from that film.
Sensible liquid enthalpy enters once and vaporization cools the gas.
The spray model assumes a wet intake, with no validated range for cold
starts or condensation. Blower stages use the drawing's constant work
coefficient times squared tip speed and frozen inlet heat capacity for
the pressure rise. Gear speed is prescribed with no slip. The drawing
provides no surge, choke or efficiency map.

## Reproduction and criteria

Build Release target `engine_replay_tests` and run
`build/Release/engine_replay_tests.exe engines --petrol`. Use the
[phase 1](physics-baseline.md) first two speed and throttle pairs, mixture
0.8 and low blower gear. Initialize the first cylinder at BDC before
compression, both spark circuits enabled where fitted. Use drawing gas
density and temperature. For a sealed four-stroke cylinder with its intake
already closed, reconstruct isentropic compression from intake closure
before registering initial inventory. Starting at TDC with gas still at
ambient pressure and then expanding it can leave the 200 K property range.
Keep the original cold-start option available separately.

Run two settling cycles and record the next full cycle in double precision
at each step cap on a 25 mm target mesh. These short histories are
transients. Integrate the entire gas boundary including liquid holdup,
ambient flow, compressor work and chemical energy. Use the phase 1
roundoff budget. Compare 20 and 10 µs with 5 µs. Screen for ≤1 crank degree
difference at half the first cylinder's heat release and ≤3% relative error
individually in peak cylinder pressure, total indicated work and metered
fuel. A failed screen remains unqualified. A pass establishes timestep
sensitivity only. Check mesh error, thermal feedback and measured-engine
agreement independently.

## Release run with complete exhaust profiles

Both the single and V12 passed all eight step comparisons at the four
operating points below. The largest deviations from 5 µs were 0.10842°
at CA50, 0.11721% in peak pressure, 0.30441% in work and 0.19314% in
metered fuel. The single now retains every bore station through the
expansion chamber. Its 0.65356 L gas capacity matches the drawn bore.
Concurrent compilation affected wall time during this run.

## Earlier run with lumped exhaust capacities, 2026-12-27

The first six rows are the 50 cc two-stroke, the remaining six the V12.
CA10, CA50 and CA90 are interpolated crank degrees after firing TDC at
10%, 50% and 90% of the first cylinder's measured burn. Pressure is absolute
in that cylinder. Fuel and work include all cylinders. Time includes the
gas step and sampling, excluding construction and settling.

| rpm | Throttle | Cap µs | CA10 / CA50 / CA90 ° | Peak MPa | Work J | Metered mg | Burned mg | Wall ms |
|---:|---:|---:|---|---:|---:|---:|---:|---:|
| 3000 | 0.45 | 20 | -6.24 / 8.28 / 21.56 | 2.201 | 15.61 | 1.998 | 0.952 | 17.7 |
| 3000 | 0.45 | 10 | -6.22 / 8.34 / 21.64 | 2.200 | 15.62 | 1.992 | 0.953 | 23.2 |
| 3000 | 0.45 | 5 | -6.39 / 8.04 / 21.06 | 2.223 | 15.75 | 1.999 | 0.959 | 43.3 |
| 3600 | 0.85 | 20 | -6.14 / 9.09 / 20.04 | 2.705 | 23.83 | 2.097 | 1.416 | 20.8 |
| 3600 | 0.85 | 10 | -6.12 / 9.12 / 20.08 | 2.706 | 23.86 | 2.090 | 1.418 | 17.6 |
| 3600 | 0.85 | 5 | -6.16 / 9.06 / 19.99 | 2.715 | 23.92 | 2.096 | 1.422 | 36.3 |
| 1500 | 0.45 | 20 | -9.18 / 4.55 / 20.15 | 4.235 | 32535.41 | 2127.408 | 2011.160 | 1126.8 |
| 1500 | 0.45 | 10 | -9.19 / 4.54 / 20.14 | 4.235 | 32532.71 | 2127.183 | 2010.935 | 1235.3 |
| 1500 | 0.45 | 5 | -9.19 / 4.54 / 20.14 | 4.235 | 32530.29 | 2127.054 | 2010.805 | 1821.2 |
| 2100 | 0.85 | 20 | -7.80 / 7.17 / 26.37 | 4.172 | 32973.36 | 2231.624 | 2104.845 | 975.6 |
| 2100 | 0.85 | 10 | -7.81 / 7.17 / 26.37 | 4.171 | 32967.79 | 2231.129 | 2104.349 | 1054.3 |
| 2100 | 0.85 | 5 | -7.81 / 7.16 / 26.37 | 4.171 | 32965.18 | 2230.897 | 2104.115 | 1363.8 |

All eight comparisons passed. At 20 µs, the largest changes from 5 µs were
0.244° at CA50, 0.983% peak pressure, 0.886% work and 0.083% metered fuel.
An earlier two-stroke run differed by 24.3% in work. The
[duct and restriction changes](duct-validation.md#fired-cycle-revision)
reduced the sensitivity without changing the limits. The regular test
suite repeats the 3000 rpm comparison. Across the sweep absolute cycle
energy residual was below 1e-9 J and mass residual below 2e-16 kg.

At 3000 rpm and 20 µs the single passed 0.343 mg of unburned fuel through
the exhaust port. Its trapped residual fraction was 39.4%. The difference
between metered and burned mass also includes changes in film, chamber,
case, plenum and runner inventories. The V12 required 1126 and 2315 J of
compressor work per cycle at the two respective speeds. Every case
included extrapolation. In particular the single has a 25° spark advance,
the higher speed exceeds 3200 rpm and residuals exceeded 20%. The V12
leaves the measured flame-speed temperature or pressure range during burn.
These results cannot establish physical accuracy against a measured engine.

In the same run the legacy float replay took 12.95 and 36.75 µs per
20 µs tick for the single and V12. Those are phase 1 histories including
shaft integration. The predictive double replay at the same cap took
17.7 and 24.9 µs per tick for the single and 282 and 341 µs for the V12.
This is a work-cost comparison across different histories and precisions.
The V12 took 14.1 and 17.1 times simulated time even without rendering.
None of these headless tests qualifies a live workload.
