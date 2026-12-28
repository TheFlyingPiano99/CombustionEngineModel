# Predictive cooling and warm-up

The [thermal update](../../src/engine/thermal_circuit.hpp) accounts for
energy relative to the cold assembly. Each engine has its own circuits.
The [shaft](shaft-work.md) feeds it actual interval work. The
[cylinder wall](cold-start.md) exchanges signed heat with the gas on
each gas step. Positive heat in this report enters the solids or fluids.

## Energy paths

- Add gas heat and the liner share of piston friction to each cylinder's
  metal. The metal temperature feeds the next gas step, viscosity and
  skirt clearance. On a premix single, piston work heats the liner
  and journal work heats a separate metal and oil film mass.
- Transfer journal heat to crankcase metal and exchange heat between
  case metal and gas. The mass of oil carried with metered gasoline
  follows the volume ratio and liquid densities. Its heat capacity
  limits sensible heat exchange with the charge. The carrier is an
  effective heat path within the existing charge. There is no separate
  oil combustion or additional fuel energy. The case loses heat to
  ambient air. Update viscosity from journal temperature after each
  thermal interval. See [premix inputs](physical-inputs.md#premix-oil-and-bearings).
- Deliver remaining contact heat, blower bearing heat, clutch slip and
  oil pump work to the oil. Return piston jet heat to the sump. The oil
  cools into the block loop when present, otherwise into the specified
  external cooler. The crankcase can also exchange heat with ambient.
- Coolant and charge-coolant pump work heats the respective loop.
  Interstage and delivery gas exchange heat with their own metal walls
  at constant volume. Use the mixture energy difference at the gas and
  wall temperatures to estimate the local heat capacity. Transfer the
  actual energy removed after rounding to the jacket metal. Each jacket
  exchanges heat with the separate charge-cooler loop.
- Generator loss and terminal electrical output leave at the generator
  boundary. Fuel lift and metering losses leave at the fuel supply.
  Neither external service is a source for the three fluid circuits.

Accumulate joules, delivered fluid volume and air speed times duration
until at least 2 ms has elapsed. Use the entire elapsed time, including
the final gas interval. Include pending energy in the balance even before
the next update. A flush advances only the pending fraction. For two
finite heat capacities use the exact temperature difference decay at
frozen conductance. Each pair exchanges equal and opposite joules. The
ambient reservoir has zero inverse heat capacity.

For a replay starting from assembly, the residual in joules is

```text
gas heat to liners and charge walls
+ contact and blower losses + hydraulic work to oil and coolant
− energy stored in walls, block, fluids and pending transfers
− heat lost through radiators, cooler and exposed surfaces
```

## Assumptions and limits

Use the drawing's wall conductance, oil cooler conductance, coolant and
block capacity and radiator data. They are estimates pending measured
heat fluxes. The [existing cooling model](../../src/hydraulics/coolant_system.hpp)
supplies crossflow effectiveness, airflow exponent 0.8, minimum air speed,
and the vapour blanket transition over 10 K above the drawing's nominal
boiling temperature. Use actual delivered pump volume over the thermal
interval for the fluid heat capacity rate. Oil jet effectiveness and the
per-cylinder gallery share come from the lubrication drawing. Estimate
the upper bound on oil cooler conductance from gallery mass flow times
specific heat. Charge wall relaxation rates are drawing estimates,
35 and 75 per second for the Packard.

Initial fill controls heat capacity and jacket wetting. As in
[FluidInventory](../../src/hydraulics/fluid_loss.hpp), pickup falls below
30% fill. An empty circuit has no pump delivery. The block retains its
metal capacity. Residual oil film depletes with motion and uncollected
friction heat goes to metal. The replay holds each initial inventory
constant. It does not predict discharge, oil starvation damage or phase
change. The fixed air-cooled liner conductance omits fin airflow effects.

## Release checks

Run `ctest --test-dir build -C Release -R '^engine_replay$' -V`.

- From 350 K coolant and 360 K oil, alternate 18 and 12 µs gas intervals
  for 13.098 ms on the OM 352 at 180 rad/s. At 30 m/s airflow the radiator
  released 1656.62 J with a 2 ms thermal interval and 1656.63 J at 1 ms.
  At 1 m/s the minimum breeze in the drawing applies. Rejection fell to
  360.08 J and the engine retained about 1297 J more. Check radiator
  agreement to 0.1%, bulk temperatures to 0.001 K and heat to 10⁻⁸ J.
- The Packard delivered 188.905 J from compressed charge to its walls
  over 10 ms. The separate pump supplied 0.2708 J. The charge radiator
  had shed only 0.000068 J. Check gas closure to 10⁻⁷ J.
- In a 30 ms motored OM 352 run at 165 rad/s, raising initial coolant
  from 298.15 to 360 K raised the final first-cylinder gas temperature
  from 314.8487 to 314.8541 K. With 360 K coolant, changing the initial
  oil from 298.15 to 360 K reduced contact losses from 388.22 to 187.35 J.
  Emptying both circuits produced zero hydraulic work and finite temperatures.
  The firing premix test checks air rejection and zero sump input.

## Early warm-up histories before the exhaust revision

Run `build/Release/engine_replay_tests.exe engines --warmup`. Set initial
wall and fluid temperatures to 298.15 K. Use the motored charge history,
an open output and an external speed controller, 3000 rpm on the single
and 1600 rpm on the larger engines. Apply 0.65 throttle, 0.85 mixture,
low blower gear and 20 m/s cooling air. Use a 25 mm target mesh, double
precision, 20 µs gas steps and 2 ms cooling intervals. These conditions
measure early heating under load. For starting from zero speed see the
[cold diesel test](cold-start.md). No engine reached thermal equilibrium.

| Engine | Time s | First wall K | Oil K | Coolant K | Stored J | Rejected J |
|---|---:|---:|---:|---:|---:|---:|
| Single | 0.12 | 298.595 | — | — | 240.52 | 0.11 |
| Single | 0.60 | 300.315 | — | — | 1169.04 | 2.62 |
| Single | 1.20 | 302.432 | — | — | 2312.14 | 10.37 |
| Single | 2.40 | 306.563 | — | — | 4543.24 | 40.89 |
| OM 352 | 0.12 | 298.300 | 298.211 | 298.150 | 4304.48 | 0.05 |
| OM 352 | 0.60 | 298.988 | 298.492 | 298.152 | 23461.71 | 1.91 |
| OM 352 | 1.20 | 299.857 | 298.902 | 298.159 | 48715.83 | 11.16 |
| OM 352 | 2.40 | 301.523 | 299.834 | 298.186 | 101534.11 | 71.56 |
| V12 | 0.12 | 298.511 | 298.258 | 298.150 | 28884.40 | 0.16 |
| V12 | 0.60 | 300.482 | 298.747 | 298.155 | 154103.57 | 7.65 |
| V12 | 1.20 | 303.004 | 299.448 | 298.170 | 314256.40 | 47.66 |
| V12 | 2.40 | 307.839 | 301.001 | 298.227 | 640052.96 | 321.42 |

The [baseline machine](physics-baseline.md) ran each 120,000-step
fixture individually. Cumulative heat columns and residual are joules
at 2.40 s. Auxiliary heat includes circulating pumps and blower losses.

| Engine | Gas to walls | Contacts | Auxiliary | Residual | Wall time s | µs/tick | Wall / simulated |
|---|---:|---:|---:|---:|---:|---:|---:|
| Single | 1895.16 | 2688.97 | 0 | 2.00 × 10⁻¹¹ | 3.41 | 28.42 | 1.42 |
| OM 352 | 54526.14 | 46402.09 | 677.44 | −1.22 × 10⁻⁹ | 9.61 | 80.05 | 4.00 |
| V12 | 466300.18 | 171301.85 | 2772.35 | 1.35 × 10⁻⁸ | 34.69 | 289.04 | 14.45 |

All samples passed the 10⁻⁶ J residual check. None sustained real time.
Contact heat exceeded gas heating on the single. Its assumed premix film
and estimated journal sizes make its absolute temperatures provisional.

### Repeat with complete exhaust profiles before separate premix bearing heating

The same initial state and inputs with the [resolved exhaust](physical-inputs.md#exhaust-capacity-from-the-complete-profile)
gave these results after 2.4 s. The largest absolute heat residual at
any sample was 6.41 × 10⁻⁹ J. Timings overlapped a Release build and
are unsuitable for a performance comparison.

| Engine | First wall K | Oil K | Coolant K | Stored J | Rejected J |
|---|---:|---:|---:|---:|---:|
| Single | 306.625 | — | — | 4576.49 | 41.20 |
| OM 352 | 301.525 | 299.834 | 298.186 | 101565.72 | 71.59 |
| V12 | 307.946 | 301.002 | 298.227 | 645643.17 | 324.24 |

## Premix simulation with separate bearing heating

Run `build/Release/engine_replay_tests.exe engines --premix-start`.
Start the cold gas assembly at rest with walls at 25 °C and the
output disconnected. Leave each drawing's gas fill and ambient in place.
Apply the drawing's linear starter torque curve for 250 ms, then zero
external torque through 1 s. Use 0.65 throttle, 0.85 mixture, a 25 mm
mesh target and a 2 ms thermal interval. There is no battery, hand
pull, propeller or driven load in this test. First reaction means
the first positive mass burned. It precedes sustained running.

The following are simulations using [estimated bearing dimensions and
substitute oils](physical-inputs.md#premix-oil-and-bearings). Each pair
gives 20 µs followed by 10 µs. Temperatures and speeds are at one second.

| Drawing | First reaction ms | rpm | Journal °C | Case °C | Fuel mg |
|---|---:|---:|---:|---:|---:|
| Two-stroke | 44.40 / 44.39 | 4090 / 4090 | 30.061 / 30.061 | 25.029 / 25.029 | 111.75 / 111.61 |
| Canal launch | 44.40 / 44.39 | 4089 / 4090 | 30.060 / 30.060 | 25.029 / 25.029 | 111.66 / 111.51 |
| Jacobsen | 31.50 / 31.50 | 4510 / 4478 | 29.373 / 29.352 | 25.050 / 25.050 | 79.19 / 79.08 |

At 20 µs the geometry and assumed material properties give the following
thermal capacities and conductances. The simulation computes journal
losses, transfer to the case and final dynamic viscosity. Heat columns
are integrals from 0 to 1 s. The peak absolute residual across both
step sizes was below 9 × 10⁻¹² J.

| Drawing | Capacity J/K | Conductance W/K | Journal losses J | To case J | Viscosity mPa·s |
|---|---:|---:|---:|---:|---:|
| Two-stroke | 31.25 | 8.48 | 175.31 | 17.10 | 74.20 |
| Canal launch | 31.25 | 8.48 | 175.28 | 17.10 | 74.20 |
| Jacobsen | 27.00 | 8.08 | 133.94 | 15.90 | 44.32 |

Use `--premix-sensitivity` to repeat the 20 µs run varying one estimated
input at a time by −20% and +20%. The span is a numerical perturbation,
without an assigned probability or manufacturing tolerance. Each trial
uses a fresh copy. The sweep skips supplied measurements and leaves
the drawing and its evidence unchanged.

| Drawing | Clearance trials µm | rpm at low / high clearance | Journal °C at low / high clearance | rpm at low / high conductance |
|---|---:|---:|---:|---:|
| Two-stroke | 8 / 12 | 3991 / 4136 | 30.94 / 29.41 | 4091 / 4088 |
| Canal launch | 8 / 12 | 3990 / 4134 | 30.94 / 29.41 | 4091 / 4090 |
| Jacobsen | 7.62 / 11.43 | 4372 / 4604 | 30.14 / 28.81 | 4512 / 4509 |

Clearance has a larger effect on early speed and temperature than axial
conductance in this test. Multiple clearances and conductances yield
running engines. A successful start alone cannot identify either input.
Prioritize matched journal and bore measurements, oil identification
and a temperature history for the same installation. Keep simulated
states out of the measurement records.

In the separate 3000 rpm `--warmup` run above, the revised two-stroke
reached a first wall temperature of 302.047 K after 2.4 s. It stored
2463.55 J and rejected 19.08 J with a residual below 5 × 10⁻¹² J.
The [cycle history](shaft-work.md) separates the effect of replacing
the lubricant proxy from the temperature feedback.
