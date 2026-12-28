# Predictive shaft work

[Replay entry point](../../tests/engine_replay_tests.cpp) · [mechanics](../../src/engine/shaft_cycle.hpp) · [cold start](cold-start.md)

## Measurement locations and signs

One gas interval and one mechanical interval cover the same angular path.
Use joules and positive work **out** of each engine stage. Indicated work
includes cylinder expansion and compression, gas exchange, and the
underside. Use actual crankcase gas work when scavenging. For an open vent
use minus inlet reservoir pressure times cylinder volume change. The vent
is an external pressure boundary in the gas balance.

The brake location is the crank flange after internal loads. The output
location is downstream of the ideal gear and output shaft inertia.
The prescribed starter and speed controller act at the flange. Positive
external torque absorbs work when output travel is positive.

```text
brake = indicated − contact losses − services − compressor gas work
        − blower drag and slip − Δ(crank + pistons + impeller kinetic energy)
output = brake + starter + speed controller − Δ(hub + blade kinetic energy)
```

The imposed-speed controller can supply or absorb energy. At steady speed a
brake reading still oscillates with piston inertia. A disconnected propeller
keeps its kinetic energy and responds to its own load. Mounted blades use
the drawing's section and material integration. Bare shaft tests omit them.
Transmission loss, accessory cam friction, torsional vibration and a
separate connecting rod mass distribution have no independent model here.

The engine rotates with effective inertia equal to crank inertia plus the
sum of piston mass times the squared displacement derivative. Use the
slider crank or articulated rod geometry from the layout. Reflect attached
inertias with the square of component speed divided by crank speed.
Predict angle from pressure force, inertia torque, friction and external
torque. Use the actual gas work over the predicted displacement to recover
the final speed from kinetic energy. Near a stop retry the gas interval
from the saved state and split a reversal into monotone segments. Ring
and bearing heat use absolute travel. A 13 ms acceleration from 1600 rpm
with 1250 N·m input, 220 N·m output and 2:1 reduction checks the endpoint
against a finite difference of each drawn piston pin position.

## Loss assumptions

[Contact losses](../../src/engine/contact_loss.hpp) use the existing
[lubrication model](../../src/hydraulics/lubrication.hpp). The empirical
coefficients are estimates. No independent engine-specific validation
range is available. These replays cannot qualify the correlations.

- Evaluate the two-point Vogel oil fit at the liner for the rings and at
  the bulk oil temperature for journals. The fitted grades are specified
  at 40 and 100 °C. Cold starts extrapolate below that range. Retain the
  viscosity limit and degradation temperatures of the drawing oil.
- Ring normal load combines pack tension and positive gauge pressure
  acting on circumference times ring height. The Hersey number uses
  viscosity times sliding speed divided by load per unit ring length.
  Boundary friction decays exponentially with film and Hersey number.
  Add the square-root full-film term, skirt shear across the thermally
  expanded gap and the contact force below minimum clearance.
- Estimate rod bearing load from absolute axial pressure force less
  piston inertia at current speed. Share the summed loads across mains.
  Use Petroff shear plus boundary friction decaying with Sommerfeld
  number. Smooth contact force through zero at 0.02 m/s for pistons
  and 0.5 rad/s for journals. Do not apply legacy viscous shaft drag.
- Specific physical inputs take precedence over oil component dimensions.
  Missing journals use the resolved radius and clearance, length equal
  to radius and one more main than cylinders. Premix scales default ring
  tension and skirt gap by bore relative to 100 mm, area by its square.
  Oil film fills from gallery delivery, drains and depletes with travel.
  Premix assumes an available film. Split piston heat using the drawing's
  liner share. Journals heat the circulating oil when a sump is fitted.
  A premix assembly uses a [separate bearing and case model](thermal-feedback.md).

[Accessory accounting](../../src/engine/accessory_drive.hpp) uses an ideal
oil displacement pump including relief flow. The water pumps use the
[host network](../../src/engine/combustion_engine.hpp) 120 kPa zero-flow
head and a linear drop to zero head at displacement flow. Estimate series
resistance from 6 × 10⁶ Pa·s/m³ for the exchanger plus 3 × 10⁶ Pa·s/m⁴
times stroke times cylinder count for the jacket. Hydraulic work returns
to the fluid. The mechanical lift pump follows the drawing's linear head
curve up to rated speed at 1200 rpm. The needle limits delivery. Separate
potential energy of lifted fuel from dissipated head. No high-pressure
diesel injection pump efficiency map is supplied.

The drawing's electrical circuit supplies generator terminal voltage and
current, including cut-out and current limiting. Add armature copper loss
before applying generator efficiency. Reverse current can assist the
shaft. The boost and auxiliary pump switches start open. Starter input in
the cold-start fixture is externally prescribed.

Each impeller stage adds forward mass times the drawing work coefficient
times squared tip speed to gas enthalpy. Stage efficiency affects pressure
rise. The shaft pays for this transfer once. The common impeller shaft
also carries viscous and sliding drag. If synchronism would exceed clutch
torque, advance each rotor freely and exchange a limited angular impulse.
The difference in kinetic energy is clutch heat. Fixed drives stay locked.
The short 2000 rpm V12 test measured 559.4 J and 1138.8 J of gas work in
10 ms at low and high gear, respectively. High gear briefly slipped,
releasing 0.0336 J before synchronizing.

## Release replay before slow thermal feedback

Run `build/Release/engine_replay_tests.exe engines --shaft`. Start with
motored trapped charges and original cold solids at 2000 rpm. Settle
for one cycle and time the next 60 ms using 3000 steps of 20 µs,
25 mm target mesh and double precision. Use 0.65 throttle, 0.85 mixture,
the stock output ratio and a 150 N·m resisting load on the bare hub.
The [baseline machine](physics-baseline.md) ran each case individually.
All work figures below are joules per 720°. Ring totals include skirts.

| Fixture | Indicated | Rings | Journals | Pumps | Generator | Compressor | Blower heat | Brake | Controller | Output |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| OM 352 | 3060.89 | 533.37 | 787.75 | 21.64 | 41.87 | 0 | 0 | 1676.25 | 208.70 | 1884.96 |
| V12 low | 30103.66 | 1622.40 | 3313.74 | 46.09 | 148.83 | 2082.73 | 45.58 | 22844.30 | −22052.62 | 791.68 |
| V12 high | 37681.71 | 1957.21 | 3313.74 | 46.10 | 148.83 | 4045.57 | 64.21 | 28106.06 | −27314.38 | 791.68 |

| Fixture | Shaft residual J | Gas residual J | µs/tick | Wall time / simulated time |
|---|---:|---:|---:|---:|
| OM 352 | −3.85 × 10⁻¹¹ | −1.73 × 10⁻¹¹ | 75.61 | 3.78 |
| V12 low | 7.03 × 10⁻¹¹ | 2.57 × 10⁻¹⁰ | 299.94 | 15.00 |
| V12 high | −3.95 × 10⁻¹¹ | −3.02 × 10⁻¹⁰ | 378.51 | 18.93 |

Subtract kinetic energy changes at the actual window boundaries when
checking shaft closure. Gas closure includes transported energy and
the signed wall transfer. Both residuals must stay within 10⁻⁷ J.
The cold oil accounts for substantial viscous drag. A speed controller
supplies the OM 352 shortfall and absorbs surplus V12 work. These are
transient engineering estimates. No fixture achieved real time.

## Premix bearing temperature sensitivity before the separate bearing model

Run the Release replay with `engines --cycle-history` to print the
individual cycles underlying the averaging check. The test uses a
speed-controlled brake, motored initial charge, drawing wall temperatures,
25 mm target mesh, mixture 0.85 and 20 m/s cooling air. Hold throttle at
0.65 for five cycles, then at 0.30 for five more. The single runs at
3000 rpm, the OM 352 and V12 at 1500 rpm. The test checks complete angular
windows, work balance and thermal residuals separately at 20 and 10 µs.

The two-stroke has no sump. In the earlier version the journals retained the
default oil's initial 298.15 K because the contact update requires a
sump. Ring friction responds to liner temperature. At the fifth cycle
the liner is at 400.25 K. There is no measured bearing temperature in
the drawing. The table shows joules over that cycle.

| Step | Gas work | Journal loss | Piston loss | Brake work | Journal loss at 40 °C | Implied brake work at 40 °C |
|---|---:|---:|---:|---:|---:|---:|
| 20 µs | 14.034 | 17.975 | 0.945 | −4.887 | 7.218 | +5.870 |
| 10 µs | 14.018 | 17.975 | 0.945 | −4.903 | 7.218 | +5.854 |

Negative work means that the brake must drive the engine to hold the
specified speed. The first cycle at 20 µs gave +24.97 J while still
burning the initial charge. Using that cycle as a steady prediction
would reverse the direction of work relative to the fifth cycle.

The last two columns evaluate only the bearing loss against the
original pressure, speed and geometry history. A finite difference
of piston pin position supplies the inertia load. The same calculation
at 25 °C must reproduce the integrated journal loss within 10⁻⁵ J.
The 40 °C point comes from the existing viscosity curve. It is a
sensitivity test, with no change to the simulated trajectory. Neither
temperature has been established as the operating value. A cycle map
using these results would carry that uncertainty into reduced operation.

## Repeat with the separate bearing model

The same fifth cycle now uses the [two-stroke oil proxy](physical-inputs.md#premix-oil-and-bearings)
and a simulated journal temperature. At 20 µs the journal reached
298.701 K, loss was 3.451 J and brake work was +9.801 J. At 10 µs the
corresponding values were 298.701 K, 3.451 J and +9.762 J. The modest
temperature rise over 100 ms means that most of the change came from
the assumed oil properties. The sensitivity columns of `--cycle-history`
now use the currently selected lubricant. The reconstruction checks
the temperature history of the active simulation.

## Repeat with the 2 ms cooling update

This `--shaft` replay includes [thermal feedback](thermal-feedback.md)
and predates the complete exhaust profiles.
The small drop in journal work follows oil heating. These are individual
timings collected at different times. They cannot isolate the extra
cost of cooling.

| Fixture | Journal J | Brake J | Controller J | Shaft residual J | Gas residual J | µs/tick |
|---|---:|---:|---:|---:|---:|---:|
| OM 352 | 784.36 | 1679.63 | 205.32 | −4.06 × 10⁻¹¹ | −1.27 × 10⁻¹¹ | 103.34 |
| V12 low | 3288.69 | 22869.13 | −22077.45 | 2.26 × 10⁻¹¹ | −6.33 × 10⁻¹⁰ | 366.85 |
| V12 high | 3288.04 | 28131.59 | −27339.91 | −3.23 × 10⁻¹¹ | −4.15 × 10⁻¹⁰ | 376.51 |

With the [complete tube profiles](physical-inputs.md#exhaust-capacity-from-the-complete-profile),
the same brake readings were 1674.35, 22125.67 and 27045.48 J respectively.
The maximum absolute shaft residual was 4.15 × 10⁻¹¹ J and the largest
gas residual was 1.17 × 10⁻⁹ J.
