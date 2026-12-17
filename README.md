# Combustion Engine Model

## Fuel thermodynamics

`FuelComposition<T>` in [fuel_composition.hpp](src/fuel_composition.hpp)
models a spatially uniform parcel. `T` must be a floating-point type.
`octaneRating` is a runtime member, defaulting to 95. Ratings 0--100 specify a **primary reference
fuel (PRF)**: the liquid volume percentage of iso-octane in n-heptane, converted
to mass and mole fractions using densities 692/684 kg/m3 and molecular masses
114.2285/100.2019 kg/kmol. Octane is knock resistance, not a linear energy multiplier;
this surrogate does not uniquely describe commercial gasoline or ethanol blends.

All six composition fractions are **mass fractions of the entire parcel**, not
volume fractions. Nonempty fractions must sum to one (within floating-point
tolerance); zero-filled parcels are empty. Initialize:

- `liquidFuelFraction`: condensable liquid PRF;
- `vaporisedFuelFraction`: condensable, combustible PRF vapor;
- `gasFuelFraction`: noncondensing combustible gas with the same surrogate chemistry;
- `exhaustGasFraction`: nonreactive wet combustion products;
- `oxygenFraction`: available molecular oxygen;
- `inertGasFraction`: nonreactive nitrogen.

Temperatures are kelvin; oxygen and nitrogen share `oxidizerTemperature_Kelvin`.
The original four temperature fields are retained. Fields default to zero mass
and 298.15 K; oxygen is never supplied implicitly.

```cpp
FuelComposition<double> mixture;
mixture.octaneRating = 95;
mixture.gasFuelFraction = 0.05;
mixture.oxygenFraction = 0.22;
mixture.inertGasFraction = 0.73;
mixture.mass_kg = 0.0005;
PipeComponent<double> chamber(mixture, 298.15, 0.0005);
// Seconds, final component volume in m3, spark event.
double work_J = chamber.evolveInVolume(0.001, 0.0005, true);
double pressure_kPa = chamber.getPressure_kPa();
// Pressure force on a 0.005 m2 surface against atmospheric pressure.
double force_N = (pressure_kPa - 101.325) * 1000 * 0.005;
```

The optional spark argument requests ignition during this timestep.
`flameIgnited` persists across calls while gaseous fuel and oxygen remain. The flame goes out once the
burnable mixture (the fuel the oxygen can still burn) has fallen to 5 % of a stoichiometric charge, so a
burned-out cylinder does not carry its flame into the next fresh charge.
`autoignitionIntegral` stores the unburned parcel's induction history; reset both
when replacing the parcel with a fresh charge. Zero timesteps do not latch sparks.
Burning consumes vapor and gas proportionally, never liquid directly.
Set the octane rating before initializing/evolving a charge; changing it on an
existing parcel changes its surrogate properties, not just its ignition delay.

### Pressure, volume and future mechanics

`PipeComponent` owns the available volume; `FuelComposition` owns only the
mixture's mass and thermodynamic state. Construct a component with
`PipeComponent(mixture, wallKelvin = 298.15, initialVolume_m3 = 0.001)`.
Its pressure-capable API is `evolveInVolume(dt, finalVolume_m3,
spark = false, heatTransferRate_per_s = 10)`, returning boundary work and
committing the new volume only after successful evolution. Positive mass requires
normalized nonempty composition; zero mass
requires all fractions zero. Volume must always be finite and positive, including
for an empty component (vacuum). Defaults are zero mass and 0.001 m3.

For standalone mixture calculations, pass geometry explicitly:
`mixture.getPressure_kPa(availableVolume_m3)` and
`mixture.evolveInVolume(dt, ambientKelvin, initialVolume_m3, finalVolume_m3,
spark = false, heatTransferRate_per_s = 10)`. These do not store or change geometry.

- `getPressure_kPa()` calculates **absolute** pressure from
  `P = mass * sum(fraction_i * R_i * temperature_i) / volume`, converting Pa
  to kPa. Liquid contributes no ideal-gas pressure; its displacement volume is
  neglected, appropriate for dilute fuel droplets. Gas constants come from the
  PRF, oxygen, nitrogen, and stoichiometric wet-product molecular masses.
- `getInternalEnergy_J()` exposes `U = H - P*V` using the same heat capacities
  and reference enthalpies as the phase/combustion model. Its arbitrary reference
  permits negative values; differences are the physically relevant quantities.
- `getTemperature_Kelvin()` is the internal-energy-conserving mixed temperature
  (298.15 K for vacuum). Evolution equilibrates all component temperatures.
- A fixed final volume models a rigid chamber: combustion increases internal
  energy, temperature and pressure, rather than holding pressure externally fixed.
  Phase equilibrium and autoignition use the parcel's evolving pressure.
- A caller-supplied volume change models compression/expansion without implementing
  a piston. Volume follows a log-linear path over the timestep. Symmetric
  half-volume steps around heat transfer/phase change/combustion account for
  `dU = -P*dV`. Each frozen-composition adiabatic step uses
  `T2/T1 = (V1/V2)^(Rmix/Cvmix)`. Returned work is **joules done by the parcel**:
  positive for expansion and negative for compression. Without heat transfer
  or burning, `U_final + work = U_initial`.
- Pass a zero heat-transfer rate for adiabatic evolution. A zero timestep is a
  no-op and cannot change volume.

For future mechanics, pressure force is `(inside_kPa - outside_kPa) * 1000 * area_m2`
in newtons. Its direction depends on the surface orientation; cylinder pressure
often closes an inward-opening poppet valve. This API does **not** implement
piston/valve motion, springs, cam timing, or crankshaft geometry.

### Independent pressure-driven gas exchange

Connections are represented by `GasConnection<T>` in
[gas_connection.hpp](src/gas_connection.hpp). Construct
`GasConnection(firstPipe, secondPipe, area_m2, Cd = 0.7)` to bind both components.
`connection.exchangeGas(deltaTime)` takes **time in seconds**, not a mass or flow
rate, and reads both components' current mixtures and volumes. Both mixtures must
be valid finite parcels; an empty mixture is a valid vacuum. The connection is
non-owning: both components must outlive it and stay at the same addresses.
`getFirstComponent()` and `getSecondComponent()` expose its endpoints.
Outflow energy is calculated directly from the removed gas and adiabatic cooling,
without subtracting nearly equal reservoir energy totals. This keeps small flows from
large atmosphere volumes stable with `float`; reported flow uses the transferred mass
even when the donor's stored mass cannot resolve that tiny change.

```cpp
#include "pipe_component.hpp"

FuelComposition<double> first;
first.inertGasFraction = 1;
first.mass_kg = 0.001;
PipeComponent<double> firstPipe(first, 298.15, 0.001);
PipeComponent<double> secondPipe({}, 298.15, 0.002); // Initially empty.
auto connection = firstPipe.connectGas(secondPipe, 0.00001, 0.7);
double dt = 0.0001;
double massIntoFirst_kg = connection.exchangeGas(dt);
double flowFirstToSecond_kg_s = connection.getMassFlowRate_kg_s();

// After processing every connection, evolve each component separately.
firstPipe.evolveInVolume(dt);
secondPipe.evolveInVolume(dt);
```

The higher-pressure volume supplies its well-mixed **gas** to the lower-pressure
volume, updating both masses, compositions and internal energies. Liquid remains
in its original component. As in the lumped thermodynamic model, an active
pressure-driven connection first mixes each parcel's component temperatures
internally at conserved energy. Flow direction is evaluated after that internal
mixing, which can change pressure when the initial phase temperatures differ.
The return value is exchanged mass in kg, **positive
into the first component**. The connection stores the average rate in kg/s,
exposed by `getMassFlowRate_kg_s()`: **positive from the first component toward
the second**, negative for reverse flow. A zero timestep or failed exchange
preserves the previous rate; a closed or equal-pressure link records zero after
a positive timestep. Neither component stores a connection-specific rate.

Flow uses a quasi-steady, compressible ideal-gas orifice model, with the upstream
mixture's gas constant, temperature and heat-capacity ratio `gamma = cp/cv`.
For `r = Pdown/Pup` above the critical pressure ratio,
`mdot = Cd*A*Pup/sqrt(R*Tup) * sqrt(2*gamma/(gamma-1) *
(r^(2/gamma) - r^((gamma+1)/gamma)))`, using Pa internally.
At/below `rcrit = (2/(gamma+1))^(gamma/(gamma-1))`, the flow is choked and
its factor becomes `sqrt(gamma)*(2/(gamma+1))^((gamma+1)/(2*(gamma-1)))`.
Area must be finite and nonnegative; the discharge coefficient must be in [0,1].
Zero area/coefficient closes a connection. Equal pressures cause no advective
exchange, even at different temperatures; diffusion/conduction are not modeled.

Adaptive substeps transfer at most 1% of the donor's available gas mass. An
energy-conserving bisection limits a step that would reverse the pressure
difference, so a long call cannot overdraw a parcel or overshoot equal pressure.
Pressures within 16 floating-point epsilons relatively are treated as equal.
Each donor undergoes adiabatic blowdown; **exactly the energy it loses** is added
to the receiver, including flow work and latent-enthalpy offsets. The receiving
gas mixes thermally with its existing contents. Both volumes keep their volumes.
Calls are limited to 10 s and 100000 integration substeps; invalid inputs or
unrepresentable/convergence failures throw without committing either volume.

Exchange does **not** run combustion, autoignition accumulation, phase changes,
wall heating, or boundary-volume work. Advection and thermal mixing necessarily
change temperatures. Inflow resets the receiver's unburned autoignition integral
but does not import flame history. Fuel/product gas transfer requires matching
octane ratings; oxygen/nitrogen inflow can use any valid rating. Mixing distinct
PRF fuel ratings/product chemistries is not modeled.

The old public prescribed-mass exchange interface is removed. No infinite
reservoir is implicit; an external tank or environment must be represented by
another finite volume. Pressure waves, momentum, jet storage, frictional pipe
losses, and automatic valve mechanics are outside this lumped orifice model.

### Engine/pipe integration

`PipeComponent<T>(initialComposition, wallKelvin = 298.15, initialVolume_m3 = 0.001)`
uses the volume-based API
and exposes the actual gas temperature/pressure, rather than a separate stale
pressure field. `evolveInVolume(dt, spark = false)` only advances its fixed-volume
thermodynamics. `connectGas(otherPipe, area_m2, Cd = 0.7)` returns a connection
bound to both pipes. To simulate compression or expansion, call
`pipe.evolveInVolume(dt, finalVolume_m3, spark, heatTransferRate_per_s)`; this
updates the mixture's energy through boundary work as well as the pipe's geometry.
The old combined
flow-and-thermodynamics pipe step is removed.

`CombustionEngine<T>(initialComposition, wallKelvin = 298.15, initialVolume_m3 = 0.001)`
initializes its four existing pipes with copies of that parcel and the specified
component volume. Register actual connections with
`connectExhaustPipes(firstIndex, secondIndex, area_m2, Cd = 0.7)`. There are **no
implicit connections**. Then run the two engine-wide phases:

```cpp
engine.exchangeGas(dt);
engine.evolveThermodynamics(dt, /*spark=*/false);
```

`evolveState(dt, spark = false)` is a convenience wrapper that runs these phases
in that order: all configured exchanges, then every component's thermodynamics.
Each phase commits atomically. The engine stores `GasConnection` objects directly,
not separate connection records. `getGasConnection(index)` exposes a registered
connection and its endpoints. Each registered link stores its signed average
mass flow rate, exposed by `getPipeConnectionFlowRate(index)`: positive means
flow from the link's first pipe toward its second. `getExhaustFlowRate(index)`
returns a component's **net** average inflow across its links, including zero
for unconnected components. `getExhaustPipe(index)` allows direct access when
assembling a different component network. Exchange preserves component addresses.
Copying an engine rebinds its connections to the copied components; moving an
engine transfers its components and connections together.

Links are advanced sequentially in registration order using updated parcel states;
this is an operator-split lumped network, not a simultaneous flow solver. Use
small common timesteps for a coupled network; finite openings need not equalize
all component pressures in one step. Default pipes contain vacuum. No piston,
valve-motion, or crankshaft dynamics have been added. The executable demonstrates
fixed-volume ignition and reports the resulting pressure increase.

### Pipe wall heat

Every pipe has a wall that exchanges heat with the gas inside it
(`heatTransferRate_per_s` relaxation, default 10/s). By default the wall is an
ideal reservoir at constant temperature. Calling
`pipe.setWallThermalProperties(heatCapacity_J_K, externalConductance_W_K, externalKelvin)`
gives it a finite thermal mass:

- gas and wall are integrated together: in every substep both relax exactly towards
  their common temperature `(C_gas*T_gas + C_wall*T_wall) / (C_gas + C_wall)` at the rate
  `heatTransferRate_per_s * (1 + C_gas / C_wall)`. The wall receives exactly the heat the
  gas lost (`dT_wall = -Q_gas / C_wall`), so gas plus wall energy is conserved, and even a
  wall much lighter than the gas cannot overshoot the gas temperature;
- the wall then cools (or warms) towards the surroundings through `h*A`, integrated
  exactly: `T_wall = T_ext + (T_wall - T_ext) * exp(-dt * hA / C_wall)`.

`getWallTemperature_Kelvin()` and `setWallTemperature_Kelvin()` access the state.
Fixed-state pipes (fuel injector) and the room keep their wall unchanged.
`TwoStrokeEngineParameters` sets the cylinder (540 J/K, 4 W/K fins), crankcase
(900 J/K, 2 W/K) and exhaust pipe (200 J/K, 1 W/K) walls. Their time constants
are minutes, so the exhaust pipe warms by a few kelvin per second of running.

### V12 aircraft engine

`createV12AircraftEngine(V12AircraftEngineParameters<T>{})` builds a naturally aspirated
60-degree V12 four-stroke engine sized like the Rolls-Royce Merlin (137.2 mm bore,
152.4 mm stroke, 27 litres, compression ratio 6). The executable can run it alongside the V8 and the two-stroke.

- Cylinders 0-5 are A1-A6 and 6-11 are B1-B6 (`V12Pipe::cylinder(i)`). Both banks share
  the intake manifold (`V12Pipe::intake`) and have their own exhaust manifold
  (`V12Pipe::exhaustBankA/B`) that vents to the atmosphere through the ejector stubs.
- A twin-choke updraught carburettor (`p.carburettor`, an `InjectionSystem` scaled from the V8 by swept
  volume) draws air from `V12Pipe::airInlet` through `V12Connection::throttle` and meters liquid fuel into it.
- Each cylinder has an intake and an exhaust valve (`V12Connection::intakeValve(i)`,
  `exhaustValve(i)`) on half-speed camshafts. Each valve stands for the cylinder's
  two real valves, with diameter and lift scaled by sqrt(2). Timing: intake 30 degrees
  before top dead centre to 60 degrees after bottom dead centre; exhaust 60 degrees
  before bottom dead centre to 25 degrees after top dead centre.
- The six-throw crankshaft fires 1A-6B-4A-3B-2A-5B-6A-1B-3A-4B-5A-2B, one cylinder every
  60 degrees. Every cylinder has its own magneto (`getMagnetoCount()` magnetos), so its
  plug also sparks harmlessly into burnt gas at the end of the exhaust stroke (wasted spark).
- Liquid cooling: the cylinder walls exchange heat with 380 K coolant. The propeller is
  the driveshaft behind the 0.42:1 reduction gear, with the clutch engaged from the start.
  Its aerodynamic load is linearized as `torque = -k * propeller speed`. With the default
  `k = 45 N m s` the engine settles at about 2800 rpm (propeller about 1180 rpm, roughly
  700 kW).

### V8 aircraft engine

`createV8AircraftEngine(V8AircraftEngineParameters<T>{})` builds a naturally aspirated,
liquid-cooled 90-degree V8 with 8.2 L displacement, using the Curtiss OX-5 as a size
reference. Cylinders 0-3 are odd-numbered cylinders 1/3/5/7 on bank A; 4-7 are even-numbered
cylinders 2/4/6/8 on bank B (`V8Pipe::cylinder(i)`). Both banks breathe from one 4 L intake
manifold (`V8Pipe::intake`). Ambient air from `V8Pipe::airInlet` flows through the throttle
connection (`V8Connection::throttle`), where an `InjectionSystem` carburettor
(`p.carburettor`) meters liquid fuel into the charge; the banks have separate exhaust
manifolds. The firing order is 1-8-4-3-6-5-7-2, evenly spaced every
90 crank degrees. Each cylinder has its own magneto and modeled intake/exhaust valve pair.
The propeller is directly driven with a linearized aerodynamic load; at full throttle the
default load settles near 1700 propeller rpm in this model (about 1000 rpm at 10 % throttle).
`main.cpp` starts with this V8 model.

### Two-stroke on the test stand

`createTwoStrokeEngine()` builds a 50 cc single whose optional parts are all off by default: it then breathes
from an always-fresh premix injector and drives a bare geared shaft. `twoStrokePropellerEngineParameters<T>()`
fits it for the test stand: a slide carburettor with a 3 kg tank, a direct-drive two-blade 22 × 9 inch wooden
propeller and a 20 N·m hobby starter (compression alone needs about 20 N·m on the crank). The one-piece
wooden propeller has fixed pitch (`PropellerParameters::variablePitch = false`). The throttle's idle stop
leaves 2 % of the 16 mm bore open, so the closed throttle really throttles the engine. It has no oil
circuit (the oil is mixed into the fuel) and no coolant, so the dashboard blanks those gauges. In this model it
settles near 4900 rpm at full throttle and makes only about 1 kW, less than a real 50 cc engine, because its
breathing is simplified.

#### Throttle and mixture

`configureThrottle(connectionId, fullOpenArea_m2, idleOpening, throttle)` turns a gas
connection into a butterfly throttle: `setThrottle(p)` with `p` in [0, 1] sets the opening
area to `fullOpenArea * (idleOpening + (1 - idleOpening) * (1 - cos(p * 90°)))`, so a closed
throttle rests on the idle stop. `configureMixture(carburettorPipeId, fullRichFuelMassFraction,
mixture)` controls a fixed-state premix supply: `setMixture(m)` refills it with
a premixed charge holding `m * fullRichFuelMassFraction` fuel (0 is idle cut-off: pure air).

The V8, the V12 and the test-stand two-stroke instead use `configureInjectionSystem(params)`. The `InjectionSystem`
([injection_system.hpp](src/injection_system.hpp)) models a fuel tank, a pump, a float bowl and a
main jet. Each step it meters fuel in proportion to the air mass that flowed through the throttle
connection and injects it as liquid with `PipeComponent::injectLiquidFuel`. With an injection system
configured, `setThrottle`/`setMixture` are forwarded to it. `getFuelTank_kg()`,
`getFuelTankCapacity_kg()`, `getFloatBowlFuel_kg()`, `getTotalFuelConsumed_kg()`,
`setFuelPumpEnabled(bool)` and `refuel(kg)` expose the fuel system. The V8 uses
`throttleBoreDiameter_m`, `idleThrottleOpening`, `throttle`, `carburettor` and `mixture` (0.8)
from its parameters.

#### Starter motor

`configureStarter(StarterMotorParameters<T>{})` sets up an electric starter with a linear
torque/speed curve: it gives `stallTorque_Nm` (default 1500 N m at the crankshaft, through the
starter gearing) at rest, falling to zero at `noLoadSpeed_rpm` (default 300 rpm). An overrunning
clutch means it never brakes the engine above that speed. `setStarterEngaged(bool)` switches it
on and off; `getStarterTorque_Nm()` returns the current torque. The starter only cranks the engine
slowly; above cranking speed the engine accelerates on its own combustion. The V12 uses a
2500 N m starter.

#### Inertia starter

[inertia_starter.hpp](src/inertia_starter.hpp) models an Eclipse-type inertia starter, set up with
`configureInertiaStarter(InertiaStarterParameters<T>{})`. All three factory engines have one (the
dashboard uses it instead of the electric starter). It is worked by a spring-loaded three-position
switch, `setInertiaStarterSwitch(InertiaStarterSwitch::wind / neutral / engage)`:

- **Winding** (switch held down): a small motor with a linear torque/speed curve winds a light flywheel
  up against viscous windage and Coulomb bearing drag. The V12 and V8 flywheels reach about 11,600 rpm
  (30 kJ and 15 kJ), 90 % of that in about 19 s.
- **Neutral** (switch released): the motor is off, the jaw is out and the flywheel coasts down slowly.
- **Meshing** (switch held up): the starter jaw meshes with the crankshaft for as long as the switch is
  held. The flywheel drives the jaw through a reduction gear (`reductionRatio`, 50 on the V12, 45 on the
  V8) and a multi-disc slip clutch.
- **Clutch**: the clutch pressure builds up over `engageTime_s`. Then the clutch transmits at most
  `clutchSlipTorque_Nm` at the jaw, with a Stribeck breakaway peak of `clutchBreakawayFactor` at low
  slip. Below that torque it sticks: the jaw torque matches the jaw and crank speeds within one step,
  using the reduced inertia of the flywheel (G^2 J) and everything the crank turns.
- **One way**: the jaw teeth are ramped, so the jaw never brakes the crankshaft. Once the firing engine
  overruns it by `overrunMargin` plus `overrunSpeed_rad_s`, the jaw is kicked back; while the switch is
  still held up, it slides in again, with the clutch pressure building up anew, when the crank has
  slowed to the jaw speed.
- **Block reaction**: the flywheel's change of angular momentum, from both the motor and the clutch,
  reacts on the engine block. The reduction gear housing therefore takes the torque difference.

The V12 and V8 jaws crank at about 200 rpm, fast enough for the magnetos to spark. The two-stroke has a
scaled-down starter whose jaw turns at up to about 1400 rpm. `getInertiaStarterStatus()` returns the
phase (idle / winding / meshed), flywheel speed and energy, clutch torque, slip speed and slip power.
`getPipeConnectionTransferredMass_kg(id)` returns the cumulative mass through a connection
(useful for mean air/fuel flow), and `getDriveshaftLoadPower_W()` the power absorbed by the load.

### Work thread

After the engine is fully assembled, `engine.startWorkThread()` starts a worker owned by
the `CombustionEngine` that repeatedly calls `evolveState` with real elapsed time measured
by `std::chrono::steady_clock` (monotonic, unlike `system_clock`). Each elapsed interval is
split into equal sub-steps of at most `maxTimeStep_s` (default 10 µs). Elapsed time above
`maxCatchUp_s` (default 20 ms) is skipped instead of simulated, so a machine slower than
real time runs in slow motion instead of falling ever further behind; the skipped amount is
reported by `getSkippedRealTime_s()`. `stopWorkThread()` (also called by the destructor)
stops and joins the worker and rethrows a simulation error from the worker once.

The optional third argument, `maxStepStretch` (default 1), makes the step adaptive. The worker measures
its wall time per step, including waits for other threads, and lengthens the step limit to keep that cost
below about 75 % of the simulated time, up to `maxStepStretch * maxTimeStep_s`. It shrinks back when steps
become cheap again; `getWorkTimeStepLimit_s()` reports the current limit. The simulator passes 3: a V12
step costs about 11-14 µs on one core, so a fixed 10 µs step ran at only about 0.6x real time next to the
CFD and the renderers, and the exhaust sound kept running dry. Up to 30 µs, the V12 and V8 stay within
about 0.5 % of the 10 µs RPM and power. The simulator's base step is the audio sample period (see the RATE
plate under [Engine sound](#engine-sound)): 10 µs at 100 kHz, 40 µs at the default 25 kHz, up to 100 µs at 10 kHz. At 40 µs the V12 and V8 turn
within about 0.5 % of their 10 µs RPM, with about 1-2 % more power; the two-stroke turns about 3 % slower.
At 100 µs the V12 and V8 are still within about 1 % of RPM and 4 % of power, but the two-stroke turns about 9 % slower.

While the thread runs, value getters/setters (`getCranckshaftRPM`, `getPipeComponentState`,
`setMagnetoEnabled`, `setClutchEngaged`, `setCrankshaftExternalTorque_Nm`, ...) are
mutex-protected and safe to call from other threads. Methods that return references, change
the assembly, step the engine manually, or move the engine throw `std::logic_error` until the
thread is stopped. Held external torques (`set...ExternalTorque_Nm`) are applied on every step.
`startPressureRecording` resamples pipe pressures at a fixed simulated period for audio;
fetch them with `takeRecordedPressureSamples`.

### Legacy prescribed-pressure API

`evolveThermodynamics(dt, ambientKelvin, absolutePressure_kPa, spark = false)`
remains available with its original prescribed-pressure, specific-enthalpy
behavior and does not require parcel mass. It does **not** evolve volume or maintain
the parcel's mass/volume equation of state at that prescribed pressure.
Use `PipeComponent::evolveInVolume` and `PipeComponent::getPressure_kPa()` for combustion-generated pressure and
future mechanical-force calculations; do not treat the legacy pressure argument
as a calculated cylinder pressure.

### Equations and assumptions

- Internal thermal mixing is instantaneous and conserves internal energy in
  volume-based mode (enthalpy in prescribed-pressure mode). All components
  receive a common temperature after a positive timestep. Ambient heat exchange
  follows Newton cooling with a **0.1 s** relaxation time.
- Vapor/liquid equilibrium uses ideal-gas fuel partial pressure and an ideal PRF
  saturation-pressure mixture. Each component uses Clausius-Clapeyron anchored at
  its normal boiling point (371.58/372.39 K), normal-boiling vaporization enthalpy
  (31.77/30.79 kJ/mol), and 101.325 kPa. The energy-conserving equilibrium vapor
  mass is found by bisection and approached with a **0.01 s** relaxation time.
  Evaporation absorbs latent heat; condensation releases it.
- Sensible enthalpies use constant heat capacities in J/(kg K): liquid PRF
  2240/2120 (heptane/iso-octane), gaseous fuel 1700, wet products 1300, oxygen 918,
  nitrogen 1040. Reference temperature is 298.15 K. Vapor/gas enthalpy includes
  365/307 kJ/kg latent heat at that reference temperature. Thus phase change
  conserves the appropriate sensible-plus-latent energy, rather than independently
  clamping temperatures. Volume-based evolution uses `cv = cp - R` for each gas.
- Autoignition uses the Douaud-Eyzat engineering correlation:
  `tau = 0.01768 * (ON/100)^3.402 * (P/101.325)^(-1.7) * exp(3800/T)`
  in **seconds**, with `P` in kPa and `T` in kelvin. The Livengood-Wu integral
  `integral(dt/tau)` triggers ignition at one. Integration is disabled below
  **650 K** to avoid unphysical room-temperature ignition from extrapolating
  this high-temperature correlation. Below ON 50, log-delay is continued with
  its ON-50 tangent; this positive, nonsingular extension is **not calibrated**.
- Ignited fuel burns with a **0.002 s** first-order relaxation time, limited by
  explicitly available oxygen. Stoichiometry is `C7H16 + 11 O2 -> 7 CO2 + 8 H2O`
  and `C8H18 + 12.5 O2 -> 8 CO2 + 9 H2O`. Product mass includes consumed oxygen.
  Liquid-reference lower heating values are 44.6/44.3 MJ/kg; mass-weighted
  chemical heat is added to parcel internal energy (enthalpy in legacy mode).
  Vapor's latent enthalpy is retained.
- Integration uses substeps no greater than **0.1 ms**, including the fraction
  of a substep remaining after autoignition. Calls longer than 10 s are rejected
  to bound integration cost. Nonfinite/unphysical inputs throw
  `std::invalid_argument`; numerical failure throws `std::runtime_error`.
  Failure leaves the original state unchanged.

This is a reduced engineering model, **not a validated knock or chemical-kinetics
solver**. Relaxation times are nominal closure parameters, not inferred engine
geometry. It omits low-temperature/NTC chemistry, flammability and quenching
limits, spark-energy deposition, preferential evaporation, temperature-dependent
heat capacities, dissociation, emissions and critical-fluid behavior.
Use phase predictions near ordinary subcritical boiling conditions and ignition
trends at hot engine-charge conditions, not cryogenic/supercritical states.
High-temperature flame temperatures are approximate. Volume and gas exchange
are supplied by callers; mechanical motion and pressure-driven flow are not
solved automatically.

Property references:
[NIST n-heptane phase data](https://webbook.nist.gov/cgi/cbook.cgi?ID=C142825&Mask=4),
[NIST iso-octane phase data](https://webbook.nist.gov/cgi/cbook.cgi?ID=C540841&Mask=4).
Ignition correlation: Douaud and Eyzat, *Four-Octane-Number Method for Predicting
the Anti-Knock Behavior of Fuels and Engines*, SAE 780080 (1978),
[doi:10.4271/780080](https://doi.org/10.4271/780080).

## Engine sound

`EngineAudioSynthesis` in [engine_audio_synthesis.hpp](src/engine_audio_synthesis.hpp) turns the exhaust
pressure into sound. Collect one pressure sample (kPa) per simulation step and pass chunks with
`synthesizeAudio(exhaustPressureBuffer, dt)`. The mean pressure is removed (20 Hz high-pass), the pulses are
anti-alias filtered and resampled from the simulation rate to 48 kHz. Then they pass through this chain:

    pulse * gain_per_kPa -> propeller and starter sound -> atmospheric propagation -> compressor
        -> peak limiter -> volume

  [propeller_sound.hpp](src/propeller_sound.hpp) is driven by the propeller speed and the power it absorbs,
  which are set with `setPropellerOperatingPoint(rpm, power_W)`:
  - **Tip vortex**: noise band-passed at the vortex-shedding frequency (Strouhal number times tip speed divided
    by the vortex core size), modulated at the blade passing frequency, plus the rotational blade passing
    tone and its harmonics. The level rises with the cube of the tip Mach number.
  - **Propwash**: turbulent slipstream noise. The slipstream speed comes from momentum theory,
    `v = cbrt(P / (2 rho A))`. The level rises with v^4, with slow gusts and a blade beat.

  Each source can be switched with `setTipVortexSoundEnabled` / `setPropwashSoundEnabled` from any thread;
  it fades over 50 ms.

  [starter_sound.hpp](src/starter_sound.hpp) is driven by the inertia starter's state, which is set with
  `setStarterOperatingPoint`:
  - **Wind-up whine**: the flywheel's first gear stage whines at the tooth count times the flywheel speed,
    rising to a few kHz like a siren. It comes with a once-per-turn unbalance hum, bearing hiss and, while
    the motor runs, a commutator buzz. The level rises with the square of the flywheel speed, and the whine
    grows louder while the gears carry the cranking load.
  - **Clutch slip**: grinding noise whose brightness follows the slip speed, and a stick-slip screech.
    The screech is a plate resonance struck at a chatter rate that rises with the slip speed. Both grow
    with the square root of the friction power.
  - **Jaw knock**: a short thump when the jaw meshes and when it is thrown out.
- **Atmospheric propagation** (`enableAtmosphere`, `atmosphere`): `AtmosphericPropagation` in
  [atmospheric_propagation.hpp](src/atmospheric_propagation.hpp) simulates how the sound travels outdoors
  from the engine to a listener `listenerDistance_m` (30 m) away. Every path is a fractional delay tap
  with its own travel time:
  - the direct sound;
  - the ground reflection, from the image source below the ground (`groundReflectivity`, `groundCutoff_Hz`);
  - echoes from distant `reflectors` (default: a hangar, a building, a tree line and hills; each has a position,
    reflectivity, diffusion and cutoff).
  
  Each path is low-passed by air absorption from ISO 9613-1 (`temperature_Kelvin`, `relativeHumidity_percent`,
  `pressure_kPa`), so distant echoes sound dull. `turbulence` makes delays and gains wander slowly, and
  `scatteringLevel`/`scatteringDecay_s` add a quiet diffuse tail (a feedback delay network) that models
  scattering by the atmosphere and the terrain. `wetMix` (0.4) is the RMS-normalized wet fraction:
  60 % direct sound, 40 % reflected and scattered sound. Set `enableAtmosphere = false` to hear the dry pulses.
- **Compressor** (`enableCompressor`, `compressorThreshold_dBFS`, `compressorRatio`, `compressorKnee_dB`,
  `compressorMakeup_dB`): a gentle soft-knee "glue" compressor. It measures the RMS level over
  `compressorRms_s` (50 ms), with a slow attack (`compressorAttack_s` = 50 ms) and a slow release
  (`compressorRelease_s` = 0.8 s). So it rides the overall loudness rather than squashing each exhaust pulse.
  At full throttle it takes about 2 dB.
- **Peak limiter** (`limiterCeiling_dBFS` = -1, `limiterLookahead_s` = 5 ms, `limiterRelease_s`): the signal
  is delayed by the look-ahead time and the gain is lowered smoothly before a peak arrives. So no sample
  exceeds the ceiling, and the peak tops are never flattened (an instant-attack limiter would clip them
  audibly). The volume is applied after it. This caps the digital output only; how loud that is in your ears
  still depends on the system volume and the headphones. The compressor makeup is 0 dB, so full-throttle peaks
  stay around -5 dBFS and leave headroom for the system mixer and the headphone amplifier.

Playback blocks while about `bufferLatency_s` of audio is queued, so a faster-than-real-time simulation is
paced to real time; a slower one (e.g. an unoptimized Debug build) produces gaps. Use a Release build for
smooth sound. The device queue is a jitter buffer: playback waits until about 60 % of it is filled, and
pauses to refill whenever it runs dry, so a late chunk causes one gap instead of a stutter on every block. The
playback speed is nudged by at most 1 % (`maximumRateCorrection`) to hold the queue at that level, which
absorbs the drift between the simulation clock and the sound card clock. `synthesizeSamples` returns the samples without playing them. `setVolume(amplitude)` (0 to 1)
scales the output after the limiter; it may be called from any thread and is ramped over 20 ms so it
does not click.
`setBufferLatency(seconds)` (10 ms to 2 s) changes the queue length at run time from any thread: the
audio thread reopens the device with the new size before its next chunk, which leaves a brief gap. A
longer buffer rides out playback stutter (e.g. when the 3D view or the OS steals CPU time) at the cost
of more lag between the controls and the sound. In the dashboard, B / Shift+B, the arrows on the BUFFER
plate or the mouse wheel over it step through 20 ms to 1 s (default 100 ms).

The RATE plate sets the audio sample rate: 100, 67, 50, 33, 25 (default), 20, 16, 12.5 or 10 kHz (K / Shift+K, its arrows or the mouse
wheel). The engine records the exhaust pressure at that rate, and its work thread steps one sample period, so a
lower rate costs less CPU per simulated second. The sound gets duller, since the anti-alias filter follows the
rate. The chosen rate is a ceiling: when the sound is about to stutter, the simulator lowers the rate
automatically, one step at a time, and the plate shows it in amber as AUTO. It watches
`EngineAudioSynthesis::takeLowestQueueFill()`; below 30 % of the primed level, the device is about a block from
running dry. It also lowers the rate when the work thread had to skip real time. After 15 s without trouble the
rate climbs one step back; if that step soon stutters again, the next attempt waits twice as long (up to 4 min).
After each change, a reset, a resume or a new buffer size, it waits 2 s for the queue to refill. A rate change
restarts the pressure recording, the work thread and the audio thread with the new period, without resetting the
engine.

The device backends are in [engine_audio_output.cpp](src/engine_audio_output.cpp): WinMM on Windows
(MSVC and MinGW, linked to `winmm`) and ALSA on Linux (install `libasound2-dev` or `alsa-lib-devel`; CMake
warns and builds a silent version without it). If no audio device can be opened, the simulation runs silently.

## Piston inertia and engine mounts

The slider-crank reflects each piston mass into the crankshaft as `m * x'²`,
where `x` is piston drop and the derivative is with respect to crank angle.
Cylinder pressure still drives the crankshaft through `F * x'`, but some of that
force is needed to accelerate the piston. The crank feels this load even without
combustion through the `m * x' * x'' * omega²` term. Clutch lockup uses the effective
inertia at the current crank angle.

The two-stroke, V8 and V12 factories supply estimated piston masses, mounted engine
masses and inertias, and cylinder locations. Each moving piston shakes the block
along its bore axis; cylinders away from its center also produce rocking moments.
Crankshaft acceleration and braking produce opposite roll reactions. The block
responds as a damped spring-mounted rigid body about its static rest pose. This is
a small-motion model: block motion does not feed back into piston geometry, and
propeller or counterweight imbalance and separate gearbox housing loads are not modeled.

## Dashboard GUI

`CombustionEngineModel` opens a dashboard ([gui.hpp](src/gui.hpp), [gui.cpp](src/gui.cpp), drawn with
[raylib](https://www.raylib.com/) 5.5) while the engine runs on its work thread and the exhaust sound plays on a
separate audio thread. The name plate at the top left picks the engine: click its brass arrows or press
**E** / **Shift+E** to cycle through the V8, the V12 and the 50 cc two-stroke. Switching rebuilds the engine and
the airflow from scratch and clears the charts. Each engine has its own tachometer, power and fuel-flow scales.
Gauges for systems an engine does not have are replaced by blanking plates, for example the two-stroke's oil
and coolant gauges. It is styled like a vintage aircraft panel: brass-rimmed gauges on riveted crackle-black
plates, a lever quadrant, toggle switches, a guarded starter button and green-phosphor CRT screens. It shows a
tachometer (crankshaft and propeller), manifold pressure, propeller power,
fuel flow, air-fuel ratio, exhaust gas, cylinder head, oil (with oil pressure) and coolant temperatures, a fuel
reserve sight glass (tank plus
float bowl, with a LOW FUEL lamp below 10 %), an OVERSPEED lamp, throttle/mixture/magneto state, 30 s
history charts and an oscilloscope of the exhaust pressure that drives the sound. The engine block CRT overlays
an exaggerated moving outline on its rest pose and gives actual XYZ displacement in millimeters and
roll/pitch/yaw in degrees. X points along the crankshaft, Y is lateral and Z is up. The engine starts at 10 %
throttle with the magnetos off. The inertia starter has a spring-loaded three-position switch: hold it down (**S**,
or the mouse on the switch's lower half, WIND) to wind the flywheel up, then hold it up (**D**, or the upper half,
ENG) to mesh the jaw and crank the engine. Released, it springs back to the middle, where the flywheel is
disengaged and coasts. The flywheel bar beside the switch shows the flywheel speed: amber while winding or
coasting, green while meshed and red while the clutch slips. When the crank speed, averaged over 0.25 s of
simulated time, gets well into the tachometer's red arc (2300 rpm on the V8, 4300 rpm on the V12 and 7600 rpm on
the two-stroke), the OVERSPEED warning lights and stays lit until the engine is back below the top of the green
arc. It does not cut the ignition. The levers can also be dragged with the mouse, the magneto and mute
switches clicked, and the starter control held. The volume slider in the header starts at 80 % and
is mapped to amplitude squared so that equal lever steps sound about equally loud. The propeller gear ratio
(crankshaft speed / propeller speed, 0.5 to 4.0, 1.00 for the direct-drive V8) is shown in the corner of the
tachometer plate. Change it with the keys, the brass arrow buttons or the mouse wheel over the readout.
Shifting with the clutch engaged re-locks the shafts at the new ratio while conserving angular momentum. A
higher ratio turns the propeller slower, so it loads the engine less and the engine revs higher. A reset
restores the factory ratio. The TIP VORTEX and PROPWASH switches in the top-right corner of the tachometer plate
switch the propeller sounds; click them or use the keys.

The V8 and V12 propellers have variable pitch. The PITCH plate below the throttle and mixture shows the blade
angle at 0.75 radius, with a scale from the fine stop (F) to the coarse stop (C). A brass pointer marks where
the blades are, an amber tick where they are commanded, and a mark under the scale the design pitch (18.8°
for both propellers). Hold the brass arrows or **]** / **[** to turn the blades coarser or finer by 8°/s
(2°/s with Shift), or turn the mouse wheel over the plate for 1° steps. The hub's actuator follows at 12°/s,
so the blades and the load swing smoothly. The blade element model and the 3D blades turn every section by
the same offset from the design angle. The stops (`PropellerPitchControlParameters`) run from −21° to +24°
around the design pitch, about −2° to 43° at 0.75 radius. At the fine stop the blades sit near zero lift and
absorb only about a tenth of the design power, so the propeller barely loads the engine. At the coarse stop
they are stalled and absorb roughly twice the design power. The two-stroke's fixed wooden propeller has no
pitch plate.

The separate **Vulkan Engine View** shows the selected engine, its mounts, propeller and exhaust in toon
shading. Each engine has its own model and stand: the V8 with its two header banks, the Merlin-style V12 with
six ejector stubs per bank and a three-blade propeller, and the finned two-stroke with a single expansion pipe
and a wooden two-blade propeller on a small stand. The camera frames whichever engine is shown.
Drag with the left mouse button to orbit and scroll to zoom. Closing that view leaves the dashboard and
simulation running. The propeller follows the simulated driveshaft angle, and mount movement is exaggerated
for readability. Each exhaust uses the wall temperature of the simulated pipe it is connected to. Fumes follow
that pipe's outward exhaust flow; flame bursts require fuel actually burning
in the pipe with outward flow. Each outlet has its own flame, lit only while the gas in the simulated pipe
behind it is burning, so a single misfiring stub flames on its own. With the CFD running, the exhaust smoke is
released as streaklines like the smoke rake's (below), grey instead of white and short-lived (about a third of a second), carried away by the
propeller wash. The exhaust tubes narrow and fade over distance, reaching full transparency before their tips
even when the wash stretches the trail. Without a CFD field, fading puffs
are drawn instead.

The view has motion blur on the fast movers only: the propeller and, in X-ray mode, the engine's moving insides
(pistons, rods, crankshaft, camshafts, valves, gears and the starter flywheel). Everything else, including the
shell, stays sharp. The static scene, including the X-ray cutaway, is drawn once into colour and depth images.
The propeller and moving internals then share one accumulation pass. At each shutter sample a depth pre-pass
finds the nearest moving surface, and the static depth hides that surface wherever the static scene is closer.
The visible moving surfaces contribute their shutter-weighted colour. The full-screen resolve mixes in the
static scene for the uncovered part of the exposure. Only the moving meshes are drawn repeatedly, up to 256
samples, and their sub-frame timing is jittered so the blades do not lock into a standing-propeller strobe.

By default the mix simulates a rolling shutter, like a phone camera's CMOS sensor read out line by line. Each
sub-frame's weight is a function of the pixel row: every row sees a tent-shaped exposure window about a third as
wide as the global shutter's. The window's centre slides over most of the span, from further back in time at the
top of the image to more recent at the bottom, and each row's weights are normalised to sum to one. The blades
therefore stay blurred but visibly skew and bend between the top and bottom of the image.

To smooth the ghost copies of the blades, every pixel shifts and stretches its exposure window by a random amount,
with a new pattern every frame. In a still screenshot this shows as fine grain; in motion it averages into a soft
smear.

The CAMERA button in the dashboard header opens the camera dialog:
- **MOTION BLUR** sets each row's exposure time, 0–30 ms (OFF at 0 freezes the propeller);
- **ROLLING SHUTTER** sets the time to read the rows out from top to bottom, 0–50 ms, shown with the scan
  frequency it makes (GLOBAL at 0: every row is exposed at the same moment). A longer readout bends the blades more;
- **DEFINITION** sets how crisp the bands are: at 100 % every pixel's exposure window holds still and the bent
  blades show sharp; toward 0 % the windows wander at random over a wider range and smear the blades into a haze;
- **DEFAULTS** brings back 4 ms, 10 ms and 50 %;
- **X-RAY** (or the X key in the view) shows the engine's insides.

In X-ray mode, the engine casing is always hidden. Cylinder liners and gas pipes use faint, smooth alpha
blending instead of stippling. Pipe routes are drawn as continuous tubes with rounded elbows in both views,
and flow markers follow the same bends. Their gas contents
add a slight tint, and opaque parts stay visible through the glass. With motion blur, the nearest glass depth
keeps the tint from painting over foreground moving parts. In **CAMERA**, use **HIDE ALL X-RAY GROUPS** and
switch on just the groups you want to inspect. **SHOW ALL X-RAY GROUPS** restores the full cutaway. These controls don't change
the simulation or the editor's complete view. You can see:
- the pistons with their rings, wrist pins and connecting rods;
- the crankshaft with its throws, webs and counterweights, and the main bearings;
- the camshafts, glass cylinder liners, spark plugs and poppet valves, whose heads and stems move away from
  their fixed seats and guides by the simulated valve lift;
- the propeller shaft, the reduction gear's sun, planets and ring, and the inertia starter's flywheel and jaw;
- the intake, transfer and exhaust pipes as glass with their contents, and the oil and coolant pipes inside the shell.

The oil tank, oil cooler, pumps, radiators and exterior oil and coolant pipes remain visible in normal view.

All of it comes from the engine's `EngineLayout` ([engine_layout.hpp](src/engine_layout.hpp)):
- **Cylinders** are taken straight from the physics. Each piston link's axial position, bank angle and crank offset come from it, and so do each cylinder's bore, stroke, rod length and clearance. Each piston is drawn at the drop the slider-crank physics gives it. Its rod runs to the crank pin, and vee partners share one pin.
- **Pipes, shafts, bearings, vessels, gear and starter** are placed by each factory with `setLayout`. Each pipe route names the simulated gas volume it carries.
- **The shell** is a list of rolled boxes and frustums with a finish (casting, dark, steel, brass, cooling fins):
  crankcase, sump, cylinder blocks, heads and cam covers per bank, the nose and reduction gear casing, magnetos,
  fuel pump, supercharger, the inertia starter's housing and the radiator struts. The factory builds it with
  `setLayout`, which hands it to the `EngineBlock` that owns it; a test checks that it encloses every moving part
  at every crank angle.
- **Radiators** are vessels handed to the `CoolantSystem`, which sizes their face area from them.

The same layout is the single source for everything that needs the engine's shape:
- the 3D view draws the shell, vessels and pipes from it;
- the CFD builds the engine body from it (`test_stand::airflowSettings`): every shell part and every vessel outside
  the shell becomes an engine block obstacle, so the air's pressure on all of them pushes and twists the block, and
  the spinner, sized like the drawn one, blocks the air in front of it;
- the radiators are porous cores in the CFD, not walls. The slipstream flows through them and loses about four
  dynamic pressures across the core, which slows it and pushes the block aft. The cooling system takes the CFD's
  mean speed through the cores instead of estimating it from the propeller inflow.

The contents are colour-coded:
- **Gas:** pale blue for air, grey for exhaust smoke, amber for fuel mixture. It turns red when hot, and a bright flickering core shows where a flame is burning.
- **Oil:** shows its temperature.
- **Coolant:** turns white when it boils.
- **Flow:** dashes move along the oil and coolant pipes with the flow. Coolant dashes are absent with no
  radiator flow, even if the coolant lever is open.

The exterior headers, ejector stubs and expansion chamber also follow the layout routes.

The crankshaft turns right-handed about +x, the same way as the propeller. A cylinder's crank pin is on its axis at
top dead centre and then swings toward −y. Partner cylinders share each throw:
- **V12:** bank A is on +y;
- **V8:** the rods of each pair are staggered ±15 mm along the crank.

### Electric system

Every engine with a layout has a 12 V or 24 V DC system ([electrical_system.hpp](src/electrical_system.hpp)): a battery,
a ground power socket, an engine-driven generator (V8 and V12), the inertia starter's winding motor, the
instruments and a bus bar. Each device has explicit supply and return terminals joined by routed copper wires.
The [nodal solver](src/circuit_network.hpp) conserves current at each joint and uses each wire's resistance from
its length and gauge. Opening either conductor stops current through that load; a floating or open-ended wire
can have voltage without carrying current. Sources and loads have finite internal resistance:
- the battery's open-circuit voltage falls with its charge behind an internal resistance that grows as it empties;
- the generator's EMF grows with its speed up to the regulated 28.5 V, it is current-limited, and a reverse-current
  cut-out connects it only once it out-pulls the bus. The power it delivers loads the crankshaft;
- the starter's winding motor draws less as the flywheel's back EMF grows, so a flat battery winds slowly.

The ELECTRIC dialog switches the battery master, the ground power cart and the generator field. It shows the bus
voltage, the battery's charge and current, the generator's speed, current and state (ONLINE, CUT-OUT, LIMIT),
and every device's voltage and current. In X-ray mode the wires are coloured by voltage, glow with their current
density, and dashes move along them in the direction of the current.

The **INSTRUMENTS** switch supplies the electrical gauges: power, fuel flow, air/fuel ratio and blower RPM.
Without that supply, their readouts show zero and their needles return to the bottom of the scale. The
tachometer, pressure and temperature gauges, warning lamps and diagnostic plots remain available.

The simulator starts cold and dark, including after a reset or engine change. The battery, ground power,
generator field, electrical loads and ignition magnetos start off. To use the inertia starter, enable the
battery or ground power and the starter motor in **ELECTRIC**, then turn on the magnetos before engaging the
wound flywheel. The hangar lamp remains on its separate cart-side supply.

### Liquid fuel supply

The nearby floor tank is the carburettor's simulated fuel reserve. Its flexible hose follows the movement of
the engine. X-ray shows the tank level, the liquid fuel lines in green, and brighter green dashes moving toward
the carburettor as the pumps refill its float bowl. The crank-driven pump works without electrical power;
the V8 and V12 can also draw through the parallel **FUEL BOOST** branch when its electric pump is switched on
and powered. This is a vented tank-to-bowl feed, not a recirculating loop. The pumps supply pressure across
the feed resistance and static lift; check valves prevent reverse flow through either pump. The float needle
stops delivery when the bowl is full. Dash movement follows volume actually transferred, not commanded pump speed.
The float bowl can still meter its stored fuel with the pumps stopped. Downstream of the carburettor, the
intake pipes show the resulting air-fuel mixture as before.

### The hangar

The 3D view stands the engine in an interwar seaplane hangar on a quay ([hangar.hpp](src/hangar.hpp)). It is a
riveted iron hall, 42 m long, 30 m wide and 13 m to the crown of its arched roof, big enough for a whole aeroplane.
It has bowstring trusses, purlins, skylights and a crane runway, and corrugated iron walls. Both ends are open,
with the doors slid back, so the slipstream leaves the hall freely. Outside are the quay, the slipway, the sea and
hills. Inside are a ground power cart, an instrument desk, a workbench and tool board, a toolbox with spanners,
oil drums, crates, a ladder and a spare propeller. Inside the hall the camera stays between the walls and under
the roof. **F** cycles the camera's focus between the engine, the engineer and the flow obstacle, skipping any that
is hidden; if the focused one is hidden, the camera moves on to the next.

**Lighting.** The scene keeps its toon look, with stepped light bands. It is lit by the daylight through the open
ends and skylights, dimmer under the roof, and by two kinds of point light:
- **The hanging lamp** is a warm bulb under an enamel shade, on a cable from the roof. It casts shadows (a
  2048x2048 shadow map rendered from the bulb each frame). The lamp is a rigid pendulum loaded by blade elements:
  six cable segments (cross-flow drag), eight conical shade panels (normal force, with a weaker leeward side) and
  the bulb each sample the CFD's air at their own position, so a strong slipstream sets it swinging, and its
  light and shadows swing with it.
- **The exhaust flames**, up to eight at a time, light the engine and the floor around them. They are blue at the
  core and pink at the edge, and so is their light.

**The lamp is on the ground power loop.** The cart is modelled as an EMF behind its internal resistance, with the
200 W lamp in parallel with the engine's ground power socket. Whatever the engine draws through the socket
(pumps, the starter's winding motor, charging the battery) drops the cart's voltage, and the lamp's light follows
the voltage to the power 3.4, like a tungsten filament, smoothed by the filament's thermal lag. The lamp dims while
the starter winds. With the generator online and the cart still plugged in, the generator's regulator switching
and the changing loads move the bus voltage, and the lamp flickers.

**Hall airflow.** Besides the fine CFD box around the stand, the whole hall has its own coarse CFD (about
0.85 m cells), with the side walls, the arched roof and the gables as solid obstacles and both ends open. It
reads the same propeller disc loads as the fine solver, so the propeller pumps air through the hall like a ducted
fan. The lamp and cables sample the fine field near the stand, blended into the hall field further out.

**Wall plates.** Each wall plate hangs from its top edge and is held at the bottom by a nail. Its load comes from
six blade elements (2 across, 3 down): each takes the hall CFD's pressure difference across the plate (outside
minus inside) plus drag from the air moving through the opening. Once the moment beats the nail, the plate works
loose, swings against a light damping, rattles on the girt, and opens visible gaps to the sky. Each sheet responds
to gusts with its own short lag, and some nails hold more firmly than others. The hall is calm up to about 10 kN
of static thrust; only near full power
(about 14 kN on the V12) does the slipstream get turbulent enough to work plates loose.

**Cables.** Three cables hang from the engine to the floor: the ground power lead from its socket to the cart,
and the instrument and generator leads to the instrument desk. They lie along the floor with friction. Each is a rope of 44 nodes that falls,
keeps its length and is blown by the CFD's air (cross-flow drag only). Neighbour velocity smoothing, damping and a
speed limit keep them from jumping. Its engine end follows the block, so when the block rocks and
shakes on its mounts it drags the cables along. The twisted strands show the cable rolling.

### Oil and coolant circuits

The oil and coolant systems are plumbing, not just numbers ([fluid_circuit.hpp](src/fluid_circuit.hpp)). Each end
of an oil or coolant pipe must land in one of its circuit's vessels (pump, tank, cooler, radiator, header tank)
or join another pipe of the same circuit. Only oil pipes may terminate at a journal bearing or in the shell.
Coolant jackets and the radiator bypass are explicit routes, visible in X-ray. An unconnected end is a leak,
and `setLayout` refuses a layout with leaks or
with a pump that is not on a closed loop through the engine. A radiator or oil cooler that is not on a closed
loop, because it is a dead end or not piped at all, carries no flow: the coolant system counts only the radiator
face area on the loop, and a bypassed oil cooler rejects no heat.

The [hydraulic solver](src/hydraulic_network.hpp) splits pipes at their tees and solves conservation of volume
at each joint and pressure balance around each loop. Bore, length and viscosity set line resistance, with
turbulent losses linearized at a reference flow. Mechanical and electric pump delivery contribute pressure
head, limited by pump capacity and the oil relief setting. The radiator valves start shut, so hand cranking
circulates coolant through the jackets and bypass only until the operator opens them. The solved radiator flow determines heat rejection,
and solved gallery flow supplies the oil film and cooling model. X-ray dashes follow the signed flow of
each individual pipe section. Oil, coolant, and fuel flow rings remain visible in X-ray and hold their position
when flow stops, including in unpowered passive loops and dead ends. Pipe elbows share their parent pipe's
material, including heat tint and faint X-ray transparency for the exhaust. The layout editor
shows endpoint pressures and signed flow for a selected oil or coolant pipe.

The **COOLANT** lever beside **MIXTURE** sets the radiator valves on the V8 and V12. Opening it also closes
the bypass progressively. Temperature never moves the valves. The coolant gauge shows total radiator flow
in L/min and marks **BOIL** when the coolant reaches its modeled boiling point (390 K on the V8, 400 K on
the V12). X-ray shows the moving valve plates and each core's solved flow. Above the boiling point, vapor
blanketing progressively reduces jacket heat transfer. Hot oil loses film strength, and thermal expansion
can push the pistons into liner contact, raising friction sharply. This can pull RPM down without a scripted
temperature-triggered power cut.

Pipe elbows within a route follow its centerline. Separate joined routes get rounded fittings from the
hydraulic junctions, the fuel feed tees, or contacting gas routes that share a volume or a gas connection.

### Mass from the layout and the procedural shell

`setLayout` also weighs the engine ([layout_mass.hpp](src/layout_mass.hpp)). The shell is voxelised as one
casting of the layout's casting density. Shafts, gears, the reduction gear, the starter flywheel, vessels,
electric devices, pipes with their oil or coolant, wires and cylinder liners are added with their own densities.
The pistons are left out, since the slider-crank physics carries them. The result (mass, centre of mass and
moments of inertia about the block's axes) replaces the factory's `EngineBlockParameters`, so moving a heavy part
or changing the casting changes how the block rocks on its mounts. Each factory's casting density is calibrated
so that the derived dry mass matches the engine (V12 about 650 kg, V8 about 175 kg, two-stroke about 4 kg).

Before weighing, `layout_design::encloseInterior` ([layout_design.hpp](src/layout_design.hpp)) checks that the
shell encloses every moving part at every crank angle: the pistons' sweep, the crank throws, the camshafts,
bearings and gears. Wherever something sticks out, it adds a casting round it (a box over the bore, a drum round
a gear, a tube round a shaft). The radiators, exhausts, the oil tank and cooler, the electric devices and the
outside pipes are not enclosed. The factory layouts need no additions; a moved camshaft makes the shell grow
round it, in the 3D view, the CFD and the mass alike.

### Engine editor

The EDITOR button in the header opens the engine editor. While it is open, the 3D view is permanently in X-ray
mode, and clicking a part in the view (a click without dragging) selects it; it pulses yellow, and clicking empty
space selects the engine block. Every cylinder carries its own unique number (as stamped on the block, set by the
factory with `setCylinderNumbers`), shown in the editor's title. The dialog shows the selected part's live state
and what can be changed about it:
- **cylinder:** bore and stroke, bank, and the chamber's contents (air, fuel charge, exhaust or burning);
- **pipe:** bore and length, pressure and contents of its gas volume, and whether an oil or coolant pipe's
  circuit is sound and the part is on its loop;
- **shaft, bearing, timing gear, reduction gear, starter flywheel:** dimensions, speed ratios, flywheel speed;
- **vessel and electric device:** size, live voltage, radiator face area in the CFD, oil cooler connection;
- **wire:** length, resistance, current and voltage drop;
- **engine block:** mass, centre of mass, moments of inertia, the circuits' status and the number of changes.

Its steppers make reasonable changes only:
- vessels and electric devices move fore/aft, left/right and up/down (only near the engine), and turn in quarter
  turns (radiators stay square to the slipstream); vessels can be resized. The pipe and wire ends attached to them
  move with them. A generator moves but does not turn (it stays aligned with its drive); its accessory shaft and
  drive pad follow it, and the pad must stay on the castings;
- a main bearing slides fore/aft along its shaft in 2 mm steps, with its oil feeds; it must stay on the crankshaft
  or propeller shaft and clear of the throws, rods, pistons and its neighbours;
- the timing train slides fore/aft as one (gears, cases and camshaft tails), as far as the rear main bearing and
  the crankshaft's tail allow; the factories place it just behind the rear main bearing;
- the reduction gear slides along the crank axis, the crankshaft and propeller shaft still meeting it;
- the starter flywheel moves fore/aft, left/right and up/down and swings round the crank axis in 15° steps; its drum
  and drive casing are rebuilt round it and the winding motor and its cable follow it;
- the crankshaft, camshafts, propeller shaft, accessory shaft and winding motor are fixed by what drives them, and
  the dialog's PLACEMENT line says so;
- an oil or coolant pipe's bore and a wire's gauge can be changed (a gas pipe's bore belongs to its gas volume);
- the block's casting density can be changed;
- with a cylinder or nothing selected, the design steppers change the bore, stroke, rod/stroke ratio, bank angle
  (vee engines), compression ratio and piston mass. These rebuild the engine from its factory with the new
  design, and replay the layout changes on top.

A layout change stops the simulation, applies it with `setLayout` (which validates the plumbing, re-encloses the
shell and re-weighs the block), rebuilds the CFD body and restarts. A change that would break the plumbing or
leave a part out of reach is refused, and the reason is shown in the status line. RESET DESIGN returns to the
factory engine.

The header's CAMERA, SMOKE, AVATAR and OBSTACLE buttons each open a floating dialog over the dashboard. Drag a
dialog by its title bar and close it with its X (or the button again). Drag the sliders, or turn the mouse wheel
over them; click the toggle switches, buttons and arrows. Several dialogs can be open at once; the one clicked last
is on top.

The propeller wash comes from a coarse CFD grid around the stand. Its boundaries are open to still ambient air:
air that leaves the box is gone, and air entering it is fresh and at rest. (A periodic boundary would feed the
wash back in at the front, so the airflow, and with it the propeller's load, could not settle, and the engine
kept speeding up.) The box reaches one propeller radius behind the stand, 2.5 radii in front of the hub and
2.6 radii to the sides and up, so that the waves the open boundaries reflect do not break up the smooth stream
around the engine. It holds up to 300,000 cells. The solver splits each pass into z-slices and runs them on
the standard parallel algorithms' thread pool. At most 4 fewer tasks than hardware threads run at once, which
leaves cores for the engine, the audio, the dashboard and the 3D view; the solver is memory-bound, so 8 of 12
threads are within about 5 % of all 12. Dust specks spawn at random, evenly throughout the open air of the whole CFD box (about one
per two cubic metres, 12–80 at a time). The CFD flow carries them. Each mote fades in over 3 s, lives about
15 s and fades out over 4 s before it is removed; a mote that leaves the box fades out early.

As in a smoke tunnel, a vertical rake of 15 nozzles stands in front of the propeller. The nozzles release smoke
puffs a fraction of a CFD cell apart, and the CFD flow carries them through the propeller and past the engine as
streaklines. Where the air stretches a line, new puffs are filled in between neighbours, so turbulent stretches
stay connected. Long spans and tight turns in the rake and exhaust trails are drawn with bounded cubic splines
through the simulated points, using up to seven extra samples per span without adding CFD particles. Adjacent
spans share a tangent through a turn, and the tube narrows locally where it would otherwise fold into a tight coil.
A puff that runs into an obstacle or leaves the box still breaks its line there. Each unbroken line is
drawn as one seamless tube, thinner where the air is fast. The lines thicken and fade out over 3 s in still air,
and sooner the faster the air carries them: twice as fast at 6 m/s, so the slipstream's smoke fades in well under a second.

The SMOKE dialog configures the rake:
- **SMOKE LINES** switches the smoke on or off (also **L** in the 3D view);
- **POSITION** moves the upright rake continuously across the stand, up to 2.5 propeller radii to either side,
  just inside the CFD box, where the propeller's pull is weak: from beside the engineer (left in the default
  view), past the propeller hub, to the obstacle's side;
- **ROTATE 90 DEG** turns the rake between upright and level. Level, it lies across the stand between two posts
  and the slider (now **HEIGHT**) moves it from near the deck up to the top of the propeller disc and above;
- **DIFFUSION** makes the smoke less defined where it leaves the nozzles: up to 2.6 times thicker, fainter, and
  fading out up to five times sooner;
- **NOZZLE GAP** spaces the nozzles 25–250 % of their normal pitch, for tighter or more spread out trails.

Behind the engine, on the side away from the engineer, a flow obstacle stands on a post. By default it is a
cutaway wing section: a NACA 4415 profile at 0.1 rad incidence, with red cut faces and its spars showing. Its
leading edge is 0.75 m behind the back of the V8, 1.0 m behind the V12 and 0.25 m behind the two-stroke. The
obstacle is a real obstacle in the CFD grid, so the smoke flows over, under and round it. The OBSTACLE dialog
configures it:
- **IN FLOW** takes it out of the flow and the scene, or puts it back (also **W** in the 3D view);
- **TYPE** cycles through a cambered wing (NACA 4415), a symmetric wing (NACA 0012), a flat plate, a cylinder, a
  sphere and a cube;
- **FORE / AFT**, **LEFT / RIGHT** and **UP / DOWN** move it anywhere in the CFD box, at least half a chord from
  its faces;
- **YAW**, **PITCH** and **ROLL** turn it about its centre: yaw about the vertical, pitch raising its front (a
  wing's angle of attack, on top of its incidence) and roll about the flow direction;
- **RESET POSE** puts it back in its default place and attitude.

Changes are voxelised into the CFD grid on the solver's next step: the old cells turn back to air and the new
ones solid, without restarting the flow.

An engineer stands on the deck behind the engine. For the V12 she stands behind the propeller in its big
slipstream, a little off the crankshaft axis. She is pixiv's VRM 1.0 sample avatar
(`VRM1_Constraint_Twist_Sample`, © pixiv Inc., [VRM Public License 1.0](https://vrm.dev/licenses/1.0/)),
downloaded at configure time to `build/assets/engineer_girl.vrm` and checked by SHA-256. If the file cannot be
downloaded or loaded, the view falls back to a simple procedural figure. The GLB/VRM loader drives the humanoid
skeleton on the CPU: an animator blends a procedural idle (breathing, weight shifts, glances, blinks) with a wind brace
whose strength follows the CFD airflow at her position. The AVATAR dialog moves her: **ENGINEER** takes her off
the stand (out of the scene and the CFD flow) or puts her back, **AVATAR** cycles the models (see below), **FORE /
AFT** and **LEFT / RIGHT** walk her anywhere on the deck behind the propeller disc, **HEADING** turns
her, and **DEFAULT SPOT** puts her back. Her body moves through the CFD grid with her. From about 5 m/s she leans into the wash. Only in a gale
(13–21 m/s) does she raise her right hand to hold her hair. Her left hand then rests on the front of her skirt,
palm toward her lap, holding it down. VRM spring bones are pushed by the same wind. The avatar's own tags tell what they
carry: the spring and bone names (`Hair`, `TopsUpperLeg`, `J_Sec_*`, Japanese names too) and the materials skinned to
them (VRoid's `_CLOTH` / `_HAIR` suffixes). The bundled avatar has no skirt of her own: her clothes are a shirt
(`Tops_01_CLOTH`, with hem and sleeve springs), shorts (`Bottoms_01_CLOTH`) and shoes. An avatar you load that does
have one (VRoid's `Skirt` spring on `J_Sec_*_Skirt*` bones, or a `スカート` tag) has it found and blown the same way.
Hair takes plain drag. Each cloth segment (skirt, shirt hem, sleeves) is a
blade-element-style panel of the garment's own mesh: a flat plate (CN rising like 2π·sin α until it stalls, plus
skin friction), blended with bluff-body drag for closed sleeves. Its swing settles where the air load balances the
seams holding it and never exceeds 0.45 rad, so the clothes ruffle gently. Garments without spring bones (her
shorts, the shirt body) flutter as well: each welded vertex is loaded the same way and moves along the load by at
most its clearance from the body (at most 2 cm). No clothes clip into her: her own skin mesh is the collider. Each
frame its triangles are skinned to the current pose and binned in a hash grid. Every welded cloth point lying under
the skin, or within 2 mm of it, is pushed out along the skin's smooth normal to that 2 mm margin, in two passes for
creases such as between the thighs or under the arms. This also lifts out the few spots where the avatar's own
garments are tucked into the skin, such as her collar rim. The optional CFD cloth skirt is sewn to her animated hips and collides
with capsules on her legs and hands. Linear-blend skinning and morph targets
run each frame. She is drawn with an MToon-style textured toon shader and an inverted-hull outline. Press **F**
in the 3D view to move the orbit between the engine and the engineer.

You can replace the engineer with any VRM avatar, either VRM 1.0 or VRM 0.x (`.vrm`, binary glTF with a
humanoid skeleton). Configuring also downloads more freely licensed avatars to `build/assets/avatars` (checked by
SHA-256; add more in the `engine_avatar_downloads` list in `CMakeLists.txt`):
- **Seed-san** (© VirtualCast, Inc., [VRM Public License 1.0](https://vrm.dev/licenses/1.0/), credit required),
  the VRM 1.0 specification sample;
- **AvatarSample_A** (hoodie T-shirt and shorts) and **AvatarSample_C** (long coat and trousers), VRoid Studio's
  VRM 0.x sample models (© pixiv Inc., free to use, alter and redistribute under
  [pixiv's conditions of use](https://vroid.pixiv.help/hc/en-us/articles/4402394424089)), fetched from the
  [madjin/vrm-samples](https://github.com/madjin/vrm-samples) mirror pinned to one commit.

To add your own:
- put `.vrm` files into the `avatars` folder next to the executable (created on first start, e.g.
  `build/Release/avatars`; an `avatars` folder in the working directory is scanned too), then click the
  arrows of AVATAR in the AVATAR dialog or press **A** / **Shift+A** to cycle through them, the bundled engineer, the downloaded avatars and any
  command-line avatar;
- start with `CombustionEngineModel --avatar path/to/model.vrm`, or just `CombustionEngineModel model.vrm`
  (`--engine v8|v12|two-stroke` picks the engine to start with);
- or drop a `.vrm` file onto the 3D view window to swap her while the simulation runs.

The AVATAR dialog shows the model's VRM title, or its file name when the title cannot be shown.
A VRM 0.x model is turned to face the engine like a 1.0 model. Its blend shapes, MToon properties and spring
bones are translated to their 1.0 equivalents. The idle, the wind brace and the skirt scale with her hip height,
so taller or smaller avatars fit too. If a model cannot be loaded, the error is printed and the current avatar
stays. The extra CFD cloth skirt is off by default, since avatars bring their own clothes. Press **K**
to put it on or take it off, or start with `--cloth-skirt` / `--no-cloth-skirt`. Check the licence of any
model you choose (VRoid Hub and similar sites list each model's terms).

| Key | Action |
| --- | --- |
| F (3D view) | Orbit the engine / the engineer |
| K (3D view) | Cloth skirt on / off |
| W (3D view) | Flow obstacle in / out of the airflow |
| L (3D view) | Smoke lines on / off |
| E / Shift+E | Next / previous engine (V8, V12, two-stroke) |
| A / Shift+A | Next / previous avatar from the `avatars` folder |
| Up / Down | Open / close the throttle (hold Shift for fine steps) |
| Page Up / Page Down | Full throttle / idle |
| Right / Left | Richer / leaner mixture (hold Shift for fine steps) |
| + / - | Louder / quieter |
| V | Mute / unmute (raising the volume also unmutes) |
| G / Shift+G | Propeller gear ratio up / down by 0.05 |
| ] / [ (hold) | Propeller pitch coarser / finer (V8 and V12; hold Shift for slow) |
| B / Shift+B | Audio buffer longer / shorter (less stutter vs. less lag) |
| K / Shift+K | Highest audio sample rate up / down (lowered automatically while the sound would stutter) |
| T | Propeller tip vortex sound on / off |
| W | Propwash sound on / off |
| S (hold) | Inertia starter switch down: wind the flywheel (cranks an electric starter) |
| D (hold) | Inertia starter switch up: mesh the jaw and crank (cranks an electric starter) |
| M | Toggle all magnetos |
| 1-9 | Toggle a single magneto |
| C | Engage / disengage the clutch |
| P or Space | Pause / resume the simulation |
| R | Reset the engine |
| Esc | Quit |

CMake uses an installed raylib 5.5 if `find_package` finds one and otherwise downloads it at configure time.
On Linux, raylib needs the X11 and OpenGL development packages, e.g. `sudo apt install libx11-dev libxrandr-dev
libxinerama-dev libxcursor-dev libxi-dev libgl1-mesa-dev` (or `libX11-devel libXrandr-devel libXinerama-devel
libXcursor-devel libXi-devel mesa-libGL-devel`). With the Vulkan view enabled, install the Vulkan SDK
(including `glslc`) and use a Vulkan-capable driver. The view uses the bundled GLFW with raylib, or requires
a GLFW 3.3+ CMake package if using an installed raylib without a GLFW target. To build just the original
dashboard and simulation, configure with `-DENGINE_VULKAN_VIEW=OFF`.

## Build and tests

With a C++23 compiler and CMake 3.20 or newer:

```powershell
cmake -S . -B build -G "MinGW Makefiles"
cmake --build build
ctest --test-dir build --output-on-failure
```

Choose another CMake generator for a different compiler. The focused tests cover
mass/enthalpy conservation, phase change and pressure response, heat exchange,
explicit oxygen limits, spark persistence, octane-dependent autoignition,
timestep subdivision, float integration, ideal-gas and combustion pressures,
adiabatic work, pressure-driven/choked gas flow, conservation and equilibrium
limits, exchange/evolution separation, engine/pipe integration, and invalid input.

