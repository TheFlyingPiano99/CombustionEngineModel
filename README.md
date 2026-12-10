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
mixture.volume_m3 = 0.0005;
// Seconds, ambient kelvin, final volume in m3, spark event.
double work_J = mixture.evolveInVolume(0.001, 298.15, mixture.volume_m3, true);
double pressure_kPa = mixture.getPressure_kPa();
// Pressure force on a 0.005 m2 surface against atmospheric pressure.
double force_N = (pressure_kPa - 101.325) * 1000 * 0.005;
```

The optional fourth argument requests spark ignition during this timestep.
`flameIgnited` persists across calls while gaseous fuel and oxygen remain.
`autoignitionIntegral` stores the unburned parcel's induction history; reset both
when replacing the parcel with a fresh charge. Zero timesteps do not latch sparks.
Burning consumes vapor and gas proportionally, never liquid directly.
Set the octane rating before initializing/evolving a charge; changing it on an
existing parcel changes its surrogate properties, not just its ignition delay.

### Pressure, volume and future mechanics

The pressure-capable API is `evolveInVolume(dt, ambientKelvin, finalVolume_m3,
spark = false, heatTransferRate_per_s = 10)`. Set `mass_kg` and `volume_m3` before
using it. Positive mass requires normalized nonempty composition; zero mass
requires all fractions zero. Volume must always be finite and positive, including
for an empty parcel (vacuum). Defaults are zero mass and 0.001 m3.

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
[gas_connection.hpp](src/gas_connection.hpp). Bind a connection to one component's
`FuelComposition`, configuring its opening area in m2 and discharge coefficient
(default 0.7). `connection.exchangeGas(deltaTime, otherVolume)` takes **time in
seconds**, not a mass or flow rate. Both volumes must be valid finite parcels;
an empty volume is a valid vacuum. The connection is non-owning: its bound
volume must outlive it.

```cpp
#include "gas_connection.hpp"

FuelComposition<double> first;
first.inertGasFraction = 1;
first.mass_kg = 0.001;
FuelComposition<double> second; // Initially empty, 0.001 m3.
GasConnection<double> connection(first, 0.00001, 0.7);
double dt = 0.0001;
double massIntoFirst_kg = connection.exchangeGas(dt, second);

// After processing every connection, evolve each component separately.
first.evolveInVolume(dt, 298.15, first.volume_m3);
second.evolveInVolume(dt, 298.15, second.volume_m3);
```

The higher-pressure volume supplies its well-mixed **gas** to the lower-pressure
volume, updating both masses, compositions and internal energies. Liquid remains
in its original component. As in the lumped thermodynamic model, an active
pressure-driven connection first mixes each parcel's component temperatures
internally at conserved energy. Flow direction is evaluated after that internal
mixing, which can change pressure when the initial phase temperatures differ.
The return value is exchanged mass in kg, **positive
into the connection's bound volume**. The transfer operation does not store a
flow-rate diagnostic on either volume; callers can derive the average rate from
the returned mass and timestep.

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

`ExhaustPipe<T>(initialComposition, wallKelvin = 298.15)` uses the volume-based API
and exposes the actual gas temperature/pressure, rather than a separate stale
pressure field. `evolveInVolume(dt, spark = false)` only advances its fixed-volume
thermodynamics. `connectGas(area_m2, Cd = 0.7)` returns a connection bound to the
pipe's contents; exchange with `otherPipe.getGasVolume()`. The old combined
flow-and-thermodynamics pipe step is removed.

`CombustionEngine<T>(initialComposition, wallKelvin = 298.15)` initializes its four
existing pipes with copies of that parcel. Register actual connections with
`connectExhaustPipes(firstIndex, secondIndex, area_m2, Cd = 0.7)`. There are **no
implicit connections**. Then run the two engine-wide phases:

```cpp
engine.exchangeGas(dt);
engine.evolveThermodynamics(dt, /*spark=*/false);
```

`evolveState(dt, spark = false)` is a convenience wrapper that runs these phases
in that order: all configured exchanges, then every component's thermodynamics.
Each phase commits atomically. Each registered link stores its signed average
mass flow rate, exposed by `getPipeConnectionFlowRate(index)`: positive means
flow from the link's first pipe toward its second. `getExhaustFlowRate(index)`
returns a component's **net** average inflow across its links, including zero
for unconnected components. `getExhaustPipe(index)` allows direct access when
assembling a different component network.

Links are advanced sequentially in registration order using updated parcel states;
this is an operator-split lumped network, not a simultaneous flow solver. Use
small common timesteps for a coupled network; finite openings need not equalize
all component pressures in one step. Default pipes contain vacuum. No piston,
valve-motion, or crankshaft dynamics have been added. The executable demonstrates
fixed-volume ignition and reports the resulting pressure increase.

### Legacy prescribed-pressure API

`evolveThermodynamics(dt, ambientKelvin, absolutePressure_kPa, spark = false)`
remains available with its original prescribed-pressure, specific-enthalpy
behavior and does not require parcel mass. It does **not** evolve volume or maintain
the parcel's mass/volume equation of state at that prescribed pressure.
Use `evolveInVolume` and `getPressure_kPa()` for combustion-generated pressure and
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

