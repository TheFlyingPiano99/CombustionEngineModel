# Tasks

## 1. Establish the baseline and conservation checks

- [x] 1.1 Add a deterministic replay fixture to the CMake test suite with recorded controls, ambient state, load, precision and timestep; verify repeated legacy single-cylinder, OM 352 and V12 runs agree.
- [x] 1.2 Instrument wall time, simulated time, skipped time, backlog, per-engine costs, frame timing and audio underruns; capture release-build stand and road baselines with competing systems active and verify deliberate stalls are visible.
- [x] 1.3 Add signed, boundary-specific mass, species, momentum and energy accounting; test closed and open control volumes and detect an intentionally omitted receiving transfer.
- [x] 1.4 Extend the motored-cylinder tests to reconcile pressure-volume work, crank work, inertia and heat over complete cycles; demonstrate convergence on refinement and record any legacy imbalance.
- [x] 1.5 Document the replay protocol, balance signs, tolerances, timing criteria and calibration versus held-out data split; verify a second run reproduces the baseline report without loading target ratings into the solver.

## 2. Resolve and qualify physical drawings

- [x] 2.1 Extend the drawing model and XML round trip with optional physical duct, valve, chamber, plug, material and loss inputs plus source metadata; test all stock drawings and reference-only inspection.
- [x] 2.2 Resolve physical inputs to SI with documented defaults, dependency tracking and override precedence; test bore edits, missing values, invalid stroke, indirect estimates and preservation of independent overrides.
- [x] 2.3 Expose sources, editable estimates and strict qualification diagnostics on the desk; test that switching modes preserves predictions and that providing evidence clears only the applicable findings.
- [x] 2.4 Compile geometry and profiles into preallocated per-engine data; compare tabulated piston volumes and valve openings against direct geometry and measure assembly and stepping costs.
- [x] 2.5 Document XML extensions and both workflows with a legacy drawing example; verify save/reload retains provenance and leaves historical data unchanged.

## 3. Establish thermodynamic properties and event timing

- [x] 3.1 Implement temperature-dependent mixture energy, heat capacities, gas constants and temperature recovery; compare against documented property samples and test round trips across the supported range.
- [x] 3.2 Use a consistent energy reference for transported gas, evaporation, combustion and wall transfers; verify adiabatic compression, rigid evaporation and insulated reaction balances in both supported precisions.
- [x] 3.3 Add event-resolved advance to split intervals at valve, spark and injection boundaries; test crank wrap, startup, stalls and refined-step event counts.
- [x] 3.4 Document property sources, extrapolation behavior and numerical limits; record motored and V12 replay costs and residuals against phase 1.

## 4. Couple 1D ducts to 0D volumes

- [x] 4.1 Add conservative duct cells, wall forces and stability-limited subcycling; verify uniform flow, a closed-end reflection and doubled travel time at doubled length.
- [x] 4.2 Connect ducts to reservoirs, branches, valves, reeds and timed ports with common signed transfers; test reverse flow, choking, simultaneous outflows and nonnegative inventories.
- [x] 4.3 Replace corresponding lumped volumes without duplicating charge; test a motored cylinder with runners and a scavenged two-stroke for mass, momentum, energy and fresh-charge loss.
- [x] 4.4 Compare candidate meshes and timesteps to refined references; document wave and pressure errors and hot-exhaust cost, and verify an under-resolved mesh fails qualification even when faster.

## 5. Predict petrol combustion

- [x] 5.1 Add common-pressure burned and unburned zones; check zone volume closure, reactant bounds and energy conservation from first ignition through extinction.
- [x] 5.2 Derive flame travel and entrainment from geometry, plug positions, gas state, dilution and turbulence; test central versus offset ignition and overlapping dual fronts without duplicate heat release.
- [x] 5.3 Couple metering, residual gas and ignition to four-stroke and scavenged cycles; test lean misfire, hot-charge ignition, spark cutoff and escaped fuel against complete-cycle balances.
- [x] 5.4 Document correlation ranges and replay the petrol single and V12 across speed and load; report burn phasing, work, fuel, pressure and timing against refined steps and the CPU baseline.

## 6. Predict diesel combustion

- [x] 6.1 Connect metered delivery to evaporation, ignition delay and mixing-limited reaction; test cold and hot charges, oxygen limits and spark independence.

Run task 8.1 here, before 6.2. Retest the OM 352 from rest with its cold charge and finite wall energy.

- [x] 6.2 Exercise the OM 352 governor, starting and in-gear overrun; verify immediate delivery cutoff, residual burn accounting and continuing shaft resistance.
- [x] 6.3 Document diesel input sources and assumptions; report full-cycle fuel and work balances, timestep sensitivity and CPU cost at the two existing calibration speeds.

## 7. Close the mechanical work balance

- [x] 7.1 Couple pressure work to crank torque, reciprocating inertia, gearing and external loads; verify motored and accelerating cases reconcile indicated, stored, brake and output work.
- [x] 7.2 Replace overlapping lumped losses with load-, geometry-, speed- and viscosity-dependent bearing and ring losses; test coast-down, sign reversal and dissipated heat without double counting.
- [x] 7.3 Reconcile mechanically driven pumps, electrical loads and blower shaft demand with delivered work and heat; test both blower gears and a disconnected propeller.
- [x] 7.4 Document loss correlations and shaft measurement locations; compare timing and work residuals for naturally aspirated and supercharged fixtures.

## 8. Close the thermal feedback loop

- [x] 8.1 Derive gas-to-wall and solid thermal properties from areas, materials and operating state; verify equal and opposite heat transfers and a closed-system equilibrium case.
- [x] 8.2 Accumulate energy into slower oil, coolant, charge-cooler and air-cooling updates; verify reduced radiator airflow retains heat and compare against a refined thermal interval.
- [x] 8.3 Feed thermal state back into charge and friction calculations; verify cold versus warm losses, air-cooled premix operation and finite results with a depleted circuit.
- [x] 8.4 Document energy destinations and remaining estimated conductances; record warm-up histories, thermal residuals and execution cost for the single, diesel and V12.

## 9. Integrate real-time and adaptive multiengine execution

- [x] 9.1 Route stand and vehicle stepping through a single-owner timeline with timestamped inputs and integrated load exchange; verify equivalent boundary histories across host rates and no double stepping on handoff.
- [x] 9.2 Decouple exhaust recording, audio resampling and rendering from physics; replay muted, rate-switched and variable-frame runs and compare pressure, phase, work and fuel at matching simulation times.
- [x] 9.3 Schedule independent engines on bounded workers with synchronization for coupled loads; compare one- and four-V12 results across worker counts and verify independent throttle, shutdown and propeller back-drive in a flight-load rig.
- [x] 9.4 Add assembly-derived cycle-averaged operation and passive cooling; compare mean work, heat and fuel to full runs and verify geometry edits invalidate stale reduced data.
- [x] 9.5 Prioritize protected engines, then nearby engines by proximity and measured cost; test crowded scenes, towing in gear, sleeping vehicles, lightweight traffic, threshold hysteresis and explicit overload reporting.
- [x] 9.6 Implement phase-aware promotion and demotion; force repeated seat changes and verify inventory continuity, battery and thermal state, no duplicate firing and bounded handoff impulse.
- [x] 9.7 Document scheduler policy, diagnostic counters and flight coupling; verify that a rendered rig with changing altitude and inflow records per-engine reactions and identifies itself as a rig.

## 10. Compare predictions and verify engine integration

- [x] 10.1 Produce a comparison report with input qualification, reference source, units, uncertainty, measurement location and operating window; test rejection of propeller-versus-brake comparisons and identification of missing and fitted data.
- [x] 10.2 Freeze the candidate model and replay matched held-out observations; publish individual pressure, fuel, shaft and heat errors against predeclared limits and verify altering reference ratings alone never changes predictions.
- [x] 10.2a Trace the Packard's cylinder filling, mixture, combustion and shaft losses at the two normal-rated bench points. Check the underlying balances, correct any demonstrated implementation errors with regression tests and reserve unused measurements for the next candidate.
- [x] 10.2b Profile the full-detail solver under the flight load history, optimize the measured bottlenecks and repeat the numerical checks and rendered timing test before the integrated matrix.
- [x] 10.2c Redesign full-detail gas exchange to process independent cell states in batches. Verify against the scalar solver across temperature regimes, compositions and boundary transfers, then repeat the isolated and four-engine rendered measurements.
- [x] 10.2d Compare scalar and batched single precision with the double-precision V12 reference. Check pressure, fuel, wall heat, work and shaft response, verify the vector path against scalar float, and repeat the four-engine rendered test without changing the default.
- [x] 10.2e Make float the predictive runtime default. Automatically alternate full integration and verified phase replay, refresh samples periodically and return to full on disturbances. Vary slow wall updates while conserving fast heat exchange. Test switching, drift, timing, cooling and cutoffs against full runs.
- [x] 10.2f Count the stock duct cells and evaluate budget-driven changes of resolution mid-run. Test conservative transfers, wave accuracy, replay handoffs and V12 cost against the fixed mesh before recommending a runtime policy.
- [x] 10.2g Allow interactive budget scaling down to two cells per duct. Test progressive reduction, recovery, replay, the minimum mesh and transient restoration. Measure cost and report numerical errors separately from qualification.
- [x] 10.2h Enable progressive mesh scaling by default for interactive predictive engines. Verify normal commands respond to measured cost and retain full integration for coupled loads and explicit qualification.
- [x] 10.2i Connect a cold predictive OM 352 to the truck chassis for road tests. Integrate mount reactions and block pose from the moving parts, drive the gearbox and wheels, and verify powered driving and unpowered towing in gear without advancing the legacy engine.
- [x] 10.2j Scale interactive predictive physics ticks automatically from measured budget pressure. Preserve timed inputs, coupling boundaries, event and stability limits, and fixed qualification runs. Test recovery and measure the resulting road and flight costs and deviations.
- [x] 10.4 Run stock drawing, startup, boat, vehicle, desk, audio and scene regressions; verify rollback by reloading an original cold drawing and document output changes, unresolved deviations and which workloads actually qualified.

## Follow-up

Tasks 10.3 and 10.5 remain open in [qualify-predictive-engine-rollout](../../qualify-predictive-engine-rollout/tasks.md). Their test history and original IDs moved with them. The [experimental T4](../../../../docs/engines/live-road.md) is the only approved early rollout. Both the truck and the stand missed the [protected timing target](../../../../docs/engines/driving-continuity.md).
