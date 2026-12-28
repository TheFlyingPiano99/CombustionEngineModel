# Design

## Context

See [proposal](proposal.md) for motivation. The [drawing model](../../../../src/editor/engine_document.hpp) separates the cold assembly from its historical reference. A passage currently has endpoints, area and discharge coefficient, not a physical duct profile. [Gas connections](../../../../src/gas/gas_connection.hpp) exchange gas between lumped volumes; [fuel evolution](../../../../src/gas/fuel_composition.hpp) uses a 2 ms petrol burn time constant. [Cylinders](../../../../src/mechanics/cylinder.hpp) already exchange piston displacement and pressure forces with the crank mechanism.

There are two timing paths. The [stand](../../../../src/app/main.cpp) changes the engine worker period with audio sampling; the [car](../../../../src/car/car.inl) runs 16 engine steps per 2 ms chassis step. The [worker](../../../../src/engine/combustion_engine.hpp) can stretch steps and discard backlog. These policies cannot define the accuracy of predictive physics. The [fleet](../../../../src/render/truck_fleet.inl) already distinguishes controlled, coasting and parked vehicles. Civilian traffic has a separate inexpensive model.

## Goals / Non-Goals

**Goals:** Use one resolved engine and one full solver for design, strict assessment, deterministic tests and live operation. Preserve the existing mechanical and system connections where possible. Make discretization error, uncertain inputs and resource limits distinguishable in a failed prediction.

**Non-Goals:** No in-cylinder 3D CFD, detailed chemical reaction network, new aircraft or aerodynamic flight model, new damage system, full combustion for civilian traffic, or guarantee that estimated historical drawings reproduce factory ratings. A flight-load rig exercises the coupling contract without implying a playable aircraft already exists.

## Decisions

### 1. Compile physical inputs once, independently of reference data

Follow the [definition contract](specs/engine-definition/spec.md). Keep editable values and source metadata separate from immutable runtime geometry and mutable state. Resolve to SI at assembly; distinguish an omitted input from an explicit zero. Store component identity, units, origin, source or method, dependency IDs and explicit overrides. A user-entered observation can carry evidence; a manual override alone is not evidence. Recompute dependencies after edits, validate cross-field constraints and show the chain behind each estimate. Strict qualification walks the same graph without replacing any values. A physically impossible design cannot run in either mode.

Extend drawing data with physical duct length, section profile, wall properties, port/valve geometry, plug positions, material and loss inputs. Never infer measured lengths from screen coordinates. For missing data use documented construction-class defaults, retaining their estimated status. Keep display ranges, published ratings and validation records outside the solver. Physical governor settings and externally imposed brake speeds are legitimate controls, not predicted power.

Precompute crank geometry, chamber surface/volume relations, valve profiles and gas-property tables. Use contiguous, preallocated state per engine. This avoids graph traversal and allocation per tick without substituting a cached power curve. A second strict solver would make the two modes incomparable.

### 2. Add wave propagation only where length matters

Apply the [cycle contract](specs/engine-cycle/spec.md) to a network such as:

```text
ambient -> metering/blower -> 0D plenum -> 1D runners -> valves
                                                           |
                                                    0D cylinders
                                                           |
ambient <- 1D tailpipe <- 0D collector <- 1D headers <- valves
```

Arrows show nominal flow, not check valves. Use finite-volume cells for ducts with axial transport; retain lumped reservoirs, short restrictions, timed valves, reeds and piston ports. Replace the corresponding lumped gas inventory when introducing a duct; never count its volume twice. Use a single signed interface transfer for both neighbors, including enthalpy, species and pressure forces. Account for momentum reaction at area changes, junctions and walls. Limit outgoing transfers jointly to available inventory. Treat reverse flow, choking and one-way devices explicitly. A chain of independent orifices lacks axial momentum; a full 3D mesh competes with vehicle airflow.

Bound explicit duct steps by CFL times the minimum of cell length divided by local sound speed plus absolute axial speed, i.e. CFL * min(dx / (a + |u|)). Subcycle around valve, spark and injection events and synchronize transfers at common interval boundaries. Compare candidate 25 and 50 mm meshes to finer references; neither is a fixed product setting. A short restriction must not force every engine onto its timestep.

### Runner inventory and the 3D view

For legacy drawings, use the stored model-space route in metres as a construction estimate for a matching cylinder branch. Never read a dimension from rendered pixels. Match by gas volume and role, group parallel valves feeding the same branch, and leave the larger common trunks in the shared volume. Physical observations and edits take precedence over estimates. The resolved centreline length, section profile and wall thickness drive the 3D scene. Keep both sockets fixed and reject lengths too short to connect them.

For a complete exhaust drawing, integrate the bore at every centreline station as conical segments. The predictive capacity is the sum of unique branches and any separately drawn collector. Open stubs vent independently, with no additional lumped volume. Preserve the original gas density and composition when replacing the old capacity. Use the same profile for the 3D shell, mass and gas mesh. Keep the original XML and its lumped capacity for legacy rollback.

For intake, crankcase and incomplete groups, subdivide the original finite volume at its initial density and composition. Debit each runner once, including its energy, and keep the remainder as the plenum, collector or moving crankcase. Reserve piston travel before assigning transfer volume. Reject contradictory inventories during predictive assembly instead of silently rescaling physical dimensions.

### 3. Balance work, reaction energy and heat in one accounting system

Integrate temperature-dependent species internal energies and invert the mixture relation for temperature. Use the same energy reference for transported enthalpy, latent heat and fuel reaction energy; do not combine explicit heating value with an equivalent formation-energy release. Couple gas work and crank work through the same volume change and pressure history, including underside or crankcase work. Keep indicated work, brake work and propeller absorption separate. Account for inertia changes during acceleration and avoid charging geared or accessory losses twice.

For spark ignition, use burned and unburned 0D zones at common pressure. Estimate flame area from chamber shape, piston position and plug locations; merge overlapping fronts without burning a parcel twice. Use mixture-dependent flame speed and a reduced turbulence/entrainment model driven by intake and piston motion, rather than a fixed burn time. [Blizard and Keck](https://doi.org/10.4271/740191) provide a starting correlation, not universal calibration. Preserve fuel evaporation, residual dilution, oxygen limits, misfire and hot-charge ignition. Track scavenged fresh charge separately from combustion products.

For diesel, use delivery timing, injected mass, evaporation, integrated ignition delay and mixing-limited heat release, not spark rules. Derive metering and compressor shaft demand from actual flow and component characteristics. For each empirical relation document its source, applicable range and behavior outside it. Flag extrapolation. Do not select physics by engine name.

Use bearing loads, sliding speed, ring geometry, clearances and viscosity to compute losses. Route dissipated work into the appropriate thermal nodes. Accumulate fast transfers in joules and update metal, oil, coolant, charge cooler and external heat sinks on slower thermal intervals, feeding temperatures back to gas and lubricant properties. Preserve air-cooled and premix configurations. Averaging power samples without their durations would lose energy under variable stepping.

For premix engines without a sump, give the bearings a finite thermal mass and a separate path to the crankcase. Route journal friction there once, keep piston loss in the cylinder metal, and use the simulated bearing temperature to update lubricant properties. Prefer traceable measurements for the same part and conditions over estimates. Keep documented specifications, simulated quantities and estimated substitutes distinguishable. Make the missing lubricant and heat-transfer inputs editable, validate the work and heat ledger and repeat cold and warm runs before using the results for cycle averaging.

### 4. Set one physical timeline with several integration rates

Follow the [runtime contract](specs/engine-runtime/spec.md). The host supplies timestamped controls, ambient state, cooling flow and shaft or propeller boundary conditions. Each engine has exactly one stepping owner per interval. Schedule independent engines concurrently on a bounded shared worker pool; keep mechanically coupled systems in one synchronization group. Exchange integrated shaft impulses, propeller forces and reaction moments at host boundaries, not just the final torque sample. Use stable ordering for reductions. Avoid an OS thread per cylinder or barriers across unrelated engines at every gas step.

Use the same advance operation for timed replay and live steps. Physics chooses internal steps by stability and event timing; the host retains fractional time. Feed ordered, timestamped pressure and signed outlet flow to the recorder and audio resampler. Adjust buffering, not solver accuracy, when audio is late. Render interpolated snapshots. Expose backlog, missed deadlines and lost time; a protected overload is a failed benchmark, not permission to hide it by slowing the clock.

### 5. Allocate spare capacity to the surrounding world

Reserve capacity for the player, active stand and coupled loads first. Optimize the common single V12 path. The reference player aircraft has up to four independent V12s. Spawned machinery has no such limit. Rank other interactive engines by proximity and measured cost, with separate promotion and demotion thresholds and a dwell period. Changes of control and mechanical coupling override the delay. Do not tie physics selection to mesh visibility or use cylinder count alone as a cost estimate.

Use a cycle-averaged surrogate derived from the same assembly for distant or excess engines, tracking mean work, fuel, heat, inertia and load. Invalidate cached estimates when the design changes. Keep ordinary traffic on its existing path. Only isolated stopped engines may sleep; advance cooling over elapsed time. On demotion retain inventories, angular state, control and event history, fluid temperatures, charge and any existing wear state. On promotion reconstruct gas fields consistent with retained totals and phase, reconcile energy, and resume before the first controlled step. Check impulse across the handoff; do not smooth away a real load change.

#### Retain gas history through changes of fidelity

Record gas distributions against unwrapped crank angle while the full solver runs. Average matching phases across successive two-cycle windows so alternating burns retain their order. Require a repeatable pressure, speed, charge and combustion history before allowing reduction. Keep a transient engine at full detail and charge the extra cost to the scheduler. Invalidate history on changes of controls, boundary conditions or assembly.

Use the phase averages to reduce the cost of the duct interior. Conserve the current species, tracer and total energy of each duct and account for axial impulse. Continue solving the actual boundary fluxes, cylinder chemistry and shaft on the event timeline, including electrical, lubrication and thermal updates. Keep the reconstructed fields current so returning to full detail requires no replay. Never overwrite an inventory with a previous cycle's value. Reject an inadmissible reconstruction and use full integration.

Require zero state change at the instantaneous switch, including shaft angular momentum, fuel and battery charge. Compare the next tick to a full step from that same state. The double precision test allows 10⁻¹⁰ N·m·s of artificial angular impulse, 10⁻¹² kg of inventory error and 10⁻⁷ J of energy error. Check both firing and non-firing revolutions, a change of controls and takeover inside a cycle.

### 6. Measure accuracy and real-time cost together

Use the [validation contract](specs/engine-validation/spec.md). Record the input snapshot, simulation version, event timeline, numerical settings, units, boundaries and measurement windows. Compare balances as absolute residual <= absolute allowance + relative allowance times a declared throughput scale, so zero-net-work cases remain meaningful. Include reaction sources for species and pressure/wall forces for momentum. Compare like-for-like cycles at finer steps and mesh spacing. Fix tolerances from analytic cases, precision, convergence and measurement uncertainty before judging held-out results; never widen them to fit an engine.

Use the [OM 352](../../../../docs/engines/om352.md) brake points at 1,600 and 2,800 rpm as calibration regressions, not blind evidence. Reproduce the [Packard](../../../../docs/engines/packard-v1650-7.md) stand conditions separately from speed-controlled brake measurements. Reserve unused operating points from [NACA cooling tests](https://ntrs.nasa.gov/citations/20090026298) where test installation and conditions can be matched. Report individual fuel, shaft, pressure and thermal errors; unmatched data remain informative but unqualified.

#### Independent Packard bench

Use an offline dynamometer fixture for [NACA RM E7E02, pp. 3–8](https://ntrs.nasa.gov/api/citations/20090026298/downloads/20090026298.pdf#page=4). Keep stock drawings and vehicle cooling unchanged. Set sea-level inlet and exhaust pressure, low blower gear, crank speed, carburetor and oil inlet temperatures, block outlet conditions and independent coolant flow. Regulate boost and charge temperature against manifold readings. Account separately for the engine coolant, oil and aftercooler. External conditioning work stays off the crank. Report any limits of the installed pumps, sensors, fluid properties and exhaust model. Never score a controlled quantity as an independent prediction.

Freeze the solver, fixture and point selection before consulting the observation tables. Keep the two normal-rated coolant flows as a paired test of the same engine at one operating condition. Use the existing 3% fired-cycle numerical screen for pressure, fuel rate and brake work. For a heat rate formed from two energy streams, add their absolute 3% allowances (6% of the reference for two like-scale terms). These are engineering screens only. Report measurement uncertainty separately where available. Require a periodic operating window and agreement with the commanded manifold conditions within 1% in pressure and 1 K in temperature. Keep differences from unmatched, missing or previously used records outside the independent score.

#### Investigate power discrepancies before integration

Preserve the frozen comparison. Treat both normal-rated points as diagnostic data from here on. Measure air and fuel admitted, charge trapped at inlet closure, residuals, burned and unburned fuel, indicated work, friction, pumping and accessories under the recorded settings. Check all twelve cylinders and close the mass, energy and shaft balances. Use isolated tests to distinguish geometric, numerical and physical causes. Correct demonstrated errors without fitting power or heat. Keep unused maximum-cruise measurements separate for a future candidate.

#### Full-detail solver performance

Profile the protected flight load history at the current mesh spacing, precision, control history and timestep. Compare isolated cost and rendered wall time before and after the change. Remove redundant numerical work without weakening any stability limit or substituting averaged states for controlled engines. Check the same cylinder pressures, shaft work, fuel, heat, handoffs, wave and balance tests. Preserve the measured baseline and report remaining misses.

#### Batched full-detail gas exchange

Separate conservative transport from thermodynamic recovery. Batch independent cells across runners at the same physical time. Finish recovery before a pressure or flow consumer can read the field. Preserve the order of fluxes, species sums, wall impulses, event splits and the existing stability bounds. Retain a portable scalar path for unsupported processors and difficult states. Compare complete cell states and replay traces with scalar results before measuring wall time. This work precedes the integrated workload matrix and leaves the live host selection unchanged.

#### Precision experiment

Use the existing float model with the same mesh, controls and 20 µs tick. Compare scalar and eight-lane float against the four-lane double reference. Retain the common high-precision time, work and impulse accounting. Require the float vector path to reproduce scalar float outputs on the reference platform. Report cross-precision drift and timing separately. A short replay cannot qualify a change of precision for live use.

#### Adaptive float operation

Use float for the predictive runtime with the existing high precision clocks, work and heat sums. Allow a protected interactive engine to use its own verified phase history in stable operation. Keep scheduling priority independent of replay eligibility. Use full steps for coupled loads, transients, takeover and periodic resampling. Retain explicit full float and double reference modes. Count actual replay time independently of requested mode and keep strict qualification on full integration.

Maintain instantaneous gas-side heat exchange and accumulate every joule in the wall. Hold the metal temperature used for feedback only while its change is small and for a bounded physical time. Refresh early under rapid heating or cooling. Compare to the same full solver with per-step wall feedback.

#### Variable duct resolution experiment

Compare the stock 25 mm mesh to a coarser mesh selected under sustained budget pressure. Transfer extensive state using the physical volume of each overlap. Preserve the drawing and its fixed reservoirs. Discard samples tied to the old mesh and restore the original resolution on disturbances. Check the existing 2% timing and 10% amplitude limits on a reflected hot pulse, including both switches in flight. Compare held V12 pressure, fuel, work and heat with the same limits used for adaptive replay. Keep the experiment separate from qualification and report the remaining time deficit.

Enable budget scaling by default for interactive predictive shafts. After sustained overload, allow reduction below the acoustic qualification threshold down to two cells in every duct. Report the resulting errors and retain the original accuracy criteria and fixed reference mode for qualification. Restore resolution as processing capacity returns.

#### Variable physics interval

Measure the time to advance each interactive engine through a coupling interval. Increase the tick after 60 ms of sustained overload. On a free propeller, respond to overload once per completed 2 ms exchange for both the mesh and the tick. After a physical input change on a free propeller, integrate a fresh full-resolution exchange. If that complete 2 ms exchange misses its budget, allow the next exchange to reuse the previously measured mesh and tick levels, subject to the current crank limit. Discard pre-change phase history. Refine after 60 ms below 80% of budget. Choose whole multiples of the 20 µs reference step that divide the 2 ms coupling interval. Bound the protected road smoke test and free propeller tick at 200 µs. Live truck driving has its own budget below. Limit predicted crank travel on the free propeller to 3.5° per combined tick. Retain the 80 µs ceiling on the speed-controlled shaft. Keep control events, handoff, reference cranking and explicit qualification on the base grid. Preserve gas subcycling, valve, injection and spark timing, accumulated impulses and all outstanding time. Report the measured error and remaining deadline misses separately from fixed-step qualification.

On a free shaft, shorten a combined step to the first base tick at or past the predicted crank phase sample. Otherwise the changing speed shifts sample angles enough to prevent replay even at a 40 µs ceiling. Do not relax the pressure, inventory or speed checks to accept displaced samples.

On the adaptive float free shaft, retain the two-cell minimum. At that floor use a Courant cap of 0.6 with the effective cell length and a 12% aggregate donor limit. On fresh substeps of at least 20 µs at this floor, estimate concurrent chamber pressure changes from the other links before limiting a forward compressor transfer. Use 85% of the midpoint correction, retaining the summed withdrawal bound and original nozzle rate. Compare outputs with full-resolution integration before drawing accuracy conclusions. Accumulate generator drive time and travel for approximately 1 ms during forward running, with a circuit solve on field changes, at control boundaries and before returning state. Keep starter solves and qualification at the original rate.

In the single-engine flight rig, include inherited lag in budget decisions. Send exhaust observations to a bounded device worker and verify sample counts. Average per-annulus forces over 16 ms for the coarser one-way workshop wake and record the actual grid size, lane count and skipped wake time. Keep the prescribed inflow independent of this display grid.

#### Integrated workloads

Live driving prioritizes frame rate and simulated time over numerical accuracy. The predictive truck uses two finite-volume cells per duct. It can take 400 or 500 µs steps, including while cranking, once the crank is moving forward. Restrict predicted travel to 9° per mechanical tick and split at combustion events and gas stability limits. Exchange integrated loads every 2 ms. Use the 20 µs reference grid for the first exchange after ignition, starter, clutch lock or zero-throttle transitions and around zero or negative crank speed. Keep fixed reference runs separate. Report the resulting differences in speed, fuel use and shaft work.

Interactive driving may skip elapsed wall time to keep controls responsive. A healthy solver may carry up to 50 ms into the next frame before shedding excess demand. Track up to 30 ms of unused solver budget so a single interruption does not immediately reduce the next grant. Limit each request using the measured vehicle cost and count discarded time before advancing the chassis and engine together. Bound ordinary workshop catch-up independently. Retain the protected clocks for qualification. A live trace with skipped time cannot satisfy the real-time protocol.

When the player is driving and the stand playback queue runs low, the mixer may repeat one recent four-stroke exhaust cycle per incoming chunk. Preserve bank alignment, keep the recorder on measured samples, and report repeated audio separately. Disable this behavior during protected tests and reject any nonzero replay in those traces.

The [follow-up design](../../qualify-predictive-engine-rollout/design.md) owns the five-case qualification protocol and remaining live rollout. This change delivers the solver, test rigs, timing diagnostics and experimental live T4. The [protected smoke test](../../../../docs/engines/driving-continuity.md) recorded timing deficits for the truck and stand. Completing this implementation leaves those results unchanged.

## Risks / Trade-offs

- [Hot exhaust or short cells dominate CPU cost] → Benchmark the worst stable interval early; refine only wave-sensitive sections and validate any lumped substitutions.
- [Plausible power hides incorrect losses] → Compare pressure, fuel flow, pumping work and heat rejection independently; quarantine fitted observations.
- [Partial drawings create false precision] → Propagate estimated dependencies, show uncertainty and distinguish qualification of inputs from agreement with measurements.
- [Parallel scheduling or handoffs produce impulses] → Test identical input replays across worker counts and forced transitions, including a stalled engine back-driven in gear.
- [Four engines miss deadlines under world load] → Profile shared contention, optimize data layout and reduce optional background work; report a failed target if protected fidelity cannot be sustained.

## Migration Plan

1. Capture current test, timing and calibration baselines before changing equations. Introduce diagnostics and versioned, optional drawing extensions without rewriting stock originals.
2. Run the new path alongside the legacy path in separate comparisons, starting with a motored cylinder and a single duct. Progress to fired petrol, diesel, scavenged two-stroke and supercharged V12 fixtures. Compare at each stage.
3. Deploy the predictive T4 under the exception below. Retain the original drawings and cold legacy assembly for rollback. Keep the existing defaults for the other hosts pending qualification.

The project owner approved an exception on 2026-12-27 for the live Danube T4 only. Use predictive OM 352 physics by default before numerical and integrated timing qualification. Keep `--legacy-road` for cold rollback, display the installed solver on the driving HUD and reject mixed predictive reports. All qualification criteria and other hosts retain their existing policy.
