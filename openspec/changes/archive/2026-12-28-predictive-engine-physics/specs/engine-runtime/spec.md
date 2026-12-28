# Engine runtime

## Purpose

Keep the player's engines physically consistent and expose timing deficits while world systems compete for resources.

## ADDED Requirements

### Requirement: Protected engine scheduling
The runtime SHALL prioritize the active stand, all controlled engines and coupled groups over background work. Steady interactive engines MAY reuse verified duct samples. Mechanically coupled groups and qualification runs SHALL use full integration.

#### Scenario: Interactive resolution follows measured cost
- **WHEN** an independent interactive engine repeatedly exceeds its budget
- **THEN** the scheduler enables progressive scaling by default down to two cells per duct
- **AND** resolution recovers with sustained spare capacity or immediately on a physical input change
- **AND** mechanically coupled groups and qualification runs retain their full mesh

#### Scenario: Interactive ticks follow measured cost
- **WHEN** a predictive road or flight engine repeatedly misses its interval budget
- **THEN** the interactive solver increases its physics tick within tested limits and shortens it when capacity returns
- **AND** time-stamped inputs, gas stability limits, combustion events and chassis or propeller exchanges remain on their physical timeline
- **AND** the runtime reports tick changes and remaining deficits while explicit qualification keeps its fixed step

#### Scenario: Replay steady gas exchange
- **WHEN** a float engine has repeatable charge, pressure, combustion and speed at matching crank phases
- **THEN** it may replay duct behaviour while advancing combustion, shaft, fuel and energy on the live timeline
- **AND** it periodically resamples in full and abandons replay on disturbances or loss of agreement
- **AND** reports distinguish time spent replaying from full integration

#### Scenario: Engine shutdown in flight
- **WHEN** the pilot cuts fuel to one of four independently loaded engines
- **THEN** its propeller can back-drive that engine and its reaction is reported separately without cutting fuel to the other three

#### Scenario: Select the live T4 solver
- **WHEN** the driver starts a new session
- **THEN** the T4 uses the experimental predictive OM 352 by default and identifies its solver on the driving HUD
- **AND** an explicit `--legacy-road` launch selects a cold legacy installation

#### Scenario: Predictive truck on its mounts
- **WHEN** a cold predictive OM 352 starts and drives the truck or is back-driven in gear
- **THEN** the truck uses the predictive crank and output shaft, integrated mount impulses and the resulting block pose on its chassis clock
- **AND** the legacy engine does not advance alongside it

#### Scenario: Tow a vehicle in gear
- **WHEN** a player tows an unoccupied vehicle with the engine off and its clutch engaged in gear
- **THEN** the driven engine remains physically coupled at full fidelity and contributes compression, pumping and friction resistance

### Requirement: Adaptive surrounding machinery
The runtime SHALL prioritize nearby interactive engines for available full-fidelity capacity using proximity and measured cost, reduce distant or excess engines to a cycle-averaged model, and retain lightweight civilian traffic. Only inactive, mechanically isolated engines MAY sleep, with passive thermal evolution.

#### Scenario: Competing nearby vehicles
- **WHEN** nearby running aircraft and vehicles exceed spare compute capacity
- **THEN** lower-priority engines continue to consume fuel and exchange load and heat at reduced fidelity before any protected engine is affected
- **AND** ordinary civilian traffic does not start individual combustion simulations

#### Scenario: Sustained overload
- **WHEN** protected work alone misses the real-time budget
- **THEN** diagnostics expose the deadline miss and time deficit rather than silently skipping cycles or lowering protected fidelity

#### Scenario: Interactive time skipping
- **WHEN** normal driving or workshop operation cannot keep up with wall time
- **THEN** the host may discard excess wall time and report it separately from completed simulation and outstanding work
- **AND** the crank, fuel, thermal state and mechanically coupled loads advance only over the simulated intervals
- **AND** protected qualification runs retain their no-skip requirement

#### Scenario: Enter a stationary truck and back-drive the engine
- **WHEN** the driver boards a stopped truck in neutral before using the starter
- **THEN** the unpowered crank may remain stationary while the battery and thermal state evolve
- **AND** a starter or mechanical load resumes shaft integration, including negative crank speed when the wheels drive the engine backward

### Requirement: Continuous fidelity transitions
The runtime SHALL avoid repeated switching at a distance boundary and retain crank phase and speed, controls, fuel, fluid inventories, temperatures, battery charge and existing damage state across transitions. Reconstructed states MUST NOT introduce an artificial shaft impulse or duplicate a firing event.

#### Scenario: Return to a distant vehicle
- **WHEN** the player takes control of a vehicle that has been running at reduced fidelity
- **THEN** full simulation resumes before the first controlled step from its evolved state, not from the cold-start drawing
- **AND** the transition meets the declared shaft impulse and inventory tolerances

#### Scenario: Hover near a boundary
- **WHEN** distance fluctuates within the entry and exit thresholds at steady workload without a change of control or mechanical connection
- **THEN** the engine retains its current fidelity

### Requirement: Physics independent of presentation
The runtime SHALL select full-fidelity integration steps from physical events and numerical stability, independent of audio quality, renderer cadence and thread scheduling. Presentation SHALL consume time-stamped engine outputs.

#### Scenario: Change audio quality or frame rate
- **WHEN** the same timed controls, loads and environmental inputs are replayed with different audio rates, muted sound and different rendering cadences
- **THEN** cycle work, fuel use, crank phase and pressure traces agree at matching simulation times within declared numerical tolerances
