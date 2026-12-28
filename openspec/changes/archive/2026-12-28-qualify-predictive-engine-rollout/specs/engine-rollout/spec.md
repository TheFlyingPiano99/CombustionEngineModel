# Predictive engine rollout

## Purpose

Define predictive operation for every player-controlled installation and require separate evidence for integrated performance qualification.

## ADDED Requirements

### Requirement: Protected workload qualification
The runtime SHALL sustain real time separately for driving and towing, the loaded stand, single-V12 flight, four-V12 flight and the crowded airfield without limiting world population. Qualification SHALL use full integration at the mesh and steps fixed for the declared test profile, zero skipped protected time, no protected demotions and no growing backlog. The original reference profile SHALL be tested first.

#### Scenario: Assess each workload
- **WHEN** a reference case runs with surrounding machinery, traffic, airflow, world generation, audio and rendering active
- **THEN** the report records the configuration, actual loads, fidelity history, elapsed and simulated time, skipped time, backlog, missed deadlines, timing distributions and audio underruns for that case
- **AND** each measured window must finish within one host interval of elapsed wall time without a post-run catch-up
- **AND** a missing case, isolated solver result or interactive run cannot establish qualification

#### Scenario: Four engines in a busy scene
- **WHEN** a four-V12 aircraft operates near other running vehicles with world generation, traffic, airflow, rendering and audio active
- **THEN** all four engines advance over the same simulation intervals with independent controls, shaft loads and fuel accounting at the declared fidelity without dropping simulation time

#### Scenario: Accuracy prevents real-time performance
- **WHEN** a reference run misses the performance target and profiling identifies engine computation as a limiting cost
- **THEN** the affected workload MAY use a lower-cost fixed profile and revised numerical accuracy tolerances declared before retesting
- **AND** the report retains the original result, compares errors with the same reference under matching inputs and records the performance gain
- **AND** the revised profile must pass every applicable test and window, including stability, physical balances, timing and continuous audio
- **AND** missing evidence, an unrelated bottleneck or a failed accuracy assertion alone cannot justify a relaxation

### Requirement: Live solver selection
The application SHALL run one predictive drive per active player-controlled engine in normal sessions and scripted benchmarks. It SHALL provide no legacy solver selection or automatic fallback. Reports SHALL identify the active solver and reject unexpected changes.

#### Scenario: Cover every player-controlled installation
- **WHEN** a player selects a complete workshop drawing, any garage vehicle or the canal launch
- **THEN** the engine uses predictive physics through startup, load changes, shutdown and restart
- **AND** this applies to all 14 stock drawings, all four garage models, spawned vehicles and workshop transfers
- **AND** ambient traffic retains its own simulation

#### Scenario: Assemble from components
- **WHEN** a player rebuilds a valid drawing with edited dimensions, components or connections
- **THEN** the predictive cycle uses the assembled geometry and responds to the installed ignition, electrical loads, gearing and shaft load
- **AND** an incomplete drawing remains editable with simulation stopped

#### Scenario: Refit the launch
- **WHEN** a marine engine with independent ignition is fitted to the launch
- **THEN** the predictive drive responds to the recoil starter, submerged propeller load, throttle and ignition cut and produces fresh exhaust samples
- **AND** rejecting a replacement preserves the existing motor and sound stream

#### Scenario: Verify a cold restart
- **WHEN** a player requests a cold restart
- **THEN** a fresh predictive installation starts without inheriting the earlier drive's elapsed time or stale audio

#### Scenario: Qualification is incomplete
- **WHEN** any required evidence is missing or fails its criteria
- **THEN** the report identifies the affected workload as incomplete or failed even if deployment and installation checks succeeded
- **AND** a legacy sample in a predictive trace invalidates the report
