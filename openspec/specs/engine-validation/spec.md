# engine-validation Specification

## Purpose

Distinguish numerical correctness, agreement with independent measurements and real-time feasibility using reproducible evidence.

## Requirements

### Requirement: Reproducible physical balances
A full-fidelity run SHALL report mass, species, momentum and energy balances for declared boundaries and complete cycles, including inventory changes, reactions, external forces, heat and shaft work. It SHALL expose residuals against predeclared absolute and relative tolerances.

#### Scenario: Check an open fired cycle
- **WHEN** a warmed engine is measured over complete cycles at controlled shaft speed
- **THEN** the report accounts for fuel and air, exhaust including unburned fuel, heat rejection, brake work and changes in stored energy
- **AND** it distinguishes internal transfers from external losses and fails the check if any residual exceeds its tolerance

#### Scenario: Detect a missing transfer
- **WHEN** a fixture omits the receiving side of a known transfer larger than the error budget
- **THEN** the affected balance fails and identifies its boundary and interval

### Requirement: Numerical convergence
The validation suite SHALL repeat fixed input histories at refined time and spatial resolution and compare wave timing, pressure, cycle work and fuel use against declared error budgets.

#### Scenario: Unresolved pressure pulse
- **WHEN** a coarse duct mesh meets the performance target but exceeds its wave timing error budget relative to the reference
- **THEN** the resolution fails numerical qualification regardless of its speed

### Requirement: Independent engine comparisons
The system SHALL report predictions and errors against separately stored reference observations under matched conditions. It MUST distinguish calibration, independent validation and noncomparable data, and retain input qualification, source, measurement location, units, uncertainty where known and averaging interval.

#### Scenario: Compare a published brake rating
- **WHEN** only a transient propeller power result is available for a steady brake power observation
- **THEN** the report identifies the measurement mismatch and does not claim a brake power validation pass

#### Scenario: Evaluate held-out observations
- **WHEN** a frozen model is tested at matched operating points not used to select its inputs or correlations
- **THEN** the report shows individual errors for available torque or power, fuel flow, pressure and thermal measurements against limits fixed before comparison
- **AND** marks missing measurements as unavailable and previously fitted points as calibration only

### Requirement: Integrated real-time evidence
The benchmark SHALL record hardware, build, scene, model resolution, engine mix, fidelity history, elapsed wall and simulation time, backlog, skipped time, step costs, frame timing and audio underruns with competing systems enabled. Passing SHALL require sustained real time without skipped protected time or growing backlog.

#### Scenario: Verify normal and maximum workloads
- **WHEN** the reference driving, stand, single-V12 and four-V12 flight workloads run with surrounding machinery, traffic, airflow, world generation, audio and rendering
- **THEN** each workload receives a separate result and fails if a protected engine is downgraded or the real-time criteria are missed
- **AND** an isolated solver benchmark alone cannot qualify an integrated workload
