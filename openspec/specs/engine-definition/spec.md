# engine-definition Specification

## Purpose

Let designers run incomplete reconstructions without confusing measured dimensions, engineering estimates and simulation results.

## Requirements

### Requirement: Traceable physical inputs
The desk SHALL expose each resolved physical input's value, unit, origin (measured, documented, derived, estimated or user-defined) and available source or derivation. Derived values MUST retain the uncertainty of their inputs.

#### Scenario: An estimated dimension feeds a calculation
- **WHEN** a runner volume is derived from a documented bore and estimated length
- **THEN** the desk shows the volume as derived and identifies the estimated length in its dependencies

### Requirement: Design mode resolves missing data
Design mode SHALL use geometric derivations or documented engineering defaults for missing inputs where possible, allow every estimate to be overridden and report unresolved or physically invalid inputs before assembly.

#### Scenario: Revise a design
- **WHEN** a designer changes the bore while holding stroke and cylinder count fixed
- **THEN** the desk recalculates displacement and dependent defaults, retains independent overrides and flags any incompatible values

#### Scenario: Reject contradictory geometry
- **WHEN** a designer explicitly supplies a nonpositive stroke
- **THEN** assembly identifies the invalid field rather than silently replacing it with a default

### Requirement: Strict qualification uses the same physics
Strict mode SHALL identify missing, estimated and unsupported required inputs, including indirect dependencies, and prevent an unqualified validation claim while any remain. Mode selection MUST NOT change the physical model or resolved values.

#### Scenario: Inspect a runnable reconstruction
- **WHEN** a designer switches to strict mode with an estimated valve lift
- **THEN** the report names the valve and the estimate, marks the run exploratory and leaves its predictions unchanged for the same physical inputs

#### Scenario: Supply the missing evidence
- **WHEN** all required inputs have valid, traceable support
- **THEN** strict mode marks the inputs eligible for comparison without treating that eligibility as a successful validation

### Requirement: Compatible drawings
The system SHALL load existing version-1 running drawings without requiring new fields, retain inspection of reference-only drawings and preserve overrides, provenance and separate historical references across save and reload.

#### Scenario: Upgrade a legacy drawing
- **WHEN** a legacy running drawing with a historical reference lacks duct dimensions or source metadata
- **THEN** design mode resolves supported defaults, marks undocumented values as unverified and never treats displayed artwork as measured geometry
- **AND** saving and reloading an edited estimate retains the override and leaves the historical reference unchanged
