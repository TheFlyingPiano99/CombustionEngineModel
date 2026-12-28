# Proposal

## Why

The player needs the same engine physics when building an engine in the workshop, driving a vehicle or operating the canal launch. The [protected smoke test](../../../../docs/engines/driving-protected.csv) also showed that the truck and stand could fall behind wall time. Installation coverage and timing qualification answer different questions.

## What Changes

- Use predictive physics for all player-controlled engines, including all three V12 drawings. Remove the T4 exception, the legacy launch option and the need for an opt-in switch.
- Assemble the predictive drive from the drawing's components, dimensions and connections. Preserve the active installation on a rejected refit. Keep dismantled drawings editable and stopped.
- Verify cold predictive restarts, garage reselection, towing, launch operation and workshop transfers. Reject mixed-solver reports.
- Qualify road and towing, stand, single-V12, four-V12 and crowded-airfield workloads separately with world systems active. Retain the original timing and accuracy criteria and report incomplete cases.
- If measured engine cost prevents real-time performance, declare a workload-specific accuracy budget, compare against the original reference and rerun the affected tests before claiming qualification.

## Capabilities

### New Capabilities

- `engine-rollout` governs integrated workload qualification and the choice of engine solver in live hosts.

### Modified Capabilities

None.

## Impact

The work covers the [application](../../../../src/app/), engine hosts, the rendered flight rig, [timing analyzers](../../../../tests/Measure-EngineBaseline.ps1) and [rollout tests](../../../../tests/Test-LiveRoad.ps1). It relies on the predictive engine core and existing vehicle and world systems. Terrain optimization and a playable aircraft are outside this change.
