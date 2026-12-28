# Proposal

## Why

A reconstruction can come close to rated power for the wrong reasons: the [Packard stand check](../../../../docs/engines/packard-v1650-7.md) reports about 23% less fuel than the chart, and its propeller load is not a brake measurement. Designers need to predict what an unfamiliar engine will do from its construction, without tuning to its rating, and measure its operating cost in a busy world.

## What Changes

- Resolve physical inputs from drawings, materials, component data and explicit estimates. Let designers override estimates and let engineers identify unsupported claims in strict mode. Both modes use the same solver.
- Couple crank-angle-resolved 0D cylinders and reservoirs to 1D compressible intake and exhaust ducts. Derive shaft work, fuel use and heat rejection from conservation laws and documented engineering correlations, not performance targets.
- Implement scheduling, physical load exchange and test rigs for one and four V12s, with adaptive fidelity for surrounding machinery and lightweight civilian traffic.
- Deploy the experimental predictive OM 352 in the Danube T4 with cold rollback. The [separate rollout change](../../qualify-predictive-engine-rollout/proposal.md) owns integrated qualification and switching the remaining live hosts.
- Separate simulation time from audio and rendering quality. Measure both numerical error and real-time cost throughout development with airflow, traffic and world generation active.
- Compare predictions to independent measurements under matched conditions. Separate calibration from validation and report missing evidence rather than claiming accuracy from a single power point.

## Capabilities

### New Capabilities

- `engine-definition`: Physical inputs, provenance, design defaults, strict qualification and drawing compatibility.
- `engine-cycle`: Coupled gas exchange, combustion, mechanical work, losses and thermal evolution.
- `engine-runtime`: Real-time scheduling, multiengine priorities and continuity across fidelity changes.
- `engine-validation`: Reproducible conservation checks, independent performance comparisons and workload benchmarks.

### Modified Capabilities

None. There are no existing OpenSpec capability specifications.

## Impact

Extends the XML drawing reader/writer, desk controls and assembly in [the editor](../../../../src/editor), the [engine](../../../../src/engine), [gas](../../../../src/gas) and [mechanical](../../../../src/mechanics) models, thermal and electrical coupling, and stand, vehicle and exhaust-audio integration. Existing drawings remain loadable; their predicted outputs may change. The historical reference stays separate from the running assembly.

Adds test fixtures, benchmark scenarios and engineering documentation. The flight workload requires an engine/propeller coupling interface and a four-engine test rig, not a new aircraft, flight simulator or replacement world/traffic system. No new external runtime dependency is assumed.
