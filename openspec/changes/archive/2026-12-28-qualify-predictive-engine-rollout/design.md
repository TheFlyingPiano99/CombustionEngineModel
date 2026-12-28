# Design

## Context

The [proposal](proposal.md) carries forward integrated qualification from `predictive-engine-physics`. On 2026-12-28 the owner extended predictive operation to all player-controlled installations and removed the legacy option. The [Packard audit](../../../../docs/engines/naca-audit.md) and [mesh measurements](../../../../docs/engines/scaling.md) still document numerical discrepancies.

## Goals / Non-Goals

Run each player engine from its assembled components and independently qualify a reproducible build in the active world. The flight workload uses the existing engine and propeller interface. No new aircraft, terrain redesign or change to ambient traffic is required.

## Decisions

### Assemble and verify each player-controlled installation

Use the [component drawing](../../../../src/editor/engine_document.hpp) to resolve geometry, cylinders, passages, cams, ignition, electrical connections and shaft loads. The [mounted drive](../../../../src/engine/mounted_drive.hpp) shares the assembled geometry with its gas cycle. Replay workshop edits before enabling the drive. A dismantled drawing stays paused. Validate a replacement before releasing the installed motor. A cold restart builds a fresh predictive assembly.

Exercise all 14 stock drawings, including the stock V12, Allison V-1710 and Packard Merlin. Check edits, a wired accessory, changed crank inertia, reduction gearing, load response and measured exhaust. The [road drive](../../../../src/car/predictive_drive.hpp) owns shaft motion, fuel, electrical loads and exhaust for the OM 352 T4, Austin Seven, Fiat 508 S and Mercedes 170 V. Test driving, towing, gear changes and reselection. The [launch](../../../../src/workshop/fishing_boat.cpp) uses independent ignition, a pull starter and a marine propeller. Verify the initial boat, spawned launches, refits and transfers between workshops.

### Start with the original integrated workload protocol

Freeze the Release build, drawings, local terrain fixture, controls, timing criteria, power profile and graphics settings before comparison. Use the Ryzen 5 6600H reference machine. Warm up for 30 s and measure three 120 s windows per case. Keep rendering, audio, airflow, traffic and terrain generation active. Record actual load, competing machinery and any adaptive quality reductions.

| Case | Workload |
| --- | --- |
| Road | OM 352 driving, then towing in gear |
| Stand | V12 load sweep with nearby interactive vehicles |
| Normal flight | One V12 with changing altitude, inflow and propeller pitch |
| Maximum flight | Four V12s with independent throttles and one engine cut |
| Crowded airfield | Four protected V12s plus nearby running aircraft and vehicles crossing fidelity thresholds |

Use a rendered rig where the flight host is unavailable and identify it explicitly. An isolated run can explain solver costs but cannot measure contention with the world. The owner deferred four-engine optimization. Its timing requirement stays open.

### Test a revised accuracy budget only after a measured performance miss

First run the standard accuracy profile and retain its result. Separate engine CPU cost from presentation, verification overhead, world loading and unrelated competing work. If the engine cost prevents the performance target, select the smallest useful reduction in integration resolution and declare the affected accuracy limits, units and rationale before the next trial. Keep the profile fixed during each protected test. Do not change global tolerances to accept a single result.

Repeat identical inputs against the original numerical reference. Report errors in pressure, event timing, work, fuel, heat and host loads where applicable. Record both sets of tolerances and the timing difference. Repeat all windows of the affected case and verify the full suite on the same candidate. A revised profile can qualify only at its declared accuracy. Keep timing, population, fullscreen, physical balance, solver identity, crash and audio checks unchanged.

### Measure the entire window

Record per-engine and total CPU cost, p95 and p99 step and frame times, simulation lag, missed deadlines, skipped time, audio underruns, solver identity and fidelity changes. Apply the [qualification criteria](specs/engine-rollout/spec.md) separately at each measured boundary. Retain warm-up debt. A post-run catch-up would hide an overloaded worker.

The [protected smoke test](../../../../docs/engines/driving-continuity.md) used variable road ticks and a legacy stand. It exposed a deficit before the full matrix. The [single-V12 trials](../../../../docs/engines/worker-cost.md) met their interactive timing checks with adaptive resolution. Keep both sets of results as diagnostics.

## Risks / Trade-offs

- A fast interactive configuration can conceal skipped time. Check raw counters, requested fidelity and the active solver throughout each trace.
- A fitted observation can conceal model error. Preserve the distinction between calibration and held-out comparisons.
- A cold rebuild discards running state. Keep the existing motor and audio feed until a replacement has passed assembly checks.

## Migration Plan

1. Use one predictive installation per player engine in regular sessions and scripted runs. Keep independent laboratory reference tests.
2. Run the Release suite, installation checks, cold starts and trace rejection tests. Record results for the tested build.
3. Publish the five workload reports and applicable numerical comparisons separately. Keep failures and missing cases visible. A live deployment alone cannot establish qualification.
