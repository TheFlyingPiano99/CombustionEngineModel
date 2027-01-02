# Proposal

## Why

Leaving crane controls still locks the truck in place. Two blank Vehicle Bay buttons obscure equipment selection and manual trailer placement obstructs the exit. Players need a way to practise lifting and recovery without accepting a job.

## What Changes

- Allow travel after leaving crane mode with an extended boom and a suspended load. Keep the existing motor, cable and load physics.
- Make the Vehicle Bay tabs readable and let players switch between vehicle selection and truck bed customization.
- Provide an outward-facing flatbed beside the driveway at each workshop with three independent practice crates. Couple automatically when the T4 slowly reverses within 30 cm of the ring. Keep manual hitching and share trailer fittings and pulling behavior across truck and boat winches.
- Stamp each mission crate with its own destination and keep practice crates unmarked.

## Capabilities

### New Capabilities

None.

### Modified Capabilities

- `vehicle-cranes` allows loaded travel after control handoff.
- `truck-equipment` provides labelled Vehicle Bay navigation.
- `trailer-towing` supplies the parked rig and enables recovery by cable.
- `cargo-physics` supplies independent practice loads and marks mission crates with their destinations.

## Impact

Changes affect the T4 controls, workshop and vehicle state, cable forces, cargo simulation, RmlUi documents, controls guide and regression tests. Existing delivery records stay compatible.
