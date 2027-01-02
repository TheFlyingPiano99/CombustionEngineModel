# truck-equipment Specification

## Purpose

Let a T4 owner change the rear equipment and keep physical cargo and delivery rules consistent with what is actually mounted.

## Requirements

### Requirement: Refit the same truck
The hangar SHALL offer **Customize truck bed** for T4s parked anywhere fully inside the current hangar. The player SHALL be able to select a truck, see its current equipment and choose the wooden bed, cable crane or bare chassis. Only the selected truck SHALL change, retaining its engine, fuel, battery, livery, parking position, heading and identity. New and legacy T4s SHALL default to the timber bed.

#### Scenario: Customize a truck away from the marked bay
- **WHEN** the player parks a T4 fully inside the hangar away from the marked bay, leaves the cab and opens the hangar controls
- **THEN** the player can select that truck and apply a different mount in place without moving, respawning or re-entering the truck

#### Scenario: Select one of two parked trucks
- **WHEN** two T4s are parked inside the hangar and the player selects the one they drove earlier
- **THEN** the hangar identifies that truck and shows its current mount
- **AND** cancelling leaves both trucks unchanged and confirming a refit changes only the selected truck

#### Scenario: Prevent remote changes
- **WHEN** a truck is outside, partly across the doorway, moving or parked at a different hangar
- **THEN** the player cannot refit it from the current hangar
- **AND** if no T4 is parked inside, the hangar explains where to park one

#### Scenario: Change equipment twice
- **WHEN** a player removes the timber bed, inspects the chassis and fits the crane
- **THEN** the same truck shows its frame rails and crossmembers between configurations and carries only the crane afterward
- **AND** the rear recovery winch, towbar, lights and running gear remain on the chassis

#### Scenario: Change seats and workshops
- **WHEN** the player leaves a crane truck, drives a second T4 and returns from another workshop
- **THEN** each truck retains its own configuration and only the crane truck offers crane mode

### Requirement: Swap safely
A refit SHALL require the selected truck to remain stationary and fully inside the current hangar with its parking brake engaged, engine stopped, clear installation space, no supported parcels, pending handover, connected lines or coupled trailer, and any crane stowed. Refusal SHALL explain the blocking condition and preserve the original state.

#### Scenario: Remove an occupied bed
- **WHEN** a crate is supported by the truck or a pickup transaction is still pending
- **THEN** the swap is refused without deleting, moving or duplicating a parcel or changing the contract

#### Scenario: Remove a working crane
- **WHEN** a player requests removal with the hook attached or boom deployed
- **THEN** the crane and its load remain in place and the player is told how to make the refit safe

### Requirement: Match the physical equipment
Mass, balance, inertia, contacts, accessible fittings and suspension response SHALL follow the installed equipment. Only a mounted timber bed SHALL supply its cargo floor and side barriers.

#### Scenario: Inspect and load a bare chassis
- **WHEN** a player removes the bed and lowers a crate between the exposed members
- **THEN** the truck settles to its new load and the crate contacts actual structure or the ground without resting on an invisible deck

### Requirement: Require a wooden bed for automatic pickup
An accepted pickup SHALL create a parcel only on the occupied T4's installed timber bed under the existing parking, dwell, clearance and capacity rules. Missing equipment SHALL leave the job pending, reset pickup dwell and give a distinct explanation. Hitching a trailer SHALL NOT grant automatic pickup.

#### Scenario: Try pickup without the bed
- **WHEN** a crane truck or bare T4 waits fully parked at the pickup, with or without a free trailer deck
- **THEN** no crate is created on the truck, hook, trailer or ground and no job phase or payment changes
- **AND** the player sees that a wooden truck bed is required

#### Scenario: Refit and collect
- **WHEN** the player returns with the wooden bed and satisfies all pickup conditions for the full dwell
- **THEN** exactly one parcel appears in a clear slot on that bed and the paper advances once
- **AND** a full bed still leaves pickup pending even with an empty trailer attached

### Requirement: Navigate the Vehicle Bay
The Vehicle Bay SHALL display two readable tabs labelled Vehicles and Customize truck bed, distinguish the active view and allow switching in either direction without applying a change.

#### Scenario: Inspect equipment and return
- **WHEN** a player opens the bay, selects customization and returns to Vehicles
- **THEN** both labels remain visible with separate click targets, including when there are no eligible trucks
- **AND** changing tabs neither spawns a vehicle nor changes a truck's equipment
