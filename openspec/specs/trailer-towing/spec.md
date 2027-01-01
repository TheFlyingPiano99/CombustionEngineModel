# trailer-towing Specification

## Purpose

Let the player couple a suitable vehicle to a working flatbed trailer and move loose cargo on its independently suspended deck.

## Requirements

### Requirement: Supply compatible towing equipment
The Vehicle Bay SHALL provide a flatbed trailer that can be placed on clear supported ground and reached by the player. The T4 SHALL have a chassis-mounted pintle towbar in all three equipment states. A vehicle without a compatible towbar SHALL have no hitch action.

#### Scenario: Prepare a towing pair
- **WHEN** a player places a trailer in the yard and brings a T4 near its drawbar eye
- **THEN** the trailer remains parked on its wheels and support leg and the player can align the visible coupler with the towbar

#### Scenario: Try an unequipped car
- **WHEN** the player approaches the eye in a passenger car with no compatible hitch
- **THEN** the car cannot couple through a recovery eye, bumper or invisible towbar

### Requirement: Couple and uncouple deliberately
A contextual action SHALL connect one compatible, stationary, aligned pair within coupling tolerance or detach a stationary, safely supported pair. The connection SHALL exclude occupied fittings, incompatible recovery lines, duplicate hitches and cycles. Unsafe commands SHALL preserve both poses and explain the refusal.

#### Scenario: Attach and park
- **WHEN** the braked player vehicle aligns with a free trailer and the player confirms attachment
- **THEN** the latch closes, the support leg retracts and the trailer follows the hitch without a jump
- **AND** after safe detachment the parking restraint and support leg hold the trailer independently, with cargo still aboard

#### Scenario: Prevent accidental separation
- **WHEN** the player requests release in motion or where the support leg cannot reach stable ground
- **THEN** the joint stays connected and the player sees the blocking condition

### Requirement: Drive an articulated, suspended trailer
The trailer SHALL have independent position, attitude, inertia, wheel spin and ground contact. Its single axle SHALL model left and right suspension travel, damping, tyre forces, rolling resistance and travel limits. The joint SHALL allow yaw, pitch and roll within mechanical limits and transmit drawbar forces and tongue weight to the towing vehicle.

#### Scenario: Reverse and brake with a load
- **WHEN** the driver turns, reverses and brakes with a loaded trailer
- **THEN** the trailer cuts inside forward turns, articulates under reversing and pushes against the hitch while braking
- **AND** the truck responds to the added inertia and drawbar load without the trailer passing through the chassis

#### Scenario: Cross a bump on one side
- **WHEN** only the left trailer wheel passes over a raised surface
- **THEN** the wheel follows the surface, suspension travel differs across the axle, the deck rolls and the oscillation decays
- **AND** both wheels select the correct supported level on a bridge above another road

### Requirement: Carry loose parcels on an independent deck
A trailer SHALL provide a local cargo frame and physical deck while attached and detached. Contact SHALL transfer load and impact forces. Crates SHALL retain their identity and motion through supporting, lifting, slipping, falling and reacquiring support.

#### Scenario: Load a parked trailer
- **WHEN** the crane lowers a crate onto a detached flatbed and releases the hook
- **THEN** the trailer suspension responds to the weight and the crate remains stable relative to the deck at rest and under steady level travel after coupling

#### Scenario: Transfer load through a connected rig
- **WHEN** the towing truck's own crane lowers a crate onto the coupled deck and later lifts it off again
- **THEN** the trailer suspension and tongue load respond as the deck gains and loses support of the crate
- **AND** the hitch stays closed, the support leg stays stowed and the loose crate remains independently hookable without letting the crane hook the coupled trailer itself

#### Scenario: Spill and deliver
- **WHEN** a manoeuvre overcomes friction and a parcel leaves an open edge
- **THEN** the parcel retains its world pose and release velocity and can be recovered by its fittings
- **AND** placing that parcel on the ground inside the correct destination under the existing handover conditions pays exactly once

### Requirement: Keep the rig and cargo coherent
Changing seats, crossing a terrain boundary, rebasing or returning to a workshop SHALL preserve the physical connection and cargo placement while the rig exists. Reloading a delivery save SHALL restore exactly one recoverable parcel even if the original trailer no longer exists.

#### Scenario: Rebase while towing
- **WHEN** a loaded rig crosses an origin shift or waits for terrain to return
- **THEN** the joint stays aligned, the parcel retains its local pose and resumption introduces no artificial impulse

#### Scenario: Pause a lift for missing terrain
- **WHEN** the map window is withdrawn with a parcel hooked or resting on the truck's coupled trailer
- **THEN** the truck, trailer and parcel wait together without advancing the delivery timer
- **AND** returning coverage preserves the original hitch, hook and cargo identities unless the job was cancelled

#### Scenario: Restore a missing trailer
- **WHEN** the saved carrier cannot be resolved after restart
- **THEN** the same crate is recovered at its last safe geographic checkpoint without being assigned to a different trailer, restarting pickup or awarding credit
