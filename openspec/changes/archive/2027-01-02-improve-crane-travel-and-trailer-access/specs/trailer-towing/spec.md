# Trailer towing

## MODIFIED Requirements

### Requirement: Supply compatible towing equipment
Each workshop SHALL automatically provide a flatbed on clear supported ground beside the landward driveway, with the drawbar facing away from the hangar. The T4 SHALL have a chassis-mounted pintle towbar in all three equipment states. A vehicle without a compatible towbar SHALL have no hitch action.

#### Scenario: Prepare a towing pair
- **WHEN** a player arrives with any truck equipment or opens the yard before selecting a truck
- **THEN** a parked trailer stands on its wheels and support leg with a clear approach to the drawbar outside the driveway
- **AND** the driver can reverse slowly to couple automatically or set the parking brake and use H when aligned

#### Scenario: Try an unequipped car
- **WHEN** the player approaches the eye in a passenger car with no compatible hitch
- **THEN** the car cannot couple through a recovery eye, bumper or invisible towbar

#### Scenario: Return after using a trailer
- **WHEN** a player changes the truck bed, rebuilds the scene or returns to a workshop in the same session
- **THEN** the original trailer retains its identity and position without duplication or automatic repositioning

### Requirement: Couple and uncouple deliberately
A compatible, aligned truck SHALL couple to a free, supported trailer within 30 cm when reversing slowly toward the ring or when the parked driver presses H. The connection SHALL exclude occupied fittings, incompatible recovery lines, duplicate hitches and cycles. Only a stationary, braked driver with the trailer safely supported SHALL be able to detach it. Unsafe manual commands SHALL preserve both poses and explain the refusal.

#### Scenario: Reverse into the hitch
- **WHEN** the truck reverses toward the ring at up to 1 m/s with its parking brake released and its crane secured
- **THEN** the aligned hitch closes automatically within 30 cm and takes up the gap without a sudden jump
- **AND** driving forward, moving away, reversing too fast or waiting stationary cannot trigger automatic coupling

#### Scenario: Attach and park
- **WHEN** the braked player vehicle aligns with a free trailer and the player confirms attachment
- **THEN** the latch closes, the support leg retracts and the trailer follows the hitch without a jump
- **AND** after safe detachment the parking restraint and support leg hold the trailer independently, with cargo still aboard

#### Scenario: Prevent accidental separation
- **WHEN** the player requests release in motion or where the support leg cannot reach stable ground
- **THEN** the joint stays connected and the player sees the blocking condition

## ADDED Requirements

### Requirement: Recover a trailer by cable
Truck and boat winches SHALL share trailer fitting discovery, eligibility, attachment, force transfer and release behavior. The four physical fittings SHALL also be available to a crane within its hook reach. The tow hitch and recovery line SHALL exclude incompatible simultaneous connections.

#### Scenario: Pull a free trailer from land or water
- **WHEN** the player selects a free eye on an unhitched trailer within winch reach from a T4 or launch
- **THEN** the cable follows that eye and pulls at the fitting with a reaction on the pulling vehicle
- **AND** releasing or breaking the line frees the trailer for another connection

#### Scenario: Reject conflicting connections
- **WHEN** the trailer is hitched or already held by a cable
- **THEN** a conflicting connection is unavailable and the existing connection is preserved
