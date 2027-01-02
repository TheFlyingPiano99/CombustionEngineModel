# cargo-physics Specification

## Purpose

Make a wooden crate behave as a loose physical load that can ride on different carriers, fall, float and be recovered.

## Requirements

### Requirement: Render an editable wooden crate
The cargo SHALL use a replaceable FBX wooden crate with original Studio Ghibli-inspired styling and detail comparable to the existing vehicle woodwork. The displayed pose SHALL match the simulated body and its visible attachment fittings.

#### Scenario: Edit the stock model
- **WHEN** an artist edits a plank or its paint while preserving the agreed bindings and restarts the simulator
- **THEN** the change appears on a loaded, dropped or floating crate without rebuilding code
- **AND** the crate retains the defined physical dimensions and follows the same motion

### Requirement: Carry loose loads in a moving frame
A supported crate SHALL have independent translation and rotation in its transporter's local coordinates. Truck bed and boat deck contact surfaces and physical barriers SHALL follow their vehicles. Contact and friction SHALL transfer forces between load and carrier without locking the load in place.

#### Scenario: Maintain steady motion
- **WHEN** a settled crate rides a level truck or boat at constant velocity with no disturbances
- **THEN** it remains at rest relative to the deck without visible drift, stutter or penetration, including during a world rebase or change of display frame rate

#### Scenario: Brake, accelerate and corner
- **WHEN** manoeuvres overcome friction
- **THEN** the crate moves forward under braking, backward under acceleration and outward in a turn relative to the bed
- **AND** physical sides oppose the motion and the carrier responds to weight and impact

#### Scenario: Place a recovered crate on a boat
- **WHEN** a crate settles on the launch after leaving the truck
- **THEN** the same crate reacts to the deck, gunwales, pitch, roll, heave and changes in speed
- **AND** changing the controlled vehicle cannot teleport the load or change its supporting boat

### Requirement: Preserve motion across support changes
Crates SHALL be free to tumble over an edge, separate from a carrier, collide with other loads, ground, road surfaces and vehicles, and acquire new support. A frame change alone SHALL preserve world pose, linear velocity and angular velocity.

#### Scenario: Spill a load from a moving vehicle
- **WHEN** a jolt or tip sends the crate clear of the sides
- **THEN** it continues with the carrier's release motion and its own relative motion, falls under gravity, strikes the surface and can settle there
- **AND** it neither follows the departing vehicle nor jumps back to the bed

### Requirement: Float in water
A wooden crate SHALL displace water and experience buoyancy and drag against the local moving water surface.

#### Scenario: Fall overboard
- **WHEN** a tumbling crate enters deep water
- **THEN** it slows, rises to a partially submerged equilibrium and responds to waves and flow
- **AND** pulling it ashore restores dry contact as it leaves the water

### Requirement: Recover crates with both winches
Truck and boat winches SHALL target reachable crate fittings, pull the moving body at the selected point and react at the pulling vehicle under existing cable reach, payout, tension, break and release rules.

#### Scenario: Haul from land or water
- **WHEN** either winch reels in a reachable crate on the ground or afloat
- **THEN** the cable end follows the fitting and tension moves and can turn the crate while obstacles still resist motion
- **AND** detaching or snapping the cable leaves the crate moving freely

#### Scenario: Remove a hooked crate
- **WHEN** a hooked crate is delivered or its job is cancelled
- **THEN** the line releases safely and cannot pull another crate through a stale target

### Requirement: Practise loading without a mission
The workshop SHALL supply three loose wooden practice crates beside its trailer, clear of the driveway and hitch approach. They SHALL use the regular physical fittings, weight, contacts and deck support without generating jobs, saves, progress, earnings or delivery papers.

#### Scenario: Exercise the crane in an empty yard
- **WHEN** a player visits a workshop without a delivery mission
- **THEN** the player can lift a practice crate, carry it, set it down on the trailer and release the hook
- **AND** the same physical crate remains available through mission updates and workshop revisits during the session

#### Scenario: Accept a delivery after practising
- **WHEN** delivery cargo and practice cargo share the scene
- **THEN** only the matching mission parcel can satisfy a job or be checkpointed by it

### Requirement: Stamp mission destinations
Each mission crate SHALL carry a visible destination stamp identifying its recipient and delivery address. The stamp SHALL follow the physical crate even when it turns, changes carriers or a different job is tracked. Practice crates SHALL remain unstamped.

#### Scenario: Sort a mixed load
- **WHEN** a player handles crates from two different jobs alongside a practice crate
- **THEN** each mission crate shows its own recipient and destination and the practice crate has no destination
