# vehicle-cranes Specification

## Purpose

Let a driver operate a period electric crane, position a swinging hook at a fitting and physically move a load between carriers.

## Requirements

### Requirement: Enter and leave crane control
The player SHALL have a dedicated, documented key to enter or leave crane mode on the occupied crane truck while stationary with its parking brake engaged. The HUD SHALL show active mode, controls and relevant limits. Crane input SHALL take precedence over driving and rear winch actions while active.

#### Scenario: Control the crane from the cab
- **WHEN** the player enters crane mode and operates the arm, drum and hook
- **THEN** the truck does not steer, shift, change its parking brake or operate the recovery winch in response to those keys
- **AND** ordinary driving controls return after leaving the mode with controls released

#### Scenario: Refuse unsafe control
- **WHEN** the truck is moving, unbraked or lacks the crane
- **THEN** the crane mode key cannot activate the equipment

#### Scenario: Interrupt the operator
- **WHEN** the driver changes seats, opens a menu, switches camera away from control or loses input focus during a lift
- **THEN** the motors stop driving, the mechanical brakes hold the equipment and the cable and load retain their physical state
- **AND** the interruption alone does not release the parking brake or dispatch a driving command

#### Scenario: Drive with a suspended load
- **WHEN** the driver presses Z to leave crane mode with the arm extended, releases the controls and releases the parking brake
- **THEN** the T4 SHALL steer, shift, accelerate and brake with the boom held in position whether the hook is empty or loaded
- **AND** the line and any attached load SHALL remain simulated with swing, reaction forces and normal breaking limits
- **AND** the driver can stop, set the brake and resume crane controls without resetting the load

### Requirement: Articulate a motorized boom
The operator SHALL be able to slew the superstructure, raise and lower the boom, extend and retract its sliding section, and wind in or pay out the hoist independently. Movement SHALL obey speed, travel, clearance and load limits and transfer weight, forces and overturning moments to the chassis.

#### Scenario: Reach a trailer
- **WHEN** the operator lifts a stock delivery crate clear of another bed and moves it over a hitched trailer within rated reach
- **THEN** the boom head and suspended crate follow the manoeuvre and the truck suspension responds to the changing load
- **AND** the operator can lower the crate onto the trailer without the boom passing through the cab

#### Scenario: Reach a limit
- **WHEN** further motion would exceed travel, overload the drive or collide with the truck
- **THEN** the unsafe direction is limited and the operator can still move in a safe direction

### Requirement: Load and unload the truck's own hitched trailer
With the crane T4 and its rear-hitched flatbed parked straight on level ground, the operator SHALL be able to transfer a stock 35 kg delivery crate between clear ground beside the rig and any clear position where the crate fits fully on the usable deck. Both directions SHALL be possible within rated limits without moving either vehicle or opening the hitch.

#### Scenario: Load the full length and width
- **WHEN** the operator lifts a crate from beside the rig and slews it over the coupled trailer
- **THEN** the operator can place and release the crate at the front, middle and rear of the deck, including the left and right edges at each position
- **AND** the boom, rope and crate clear the cab, pintle, drawbar and trailer fittings throughout the transfer

#### Scenario: Unload a crate from the far corner
- **WHEN** the operator lowers the hook to an exposed crate eye at either rear corner of the truck's own hitched trailer
- **THEN** the Space prompt allows attachment and the operator can lift the crate clear, swing it beside the rig and lower it to the ground
- **AND** releasing the hook leaves the same crate on the ground with the hitch still locked

### Requirement: Supply motors from the vehicle circuit
Each powered crane drive SHALL draw load-dependent current from the truck's electrical network. Battery state, charging, other consumers and bus voltage SHALL affect available torque. A mechanical holding brake SHALL prevent uncontrolled payout or boom collapse without continuous motor current.

#### Scenario: Lift on battery power
- **WHEN** the driver works the crane with the engine stopped and then repeats the lift with charging available
- **THEN** current and battery charge reflect the shared supply in each run and the loaded hoist demands more torque than the empty hook
- **AND** an open contactor draws no drive current

#### Scenario: Lose power under load
- **WHEN** supply falls below operating voltage while lifting
- **THEN** powered motion stops, the brake holds and the hook remains subject to gravity and swing
- **AND** power restoration alone cannot restart a stale command

### Requirement: Simulate the suspended hook
The crane SHALL use the recovery winch's cable dynamics for gravity, slack, tension, surface contact, winding, braking and failure. The end hook SHALL have mass and remain physically simulated when unattached. Tension SHALL act at both moving endpoints.

#### Scenario: Swing a free hook
- **WHEN** the operator slews, stops and pays out slack
- **THEN** the hook continues to swing under inertia, drops until supported and can rest on the ground while the cable sags

#### Scenario: Break a loaded cable
- **WHEN** the line exceeds its breaking load
- **THEN** the connection releases once, the object continues with its release motion and no stale tension persists
- **AND** the player can restore the hoist to service through the bay

### Requirement: Attach and release at an anchor
The HUD SHALL identify the nearest eligible free fitting within hook reach and show a Space attachment prompt. A fresh Space press SHALL connect the indicated fitting. A second press SHALL release it, including under tension. The prompt SHALL reflect actual availability and attachment state.

#### Scenario: Choose among fittings
- **WHEN** two eligible fittings are near the hook and the player taps or holds Space
- **THEN** only the indicated fitting connects once, the cable keeps its current payout and the prompt changes to release
- **AND** an occupied, obstructed, out-of-reach or self attachment cannot be selected

#### Scenario: A different fitting becomes closest
- **WHEN** the highlighted fitting moves out of range or another fitting becomes the nearest before the player presses Space
- **THEN** the crane rejects the stale selection and refreshes the prompt
- **AND** equally distant candidates resolve in stable fitting order

#### Scenario: Put down a load
- **WHEN** the player lowers a crate onto a trailer and presses Space again
- **THEN** the hook separates, the same crate rests on the trailer and the crane can lift away freely

#### Scenario: Lose the target
- **WHEN** a connected crate is cancelled, delivered or removed from the active world
- **THEN** the attachment is released before its target disappears and cannot transfer to a reused identity
