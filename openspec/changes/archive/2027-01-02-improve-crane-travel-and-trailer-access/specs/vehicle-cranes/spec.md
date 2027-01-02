# Vehicle cranes

## MODIFIED Requirements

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
