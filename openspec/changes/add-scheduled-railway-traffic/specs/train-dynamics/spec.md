## Purpose

Make train motion emerge from locomotive effort, wheel contact and the forces transmitted between individual vehicles.

## ADDED Requirements

### Requirement: Tractive effort and train brakes
Locomotive effort SHALL depend on steam availability, regulator, speed and adhesion. Each vehicle SHALL respond to its mass including cargo, gradient, rolling and curve resistance and a finite brake application and release time. Automatic driving SHALL anticipate route speed limits, curvature, stops and movement authority.

#### Scenario: Compare loaded and empty runs
- **WHEN** the same locomotive starts uphill with more unbraked payload and the same available wheel effort and brake force
- **THEN** acceleration falls and stopping distance from equal speed on level track increases

#### Scenario: Poor adhesion
- **WHEN** requested drive or brake force exceeds available grip
- **THEN** transmitted force is limited, wheel slip or slide affects rotation and the controller adjusts effort

### Requirement: Coupled vehicle forces
Adjacent vehicles SHALL exchange equal and opposite draft and buffer forces with finite slack, stiffness, damping and articulation. Braking SHALL propagate along the consist. The last wheel SHALL follow the path taken by the first through each turnout.

#### Scenario: Take up slack then brake
- **WHEN** the locomotive starts a long train, crosses a turnout and brakes
- **THEN** tension builds along the train, buffers compress during run-in and the rear brake response lags the leading application
- **AND** vehicles stay connected without overlap or cutting across the turnout

### Requirement: Suspension and loss of rail contact
Every vehicle SHALL exhibit load- and speed-dependent sprung bounce, sway, yaw, roll, pitch and hunting. Sustained unsafe wheel unloading or excessive lateral contact demand SHALL allow derailment with momentum, gravity, coupling forces and ground contact preserved.

#### Scenario: Normal and excessive curve speed
- **WHEN** a loaded train traverses the same bend at rated speed and at an unsafe test speed
- **THEN** normal motion settles after the bend while the unsafe case can leave the track, brake the rest of the train and protect the fouled section until recovery
- **AND** a derailed vehicle remains off the rails through camera and detail changes

### Requirement: Wagon-local physical cargo
Each wagon SHALL supply a moving local coordinate frame and support surfaces for cargo. Loads SHALL contribute to mass and react to linear and angular acceleration, gravity, friction, contact and loss of support, including during derailment.

#### Scenario: A crate on a moving deck
- **WHEN** a wagon rolls steadily, then brakes hard on a banked curve
- **THEN** a resting crate first stays fixed relative to the deck and then shifts or tips when contact limits are exceeded
- **AND** a falling crate retains the velocity of its point of release and exists only once in the world
