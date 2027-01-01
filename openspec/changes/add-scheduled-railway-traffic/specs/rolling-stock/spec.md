## Purpose

Provide interchangeable, historically grounded railway vehicles with detailed moving parts for close observation.

## ADDED Requirements

### Requirement: Ordered train assembly
A service author SHALL be able to assemble a powered train in any vehicle order, with zero or more wagons, repeated types, configurable orientation and no fixed wagon count limit. Each vehicle SHALL retain its own identity, axle spacing, mass, coupling ends and load frame.

#### Scenario: Reverse the order and extend a train
- **WHEN** a configuration puts a locomotive between coaches and a long repeated series of freight wagons
- **THEN** every vehicle appears in the specified order and orientation with matching adjacent couplers, and the train can pull or propel along a compatible path

#### Scenario: Insufficient clear track
- **WHEN** a valid consist exceeds the available starting berth
- **THEN** departure waits with a clear reason and no vehicle is silently removed or spawned inside an obstruction

### Requirement: Belle Époque railway art
The locomotive, passenger carriage, covered goods wagon, open wagon, flat or stake wagon and station set SHALL share an original Studio Ghibli-inspired hand-painted Belle Époque appearance. Each vehicle SHALL have documented period European references and recognizable proportions, running gear, fittings and materials.

#### Scenario: Close inspection at a platform
- **WHEN** the player views the train beside the station
- **THEN** the boiler, cab, rivets, brass fittings, buffers, couplings, sprung axles, coach windows, timber wagon sides, platform canopy, masonry and signs remain distinguishable at close range

### Requirement: Articulated running gear
Wheelsets SHALL rotate according to signed travel, rolling radius and slip. Each axle or bogie SHALL follow its own position along the route within its mechanical constraints. Cranks, coupling rods, connecting rods, crossheads, pistons and valve levers SHALL remain linked through reversals and stops.

#### Scenario: Slow passage through a reverse curve
- **WHEN** a locomotive and wagons roll through opposite bends and reverse
- **THEN** each wheelset remains seated on its selected rail pair, bogies pivot under their bodies and the linkages maintain their lengths, quartering and phase without snapping or drifting

### Requirement: Night lighting
The locomotive SHALL illuminate the track ahead at night with period lamps oriented in the direction of travel. Train end markers SHALL follow the active ends of the consist.

#### Scenario: Return after dark
- **WHEN** the service reverses direction after sunset
- **THEN** the leading lamps cast light along the new approach and the trailing marker changes ends
