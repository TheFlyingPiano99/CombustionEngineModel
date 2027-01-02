## Purpose

Coordinate manual points, automatic routing and road crossings so a train has a protected path for its full length.

## ADDED Requirements

### Requirement: Manual and automatic point operation
Every working turnout SHALL accept a manual throw at its 3D lever and an automatic request from a service through the same interlock. The blades, linkage, lever and target SHALL move together. Only a fully seated and locked route SHALL authorize traversal in either direction.

#### Scenario: Reverse the points by hand
- **WHEN** a player operates an unlocked lever on a clear turnout
- **THEN** the lever throws, the blades exchange positions and the target identifies the actual selected route from the approach
- **AND** neither exit grants passage during travel or a failed throw

#### Scenario: An automatic service needs the other road through the turnout
- **WHEN** a scheduled train approaches a free turnout set against its path
- **THEN** the same hardware visibly moves and the train waits for confirmation before entering

#### Scenario: The tail still spans the points
- **WHEN** a player or dispatcher attempts to move reserved or occupied points
- **THEN** the throw is refused with a reason and the route stays locked through the last vehicle and its clearance margin

### Requirement: Conflict-free movement authority
Automatic trains SHALL obtain exclusive travel rights through conflicting paths within their stopping horizon. A train SHALL brake before the end of confirmed authority, including unknown track. Reservations SHALL follow physical occupancy through reversals, streaming and derailments.

#### Scenario: Opposing services approach a single line
- **WHEN** two trains seek incompatible routes into a section with no passing place
- **THEN** one waits outside the conflict while the other has a clear exit
- **AND** the waiting service can proceed after clearance without indefinite mutual blocking

#### Scenario: Track beyond the loaded area is unavailable
- **WHEN** a service approaches an unconfirmed connection
- **THEN** it stops on known track, retains occupied sections and resumes after its path is confirmed

### Requirement: Railway protection at level crossings
Trains SHALL request the existing warning and gate cycle early enough to stop short if closure or road clearance fails. A crossing SHALL remain protected until every relevant approach and occupied vehicle has cleared.

#### Scenario: A road vehicle obstructs a gate
- **WHEN** the gate pauses or road traffic remains in the swept path
- **THEN** the train stops before the crossing and proceeds only after closure and clearance are confirmed

#### Scenario: Two services share a crossing
- **WHEN** the first train clears while another still holds protection or a derailed wagon obstructs the road
- **THEN** neither automatic release nor a manual open command admits road traffic
- **AND** the normal road cycle resumes after all holds and obstructions clear
