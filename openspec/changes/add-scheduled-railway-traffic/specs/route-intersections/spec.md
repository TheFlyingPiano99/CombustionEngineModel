## ADDED Requirements

### Requirement: Publish rail paths in the shared traffic network
The existing traffic network SHALL publish distinct connected road and rail paths for the same world revision. Rail paths SHALL follow eligible resolved tracks by distance and respect direction, access, vertical ordering and movement restrictions. Road vehicles and deliveries SHALL retain their existing lane choices.

#### Scenario: Mixed traffic at a crossing
- **WHEN** a train, an ambient car and a delivery truck plan across a level crossing
- **THEN** the train can follow only the railway, road traffic can follow only legal road lanes and all three identify the same crossing conflict
- **AND** a bridge over the same track creates no at-grade conflict

### Requirement: Identify rail connections at the actual contact
Transfer between rail ways SHALL require a continuous compatible end connection or a permitted turnout movement at that specific contact. A diamond SHALL provide a shared conflict area with straight-through movements only. A track end SHALL require an explicit service reversal to change direction.

#### Scenario: Two rail ways meet twice
- **WHEN** the same two rail ways form a turnout at one location and a diamond at a second
- **THEN** the train can change lines only at the turnout and cannot take an unselected leg or turn between branches through the diamond

### Requirement: Continue railway services through route streaming
Distant railway planning SHALL use available district rail data beyond detailed surfaces. Local resolved paths SHALL take precedence on matching source intervals. Refresh SHALL preserve occupied track, point identity, path history and distance along the route, or safely hold movement where continuity is uncertain.

#### Scenario: A long train crosses a publication boundary
- **WHEN** the locomotive enters local detail while the last vehicles remain on district track and the source way is reloaded in reverse order
- **THEN** the same physical path remains occupied once, rear axles keep their selected exit and the reservation survives until the last vehicle clears

#### Scenario: A replacement changes a connection
- **WHEN** the next revision cannot match an occupied turnout to the same physical contact
- **THEN** the existing protection stays in effect, entry to the uncertain connection is withheld and no train jumps onto a different line
