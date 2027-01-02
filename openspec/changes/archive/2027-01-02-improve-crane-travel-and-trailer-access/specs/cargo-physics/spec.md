# Cargo physics

## ADDED Requirements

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
