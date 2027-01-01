# delivery-navigation Specification

## Purpose

Guide players to each active stop on the paper map and help them find cargo separated from their current vehicle.

## Requirements

### Requirement: Show the next handover
Each accepted contract SHALL have a pickup icon on the map and a faint translucent parking box on the corresponding surface. After loading, the map and ground SHALL switch to the destination pin and delivery box. The visible box and the handover test SHALL cover the same area and level.

#### Scenario: Visit an untracked stop
- **WHEN** the player approaches a pickup without enabling tracking
- **THEN** the map icon and ground marking identify the same spot even after map zoom, vehicle movement or a change of local coordinates
- **AND** passing beneath a marked bridge cannot trigger the handover above

#### Scenario: Load a parcel
- **WHEN** a crate loads
- **THEN** that pickup marking clears and the destination is marked on the map and on site
- **AND** other papers keep their own stops and finishing or cancelling clears only the affected markers

### Requirement: Follow a selected paper
The open inventory paper SHALL allow the player to enable or disable tracking. The map SHALL draw a dashed shortest legal road route from the player's current road access to the tracked pickup, then to the destination after loading. Changing the tracked paper SHALL switch the route without changing any contract.

#### Scenario: Track on a winding network
- **WHEN** the shortest permitted route includes a one-way detour and crosses a railway and an overpass
- **THEN** dashes follow the actual road bends and legal turns, excluding railways, forbidden movements and false connections between levels
- **AND** the route updates on deviation and pickup, stays aligned through map pan, zoom and folding, and disappears when tracking ends

#### Scenario: Lose coverage or leave the road
- **WHEN** there is no usable road access or a continuous legal path cannot be established
- **THEN** the map retains the pins without inventing a straight line and resumes guidance when a valid path becomes available
- **AND** a late result for an old paper, position or phase cannot replace current guidance

### Requirement: Locate separated cargo
After pickup the map SHALL additionally pin the actual crate position whenever it is off the player's current vehicle, including on another carrier, regardless of tracking. The destination SHALL remain marked.

#### Scenario: Lose and recover a floating crate
- **WHEN** a crate falls off, drifts or is pulled by a winch
- **THEN** its pin follows it until it is supported by the player's current vehicle
- **AND** hooking the crate alone does not clear the pin or redirect the delivery route

#### Scenario: Switch vehicles
- **WHEN** the player leaves a loaded truck and boards a boat
- **THEN** the map marks the crate on the truck until the player returns to it or the crate transfers onto the occupied boat
- **AND** the pin disappears on cancellation or completion
