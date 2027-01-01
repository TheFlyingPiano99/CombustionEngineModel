# contract-papers Specification

## Purpose

Let players browse physical notices in a hangar and keep each accepted contract as a readable, interactive inventory item.

## Requirements

### Requirement: Inspect a hangar noticeboard
Each hangar SHALL have a selectable wooden wall board with 12 notice slots. Selecting it SHALL glide the station camera to scattered, individually clickable notices. Each pinned notice SHALL reveal only delivery distance and promised payment.

#### Scenario: Fill the board
- **WHEN** all slots are available and at least 12 eligible jobs exist
- **THEN** the board shows 12 distinct notices at once
- **AND** every distance and payment is readable and each paper can be selected individually

#### Scenario: Approach the board
- **WHEN** the player selects the board like another workshop station
- **THEN** the camera eases to a readable view and every paper has an exposed click target
- **AND** clicking a visible overlap selects the front paper there

### Requirement: Read a physical contract
Selecting a notice SHALL float the paper into the foreground inventory render layer. Its printed surface SHALL follow cloth movement like the map and Bible pages. The full paper SHALL show a brief description, sender, recipient, both full addresses, distance, promised payment, additional notes and an Accept action.

#### Scenario: Inspect before committing
- **WHEN** a paper opens
- **THEN** both pickup and destination list country, city, district, street and house number
- **AND** the print remains legible as the sheet flexes, with no clipping by furniture
- **AND** closing without accepting returns it to the board without creating an inventory item

### Requirement: Carry each accepted paper
Accepting SHALL remove that notice from display and add one corresponding paper to the standard item selector. The player SHALL be able to reopen any accepted paper wherever the existing inventory is available, including after a restart.

#### Scenario: Carry multiple jobs
- **WHEN** the player accepts two jobs, travels to another hangar and reopens either paper
- **THEN** each is individually selectable and shows its original details with Track and Cancel actions
- **AND** the compass, map and Bible remain usable and accepting twice cannot duplicate a paper

#### Scenario: Remove a selected paper
- **WHEN** the selected contract completes or the player confirms resignation
- **THEN** that paper closes and disappears automatically and pending input does not activate another item

### Requirement: Confirm resignation
Cancel on an accepted paper SHALL ask whether to resign from that job with explicit Yes and No choices, before or after pickup.

#### Scenario: Keep a job
- **WHEN** the player selects No or dismisses the prompt
- **THEN** the same job, inventory entry, tracking choice, cargo and balance remain unchanged

#### Scenario: Resign from one of several jobs
- **WHEN** the player selects Yes
- **THEN** only the named job returns to its advertising board and the other contracts remain in their current phases
