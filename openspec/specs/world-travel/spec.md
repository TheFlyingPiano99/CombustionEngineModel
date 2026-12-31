# world-travel Specification

## Purpose

Let players follow their route across the globe while destination terrain loads and preserve the distinct outcomes of place searches and workshop transfers.

## Requirements

### Requirement: Begin travel from the current view
The system SHALL start a guided free-camera flight for a confirmed World menu place or hangar selection. It SHALL preserve the initial viewpoint and smoothly turn toward the initial route bearing before changing position.

#### Scenario: Confirm a place
- **WHEN** a player confirms a search result or parsed coordinate from a local or remote view
- **THEN** the camera turns in place by the shortest heading change before moving
- **AND** submitting a query, cancelling search or providing invalid coordinates alone never starts a flight

#### Scenario: Select a workshop
- **WHEN** the player chooses another hangar by name, Previous or Next
- **THEN** the camera starts the same turn and flight toward that stand's coordinates
- **AND** the current workshop and its running state remain active during travel

#### Scenario: Start from the globe
- **WHEN** the player selects a destination from the planet overview
- **THEN** the flight starts with the geographic viewpoint and apparent scale of the displayed globe
- **AND** the transition into free flight avoids a jump via the current workshop

### Requirement: Follow an eased geodesic
The camera's ground track SHALL follow a shortest WGS-84 geodesic with continuous orientation, accelerating smoothly from rest and decelerating to rest. Total active time from selection through outdoor arrival SHALL increase with surface distance within approximately 5 to 15 seconds, including the turn.

#### Scenario: Compare short and long trips
- **WHEN** the player flies 1 km, 1,000 km and 10,000 km at different frame rates
- **THEN** the first trip takes about 5 seconds, the last about 15 seconds and the middle trip falls between them
- **AND** each route has the same position at equal elapsed times across frame rates, subject to terrain clearance and frame sampling

#### Scenario: Cross a coordinate boundary
- **WHEN** a route crosses the date line, passes a pole or approaches the antipode
- **THEN** the camera follows a deterministic short route without flipping, reversing or jumping as local coordinates change
- **AND** its forward view follows the route through the approach

#### Scenario: Select the current point
- **WHEN** the start and destination coincide horizontally
- **THEN** the camera keeps its heading and eases only the necessary height adjustment, with no excursion or artificial wait
- **AND** choosing the already active hangar while inside it keeps the player there

### Requirement: Climb and settle above the surface
For ordinary low-altitude departures the camera SHALL climb to a distance-dependent peak and descend smoothly to 50 m above the destination land or water surface. It SHALL respect available terrain clearance and avoid abrupt height changes when terrain detail improves.

#### Scenario: Compare flight profiles
- **WHEN** short and intercontinental flights begin and end over level terrain
- **THEN** the short flight peaks lower and the intercontinental flight reaches the stratosphere
- **AND** both settle at 50 m above the surface without overshooting

#### Scenario: Arrive over a mountain or water
- **WHEN** destination heights are available at arrival
- **THEN** the camera stops within 1 m horizontally of the target and within 1 m of 50 m above the rendered ground or waterline
- **AND** the water depth does not affect that clearance

#### Scenario: Look ahead on arrival
- **WHEN** a guided flight descends to a place or a workshop
- **THEN** the view SHALL ease to 10 degrees below horizontal with the horizon inside the vertical field of view
- **AND** the camera SHALL retain the final travel heading through the outdoor arrival without a last-frame pitch jump

#### Scenario: Depart above the planned peak
- **WHEN** travel begins from orbit or above the ordinary peak for the route
- **THEN** the flight descends from the actual starting altitude without snapping to a lower starting point or adding an unnecessary climb

#### Scenario: Terrain arrives late
- **WHEN** detailed terrain is unavailable on approach
- **THEN** the flight finishes on schedule using the best available surface estimate
- **AND** a stationary free camera eases to the corrected 50 m clearance as the surface resolves, giving safety clearance and player control precedence

### Requirement: Complete travel once according to destination
The system SHALL present the outdoor arrival before handing control to free flight for a place or transferring the player into the selected workshop for a hangar. Only a completed hangar flight may commit a pending workshop transfer.

#### Scenario: Arrive at a searched place
- **WHEN** a place flight finishes
- **THEN** the player can fly manually from the final pose with no residual automated motion or workshop change

#### Scenario: Enter a hangar
- **WHEN** the camera has shown the selected hangar's outdoor arrival
- **THEN** the system activates the selected workshop exactly once and eases the view into its interior
- **AND** the workshop retains its own engine, vehicles, drawing and radio state as on an ordinary transfer

#### Scenario: Destination setup fails
- **WHEN** the destination workshop cannot be prepared
- **THEN** the player sees a transfer error and retains control with the original workshop active
- **AND** the failed trip cannot trigger a later transfer

### Requirement: Interrupt or replace travel
Manual movement, manual look or a camera mode change SHALL cancel guided travel. A new confirmed destination SHALL replace the previous trip starting from the displayed pose. Neither action may leave an outstanding workshop transfer.

#### Scenario: Take control during descent
- **WHEN** the player moves or turns manually during a hangar approach
- **THEN** free flight continues from the current pose and the original workshop remains active past the scheduled arrival

#### Scenario: Change destination
- **WHEN** the player selects a place during a hangar flight
- **THEN** the camera turns from its current view toward the new location and only the new arrival takes effect

### Requirement: Preload terrain under existing cache rules
The CPU preload camera SHALL normally follow the real camera. Selecting a flight SHALL immediately target all CPU preload stages at the destination, including during the turn. Travel SHALL continue streaming the moving view, respect existing memory and eviction policies, and release obsolete demand on cancellation, replacement or arrival.

#### Scenario: Prepare a distant landing during the turn
- **WHEN** a player selects a destination outside the current terrain frame
- **THEN** the destination SHALL use its arrival coordinate system and on-ground detail plan from the first request
- **AND** terrain, depth, scenery, curve generation, rounded outlines and final road and railway geometry SHALL proceed as their inputs become available regardless of camera distance, altitude or speed
- **AND** a moving-camera rebase SHALL preserve destination work

#### Scenario: Separate CPU and Vulkan scheduling
- **WHEN** the CPU preload camera and rendered camera differ
- **THEN** Vulkan eligibility, priority, upload range and retirement SHALL follow the real camera
- **AND** completing destination CPU work alone SHALL NOT make it visible, alter local contacts or authorize a GPU transfer

#### Scenario: Reuse prepared geometry
- **WHEN** the camera approaches a place or a workshop transfer succeeds
- **THEN** the active scene SHALL take ownership of compatible prepared terrain, route caches and continuing work
- **AND** arriving SHALL NOT force the same geometry to be rebuilt

#### Scenario: Fly toward an uncached area
- **WHEN** a distant destination is selected with workers available
- **THEN** destination downloads begin before the camera reaches the destination's normal streaming window
- **AND** the current view retains priority and shows only terrain appropriate to its location
- **AND** arrival reuses available tiles without downloading them again

#### Scenario: Return to the departure area
- **WHEN** the player flies away and returns with sufficient cache capacity
- **THEN** decoded departure tiles remain reusable even after their geometry leaves the visible area
- **AND** under memory pressure the usual cache policy may evict them without travel-specific pinning or flushing

#### Scenario: Abandon a destination
- **WHEN** the player cancels or replaces a flight while requests are outstanding
- **THEN** obsolete requests lose priority and late completions cannot overwrite the current terrain or a newer visit
- **AND** tiles still needed by the current view or replacement trip remain eligible for reuse
