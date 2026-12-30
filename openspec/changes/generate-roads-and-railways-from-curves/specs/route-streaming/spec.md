# Spec Delta

## Purpose

Keep the visible road and rail network consistent with vehicle support and routing as terrain detail and available data change.

## ADDED Requirements

### Requirement: Use 2D route paint only when 3D geometry is unavailable
At every display LOD, the system SHALL use 2D ground paint only for road or railway sections without corresponding 3D geometry available for rendering. It SHALL suppress that section’s paint in the first frame its geometry is published and restore it only when that coverage ends. Coverage SHALL be determined independently for each road and railway section.

#### Scenario: Road and rail coverage arrive separately
- **WHEN** road geometry is ready but the adjacent railway and the next road tile are pending
- **THEN** the completed road has no underlying duplicate road paint while the track and uncovered road remain visible
- **AND** when rail geometry becomes available its ground paint disappears in the same frame

#### Scenario: Display detail changes while a bridge remains available
- **WHEN** display detail decreases while a 3D bridge still covers its route
- **THEN** the bridge’s own 2D stroke remains absent from the ground beneath it
- **AND** an unrelated route below retains its own geometry or fallback paint

#### Scenario: A section streams out and back in
- **WHEN** 3D coverage ends for part of a route and later returns
- **THEN** only the uncovered part uses 2D paint for the duration of the gap
- **AND** neither transition produces a frame with duplicate representations or a missing section

### Requirement: Publish consistent local geometry
The system SHALL present the resolved surfaces, supports, wheel contacts and local traffic connections from one consistent set of inputs. A partial replacement SHALL NOT remove existing support from a vehicle or expose an unfinished junction.

#### Scenario: A vehicle straddles the boundary during a refresh
- **WHEN** a neighbouring tile arrives late or the replacement upload is deferred
- **THEN** the current surface and contact remain consistent under the vehicle until a compatible replacement is ready
- **AND** the replacement joins the retained edges without a visible seam, wheel impulse or lost traffic connection

#### Scenario: Elevation arrives for only part of the map
- **WHEN** high-detail elevation loads on one side of a tile boundary and remains pending on the other
- **THEN** the loaded side becomes eligible for the finest road and railway vectors without waiting for camera movement
- **AND** the other side keeps coarser coverage until its own elevation is ready

#### Scenario: Finer network coverage becomes available
- **WHEN** finer network vectors and their required terrain elevation are both available after a coarser source was used
- **THEN** the affected curves, intersections, surfaces, wheel support and routing are rebuilt and published together
- **AND** a late coarser result cannot overwrite the finer coverage or duplicate its routes

#### Scenario: Elevation is evicted during a network upgrade
- **WHEN** a fine network result arrives after the required terrain elevation has lost coverage
- **THEN** the result cannot publish against the coarser terrain and the scene retains compatible coverage

#### Scenario: A worker finishes after the camera moves
- **WHEN** a superseded generation finishes after the active region or input elevations have changed
- **THEN** it cannot overwrite newer geometry, routing, support or texture coverage

### Requirement: Generate routes on background workers
All production and inspection placement calculations SHALL execute on background workers. Rendering and simulation SHALL continue without waiting for placement, including when a worker is busy, a request is cancelled or an upload is deferred.

#### Scenario: An expensive route build is pending
- **WHEN** an active worker is held before completing a dense junction
- **THEN** rendering, controls, simulation and sound continue using compatible published data
- **AND** neither foreground thread runs the pending computations or waits for their completion

### Requirement: Reuse evaluated route data
The system SHALL coalesce duplicate work and reuse valid cached inputs, intermediate calculations and finished results. It SHALL invalidate affected dependencies on changes to source, terrain, reference frame, neighbouring coverage or placement settings. Cache storage SHALL be bounded and included in the memory budgets.

#### Scenario: Revisit or inspect an unchanged area
- **WHEN** a request matches an existing job or a retained result, including across F8 mode changes
- **THEN** the matching calculation runs only once and all consumers use the same compatible revision

#### Scenario: A local dependency changes
- **WHEN** a source tile, elevation or generation setting changes
- **THEN** affected results and dependent connections refresh while independent valid calculations are reused
- **AND** late work cannot replace newer coverage or repopulate the active cache with stale results

### Requirement: Bound work during interactive operation
Route generation and upload SHALL respect the existing process and device memory budgets and preserve foreground simulation and audio scheduling. The worker SHALL correct geometric discrepancies locally and retain every participating route. Resource deferral SHALL preserve compatible coverage and resume work when resources become available. Neither deferral nor a diagnostic may become a geometry rejection rule.

#### Scenario: A dense junction exceeds available resources
- **WHEN** the worker cannot produce or upload a valid surface within the available budget
- **THEN** the application keeps the compatible published surface or uncovered texture, reports the deferral and continues accepting controls
- **AND** it does not allocate beyond the budget or invoke a superseded pavement generator
