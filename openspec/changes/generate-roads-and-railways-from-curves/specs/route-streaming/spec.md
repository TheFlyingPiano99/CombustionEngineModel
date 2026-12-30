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

### Requirement: Preserve completed placement steps
Each operation in the placement sequence SHALL have a distinct, callable code boundary with declared inputs, parameters, output and guarantees. A completed result SHALL be immutable and independently usable by its consumers. Production and F8 SHALL use the same stage implementations. Later operations SHALL preserve earlier results, including the geometry, source references and connectivity established at that stage.

#### Scenario: Replay a single operation
- **WHEN** a developer supplies a completed sharp outline and its declared dependencies to corner growth in isolation
- **THEN** the operation produces the same additions as a full run with those inputs
- **AND** merging, assigning heights and triangulating leave the original sharp outline unchanged

#### Scenario: Modify fitted geometry
- **WHEN** turnout or transition fitting changes a curve after intersection detection
- **THEN** the tested sections and hits remain readable at their original coordinates
- **AND** consumers can distinguish the resolved curves from the originals without rerunning detection

### Requirement: Recalculate only affected stages
A change to a parameter or stage calculation SHALL rerun the owning operation and only the work that depends on it. During live tuning the system SHALL retain and reuse valid upstream and independent results, including unaffected areas and modes. Incremental results SHALL agree with a clean build for the same inputs and settings.

#### Scenario: Repeat an effective value
- **WHEN** an edit resolves to the current value or the player only switches inspection views
- **THEN** no placement calculation runs and the active settings remain unchanged

#### Scenario: Change the calculation for one stage
- **WHEN** the calculation version for boundary height assignment changes with the same input geometry
- **THEN** height assignment and its affected consumers run with the new calculation
- **AND** both planar unions, contact resolution and routing retain their completed results

#### Scenario: Tune one smoothing distance
- **WHEN** the player changes terrain lift smoothing from 5 m to 7 m
- **THEN** the lift stage reuses the measured penetrations and recomputes the corrections and affected downstream geometry
- **AND** intersection transition distance and boundary height falloff retain their own values

#### Scenario: Change only corner growth
- **WHEN** the player changes the corner smoothing extent on a junction
- **THEN** growth, the second union and dependent surface products refresh from the retained sharp outline
- **AND** build counts for terrain, vectors, curves, spans, contacts, routing and the sharp union do not increase
- **AND** per-stage results and the final surface agree with an independent full build at the new extent

### Requirement: Tune placement parameters during F8 inspection
The player SHALL be able to edit placement parameters from every F8 inspection view and see affected geometry update in place. Each valid change SHALL schedule dependent work on the background worker without requiring a restart, a map reload or camera movement.

#### Scenario: Open the placement controls
- **WHEN** the player opens the panel during inspection
- **THEN** each applicable control below is independently editable and shows its owning stage, units and effective value
- **AND** a fresh session without overrides uses the following defaults

| F8 control | Unit | Default | First operation affected |
| --- | --- | --- | --- |
| Maximum road cross-slope | % | 9.8 | 5, road bank |
| Maximum railway cross-slope | % | 10 | 5, railway bank |
| Terrain lift smoothing distance each way | m | 5 | 7, lift smoothing |
| Minimum short bridge approach run | m | 32 | 8, short bridge profile |
| Minimum long bridge approach run | m | 125 | 8, long bridge profile |
| Maximum road bridge approach slope | % | 12 | 8, road approach profile |
| Maximum railway bridge approach slope | % | 12 | 8, railway approach profile |
| Total rectangle height centred on the ribbon | m | 2 | 9, extrusion |
| Intersection transition distance each way | m | 5 | 14, transition fitting |
| Corner smoothing extent | m | 2.5 for the current fillet radius | 16, growth |
| Boundary height blending distance | m | 5 | 17, boundary elevations |

#### Scenario: Tune one-sided curvature smoothing
- **WHEN** the implemented corner method uses one-sided curvature smoothing
- **THEN** the panel also exposes its displacement fraction at step 16
- **AND** methods that do not use that fraction omit the control

#### Scenario: Inspect a change at the same camera pose
- **WHEN** the player changes the total rectangle height in Tested volumes
- **THEN** the rectangles extend by half the new height on either side along each local up-vector and the displayed hits reflect that test
- **AND** the camera, selected mode and pre-extrusion curves remain unchanged

#### Scenario: Compare affected and unaffected views
- **WHEN** the player changes corner growth in Rounded outlines and cycles through the views
- **THEN** the updated rounded outlines and fill use the same new settings while the sharp outlines and tested volumes remain unchanged
- **AND** returning to normal play and reopening F8 retains the effective values for the session

#### Scenario: Enter an invalid value
- **WHEN** a field contains an incomplete, non-finite or out-of-domain value
- **THEN** the panel identifies the invalid input, keeps the last valid value and schedules no placement work for it

#### Scenario: Edit again during a rebuild
- **WHEN** the player makes several valid edits while an earlier build or upload is pending
- **THEN** the panel distinguishes requested and displayed values and indicates pending or deferred work while compatible geometry remains visible
- **AND** only the latest compatible settings may publish with matching inspection data, drawing, support, routing and texture coverage
- **AND** camera controls and simulation stay responsive throughout
