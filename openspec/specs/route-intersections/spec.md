# route-intersections Specification

## Purpose

Determine which routes physically meet and provide consistent orientations, elevations and connectivity before surface generation.

## Requirements

### Requirement: Detect contacts in three dimensions
Each curve SHALL sweep a centred rectangle of its physical width and a configurable height, initially 1.5 m above and below the ribbon along its local up-vector. All elevated and ground sections SHALL participate regardless of tags. Each contact SHALL identify both curves and closest positions along both traversals.

#### Scenario: An at-grade road crosses a banked railway
- **WHEN** the two swept volumes touch
- **THEN** the detector records both traversals and the contact positions along them

### Requirement: Simplify the sweep through turns
The sweep SHALL reduce collider density while preserving the original samples for paint and clearance. Combined sections SHALL preserve width and role, span at most 4 m and keep corner interpolation errors at skipped samples within 1 cm. Heading changes alone SHALL NOT add subdivisions. For a reversing inside edge, distribute the heading change across shared frames on the bank plane while preserving genuine return crossings.

#### Scenario: A straight approach leads to a tight turn
- **WHEN** several consecutive samples describe the same ribbon and the curve then turns sharply
- **THEN** the straight portion and the turn both use simplified sections, avoiding local folds caused by unnecessarily close rectangles
- **AND** the sections form one continuous traversal with both original ends, including short changes in bank, bridge role or width

### Requirement: Index rectangular sections
The detector SHALL use a spatial hash of the full section bounds on the initial sweep and after approach adjustments. Candidate selection SHALL preserve the exact 3D contact test and deterministic contact order.

#### Scenario: A crossing spans several cells
- **WHEN** two sections share several cells or meet exactly on a cell boundary, including at negative coordinates
- **THEN** the detector tests the pair once in its first common cell and records every physical contact with the same stations and fold classification
- **AND** hash table iteration order cannot change the hit sequence

#### Scenario: An elevated route crosses itself and another route
- **WHEN** a loop passes above itself with disjoint volumes and its ramp overlaps a different route at the same height
- **THEN** only the ramp overlap records a contact even if its bridge tag continues
- **AND** if two nonadjacent parts of the loop physically intersect, both positions on that same curve are recorded

#### Scenario: Two adjacent sections share a cross-section
- **WHEN** consecutive sections meet only through their normal continuation
- **THEN** their common face creates no junction

#### Scenario: The inside of a continuous bend folds over itself
- **WHEN** nearby sections of one ribbon overlap while the centreline continues forward throughout the bend
- **THEN** the tested-volume view retains the hit and identifies it as a local fold
- **AND** the pavement covers the fold without adding a junction, a turn or a second approach
- **AND** a separate traversal returning through the same area remains eligible for a real self-intersection

### Requirement: Retain every physical intersection without extra discard rules
The configured rectangle height SHALL be the only allowance for elevation differences. The system SHALL record every physical intersection of the tested volumes. It SHALL NOT apply extra discard rules based on overlap length, area, width ratio, sample count, angle, lateral offset, endpoint distance or source tags. Candidate pruning SHALL exclude only pairs proven disjoint.

#### Scenario: An overlap is shorter than a sample or a lane width
- **WHEN** two swept rectangles physically intersect over a short interval
- **THEN** the intersection is recorded regardless of how short the interval is
- **AND** disjoint volumes remain separate even if their projected outlines overlap

#### Scenario: Fitting changes the contact extent
- **WHEN** fitting changes the measured length, grouping or classification of an intersection
- **THEN** the tested-volume view retains the original hits and generation continues with both curves
- **AND** a later fit or outline merge creates no previously absent route connection

### Requirement: Reconcile intersecting approaches
At a contact the participating curves SHALL share the normalized average of their original up-vectors. The railway frame and elevation SHALL take priority at a road and rail crossing. Transitions SHALL be continuous along the curves, with configurable reach initially 8 m in both directions.

#### Scenario: A ground road rises to meet a bridge
- **WHEN** a ground road must rise to meet a bridge deck, arch or approach
- **THEN** each side of the connecting road uses the configured transition distance as a minimum and extends as needed for the road approach slope where space permits
- **AND** a 2 m rise on level ground with 12% road approach slope and 8 m transition uses a 25 m cubic ramp
- **AND** a short approach retains its connection even when the target slope cannot be met

#### Scenario: Several streets meet within the transition distance
- **WHEN** three or more approaches have overlapping correction ranges
- **THEN** all participating constraints contribute and reversing input order preserves the resolved approaches
- **AND** up-vectors remain perpendicular to the resolved tangents and each isolated correction reaches zero at the end of its transition

#### Scenario: A banked track crosses a road
- **WHEN** a road meets the track at grade
- **THEN** the road approaches the railway plane from both sides while the track keeps its elevation and orientation

### Requirement: Resolve orientation and clearance without rejection
The placement algorithm SHALL correct a locally unstable road or railway orientation without rejecting a curve, contact, approach or area. It SHALL retain the physical width, tested contact records, source intervals, fixed crossing planes and connectivity. A diagnostic SHALL NOT halt any F8 stage or publication.

#### Scenario: The terrain meets the road margin next to a fixed railway
- **WHEN** a clearance deficit occurs arbitrarily close to a fixed running plane
- **THEN** the free guide correction SHALL remain bounded by the measured deficit plus numerical clearance
- **AND** the railway SHALL stay fixed while the exposed road perimeter and free interior clear the terrain during surface construction
- **AND** moving a terrain triangle edge closer to the fixed plane SHALL NOT amplify the lift or cause a vertical spike

#### Scenario: A transition rotates a local orientation downwards
- **WHEN** fitting or lifting a short transition produces a degenerate or downward up-vector
- **THEN** restore an upward perpendicular orientation along the traversal and continue with both outlines, triangulation and normal publication
- **AND** in full diagnostics keep the original tested volumes and contacts inspectable

#### Scenario: An approach has a terrain clearance deficit
- **WHEN** a fitted approach intersects terrain by any depth, including a depth that rounds to zero on the display
- **THEN** the system SHALL correct the affected heights locally and preserve every route, original contact and surrounding area
- **AND** if the rail plane is fixed, the exposed road margin and free pavement SHALL clear the ground while the running faces retain their height and bank
- **AND** the clearance diagnostic SHALL NOT prevent any F8 stage or publication of the finished mesh for normal driving

### Requirement: Resolve extended overlaps as shared pavement
The system SHALL treat consecutive side-by-side contacts as one shared interval with no minimum length or angle criterion. It SHALL raise the lower ribbon to the plane through the higher ribbon with their unified normal, keep that relationship throughout the interval and ease the correction only outside its ends.

#### Scenario: Adjacent lanes run together on a bank
- **WHEN** their ribbons overlap over successive sections
- **THEN** both lanes lie in the same local plane at each corresponding station, including the lateral height difference due to banking
- **AND** each lane keeps its identity and markings

#### Scenario: A skew crossing spans several samples
- **WHEN** two routes pass across each other and diverge without a common run
- **THEN** increasing sampling density preserves a single crossing and the individual routes through it

### Requirement: Join terminating railway branches
A terminating railway branch at a detected turnout SHALL meet the continuing track at the contact position with its tangent aligned to the through track. This endpoint adjustment SHALL be limited to railway points.

#### Scenario: A branch approaches from the opposite direction
- **WHEN** a terminating railway curve intersects a through track whose source order is reversed
- **THEN** the branch reaches the same point with matching tangent direction along travel and the through alignment remains continuous
- **AND** two through tracks crossing without a terminating branch do not acquire a turnout

### Requirement: Derive route planning from resolved contacts
The routing network SHALL represent valid connections and lengths along resolved curve segments independently of surface triangles, retaining direction and movement restrictions. Traffic SHALL follow the corresponding resolved geometry.

#### Scenario: A driver approaches a crossing beneath an elevated junction
- **WHEN** a route search considers the lower road, upper branches, a one-way exit and a railway crossing
- **THEN** it can take only permitted road connections on the same physical surface, with travel lengths along the curves
- **AND** it cannot turn onto the track or change levels through a projected overlap

### Requirement: Plan trips beyond detailed pavement
Traffic SHALL use a district graph from available road vectors with compatible levels, directions and access. Resolved local curves and contacts SHALL take precedence over district approximations on their source intervals. Distant links SHALL NOT require detailed pavement, change wheel support or suppress paint.

#### Scenario: An ambient trip leaves the local window
- **WHEN** a legal route reaches a destination at least 2 km in a straight line from the actual spawn
- **THEN** the driver can plan across the local boundary without lowering the destination distance or waiting for distant outlines, triangles or details
- **AND** a projected crossing at another level grants no turn

### Requirement: Inspect pre-intersection curves first
The first F8 view after normal rendering SHALL show only pre-intersection centrelines. It SHALL read the curve worker's uncut horizontal paths draped on terrain across the entire preload. Later stages SHALL leave that view unchanged. It SHALL distinguish roads from railways and exclude extrusion edges, hit markers, fitted junctions, outlines and mesh details.

#### Scenario: Inspect a distant bend before placement
- **WHEN** the terrain displays road or railway textures but local extrusions have yet to be constructed
- **THEN** curve inspection SHALL show the same bends without waiting for contact detection
- **AND** it SHALL retain the same cached paths inside and outside the local geometry radius
- **AND** inspecting these curves SHALL NOT wait for the background collider, contact or sharp outline stages

#### Scenario: Compare a curve with its collider
- **WHEN** the player presses F8 twice from normal view in full diagnostics
- **THEN** the first view SHALL show the original road and railway paths from the curve cache
- **AND** the next view SHALL show the elevated rectangular volumes and detected contacts derived from those paths at the same camera pose without rebuilding placement

### Requirement: Inspect the volumes and contacts actually tested
In full diagnostics the player SHALL be able to inspect the swept rectangular volumes immediately after intersection detection. The view SHALL show the full tested sections after cross-slope correction, terrain clearance and bridge elevation, before any intersection-driven adjustment. Roads, railways and detected hits SHALL have distinct colours identified in a legend.

#### Scenario: An approach is modified after detection
- **WHEN** a banked road meets a track and the approach is subsequently refitted to the railway
- **THEN** the view shows the original tested cross-sections and connecting edges, including the portions inside the crossing
- **AND** the hit markers correspond to the recorded contact locations before refitting, trimming, outline union or smoothing

#### Scenario: A bridge crosses a road near a real intersection
- **WHEN** two routes overlap only in plan beneath a raised span and other volumes physically intersect nearby
- **THEN** the separated crossing has no hit marker and the real contacts are marked on the participating sections
- **AND** isolated hits, self-intersections and sustained overlap intervals can be distinguished from untouched sections without losing the road and railway colours
