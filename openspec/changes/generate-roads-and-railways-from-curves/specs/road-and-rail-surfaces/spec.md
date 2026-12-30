# Spec Delta

## Purpose

Give vehicles and scenery one continuous surface through ordinary roads, complex junctions, railways and bridges.

## ADDED Requirements

### Requirement: Preserve geometry without rejection rules at every stage
The system SHALL carry every road, railway and physical contact through curve fitting, intersection handling, both Boolean unions, height assignment, triangulation, rendering, vehicle support and routing. No stage SHALL introduce rejection rules. The system SHALL resolve numerical discrepancies, ambiguous attribution and missing edge references locally without discarding geometry, cancelling a region or changing connectivity. Diagnostics SHALL NOT determine acceptance.

#### Scenario: An outline edge has no exact source match
- **WHEN** a sharp or rounded boundary contains an edge whose midpoint cannot be matched to a ribbon edge within a numerical tolerance
- **THEN** the complete boundary remains available in F8 and the system recovers its contributors from the same connected surface and level
- **AND** height assignment and triangulation continue with the same footprint and contacts

#### Scenario: Local interpolation weights vanish
- **WHEN** a boundary sample has no positive weight within the blending radius
- **THEN** the system derives a finite height from that surface without borrowing from a different level or creating a connection
- **AND** the radius controls blending only and cannot remove a point or fail the outline

### Requirement: Replace all high-detail pavement paths
All high-detail pavement SHALL come from the resolved curve outlines and their continuous surface, including single routes, junctions, approaches, ramps and decks. Independent road strips, junction caps and bridge tops SHALL NOT supply competing pavement or contact surfaces.

#### Scenario: Drive from a street through a fork onto a bridge
- **WHEN** wheels cross each boundary between the street, fork, ramp and deck
- **THEN** each supported position on that level has one wearing surface shared by drawing and wheel contact
- **AND** there are no uncovered seams, duplicate faces or abrupt height changes at the boundaries

### Requirement: Merge only eligible planar footprints
The system SHALL form road bodies and railway embankments from the full-width ribbons after approach resolution. For authorized contacts, planar union SHALL ignore residual height differences. Separate levels SHALL retain independent outlines even when connected elsewhere.

#### Scenario: A loop returns above a dense junction
- **WHEN** the lower approaches intersect and the returning branch passes overhead
- **THEN** the lower approaches form one outline and the overhead branch remains separate at that location
- **AND** enclosed traffic islands and unrelated gaps remain open

### Requirement: Round corners without narrowing the surface
The finished outline SHALL contain the full sharp union. Corner rounding SHALL use configurable outward growth or curvature reduction, measured along the continuous outline. It SHALL move or replace affected intermediate vertices without reducing pavement width. Smoothing SHALL be independent of redundant samples.

#### Scenario: An acute side road meets a wide street
- **WHEN** the sharp outline is rounded
- **THEN** the inside turn has a smooth boundary and every point of the original footprint remains inside or on the new boundary
- **AND** rounding alone creates no connection or obstruction across an unrelated opening

#### Scenario: An approach is sampled more densely
- **WHEN** intermediate points are added without changing the approach shape
- **THEN** the rounded portion spans the same physical distance and contains no remnant of the original sharp corner

### Requirement: Merge rounded growth only within existing connections
After rounding, the system SHALL perform a second Boolean union separately within each previously connected local part and level. The result MAY close internal gaps and SHALL NOT connect previously unconnected segments or alter routing. The rounded inspection view, height calculation and triangulation SHALL use the same final loops.

#### Scenario: Growth closes a small enclosed gap
- **WHEN** additions inside one connected junction cover an enclosed gap
- **THEN** the merged surface has no internal seam or residual hole there and preserves any remaining open island

#### Scenario: Independently rounded segments would touch
- **WHEN** a disconnected approach lies inside the growth distance, including inside an enclosed gap
- **THEN** a gap remains between their boundaries and no new surface or routing connection appears
- **AND** separate levels remain independent even if a distant ramp links them

### Requirement: Interpolate the boundary before solving the interior
Outline heights SHALL blend the heights of the contributing resolved ribbon edges over a configurable neighbourhood, initially 5 m, with a continuous falloff to zero. This applies to newly rounded portions and nearby intersections on the same surface.

#### Scenario: Two turns occupy overlapping neighbourhoods
- **WHEN** an outline point has contributors from both junctions
- **THEN** the height reflects both sets of edges, changes continuously as one leaves the neighbourhood and excludes edges from other levels
- **AND** changing the order or sampling density of an unchanged curve does not give it additional influence

### Requirement: Construct balanced pavement without iterative refinement
Each generation stage SHALL use a single forward pass without iterative geometric refinement or height relaxation. Corner growth alone MAY use a small fixed number of steps. Interior triangle spacing SHALL remain balanced away from required constraints. Validation SHALL NOT start a refinement loop.

#### Scenario: A densely sampled curve joins a wide open area
- **WHEN** the finished perimeter is triangulated and the heights are assigned
- **THEN** boundary density does not produce clusters of small triangles in open pavement and the surface is constructed without repeated subdivision or iterative height updates

### Requirement: Span each outline with a smooth triangulated surface
The surface SHALL interpolate the prescribed boundary heights through the interior like a stretched membrane. It SHALL preserve the resolved approaches, terrain clearance, bank and railway constraints. Adjacent triangles SHALL share continuous edges and smoothly varying orientation.

#### Scenario: A sloping junction has coplanar boundary data
- **WHEN** the boundary, approaches and any internal constraints lie on one plane above terrain
- **THEN** the triangulation reproduces that plane throughout the junction, including across alternate triangulations

#### Scenario: A junction has uneven approaches
- **WHEN** several noncoplanar roads meet around an island
- **THEN** the interior blends their heights without independent overlapping strips, artificial ridges or gaps
- **AND** the surface matches every boundary loop and stays above the ground even inside triangles

### Requirement: Place road and rail details on the solved surface
Road markings SHALL follow their respective lanes. Railway sleepers and rails SHALL sit on the solved formation at the specified gauge. Running rails SHALL join through turnouts and remain embedded at road crossings with railway height and orientation taking priority.

#### Scenario: A turnout leads into a level crossing
- **WHEN** two rail pairs converge onto the through track and cross the road
- **THEN** a single running pair continues, sleepers bear on the formation and the road meets the rail heads without a wheel step
- **AND** no road fill or marking obscures the running rails

### Requirement: Support exposed edges and protect elevated roads
Exposed sections SHALL receive a continuous foundation or supporting pillars appropriate to the span. Bridge structure SHALL follow the continuous surface. Exposed road boundaries at least 0.5 m above local ground SHALL receive railings that leave connected approaches open.

#### Scenario: A ramp branches beside a river
- **WHEN** the exposed edge climbs from below 0.5 m to the threshold and a branch joins the deck
- **THEN** the railing starts at the threshold and follows only the outer boundary, with no barrier across the opening
- **AND** the edge has foundation or bridge support through the transition without obstructing the passage beneath

### Requirement: Compare the unified outlines before and after rounding
The player SHALL be able to select separate sharp and rounded outline views for road bodies and railway formations. Each view SHALL show the continuous boundary loops of its own stage, including holes and separate levels, without obscuring them with finished surfaces or internal seams between merged ribbons.

#### Scenario: A fork surrounds a traffic island
- **WHEN** the player switches from sharp to rounded outlines at the same camera pose
- **THEN** the first view traces the immediate planar union and the second traces the final loops after corner growth and the second Boolean union
- **AND** the player can compare corner growth, the open island and the uninterrupted outer perimeter without changing the generated road

### Requirement: Inspect the triangulated fill
The player SHALL be able to select a fill view showing the actual surface triangles at their solved heights with visible edges and a distinguishable face interior. It SHALL preserve holes, shared boundaries and separate levels without decorative geometry hiding the triangulation.

#### Scenario: Inspect a sloping junction from above and beside it
- **WHEN** the player selects the fill view and moves the camera
- **THEN** the displayed vertices, edges and faces correspond to the solved mesh used for pavement or formation at that location
- **AND** the view reveals internal diagonals, changes in elevation and the absence of faces across holes

#### Scenario: Return to ordinary rendering
- **WHEN** the player cycles through the four inspection modes and exits inspection
- **THEN** the active stage is identified during inspection and ordinary rendering resumes without debug geometry
- **AND** changing modes preserves the camera pose, simulation, contact data and routing for the same scene revision
