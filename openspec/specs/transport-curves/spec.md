# transport-curves Specification

## Purpose

Place roads and railway formations on the simulator’s existing terrain geometry with continuous curves that clear obstacles before connections are evaluated.

## Requirements

### Requirement: Reuse the existing terrain geometry
Road and railway placement SHALL use the existing terrain geometry for the corresponding scene revision as its sole ground reference for heights, normals and clearance. It SHALL leave terrain vertices and topology unchanged and SHALL NOT independently subdivide terrain or reconstruct a ground surface from elevation samples.

#### Scenario: An approach crosses a terrain detail boundary
- **WHEN** a route spans the fine terrain mesh and its connection to the outer mesh
- **THEN** ground queries and full-width clearance checks use the same triangles that represent the ground there, including the connecting triangles
- **AND** refining the route or pavement leaves the terrain subdivision and elevations unchanged

### Requirement: Match network detail to loaded terrain elevation
The generator SHALL request and use the highest native road and railway network LOD only where the corresponding high-detail terrain elevation is already loaded. Within eligible coverage it SHALL select the finest available native vectors for each network. Enlarging a coarser tile SHALL NOT count as higher source detail.

#### Scenario: Detailed vectors are cached before elevation arrives
- **WHEN** fine elevation is pending or unavailable for an area, even if its finest network vectors are cached
- **THEN** the generator neither requests nor uses the highest road or railway LOD there
- **AND** coarser coverage remains available without forcing terrain downloads or subdivision

#### Scenario: Detailed network features are absent from the general map
- **WHEN** high-detail elevation is loaded and a finer road source contains a side street and a finer railway source contains a turnout missing from the general map
- **THEN** generation uses both detailed alignments and their attributes even if the finest available road and railway levels differ
- **AND** changing only display detail leaves the selected source geometry and connectivity unchanged

#### Scenario: Only cached sources are accessible
- **WHEN** high-detail elevation is already loaded for an area with multiple cached network LODs and the provider is unavailable
- **THEN** generation uses the finest valid cached coverage for each network without duplicating features from coarser levels

### Requirement: Preserve source route geometry
The system SHALL trace continuous curves from online or cached vector ways, retaining route type, width, direction, bridge and vertical ordering information.

#### Scenario: An alignment crosses a tile edge
- **WHEN** a way spans adjoining tiles loaded in either order
- **THEN** the common source continuation appears once with a continuous tangent and matching terrain heights at the seam
- **AND** the route uses the terrain system’s existing elevations on both sides of the seam

#### Scenario: Separate endpoints lie close together
- **WHEN** two unrelated road ends nearly meet
- **THEN** their horizontal endpoints remain at the mapped positions and proximity alone creates no connection

### Requirement: Orient the full width of each route
Each curve SHALL have a smooth unit up-vector perpendicular to its tangent, derived from the terrain normal. The system SHALL rotate that vector about the tangent only as far as necessary to enforce the independently configurable road and railway cross-slope limits.

#### Scenario: Routes traverse a side slope
- **WHEN** a road and a track climb a bank exceeding one or both limits
- **THEN** each retains its physical width measured across the tilted ribbon and the nearest permitted cross-slope
- **AND** the climb remains unchanged by the cross-slope correction

### Requirement: Lift clipping ribbons locally
The system SHALL determine the minimum vertical correction for each terrain penetration across the full ribbon. The correction SHALL clear the obstruction and ease smoothly back to zero at a configurable distance along the curve, initially 5 m.

#### Scenario: A ridge hits only one edge between samples
- **WHEN** a terrain triangle penetrates one side while the centreline is clear
- **THEN** the entire affected cross-section clears the terrain and the measured ground stays fixed
- **AND** the isolated correction contributes zero at and beyond the configured reach

### Requirement: Elevate spans before intersection detection
The system SHALL elevate identified overpasses, mapped bridges, routes wholly or partially over water and crossings of pronounced terrain dips before looking for contacts. It SHALL distinguish bridge spans and ramps from ground sections and keep continuous height and tangent at every transition.

The system SHALL provide separate minimum horizontal approach runs for short and long spans and independent peak slope limits for road and rail approaches, measured as absolute rise per horizontal metre.

#### Scenario: Tune one mode’s bridge approach
- **WHEN** the player changes the railway approach slope in F8
- **THEN** the railway profile uses the new limit and the road limit stays unchanged
- **AND** ordinary grades and independent road spans retain their previous results

#### Scenario: Reduce the maximum approach slope
- **WHEN** a lower slope setting requires more run and the connected approach has sufficient length
- **THEN** the system lengthens the transition on that side until its peak slope meets the setting
- **AND** the deck keeps its clearance and joins the approach smoothly
- **AND** insufficient available length alone never discards a curve or contact

#### Scenario: A short crossing lies beside a wide crossing
- **WHEN** water spans fall on different sides of the configured short-span range
- **THEN** the short span arches with reduced clearance to limit approach steepness
- **AND** the wide span has a level central profile meeting the configured navigation clearance and smooth S-shaped approaches

#### Scenario: Several branches meet over water
- **WHEN** a tagged approach and a partial water span join the same bridge at a shore
- **THEN** they reach the same local deck elevation without a second rise or overshoot
- **AND** the overhanging section remains elevated even without a far bank

#### Scenario: A tagged overpass crosses dry land
- **WHEN** equivalent tagged and water-derived spans have matching lengths and approach elevations
- **THEN** they use the same height profile subject to the applicable clearance constraints
- **AND** both ramp ends join their continuations without any part of the road width going underground

#### Scenario: A deep narrow valley interrupts the route
- **WHEN** a dry depression meets the configured valley criterion
- **THEN** a bridge carries the route across the dip with a level span and continuous approaches
- **AND** ordinary rolling terrain outside that criterion retains its longitudinal profile
