## ADDED Requirements

### Requirement: Continuous railway transitions
Railway alignments SHALL use smooth transitions into and out of bends with continuous position, tangent, grade, cant and curvature along ordinary running lines. A selected turnout path SHALL join with matching position, tangent, grade and cant at the common end. Smoothing SHALL preserve mapped connections, source order, vertical separation and the terrain-based formation.

#### Scenario: Railway services are disabled
- **WHEN** the original road and railway generator builds a railway with no train service or railway worker running
- **THEN** it produces the same smoothed alignment and gauge as a district with running trains

#### Scenario: An S-bend crosses a tile boundary
- **WHEN** a straight enters two opposing curves over a crest with tiles loaded in either order
- **THEN** the signed horizontal curvature passes smoothly from zero through each bend and back through zero between them
- **AND** one-sided positions, tangents, grade, cant and curvature match at ordinary joins, including the tile boundary

#### Scenario: A branch leaves a banked main line
- **WHEN** the turnout is traversed on either selected path in either direction
- **THEN** wheels experience no instantaneous step in height, heading or bank at the common end and the continuing main line keeps its alignment

### Requirement: Common track frame by distance
Railway geometry, points, platforms and wheel support SHALL use the same distance along the resolved three-dimensional alignment and the same perpendicular track plane at each position. The frame SHALL remain continuous through inflections, clipping, changes of sampling density and origin rebasing.

#### Scenario: Sample a graded bend from both directions
- **WHEN** the same physical station along the track is evaluated from opposite ends and on adjacent detail tiles
- **THEN** the centre, railhead elevations and physical running faces agree with consistent left and right reversal and no frame flip or distance reset

#### Scenario: A very tight mapped feature limits the fit
- **WHEN** a bend cannot safely carry the configured stock within the available corridor
- **THEN** the route remains represented with its source identity and constraints, and the affected movement is restricted without silently widening the gauge or joining nearby track
