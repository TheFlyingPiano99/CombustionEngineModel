# simulation-models Specification

## Purpose

Allow artists to edit workshop, vehicle, vegetation and inventory models in FBX while preserving their response to the simulation.

## Requirements

### Requirement: Preserve reference geometry

The exporter SHALL reproduce the original model parts, triangles, normals, colors and shader attributes in FBX.

#### Scenario: Round trip the reference models
- **WHEN** the exported assets are imported
- **THEN** their rest geometry and material attributes match the source, including transparent surfaces and vegetation attachments

### Requirement: Load replaceable assets

The renderer SHALL use the deployed FBX parts for stock model geometry and base colors.

#### Scenario: Replace an asset
- **WHEN** a compatible replacement changes a named part's shape or paint and the application restarts
- **THEN** the new shape or paint appears without recompiling the renderer

#### Scenario: Missing binding
- **WHEN** a required part is absent
- **THEN** loading reports the affected asset and part

### Requirement: Preserve simulated movement

The renderer SHALL pose the loaded parts from the current simulation state.

#### Scenario: Operate a vehicle
- **WHEN** a vehicle steers, crosses uneven terrain, rows or pays out its winch
- **THEN** the appropriate wheels, oars and drum follow their live positions and rotations

#### Scenario: Disturb vegetation
- **WHEN** wind or a collision deflects a tree or bush
- **THEN** its branches and leaves follow the same deformation with the root anchored

#### Scenario: Use equipment
- **WHEN** the lamp swings or the player opens the compass, unfolds the map or turns a page
- **THEN** the corresponding surfaces follow the simulated pivots and deformations and retain their shading or print
