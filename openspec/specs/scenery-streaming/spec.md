# scenery-streaming Specification

## Purpose

Prepare map scenery while driving and retain coherent, unchanged results between updates.

## Requirements

### Requirement: Independent placement with shared dispatch
The system SHALL assign building and vegetation work to separate persistent worker threads. It SHALL use the route dispatch policy for building tiles, forest tiles, grass preparation blocks, sign tiles and crossing tiles. Each layer SHALL retain its own eligibility and ownership.

#### Scenario: Both layers are ready
- **WHEN** building and vegetation jobs become available together
- **THEN** each worker can claim its layer independently and use the latest camera priorities before claiming again
- **AND** a busy placement worker does not claim another layer's job or replace route inspection data

#### Scenario: Work finishes in a different order
- **WHEN** turning the camera changes tile processing order
- **THEN** identical inputs yield the same placement, collision ordering and duplicate resolution at tile seams

#### Scenario: A snapshot is superseded or fails
- **WHEN** placement is cancelled or either worker fails
- **THEN** the system retains compatible published terrain and scenery and releases borrowed inputs only after both workers finish

### Requirement: Reuse valid scenery between frames
The renderer SHALL reuse valid detail decisions and unchanged instance blocks. It SHALL preserve the configured distance transitions within the near mesh limit, terrain support, visibility, moving objects and caster coverage.

#### Scenario: Approach the transition
- **WHEN** small camera movements or a change of quality reach a mesh or card boundary
- **THEN** the next selection matches a fresh evaluation at the same camera and settings

#### Scenario: Terrain changes
- **WHEN** an elevation update moves a supported building or tree
- **THEN** the next selection uses the updated support and detail distances

#### Scenario: A skyline tile arrives
- **WHEN** a building changes within reserved space and the vegetation view, lighting and terrain remain valid
- **THEN** the forest keeps its selection and unchanged vegetation blocks require no transfer

#### Scenario: A model exceeds reserved space
- **WHEN** model growth requires a new instance layout
- **THEN** all live draws and shadow prefixes address their current data before rendering resumes

### Requirement: Limit the far colour pass to terrain and billboards
The renderer SHALL draw only terrain with its mapped water and billboard representations in the far colour pass. It SHALL retain cloud shadows on these surfaces without additional shadow samples, grids or passes. The near colour pass SHALL retain its lighting and geometry shadow calculations.

#### Scenario: An object approaches the near depth limit
- **WHEN** a configured or adaptive mesh transition would extend beyond the active near frustum
- **THEN** the renderer switches buildings, vegetation, vehicles and roadside objects to their billboard representations before the split
- **AND** cards straddling the boundary remain visible across both bands without submitting solid meshes, individual leaves, particles or glass to the far pass

#### Scenario: Sunlight and local lights reach distant scenery
- **WHEN** the far colour pass shades terrain or a billboard
- **THEN** the renderer applies cloud attenuation and skips cascaded, local light and canopy self-shadow lookups
- **AND** the far colour filter does not suppress near-pass shadow casters
