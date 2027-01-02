# shadow-scheduling Specification

## Purpose

Keep local shadows useful in scenes with many lights while bounding depth rendering and preserving valid shadows during motion and streaming.

## Requirements

### Requirement: Select local shadows by potential receiver coverage

The renderer SHALL use conservative light influence and the rendered view to exclude local maps with no possible receiver. Only eligible, contributing lights with a valid shadow assignment SHALL sample local shadow maps. Off-screen casters capable of shadowing a visible receiver SHALL remain eligible.

#### Scenario: An off-screen lamp illuminates a visible wall

- **WHEN** a spotlight outside the camera frustum reaches a visible wall through a caster outside the view
- **THEN** the light remains eligible and its shadow map includes the caster when funded

#### Scenario: The light volume misses the view

- **WHEN** an eligible source cannot reach any visible receiver, including transparent surfaces
- **THEN** it requires no depth update or shadow lookup for this view

### Requirement: Bound local shadow cost independently

The renderer SHALL respect configured memory, face and texel update budgets and device limits. It SHALL allocate complete shadow groups with stable priorities and preserve existing distance fades. A denied group SHALL continue to illuminate receivers with the same direct light parameters and no invalid shadow samples.

#### Scenario: Competing groups exceed the budget

- **WHEN** nearby lamps compete for fewer updates than requested
- **THEN** the scheduler favors higher-priority visible groups, resolves ties consistently and reports the chosen, reused and denied work
- **AND** repeated identical frames cause no assignment churn

#### Scenario: Only five faces fit

- **WHEN** an uncached point lantern requests six faces with budget for five
- **THEN** it remains a single unshadowed source without a partial cube or a sample of an old assignment

#### Scenario: Many traffic lamps are visible

- **WHEN** 750 AI cars supply 4,500 active lights within range
- **THEN** their lights remain eligible for direct illumination without allocating shadow maps or displacing shadowed lamps

### Requirement: Reuse only valid shadow content

The renderer SHALL reuse unchanged local depth maps while their assignment, projection, caster set and depth-affecting inputs remain valid. Changed or uncertain content SHALL be refreshed before sampling or rendered without that shadow. Updating one allocation SHALL preserve other valid allocations.

#### Scenario: A neighbour shares a layer

- **WHEN** two lanterns share a layer and only one has moved
- **THEN** the unchanged lantern retains its depth content and the moved one uses a refreshed map or direct lighting alone

#### Scenario: A caster enters or leaves

- **WHEN** a streamed mesh arrives, retires, moves or changes deformation or alpha coverage in a shadow volume
- **THEN** affected maps cease to be reusable before the changed frame is shaded
- **AND** a missing update budget never causes an old silhouette to persist

#### Scenario: A slot changes hands

- **WHEN** a slot is reassigned, its backing storage is replaced or the device or coordinate frame changes
- **THEN** no previous occupant's depth can affect the new view

### Requirement: Preserve directional shadows independently

The active Sun or Moon SHALL retain its directional cascades and cloud attenuation independently of local shadow admission.

#### Scenario: Local budget is zero

- **WHEN** the local shadow budget is exhausted or disabled during a day to night transition
- **THEN** the active directional light still casts its cascaded shadows with cloud attenuation and no local light samples an unfunded map

#### Scenario: Change the outdoor performance target

- **WHEN** the selected frame-rate target rises above 60 FPS
- **THEN** the outer directional shadow fade changes from 480–600 m to 192–240 m and cached caster selections are invalidated
- **AND** the 24 m and 120 m ranges, off-screen caster padding and cloud attenuation remain unchanged

#### Scenario: Restore the longer shadow range

- **WHEN** the selected target returns to 60 FPS or below
- **THEN** the outer range returns to 600 m and the renderer refreshes its caster selection before drawing

### Requirement: Exclude ground routes from shadow casting

The renderer SHALL omit railway sleepers, clips, ground-level road and railway surfaces, paint and ground-level rails from directional and local shadow maps. Their colour rendering, shadow reception and wheel support SHALL remain unchanged. Terrain, elevated structures and trains SHALL retain their existing shadow eligibility.

#### Scenario: An elevated railway crosses a ground road

- **WHEN** a light sees a tile containing a road at grade, a railway deck, rails, sleepers and supports
- **THEN** the deck, raised rails and supports remain eligible to cast shadows
- **AND** the ground road and sleepers cast none, including the sleepers on the deck
- **AND** a passing vehicle or the bridge can still shadow the ground road

#### Scenario: A route upload moves across the camera boundary

- **WHEN** a refreshed upload clips an at-grade track and a raised span to a different subset of the same tile
- **THEN** the surviving elevated geometry retains its correct shadow ranges
- **AND** an entirely ground-level range with no raised objects contributes no route draws to any shadow map
