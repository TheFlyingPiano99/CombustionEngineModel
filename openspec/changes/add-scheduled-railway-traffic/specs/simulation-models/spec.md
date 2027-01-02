## ADDED Requirements

### Requirement: Complete editable railway FBX catalogue
Every authored railway visual asset SHALL ship as editable FBX and supply the geometry and appearance used during play. This includes the locomotive, every wagon, running gear, couplings, sleepers, switch levers and indicators, linkages, stations, platforms, signs, lamps, props and authored detail variants. Rail geometry SHALL be generated independently of the FBX catalogue. Billboard views SHALL derive from the loaded stock.

#### Scenario: Check an installed catalogue
- **WHEN** the installed railway asset inventory is validated
- **THEN** each entry resolves to an FBX file with the expected named parts, scale, local axes, paint, materials and movement or deformation bindings
- **AND** a missing file or required part is reported by name

#### Scenario: Edit a vehicle and a trackside model
- **WHEN** a compatible FBX replacement changes a wagon's paint, a lever's handle or a canopy's shape and the simulator restarts
- **THEN** the changes appear in the railway scene and applicable derived views without recompiling
- **AND** animated pivots, point travel, procedural alignment, standard gauge and live station lettering remain correct
