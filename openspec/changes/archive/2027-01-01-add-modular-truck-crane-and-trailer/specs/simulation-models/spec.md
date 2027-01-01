# Spec Delta

## ADDED Requirements

### Requirement: Supply an independent tagged crane FBX
The crane SHALL ship as a standalone editable `assets/models/truck-crane.fbx`. Each required mesh SHALL have a unique case-sensitive name and an identical `SimulationPart` property, preserving normals, linear `Paint` and `ShaderAndBinding`. Missing, duplicate or inconsistent bindings SHALL report the file and offending tag.

#### Scenario: Check the complete crane
- **WHEN** an artist imports the supplied crane asset or checks an installed copy
- **THEN** it contains `Base`, `Turntable`, `SlewPinion`, `Boom`, `ElevationGear`, `Extension`, `ExtensionPinion`, `Drum`, `BrakeLever`, `Wrap`, `GuideSheave`, `TipSheave`, `Cable`, `HookBlock`, `Hook` and `Latch` as independently addressable meshes
- **AND** the assembled crane is absent from the permanent truck body

#### Scenario: Edit and reload one part
- **WHEN** an artist changes the boom paint or hook profile while preserving its bindings and restarts the simulator
- **THEN** the edited part appears on the mounted crane and continues to follow the same physical joint

#### Scenario: Reject an incompatible export
- **WHEN** a crane is missing `TipSheave`, repeats `Drum` or has a hook property inconsistent with its mesh name
- **THEN** the asset check identifies `truck-crane.fbx` and the affected binding before operation

### Requirement: Animate crane parts from live motion
The crane's rigid parts SHALL follow their own physical pivots, gear ratios and stroke limits. The cable SHALL follow the moving guides and simulated line to the hook. Brake, spooling, latch and hook movement SHALL reflect actual state, including holding, swinging, attaching and releasing.

#### Scenario: Run all motions together
- **WHEN** the truck is banked and the operator turns, raises and extends the boom while winding the cable
- **THEN** the base stays bolted to the chassis, the gears turn with their driven joints, the extension slides inside the boom and the sheaves remain seated on their shafts
- **AND** the rope stays in contact with the drum and guides and ends at the swinging hook block

#### Scenario: Stop, latch and reverse
- **WHEN** the operator stops the drum, attaches the hook, pays out and then detaches
- **THEN** the brake lever changes position, the latch closes and reopens, and drum and pulley rotations follow the signed rope travel without phase jumps

### Requirement: Match the truck's construction and visual detail
The timber bed, crane, towbar and trailer SHALL be original interwar designs matching the T4's scale, painted metal, shaded wood and mechanical detail. The T4's towbar SHALL be part of `truck.fbx`. The trailer SHALL have its own editable FBX with moving coupling, support leg, axle, suspension and wheels.

#### Scenario: Inspect a refit from the rear and below
- **WHEN** the player compares the timber, bare and crane variants
- **THEN** visible rails, fasteners, brackets and crossmembers connect the chosen body to the frame with no floating stakes, hidden bed fragments or overlapping panels
- **AND** the pintle, rear winch and lamps have clear mountings in every configuration

#### Scenario: Inspect the trailer under load
- **WHEN** the player couples, turns and drives over a bump
- **THEN** the pintle and drawbar eye stay aligned, the leg folds clear, the wheels roll and the spring and damper attachments follow the working axle
- **AND** distance changes preserve the correct equipment silhouette without a phantom bed

### Requirement: Support the running boards and route the exhaust
The T4 SHALL retain three reinforced steel channels per running board on the permanent chassis. Bolt heads on the truck, crane and trailer SHALL be steel grey. The exhaust SHALL have rounded, continuous bends with open matching joints and clearance from the frame, running boards and engine housing.

#### Scenario: Inspect either step from below
- **WHEN** the player changes the rear equipment and views the truck from below
- **THEN** each of the six brackets meets its rail and step through a mounting plate, triangular web and bolted channel
- **AND** the exhaust, cab floor and recovery fittings remain clear of the supports

#### Scenario: Move the engine on its mounts
- **WHEN** a collector moves with the engine
- **THEN** its downpipe follows it without separating at the straight pipe or moving the smoke outlet
