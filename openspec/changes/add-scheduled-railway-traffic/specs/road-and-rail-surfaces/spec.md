## ADDED Requirements

### Requirement: Procedural running and turnout rails
The simulator SHALL generate rail profiles, running rails, stock rails, movable blades, closure rails, frogs and check rails directly from the resolved alignment and point state without FBX rail meshes or profile assets. Adjacent FBX sleepers and mechanisms SHALL fit the generated rails.

#### Scenario: Build a curved turnout with no rail model files
- **WHEN** a new track alignment streams in and the points move from normal to reverse
- **THEN** the complete steel geometry follows the curves and the selected running path remains correctly gauged without loading any rail mesh or profile from FBX
- **AND** replacing the lever or sleeper model cannot alter the generated rail geometry

### Requirement: Preserve standard gauge on the finished track
Standard-gauge railway running faces SHALL be 1,435 mm apart in the local track plane perpendicular to travel, measured between the inner gauge faces. The finished detailed mesh SHALL stay within 1 mm of this nominal separation, including between successive cross-sections. Banking, bends, grade, clipping and contact adjustments SHALL preserve that separation.

#### Scenario: Measure curved track on the finished mesh
- **WHEN** a gauge is placed at vertices and intermediate positions along a banked S-bend, a seam, a bridge and a flush road crossing
- **THEN** the inner faces measure 1,435 mm apart within the mesh tolerance and each follows the intended curve without a visible kink, gap or overlap
- **AND** neither railhead width nor horizontal projection changes the measurement

#### Scenario: Check both settings of the points
- **WHEN** a gauge follows each seated route from the common track through the switch and frog
- **THEN** that route retains nominal gauge within tolerance, using the continuation of its running faces across intentional flangeway gaps
- **AND** the open blade and check rails allow wheel flange passage without becoming an extra running pair

### Requirement: Turnout hardware fits the procedural rails
Each resolved turnout SHALL provide aligned stock rails, movable tapered blades, closure rails, frog, check rails, extended sleepers, tie bar, manual lever and a mechanical route indicator. Hardware SHALL follow the solved track frame, share common steel and sleepers once and clear the vehicle envelope through either throw.

#### Scenario: Inspect a turnout split across a streaming edge
- **WHEN** adjacent detailed tiles containing a turnout load in reverse order and the switch is operated
- **THEN** one set of hardware remains attached to the railheads and formation, the closed blade seats against its stock rail and the lever, linkage and target agree with the blade travel
- **AND** there are no duplicate rails through the common lead, missing sleepers at the seam or detached parts
