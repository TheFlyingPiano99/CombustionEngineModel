## Purpose

Generate reusable continuous smoke and steam clouds from moving or stationary sources at bounded simulation and rendering cost.

## ADDED Requirements

### Requirement: Continuous particle-driven surface
A sustained source SHALL produce a connected triangulated surface following particle motion, with buoyancy, wind, expansion, turbulent variation and fading. Smoke and steam properties SHALL be configurable independently of any vehicle. Geometry and simulation cost SHALL be bounded per active emitter.

#### Scenario: An accelerating engine in crosswind
- **WHEN** a locomotive accelerates under sustained high steam output in cool air
- **THEN** a long, predominantly white rolling plume extends several locomotive lengths behind it, rises and drifts with the wind, with no gaps, detached puffs or exposed particle sprites
- **AND** emitted vapour remains in world space when the engine turns or the world origin changes

#### Scenario: Reuse on a stationary chimney
- **WHEN** a stationary source supplies darker smoke and its own temperature, emission and wind inputs
- **THEN** the same generator creates a continuous drifting cloud without train state and retires it after emission stops

### Requirement: Engine-dependent steam and smoke
Stack flow, colour and density SHALL respond to firing, combustion, steam consumption and exhaust beats. Cylinder drain or relief jets SHALL follow valve phase, pressure and open state at the relevant cylinder ends. Boiler safety discharge SHALL follow its own pressure threshold and reseating cycle.

#### Scenario: Pull away and coast
- **WHEN** the driver opens the regulator with cylinder drains open and then closes the drains and coasts
- **THEN** alternating end jets coincide with the corresponding piston cycles and cease on closure, while stack exhaust diminishes and residual fire smoke evolves independently

#### Scenario: Safety valve lifts at rest
- **WHEN** boiler pressure rises through the lift setting while the wheels are stationary
- **THEN** a separate discharge continues until reseating without inventing motion-driven cylinder beats

### Requirement: Continuous distant plume
At reduced detail within visual range the cloud SHALL use fewer simulated samples and triangles while preserving a connected surface, wind direction, approximate length, appearance and emission history.

#### Scenario: Cross a detail boundary during a sustained exhaust
- **WHEN** the observer recedes and then returns
- **THEN** the plume remains continuous without a restart, a visible split or a switch to flat smoke cards
- **AND** measured active sample and triangle counts decrease at distance
