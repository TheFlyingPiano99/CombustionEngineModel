# Live simulation

## ADDED Requirements

### Requirement: Recoverable simulation faults
The live host SHALL contain a failed numerical interval at the last consistent boundary of the coupled group and keep controls available for recovery.

#### Scenario: An interval cannot be resolved
- **WHEN** an engine reports a failed simulation step during startup
- **THEN** the host pauses the affected group, reports the fault with replay inputs and offers a cold restart or exit
- **AND** the process remains responsive without a silent solver switch, partial physics update or repeated audio events

### Requirement: Simulation progress during slow frames
The running vehicle and engine SHALL advance together independently of presentation stalls while consuming time-stamped controls in order.

#### Scenario: Delay presentation
- **WHEN** a test blocks presentation for 100 ms during a timed starter and throttle replay with available simulation capacity
- **THEN** simulation advances during the delay and reaches the same physical state within declared tolerances at matching simulation times
- **AND** subsequent frames consume consistent snapshots without duplicate input or audio events

### Requirement: Sustained interactive performance
The Release build SHALL target steady frame delivery and sustain at least 60 presented FPS on average in each live reference driving and stand window at native fullscreen with active world systems. When work competes for time, real-time presentation and response SHALL take priority over maximum simulation accuracy.

#### Scenario: Measure each live workload
- **WHEN** the predictive T4 drives or the loaded workshop stand runs for three 120-second windows after a 30-second warm-up on the reference system
- **THEN** each window independently meets the frame target and ends within one active host interval of wall time with no skipped active time, growing backlog, unexpected device loss, crash or audio underrun
- **AND** the report includes frame p95 and p99, worst frame, simulation lag, solver, fidelity and input latency for each window

#### Scenario: Adapt to sustained load
- **WHEN** physics cost threatens frame deadlines or audio supply during interactive operation
- **THEN** the runtime adjusts eligible simulation fidelity within tested stability limits before allowing sustained frame stalls or audio starvation
- **AND** it records timing and fidelity changes, restores accuracy gradually when capacity returns and preserves coupled motion, conservation and solver identity
- **AND** protected qualification retains its specified full integration and separate pass criteria

#### Scenario: Prevent a misleading pass
- **WHEN** a run reduces display resolution, removes traffic, hides skipped time, uses untested fidelity settings or omits a required measurement
- **THEN** it cannot pass even if the average FPS reaches 60

### Requirement: Continuous engine audio
The runtime SHALL keep the playback buffer supplied during active sound and produce no audible clicks, gaps or pops caused by buffering, resampling, switching sources or changing simulation fidelity. Playback latency SHALL remain bounded.

#### Scenario: Start and drive under load
- **WHEN** a player enters the truck, cranks, accelerates and changes camera, or starts and loads the stand while rendering is busy
- **THEN** playback starts with a primed queue and records zero starvation events and zero device underruns from first playback through the end of the run
- **AND** recorded output remains continuous through frame delays and fidelity changes without artificial silence or growing audio lag

#### Scenario: Stop, switch and recover
- **WHEN** the player stops or switches engines, pauses and resumes, or recovers from graphics loss
- **THEN** ongoing audio remains continuous and intentional silence begins and ends smoothly without clicks, stale loops or repeated firing events

#### Scenario: Bridge a shortage of fresh exhaust samples
- **WHEN** the stand, a road vehicle or the launch cannot supply fresh exhaust samples before the next audio deadline
- **THEN** the audio system SHALL bridge the shortage using lightweight replay, count the bridged samples and return smoothly to fresh synthesis
- **AND** the bridge SHALL leave the simulation clock, gas state, fuel and shaft motion unchanged

#### Scenario: Repeat an uncontrolled engine recording
- **WHEN** playback reaches the end of a background engine recording
- **THEN** the longer recording loops smoothly without clipping, clicks or an abrupt gap

## MODIFIED Requirements

### Requirement: Protected engine scheduling
The runtime SHALL prioritize the active stand, all controlled engines and coupled groups over background work. Player-controlled engines SHALL use fresh gas integration. Only eligible independent background engines MAY reuse verified duct samples. Mechanically coupled groups and qualification runs SHALL use full integration.

#### Scenario: Interactive resolution follows measured cost
- **WHEN** an independent interactive engine repeatedly exceeds its budget
- **THEN** the scheduler enables progressive scaling by default down to two cells per duct
- **AND** resolution recovers with sustained spare capacity or immediately on a physical input change
- **AND** mechanically coupled groups and qualification runs retain their full mesh

#### Scenario: Interactive ticks follow measured cost
- **WHEN** a predictive road or flight engine repeatedly misses its interval budget
- **THEN** the interactive solver increases its physics tick within tested limits and shortens it when capacity returns
- **AND** time-stamped inputs, gas stability limits, combustion events and chassis or propeller exchanges remain on their physical timeline
- **AND** the runtime reports tick changes and remaining deficits while explicit qualification keeps its fixed step

#### Scenario: Replay steady gas exchange
- **WHEN** an eligible independent background engine has repeatable charge, pressure, combustion and speed at matching crank phases
- **THEN** it may replay duct behaviour while advancing combustion, shaft, fuel and energy on the live timeline
- **AND** it periodically resamples in full and abandons replay on disturbances or loss of agreement
- **AND** reports distinguish time spent replaying from full integration

#### Scenario: Engine shutdown in flight
- **WHEN** the pilot cuts fuel to one of four independently loaded engines
- **THEN** its propeller can back-drive that engine and its reaction is reported separately without cutting fuel to the other three

#### Scenario: Select the live T4 solver
- **WHEN** a driver starts a session or replaces the T4 in the vehicle bay
- **THEN** the truck runs its predictive OM 352 and identifies it on the driving HUD
- **AND** a cold restart assembles a fresh predictive engine

#### Scenario: Select a player engine
- **WHEN** a player selects a complete engine on the stand, drives a garage vehicle or operates a launch
- **THEN** the installation uses predictive physics without a legacy switch or a second running solver
- **AND** the same rule applies to a spawned launch and a refitted engine

#### Scenario: Predictive truck on its mounts
- **WHEN** a cold predictive OM 352 starts and drives the truck or is back-driven in gear
- **THEN** the truck uses the predictive crank and output shaft, integrated mount impulses and the resulting block pose on its chassis clock
- **AND** a single predictive drive owns shaft motion and electrical loads

#### Scenario: Tow a vehicle in gear
- **WHEN** a player tows an unoccupied vehicle with the engine off and its clutch engaged in gear
- **THEN** the driven engine remains physically coupled at full fidelity and contributes compression, pumping and friction resistance
