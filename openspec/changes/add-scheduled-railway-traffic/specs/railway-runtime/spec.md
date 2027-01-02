## Purpose

Keep railway traffic responsive while trains cross streaming boundaries and compete with world generation for GPU time.

## ADDED Requirements

### Requirement: Distance-scaled railway simulation
Distant stock still within visual range SHALL use the simulator's directional vehicle billboard transition and cheaper dynamics and animation. Detail selection SHALL account for the nearest part of a long train. Operating times, path occupancy, braking, derailment state and cargo ownership SHALL remain valid across detail changes.

#### Scenario: The tail remains nearby
- **WHEN** a locomotive recedes beyond the billboard range while its rear wagons pass the camera
- **THEN** distant stock uses correctly oriented billboards while nearby wagons remain detailed and the whole consist follows the same route without missing or duplicated vehicles

#### Scenario: Return to a distant service
- **WHEN** the camera returns to a train that passed a station and turnout at low detail
- **THEN** the train retains its timing, vehicle order, wheel phase, loads and occupied sections without a position jump
- **AND** the distant run requires fewer dynamics updates and animated parts than a close run

### Requirement: One simulation point per train beyond visual range
Once a loaded train is wholly beyond visual range, the simulator SHALL continue its journey as one moving point on the shared rail network until it returns or its service ends. The point SHALL advance with simulation time, obey stops, departures, speed limits and movement authority, and retain the full train length for occupancy. Normal travel in this mode SHALL require no individual vehicle updates, rendering, plume generation or GPU uploads.

#### Scenario: An unseen train continues through unloaded scenery
- **WHEN** the camera moves away, the local geometry unloads and a loaded train traverses several connected rail intervals
- **THEN** exactly one simulation point advances for that train, stops at the scheduled platform, observes dwell and departs while the camera remains away
- **AND** measurements show no per-wagon integration, draw calls or dynamic uploads for the train during that interval

#### Scenario: A single point represents a long train
- **WHEN** the point passes a turnout and a level crossing while the rear of the train still occupies them
- **THEN** each remains protected until the full length clears it, and conflicting trains and road vehicles wait

#### Scenario: A train returns after an unseen reversal
- **WHEN** a service reverses at its terminus beyond visual range and any part of the train comes back into range
- **THEN** the same service appears exactly once at its current position and speed, with the correct leading end, vehicle order, cargo and selected track through each turnout
- **AND** repeated transitions do not reset the schedule or duplicate a stop

### Requirement: Dedicated train processing and GPU uploads
A dedicated railway worker SHALL handle train simulation, dynamic geometry and GPU uploads. The main and render threads SHALL consume complete compatible results without waiting for railway work. Uploads SHALL share immutable assets, batch changed data, respect bounded memory and protect in-flight resources.

#### Scenario: A transfer falls behind
- **WHEN** the GPU is busy while multiple trains, station tiles and plumes change
- **THEN** the renderer can reuse a compatible completed frame or omit stale visuals without waiting, reading partial data or overwriting resources still in use
- **AND** safety state continues to advance independently of visual uploads

#### Scenario: A region is replaced or the device is recreated
- **WHEN** outstanding railway work belongs to a previous world or device generation
- **THEN** stale results cannot appear in the new scene and resources are retired safely even on a device with a single graphics queue

### Requirement: Verifiable resource limits
The simulator SHALL report railway worker time, update counts, uploaded bytes, allocated capacity, dropped visual work and main and render thread costs by detail level against a repeatable train-free baseline.

#### Scenario: Repeat the same busy station pass
- **WHEN** a documented stress route is replayed with close and distant trains and delayed GPU completion
- **THEN** reports show bounded resource use, reduced distant processing and uploads, and zero main or render thread waits for railway simulation or upload completion during steady play

### Requirement: Railway pins on the field atlas
The atlas SHALL show one locomotive icon per active train and a distinct station icon per resolved station. Pins SHALL track their geographic positions independently of 3D detail and railway upload availability.

#### Scenario: An out-of-range train approaches a station
- **WHEN** a train advances as a simulation point or a visual update drops
- **THEN** its pin follows the service, and scheduled and matched stations remain pinned without duplicate platforms
- **AND** opening the atlas alone requires no train geometry or extra per-wagon simulation

#### Scenario: Inspect a busy platform
- **WHEN** the player pans or zooms the atlas with a train stopped at a station
- **THEN** the two icons remain distinguishable and the train remains selectable
- **AND** dragging the map or clicking a station alone never starts a train inspection

### Requirement: Read-only train inspection
Clicking a train pin SHALL lower the map and smoothly move the camera from the displayed pose to a view anchored to that train. Inspection SHALL leave timetable, dispatch and train controls under automatic operation.

#### Scenario: Follow a moving service
- **WHEN** the selected locomotive moves during the glide, turns, stops or reverses
- **THEN** the camera tracks its current pose continuously through arrival and follows the same locomotive afterward
- **AND** no driving, recovery, switch or boarding controls are offered or activated by inspection

#### Scenario: Release the anchor
- **WHEN** the player presses Escape during the glide or follow, or the selected service disappears
- **THEN** the camera stays at its current viewpoint in free flight and no other train is selected
