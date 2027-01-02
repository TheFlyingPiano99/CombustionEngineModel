# Route streaming

## MODIFIED Requirements

### Requirement: Upload geometry independently of rendering
Three dedicated upload lanes SHALL share the geometry workers' distance-band scheduling routine, select geometry and compact detail instances, allocate and populate fresh Vulkan buffers for district publication, individual geometry tiles and camera motion. Rendering and physics SHALL continue without waiting for this work. The uploader SHALL NOT write a live buffer or access the renderer's command pool or queue.

#### Scenario: Inspect GPU tiles independently of generation
- **WHEN** GPU upload status is active in either build
- **THEN** the normal scene SHALL retain its camera, geometry, paint and wheel support
- **AND** the 750 m tile map SHALL show available sources in grey, claimed uploads in orange and completed GPU coverage in green on the 100 m grid
- **AND** hollow cells SHALL have no known eligible upload and SHALL NOT affect the counters
- **AND** an eligible replacement SHALL take precedence over a previously uploaded marker for the same tile

#### Scenario: Edit placement over a resident district
- **WHEN** a valid F8 parameter changes without moving the camera
- **THEN** the affected stages SHALL recompute and reuse compatible upstream data
- **AND** new cells and district revisions in the draw disk SHALL become eligible for upload even under existing coverage from different settings
- **AND** old settings SHALL NOT overwrite a newer revision when a late transfer completes
- **AND** the previous visible mesh SHALL remain usable until the replacement publishes with the corresponding texture cuts and wheel support

#### Scenario: Adjust a bridge profile
- **WHEN** short or long bridge height changes
- **THEN** step 8 SHALL apply the requested clearance to the respective arched or long span without changing the girder thickness or the other clearance
- **AND** the system SHALL refit the affected approaches and preserve shared deck constraints

#### Scenario: Several cells become available together
- **WHEN** an upload lane becomes free
- **THEN** it SHALL atomically claim the highest-ranked eligible unclaimed source for the latest camera view and MAY complete out of order
- **AND** a lane SHALL be able to claim another eligible source without waiting for rendering or physics

#### Scenario: Unload a GPU allocation
- **WHEN** a resident source lies wholly outside the 750 m disk or beyond the camera far clipping plane, a current mesh fully covers it or its revision is superseded
- **THEN** the renderer SHALL free the GPU cache slot and retire its buffer after the last frame fence
- **AND** a tile crossing the plane SHALL remain eligible, including when its centre lies beyond the plane
- **AND** the same range check SHALL exclude obsolete claims and prevent late transfers from filling released slots
- **AND** coverage and drawing SHALL include the same GPU-resident sources
- **AND** a GPU budget shortage by itself SHALL NOT evict CPU geometry, wheel support or intermediate worker results

#### Scenario: Return to a cached CPU tile after GPU retirement
- **WHEN** a camera returns to an area whose GPU buffer was retired while the CPU geometry remained cached
- **THEN** the renderer SHALL offer the retained source for upload without regenerating the tile
- **AND** a cached source or an empty GPU slot alone SHALL NOT suppress curved terrain paint
- **AND** only drawable owners SHALL occupy the 256 GPU coverage entries

#### Scenario: The camera moves during an upload
- **WHEN** a transfer is running and the camera moves repeatedly
- **THEN** the renderer SHALL keep drawing compatible published geometry and poll without waiting
- **AND** the next selection SHALL use the latest camera position without replaying intermediate camera movements
- **AND** the worker SHALL keep rail and bridge details compact outside the selected disk without changing spacing or appearance

#### Scenario: Render fitted sleepers
- **WHEN** a railway tile is cached and selected for rendering
- **THEN** its sleeper sections SHALL retain the fitted corner positions and material as instance records on CPU and GPU
- **AND** the colour pass SHALL generate the fitted faces with the original winding and retain normal shadow reception, and sleepers SHALL NOT cast directional or local shadows
- **AND** camera movement or a tile boundary SHALL NOT reset spacing, shift a rail seat or create a second expanded copy per sleeper

#### Scenario: A transfer completes or fails
- **WHEN** an upload finishes
- **THEN** the renderer SHALL verify the source is still applicable and swap complete buffers only after the previous frame fence signals
- **AND** publication SHALL keep texture cuts, contact and rendering synchronized
- **AND** an obsolete transfer or insufficient memory SHALL preserve the previous compatible result
- **AND** the worker SHALL stop before teardown of the Vulkan device
