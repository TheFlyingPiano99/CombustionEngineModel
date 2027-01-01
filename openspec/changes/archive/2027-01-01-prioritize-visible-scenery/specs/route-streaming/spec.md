# Route streaming

## MODIFIED Requirements

### Requirement: Wait only for upstream results that can affect the job
Outline and geometry jobs SHALL wait only for compatible upstream results that can affect their output, including shared seams, junctions, approaches and coupled surface constraints. Unrelated jobs in the same district, camera window or batch SHALL NOT delay processing or cache publication.

The camera window (a 750 m horizontal disk at request time) SHALL define coverage only.

#### Scenario: Coordinated display
- **WHEN** local geometry has been cached
- **THEN** the renderer MAY coordinate its upload with matching paint and wheel support

#### Scenario: A combined surface uses a prepared sheet
- **WHEN** a full diagnostic build's cached sheet matches the terrain, refinement, ordered boundary heights and constraints of a requested sheet
- **THEN** the geometry worker SHALL reuse its topology and terrain-cleared mesh
- **AND** a different cut or changed constraint SHALL prevent reuse of that sheet

#### Scenario: A required input becomes available
- **WHEN** the last required upstream result publishes at a compatible revision
- **THEN** the job SHALL enter shared distance-band selection without waiting for a render or physics tick

#### Scenario: An unfinished western outline does not block eastern geometry
- **GIVEN** all rounded outlines needed by an eastern geometry tile are cached and compatible
- **AND** an unrelated western outline in the same camera window is still processing
- **WHEN** a geometry worker becomes free and the eastern tile is its highest-ranked ready job
- **THEN** it SHALL claim, process and cache the eastern tile even if the western outline remains unfinished

#### Scenario: A distant curve is still being fitted
- **GIVEN** a local outline cell has all the curve samples it needs
- **WHEN** another curve elsewhere in the loaded district is unfinished and cannot influence that cell
- **THEN** the outline worker SHALL be able to complete and cache the cell without waiting for the whole district

#### Scenario: A junction crosses a tile boundary
- **GIVEN** a nearby geometry tile needs a neighbouring outline to resolve a shared junction
- **WHEN** that outline is missing or incompatible and another tile is ready
- **THEN** the worker SHALL leave the dependent tile unclaimed and process the highest-ranked ready tile
- **AND** when the compatible outline arrives the dependent tile SHALL become eligible without waiting for any unrelated tile

### Requirement: Parallel tile preparation
Each route stage SHALL support bounded parallel jobs with isolated outputs. Only completed, compatible results SHALL enter its cache. A connected surface SHALL preserve common constraints across tiles. A renderer SHALL never wait for the helpers.

The three workers SHALL share scheduling routines and maintain independent pending jobs, eligibility rules and cancellation state. Each worker SHALL select its highest-ranked ready job without waiting for unrelated work in any layer.

#### Scenario: A tile leaves the geometry radius but remains eligible upstream
- **GIVEN** a loaded tile lies entirely beyond 750 m and within 1,000 m of the camera
- **WHEN** the geometry worker drops its obsolete pending job for that tile
- **THEN** the curve and outline workers SHALL retain eligible jobs for that tile
- **AND** a missing dependency for one job SHALL NOT prevent dispatch of another ready job

#### Scenario: Travel advances beyond a refresh trigger during a solve
- **WHEN** the truck, boat or detached camera travels another 64 m during a compatible 750 m solve
- **THEN** the scheduler SHALL use the camera eye and preserve a solve that increases coverage while the eye remains within 375 m of its centre
- **AND** a completed travel upload SHALL advance the view without waiting for wheels to clear
- **AND** the next refresh SHALL use the latest camera position

#### Scenario: A previously published mesh supplies an outline cell
- **WHEN** a compatible cached mesh supplies display lines but its compact rounded entry is stale or missing
- **THEN** the worker SHALL restore the reusable rounded data from the validated source or leave the cell eligible for preparation
- **AND** F8 lines alone SHALL NOT count as a completed geometry prerequisite

#### Scenario: A batch reaches its refresh deadline
- **WHEN** a curve, outline or geometry scheduler runs at least 100 ms after its previous refresh
- **THEN** it SHALL rebuild pending eligibility against current camera coverage, dependencies and compatible cache entries
- **AND** it SHALL preserve active claims and finished results, reconsider previously omitted work and avoid duplicate claims
- **AND** a newly ready job or changed camera position SHALL NOT wait for the deadline

#### Scenario: Three workers compete for the nearest tile
- **WHEN** a worker in any of the three layers finishes a job
- **THEN** it SHALL immediately select the highest-ranked eligible pending job from that layer using the latest camera position and direction
- **AND** selection and removal SHALL occur under one lock so no other worker can take the same job
- **AND** each layer SHALL support three workers drawing from an unordered pool without reserving or preordering future jobs
- **AND** F8 SHALL observe worker state without changing dispatch

#### Scenario: Dispatch smaller units within the preload disks
- **WHEN** workers prepare outline cells and wheel support
- **THEN** the outline worker SHALL dispatch 200 m cells with a 50 m overlap per side
- **AND** the geometry worker SHALL independently dispatch, process, cache and publish four 100 × 100 m tiles per outline cell for F8 and normal rendering
- **AND** sibling tiles SHALL reuse shared connected sheet solutions

#### Scenario: Wheel contact at a bucket or tile boundary
- **WHEN** a geometry tile builds its contact index
- **THEN** it SHALL directly own a 4 × 4 grid of 25 × 25 m collision buckets with no intermediate collision tile layer
- **AND** every crossing face SHALL be available to queries on both sides, including at negative coordinates

#### Scenario: Inspect work in each F8 mode
- **WHEN** F8 is active
- **THEN** the tile map SHALL distinguish missing upstream dependencies (purple), ready work (grey), active work (orange) and completed work (green)
- **AND** curves SHALL report the first layer, rounded outlines the second layer and geometry status the third layer. In full diagnostics, volumes and sharp outlines SHALL report the second layer and triangulation the third layer
- **AND** cancelled work SHALL NOT appear as finished

#### Scenario: A worker replaces its active batch
- **WHEN** the worker changes batches or temporarily has no pending jobs
- **THEN** F8 SHALL retain the finished tiles for compatible cached data and overlay current work without blanking the map

#### Scenario: A replacement batch takes several seconds to arrive
- **WHEN** a catalogue or job list is temporarily unavailable
- **THEN** the camera grid SHALL remain visible with known waiting footprints preserved during the handoff
- **AND** hollow cells without confirmed work SHALL be excluded from all four counters
- **AND** previously cached tiles SHALL remain green while queued for replacement and show an orange dot during active refresh
- **AND** the geometry view SHALL derive retained coverage from the full resident CPU drawing independently of current GPU selection

#### Scenario: Workers continue between scene updates
- **WHEN** the scene has supplied camera and terrain inputs and no further frame or physics tick occurs
- **THEN** all three layers SHALL continue taking eligible jobs until none remain or resources prevent admission
- **AND** the interactive scene SHALL request the full geometry window without waiting for a smaller GPU upload

#### Scenario: Ready geometry intersects a truck
- **WHEN** a current upload completes during travel or a placement edit
- **THEN** the renderer SHALL publish it immediately regardless of wheel occupancy
- **AND** the truck SHALL rise by the maximum positive correction required at its four hubs to reach loaded tyre contact without a velocity impulse
- **AND** lower pavement SHALL NOT pull the truck down and overhead spans SHALL NOT capture vehicles beneath them

#### Scenario: The camera travels while work is pending
- **WHEN** camera movement changes eligibility or distance before dispatch
- **THEN** all three workers SHALL use one shared dispatch policy to drop obsolete pending work for its layer and check the latest camera position and direction before every dispatch and choose the highest-ranked eligible job without a timer delay
- **AND** the curve and paint footprint SHALL follow loaded terrain, rounded outlines SHALL follow the 1,000 m disk and final geometry SHALL follow the 750 m disk
- **AND** obsolete cells SHALL NOT block newly closer work or evict completed cached data
- **AND** required connected seams and tyre support SHALL remain coherent during replacement

#### Scenario: The closest pending tile is behind the camera
- **WHEN** a helper becomes available with a pending tile less than 100 m away behind the camera and a farther visible tile
- **THEN** each stage SHALL dispatch the nearer eligible tile first, measuring distance to the tile footprint
- **AND** completed helpers SHALL publish to their respective generation cache without waiting for earlier jobs to finish

#### Scenario: Tile jobs complete out of order
- **WHEN** curve, outline or geometry jobs finish out of submission order
- **THEN** paint intervals and tyre candidates retain source and draw order respectively
- **AND** completed outline cells can publish independently while a superseded cell cannot overwrite current data

#### Scenario: Advance a section through all three caches
- **WHEN** a section enters loaded terrain outside the 1,000 m radius
- **THEN** the curve worker SHALL publish its pre-intersection path for traffic where applicable and textured terrain until matching geometry is published
- **WHEN** the section enters the 1,000 m radius
- **THEN** the second worker SHALL consume the cached path, publish sharp contours for inspection only in full diagnostics, perform corner growth and the second union, and cache the completed rounded sheets
- **WHEN** the section enters the 750 m radius
- **THEN** the third worker SHALL consume the rounded outline cache, continue with boundary heights, triangulation, clearance and details and cache renderable geometry for upload
- **AND** terrain paint SHALL remain until the corresponding interval is covered by published geometry

#### Scenario: Retain prepared and finished areas
- **WHEN** the camera moves, turns or crosses a preload radius
- **THEN** all three caches SHALL retain compatible entries while space permits and SHALL pin nearby data
- **AND** only an allocation that no longer fits may reclaim valid unpinned data, starting with the farthest area behind or outside the view and then the farthest visible area
- **AND** reclamation SHALL stop as soon as the allocation fits

#### Scenario: Camera moves while distant placement is running
- **WHEN** a new near request arrives
- **THEN** the near solver SHALL be able to start independently and superseded distant work SHALL yield
- **AND** the renderer SHALL NOT wait for either worker
- **AND** a superseded job SHALL NOT replace a completed entry. The previous complete result for that area SHALL remain readable during refresh.

#### Scenario: Inspect a completed distant area
- **WHEN** a distant road or railway has reached the rounded union
- **THEN** F8 SHALL expose its pre-contact curves and rounded edges, plus tested volumes, confirmed hits and sharp edges in full diagnostics before a local mesh exists
- **AND** locally compatible stages SHALL be reused when the camera arrives
- **AND** in full diagnostics a rounding or fill parameter change SHALL leave the cached sharp result usable

#### Scenario: Consume preload during normal travel
- **WHEN** a local job overlaps a prepared road or railway and F8 is disabled
- **THEN** normal placement SHALL look up the prepared ways and continue from compatible traces, banking and clearance even when the new window cuts differ
- **AND** matching resolved sections, contacts and rounding parameters SHALL allow reuse of the rounded union for heights, filling and publication without repeating corner growth or the merge
- **AND** distant work SHALL be scheduled for reusing calculations in normal placement. Inspection data alone SHALL NOT justify speculative placement.

#### Scenario: Share a horizontal fit
- **WHEN** district paint, routing and overlapping placement areas consume the same joined path in the same frame
- **THEN** they SHALL reuse the horizontal knots and cubic handles
- **AND** the system MAY prepare provisional tile paint while waiting for neighbours, resample at terrain precision and recompute for changed inputs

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
- **AND** colour and shadow passes SHALL generate the same faces and winding using a shared vertex pattern
- **AND** camera movement or a tile boundary SHALL NOT reset spacing, shift a rail seat or create a second expanded copy per sleeper

#### Scenario: A transfer completes or fails
- **WHEN** an upload finishes
- **THEN** the renderer SHALL verify the source is still applicable and swap complete buffers only after the previous frame fence signals
- **AND** publication SHALL keep texture cuts, contact and rendering synchronized
- **AND** an obsolete transfer or insufficient memory SHALL preserve the previous compatible result
- **AND** the worker SHALL stop before teardown of the Vulkan device

### Requirement: Limit normal route uploads to the nearest 750 m
The normal renderer SHALL upload the road and railway surface and detail triangles intersecting a horizontal 750 m camera disk, compact the vertex stream and clip fragments at the boundary. The 750 m CPU geometry preload, contact queries and optional cached F8 triangulation SHALL remain independent of GPU selection.

#### Scenario: A nearby cell finishes before the combined window
- **WHEN** a third-layer cell has a packed mesh, details and wheel support inside the display disk
- **THEN** the renderer SHALL offer the highest-ranked uncovered cell for upload without waiting for the combined window
- **AND** matching support and texture suppression SHALL take effect only after that upload succeeds
- **AND** the combined window SHALL take precedence in overlapping areas without duplicating the cell

#### Scenario: Inspect cached triangulation before normal publication
- **WHEN** the full diagnostic triangulation map shows a green cell
- **THEN** F8 SHALL draw its indexed triangles from the same frame's selection subject to camera visibility
- **AND** a finished job label without drawable faces SHALL NOT turn a tile green
- **AND** F8 SHALL include cached cells outside the active snapshot without drawing a cell twice

#### Scenario: Cross the normal rendering boundary
- **WHEN** the camera travels 16 m from the last GPU selection or a new window publishes
- **THEN** the renderer SHALL update the near subset from cached geometry and retain triangles crossing the disk edge
- **AND** terrain beyond that disk SHALL use pre-intersection curve textures for both roads and railways
- **AND** entering or leaving F8 SHALL NOT evict CPU geometry

#### Scenario: The depth split intersects a loaded route
- **WHEN** a road or railway within the upload disk extends into the far colour pass
- **THEN** the far portion uses terrain curve paint even if the corresponding mesh is resident
- **AND** only the near colour pass submits road, rail, trim and structure geometry
- **AND** wheel support, uploaded data and diagnostic inspection remain available

## ADDED Requirements

### Requirement: Bound camera visibility preference by distance
Preparation and upload SHALL rank eligible work by ascending 100 m bands of distance to the footprint. In the first band the shortest distance SHALL win. In each other band work intersecting the horizontal camera cone SHALL precede off-screen work, with distance deciding within each visibility group. Equal scores SHALL retain existing tie resolution. A turn SHALL update pending priorities without changing ownership or admission.

#### Scenario: An immediate tile is behind the driver
- **WHEN** a tile at 40 m behind the driver competes with a visible tile at 80 m
- **THEN** the 40 m tile wins

#### Scenario: Visible work at a similar distance
- **WHEN** a visible tile at 175 m competes with an off-screen tile at 130 m and a visible tile at 210 m
- **THEN** the claim order is 175 m, 130 m and 210 m

#### Scenario: Turn without moving
- **WHEN** the camera turns while two tiles in the same outer band wait
- **THEN** the next claim uses the new direction and an already claimed tile retains its owner

### Requirement: Halve the road and railway curve tile side
The curve stage SHALL prepare horizontal alignments and terrain paint on a zoom 14 work grid. Each job spans two by two zoom 15 elevation tiles. Four jobs cover the area formerly assigned to one zoom 13 tile. Source downloads and published atlas pages SHALL retain their existing sizes. Outline and geometry cells SHALL remain 200 m and 100 m respectively.

#### Scenario: Four smaller jobs are ready
- **WHEN** complete road and rail input is available for a zoom 13 tile
- **THEN** the four children may be claimed independently and F8 reports their states at their respective centres

#### Scenario: An alignment crosses child boundaries
- **WHEN** a road or railway crosses a child seam or returns to a previous child
- **THEN** its curve, marking phase, grade separation, coverage intervals and per-bin source order match the unsplit alignment
- **AND** cancellation cannot publish a partially assembled atlas page
