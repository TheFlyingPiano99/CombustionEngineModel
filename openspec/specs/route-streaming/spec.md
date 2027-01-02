# route-streaming Specification

## Purpose

Keep the visible road and rail network consistent with vehicle support and routing as terrain detail and available data change.

## Requirements

### Requirement: Default to the three route layer outputs
CMake SHALL default `ENGINE_ROUTE_LEAN_CACHE` to ON. The persistent route generation outputs SHALL be the pre-intersection curves, the rounded outlines and the final renderable geometry. Each output SHALL retain the metadata needed to reuse it, render it, track tile completion and support simulation. The system SHALL release diagnostic intermediates after use and SHALL NOT cache a second triangulation for inspection.

#### Scenario: Inspect the default build
- **WHEN** the player repeatedly presses F8 from normal rendering
- **THEN** the views SHALL be curves, rounded outlines, geometry status, GPU upload status and normal rendering in that order
- **AND** cached tiles SHALL omit tested rectangles, diagnostic hits, sharp contours including copies inside rounded sheets, and per-face wireframe lookup tables
- **AND** the actual surface indices and sixteen collision buckets per 100 m tile SHALL remain usable

#### Scenario: Observe geometry preload while driving
- **WHEN** geometry status is active in either build
- **THEN** the system SHALL overlay only the third worker's tile map on the normal scene with its usual materials, details, texture coverage and wheel contact
- **AND** the map SHALL report the 750 m CPU preload independently of the 750 m GPU selection
- **AND** the next press SHALL switch to GPU upload status and the following press SHALL remove the map without changing placement or causing a rebuild

#### Scenario: Opt in to intermediate diagnostics
- **WHEN** the application is built with `ENGINE_ROUTE_LEAN_CACHE=OFF`
- **THEN** the system SHALL additionally cache and expose tested volumes and sharp outlines after curves and triangulated fill after rounded outlines
- **AND** the same geometry and GPU status views SHALL follow the fill view

### Requirement: Use 2D route paint only when 3D geometry is unavailable
At every display LOD, the system SHALL use 2D ground paint only for road or railway sections without corresponding 3D geometry available for rendering. It SHALL suppress that section’s paint in the first frame its geometry is published and restore it only when that coverage ends. Coverage SHALL be determined independently for each road and railway section.

#### Scenario: Road and rail coverage arrive separately
- **WHEN** road geometry is ready but the adjacent railway and the next road tile are pending
- **THEN** the completed road has no underlying duplicate road paint while the track and uncovered road remain visible
- **AND** when rail geometry becomes available its ground paint disappears in the same frame

#### Scenario: Display detail changes while a bridge remains available
- **WHEN** display detail decreases while a 3D bridge still covers its route
- **THEN** the bridge’s own 2D stroke remains absent from the ground beneath it
- **AND** an unrelated route below retains its own geometry or fallback paint

#### Scenario: A section streams out and back in
- **WHEN** 3D coverage ends for part of a route and later returns
- **THEN** only the uncovered part uses 2D paint for the duration of the gap
- **AND** neither transition produces a frame with duplicate representations or a missing section

### Requirement: Preload routes with terrain
Background preload SHALL start with terrain detail in the main menu. Across all preloaded terrain with vectors, prepare pre-intersection horizontal road and railway curves and lightweight traffic. Preload through rounded outlines within 1,000 m of the camera and finished geometry within 750 m. Preserve the necessary boundary samples for contacts, joins and approaches. These distances govern admission independently of cache retention.

#### Scenario: Enter the world after waiting in the menu
- **WHEN** terrain and route data arrive while the main menu is open
- **THEN** preparation SHALL proceed without entering the world, moving the camera or opening F8
- **AND** entry SHALL reuse compatible results and work in flight without blocking the menu or restarting placement

#### Scenario: A distant tile joins the terrain preload
- **WHEN** the terrain loader adds a route-bearing tile beyond the local window, including beyond 4.2 km
- **THEN** its curves and eligible traffic connections SHALL join the district without a separate routing distance cutoff
- **AND** outside 1,000 m the system SHALL use cached curves for terrain textures without scheduling contacts, either outline union or finished geometry
- **AND** distant placement SHALL stop before rounding and leave normal paint, traffic and wheel support unchanged

### Requirement: Isolate distant route work
Three separate worker threads SHALL own curve preparation, placement through rounded outlines and final geometry respectively. Each SHALL publish completed results in its own cache with thread-safe read access. The renderer and simulation SHALL never wait on a worker. Normal geometry and F8 SHALL consume the same completed results.

#### Scenario: An urgent camera request arrives
- **WHEN** distant cells are already running
- **THEN** the outline worker can process the camera request independently of those jobs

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

### Requirement: Use the same horizontal curves for texture and mesh
Road and railway terrain strokes SHALL follow the placement algorithm's horizontal curves across the loaded area, including sections with no planned mesh. The system SHALL reuse these curves for traffic where applicable and preserve their source intervals for local fitting and coverage changes.

#### Scenario: First paint precedes district assembly
- **WHEN** a road or railway bend first appears on a streamed tile, including during menu preload and free-camera travel
- **THEN** the first visible texture SHALL use the horizontal curve algorithm at texture precision
- **AND** F8 curve mode SHALL be able to display those same strokes immediately throughout the loaded area
- **AND** joining neighbouring sources SHALL update inspection and paint together without fitting a second curve through previously sampled strokes

#### Scenario: Only terrain paint is visible
- **WHEN** a bend has resident curve data and no published 3D geometry, including an empty local window or a pending upload
- **THEN** terrain paint SHALL follow that curve at texture precision, including on distant road and railway bends
- **AND** publishing or withdrawing a partial mesh SHALL change only the covered intervals without straightening the remaining strokes

### Requirement: Inspect completed placement stages independently
Every F8 view SHALL display its completed result for the inspected area as soon as it is available. It SHALL reuse matching cached results and SHALL NOT wait for downstream calculations, details, a GPU mesh upload or normal publication. Selecting a view SHALL NOT trigger a new placement calculation when its inputs and result are already resident.

#### Scenario: Inspect cached curves and both outlines
- **WHEN** the player selects the first F8 mode
- **THEN** it SHALL read uncut pre-intersection road and railway strokes from the curve worker cache over the loaded area, including intervals currently covered by a mesh
- **AND** it SHALL NOT reconstruct curves from tested volumes or wait for the outline or geometry worker
- **WHEN** the player selects sharp outlines in full diagnostics
- **THEN** it SHALL display the outline worker's local sharp union and surrounding prepared cells as soon as each is available, independently of rounding, fill and upload
- **WHEN** the player selects rounded outlines
- **THEN** it SHALL read the local and surrounding second unions from the outline worker cache without waiting for the geometry worker

#### Scenario: Switch views during local placement
- **WHEN** tested volumes, sharp outlines or rounded outlines are ready while later steps are still running
- **THEN** each enabled completed view SHALL be selectable immediately, including when returning from a pending view
- **AND** pending or failed later work SHALL NOT hide an earlier completed stage
- **AND** a superseded request SHALL NOT supply results for a different area or present changed parameters as current

#### Scenario: Inspect a completed fill during upload
- **WHEN** the full diagnostic build has finished the pavement fill and the renderer is still preparing details or uploading a local replacement
- **THEN** F8 SHALL show the completed fill and any earlier calculated stage
- **AND** driving, wheel support, traffic and normal paint coverage SHALL continue to use their consistent published revision

### Requirement: Publish consistent local geometry
The system SHALL present the resolved surfaces, supports, wheel contacts and local traffic connections from one consistent set of inputs. A partial replacement SHALL NOT remove existing support from a vehicle or expose an unfinished junction.

#### Scenario: Preload the surrounding roads and railways
- **WHEN** the camera settles in an area with resident route data
- **THEN** the system SHALL prepare detailed roads and railways out to 750 m around the camera on a background worker, including when the initial 90 m window is empty
- **AND** keep available nearby geometry visible until the wider result is ready for normal rendering and F8
- **AND** reuse the district and compatible local stages without extending detailed placement to the whole traffic district

#### Scenario: Move within or just beyond a detailed window
- **WHEN** a camera move brings a new area into range or a terrain refresh is pending
- **THEN** the system SHALL eagerly schedule overlapping coverage and pin nearby published road and railway sections until compatible replacement geometry, paint cuts and contact data can switch together
- **AND** a 90 m starter, temporary data gap, upload delay, camera turn or memory sample SHALL NOT displace a nearby 750 m publication
- **AND** a camera recenter SHALL NOT flush all the prepared cells in the same frame of reference

#### Scenario: Free flight leaves the original district
- **WHEN** a detached camera travels beyond the published window and stops near covered roads
- **THEN** normal rendering and every F8 stage SHALL load the destination without a camera nudge, mode toggle or restart
- **AND** a previous window outside the camera area SHALL NOT be reported as current or prevent the destination from loading
- **AND** the system SHALL preserve support for a vehicle left behind

#### Scenario: A vehicle straddles the boundary during a refresh
- **WHEN** a neighbouring tile arrives late or the replacement upload is deferred
- **THEN** the current surface and contact remain consistent under the vehicle until a compatible replacement is ready
- **AND** the replacement joins the retained edges without a visible seam, wheel impulse or lost traffic connection

#### Scenario: Elevation arrives for only part of the map
- **WHEN** high-detail elevation loads on one side of a tile boundary and remains pending on the other
- **THEN** the loaded side becomes eligible for the finest road and railway vectors without waiting for camera movement
- **AND** the other side keeps coarser coverage until its own elevation is ready

#### Scenario: Finer network coverage becomes available
- **WHEN** finer network vectors and their required terrain elevation are both available after a coarser source was used
- **THEN** the affected curves, intersections, surfaces, wheel support and routing are rebuilt and published together
- **AND** a late coarser result cannot overwrite the finer coverage or duplicate its routes

#### Scenario: Elevation is evicted during a network upgrade
- **WHEN** a fine network result arrives after the required terrain elevation has lost coverage
- **THEN** the result cannot publish against the coarser terrain and the scene retains compatible coverage

#### Scenario: A worker finishes after the camera moves
- **WHEN** a superseded generation finishes after the active region or input elevations have changed
- **THEN** it cannot overwrite newer geometry, routing, support or texture coverage

### Requirement: Generate routes on background workers
All production and inspection placement calculations SHALL execute on background workers. Rendering and simulation SHALL continue without waiting for placement, including when a worker is busy, a request is cancelled or an upload is deferred.

#### Scenario: An expensive route build is pending
- **WHEN** an active worker is held before completing a dense junction
- **THEN** rendering, controls, simulation and sound continue using compatible published data
- **AND** neither foreground thread runs the pending computations or waits for their completion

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

### Requirement: Reuse evaluated route data
The system SHALL coalesce duplicate work and reuse valid cached inputs, intermediate calculations and finished results. It SHALL revalidate affected dependencies on changes to source, terrain, reference frame, neighbouring coverage or placement settings. A refresh SHALL preserve the previous completed result for each affected area and stage until its replacement is complete in the same coordinate frame. Cache storage SHALL be bounded and included in the memory budgets.

#### Scenario: A new upload overlaps a previous road or railway
- **WHEN** a completed camera window takes over from an older window
- **THEN** the renderer SHALL draw remaining older coverage inside the 750 m disk from retained CPU geometry
- **AND** the newest window SHALL own the overlap, including details, tyre heights and matching paint cuts
- **AND** returning to a retained window SHALL reuse the CPU mesh and restore the required near upload
- **AND** only a completed replacement of the same coverage, a coordinate-frame reset or an allocation that cannot fit SHALL retire resident CPU geometry
- **AND** under allocation pressure the renderer SHALL protect nearby and occupied geometry, reclaim distant off-camera windows before distant visible windows and stop as soon as the allocation fits

#### Scenario: Reduce terrain detail or temporarily lose fine elevation
- **WHEN** the terrain changes to a lower LOD or fine elevation tiles temporarily leave memory
- **THEN** higher-detail road and rail curves, both outline stages and renderable geometry SHALL remain resident and usable
- **AND** a missing tile or coarser job SHALL NOT replace them with empty or inferior results
- **AND** the existing draw, paint cuts, traffic and wheel support SHALL remain together while nearby

#### Scenario: Refresh a cached area
- **WHEN** updated terrain, vectors or settings require recalculation
- **THEN** each worker SHALL prepare replacements separately and swap a completed stage into its own cache only when ready
- **AND** F8 SHALL continue showing the last complete result for each stage during recalculation, cancellation or deferral
- **AND** a retained result may seed new computation only after its dependencies have been validated
- **AND** a change of map projection SHALL prevent displaying results expressed in the previous coordinates

#### Scenario: Leave an area and return with spare memory
- **WHEN** the camera travels through several local windows and returns with compatible inputs
- **THEN** the system SHALL reuse cached district and local subresults and completed windows without rebuilding them
- **AND** movement, elapsed time, look direction and inspection toggles alone SHALL NOT expire them

#### Scenario: New areas need memory
- **WHEN** a new allocation requires reclaiming compatible inactive results
- **THEN** the system SHALL release distant areas outside the camera view first, then distant visible areas, farthest first within each tier
- **AND** live surfaces and nearby usable prepared results SHALL remain pinned. Redundant working data can be reclaimed while retaining those results. Defer speculative growth if no unpinned space remains.

#### Scenario: Revisit or inspect an unchanged area
- **WHEN** a request matches an existing job or a retained result, including across F8 mode changes
- **THEN** the matching calculation runs only once and all consumers use the same compatible revision

#### Scenario: A local dependency changes
- **WHEN** a source tile, elevation or generation setting changes
- **THEN** affected results and dependent connections refresh while independent valid calculations are reused
- **AND** late work cannot replace newer coverage or repopulate the active cache with stale results

### Requirement: Bound work during interactive operation
Route generation and upload SHALL respect the existing process and device memory budgets and preserve foreground simulation and audio scheduling. The worker SHALL correct geometric discrepancies locally and retain every participating route. Resource deferral SHALL preserve compatible coverage and resume work when resources become available. Neither deferral nor a diagnostic may become a geometry rejection rule.

#### Scenario: A dense junction exceeds available resources
- **WHEN** the worker cannot produce or upload a valid surface within the available budget
- **THEN** the application keeps the compatible published surface or uncovered texture, reports the deferral and continues accepting controls
- **AND** it does not allocate beyond the budget or invoke a superseded pavement generator

### Requirement: Preserve completed placement steps
Each operation in the placement sequence SHALL have a distinct, callable code boundary with declared inputs, parameters, output and guarantees. A completed result SHALL be immutable and independently usable by its consumers. Production and F8 SHALL use the same stage implementations. Later operations SHALL preserve earlier results, including the geometry, source references and connectivity established at that stage.

#### Scenario: Replay a single operation
- **WHEN** a developer supplies a completed sharp outline and its declared dependencies to corner growth in isolation
- **THEN** the operation produces the same additions as a full run with those inputs
- **AND** merging, assigning heights and triangulating leave the original sharp outline unchanged

#### Scenario: Modify fitted geometry
- **WHEN** turnout or transition fitting changes a curve after intersection detection
- **THEN** in full diagnostics the tested sections and hits remain readable at their original coordinates
- **AND** consumers can distinguish the resolved curves from the originals without rerunning detection

### Requirement: Recalculate only affected stages
A change to a parameter or stage calculation SHALL rerun the owning operation and its dependents. Lean builds MAY reconstruct discarded intermediate inputs from compatible retained outputs. During live tuning the system SHALL retain and reuse valid upstream and independent results, including unaffected areas and modes. Incremental results SHALL agree with a clean build for the same inputs and settings.

#### Scenario: Repeat an effective value
- **WHEN** an edit resolves to the current value or the player only switches inspection views
- **THEN** no placement calculation runs and the active settings remain unchanged

#### Scenario: Change the calculation for one stage
- **WHEN** the calculation version for boundary height assignment changes with the same input geometry
- **THEN** height assignment and its affected consumers run with the new calculation
- **AND** the rounded union and routing retain their completed results. Full diagnostics SHALL also retain the sharp union and contact resolution

#### Scenario: Tune one smoothing distance
- **WHEN** the player changes terrain lift smoothing from 5 m to 7 m
- **THEN** the lift stage reuses the measured penetrations and recomputes the corrections and affected downstream geometry
- **AND** intersection transition distance and boundary height falloff retain their own values

#### Scenario: Change only corner growth
- **WHEN** the player changes the corner smoothing extent on a junction
- **THEN** growth, the second union and dependent surface products refresh from the sharp outline, reconstructed when necessary
- **AND** build counts for terrain, vectors, curves, spans and routing do not increase. In full diagnostics, contact and sharp union counts SHALL also remain unchanged
- **AND** per-stage results and the final surface agree with an independent full build at the new extent

### Requirement: Tune placement parameters during F8 inspection
The player SHALL be able to edit placement parameters from every F8 inspection view except geometry and GPU status and see affected geometry update in place. Each valid change SHALL schedule dependent work on the background worker without requiring a restart, a map reload or camera movement.

#### Scenario: Open the placement controls
- **WHEN** the player opens the panel during inspection
- **THEN** each applicable control below is independently editable and shows its owning stage, units and effective value
- **AND** a fresh session without overrides uses the following defaults

| F8 control | Unit | Default | First operation affected |
| --- | --- | --- | --- |
| Maximum road cross-slope | % | 9.8 | 5, road bank |
| Maximum railway cross-slope | % | 10 | 5, railway bank |
| Terrain lift smoothing distance each way | m | 5 | 7, lift smoothing |
| Minimum short bridge approach run | m | 32 | 8, short bridge profile |
| Short arched bridge height (clearance) | m | 1 | 8, short bridge profile |
| Long bridge height (clearance) | m | 5 | 8, long bridge profile |
| Minimum long bridge approach run | m | 125 | 8, long bridge profile |
| Maximum road bridge approach slope | % | 12 | 8, road approach profile. Also sizes connecting roads at step 14 |
| Maximum railway bridge approach slope | % | 12 | 8, railway approach profile |
| Total rectangle height centred on the ribbon | m | 3 | 9, extrusion |
| Intersection transition distance each way | m | 8 | 14, transition fitting. Minimum for roads rising to bridge level |
| Corner smoothing extent | m | 2.5 for the current fillet radius | 16, growth |
| Boundary height blending distance | m | 5 | 17, boundary elevations |

#### Scenario: Tune one-sided curvature smoothing
- **WHEN** the implemented corner method uses one-sided curvature smoothing
- **THEN** the panel also exposes its displacement fraction at step 16
- **AND** methods that do not use that fraction omit the control

#### Scenario: Inspect a change at the same camera pose
- **WHEN** the player changes the total rectangle height in Tested volumes
- **THEN** the rectangles extend by half the new height on either side along each local up-vector and the displayed hits reflect that test
- **AND** the camera, selected mode and pre-extrusion curves remain unchanged

#### Scenario: Compare affected and unaffected views
- **WHEN** the player changes corner growth in Rounded outlines and cycles through the views
- **THEN** the updated rounded outlines and geometry use the same new settings. In full diagnostics the sharp outlines and tested volumes SHALL remain unchanged
- **AND** returning to normal play and reopening F8 retains the effective values for the session

#### Scenario: Enter an invalid value
- **WHEN** a field contains an incomplete, non-finite or out-of-domain value
- **THEN** the panel identifies the invalid input, keeps the last valid value and schedules no placement work for it

#### Scenario: Edit again during a rebuild
- **WHEN** the player makes several valid edits while an earlier build or upload is pending
- **THEN** the panel distinguishes requested and displayed values and indicates pending or deferred work while compatible geometry remains visible
- **AND** only the latest compatible settings may publish with matching inspection data, drawing, support, routing and texture coverage
- **AND** camera controls and simulation stay responsive throughout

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
