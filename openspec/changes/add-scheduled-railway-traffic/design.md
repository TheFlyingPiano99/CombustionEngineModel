# Design

## Context

See [proposal.md](proposal.md) for scope. The simulator already resolves three-dimensional rail contacts, draws steel at standard gauge and controls crossing gates. The district builder in `src/world/route_district.hpp` and the road lane conversion in `src/car/route_traffic.hpp` filter rail out. `EngineScene::trafficNetwork()` in `src/render/route_capture.cpp` therefore serves a road product, including during district fallback. A nearby rendered track alone is insufficient evidence of a legal movement.

## Goals / Non-Goals

One route revision must explain a wheel contact, a switch setting, a rendered rail and a train's permission to proceed. Preserve existing source geometry, terrain, lane selection, route inspection and nonblocking publication contracts. The first release targets the simulator's European standard gauge, automatic services and configurable consists. Other gauges, full steam thermodynamics, passenger demand and a general shunting editor are outside this change. The millimetre tolerance below is a proposed mesh quality test. It carries no claim of railway certification.

## Decisions

### 1. Share routing without sharing lanes

Extend the immutable `traffic::Roads` product returned by `trafficNetwork()` with a read-only rail view and common revision. This keeps road consumers source-compatible. Include rail in the district source pass, partition by mode before splicing and derive the rail view from `world::routes::graph` and its resolved poses before road lane conversion. Cover local-only builds in `route_product.hpp`, mixed district/local builds and district-only fallback. An independently snapped station graph would lose contact restrictions and create competing path lengths.

Key directed intervals by stable source way, canonical source distance range, level and travel direction. Key a turnout by the specific contact, its incident intervals and position on each way. A lookup by curve pair alone can mistake a second diamond for points. Define common-to-through and common-to-diverging movements and their permitted reverses. Keep diamonds as through paths sharing a conflict zone. Use district data for advance planning, giving solved local contacts precedence and withholding authority at uncertain movements. Do not require distant triangles.

Record a deque of traversed intervals, selected legs and distances long enough for the entire consist, slack and brake margin. Remap by canonical source position on refresh, including reversed way order. Pin occupied intervals and locks until the rear clears if a replacement disagrees. Keep mutable occupancy and switch state outside the immutable route caches.

### 2. Fit one alignment and derive the steel from it

Keep smoothing in the original road and railway generator, independent of the train service switch. In the curve and contact stages fit curvature-continuous transition splines over connected source spans, using neighbouring span context across tile boundaries. Constrain through tangents, grade, contact positions, bridge ordering, formation height and existing terrain-derived cross-slope limits. Ease into bends and through inflections. Solve a terminating branch against the through track's endpoint frame. Preserve the pre-contact inspection curve. Constrain the fit locally where space is tight, retain every source feature and limit train speed or authority for infeasible movements.

Tabulate 3D arc length `s` and map it to source distance. Transport the lateral frame along the tangent, blending in solved cant without flips. With centre `C` and unit lateral vector `L = normalize(up × tangent)`, the running faces lie at `C ± 0.7175 L` metres. Extend railhead width outward. Independently rounding the two rails or offsetting in the horizontal plane changes gauge under cant. Use this same evaluator for the rail sections in `route_details.hpp`, axles, platform edges and points. Keep the existing 0.65 m sleeper phase across clips.

Adapt spacing to curvature, frame rotation and error on both offset faces. Bound chord deviation per face below 0.5 mm and verify the resulting triangles by intersecting intermediate normal planes with the inner faces in tile-local coordinates. Refine failing spans and share seam samples. Compare the actual 3D separation with 1.435 m within 0.001 m. Verify tangent and curvature limits analytically at spline joins and test sampled wheel contact as well. At a frog, test each active route's virtual continuation through designed gaps and check physical flange clearance separately.

Generate common steel once. Trim the branch against stock rails, derive blade taper, closure rails, frog and check rails from the paired offsets, then lay shared extended timbers. Publish immutable mount frames with route details and instance moving parts separately so a throw does not rebuild a tile. Drive blade tips, tie bar, weighted lever and a period mechanical target from one travel fraction with distinct unseated and confirmed states.

### 3. Protect train movements before driving them

Split blocks at conflict limits, berths and safe holding positions. A service requests a path through the next conflict to a clear exit in one operation. Prioritize occupied routes, then waiting age and stable service ID. Reserve both directions on single lines, including clearance beyond fouling points. Release behind the actual tail. Use the same command path for manual lever picking and automatic requests. Display a refusal reason for a locked lever. A free manual selection persists until a valid new request. Motion through a switch requires the detected endpoint and route lock.

Compute authority from the most restrictive of track availability, stop marker, speed profile and conflicts. Include brake propagation, gradient, adhesion, communication delay and a safety margin in stopping distance. Request `setCrossingClosed` before the braking decision by at least the existing two-second warning and four-second gate travel plus margin. Require current closed and road-clear acknowledgements from the crossing controller. Keep its logical gate cycle and road occupancy checks active when the scene unloads. Bind returning gates and traffic to that state before admitting road vehicles. Reference-count holds by crossing and service, inhibit manual opening during protection and retain holds for wrecks. Stale acknowledgements mean stop. Gate animation alone cannot protect a blocked road.

### 4. Resolve places separately from services

Use a configurable OpenStreetMap Overpass-compatible HTTPS source for railway stations, halts, stop areas and platform geometry. Reuse tile cancellation and SQLite caching patterns with separate versioned station records. Batch bounded district envelopes, coalesce requests, cap response size, respect rate limits and retry delays, refresh by expiry and retain last-good records with provider attribution. Keep network I/O off railway ticks. Supply a local fixture for offline tests. A station name or a map label alone cannot identify the correct platform.

Group related records by stop area and stable source IDs. Match by track identity where available, layer, distance, platform direction and usable length. Reject ambiguous placement, retain pending candidates and retry on route refresh. Sweep the platform edge along the track outside the longest vehicle's swept envelope. Check turnout, road, clearance and terrain constraints before fitting a modular station, canopy, lamps and readable nameboards. Keep occupied stops stable across refreshes.

Package validated XML service definitions with vehicle order and orientation, station IDs or a deterministic connected-stop selection rule, departure times, minimum dwell, service-day offset and terminal action. Include a three-stop out-and-back example plus a template for live districts. Resolve before spawning, check initial berth and platform fit, then retain the bound stop IDs for the trip. Use `world_clock.hpp` UTC plus the service's configured offset for timetable decisions and monotonic simulation time for dynamics and dwell. Key runs by service and origin day, allowing times past 24:00. Clock edits update eligibility without duplicating departures or teleporting stock. A late train still observes dwell, brakes and locks.

### 5. Author modular vehicles and animate mechanical constraints

Deliver every authored railway asset through the existing binary FBX 7.4 workflow in `assets/models`. Extend `tools/models/export_models.cpp`, the loader catalogue, `cmake/Resources.cmake` and installation checks together. Document units, named `SimulationPart` meshes, pivots, linear `Paint` and `ShaderAndBinding` in `docs/fbx-models.md`. Preserve the supported `ENGINE_MODEL_DIR` override. Validate the entire inventory with `fbx_models` and test a Blender round trip.

Generate the complete rail cross-section and all running and switch steel procedurally in the route geometry system. No FBX rail meshes or profile templates enter the generator. Use editable FBX for sleepers, fasteners, tie bars, lever stands, targets, every station and platform module, nameboards, lamps, props, every stock part and all authored detail variants. Anchor these to the generated track frames. Fit modules from tagged attachment points, update sign text on named surfaces and derive billboard views from the loaded models. Invalidate affected geometry and atlas caches when the model fingerprint changes. This keeps edits visible through procedural placement. Moving particle surfaces, live text, poses and atlas pixels are runtime results. Service XML and online station records supply data only.

Proposed references are the Prussian T 9.3 tank locomotive, a Prussian three-axle compartment coach and early Verbandsbauart A2 covered, A1 open and A4 stake wagons. Verify drawings, dimensions, valve gear and compatible buffers, screw links and brakes before modelling. Use original painted colour variation, shaded timber, enamel, brass, riveted steel and warm lanterns across stock and station assets. Keep separate pivots for each axle, bogie, spring, rod, valve link, light and coupling.

Represent the consist as an ordered dynamic list. Spawn by walking the route backwards by actual vehicle dimensions. Integrate signed wheel phase from angular velocity, using rolling distance divided by radius under adhesion. Solve each side's slider-crank and valve motion from crank phase, rod lengths and reversing gear with quartered driving cranks. Orient a rigid wheelbase by fitting all axle contacts with documented lateral play. Bogies sample the path independently. Illuminate track with directional headlamps at night and swap end markers on reversal.

### 6. Solve forces per vehicle and share cargo ownership

Run fixed steps on the railway worker. Derive a bounded steam budget from firing, pressure and demand. Limit cylinder tractive effort by available steam power at speed and driven axle grip. Integrate signed grade, rolling and curve drag, brake pipe propagation and shoe force for each loaded vehicle. Solve adjacent slack, draft links and compression buffers with equal and opposite impulses, bounded substeps and convergence checks. A single target velocity for every car would erase run-in and make a heavy train stop unrealistically.

Feed wheel support, curvature, cant, speed, load transfer and track excitation into damped suspension and lateral wheelset motion. Resolve heave, sway, hunting, roll, yaw and pitch. Calibrate sustained unloading and lateral-to-vertical force thresholds against the selected stock. On loss of support, seed a free body with the current pose and velocities, retain couplings, apply emergency braking, collide with terrain and protect affected blocks. Explicit recovery requires a clear berth and reconciled loads.

Adapt `src/delivery/physics.hpp` deck, motion and body conventions. Each wagon exports a rigid frame, velocities and accelerations at a consistent tick. Transform loads between deck and world including angular velocity at the contact point. Tag wagon carrier IDs separately from trucks and boats. Exchange ownership by tick-stamped transfer and acknowledgement with `stepCargo` in `delivery.inl`. Only the current owner integrates a crate. Persist its wagon identity and local pose, delaying reattachment until that vehicle resolves. Use the same handoff for a falling crate or recovery.

### 7. Sweep a surface along particle history

Provide a vehicle-independent source with pose, velocity, heat, mass flow, colour, moisture, wind and lifetime. Advect pooled world-space parcels using buoyancy, drag, cooling and seeded turbulence. Resample the ordered history along its length, transport a ring frame and vary radius and lobes smoothly with parcel age and density. Join adjacent rings with shared indexed triangles and taper the ends. Control tight folds, minimum spacing and stationary emission. This avoids repeated volumetric meshing while retaining a continuous silhouette. Exercise a stationary chimney using the same API.

Use fire and steam demand for soot, whiteness, plume length and exhaust intensity. Drive individual cylinder-end jets from port timing, drain state and pressure. Give boiler relief separate lift and reseat thresholds. Start with up to 96 rings of 12 vertices per major plume nearby and 24 of 6 far away. Reuse index patterns, interpolate emission history across transitions and test connectedness, bounds and finite normals.

### 8. Separate simulation safety from visual throughput

Feed the dedicated railway worker immutable revisions, camera and clock snapshots, gate acknowledgements and queued commands. Publish safety events independently of replaceable render snapshots. Keep the existing route workers and upload lanes independent. Use `PlantAtlas::trafficViews` and the existing vehicle transition for per-vehicle impostors. Start with 120 Hz near physics and 20 Hz reduced integration for distant but visible stable trains. Promote for hazards, unstable cargo or derailment.

### 9. Keep one moving point per out-of-range train

Keep the loaded service on the worker independently of the camera's tile set. Use the bounds of the occupied route, including the tail, to select this third level of detail. Enter it only when the entire train is beyond drawing distance. Looking away alone never triggers it. Use a small reactivation margin to prepare for return. The point has no marker in the 3D world. The atlas can still show the service from its current route position.

Track the leading end by directed rail interval and distance along it. Retain speed, aggregate mass, braking and traction limits, length including slack, timetable cursor, dwell deadline, reservations and the traversed path. Keep vehicle identities, offsets, phase and loads in a dormant snapshot. Advance one longitudinal state per train, splitting elapsed simulation time at interval ends, braking decisions, station events and changes of authority. Derive the rear from length along the recorded path. On reversal swap the ends and reverse traversal at rest. A derailed train stays immobilized with its obstruction protected until recovery.

Retain compact shared network intervals for the occupied path and fetch upcoming district connectivity ahead of the stopping horizon independently of visual streaming. Release unused intervals behind the train. Missing graphics never block progress. If connectivity or clearance is genuinely unknown, brake before the uncertainty and retry. Keep only a short record of distance, wind and emission inputs while away. Skip vehicle solves, plume meshes and render uploads during ordinary single-point travel.

When any part approaches visual range, walk back from the current leading end along the recorded path to restore vehicle poses and wheel phases. Reuse the same service ID, loads, locks and timetable. Rebuild visible exhaust from recent inputs. Change simulation ownership at a tick boundary so a returning service cannot advance twice.

### 10. Upload visible railway assets

Share static model buffers and atlas entries. Batch dirty transforms, lights and plume vertices into worker-owned mapped ring slots. Prefer a dedicated Vulkan transfer queue with its own command pool, flush ranges, explicit visibility and queue-family ownership handling. Publish only completed transfers and record graphics retirement for each slot. On single-queue hardware the worker writes and flushes host-visible GPU buffers directly. Keep graphics command recording and submission with the renderer. The worker never borrows a live graphics pool or submits concurrently to its queue. Use generation tags and defer destruction to completion. When slots fill, coalesce visual updates and retain compatible previous draws without blocking either thread.

### 11. Inspect a service from the field atlas

Publish the locomotive pose and service identity alongside the worker's immutable operational snapshot. Share station positions between updates until the route or station matches change. Use the same timetable markers and additional matched sites as the platform renderer, before distance culling. Keep the atlas independent of mesh residency and transfer fences. Reject stale revisions and preserve geographic positions across local frame changes.

Project icons using the chart view and pick through the existing animated paper surface. Draw trains above station markers with separate offsets at a stop. A drag pans the sheet. A click on a train lowers the sheet and redirects the current camera toward a moving three-quarter view of the locomotive. Keep the same locomotive through reversals. Use the service identity even when render batches change.

Use the detached observer for streaming and sound. Keep the train autonomous and keep driving, boarding, point and recovery actions out of inspection. Escape releases the camera into free flight at its current pose. Losing the service also releases it without selecting a replacement.

## Risks / Trade-offs

- Sparse map data or modern station locations in a period setting → use conservative matching and period architecture, report unresolved stops and supply a repeatable offline journey.
- Tight bends, switch gaps and floating-point precision → evaluate in local double precision, inspect actual emitted triangles and enforce rolling-stock clearance before granting movement.
- Long trains amplify solver and upload costs → use linear passes, bounded visual pools and measured detail transitions. Hold spawning if resources are insufficient and identify the reason.
- Late GPU results can misrepresent point state → publish matching track, vehicle and mechanism revisions together and withhold incompatible draws. Keep route protection authoritative.
- Performance depends on hardware → profile repeated identical camera passes with and without trains, recording device and build. Start with a proposed steady-play budget of at most 1 ms added p95 CPU time on each main and render thread, no railway waits and no sustained allocation growth after warm-up. Measure GPU frame cost separately.

## Migration Plan

1. Introduce a versioned rail view and track fixtures behind a railway enable switch. Invalidate affected derived route caches. Compare road routing and F8 stages before enabling services.
2. Ship the offline service with working points, crossings, physics, stock, cargo and plume assets. Add versioned station cache and wagon carrier records with backward reads for existing deliveries.
3. Enable streamed services after deterministic and hardware replay checks. On shutdown or rollback, stop new dispatch, reconcile loads, clear railway-held crossings only when safe, cancel work and retire GPU resources. Disable rail services while retaining the existing road product, old saves and cached station data.
