# Procedural Road and Railway Placement

The program uses a procedural system to interpret the road and railway network fetched from an online database
and adds mesh-based roads and railways, that follow continuous smooth curves.
These curves are also used by the integrated trafic system, that plans routes along these paths.
The geometry generated along these curves has smooth connenctions so that vehicles can ride on them without problems.
The same approach is used for the railway and the road network.
Here, we describe the procedural path building algoritm.

![Four stages of pavement generation and the dimensions of a flush rail crossing](curve-placement.svg)

[Geometry checks and inspection guide](../../tests/road_placement/README.md#reading-the-inspection-views)

### No rejection rules at any stage

**Every road, railway and physical intersection must survive the entire generation process.** Apply this rule to every step below, from reading the source curves through both Boolean unions, height assignment, triangulation, rendering, vehicle support and routing. Do not invent a test that can discard a curve, contact, edge, surface or entire area. No distance, angle, overlap size, sample count, numerical tolerance or missing source reference may become a rejection rule. The height of the extruded rectangles is the only vertical allowance when deciding which ribbons intersect.

Resolve numerical and representation problems locally in the same construction. Preserve the actual geometry, the original connections, separate levels and intended openings. Diagnostics describe what happened and must never cancel generation. A missing input can arrive later. Keep the existing coverage until it does.

**A terrain clearance deficit is a height correction, never a reason to reject an approach.** This includes values so small that they round to 0.000000 m in F8. Apply the same rule to larger deficits. Keep the road or railway, every detected intersection and the rest of the area through the filled surface and normal driving view.

When the road margin touches terrain next to a fixed railway crossing, keep the railway plane fixed. Lift the free road guide by the measured deficit. A point very close to the crossing must never cause a large lift farther along the road. Clear the remaining exposed margin on the actual pavement. If fitting turns a local up-vector downwards or makes it undefined, restore an upward direction perpendicular to the route and continue. Preserve the width, the original contact and every subsequent stage.

When a road or rail height guide crosses a concave rim or a hole, keep the guide on every part inside the pavement and pin both boundary crossings. Leave the opening clear. A gap outside the surface cannot reject the surrounding section.

This also applies after triangulation. A height pin constrains the membrane solve. If the terrain reaches through a pinned edge, raise its shared vertices in the clearance pass. Keep every incident face and apply the maximum required correction to each vertex once.

### Routing distance and cached areas

Start route preload with terrain detail in the main menu and reuse the work on entry. Prepare horizontal road and railway curves across the entire preloaded area with available route data. Use the same curves for terrain textures wherever a mesh is absent, including distant tiles and sections awaiting upload. Keep source parameters so only published intervals hide their paint.

Curve the first visible texture of every road and railway bend, even while neighbouring tiles are loading. Sample the horizontal curve from the original vectors. Keep those vectors for joining tile seams. F8 reads the same terrain strokes across the entire preloaded area as soon as the textures are visible.

Build the lightweight traffic graph across that area using road and rail curves, compatible shared nodes and the existing terrain triangles. Publish the road lanes and directed rail paths together through `trafficNetwork()`. Keep the two modes separate. The 2 km minimum straight-line trip distance applies to ambient road traffic. Preserve direction, access restrictions and separate levels. Replace district intervals with locally resolved geometry and contacts at the same source parameters. A distant graph edge alone cannot suppress ground paint or support a wheel.

At a turnout, connect the terminating branch to the through track at the fitted switch position. Recheck the branch tip against the final through-track position, grade, tangent and bank after the height solve. A second crossing of those same ways does not inherit the switch. Trains continue straight across a diamond. Road vehicles remain on their lanes through a level crossing.

Use three separate worker threads. Each publishes completed results into a separate cache that other threads can read safely. Start all three stages with terrain preload in the main menu and continue during travel regardless of F8.

| Worker | New work around the camera | Input and cached result |
| --- | --- | --- |
| Curves | All preloaded terrain | Fit the pre-intersection paths for roads and railways. Use these paths for terrain textures wherever corresponding geometry has yet to appear. Share them with traffic and the next worker. |
| Rounded outlines | Within 1,000 m | Read the curve cache, fit the terrain, test contacts and form the sharp union. Round the corners and perform the second union. Cache the completed rounded sheets. Only full diagnostics retain sharp contours. |
| Geometry | Within 750 m | Read the rounded sheets from the second worker and continue from boundary heights through fill, markings, rail and bridge details. Cache the renderable result. Keep the previous geometry visible until the next upload is ready. |

Dispatch zoom 14 curve jobs covering two by two elevation tiles. Preserve each continuous source fit across job boundaries and merge its paint into the original zoom 13 page. Dispatch 200 m outline cells with a 50 m overlap on each side. Build a 4 × 4 wheel support index of 25 m buckets in each 100 m geometry tile. Keep source map tiles at their native zoom and publish connected geometry with matching support.

A camera window is the horizontal disk centred on the camera position sampled for a geometry request. Its 750 m radius sets the target coverage in every direction, including behind the camera. It may overlap the previous disk as the camera moves. Membership in that disk creates no dependency between cells.

Use dedicated Vulkan upload workers for the first district, individual finished 100 m tiles and camera-driven refreshes. Give each lane a shared reference to the immutable geometry, the camera position and the memory limits. Each lane selects the 750 m disk, remaps visible indices, selects nearby member instances and writes a new host-visible, coherent Vulkan buffer. The full district keeps the fitted corners, faces and materials. Avoid storing a second expanded copy of every sleeper, girder and guardrail.

Use Vulkan instancing for the four fitted sections of each railway sleeper and for the other solid rail and bridge members. Store the eight fitted corners and material once per section in the CPU geometry cache and the selected GPU buffer. The colour pass generates 36 vertices for every visible instance. Shadow passes use the same vertex pattern for elevated rails and structural members. Skip sleepers, clips, ground-level rails, road and track surfaces at grade, and road markings when selecting shadow casters. These surfaces still receive shadows. Preserve winding, rail depth priority, the coverage layer and the 0.65 m spacing along the rail. A 112-byte instance replaces 36 expanded 44-byte vertices (1,584 bytes). Keep non-prismatic faces and paint in their triangle streams.

Use three independent Vulkan upload lanes with the same camera-aware scheduler as geometry generation. Submit the complete eligible set together. Each free lane atomically claims one unclaimed source, selecting the closest occupied 100 m distance band. Below 100 m, use exact distance. In each subsequent band, prefer visible work and then use distance. Refresh waiting priorities as the camera moves or turns. One source can have only one owner. Lanes can finish in any order and claim again without a screen refresh. Serialize only memory admission and allocation. Give each transfer a private buffer and write to it independently.

Release a GPU cache slot automatically when its entire footprint leaves the 750 m disk, its nearest depth is beyond the camera far clipping plane, a current district fully covers it, or a replacement is published. Test the footprint and elevation bounds before admission and again before installation. Keep a tile intersecting the boundary. Retire the buffer after its last frame fence. Only drawable GPU entries count toward the 256 shader coverage slots. Restore curved terrain paint at an uncovered location even if the CPU cache still contains cuts for a retired GPU allocation. On return, refresh a retired slice before publishing its coverage. Keep CPU geometry and collision data under their own pressure policy. Insufficient GPU memory defers a replacement without dropping CPU results or live coverage. The render thread polls completion, validates source revisions and coordinates publication with texture cuts and wheel support. Join upload lanes before device teardown.

The default CMake setting `ENGINE_ROUTE_LEAN_CACHE=ON` keeps the three worker outputs. Retain the pre-intersection curves, rounded sheets with their contributing sections and resolved frame data, and final indexed geometry with its details and collision buckets. Discard tested rectangles and hit markers, intermediate sharp contours (including those nested in rounded sheets), growth patches, temporary solver meshes and the per-face F8 lookup after use. A tile key is sufficient for geometry status. Rebuild transient inputs from the nearest compatible output when an edit needs them.

From normal view, press F8 for curves, rounded outlines, geometry status, GPU upload status and finally normal rendering alone. Both status views keep ordinary 3D rendering, texture coverage and wheel support. They hide the placement controls and diagnostic lines. Geometry status reports the 750 m CPU preload. GPU upload status uses the 750 m draw disk and the same 100 m tiles. Grey means available for transfer, orange means an upload lane has claimed the work, and green means a completed Vulkan buffer contains selected faces for that tile. A hollow square has no known eligible upload. A pending replacement takes precedence over the existing green marker while the old mesh remains visible.

The step 8 bridge height controls set the clearance above the fitted ground or obstacle reference for short arched spans (1 m) and long spans (5 m). Girder depth, the arch crown and any shared deck constraints still apply. A valley-only crossing retains its fitted profile. Start with `ENGINE_ROUTE_SHORT_BRIDGE_HEIGHT_M` or `ENGINE_ROUTE_BRIDGE_HEIGHT_M` to override the defaults.

Changing any placement setting schedules the affected stages at the current camera, including third-layer changes that can reuse rounded outlines. Keep compatible results until a replacement is ready. Make each new geometry revision inside the display disk eligible for upload even if an older revision already covers the same tile. Discard stale transfer completions. Switch rendering, terrain paint and support together.

Configure with `-DENGINE_ROUTE_LEAN_CACHE=OFF` for full diagnostics. Insert tested volumes and sharp outlines after curves and triangulated fill after rounded outlines. Both builds end the cycle with geometry status, GPU upload status and normal rendering.

Index source segments with an allowance for curve departure and pavement width. Let each 200 m cell obtain the fits for its own footprint and overlap through the shared curve cache while district routing and paint continue. Send ready rounded sheets to geometry immediately. In full diagnostics, cache the topology and terrain-cleared mesh together. Reuse them in the combined surface only for the same terrain and refinement settings with identical ordered boundary elevations and constraints. A changed junction or cut requires a fresh solve. Keep the final upload, paint cuts and tyre support consistent.

The scene supplies camera, terrain and settings snapshots. The interactive application requests the full 750 m geometry window directly. Workers claim the next job immediately on completion and exchange dependencies through background tasks and immutable caches. No worker waits for a screen refresh, simulation tick, F8 inspection or GPU acknowledgement to process available work. The scene collects completed outputs and validates them for display. Older offline fixtures may still exercise the small starter and expansion path.

In full diagnostics, the triangulation map and F8 wireframe use the same set of indexed faces for each frame. Group faces into 100 m tiles by centroid. A green cell must contain drawable faces. A completed scheduling task or contact index alone cannot turn it green. Use the current complete fill, then retained meshes, then independent geometry cells for uncovered cells. Draw each cell once.

Split each 200 × 200 m outline cell into four independently claimed 100 × 100 m geometry tiles. The third worker uses this grid for processing, cache publication, F8 rectangles and rendering. Solve a connected sheet shared by siblings once. Use a 750 m radius for both CPU geometry and GPU uploads. Their readiness and retention remain independent.

Each geometry tile owns a 4 × 4 grid of 25 × 25 m collision buckets. Index a crossing triangle in every bucket it touches, preserving draw order. Use floor division at negative coordinates and assign exact boundaries to the positive side. Collision indexing requires no additional tile layer.

The third worker packs the pavement, rail details, markings, structures and wheel index into an immutable cell result. Offer all eligible cells in the 750 m display disk to the three nearest-first upload lanes, even while the combined 750 m solve is running. Publish its support and suppress its texture only after upload succeeds. Limit each geometry tile to its 100 m square. Keep the 50 m overlap for calculation. A complete window takes precedence over temporary cells where they overlap. Keep district traffic independent of these local uploads.

A batch is one layer's current set of eligible jobs. On the first scheduling pass after 100 ms, rebuild that set from the latest inputs. Recheck camera distance on every claim and handle new dependencies immediately. Never sleep until the next interval. Preserve active claims, finished cache entries and the previous compatible geometry throughout refresh. A previously omitted job can enter again when the camera returns.

Keep the 750 m geometry cache on the CPU for wheel contact and optional F8 triangulation. For normal rendering, select the nearest 750 m horizontally around the camera. Include boundary triangles, remap their vertex indices and select detail triangles for markings, sleepers, rails and structures. Refresh the selection after 16 m of camera travel or a change of publication. Clip fragments at the selected radius and use the original curved paint beyond it. Release distant GPU copies after the frame fence. Rebuild them from retained CPU data on return.

In F8, show a north-up tile map around the camera. Purple (UPSTREAM) means a necessary earlier result is missing. Grey (WAITING) means ready to claim. Orange (PROCESSING) means claimed. Green (FINISHED) means completed. Keep the camera grid visible even when the worker publishes no jobs for several seconds. Hollow cells have no confirmed workload and do not enter the counters. Preserve known waiting cells across a temporary empty handoff. A retained result stays green while its replacement is queued. Add an orange dot during active recalculation. Draw from the curve cache, prepared outlines and full resident CPU geometry even while another batch is being assembled. The curve view reads the curve worker. Tested volumes, sharp outlines and rounded outlines read the outline worker. Triangulation reads the geometry worker, including sheet triangulation and the support index. For overlapping jobs, processing takes precedence over waiting. For a first load, a tile is finished when all its contributing jobs for the displayed step have finished. The map shows worker state independently of GPU upload. Do not display queue numbers.

Share the scheduling routines, but give each worker its own pending jobs, eligibility checks and cancellation state. Each worker claims its nearest eligible job independently. A tile may be eligible in one layer and outside another layer's radius, or still waiting for its own upstream data. Skip unavailable work so it cannot block a ready job. Cancelling one queue must not cancel another queue's valid work.

For example, a loaded tile entirely between 750 and 1,000 m still qualifies for curves and rounded outlines when its pending geometry job is dropped. Recheck pending work as the camera travels. Curves and paint follow the loaded terrain footprint. Rounded outline cells follow the 1,000 m disk and final geometry follows the 750 m disk. Remove obsolete pending work before dispatch and read the latest camera snapshot on every claim and select the nearest eligible job directly. A newly closer job takes priority over an older distant job. Cancel an obsolete outline cell independently of its neighbours. Keep seam and wheel support dependencies together until a complete replacement can be published. Queue cancellation never evicts completed cache entries.

Each stage has three worker slots and an unordered pool of pending jobs. When a worker becomes idle it reads the latest camera position, selects the nearest eligible job and removes it in a single locked operation. It processes only that job outside the lock and repeats immediately on completion. No worker reserves future jobs. F8 reads state without changing the pool. Cached distances remain valid only while the camera position is unchanged. The curve stage distributes ways and paint tiles. The outline stage distributes cells. The geometry stage distributes independent sheets and support tiles. Connected geometry and matching wheel support publish together.

Each worker can delegate independent work to a bounded number of helper threads. Dispatch the nearest eligible work first, measuring distance to the tile footprint. Use visibility only to break distance ties. Let helpers publish their own completed entries out of order into the matching generation cache without waiting for earlier jobs. Keep the previous complete rendering and wheel support during assembly. Fit joined curves once and prepare paint tiles in parallel. Publish finished outline cells independently after checking their input generation. Triangulate independent sheets in parallel. Keep connected surfaces continuous across tile boundaries and build their wheel support tiles concurrently. Preserve source order when assembling paint, preserve triangle order for tyre contacts and publish support together with the corresponding geometry. Discard cancelled work without removing the last completed result.

Measure horizontal distances from the camera. Include the neighbouring samples needed to fit edges and approaches. These radii only decide what to prepare. Crossing a radius never expires a cached section. Permit provisional curved tile paint while joining seams and repeat affected calculations when the inputs change.

Keep the district, intermediate placement results and completed windows when the camera moves or turns. Reuse compatible work when an area returns. Recheck affected dependencies when source data, ground, settings or calculation versions change. Only reclaim compatible cached data when new work cannot fit. Release distant inactive areas behind or outside the view first, then distant visible areas. Stop as soon as the new data fits. Within each group start with the farthest footprint. Keep nearby results and live surfaces pinned. Discard duplicate workspaces or pause speculation before removing a nearby section.

The first F8 mode reads the curve worker's uncut pre-intersection paths for roads and railways over all loaded terrain, including sections hidden by a finished mesh in normal view. The optional sharp view and the rounded view read the respective local and surrounding contours from the second worker. Expose the sharp result immediately and the rounded result as soon as the second union finishes. Each mode displays its completed data immediately, independently of later stages and GPU upload.

A lower terrain LOD or a temporarily missing elevation tile must never downgrade or erase a finer road or railway. Keep the cached curves, sharp and rounded outlines and geometry in place. If a change requires recalculation, build each replacement separately and swap it in only when that stage is complete. During a delay, cancellation or failure, keep showing the previous completed result. Check dependencies before feeding retained results into new calculations. A change of map projection requires new local coordinates.

Begin preparing an overlapping window before the camera reaches the old edge. Keep existing nearby road and rail geometry, paint cuts and tyre support together through terrain refresh and GPU upload. Never replace a full window with a smaller starter during local travel. Keep the prepared way calculations and rounded sheets for use in normal geometry construction even with F8 off. A changed window can reuse compatible way calculations. Start the third worker at boundary heights when the rounded sheets match. A corner radius change reuses the sharp union on the second worker. Keep the previous rounded sheets visible until their replacements arrive. Skip speculative work if its results cannot be retained for later construction.

Use the active camera eye for truck, boat and free flight. Start a replacement after 64 m of travel. While rendering, let an input-compatible 750 m solve finish if the camera is within 375 m of its centre and it improves coverage around the camera. After upload, request the next window from the current eye. F8 can show intermediate stages before normal rendering has a complete upload. Publish every complete current upload immediately, including parameter edits under a truck. Check all four wheel hubs against reachable pavement on the incoming mesh. If a tyre would penetrate the road beyond its loaded ride radius, translate the truck upward once by the greatest required correction without changing its velocity. Never pull it down or snap it onto a bridge overhead. A detached truck outside the new area retains its previous support.

Keep completed CPU road and railway geometry resident when the camera travels. A new 750 m window owns its overlap with older windows. Within the GPU disk, draw uncovered portions of earlier meshes and their markings, track and structures. Suppress matching texture intervals only inside that disk. A complete replacement may take the place of its predecessor. Otherwise, within the same coordinate system only free geometry when a new allocation needs space. Protect nearby and occupied sections, start with the farthest sections behind the camera and stop once the allocation fits.

### Execution rule for all stages

Use a single forward pass per stage. Determine distances, sample counts and target mesh spacing from the input geometry and the parameters before emitting the result. Do not feed the output back into iterative refinement, relaxation or convergence loops. In particular, do not repeatedly subdivide all triangles or relax vertex heights until the mesh looks smooth. A direct solve, a fixed sequence of Boolean operations and an independent validation pass are allowed. Use validation to locate and correct defects without introducing rejection rules.

The only smoothing exception is corner growth. Prefer one construction from the sharp outline. If a method needs several growth steps, set a small fixed limit in advance. Never run smoothing until convergence.

### Placement sequence

1. Load the high resolution terrain elevation LOD.
The mesh-based roads and railways require a high resolution terrain elevation map, and the accurate road and railway network description.
These are fetched from an online or a locally cached database.


2. Interpolate the terrain elevation
The terrain elevation even at it's highest Level OF Detail (LOD) has only discrete elevation samples.
It's important that the samples coming from the datasource should be treated as ground-truth since we do not have any better information about the actual elevation.
Therefore, the elevation at the location of the available samples must be preserved without smoothing.
In order to obtain a more convincing continuous terrain elevation, we add additional substeps inbetween the sampled coordinates.
To estimate the elevation at the inbetween coordinates, an interpolating filtering must be applied.
This should result in the terrain elevation geometry.


3. Load the road and railway network data
We fetch the vectorised representation of the road and raiway layout.
We also keep the tags related which roads and railways bridge above others.
Use this layout for curved terrain textures until the corresponding 3D mesh is available. Keep the mesh in use across changes of terrain LOD.


4. Trace the loaded network with smooth curves.
Fit railway curves in the original route generator, including when train services are disabled. Keep the mode, source identity and source parameter at each sample. Use the same horizontal fit for first tile paint, district paths and terrain sampling. Separate the road and rail entries in the curve cache, even when their source coordinates coincide.

For each railway knot, bisect the incoming and outgoing directions. Limit the cubic handle by the shorter adjacent chord and by the allowed lateral departure divided by the sine of the turn from the chord to the handle. The cubic control point lies one third of the handle length from the knot. This allows longer handles through shallow bends. Keep the existing road fit.

Measure distance along the sampled 3D centreline. For uneven railway samples, weight each unit chord by the length of the opposite chord when estimating the tangent. Between samples, evaluate a quintic Hermite curve with shared position, tangent and normal acceleration at each ordinary join. This makes curvature continuous through reverse bends. Keep the vertical acceleration zero where a local height correction meets level rail. At each sample project the terrain normal perpendicular to the tangent, then apply the bank limit in step 5. Retain the source distance offset and neighbouring samples when clipping a window.


5. Enforce cross-slope limit
Check for up-vectors which would cause a cross-slope greater then regulatory values. The max cross-slope values should be parametrisable for roads and railways respectively.
Rotate the up-vectors along the axis of the curves tangent vector, so that they are capped at the closest cross-slope limit.


6. Elevate the curves to prevent clipping into the terrain
For a railway, the curve follows the plane through the tops of the two rail heads, halfway between them.
Reserve 210 mm vertically below this plane for the track bed. Check the full width of the bed against the terrain.
Raise the bed and the rail heads together wherever the bed would clip into the ground. Keep this allowance on ramps and bridges too.
Check whether a 2D ribbon running along the curves is not clipping into the terrain elevation geometry underneath.
The ribbon should be the exact width as the road or railway real width should be respectively.
The normal-vector of the ribbon should follow the up-vector of the curve.
Make a list of the clipping sections and for each clipping store the minimum distance that if the given section of the curve would be elevated by vertically, the clipping would end.


7. Raise the curve points associated with clipping and smooth out the curve points in the close proximity of the curve.
The distance of this smoothing should be parametrisable; something around 5 meters.
The smoothing should be dying down at exactly the distance set by this parametrisable value.


8. Elevate bridges.
Curves tagged as bridges in the vector data (or in someway signaled as crossing above other roads), shuld be automatically elevated.
Also load water surfaces and look for curves that are crossing water surfaces. The curves over water surfaces must be elevated.
If the water surface crossed is not so wide, the middle section of the bridgeing curve should be arched.
If the water surface crossed is wide, the middle section which is over the water should be straight, and the two ends of the connecting up to the straight section should be continuous S-curves. The S-curve should continuously-derivably connect up to the continuation of the curve.
The elevation of the middle part of the raised bridging section should follow bridge height regulations for their minimum height, to allow ships to pass under the bridge.
The bridge sections on both shorelines should be at the same heigth as the bridge-tagged roads and railways on the samek shoreline so that the two can align midair and neither of them overshoots the other.
For the short bridge case, this clearance should be much smaller prioritising the not too steap slope on both sides of the bridge.
Curve sections where there is violent dip should also be elevated to become level by inserting a birdge section across the valley.
All these sections should be flagged as bridges (with possible distiction for the ramps leading up to the bridge on the two sides and distinction for the short arched bridge vs the longer straight bridge).
This raising should also be done when the curve is not crossing the body of water fully, but only hanging in above the water.
This is necessary, because later this hanging section might be connected up to another bridge making bridged cross-roads above the water.
The ramping section leading up to an elevated road or railway section should smoothly join with the continuation of the curve on the ground level and should not go under ground.

**Bridge approaches.** Set the common deck height first. Size the two approaches independently along the original curve. “Short approach” and “Long approach” set minimum horizontal runs of 32 m and 125 m respectively by default. These apply to the bridge’s own profile. A separate ground road that joins the raised bridge gets its ramp in step 14.

“Road approach slope” and “Rail approach slope” both default to 12%. Measure the steepest part of the S-curve in metres of rise per horizontal metre. Allow for the original ground slope when sizing each side. Preserve clearance, smooth joins and existing connections even where there is too little space to meet the target slope.

**Checking placement in F8.** The first view shows uncut centrelines before intersection fitting, with roads in cyan and railways in violet. In streamed terrain mode these lines come from the terrain paint, which precedes all placement controls. Keep them visible when the local mesh arrives. The default F8 cycle continues through rounded outlines, geometry status and GPU upload status, then returns to normal rendering at the same camera pose.

Read **REQUESTED** as the current edit and **SHOWN** as the value used to build the visible result. While a replacement is pending, keep the previous outline with its own settings. Prefer a completed result that matches the current settings, including when an edit is undone. If a control affects a later stage, **SHOWN** names the view where the change can first be checked.

| Control | Default build | Full diagnostics |
| --- | --- | --- |
| Bank, terrain lift, bridge heights and approaches, total collider height | Rounded | Volumes |
| Transition each way | Rounded | Sharp |
| Corner radius | Rounded | Rounded |
| Boundary blend | 3D | Fill |

A parameter can change without visibly moving the outline. For example, a slope limit that already allows the minimum run leaves that run unchanged. “Road approach slope” affects both the bridge profile in step 8 and the connecting road in step 14. When only the latter changes, inspect the fitted outline or 3D road. Reuse unchanged contact detections, but recalculate transitions when either the road slope or the transition distance changes.

Make each view available as its own calculation finishes. Keep the earlier results accessible while the worker computes later steps, including after switching away and back. In full diagnostics, the fill is inspectable before decorative details or GPU upload finish. Keep full placement local to the camera. Inspection alone never changes wheel support, traffic or normal mesh coverage.

9. Extrude the curve into a 3D collider with rectangular circumsection.
Centre the railway rectangle on the rail-head plane. Apply the 210 mm allowance before searching for intersections and only once.
Extrude a rectangle along each curve with the width of the road or railway. The configurable total collider height defaults to 3 metres, extending 1.5 metres in each direction along the local up-vector from the central ribbon.
This value should be not too heigh, so that roads or railways going above each other won't get missjudged as connected in the following steps.
The orientation of this rectangle should follow the orientation of the up-vector of the curve.
The curve should run through the center of the rectangular intersection.
As this extrusion follows the up-vector, it should twist and turn along the curve.

Use fewer rectangles where the cross-section changes slowly. Keep the original curve samples for terrain, clearance and paint. Combine consecutive samples into sections up to 4 m long only when the four corners at every skipped sample remain within 1 cm of their interpolated positions. Keep both ends and every change of width or bridge role. Apply this same simplification through turns. A change of heading alone must never trigger dense subdivision. When the inner edge would reverse, use a chord across the turn projected onto the local bank plane to spread the change of direction over a ribbon width. Share each adjusted rectangle between adjacent sections. Keep the original direction where the chord would point towards a returning leg. Preserve genuine self-crossings, bank and the unchanged source curve. These limits control the approximation before testing. They never filter a detected contact.


10. Find intersections
Test for intersection between the extruded shapes. Each intersection should be stored with the two curves intersecting (self-intersection should also be possible for the case where curves are turning in a loop) and the two closest point along the two curves to the intersecting part.

**No extra rules may discard an intersection.** Test the extruded rectangles at their actual ribbon widths. Their configured height is the only allowance for elevation differences. Record every physical intersection found in this step, including self-intersections. Do not require a minimum length or area of overlap, a fraction of the road width, a minimum number of samples, a particular angle, a lateral tolerance, an endpoint distance or a particular map tag. A spatial search may skip a pair only when it proves the volumes cannot meet.

Use a spatial hash for every intersection sweep. Project the full bounds of each extruded section into 12 m square cells, including the far edge and using floor division on both sides of the origin. Test each candidate pair in its first common cell only. Visit cells in row order and sections in curve order so that the hash table cannot change the order of the hits. Always check the actual 3D volumes, including when revisiting adjusted approaches.

Keep the original intersection records available for the tested-volume view. Grouping and fitting may change how a contact is represented. A change in the measured extent, number of section pairs or classification must never erase the original detection, discard either curve or cancel pavement generation. Do not use a later overlap caused by fitting or rounding to create a connection that was absent at the intersection step.


11. Identify shared intervals between lanes.

Where consecutive sections of two ribbons intersect, keep the entire shared interval on both curves, however short. Preserve each lane’s markings. Changes in elevation or bank during fitting must never collapse a shared interval into a single point.

**Sample both lanes.** A station is a sample at a distance along a curve. Include both ends of the overlap and every original station inside it from either lane. Map each sample to the same fraction of the other lane’s overlap, reversing the correspondence for lanes that run in opposite directions.

A crest or dip can lie between two stations of equal height. For each original curve segment, estimate the vertical departure of its cubic midpoint from the straight grade as `abs(tangentZ₁ − tangentZ₂) × segmentLength / 8`. At 1 mm or more, also sample the midpoint of the part inside the overlap and its counterpart on the other lane. Make this decision once from the original geometry. The threshold controls extra sampling only. It never filters a contact.

12. Determine a shared up-vector at each contact.

A jagged bridge edge can arise when neighbouring lanes have different sample spacing. For example, A overlaps B and B overlaps C. If alternating samples on B use only A or only C, the fitted height can jump between two planes. At each sample, follow all confirmed overlaps that contain that station. Evaluate each participating lane once, even when the overlaps form a cycle. These extra evaluations contribute to the plane without adding duplicate stations or creating a direct A–C traffic connection. A separate deck passing overhead stays independent.

Normalise the sum of the participating up-vectors. Where railways are present, use only their up-vectors and preserve a lone through track’s orientation and height. If the resulting plane has no usable vertical component in its normal, keep the contact and use a level plane.

13. Level the intersecting lanes on the shared plane.

For the shared unit normal `n`, choose the largest value of `dot(n, position)` among the participating roads, or among the railways alone where they have priority. Move each adjustable centreline vertically onto that plane. This preserves the cross-slope, so two lanes can meet smoothly at their edges even when their centreline heights differ.

**Staggered ends.** If C ends while A and B continue together, an immediate switch to the A–B plane can leave a step across both lanes. Carry the ending plane into the continuing samples and ease its influence to zero over “Transition each way” using the cubic blend in step 14. Shift the continuing plane as a unit. Give railways priority and, for roads alone, carry over only an upward correction from the wider overlap. The result should be independent of lane order and sampling direction.

14. Fit junctions and smooth the approaches.

**Railway points.** Where a branch ends at a through track, snap its end to the intersection and align its tangent with the through track.

**Ordinary junctions.** Where both roads follow the ground, blend the height and up-vector corrections over “Transition each way”, measured along each road in both directions. The default is 8 m. Keep every contact exact where several transitions overlap. For a shared interval, blend back to the original curve outside its ends. Terrain lift and boundary blending have separate 5 m defaults.

**Ground road joining a raised bridge.** Once step 10 has established a contact, check whether a ground road must rise to meet a deck, arch or bridge approach. Measure the rise from the original road to the final shared plane at the junction. Use “Transition each way” as the **minimum** run on the connecting road. Extend it where needed for “Road approach slope”. Leave the bridge’s own approach lengths under step 8.

For an isolated junction on level ground with enough room, the cubic blend `3t² − 2t³` has its steepest point halfway along the ramp. Here `t` runs from 0 at the foot to 1 at the junction. The peak derivative is 1.5, so the required horizontal run on each side is `max(transition distance, 1.5 × rise / grade)`. Express the grade as a fraction, for example 0.12 for 12%.

| Rise | Transition each way | Road approach slope | Run per side |
| ---: | ---: | ---: | ---: |
| 0.32 m | 8 m | 12% | 8 m |
| 2 m | 8 m | 12% | 25 m |
| 2 m | 40 m | 12% | 40 m |

On an open road, walk outwards separately in each available direction, allowing for the original ground profile as in step 8. If the ground road ends at the junction, only its approaching side needs a ramp. If the road is too short, keep the connection even if the resulting grade exceeds the target. On a closed road, wrap across the seam and limit the adaptive extension to half a lap. Include quarter points along the ramp so even a short transition is sampled between widely spaced stations.

Check the full width again wherever a bridge profile, turnout or approach has changed the ribbon. Collect the required lifts at the affected cross-sections and apply their maximum once. A road-only junction can rise together. An isolated approach can rise even if it has no intersection to fit.

At a banked railway the road can extend well beyond the rails. Extending the rail plane all the way to the road edge can put that edge below the ground. Keep the railway height and bank, then lift the exposed road boundary in step 17 and the free pavement between the boundary and the rails in step 17a. Check the finished triangles against the original terrain. Keep the original tested rectangles visible in F8 and continue through both outlines and the triangulated fill.

**Checks in F8.** On Petőfi Bridge in Budapest and on Quaibrücke in Zürich, follow the outer edge through changes in lane count. Look for alternating heights between samples and abrupt steps where a lane ends. Compare the rounded outline with the finished 3D surface to distinguish a lane levelling problem from a spike introduced during triangulation.

For a junction like the one near the Budaörs hangar, follow the side road from ground level to the raised crossing. Check that the road stays connected when the slope limit is reduced. Where there is room and the slope limit controls the run, the ramp should begin farther from the junction.

**Traffic network.** Build the simplified routing graph from the confirmed intersections and the lengths of the connecting path segments. Keep the extra samples used for lane levelling and ramp fitting out of the junction list.

15. Create the topdown merged 2D outlines
For the railway embankment and the roadbodies a continuous 2D outlined should be formed. This should only connect previously intersecting ribbons.
To form this first take the 2D ribbons as a starting point. These are the same ribbons going along the curves with the previously used width.
Create an outline curve around the ribbon in a way that the intersecting ribbons add app to a single merged outline (union boolean operation).

Both the sharp and rounded unions can create edges with no exact match to an original ribbon edge. Keep these edges. Recover their contributing intervals from the connected ribbons on the same level. If a blend has no local weight, derive the height from that same surface. Never require an edge midpoint to be within a tolerance of a source segment. Preserve both F8 outlines and continue through the filled surface.
The boolean union operation should behave as there is an infinitely high and deep vertical extrusion of the ribbons, so that they can intersect even with some height differences.
At junctions this leads to sharp edges, where at least two ribbons meat the should be a sharp corner at this stage.
At this stage the actual height of the pavement is not yet determined.

16. Grow the pavement at sharp inside corners.

Keep the sharp 2D union from step 15 for comparison. Reduce abrupt changes of direction by adding pavement. Every point of the sharp footprint must stay inside or on the finished footprint. Equal total area alone is insufficient. Verify that subtracting the finished footprint from the sharp one leaves nothing.

Make the extent of smoothing configurable in metres. Measure along the continuous outline across as many source samples as necessary. Move or replace the existing outline vertices throughout the affected stretch. Leave the original centreline, detected contacts and sharp comparison view unchanged. Limit growth where a real obstruction, a protected opening or an approach cut limits the available space. Dense sampling alone must never limit it.

The following are candidate methods. Choose by the resulting outline, preservation of connectivity and generation time. No particular method or radius is required.

- **Disk closing**. Apply [morphological closing](https://homepages.inf.ed.ac.uk/rbf/HIPR2/close.htm) to each eligible region separately. Offset outwards by R with round joins, merge the offset polygons, then offset inwards by R once. [Polygon offsetting](https://angusj.com/clipper2/Docs/Units/Clipper.Offset/Classes/ClipperOffset/_Body.htm) requires consistent winding for outer boundaries and holes. This fixed sequence rounds recesses and can close a hole that cannot accommodate the disk. Restrict additions to permitted gaps and union with the sharp footprint to guard against numerical loss.
- **One-sided curvature smoothing**. Adapt [neighbour averaging](https://graphics.stanford.edu/courses/cs164-10-spring/Protected/10cs164-05-10.pdf#page=8) to the continuous boundary. For each point P, sample A and B the same physical distance back and ahead. Project the displacement `(A+B)/2 − P` onto the outward normal of the pavement and keep only its positive part. Scale this displacement by a configurable fraction. Compute all displacements from the same input, including the vertices between the ends of the smoothing interval. This reduces local curvature in recesses in one pass. It does not guarantee a global curvature minimum. Check the entire swept area, since moving vertices outwards alone cannot guarantee containment between vertices.
- **One-sided corner cutting**. Adapt [Chaikin’s construction](https://www3.cs.stonybrook.edu/~qin/courses/geometry/subdivision.pdf#page=4) to a uniformly spaced outline. On each eligible concave turn, connect the quarter points of its two arms nearest the corner. Keep only the added wedge outside the original pavement. Leave convex turns and protected edges fixed. One pass gives a bevel. A small fixed number of passes gives a softer bend at the cost of more vertices. Do not subdivide the whole network repeatedly.

16a. Perform a second Boolean union after rounding.

Keep the connected components and the separate height levels established **before** smoothing. Within each component and level, merge the sharp footprint with its growth patches, remove internal seams and reconstruct the outer boundaries and holes. A gap enclosed by already connected pavement can disappear. An island that still fits between the rounded edges stays open. Do not assume that the number of holes stays constant.

**The second union must never connect previously unconnected segments.** Even if two expansions touch or overlap in plan, preserve a gap between disconnected approaches. Protect unrelated passages and never join an overpass to the route beneath it. A distant connection elsewhere in the network does not authorize a local crossing. Rounding must not create a traffic connection. Show the post-merge loops in the rounded outline view and use those same loops for heights and triangulation.

Check the result on the following cases.

| Input | Required result |
|---|---|
| The same junction with sparse and dense outline samples | Rounding spans the same physical distance and replaces any intermediate sharp vertices. |
| A small enclosed gap surrounded by a single connected junction | Growth may close it. The merged outline, surface and supports must agree that the hole is gone. |
| A larger island with space outside the growth region | Its remaining boundary forms a hole in both the final outline and the triangulation. |
| An independent road inside a gap, or two disconnected ends closer than the growth distance | The gap stays open. Neither touching pavement nor a new traffic link is allowed. |
| Two projected crossings at different heights | Each level retains its own outline and surface, even if a ramp connects them elsewhere. |
| A wide road beside a densely sampled bend | The open interior has balanced triangle sizes. Local detail stays local and generation takes no additional refinement passes. |

17. Add height coordinate to the topdown outlines.
The height should be an interpolated value between the height values on the edges of the ribbons contributing to the outline. This shouldn't only take into account the exact location but rather smooth out the height values in a few meter proximity (around 5 meters).

17a. Triangulate the final outline once.

Locate each interior sample by walking from the previous triangle. If a hole or a gap interrupts the walk on a large surface, look up nearby triangles in a 4 m spatial hash. Update the index as triangles change. Check the current triangles in face order and fall back to a full search if needed. The index must never cause a sample to be dropped or change the choice at a shared edge.

Measure the membrane residual relative to the local sum of absolute edge weights so that short rail constraints do not amplify floating-point noise. Enforce all measured terrain intersections. A connected sheet spans gaps in the native terrain at its solved elevation. A sheet without any terrain faces waits for terrain data.

Use a 5 m target for interactive pavement triangulation, with 3.75 m nominal lattice spacing. Reduce samples on the rounded corner arcs while retaining both tangency points. Keep the original sharp outline, prescribed elevations and rail constraints. Where a road approach guide extends outside the rounded rim, end the guide at the first perimeter crossing. Space the rows from that target and preserve the perimeter, seams, rail positions, approaches and terrain witnesses. When recovering a crossing on the micrometre contour grid, reuse an existing knot within one grid unit of the guide. Skip clipping only for terrain faces whose closed horizontal bounds are disjoint from the pavement triangle.

Place the interior samples on evenly spaced staggered rows. Use a local cavity fill (constrained Bowyer–Watson insertion). For each point, start with its triangle and visit adjacent triangles whose circumcircles contain the point. Stop at the fixed perimeter, holes, shared seams, approach lines and rail positions. Remove the affected triangles together and join the new point to each edge of the opening once. This avoids building temporary triangles and repeatedly changing their diagonals.

Split both sides together when a point lands on a shared edge. Preserve any pin surrounded by the opening with a local split. Look up nearby boundary edges and crossing constraints in spatial bins. Dense samples on a bend must not spread across the road. Verify edge lengths, coverage, winding and shared edges.

Interpolate the fixed heights like a stretched membrane in a direct, non-iterative calculation. Check the boundary against the existing terrain before building the mesh. Collect interior clearance requirements together, apply the largest required lift at each free vertex once and verify every face. Preserve fixed heights and the existing terrain throughout.

Index the published pavement triangles in a 2 m spatial hash using signed horizontal coordinates. Include every cell touched by each closed triangle bound, including a cell across a boundary. For each truck tyre query, look up its cell and use the exact submitted triangles and normals. Choose the reachable surface using chassis height and previous wheel contact so that a bridge never steals support from the road below. Query terrain only when the pavement supplies no support.

18. Enchance the previously triangulated surface with road and railway specific procedural details.
Continuous 3D mesh should be formed along the curves. For roads this should be a ribbon (with possibly a middle line painted on). For railways this contains the two parallel rails, the sleepers underneath and the railway embankment.
The rails and their sleepers should correctly sit on the top of the previously created triangulated embankment surface.
The width of the road and railway should keep the regulatory values and could possibly be influenced by data read from the road network database.
**Standard gauge through curves.** Generate the rail heads and webs procedurally from the solved running plane. For centre `C`, unit tangent `T` and perpendicular banked up-vector `U`, use the lateral unit vector `L = normalize(U × T)`. The two inner running faces pass through `C − 0.7175 L` and `C + 0.7175 L` in metres. Extend each head 70 mm outwards. Measure the 1,435 mm gauge across the banked track plane. A horizontal map projection shortens this distance on a bank.

Split each span at its midpoint if it exceeds 0.65 m or if either inner face departs from its chord by more than 0.35 mm at the quarter, half or three-quarter points. Share the end ring between adjacent spans. Check the finished mesh by cutting the two inner triangle edges with a plane perpendicular to travel at intermediate distances. Their separation must be within 1 mm of nominal. This is a mesh accuracy target. Keep the source geometry even where a tight bend calls for further local correction.

At railway points, the branches share a single pair of running rails on the common approach. Use the same track frame for the wheel paths and the steel. Load the sleeper and fastening sections from `rail-station.fbx` and fit them to the formation. The rail cross-section and its sweep are independent of FBX.
The elevation of the roads must follow the ribbons projected on the curves with smooth interpolation between the elevation sampled from the ribbons associated with the curves participating in the intersection.
Embed the rails in the road at level crossings.
At a level crossing, keep the railway's height and bank continuous. Bring the road surface flush with the tops of both rails so that a tyre crosses without a step.
Space sleepers every 0.65 m along each continuous source alignment. Retain the distance from the original start when clipping into camera windows. Carry that spacing through crossings and turnouts, omitting only shared or embedded bays. Seat the timber on the actual formation even where the ballast rises slightly.

On open track, seat the sleepers on the bed below the rails. At the crossing, fill the space around the rails up to the running surface and leave the rail heads exposed.
Here the railway's elevation and normal vectors have higher priority than the road's.
All the geometries must be continuous without visible seams at the intersections or anywhere else.
Use the rounded and merged borders from steps 16 and 16a for the road details.

17. Additional pilars or continuous foundation geometry should be added underneath the pathsegments hanging in midair.

18. Road railings should be added along the previously created road outlines if the given road outline sits above ground by at least 0.5 meters. Leave connected approaches open. Space the posts evenly along each continuous railing, measuring the full length over bends and slopes. Use a target spacing of 2 m and divide the length into equal intervals with posts at both ends. Include the closing interval of a loop and place only one post at the seam. Subdividing the outline must leave the spacing unchanged.

Following all these instructions should guarantee that the road and railway geometries are smooth and form continuous connections without any seams.
The sections flagged as bridges should receive an appropriate prodecural bridge geometry while the actual pavement on the bridge should still remain the same continuous one as anywhere else.


