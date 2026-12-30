# Procedurally Enchanced Road and Railway Placement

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
This layout is directly used to render road and railway textures on lower LODs.
But for high LOD the roads and railways are represented with a procedurally generated 3D mesh.


4. Trace the loaded network with smooth curves.
The curves should also contain a smoothly changing up-vector which is garanteed to be perpendicular to the curve.
This vector should be sampled from the underllaying terrain geometry's calculated normal vector.
With the curves the type of the road should also be stored (road / railway / type of road).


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

Make the minimum horizontal length of the sloped approaches configurable for short and long bridges. Also make the maximum longitudinal slope of bridge approaches configurable for roads and railways. Measure the absolute rise per horizontal distance along the curve. A 12% setting means a maximum of 0.12 m of rise per horizontal metre at the steepest point.

Size each side independently after establishing the common deck height. Lengthen the approach along the original curve to respect the peak slope through the smooth transition. For example, on flat ground the cubic S-curve needs at least 1.5 times the height difference divided by the maximum slope. Preserve clearance, the continuous join at each end and existing connections. A short available approach must never be a reason to discard a curve or a contact. This setting applies only to bridge approaches.


9. Extrude the curve into a 3D collider with rectangular circumsection.
Centre the railway rectangle on the rail-head plane. Apply the 210 mm allowance before searching for intersections and only once.
Extrude a rectangle along the curves with the width of the road or railway and the height of a arbitrary parametrisable number accounting for the vertical offsets and errors in the terrain elevation (thus road elevation) something around 1 m above and below the central ribbon.
This value should be not too heigh, so that roads or railways going above each other won't get missjudged as connected in the following steps.
The orientation of this rectangle should follow the orientation of the up-vector of the curve.
The curve should run through the center of the rectangular intersection.
As this extrusion follows the up-vector, it should twist and turn along the curve.


10. Find intersections
Test for intersection between the extruded shapes. Each intersection should be stored with the two curves intersecting (self-intersection should also be possible for the case where curves are turning in a loop) and the two closest point along the two curves to the intersecting part.

**No extra rules may discard an intersection.** Test the extruded rectangles at their actual ribbon widths. Their configured height is the only allowance for elevation differences. Record every physical intersection found in this step, including self-intersections. Do not require a minimum length or area of overlap, a fraction of the road width, a minimum number of samples, a particular angle, a lateral tolerance, an endpoint distance or a particular map tag. A spatial search may skip a pair only when it proves the volumes cannot meet.

Keep the original intersection records available for the tested-volume view. Grouping and fitting may change how a contact is represented. A change in the measured extent, number of section pairs or classification must never erase the original detection, discard either curve or cancel pavement generation. Do not use a later overlap caused by fitting or rounding to create a connection that was absent at the intersection step.


11. Identify intersecting sections
When there are multiple subsequent intersecting sections along two geometries, this should be treated as the geometries are actually lanes of the same wide pathway.
Keep the full shared interval however short it is. Changing the elevation or bank must not turn a shared interval into a point just because its measured length changed.
Nevertheless the road paintings should stay on bot lanes as if the roads where only single lane.


12. Twisting the intersecting parts to enforce smoothness
For each intersection, the up-vector of the two participating points should be the same. This shared vector value should be obtained as normalised average between the two original up-vectors. At road-railway intersections the railway-curve's up-vector should remain unchanged and the road-curve's up-vector should get the railway's up-vector as it railway smoothness has a bigger priority.


13. The elevation of the intersecting segments (the multi-lane case) should be brought to the same level, so there is no jump between them.
This should be achieved by resizing the lower-positioned curve so that it is in the same virtual 2D surface with the other curve where we assume that in distances comparable to the distance between the two curves the 2D surface can be aproximated to have 0 curvature. We say that the normal vector of this 2D surface is the same as the (now unified) up-vector of the two curves.


14. Railway points
For intersections between curves associated with railways, the end of the curve (which is near it's end and not being continued in both directions), should get the same tangent direction at it's ending as the other curve's tangent at the point of intersection. And it's ending should snap to the intersection point along the continuous curve.


14. Smooth out the transition to the modified up-vectors along the curves
Spreading from the points participating in intersections with the now modified up-vector, make a smooth interpolation along the curves.
This smoothing should only spread for a not too large, parametrisable value; something around 5 meters in both directions along the curve.
For the segment-intersections only in on the two sides of the segment and not inside the segment.
This smoothing should make the up-vector change smoothly even when this requires the altering of positions along the curve.


14. Build simplified trafic network from the curves and intersections.
Based on the curves and their intersections a simplified representation should be built, which only stores connections between two intersections and path-segment lengths.
It doens't care about the shape of the curves nor the up-vectors associated with it.
This simplified version could be used by the trafic system for route planning.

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

Distribute interior samples evenly at a chosen physical spacing. Dense samples on a bend must not create a dense fan across the road. Constrain the perimeter, surviving holes, shared seams, approaches and rail positions. Insert each site once and update only adjacent triangles. Verify edge lengths, coverage, winding and shared edges.

Interpolate the fixed heights like a stretched membrane in a direct, non-iterative calculation. Check the boundary against the existing terrain before building the mesh. Collect interior clearance requirements together, apply the largest required lift at each free vertex once and verify every face. Preserve fixed heights and the existing terrain throughout.

18. Enchance the previously triangulated surface with road and railway specific procedural details.
Continuous 3D mesh should be formed along the curves. For roads this should be a ribbon (with possibly a middle line painted on). For railways this contains the two parallel rails, the sleepers underneath and the railway embankment.
The rails and their sleepers should correctly sit on the top of the previously created triangulated embankment surface.
The width of the road and railway should keep the regulatory values and could possibly be influenced by data read from the road network database.
Railway intersections should crrectly form railway points. So the two pairs of the rails should merge into a single pair.
The elevation of the roads must follow the ribbons projected on the curves with smooth interpolation between the elevation sampled from the ribbons associated with the curves participating in the intersection.
The road-railway intersections should create rails embeded in the road.
At a level crossing, keep the railway's height and bank continuous. Bring the road surface flush with the tops of both rails so that a tyre crosses without a step.
On open track, seat the sleepers on the bed below the rails. At the crossing, fill the space around the rails up to the running surface and leave the rail heads exposed.
Here the railway's elevation and normal vectors have higher priority than the road's.
All the geometries must be continuous without visible seams at the intersections or anywhere else.
Use the rounded and merged borders from steps 16 and 16a for the road details.

17. Additional pilars or continuous foundation geometry should be added underneath the pathsegments hanging in midair.

18. Road railings should be added along the previously created road outlines if the given road outline sits above ground by at least 0.5 meters.

Following all these instructions should guarantee that the road and railway geometries are smooth and form continuous connections without any seams.
The sections flagged as bridges should receive an appropriate prodecural bridge geometry while the actual pavement on the bridge should still remain the same continuous one as anywhere else.


