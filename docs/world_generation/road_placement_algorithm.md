# Procedurally Enchanced Road and Railway Placement

The program uses a procedural system to interpret the road and railway network fetched from an online database
and adds mesh-based roads and railways, that follow continuous smooth curves.
These curves are also used by the integrated trafic system, that plans routes along these paths.
The geometry generated along these curves has smooth connenctions so that vehicles can ride on them without problems.
The same approach is used for the railway and the road network.
Here, we describe the procedural path building algoritm.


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


9. Extrude the curve into a 3D collider with rectangular circumsection.
Extrude a rectangle along the curves with the width of the road or railway and the height of a arbitrary parametrisable number accounting for the vertical offsets and errors in the terrain elevation (thus road elevation) something around 1 m above and below the central ribbon.
This value should be not too heigh, so that roads or railways going above each other won't get missjudged as connected in the following steps.
The orientation of this rectangle should follow the orientation of the up-vector of the curve.
The curve should run through the center of the rectangular intersection.
As this extrusion follows the up-vector, it should twist and turn along the curve.


10. Find intersections
Test for intersection between the extruded shapes. Each intersection should be stored with the two curves intersecting (self-intersection should also be possible for the case where curves are turning in a loop) and the two closest point along the two curves to the intersecting part.


11. Identify intersecting sections
When there are multiple subsequent intersecting sections along two geometries, this should be treated as the geometries are actually lanes of the same wide pathway.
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
The boolean union operation should behave as there is an infinitely high and deep vertical extrusion of the ribbons, so that they can intersect even with some height differences.
At junctions this leads to sharp edges, where at least two ribbons meat the should be a sharp corner at this stage.
At this stage the actual height of the pavement is not yet determined.

16. Smooth out the sharp corners. Apply smoothing on the 2D lines to get rid of the sharp corners of the 2D topdown outline resulting from the previous boolean union operation.
Make sure that this smoothing is not reducing the aera inside the outline only possibly grows it. This is important because we don't want roads to shrink near junctions.

17. Add height coordinate to the topdown outlines.
The height should be an interpolated value between the height values on the edges of the ribbons contributing to the outline. This shouldn't only take into account the exact location but rather smooth out the height values in a few meter proximity (around 5 meters).

17. Triangulate the area outlined by the topdown outlines.
The height of the vertices should smoothly interpolate between the height of the outlines Use some quasy soap-water surface method.

18. Enchance the previously triangulated surface with road and railway specific procedural details.
Continuous 3D mesh should be formed along the curves. For roads this should be a ribbon (with possibly a middle line painted on). For railways this contains the two parallel rails, the sleepers underneath and the railway embankment.
The rails and their sleepers should correctly sit on the top of the previously created triangulated embankment surface.
The width of the road and railway should keep the regulatory values and could possibly be influenced by data read from the road network database.
Railway intersections should crrectly form railway points. So the two pairs of the rails should merge into a single pair.
The elevation of the roads must follow the ribbons projected on the curves with smooth interpolation between the elevation sampled from the ribbons associated with the curves participating in the intersection.
The road-railway intersections should create rails embeded in the road.
Here the railway's elevation and normal vectors have higher priority than the road's.
All the geometries must be continuous without visible seams at the intersections or anywhere else.
The borders of the roads where multiple roads are joining should be rounded. This should be achieved by something similar to a metaball but still computationally cheap.

17. Additional pilars or continuous foundation geometry should be added underneath the pathsegments hanging in midair.

18. Road railings should be added along the previously created road outlines if the given road outline sits above ground by at least 0.5 meters.

Following all these instructions should guarantee that the road and railway geometries are smooth and form continuous connections without any seams.
The sections flagged as bridges should receive an appropriate prodecural bridge geometry while the actual pavement on the bridge should still remain the same continuous one as anywhere else.


