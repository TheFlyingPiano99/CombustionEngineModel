# Scheduled railway traffic

## Why

The simulator builds railways and crossings, but its shared traffic network currently serves road vehicles only. Scheduled steam trains need the track geometry, point settings, station stops and vehicle motion to agree from the leading wheel to the last wagon, even as the world streams around them.

## What Changes

- Publish connected rail paths alongside roads in `trafficNetwork()`. Fit smooth transitions through bends and preserve 1,435 mm between running faces in the local track plane through curves, seams and working points.
- Give points moving blades, a hand lever and a visible position indicator. Coordinate manual and automatic throws with train reservations and existing road crossings.
- Discover named stations during play, fit platforms and buildings to the track, and run preconfigured automatic services with departure times and stops.
- Generate all rail geometry directly from the alignment, including the running rails, blades, frog and check rails. Keep rail generation independent of FBX.
- Deliver all other authored railway assets in editable FBX, including rolling stock, sleepers, point mechanisms, station modules, lighting, signs, props and detail variants.
- Supply configurable trains of arbitrary length and order with original, hand-painted Belle Époque models inspired by Studio Ghibli and historical European prototypes. Animate the running gear and illuminate the line at night.
- Model traction, couplers, braking, sprung motion, derailment and cargo forces on each wagon.
- Generate long, continuous steam meshes from particle motion, link exhaust to engine load and valve timing, and expose the same generator to other smoke sources.
- Give trains a dedicated simulation and GPU upload worker. Reuse vehicle billboards and reduce distant physics and plume costs while retaining safe operations.
- Once the entire train is beyond visual range, keep each loaded service moving as one simulation point on `trafficNetwork()`. Preserve its timetable and full track occupancy, then restore the same vehicles at their current positions on return.
- Mark active services and their stations on the field atlas with distinct locomotive and station icons. Selecting a train glides the camera to its locomotive and follows it for inspection while the dispatcher retains control.

## Capabilities

### New Capabilities

- `railway-operations` — point controls, dispatch, route locking and level crossing protection.
- `railway-stations` — online station discovery, placement and automatic timetable service.
- `rolling-stock` — configurable consists, period models, running gear and lighting.
- `train-dynamics` — traction, braking, suspension, derailment and wagon-local cargo.
- `procedural-plumes` — reusable continuous smoke and steam geometry and locomotive emitters.
- `railway-runtime` — distance scaling, dedicated worker, GPU delivery, performance verification, map pins and train inspection.

### Modified Capabilities

- `simulation-models` — complete, replaceable FBX coverage for railway assets and their live bindings.
- `transport-curves` — continuous rail alignments and a shared distance-based track frame.
- `road-and-rail-surfaces` — gauge-controlled running faces and procedural turnout hardware.
- `route-intersections` — rail connectivity and point identity in the shared traffic network.

## Impact

Extends world route solving, district splicing, traffic publication, crossings, the world clock integration, delivery carriers, vehicle rendering and Vulkan resource management. Adds packaged model and timetable data, a cached configurable station-data client with attribution, deterministic offline fixtures, simulation tests and performance captures. Existing road and delivery lane behavior, route streaming budgets and offline world rendering must remain usable.
