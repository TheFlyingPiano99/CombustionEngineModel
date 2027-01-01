# T4 equipment verification

## Scope

Linux headless build with Clang 19, railway support and the FBX exporter enabled. Run the tests through CTest from the configured build directory. The controls were reviewed through the input handlers, UI action tests and simulation commands. These checks do not include an interactive keyboard or camera playthrough.

## Workshop and models

- `engine_scene` exercises a rotated T4 outside the marked bay, doorway and ramp rejection, ignition and loose-cargo guards, stale selections, a second truck, retained equipment across workshop changes, crane repair, trailer picking and crossing protection.
- `workshop_ui` and `rml_ui` check the workshop and Vehicle Bay actions. Z takes crane input priority. Space uses a press edge and the last highlighted fitting. Menus, camera changes and focus loss clear queued crane motion and require neutral controls.
- `fbx_models` and `fbx_roundtrip` check stock bindings and model export. Blender 4.3.2 contact checks found all six supports touching both rail and step. Both downpipes cleared each other and the body at −25, 0 and +25 mm of engine displacement.
- A Blender edit moved one Hook vertex 1 mm and reloaded all 16 parts. Changing the binding case or removing TipSheave produced a named model error.
- `equipment_pose` checks the posed mesh against physical anchors at opposite slew, elevation and extension limits with nonzero chassis roll, pitch and yaw. It also checks the drawbar ring and suspension rod under opposite wheel deflections. The comparison tolerance is 0.00005 in the respective mesh coordinates.

## Lifting and towing

- `equipment_physics` starts with the boom positioned for each radius. Motor commands hoist and slew the 35 kg parcel, lower it, release, rehook and return it to the ground. The parked pintle is fixed. The sprung trailer stays coupled for all nine positions. Deck offsets are 1.08, 0 and −1.17 m fore and aft, with lateral offsets of −0.64, 0 and 0.64 m. Tests interrupt power under load, then require a neutral command before restarting.
- The towing fixture groups 2 ms substeps into 30, 60 and 144 Hz frames. Each run measured 4.492 mm peak hitch error, 0.488 rad peak articulation, 511.4 N peak vertical hitch reaction and 3.29 × 10⁻⁸ J residual chassis kinetic energy after four seconds of braking. Separate checks cover one-wheel bumps, a crest and recovery from excessive articulation.
- `delivery_trip` checks the stock shared circuit, lights, battery, motor isolation, capture range, equal-distance ties, stale prompts, release and a withdrawn map window with a coupled trailer and hooked parcel. Empty trailers grant neither bare nor crane trucks automatic pickup.
- `trailer_trip` runs powered lift, hold and lower commands at 30, 60 and 144 Hz, checking front axle load and stability. Its two-T4 fixture uses the actual pickup parcel, stock electrical circuit and deck contacts. A second T4 lifts it onto a parked flatbed. The timber T4 couples, reverses and tows it over a 45 mm bump. The fixture prescribes the local pintle trajectory and translates the rig to the recipient district. It verifies one stored payment. The inter-district road journey is outside this fixture.
- `delivery_physics` covers loose cargo and spilling. `delivery` covers mixed carriers, interrupted writes, fallback and switching back to earlier formats. The pre-change reader compiled from the previous store source refused a version 3 record and left the file unchanged.

## Installation

Install to an empty prefix with `cmake --install` and run `bin/PassingThrough --check-install`. Replay the scene, model, pose and trip tests using that prefix's models and engines. The optional `engineer_girl.vrm` was absent, so the simulator used its built-in procedural engineer. No external map download was needed.
