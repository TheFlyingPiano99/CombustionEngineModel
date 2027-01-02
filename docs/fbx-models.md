# Editing simulator models

The Vulkan workshop loads tagged FBX meshes from `assets/models` under the resource root printed by `--check-install`. Edit the source catalogue in `assets/models` and rebuild to refresh the development copy. Windows and Linux packages use `share/PassingThrough/assets/models` alongside the top-level `bin` directory. macOS uses `Passing Through.app/Contents/Resources/assets/models`. Keep the installed tree intact. The renderer caches each model for the process lifetime. Restart the program after editing.

To test a change without touching the checkout, copy the complete model directory and set the environment variable `ENGINE_MODEL_DIR` to that copy before launching. The directory must contain the files directly, including the `plants` subdirectory. Steam users on Linux can set `ENGINE_MODEL_DIR="/absolute/path/to/edited-models" %command%` in launch options. The installation check always validates the bundled catalogue.

## Editing in Blender

1. Import an FBX into an empty scene. Use **Linear** for vertex colors. Keep the original file name, units, mesh names, UV layers and custom properties.
2. Select the mesh by name in the Outliner. Several meshes are local parts, alternative levels of detail or equipment states that share an origin. Isolate the part before editing. The stock meshes have split corners for hard edges and shader seams.
3. Edit geometry and the **Paint** color attribute. Use attribute color in Solid view to inspect painted meshes. The simulator supplies lighting, glazing, seasonal changes, working instruments and live printed surfaces.
4. Export all required meshes with **Linear** vertex colors, custom properties enabled and animations disabled. Preserve split normals. Keep **ShaderAndBinding** intact, including negative values and values outside the unit square. UV packing, color clamping and welding across attribute seams can destroy bindings.
5. Check the result using the override directory and the tests below. For a first edit, change a patch on the launch's `Hull` and check its overall length stays 4.4 metres.

## Model contract

The stock exporter writes binary FBX 7.4. The importer accepts binary and ASCII FBX via ufbx. Mesh names are case-sensitive simulation tags. The exporter also records them as the custom property `SimulationPart`. Each tag must identify a unique mesh. The importer triangulates faces and applies node and parent transforms, axis conversion and file units.

The simulation uses named rigid parts and per-corner deformation bindings. The renderer supplies the live pose of each part. There are no baked animation clips, skeletons or skin weights in these files. FBX geometry changes do not change collision shapes, hydraulic or engine parameters, pickup definitions or the positions of physical joints.

The first three material components come from linear RGB in **Paint**. The first coordinate of **ShaderAndBinding** stores the signed fourth material component, including gloss, emission, plank caulking and shader selectors. The second coordinate is an integer binding. Keep vertex colors as floats. Some specialized surfaces use these channels for data instead of ordinary color.

| File | Parts and coordinate frames |
| --- | --- |
| `hangar.fbx` | Floor at Z = 0. Furniture uses the V8 reference layout and follows the stand footprint. `WallPlates` carries a zero-based hinge index. `Holder`, `Shade` and `Bulb` pivot at the suspended bulb with local down along negative Z. `Ramps` follows the graded bank. The tank envelope represents one cubic metre. `StandDeck0` through `StandDeck4` follow the engine model enumeration. The radial stand uses crankcase radii for the mounting ring and braces. Its trays stretch to fit the installed accessories. |
| `truck.fbx`, `seven.fbx`, `balilla.fbx`, `saloon.fbx` | Chassis metres, X forward and Z up. `Body` and `Glass` are separate passes. `Lights` uses zero for hardware and 1 through 8 for bulb slots. `WheelLeft` and `WheelRight` are hub-local, spin about Y, and are reused on both axles. `Traffic` and `Road` meshes are separate passenger car detail levels. `Downpipe` joins the moving manifold to the fixed `Exhaust` assembly. |
| `winch.fbx` | Shared by the truck and launch. `Drum` turns about local Y at the shaft. `Housing` and `Fairlead` stay fixed. `Hook` is visible while stowed. `Wrap` and `Lead` follow cable payout. |
| `launch.fbx` | Hull, deck, lantern states, pennant, motor fittings and fishing gear. Oars pivot at the rowlocks with local X along the shaft. The motor and tiller share the solver's gimbal. `Shaft` stretches to the propeller position from the engine drawing. `Collar` is reused at three points along it. |
| `plants/*_a.fbx`, `plants/*_b.fbx` | Two variants for each of 32 species. `Wood` stores bark chart coordinates and relief in RGB and uses shader tag -4.125 for bending. XY is in crown radii, Z in tree heights. `Leaves` contains one attachment triangle per blade in seasonal retention order. The first point gives the stem in tree-height units. RGB at corners two and three gives the length and half-width vectors in metres. The third corner's shader value is the tint. Preserve corner order. |
| `plants/palette.fbx` | The three swatch strips hold summer, autumn and bark RGB in species order. Both variants share these colors. |
| `compass.fbx` | Case radii. `Case`, `Lid`, `Dial` and `Needle` use the existing compass transforms. The fourth value stores polish. |
| `map.fbx`, `book.fbx` | The printed surfaces use red and green for print coordinates. `Paper` and `Leaf` store the simulation grid index in the binding coordinate. The map is exported folded, the book open. The solver adds displacement to the edited rest mesh. |

On passenger wheels the first two points of each `RimPinsLeft` or `RimPinsRight` triangle locate a wire spoke or vent. `RimLink` is the corresponding unit segment. The first point of each `StudPinsLeft` or `StudPinsRight` triangle locates a `Stud`. These locator triangles stay hidden in the simulator. The points rotate with the wheel while each fitting retains its cross-section orientation.

Vehicle bindings are bit flags in `src/render/vehicle_parts.hpp`. Values 1 and 2 enable body and wing paint overrides, 4 flattens the contact patch, 8 receives mud tint, 16 marks a mud-covered lug, 32 applies spin and 64 follows tire width. Parts stretched between live endpoints, including shocks, spokes, winch wraps and fishing rod sections, use a unit segment along local +Z.

## Checking an edit

Run the stock binding test with the same override directory as the application. This example uses a single-configuration build on Linux.

```sh
ENGINE_MODEL_DIR="$PWD/edited-models" ctest --test-dir build -R '^fbx_models$' --output-on-failure
```

The test checks the stock catalogue, including the launch length, lamp slots, wheel flags and vegetation bindings. It also loads a hand-authored ASCII quad with a mirrored parent, centimetre units and indexed colors. If you deliberately change a physical dimension, check the corresponding solver parameters as well.

For an independent import check, Blender 4.3 can verify the stock mesh names, custom properties, color and UV layers, and launch dimensions. This optional test runs in a separate process and leaves your open scene alone. Omit `-- "$PWD/edited-models"` to check the source catalogue.

```sh
blender --background --factory-startup --python-exit-code 1 --python tests/check_fbx_blender.py -- "$PWD/edited-models"
```

## Reproducing the stock export

Enable the offline tool with zlib development files installed. The output directory is explicit. The command overwrites stock file names there, so use a separate directory to preserve artist edits.

```sh
cmake -S . -B build -DENGINE_VULKAN_VIEW=ON -DENGINE_MODEL_EXPORTER=ON -DBUILD_TESTING=ON
cmake --build build --config Release --target export_models fbx_model_tests
build/export_models build/reference-models
ctest --test-dir build -C Release -R '^fbx_' --output-on-failure
```

With a multi-configuration generator the executable is usually in `build/Release`. The exporter reloads every file and checks the ordered vertex positions, normals, paint, signed shader values and binding indices against the reference builders. This checks exact round trips on the current toolchain. Floating-point trigonometry can differ across platforms. The stock binding test reads the deployed assets. The scene, boat, workshop UI and Bible tests cover simulation and interaction.

The offline builders live in `tools/models`. They are excluded from normal builds. XML-defined engines and propellers, changing cable and hose paths, terrain, water and live UI content continue to use their existing data sources.

### Delivery crate

`delivery-crate.fbx` uses metres with the origin at the centre of a 0.60 m cube. `Slats`, `Frame`, `Iron` and `Eyes` move together. The winch grips the middle of either iron bar at (±0.32, 0, 0.17) m. Preserve those locations and edit the timber colours in Paint. The 35 kg body and collision box are independent of cosmetic edits.

## Truck equipment

The T4 `Downpipe` contains both formed pipes in chassis metres. Keep their `ShaderAndBinding` bank indices 0 and 1. The upper ends follow the OM352 collectors above Z = 1.04 m and flex down to Z = 0.67 m. The lower bends clear the rails and meet `Exhaust` at X = 0.69 m. Match the 12 vertices of each open ring at a radius of 31 mm.

Export the four related files together. For a local override, copy the complete model directory before replacing these files. The T4 uses +X forward, +Y left and +Z up in metres. See `src/car/equipment_layout.hpp` for the pivots. Preserve the case-sensitive object names and matching `SimulationPart` custom properties. The runtime supplies the motion, so keep each movable part at its own zero pivot.

| File | Parts and motion |
| --- | --- |
| `truck.fbx` | `Body` carries the channels, lamp brackets and three gusseted supports under each running board. `Bed` holds the timber, bearers, stakes and tailgate hardware. `Pintle` takes the ring at (−3.38, 0, 0.49) and `PintleLatch` rotates about Y. |
| `truck-crane.fbx` | `Base` sits on the chassis at (−1.66, 0, 0.925). `Turntable` rotates about Z. `SlewPinion` rotates on the offset spindle. `Boom` rises around the Y heel pin 0.86 m above the base. `ElevationGear` turns with the geared heel. |
| Jib and hoist | `Extension` repeats for the two nested sections sliding along local +X. `ExtensionPinion` turns about Y with rack travel. `Drum` winds about Y at 0.126 m radius, `Wrap` repeats across its width and `BrakeLever` pivots about Y. `GuideSheave` and `TipSheave` turn on Y shafts with total and free line travel respectively. |
| Free line | `Cable` spans a unit along +Z and stretches between guide or wire nodes. `HookBlock` starts at the end of the line. `Hook` swivels about Z at the throat 0.27 m lower. `Latch` hinges on Y. |
| `flatbed-trailer.fbx` | `Frame` and `Deck` use the sprung datum under the floor centre. The floor is 3.00 × 1.948 m at Z = 0.88 m with a front stop. `Ring` sits at (2.72, 0, 0.49). `Leg` folds about Y. `Axle` rolls with the passive beam and `Wheel` spins around Y on both sides. `Spring` and `Damper` move with the beam while `Rod` follows the frame. |
| `delivery-crate.fbx` | `Eyes` includes both end bars at (±0.32, 0, 0.17) and the central bail at (0, 0, 0.37). The bail offers a straight lift without changing the existing 35 kg body. |

### Operating dimensions

The boom telescopes from 2.46 to 6.86 m, slews ±1.56 radians about the rearward centre and elevates from 0.16 to 1.24 radians. On a straight rig, the trailer floor centre is 4.44 m aft of the spindle. At 0.5 radians elevation the maximum horizontal reach to the rope is 6.05 m. Measure to the outside tangent of the 104 mm head sheave, whose centre is 156 mm above the jib along the boom normal. A stock crate inset 0.30 m from the rear and side edges needs about 5.68 m. The load test sweeps a crate between clear ground and nine positions on this deck. Allow more clearance when turning or on a slope.

The drive constants are estimates for an interwar conversion. Reflected torque and back EMF use factors 32, 92, 18 and 16 for slew, elevation, extension and payout respectively, in SI units at the output shaft or rack. Each winding uses 0.076 Ω and 81% geared efficiency. The hoist limits load at 1.4 kN or 5.6 kN·m and the line breaks at 6.3 kN. The circuit supplies actual current. Opening a contact sets the holding brake.

Total payout includes both sliding sections. With 2 m extension and 5 m payout, 3 m hangs below the head. Extending another 0.5 m at locked drum leaves 2.5 m. Guide motion enters endpoint velocity, while the separate paid length rate accounts for line taken up inside the boom. Both attachment and release preserve payout and the free hook body.

### Save compatibility

The truck fleet, refits and trailers last for the workshop session. The delivery ledger retains parcel identity and a geographic checkpoint across restarts. A missing trailer falls back to ground at the checkpoint. Truck and boat records use version 1, vehicle records with rail bindings use version 2 and a trailer binding selects version 3 including any rail bindings. Before rolling back, unload every trailer onto stable ground, allow a checkpoint, exit normally and keep a backup. A build predating wagon support also requires wagons to be clear. Restore the matching models with the executable.

## Railway models

All distances in the rail catalogue use metres. See [railway proportions](railway.md) for wheel centres and vehicle sizes. Use the same linear Paint, ShaderAndBinding and SimulationPart conventions as the other vehicles. Preserve separate rigid parts and their origins. The simulation computes animation from live joints.

* `rail-t93`, `rail-c3`, `rail-a1`, `rail-a2` and `rail-a4` share Body (rail-plane origin), Wheel (hub origin, outside +Y), Axle (centre), Link (unit +X) and Lamp (front lens at origin). The engine adds Pony, Crosshead and unit +X Rod, Piston and Valve.
* `rail-station` contains Station, ClockHour, ClockMinute, Apron, Canopy, PlatformLamp (base at platform level), Platform (one metre along +X), Sign, Sleeper (top at zero), Clip, TieBar, Post, Lever (pivot at origin) and Target (vertical spindle). The running rails and all switch steel are procedural.

The station origin sits at platform height. The track is on the −Y side. Centre the clock faces at Y = ±3.30 m and Z = 7.77 m. Author each hand upright along +Z with its pivot at zero. The renderer rotates the hands separately and mirrors the approach direction on the street face. Keep the apron one metre wide, with Y from 0 at the platform edge to 1 at the building. Five-metre canopy modules bend with the platform.

Run the model exporter to a temporary directory. It reloads each written mesh and checks vertex positions, normals, paint and bindings. Copy the six rail files together when editing the stock catalogue. Run the fbx_models test and the installed application's --check-install after packaging.
