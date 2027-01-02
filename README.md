# Passing Through

[Code signing policy](docs/code-signing.md)

An interactive engine test stand with a vintage instrument panel, a Vulkan cutaway, and a simulated propeller slipstream. The same running engine drives the gauges, exhaust sound, moving parts, and flow visualizations. These are exploratory simulation models, not validated replicas or predictions of real aircraft performance.

[Installation and hardware](docs/installation.md) · [Building release packages](docs/releases.md) · [Steam publication](docs/steam.md) · [Running the stand](#running-the-stand) · [Screenshots](#screenshots) · [System overview](#system-overview) · [UML diagrams](docs/architecture.md) · [Build and test](#build-and-test)

| Engine | Configuration | Test-stand equipment |
| --- | --- | --- |
| V8 | 8.2 L liquid-cooled four-stroke; Curtiss OX-5 size reference | Direct-drive variable-pitch propeller, inertia starter |
| V12 | 27 L liquid-cooled four-stroke; Merlin size reference | Reduction gear, four-blade constant-speed propeller, inertia starter, selectable two-stage supercharger |
| Two-stroke | 50 cc air-cooled single | Fixed-pitch wooden propeller, small inertia starter, premix lubrication |
| [Canal launch](engines/canal-launch.xml) | Same 50 cc two-stroke core, independent magneto and recoil starter | 1.825 m output shaft, three-blade bronze water screw, direct drive |
| [Danube T4](engines/danube-t4.xml) | Original 3.9 L petrol V8, liquid cooled, electric starter | Available on the stand |
| [Mercedes-Benz OM 352](engines/om352.xml) | Naturally aspirated 5.675 L direct-injection diesel inline-six | Electric starter, variable-pitch stand propeller; installed in the T4 |
| [Austin Seven](engines/seven.xml) | 747 cc petrol four, 56 × 76 mm | 1933 box saloon; also available on the stand |
| [Fiat 508 S](engines/balilla.xml) | 995 cc petrol four, 65 × 75 mm | 1934 Balilla Sport Spider; also available on the stand |
| [Mercedes-Benz 170 V](engines/170v.xml) | 1,697 cc M 136 petrol four, 73.5 × 100 mm | 1937 four-door saloon; also available on the stand |

The top-right counter shows presented frames per second and resident RAM in MiB, refreshed every half second. Run with `--debug-fps` to log these values, mean and worst frame times, peak sampled RAM and the chosen GPU. Vulkan prefers a presentation-capable discrete GPU on hybrid systems. On queues supporting timestamps, the log breaks GPU time down by Forward+ light culling, shadow, far, near, scenery and post-processing passes. It also reports the current local light count, the size of the light masks in bytes and grass triangle counts. The CPU log separates scene construction, scenery selection/upload and waiting on the previous frame's GPU fence. Fence wait is not total GPU time: CPU and GPU work can overlap. Timing continues while paused. RAM excludes dedicated GPU memory.

The Vulkan renderer uses clustered Forward+ lighting. A [compute pass](src/shaders/forward_plus.comp) builds light masks for 16-pixel columns, 16-pixel rows and 128 logarithmic depth bands. Each [shaded fragment](src/shaders/lighting.glsl) intersects the three masks for its position and evaluates only the matching lights. This works for opaque surfaces, glass, smoke and water without a depth prepass or a fixed light limit per tile. Shadow maps have their own shorter draw distances.

## Hangar vehicle bay

At the engine station, press **B** or click **Vehicle Bay**. Choose a car or the T4, then click separate swatches for the body and wings. Click **Spawn Vehicle** or press **Enter** to put it in the bay. **Esc** cancels. A parked vehicle occupying the bay is replaced; drive it clear first if you want to keep both. A moving or obstructed bay and a failed engine load leave the existing vehicles intact.

Click the vehicle or press **T**. Start and drive as described below. The three passenger cars use a four-speed manual gearbox and rear-wheel drive. Only the T4 has low range and a powered winch. To inspect the car engines separately, select the corresponding drawing on the stand or start with `--engine seven`, `--engine balilla` or `--engine 170v`.

The models use the [Austin Seven saloon booklet](https://www.austin7.org/DataPages/RPSaloon1/RPSaloon1.html), [Fiat 508 S technical specifications](https://automotivemasterpieces.com/cars/AU-21764/technical-specifications) and [Mercedes-Benz 170 V data sheet](https://registro.mercedes-benz-clubs.com/wp-content/uploads/sites/107/2018/08/Modello-170-dal-1935-al-1955.pdf#page=1) for reference. Body contours, component masses, gear and clutch tuning, gas flow and electrical characteristics are simulation approximations, not factory drawings or measured power curves.

## Road traffic

The simulator aims for **750 civilian cars** at full quality, separate from the vehicles you can drive. The FPS controller can lower the refill target to **250** without removing existing cars: cars leave the population only beyond billboard range. The traffic worker fills vacancies gradually on loaded roads, outside the camera frustum and within the billboard band. Sparse road networks and a lack of clear, hidden spawn sites can leave the population below target.

Each driver chooses a reachable destination at least 2 km away in a straight line and uses Dijkstra's algorithm to find the shortest legal path by lane and turn length. Drivers keep to the local side, observe mapped speed and direction restrictions, slow for bends, wait at occupied junctions and closed railway barriers, and stop for obstacles. Unsigned roads use conservative regional defaults. After a minute stuck in traffic a driver looks for a detour. A player impact can push a car onto the verge; it coasts to a stop and searches for a clear path back to its route. At the destination the car stops before choosing another trip. A [driver](src/car/traffic_driver.hpp) can also receive an explicit route and an arrival listener.

Nearby traffic uses the passenger coachwork with rolling and steering wheels, spring-damped body pitch and roll, headlights and brake lights. A torque and drag model drives the four-speed gearbox and spatial exhaust sound without solving combustion or vehicle wiring. The AI billboard distance starts at 150 m and never falls below it, independently of the 500 m minimum for player vehicles. Each AI billboard uses one of 73 directional views, travelling at cruising speed while still respecting queues, junctions and lower limits.

The traffic worker runs at 30 Hz and the renderer interpolates between poses. Cars share indexed 3D meshes, with one body transform and four wheel transforms per car. Within 24 m they use the detailed coachwork and individual wheel-to-road contacts. Beyond that, lighter 3D meshes retain the driver, glazing, lamps and moving wheels until the billboard transition. Active headlights, tail lamps and brake lights illuminate the road for the entire draw distance of each traffic car, including its billboard. They do not allocate shadow maps.

With `--debug-fps`, the `[traffic]` line reports the resident population, close and lighter 3D cars submitted for colour rendering, their triangle count, billboards, and the total size of the traffic instance upload including shadows.

### Changing the T4 bed

Park fully inside the hall, anywhere clear of the doors, walls and test stand. Press **Space** to set the brake and **K** to cut the engine. Once the truck settles, press **Enter** to return to the workshop. Use **B → Customize truck bed**, choose the truck by its number, paint and parking coordinates, then select **Wooden bed**, **Bare chassis** or **Crane**. **Apply** or **Enter** changes the selected truck in place. **Esc** cancels. Clear the deck, wait for any delivery save, disconnect recovery lines, park the trailer and secure the crane before a refit. Refuelling still uses the original bay.

Only the wooden bed can collect a delivery automatically. Stop in the pickup area with the brake set for half a second. Each of the nine spaces takes one crate. To move it onto a flatbed, bring a second T4 with a crane. Each mission crate has a stamp on all four sides showing the recipient, street, district and city. The stamp stays with the crate when you change the tracked delivery.

### Hitching and loading

1. Find the flatbed beside the landward driveway at each workshop. Three unmarked crates alongside it are for practice. You can lift and load them without accepting a job. The drawbar points away from the hangar. Face the T4 the same way, drive past the ring and reverse the rear pintle up to it. All three T4 bed options have a pintle.
2. Stow the crane and disconnect any recovery line. Align within about 15° and reverse slowly at **3.6 km/h or less**. The hitch closes automatically within **30 cm** of the ring. Look for **HITCHED** on the HUD. For manual coupling, stop within the same range, set the parking brake with **Space** and press **H**. To unhitch, park on level ground and press **H** again. The rear recovery winch stays unavailable while towing.
3. For loading, line up straight on level ground. Keep the hitch closed. Park the wooden truck alongside with its load behind the crane cab. On the crane truck press **Z**, then release the keys before operating the motors.
4. Use **A/D** to slew, **W/S** to raise or lower the boom, **Q/E** to retract or extend and **I/O** to hoist or pay out. Pay out before extending a fully hoisted line. Orbit with right drag to check the hook. Bring the throat within 20 cm of the top bail for a level lift. Side bars allow off-centre lifts.
5. Press **Space** when the fitting prompt appears. Raise the parcel clear of the stakes, slew over the flatbed and let the swing die away. Lower until the deck carries the weight, then press **Space** again to release. Use the same controls to unload onto clear ground. The delivery still requires a settled parcel at the destination.
6. To drive with the boom extended or a load hanging from the hook, press **Z** to leave crane mode. Release the controls, then press **Space** to release the parking brake. Accelerate and turn gently. The load can swing and the cable can break. Stop, set the brake and press **Z** to resume lifting.
7. To stow the crane, release the load, centre the boom, lower it to the stop, retract and hoist. Press **Z** when the HUD offers to secure it. For a snapped line, nest and secure the boom, return to the hangar and apply the crane mount again to re-reeve it.

The four 12 V accessory motors share the T4 battery and generator. **P/K** and **L** still operate the engine and lights. See [mechanical dimensions and the asset workflow](docs/fbx-models.md#truck-equipment) for limits and recovery.

## Driving the 1937 Danube T4

When driving falls behind, the simulator skips excess wall time and shows the total as **SKIPPED**. The wheels and engine stay synchronized. Pulling an unpowered truck backward in a forward gear can turn the crank backward. See [live driving performance](docs/engines/driving-performance.md) and [frame timing and background audio](docs/engines/driving-continuity.md). The live T4 uses two cells per duct and adaptive steps up to 500 µs. The chase camera skips off-screen workshop effects and panel updates. The workshop view restores them.

If Vulkan loses its device while driving, the simulator rebuilds the renderer in the existing fullscreen window. See [startup tests](docs/engines/gpu-start.md).

Normal launches use predictive physics for all four garage vehicles, the canal launch and all 14 hangar engines, including the stock V12, Allison V-1710 and Packard Merlin. Check the **PREDICTIVE** label on the driving HUD.

The workshop builds the predictive engine from the components and connections in the drawing. You can edit a design, refit the propeller or wire a load into the electrical system. A dismantled engine stays paused. See [component assembly and installation checks](docs/engines/predictive-installations.md) for examples and test coverage.

Each hangar has its own truck parked inside, facing the rear doors. Drive straight down the wide timber ramp to reach the yard, or use the same ramp to drive back in. Click the cab or press **T** at the engine station. When the camera arrives, hold **P** until the engine catches, press **E** for first gear, release the parking brake with **Space**, then apply **W**. The HUD suggests an upshift at 2,600 rpm. Clutch assist starts on. It manages clutch engagement and eases off the throttle during shifts.

In **free camera** (**C**), descend to within 15 m of dry land and face the direction you want to drive. **SPAWN TRUCK** appears next to **WORLD** once the local map has loaded and the truck fits on clear ground with a grade of at most 20%. The new T4 drops from one metre above the ground directly beneath the camera as the view glides into driving mode. Each truck has its own engine and fuel. Click another visible truck to take the wheel; set the parking brake first if you don’t want the previous one to roll. Spawned trucks remain at their map locations for the session, even after visiting a different hangar.

**K** cuts injection without opening the clutch. In gear with **Shift** released, the wheels keep turning the crank against compression, pumping losses and friction, even below idle with clutch assist on. This slows the truck; it does not lock the wheels. In neutral or with the clutch pedal down the axles still lose energy to seals, oil shear and bearing drag (estimated tapered-roller coefficient 0.002, [NTN 9013E, Table 1.2](https://www.ntnglobal.com/en/products/catalog/pdf/9013E.pdf#page=9)).

**Pushing another truck.** Select neutral and release the parking brake (**Space**) on the truck you want to move before changing seats. Ease into its bumper for a straight push. A glancing hit can turn the other truck or slide along its side. A truck left in gear can still move, but a coupled engine resists through the drivetrain. A parking brake resists rolling rather than pinning the chassis to the map.

| Controls | Function |
| --- | --- |
| W / S, A / D | Throttle / service brake, steer left / right |
| Q / E | Shift down / up through reverse, neutral and seven forward gears. Stop before changing direction. |
| Hold Shift | Disengage the clutch. With assist off, hold while shifting or stopping in gear. |
| V | Toggle clutch assist for this truck |
| R | Stop, then tap to switch between **HIGH** for roads and **LOW LOCK** for crawling with locked differentials. The HUD shows the selected range. |
| Space | Toggle parking brake |
| P / K, L | Start / cut fuel, toggle headlights and tail lights |
| F | Refuel in the hangar parking bay with ignition off |
| G | In drive mode, request closure or reopening of the nearest level crossing within 80 m |
| B, X | Toggle winch targeting, detach or cancel |
| Hold I / O | Reel in / pay out the winch cable; release to hold |
| Right drag, wheel | Orbit and zoom the chase camera |
| Tab, C | Inventory, free flight (detaches controls, not physics) |
| M, N | Toggle the folding map or pocket compass if carried |
| Enter | Park fully inside the hangar and return to the workshop |
| Home | Recover a stopped or flooded truck at its spawn point |
| H | Manually couple or release a flatbed while parked. Slow reverse couples automatically within 30 cm. |
| Z | Enter or leave crane mode while parked. Stow when nested and unloaded. |

Both ranges have seven forward gears and reverse. With the clutch locked and no wheel slip, **LOW LOCK** gives 1.87 times the engine rpm at the same speed in the same gear. In **HIGH**, direct fourth runs at about 2,070 rpm at 60 km/h. Fifth, sixth and seventh are overdrives (0.84, 0.72 and 0.62), bringing that down to about 1,740, 1,490 and 1,280 rpm respectively.

This fictional interwar 4×4 has a later [Unimog-style OM 352 diesel conversion](docs/engines/om352.md), not a period-original powertrain. Select the same drawing on the stand with `--engine om352`. The truck replaces the propeller with the driveline, adds two silencers, a lighting harness and an electric recovery winch, and keeps its own fuel, battery and engine state. Parked vehicles do not advance the engine solver.

Each tire has its own spatial audio source at the tread. Rolling speed and wheel load control the road noise, while wheelspin, locked brakes and lateral slip add a squeal on pavement or a scrape on loose ground. Mud sticks audibly until the tread sheds it. Wet roads hiss, puddles splash, and fording uses the wave height at each tire, even when it loses contact with the bed. The sounds follow the master volume and work with the ignition and radio off.

**L** switches the 42 W headlights and 5 W red tail lamps together. **S** lights the separate 18 W stop lamps even with the headlights off; the parking brake alone does not. Selecting reverse (**Shift+Q** from neutral) lights the white 21 W reversing lamps. Each bulb has its own copper feed and return. Its brightness and projected beam follow the power heating its filament, so cranking can dim the lights. Leaving them on with the engine stopped drains the battery while in drive mode.

Leaving a truck or boat keeps its powered lights on. Each source stays active as long as its vehicle or workshop is drawn. Switching to a billboard preserves the visible lamps and the light they cast on nearby surfaces. Camera distance leaves bulb brightness and beam length unchanged.

Local shadows fade over the last 20% of their own range. Beyond that point, the lights continue without shadow passes.

| Light | Shadow cutoff |
| --- | ---: |
| Workshop lamp | 80 m |
| Boat lantern | 120 m |
| Stock truck lamps | Mesh distance (normally 500 m) |
| AI car lamps and workshop exhaust flames | No shadow passes |

**Rear winch.** While driving or sailing, press **B** or click **WINCH** to select a target (press **B** again to cancel), turn the camera with the right mouse button and click an empty ring within 20 m of the rear rollers. A truck can tow a boat and a boat can tow a truck. Click a blue ring to choose an exact fitting, or click the hull or chassis to hook the reachable fitting nearest the click. A taut line bends the hooked trunk toward the vehicle. Increasing the pull can shake the crown and shed leaves, just like a vehicle impact. Holding a steady load lets the crown settle. Other trucks have a front and rear tow point, three on each side and three under the frame when tipped over. Boats have bow and stern eyes and two cleats on each side. Both winches can also grab wooden river posts or any of the four eyes on a free, unhitched flatbed. Press **B** and click an eye to pull from that point. Detach the cable before hitching. Each vehicle can be in one vehicle-to-vehicle tow at a time. Hold **I** (reel in) or **O** (pay out), or hold the matching on-screen control; release to hold the line. Press **X** or click the **X** at the attachment or **DETACH** to stow it. Use the parking brake to hold the pulling truck, or release it to recover yourself against a tree. Attaching to another truck releases its parking brake but does not change its gear.

The [32-link steel line](src/car/winch.hpp) has gravity, bending resistance and ground contact. Axial tension is computed separately from the slack-line constraints so stiffness and the 47 kN breaking load do not depend on the iteration count. The gauge shows deployed length, tension and DC current. The motor reels about 0.15 m/s with 12 V at its terminals and no line load. Pull and speed depend on battery voltage, cable tension and losses in the motor and its copper supply and return. Using the winch with the engine off can drain the battery. A snapped line disconnects automatically; the next hookup starts with a fresh line.

The truck and launch share a [mass calculation](src/mechanics/vehicle_mass.hpp). At spawn or refit, each vehicle builds a fixed assembly from its dimensions, material densities and equipment weights. The [truck structure](src/car/truck_structure.hpp) includes the steel frame, cab, glazing and timber bed; the [launch](src/workshop/launch_hull.hpp) includes the hull panels, framing, deck and fittings. Motor mass comes from the installed engine drawing, with piston and connecting rod positions averaged over one crank revolution. Material thicknesses and some component weights are estimates.

To add a vehicle, build its fixed assembly with `vehicle_mass::Parts`, use `attach` to place subassemblies in vehicle coordinates and add any changing loads before calling `balance`. The result is total mass, the mass-weighted centre and three axial moments of inertia about that centre. Only the changing loads need updating during play: these include the operator, fuel level, boat motor orientation, and the truck's axles, wheels, tires, dampers and adhering mud. Only sprung weight preloads the leaf springs.

On level pavement the stock T4 with driver, **45 kg of fuel**, a stowed winch and no cargo weighs **2,735 kg**. Its settled centre is **0.923 m** above the road. At **1.69 m** track, the [static stability factor](https://static.nhtsa.gov/nhtsa/downloads/NRD/Research/pre-2026/sae1999-01-1336.pdf#page=5) (track divided by twice the centre height) is roughly **0.92**. This is a geometric comparison, not a rollover threshold enforced by the simulator.

The [tire contact model](src/suspension/road_contact.hpp) estimates road inclination from the four ground samples, even if an inside wheel lifts. Each wheel retains its own surface height. Suspension substeps follow the sampled slope between terrain queries, with compression measured normal to the road and grip acting along it. Impacts, banks and transient steering can still overturn the truck.

On pavement, braking and cornering share the same grip, reduced by rain. The [load dependence](https://rosap.ntl.bts.gov/view/dot/68271/dot_68271_DS1.pdf#page=36) is approximate: a tire carrying twice its design load has about 6% less friction per unit load. Off road, broad drainage patterns and smaller irregular hollows control how wet the soil gets. Each hollow has a stable 5% chance to collect a puddle when wet enough. Wheel pressure and slip deepen ruts, push soil to the sides and coat the tires. A rolling 32 m contact grid retains nearby tracks; this is a local soil model, not a volumetric fluid solver.

Liquid precipitation wets paved surfaces faster than soil. After a shower, the local surface film decays with a 65 s time constant and soil moisture with a 240 s time constant. Travel also blends away the old weather cell. The tires and terrain shader share these amounts; snowfall alone does not wet the road. Asphalt, concrete, dirt, grass and gravel darken differently. Within 95 m, wet surfaces use the opaque scene's colour and depth for screen-space reflections. Puddles reflect most, followed by asphalt and concrete, with a much weaker sheen on mud and gravel. Reflections fade toward ambient skylight at screen edges and use no extra render target.

The tires and terrain shader sample the same layered noise in metres. Larger bumps distort the position of smaller ones. The suspension samples the height (up to ±32 mm) while the renderer computes its slope without adding terrain triangles. Along rivers, lakes and coasts, the signed shoreline distance blends the ground into gravel. The stones darken at the waterline and continue across the submerged bed. Gravel reduces grip relative to dry asphalt but does not produce mud ruts. Roads and bridge decks keep their own surface.

**Road and railway banking.** The simulator interpolates unmodified terrain first, including during elevation updates. At each station the interpolated centreline is the pivot. One signed bank (limited to 9.8% to leave a small margin below 10%) rotates both edges together; for half-width W and slope s, the horizontal half-width is W/√(1+s²). The terrain vertices and wheel contacts use the same section rule. The correction fades into the shoulders, with water and workshop foundations protected. It does not propagate uphill or downhill. Roads without surface tags are treated as paved except for tracks.

On steep slopes, grass thins and exposed rock gradually replaces the ground material from roughly 40° to 60°. The shader projects strata and fractures onto vertical faces without adding geometry. Roads, railways, shoreline gravel and snow remain separate surface layers.

**Railways.** Within 300 m of the eye, instanced 3D track replaces the flat map representation. The terrain worker joins clipped and reversed ways, rounds bends with tangent circular arcs, and samples the pair by distance along a common centreline. Both rails share each banked cross-section. The simulation assumes a 1,435 mm inside gauge for all mapped rail classes and about 65 cm between sleepers. It follows railway decks and ramps, and limits changes in crossfall using the remaining 4% grade budget. At branches it follows the straightest continuation; there are no moving switches or train routing yet. On steep terrain, smoothing the cant never raises or lowers the track centre. Where the ground already exceeds 4%, the centreline follows it unless an engineered ramp or deck replaces it.

The truck uses a spatial index of the same track sections even when the camera switches to flat track. Tires climb the ballast, sleepers and raised rail heads. At an at-grade road crossing, tapered approach panels and rubber seals bring the pavement to 9 mm below the running surface, with a 65 mm flange channel inside each rail. Extra wheel samples during motion are limited to the vicinity of tracks.

**Level crossings.** The map worker finds road–rail intersections on the same layer, excluding mapped bridges, tunnels, airfields and water. When neighbouring tiles load, the terrain worker also checks their shared edges and corners. Each distinct road crossing the tracks at a shared node gets its own pair of gates. Panel coverage accounts for crossing angle and track ends inside the carriageway. These are inferred crossings, not a survey of installed gates. Two timber posts, enamel mechanisms, crossbucks and striped arms flank the crossing. Beyond 1 km, camera-facing cards replace the meshes and the arms still move. Gates default to open; there is no train traffic yet. A close request starts two seconds of flashing signals, followed by four seconds of travel. The gates wait if a truck occupies their sweep. A lowered arm stops the truck. A future dispatcher can use the same site IDs, closure requests and closed-state check as the manual test.

**Fording.** At a bridge approach the wheels follow the higher of the drivable deck and road surface, never the buried end of a slab. High spans leave room for traffic below. Off a bridge, the wheels follow an estimated bank slope down to the mapped or inferred bed. Near water the truck activates the same moving water grid as the launch. Immersed frame, engine, tank, axles, cab and bed sections contribute buoyancy and drag; rotating tire elements exchange momentum with the water and load the drivetrain. The cab and tray are not sealed flotation chambers.

The truck can roll over or pitch end over end. Axle articulation limits apply relative to the chassis, not the horizon. When tipping, the bumpers, tray, cab and roof also contact the ground. The wheels cannot drive while clear of the surface. Use **Home** to recover an overturned truck.

Shallow water is passable. Watch the intake warning: waves, pitch, suspension and engine movement affect its clearance (nominally 1.35 m above level ground). After 0.12 s of sustained immersion the engine floods, disengages the clutch and stops. A flooded engine cannot crank until the intake drains for about two seconds above water. Use **Home** to recover a submerged truck at its workshop. This models a recoverable stall, not permanent engine damage.

## Streaming world

**Fast travel.** The preload camera normally follows the view. Selecting a place or hangar immediately aims it at the destination, including during the initial turn. Terrain, scenery, road and rail curves, rounded outlines and final geometry begin processing as their inputs arrive. A distant destination uses its own geographic frame. The moving view continues to stream, and its centre and fallback keep download priority.

Vulkan uploads always follow the real camera. Flying toward a destination lets the simulator reuse prepared terrain and route geometry without uploading distant assets. The listener and aerial imagery follow the flight path. Taking control or replacing the trip releases the previous target. Decoded tiles remain available under the usual cache policy. Manual high-speed flight still looks ahead along the direction of travel. At extreme speeds travel can outpace the tile server.

**World → Local Time** shows the local date, 24-hour time and whether the clock is live or manual. To preview seasonal vegetation, select a month and day in the current local year, adjust the hour and minute, then press **Set Local Time**. The day range follows the month, including leap years. The clock keeps running at normal speed and follows local time zones as you travel. Until local weather arrives, the menu labels its longitude-based estimate. Choose **Return to Real-World Time** to restore both date and time. Applying or resetting updates foliage, the sky and window lighting and starts a background billboard refresh. Weather and vehicle physics stay on their original clocks.

**World → Fly to → Search places** accepts a place or latitude and longitude. Select a result to turn toward it and fly a WGS-84 geodesic. The camera accelerates and slows smoothly over about 5–15 seconds including the turn. Longer trips climb higher, up to the stratosphere. You regain free flight 50 m above land or water, looking 10° below horizontal so the horizon stays in view. If terrain is still loading, the height settles as detail arrives.

**World → Teleport → Choose hangar** uses the same flight from the workshop or globe. **Previous** and **Next** cycle through the same list. After the outdoor arrival, the selected workshop becomes active and the camera glides inside. Move with **WASD/QE**, look with the **right mouse button**, change camera mode or select a new place to interrupt a flight. An interrupted hangar flight leaves the original workshop active.

The seven workshops are at waterfronts in Budapest, Amsterdam, Hamburg, London, Venice, New Orleans and Singapore. The stand locations were checked against OpenFreeMap water polygons. The Budapest workshop sits on the west bank of the Danube. The rear ramp meets the yard 14 m from the doors. On the waterfront side a 48 m railed slipway spans the bank and continues below the waterline. A masonry foundation supports the hall. Both ramps use the same weathered planks as the floor inside, with three rows of braced timber piles carrying the slipway down to the bank and riverbed. These structures leave the terrain and shoreline intact.

The main and pause menus preload the local world and the opening map sheet. **WORLD TILES** counts elevation, map and depth tiles delivered to the 3D scene. Terrain and water continue settling while the simulation is stopped. You can enter or resume at any time. If elevation is delayed, mapped water and land appear on level terrain first.

Separate worker pools fetch and decode elevation, map, skyline, depth and aerial tiles. The application collects completed tiles in priority order, normally every 100 ms or every 50 ms with travel lookahead. Large moves and changes between ground, fast flight and orbital views bypass this delay. Terrain construction, grass mask preparation and bridge regrading run on the terrain worker. During a height transition the visual surface, collision heights and supported scenery advance together at up to 25 updates per second.

The highest terrain LOD uses the native zoom-15 raster. Each available pixel contributes a vertex, with the original measurements retained outside engineered roads, the workshop foundation and ocean masking. Missing readings fall back to the surrounding terrain. Within 120 m, contact queries use bounded quadratic interpolation between samples, fading back to the triangle surface farther out. Dirt and grass add up to 3 cm of small-scale relief through matched wheel heights and shader normals, without subdividing the terrain.

Each workshop starts with a different stock engine. Changing, editing or running one engine does not affect the others. While away, that workshop's engine and boat are parked, not simulated in the background. Returning during the same session restores the stand, drawing, undo history, fitted boat motor, fishing progress and equipment positions. Save custom engines explicitly to keep them across restarts. Receiver tuning, power, source and volume are saved per hangar; master sound settings are shared.

Press **C** from the workshop, truck or boat to fly freely. **Left-click** the truck, boat or hangar to glide into its driving, sailing or workshop view. Flying without switching leaves the vehicle running with no new inputs. Changing seats releases the controls, not the ignition, light switches or cables. Trucks keep their selected gear, range and parking brake setting. Boats return to idle and can drift. **Park** applies the truck brake; **Dock** secures an untethered boat in place. Press **K** to shut down deliberately. Distant vehicle cards retain the lamp state of each vehicle. At the adaptive billboard cutoff, physics pauses without erasing momentum. Returning to 3D range resumes the vehicle without catching up missed time. A winched pair pauses together when either end becomes a billboard. Press **C** again instead to return to the original view without changing vehicles.

Scroll to set free-flight speed from 3 to 100,000 m/s. Hold **Shift** for a 5× boost or **Ctrl** for quarter speed. The HUD includes these modifiers, and flight is capped at 100,000 m/s even with boost. **E** climbs continuously through the atmosphere. In free flight, **O** jumps to a downward view from 18,000 km; **O** again restores the previous flight pose. **C** still exits free flight.

In the workshop, truck, boat or free camera, press **Tab** to open the inventory. Turn the ring with **A/D** or **Left/Right**. **Enter** uses the nearest item. **Left-click** any visible item to turn it to the front and open it automatically. **Esc** stows the compass, map or Bible, or closes the ring. While holding the compass, you can still move and steer. The selected item expands from its inventory position. The grey pocket compass opens on its hinge. Its engraved scale and compass rose stay fixed while the needle swings and rocks on its pin, casting a moving shadow across the dial. The red half of the needle points north. Inventory highlights and the needle shadow follow the scene's sun or moon as you turn the camera.

**Bible.** Select the black book and press **Enter** to open a random spread. **Edition** selects King James (1769), American Standard (1901), Young’s Literal (1898) or Hungarian Revideált Károli (1908). Each edition downloads once from [Scrollmapper’s Bible databases](https://github.com/scrollmapper/bible_databases/tree/master/formats/csv) on a background thread. Once cached, reading and searching work offline. The cover and two-column pages use [Crimson Text](https://github.com/google/fonts/tree/main/ofl/crimsontext) ([license](assets/book/OFL.txt)).

- Turn pages with **Left/Right**, the wheel or **Prev/Next**. **Home/End** go to the first/last spread.
- Click the search field or press **Ctrl+F**, enter a word, phrase or reference such as **John 3:16**, then press **Enter**. Choose a match when more than one is found. **Esc** dismisses a list or text entry before stowing the book.
- Click a verse, drag over a range, or **Shift-click** its other endpoint after turning pages. **Save Bookmark** stores the highlight. Open **Marks** to flip to a saved passage in its original edition; **X** on a row deletes that mark. Bookmarks use verse references, not page numbers. They live alongside the cached editions in `%LOCALAPPDATA%/Passing Through/Bible` on Windows or `$XDG_DATA_HOME/Passing Through/Bible` (default `~/.local/share/Passing Through/Bible`) on Linux.

While driving, sailing or flying, **M** toggles the map and **N** toggles the compass without opening the ring. Each shortcut works only if you carry that item. In the workshop, use **Tab** instead: **M** and **N** control the magnetos and slow crank.

In either vehicle, right-drag to look around. After you release the view, it eases back behind the vehicle only once you’ve travelled forward above 5 km/h for one continuous second. Slowing to 5 km/h or less, reversing, or dragging again interrupts recentering. Scroll to zoom from 3.7 to 40 metres; recentering preserves the zoom.

In flight, movement keys control the camera, not the helm. The boat keeps its throttle setting and continues moving while its shoreline data is available. Remote searches hold the boat in place. Use the pocket compass for north and the folding map for workshop locations. The terrain window follows the camera, truck or boat. The central 3×3 detail grid expands to request the zoom-15 tiles intersecting the nearest 1.12 km (up to 64 fine tiles including lookahead at high latitudes). Moving vehicles preload the next strip of elevation tiles up to 12 seconds ahead (350 m maximum). Within 1 km, terrain vertices and wheel contacts share a cubic spline with 10 m knot spacing. This spacing is not survey accuracy: [Terrarium source resolution](https://github.com/tilezen/joerd/blob/master/docs/data-sources.md) varies by region. Late elevation corrections ease in over about two seconds rather than stepping the ground under the wheels. Waterways and land cover are sampled from vector tiles; nearby buildings and trees are simplified procedural models. Coverage depends on local mapping and zoom. The boat’s moving wake is clipped to the same bank contours as the mapped water.

A glancing impact against a building, pier or railing cancels motion into the surface, not travel along it. Friction increases with inward pressure. The launch uses the same sliding response at mapped banks. If a shoreline tile is missing, the boat waits for the map instead of guessing where the bank is.

Download workers decode elevation PNGs and classify ground materials from vector tiles. A separate background job builds the terrain, road grades, bridges and mapped scenery while the previous mesh stays playable. Incoming tiles are batched for the next job, and changing the local coordinate frame invalidates unfinished work.

The 3D terrain streamer keeps decoded elevation, ground maps, building footprints, depth surveys and aerial imagery in a shared RAM cache. Moving the render window does not evict these tiles. Returning to a cached area reuses the data without another download or decode. Full local maps also supply distant building footprints.

On 64-bit Windows the simulator enforces a **6 GB** limit on private committed process memory (6,000,000,000 bytes rounded down to whole pages). Startup stops if Windows cannot apply the limit. In PowerShell, run `& ".\PassingThrough.exe" --check-memory-limit` to check the assignment before opening Vulkan. Dedicated GPU memory and shared mappings are accounted for separately.

The terrain streamer targets 4.8 GB to leave room for meshes, decoding and simulation. It measures private commit on Windows and uses the working set when commit data is unavailable. It normally evicts the farthest inactive tiles outside the view first. At the Windows pressure threshold it releases all inactive tiles and defers growth until headroom returns. Active tiles stay pinned. With `--debug-fps`, the `[terrain]` line reports active and retained MiB, reuses and evictions.

On a RAM miss the separate on-disk terrain cache is **online first**. Each new request tries the live tile service. If the download, catalog lookup or decoding fails, a worker tries the last verified local copy. The simulator keeps that tile visible while retrying the online source at roughly ten-second intervals. The 2D chart and skyline can also reuse the stored vector tiles at matching zooms. The cache cannot supply areas never visited at full detail or data already evicted.

For terrain, the unit of storage is one full-resolution area: a zoom-15 elevation PNG, its zoom-13 ground and transport vector tile and zoom-14 detail tile. Only areas intersecting the finest terrain band with all three inputs successfully loaded online are committed. A background thread checksums the original bytes and writes them together in a SQLite transaction. Neighboring areas share vector tiles. Coarse elevation, distant proxies, the separate runway catalog and ocean bathymetry are not stored in this database.

**Water flow** shares the same SQLite file, background worker and 2,000,000,000-byte limit (including indexes). Each validated river discharge or marine current response is cached independently of terrain loading. On a failed or invalid download, the simulator keeps a matching in-memory reading or looks up the nearest saved request of the same kind within 1.2 km for rivers or 3 km for marine currents. It verifies the checksum and decodes the response again. These offline readings can be stale; the service retries the live source after one minute. It never saves a simulated fallback as an observation. When space runs low, the least recently accessed terrain areas, lake surveys or flow records are evicted first. A temporary rollback journal may exist during a write.

Weather uses its own small store in the same directory (128 slots, up to 64 KiB of response data each). On failure, the worker keeps the last local reading or checks a matching saved snapshot within 5 km. With no usable observation the simulator starts with dry weather, 15 °C, 50% humidity, 101.325 kPa, a 2 m/s westerly breeze and 20% cloud. The World menu distinguishes live, cached, last and default readings. Offline readings are not current forecasts. The service retries every 30 s. Without shoreline data the boat holds position rather than sailing through unknown land. On known dry ground the hull rests on its colliders and can be towed, but the oars and propeller cannot generate water thrust.

The database is `terrain-v1.sqlite` in the [per-user cache](docs/installation.md#user-files-and-upgrades). Set `ENGINE_CACHE_DIR` to an absolute path to relocate it along with weather snapshots and diagnostic logs. It is safe to remove the cache with the simulator closed. Run `--check-terrain-cache` to compare five Budapest areas online and after reopening a temporary cache. This diagnostic times serial retrieval and decoding, not frame rate or parallel preload time.

If the Vulkan application exits through its top-level C++ exception handler, it tries to save the time and message in `last-error.txt` in that directory. This is not a native crash dump.

**Water elevation.** The simulation treats the [geoid](https://oceanservice.noaa.gov/facts/geoid.html) as the zero of the terrain height scale, not a fixed radius from Earth's centre. Mapped oceans are at 0 m mean sea level. Real local mean levels can deviate from the geoid. There is no clock-driven tide or assumed regional offset. Lake and reservoir heights come from the [HydroLAKES v1 surface elevation field](https://data.hydrosheds.org/file/technical-documentation/HydroLAKES_TechDoc_v10.pdf#page=14), including negative elevations. These are static estimates, not live gauges. The zoom-10 polygon responses include both elevation and mean depth. The downloader checks the shared SQLite cache first for this static product and validates the checksum and polygons before reuse.

The terrain worker holds each connected lake at one height across tiles and mesh resolutions. It checks surveyed levels against nearby dry elevations and falls back to interior water samples if a level is missing or implausibly high. Neither the lake level nor its mean depth is applied to a mapped river. Broad rivers use a gentle grade fitted through their own channel; narrow streams follow the terrain. The workshop floor is not a river gauge. Gauge readings such as those for [Budafok on the Danube](https://www.vizugy.hu/?AllomasVOA=1649605B-97AB-11D4-BB62-00508BA24287&mapData=Idosor&mapModule=OpGrafikon) are stages relative to a station-specific zero, not absolute water elevations.

The water surface is independent of the ground. Only the finest terrain LOD models the shoreline and submerged bed in 3D. The bed tapers into the uncut terrain before the detail boundary. Both grids share the same edge vertices through the indexed join, without overlapping patches. Distant views use the mapped shoreline instead of carving large triangles. At the detailed water’s edge, the land and bed samples share horizontal coordinates. Each shared vertex sits midway between the two heights, and lighting follows the resulting slope on both sides. At a river mouth the simulator first levels the channel into the receiving water and grades the bed and nearby banks, then takes the midpoint between the finished bank and bed. The bed grade uses the terrain reference, not the changing water level. Marine chart depths are referenced to mean sea level; inland depth estimates use the uncorrected terrain, not the solved water height. A different level can expose the bottom or spread onto connected low ground. The terrain, original shoreline data and buildings never move with the water. Flooding stops at higher ground or missing elevation data. Static source data produces a static level; the simulator does not invent a tide. Waves and wakes are superimposed on that level.

At a confluence the upstream surface eases into the receiving elevation along the wet channel, not across dry land. Small streams join over their last 120 m, broad channels over 600 m, and lake-to-sea transitions over 1.2 km. Colour uses a separately blended depth, leaving physical soundings untouched.

The map workers sample distance to the original polygon edges for smooth banks. Nearby water reflects visible opaque objects by tracing the screen depth buffer; rays that miss or leave the screen use a sky approximation. The blue-green body colour, foam and highlights respond to solar lighting. The launch and fording truck use the computed surface slope for local wake reflections.

In free camera (**C**), descend through mapped water with **Q**, rise with **E**, and hold **Ctrl** for fine movement. The HUD shows immersion depth and distance to the bottom. The camera and truck use the same bed: offshore chart depths, lake means where available, and shoreline-based estimates elsewhere. A flooded truck can sink to the bottom; **Home** recovers it in drive mode. Looking up underwater, waves bend the visible scene and sky. Refraction and internal reflections use screen-space geometry, so objects outside the view cannot appear in those rays.

Building meshes, billboards and overhead roofs use lower-density zoom-13 footprints while the original zoom-14 tiles load. Each arriving tile replaces just its quadrant, even if the tile contains no buildings. [OpenMapTiles heights](https://openmaptiles.org/docs/schema/#building) can be estimates from storey counts rather than measurements. Missing heights use procedural defaults. Window rows follow the building dimensions. Distant tree cards are rendered from the branching 3D mesh at startup.

Missing grass does not establish a surface type. Mapped vegetation and water take priority over [land-use polygons](https://openmaptiles.org/docs/schema/#landuse). Otherwise unmarked ground uses concrete in developed areas and dirt elsewhere. Where land use is missing, nearby building density provides a fallback. These are estimates, not pavement surveys. The truck uses the same material for tire grip and mud, with explicit roads and tracks taking precedence.

Mapped grassland and woodland use instanced grass patches. Each full 5 m patch has 3,200 blades. The 32 mm articulated ribbons switch to scattered billboard tufts at a nominal 300 m, with a **200 m minimum** under load. As blades become smaller than a pixel, their colour and lighting blend toward the local meadow average. Beyond 400 m, uniform patches use larger cards. Around 1 km, 20 m patches take over with finer tufts at boundaries. At nominal range grass cards fade between 5.22 and 6 km. The ground and the grass use a quadratic spline across neighboring map cells, with fractional coverage to soften field edges. The GPU bends grass in the local wind and parts nearby blades under the truck.

Continuous free flight periodically recentres the local coordinate frame without discarding the geographic map tiles. In flight and vehicle views, Vulkan subtracts the camera position before expanding grass blades and computes ground slopes from camera-relative positions. When individual blades become narrower than a pixel, their shading approaches the average blade colour without reducing density. Moving vegetation does not add screen-space ink or contact speckles to the ground.

Vegetation mixes 32 tree and shrub types with two branch layouts per type. Climate zones, elevation and proximity to water influence the mix: e.g. evergreen coast redwood on the Pacific coast, deciduous dawn redwood in central China, willow and alder by temperate rivers, and juniper and heather above the conifer belt. This is a geographic approximation, not a local species inventory. The real calendar drives gradual changes in leaf colour and density with opposite seasons in the southern hemisphere and weaker changes near the equator.

Instanced trees have continuous tapered trunks with shared rings and descending buttress roots. Species-specific bark wraps around the trunk, branches and roots, following the direction of growth through bends. Bark tone and relief share the leaf atlas, and the distant views bake the same markings. Each blade is a separate instance with a single 32×32 species-specific illustrated cutout. Trees of the same form share an immutable leaf layout; the billboard baker uses that same layout and the complete wood mesh for all 17 views. Wind bends branches and flutters leaves in the vertex shader. Truck and boat impacts excite a damped shake based on the incoming normal kinetic energy. Impacts and wind both scatter short-lived leaves, especially in autumn. Up to 640 particles drift and rock as they fall; they do not alter the tree mesh.

Each tree variant, grass billboard size, house roof style and tower uses 17 captures: eight compass bearings from the side, eight looking down at 45°, and one model-aligned overhead view. The renderer blends neighboring bearings and elevations. Eight smaller captures share each packed texture layer with independent mip chains. Tree captures include a separate bark mask for bare winter branches. The captures store material, normal, coverage and depth rather than a fixed daytime colour. The same live atmospheric, cloud, local and directional lighting shades cards and geometry. Light-facing depth captures supply self-shadowing. Trees cast cutout shadows into the Sun or Moon cascades. Grass receives shadows from other objects but never casts onto the ground. A worker refreshes the captures every five real minutes, or sooner after a large change in light elevation. The GPU uploads four layers per frame to a second image and swaps only when the complete set is ready.

Buildings keep the map's oriented footprint and height, including the roof. Where available, building-use tags guide the design. Otherwise the renderer estimates detached houses, apartments, offices and industrial sheds from the footprint, proportions, height and nearby development. A mapped building or part becomes a stepped skyscraper if its vertical span is at least 60 m and at least twice its longer footprint dimension.

Building billboards cover the perspective projection of the rotated footprint, including its nearer corners. The depth test follows a plane against the front of the building, tilted along long facades and bounded by the building's size so foreground hills still occlude it. If the camera is closer to the centre than the building's full 3D diagonal, the solid mesh stays in use instead of an oversized billboard.

Regional styles are approximations, not reconstructions of individual addresses. The renderer combines eleven geographic palettes with elevation and proximity to mapped seas, so an alpine village, a Mediterranean waterfront and an inland city can differ in roof pitch, materials, shutters and window patterns. Gabled, hipped, terraced, swept and mansard roofs share instanced meshes. Frames, panes and walls are drawn on one surface and all styles use the same local-time and outdoor-brightness controls for room lighting.

Roads and railways follow mapped centerlines, with estimated widths. Paved service roads are 7 m wide, local streets 9 m, tertiary roads 10 m, primary and secondary roads 11 m, and motorways and trunks 14 m. Bridges use the same asphalt. Tunnels are hidden.

**Road surfaces.** The [curve placement algorithm](docs/world_generation/road_placement_algorithm.md) fits roads and railways to the loaded terrain. The map uses those curves for painted sections until detailed geometry is ready. Nearby tyres follow the indexed surface used for rendering. The placement workers prepare curves across the loaded terrain, rounded outlines within 1,000 m and geometry within 750 m of the camera. Vulkan draws detailed geometry within 750 m. Moving away releases distant GPU allocations while retaining reusable CPU results.

Press F8 to cycle through fitted curves, rounded outlines, the geometry tile map and the GPU upload map over normal rendering. The optional full diagnostic build adds intersection volumes, sharp outlines and triangulation. See the [inspection guide](tests/road_placement/README.md).

Roadside signs use mapped road class, junction geometry, layers, one-way directions and roundabouts. A lower-priority approach can receive a yield or a stop; a road passing underneath does not. Speed plates prefer numeric `maxspeed` tags. Where tags are missing, approximate regional profiles select the driving side, units and passenger-car defaults (see [Hungary](https://road-safety.transport.ec.europa.eu/document/download/596308ed-d6f5-4d7c-a4be-68fad2a342f5_en?filename=erso-country-overview-2026-HU.pdf#page=16) and [UK limits](https://www.gov.uk/speed-limits)). Town signs use nearby city, town or village labels and sustained changes in built-up land, not legal boundaries. The outgoing plate has a red slash. These are scenic estimates, not surveyed traffic controls or vehicle-specific driving advice. The [FHWA guidance on intersection control](https://mutcd.fhwa.dot.gov/pdfs/11th_Edition/Chapter2b.pdf#page=11) describes factors such as visibility and traffic volumes that the tiles do not supply.

At nominal settings, the timber signposts become single instanced billboards at 250 m, with the same lettering and a plain reverse. The truck, boat and hangar each have 17 views baked from their actual meshes: eight around the horizon, eight elevated and one overhead. The hangar switches directly to its own billboard using the same adaptive mesh cutoff and final visibility distance as mapped buildings. Free-flight picking still tests the captured triangles.

At ground level there are two fade ranges. Around Lake Balaton, coarse terrain and water fade into the sky from about 33 to 40 km. The general camera and cloud fade spans about 16.7 to 20 km. Distances vary with latitude. At nominal quality between 8 and 10 km of radial distance, the local map blends into zoom-11 elevation and land/water masks. Dirt, concrete, grass and forest floor retain their material colours through the terrain fade; fine road markings remain local. Road, vegetation, building and bathymetry ranges are independent of the longer camera view.

Vulkan renders the distant world first, then the near world over it. The two projections share a reversed depth buffer and meet at 3.2 km of forward depth on floating-point hardware (384 m on fixed-point hardware). Free flight, the truck, the boat and the hangar share the same camera-relative draw and detail distances. Height above sea level determines the distance to Earth’s horizon. The renderer starts loading spherical terrain before the horizon reaches the edge of the local mesh. Elevation and ground cover continue to the horizon, using coarser sources where local measurements are unavailable. The clipping planes and split move outward without increasing object ranges.

A separate worker queue streams a bounded set of Terrarium and OpenFreeMap tiles. Beyond the local mesh the renderer intersects each view ray with Earth and samples regional or global relief and land cover. From 80 km up only the spherical ground renderer is needed. The globe uses a 64-tile global base and up to 52 regional tiles; the extreme polar caps beyond Web Mercator are approximated. The separate **G** overview remains available. Free flight moves the audio listener, not the radio. The radio fades to silence by 120 metres without losing its tuning.

Map: [OpenFreeMap](https://openfreemap.org/) © [OpenMapTiles](https://openmaptiles.org/), data © [OpenStreetMap contributors](https://www.openstreetmap.org/copyright). Heights: [Terrarium elevation tiles](https://registry.opendata.aws/terrain-tiles/). Weather: [Open-Meteo](https://open-meteo.com/). Cloud density is synthesized from layer coverage, dew point and wind, not satellite imagery. Run the executable with `--check-world-data` to test the live feeds without starting the renderer.

Distant ridges, trees, buildings and water lose contrast as light travels through the air. Rayleigh scattering gives distant slopes a blue cast in daylight. Mie scattering adds a pale glow toward the Sun. Both use the sky's density profiles and solar lighting along the path from the camera to each surface. The haze thins at altitude and warms near sunset.

High mountains fade from rock into snow according to elevation above sea level. The estimated snowline drops from 4,800 m in the tropics to 800 m at polar latitudes. Steep slopes retain patches of exposed rock. This is a terrain effect, not live snow-cover data.

### Airports and residential lights

Airport labels, aprons, runway and taxiway geometry and references stream with the [OpenMapTiles aeroway layer](https://openmaptiles.org/docs/schema/#aeroway). The nearby 3×3 building tiles also supply zoom-14 airport paths and pavement outlines, so curved exits and junctions use the same detailed geometry as the zoomed-in chart. Missing layers and more distant airfields retain zoom-13 coverage. Search for Budapest Ferenc Liszt International Airport in **WORLD**, then use **M** to see the layout and zoom in for taxiway names. In 3D, white runway designators face the landing direction and yellow taxiway markings follow the mapped paths.

On the first airport tile a map worker fetches the [OurAirports runway catalogue](https://ourairports.com/data/). The renderer matches published ends to mapped runways and fills missing runway centerlines from endpoint pairs. Threshold markings continue across tile boundaries. Widths come from the catalogue or map tags where available; otherwise the estimates are 45 m for runways and 18 m for taxiways. Taxiways follow mapped paths only. The pavement follows the terrain. Stripe patterns, edge lights and taxiway panel placement are procedural. Coverage depends on the source maps. Not for navigation.

Windows have independent daily schedules in the 05:00–10:00 and 16:00–23:00 local time bands. Rooms can stay dark, and bright daylight suppresses lamps. Low sunlight and heavy cloud bring them on earlier. After dark, about 4% of windows in apartment blocks, offices and towers remain lit outside those hours. The clock uses the weather location's UTC offset, falling back to longitude until weather arrives.

### Navigation map

Open **World → Fly to → Search places**. Type a place, street or landmark and wait briefly (or press **Enter**) for fuzzy results from [Photon](https://github.com/komoot/photon) using OpenStreetMap data. Click a result or use **↑ / ↓** and **Enter** to fly there. **Esc** backs out. Decimal `latitude, longitude` also works offline for positioning (terrain and weather still need network access). Search changes the camera, not your workshop. **C** returns to the workshop or boat. Map and search credits appear at the bottom of the pause menu.

Rain and snow stop at the arched hangar roof. Liquid rain kicks up small droplets on solid surfaces and creates expanding rings on the dock water and streamed rivers, lakes and seas.

Press **M** while driving, sailing or flying, or press **Tab**, turn to **Folding Map** and press **Enter**. **M**, **Tab** or **Esc** folds it away. The red dot tracks your position. Hover over a hangar icon for its location. The boat keeps moving while the map is open.

The chart, markers and weather are printed into an offscreen texture. A six-panel paper mesh unfolds under spring, stretch, shear and bending constraints. Each triangle responds to the relative wind. Picking uses the deformed triangles, so dragging and zooming follow the print even as the sheet moves.

| Action | Control |
|---|---|
| Pan independently of the 3D world | Left drag or arrow keys |
| Zoom around the pointer | Mouse wheel |
| Zoom around the centre | + / − |
| Centre and follow the camera or vehicle | Home |
| Show or hide weather | **W** |

Press **1** for cloud cover (%), **2** for wind speed (m/s), **3** for air temperature (°C), or **4** for precipitation rate (mm/h). Each shortcut also enables the overlay. Longer, thicker wind arrows indicate faster air moving in the direction shown. All four heatmaps use 75% opacity. Move the pointer across the map to read a value. The chart uses the simulation's current weather at your position and interpolates a grid of [Open-Meteo](https://open-meteo.com/en/docs) readings elsewhere. The grid updates as you pan and zoom and refreshes every ten minutes while visible. Blank areas have no reading yet. Cloud cover is not a satellite image or the outline of each rendered cloud.

At world scale only country names appear. Zoom in for regions, cities, rivers, islands, peaks, towns, parks and neighbourhoods. Minor street names appear from zoom 13, points of interest from 15 and available house numbers from 17. Labels compete for space, so zoom closer to separate overlapping names. Solid purple lines mark national borders, dashed purple lines mark smaller administrative areas, and parks and water have coloured outlines. A point label does not imply a surveyed outline: the map draws supplied geometry only.

The chart streams [OpenFreeMap](https://openfreemap.org/) vector tiles independently of the 3D terrain. It scales the finest source vectors (zoom 14) up to zoom 18. Coverage and spelling vary; the map prefers local Latin, Greek and Cyrillic names and otherwise uses transliteration or English when supplied. Regional names are supplemented by [Natural Earth provinces](https://www.naturalearthdata.com/downloads/10m-cultural-vectors/10m-admin-1-states-provinces/) and [US counties](https://www.naturalearthdata.com/downloads/10m-cultural-vectors/10m-admin-2-counties/). The bundled Noto Sans font is distributed under the [SIL Open Font License](assets/map/OFL.txt).

### Scenery and sky

Scenery switches from meshes to billboards sooner under load. At nominal quality, trees switch at 300 m, with a **250 m minimum**. The default visibility limits remain 9,600 m for trees and 28,800 m for buildings, capped by the terrain horizon.

**WORLD → MINIMUM FPS** (40 by default) sets the performance target. After ten seconds of presented frames, the renderer checks the rolling ten-second rate every five seconds. The mesh distance scale changes in proportion to the relative FPS shortfall: at a target of 40, 35 FPS costs one percentage point per adjustment and 20 FPS costs four, capped at five. The scale holds between the target and 60 FPS. Above 60, it recovers in proportion to the surplus, capped at 2.5 points per adjustment. The scale stays between 20% and 110% of nominal. Explicitly disabled scenery stays off.

The FPS controller does not shrink the terrain grid, change the elevation or footprint request plan, or reduce ground material and regional aerial detail. The local terrain keeps its 10 m spline spacing. Where detailed measurements are still loading, coarser data fills the gaps. A drop in frame rate does not replace loaded measurements or thin out buildings.

Trees have tapered limbs, layered crowns and species-specific branches or fronds. Leaf dimensions are set in metres, not as a fraction of tree height. See the [vegetation field guide](docs/vegetation.md) for all 32 tree and shrub types, botanical sources and placement rules. The GPU bends trunks and crowns with wind speed and direction, leaving the roots fixed. Grass and trees receive lighting and shadows without the ink contours on other objects. Distant woodland keeps the same density, position and tint as the meshes. The renderer culls patches outside the camera view and draws the remaining tree cards in one instanced pass.

Houses and towers have one detailed mesh per design, with no intermediate or fallback solid models. At a nominal 1,000 m they switch directly to instanced two-triangle cards, one per visible building, without thinning the population. Each card projects the mapped footprint and height toward the camera and shades the visible walls and roof, retaining individual windows and their lighting schedules until they become subpixel, then averaging their light. The map queue prioritizes nearby footprints and looks ahead during travel. Separate workers cover the skyline with provisional footprints before refining it to full density. Roof-only requests run after visible building requests, without allocating a wider ground-detail atlas. New blocks fade in over 650 ms. The nearby interactive workshop keeps its full interior and switches directly to a card when it leaves interactive range. Beyond the last building card, a worker renders the overhead views into 512 × 512 tiles and filters them to 64 × 64 roof textures. These tint concrete on the local terrain without adding geometry.

The sky uses the observer's coordinates and the world clock, not the engine clock. At startup a worker requests the [Yale Bright Star Catalogue, fifth revised edition](https://cdsarc.cds.unistra.fr/viz-bin/ReadMe/V/50?format=html&tex=true) (Hoffleit & Warren, CDS V/50) from VizieR. If the response is incomplete or takes more than four seconds, the renderer uses the [bundled measurements](assets/sky/yale-v50.tsv). Both paths bake the same 8,192 × 4,096 offscreen panorama during preload: 9,096 stars, J2000 positions corrected for proper motion to the startup date, visual magnitudes and B−V colour indices. No photographed sky is used.

The renderer rotates the catalogue into the local sky using precession, [mean sidereal time](https://aa.usno.navy.mil/faq/GAST), longitude and latitude. Atmospheric extinction, sunlight and moonlight affect visibility. The simulation uses UTC as an approximation to UT1 and does not model nutation or near-horizon stellar refraction. The Moon uses a truncated lunar ephemeris with observer parallax and a sunlit terminator. This is not an eclipse predictor.

The same atmosphere filters light falling on the ground, vehicles and buildings. At sunrise and sunset, the longer path through the air gives sunlit surfaces a warm orange tint. The renderer traces the path toward the Sun or Moon through the moving cloud layers. Passing clouds dim direct light locally, soften shadow edges and reduce contrast. Lamps, headlights and emissive materials keep their own colours.

Near the camera, each cloud deck uses eight density samples per ray. With slant distance, samples merge into four, then two, and small noise features drop out. From 20 to 42 km, the volumes give way to a curved cloud layer. Its horizontal reach increases with flight altitude. Both **O** and **G** show the cloud layer around Earth, with local sunlight and moonlight. Atmospheric scattering tapers to space inside a 140 km shell.

At altitude the renderer requests a regional and a worldwide grid of cloud-cover readings on background threads. Each grid has at most 63 points. New readings blend in over eight seconds. Patterns between observations are procedural, not satellite imagery. A local reading takes precedence near the camera; distant areas use a procedural estimate while their forecasts are unavailable.

At night, the Moon casts shadows in its own direction. Its brightness depends on phase, apparent size, elevation and cloud cover. The model uses about 0.25 lux for a clear, overhead full Moon at mean distance. A quarter Moon gives roughly a tenth as much light. A fixed night exposure makes that light visible on screen. These are rendering estimates.

Moon texture: [CGI Moon Kit](https://svs.gsfc.nasa.gov/4720/) (NASA/GSFC/Arizona State University).

## Propellers from original drawings

The eight air-propeller designs use blades reconstructed from [NACA drawings and section tables](docs/propellers/README.md). On **Desk → Propeller**, choose **VE-7 B′**, **VE-7 I**, **VE-7 D′** (wood) or **10-(3)(08)-03** (solid duralumin). Selecting a drawing keeps the fitted diameter. Use **Use Drawing Diameter** for full size. The desk shows the installed scale, section at 75% radius, material, mass and inertia.

The blade drawing is independent of the **2–8 blade count**, fixed or variable hub, and removable spinner. Fixed wooden blades can use an integral boss or separate sockets. The original tests used two blades. Other blade counts, scaled versions and stand-specific mounts are workshop adaptations, not historical installations.

## Wartime engines on the test stand

Use **Desk → Load Engine** or the desk's **previous/next** arrows to put any of these five engines on the stand. Each XML includes a runnable cold-start assembly and the original reference plates. The simulation computes combustion, shaft output and fuel use; it does not play back the manual's horsepower figures. These are engineering reconstructions with [documented estimates and test-stand substitutions](docs/engines/README.md), not verified production replicas.

| XML drawing | Original documentation | Included drawings and data |
| --- | --- | --- |
| [Packard Merlin V-1650-7](engines/packard-v1650-7.xml) | [NACA RM E8C01](https://ntrs.nasa.gov/citations/19930085389) · [P-51D AN 01-60JE-1](docs/engines/packard-v1650-7-ratings.pdf) | [Test installation and circuit drawings](docs/engines/packard-v1650-7.pdf) · [Model, controls and validation](docs/engines/packard-v1650-7.md) |
| [Ford GAA V8](engines/ford-gaa.xml) | [War Department TM 9-1731B, 1945](https://www.theshermantank.com/wp-content/uploads/2015/12/TM9-1731B-OM-Ford-Tanks-Engines-Models-GAA-GAF-and-GAN.pdf) | [Early GAA sections, pumps and fits](docs/engines/ford-gaa.pdf) |
| [Allison V-1710-F3R V12](engines/allison-v1710-f3r.xml) | [Allison ALD-3F2, 1943](https://stephentaylorhistorian.com/wp-content/uploads/2020/04/allison-v-1710-f-1943.pdf) | [F3R specifications, sections and wiring](docs/engines/allison-v1710-f3r.pdf) |
| [Continental R975-C4 radial](engines/continental-r975-c4.xml) | [War Department TM 9-1725, 1944](https://www.theshermantank.com/wp-content/uploads/2015/12/TM9-1725-Engine-Model-R975-C4-Continental.pdf) | [Master rod, cylinder and oil circuits](docs/engines/continental-r975-c4.pdf) |
| [Jacobsen GE-12-B two-stroke](engines/jacobsen-ge12b.xml) | [War Department TM 11-945, 1944](https://archive.org/details/technicalmanualf00unse_47) | [PE-214-B foldouts, governor and generator](docs/engines/jacobsen-ge12b.pdf) |

Hold **Shift** when clicking **Load Engine** to inspect the manual plates instead of replacing the running engine. **Back** or **Esc** returns to the stand. In this reference view, use **X** for the internal plate, **← / →** to browse, the wheel to zoom and right-drag to pan. **Geometry** shows a cylinder's swept envelope and a separate crank end view. Right-drag to orbit the envelope; the arrows select cylinders. **Motor** or **Space** runs the timing demonstration at 1:100 speed; step through valve events one degree at a time. **Drives**, **Limits** and **Parts** show ratios, specifications and source pages. The [drawing register](docs/engines/README.md) distinguishes calculated values from published figures and lists the missing factory and installation data. [Download the specification table](docs/engines/specifications.csv) or [compare the measured stand results](docs/engines/README.md#stand-check).

## Running the stand

The fullscreen Vulkan build starts at the main menu. Choose **Enter Workshop** for a wide view of the engine and engineer, with the console and drafting desk behind them. Resuming preserves the selected camera. In the workshop, **Esc** pauses and opens the menu; choose **Resume Workshop** or press **Enter** to return. An engine already paused with **Space** stays paused. Use **Exit** in the menu to quit. **Hide GUI** hides the toolbar, floating windows and hints. The physical console, drafting desk and radio stay visible and interactive. Use **F** to switch stations or **Show GUI** to restore the overlays.

The engineer greets you once on entry. **Enter** or a click in her dialogue box reveals the whole line; press again to close it. **Skip** dismisses it immediately. Messages close automatically and never pause the engine. **Hide GUI** also silences and hides dialogue.

The V8 starts cold, with ignition and electrics off and the throttle slightly open. Only the **Desk** lets you cycle through designs: use its nameplate arrows or **E / Shift+E**. The console nameplate just identifies the engine. You can also launch with `--engine` followed by a stock XML filename without the extension: `v8`, `v12`, `two-stroke`, `ford-gaa`, `allison-v1710-f3r`, `continental-r975-c4`, `jacobsen-ge12b`, `packard-v1650-7`, `canal-launch`, `danube-t4`, or `om352`.

1. On the console, open **ELECTRIC** to replace the instrument face with the electrical switchboard. Connect the battery and ground power, enable the starter and instruments, and switch on **FUEL BOOST** where fitted. Select **RETURN** to bring the instruments back.
2. **OM 352:** leave **RACK** at idle and **FUEL** at RUN, hold **D** until it catches, then release. There are no magnetos. Up/down adjusts the rack; hold left to cut fuel and right to restore it. **Petrol engines:** turn on the magnetos (**M**). Leave the throttle at its starting position. For the **Ford, Continental and Jacobsen**, hold **D** to crank directly, then release when the engine catches. For flywheel starters, hold **S** to wind, then **D** to engage. On the **Allison**, allow about 10 simulated seconds of winding with ground power connected (roughly 8,500 flywheel RPM) before engaging for about a second.
3. Adjust **THROTTLE** and **MIXTURE** as the engine catches. On liquid-cooled engines, use **COOLANT** to send flow through the radiators as the engine warms. Watch the oil pressure, cylinder-head temperature, and coolant flow.
4. Open **PLOTS** for a scrolling strip-chart recorder. The pens trace 30 seconds of simulated time, except for the fast exhaust strip showing the last 50 ms of pipe pressure. Pausing stops the paper and resetting clears the traces. Select **RETURN** to restore the instruments. Use **Space** to pause, and **R** to reset. **OVERSPEED** warns without cutting ignition.

The dashboard shows crankshaft RPM, manifold pressure, propeller power, fuel flow, air/fuel ratio, temperatures, and fuel reserve. Switching **INSTRUMENTS** off zeroes only the powered gauges; the tachometer and pressure and temperature gauges remain available. The tachometer has one crankshaft needle and a fixed crank-to-propeller ratio inscription. There is no cockpit gear selector or propeller clutch switch.

Use **Engine**, **Console**, **Desk**, and **Radio** to move between camera positions. The engine camera orbits the geometric centre of the fitted block shell, excluding the stand and bolt-on accessories. From the scene, you can also click the console, drafting bench, or radio in the scene. **F** cycles through camera positions, including the engineer and flow obstacle when present. Drag the engineer, flow obstacle or smoke rake anywhere in the same 16 m by 12 m area, including ahead of the propeller and behind the engine. Their centres can move 8 m fore or aft and 6 m to either side. Beyond the detailed airflow grid, they use the coarser hangar simulation. The rake keeps the same dimensions and position above the floor across engine changes. Drag empty space to orbit, scroll to zoom, and press **X** for a cutaway. **L** toggles smoke lines, **O** toggles the flow obstacle, and **J** toggles the avatar's cloth skirt when available.

### Fluid loss and refilling

The **OIL** and **COOLANT** plates below the console temperature gauges show how much of each charge remains. When a tank drops below full, click its **REFILL** plate to top it up without restarting. Red numbers show the current loss in grams per second. Reduce the load or improve cooling first: a top-up does not fix overpressure. **R** rebuilds the engine with both charges full. A saved design retains its specified capacities, not the current shortage.

- **Coolant:** the header cap (or upper radiator tank) vents when the mixture's vapour pressure exceeds atmospheric pressure plus the cap rating. The rating comes from the design's sea-level boiling temperature. At altitude the cap opens sooner. Superheat determines how much leaves as steam rather than liquid. Losing coolant reduces thermal capacity, jacket wetting and oil cooling.
- **Oil:** ordinary relief flow returns to the tank. At high pump speed, especially with cold, viscous oil, the return passage can impose enough back pressure to lift the pump cover seal. The model limits loss to surplus pump flow. Pressure and thermal degradation determine the split between droplets and airborne oil mist.
- Both outlets reseal when pressure falls. Missing fluid stays missing; below 30% the pickup draws air, reducing pump delivery. Oil starvation reduces lubrication and the oil supply to a fitted hydraulic propeller governor. Fresh fluid mixes at ambient temperature rather than resetting the engine's temperatures.

The simulation uses an orifice-flow estimate for each outlet. The oil seal threshold (130% of the relief setting), return restriction, effective openings and pickup level are modelling assumptions, not measured failure ratings for the historical engines. Droplets fall under gravity, and steam and mist drift with the simulated airflow. The spatial hiss and splatter follow the respective mass flows. These effects are independent of the smoke rake.

### Atmosphere and altitude

Open **Atmosphere** in the top strip. **ISA Altitude** sets dry-air pressure and temperature together from -500 to 10,000 m, using the [standard troposphere model](https://ntrs.nasa.gov/api/citations/20060053240/downloads/20060053240.pdf#page=32). Adjust pressure and temperature independently for nonstandard days. The altitude then indicates *pressure altitude*. **Sea Level** restores 101.325 kPa and 15 °C.

The intake and exhaust share that ambient boundary. The carburettor meters fuel using actual inlet density: a fixed mixture setting can run rich at altitude. Temperature and density also affect air cooling, radiator capacity, propeller loads and local Mach number. Both CFD grids use the new density for flow forces and report pressure relative to the selected ambient pressure. They remain incompressible flow models. The engineer reacts to thin air, heat and cold.

### River sailing and fishing

From **Engine**, drag empty space to orbit toward the open hangar doors, then click the launch itself (the hull or striped canopy). The camera and sound glide from the stand to the boat before the helm controls appear. The launch has its own running engine, so a workshop test can continue while you fish.

The launch starts tied to a pile in the water beside the slipway. The simulator checks both sides of the ramp for enough depth under the hull, propeller and post, and room to head out. If the surveyed shore is dry, the launch waits for a suitable berth rather than spawning on land. Open the folding map from **Tab** to check the route. The terrain and wake follow you along connected waterways. On long journeys the simulator periodically shifts the local coordinate origin, keeping the home bearing tied to the real berth. If a necessary shoreline tile is still loading, the helm shows a message and holds the boat until it arrives. Missing depth data never blocks sailing.

The helm reports metres. **DEPTH** uses coarse [Mapzen Terrarium bathymetry](https://www.mapzen.com/blog/terrain-tile-service/) for mapped ocean. **LAKE AVG** uses [HydroLAKES v1](https://www.hydrosheds.org/products/hydrolakes) mean depths, not bottom contours ([Messager et al., 2016](https://doi.org/10.1038/ncomms13603), [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/); simplified polygons rasterized and depths quantized for the simulation). **EST.** uses distance to mapped banks for rivers, canals and gaps in coverage. These are simulation values, not navigational soundings.

Depth tiles load on background workers in a separate window of at most four tiles. Weather follows the observer. Its wind drives wave energy and direction, while local depth affects wave speed, amplitude and wake response. Shallows look greener; deeper water tends toward blue. The patch close to the launch adds hull and propeller disturbances to the same wave field.

**Water currents.** Each launch or fording truck samples the water at its own position. One background worker polls [Open-Meteo Marine](https://open-meteo.com/en/docs/marine-weather-api) for ocean speed and direction **towards** the destination, and [GloFAS via Open-Meteo](https://open-meteo.com/en/docs/flood-api) for river discharge. Marine results refresh after 15 minutes, river results after three hours. These are models, not local gauges. The roughly 5 km river grid can select a different branch. The simulator divides discharge by estimated wetted cross-section and rejects implausible matches.

[OpenMapTiles waterways](https://openmaptiles.org/docs/schema/#waterway) supply the channel axis. The solver uses [downstream way order](https://wiki.openstreetmap.org/wiki/Tag:waterway%3Driver) where available and checks it against elevation along the water. Without a centreline it measures bank-to-bank transects and needs a downhill signal; a flat polygon alone gives no direction. When neither live nor cached discharge is usable, [Manning’s equation](https://www.nrcs.usda.gov/sites/default/files/2026-12/hb-eng-210-634-neh-hydraulics.pdf#page=69) estimates speed from hydraulic radius, slope and bed roughness. Narrow headwaters, lowland rivers and canals use different defaults. Where a mapped stream starts on dry ground, the fallback assumes a small spring-fed channel that widens over its first 500 m. This is an estimate, not a spring measurement. Lakes and seas without forecasts get weak wind drift limited by the open water upwind.

Fast water entry, a breaking bow wave, a surface-piercing screw and moving tires can throw [spray](src/workshop/water_splash.hpp). Droplets leave the contact patch, slow in the air and fall back under gravity. The amount of fresh spray drives the position and intensity of the splash sound independently of engine or radio power. Slow motion can still make waves without throwing spray.

Each 14 m solver patch blends current changes over time. Through-flow transports wakes and shifts wave phases but is not itself damped as a wake. Hull panels, the propeller, truck body and tires see water-relative motion. This does not change the terrain, waterline or shoreline.

| Action | Controls |
| --- | --- |
| Start / stop | **P** pulls the cord once; **K** cuts ignition. Start with the screw raised. |
| Drive | **E / Q** lower / lift the long-tail drive. **W / S** increase / decrease throttle. **A / D** swivel the motor. **R** rows even if the motor stalls. **Shift + R** rows backwards to clear a bank. The two oars pivot in their locks, drive while immersed, then lift and feather on the return. Steer with **A / D** to shorten the stroke on one side. |
| Look | Boarding starts directly behind the stern, looking forward. Right-drag to orbit; scroll to zoom. Press **C** to detach or return to the boat. The camera follows the hull’s vertical motion and a damped share of its pitch and roll. |
| Fish | Slow below 0.6 m/s and press **F** to cast. At the bite, press **Space** or left-click. Hold to reel, release to ease the tension. Keep the marker inside the gauge until the fish lands. **F** cancels. |
| Navigate | **M** toggles the map, **N** toggles the compass. **Tab** opens the inventory. |
| Deck winch | **B** selects a target, **I / O** reel in / pay out, **X** disconnects. The 20 m stern winch uses a separate 12 V service battery. **L** switches the lantern. |
| Moor | Each hangar's boat starts tied to its post. **H** casts off or throws a hook to a post within **8 m**. Once hooked, hold **1** to haul in or **2** to let out. Look for posts at hangars and waterfront homes. Boats spawned on open water start untied. |
| Anchor | **J** drops or raises the 8 kg bow anchor. Once it reaches the bed, hold **3** to haul in or **4** to let out. The 30 m line retrieves automatically if the bed is out of reach. |
| Return | Use the folding map to find your hangar. Within **6 m** of the home berth click **Dock** or press **Enter**. An attached line stays connected instead of snapping the boat back to the berth. |
| Recover | Press **Home** while aground, capsized or moving below **0.6 m/s**. The launch returns upright to its own starting point (the berth for the original boat), with the motor stopped, all lines released and you still aboard. If the site is occupied, recovery looks for clear water nearby. |

On a gentle shore the boat can run aground. Momentum, slope, remaining buoyancy and hull friction determine how far it slides. A light grounding can leave enough water astern to back-row; a fully beached boat needs a tow, winch or recovery. Steep banks and solid obstacles still block the hull.

Near land, the [bed sampler](src/workshop/launch_bed.hpp) combines terrain height with the same shallow-water depth estimate used for truck fording. The launch tests the hull sections, benches, awning, mast, fittings and swivelling drive against the bed and obstacles. Ground contact resists rolling in proportion to the supported load, including during a tow. Contact impulses include pitch, roll and yaw, and friction scales with the load supported by the bed. The simulation treats a bank rising more than 35% across the shoreline as a wall. This cutoff and the friction coefficients are gameplay approximations, not measured hull limits.

The three lines work independently. The mooring and anchor ropes take up slack automatically. Hold a number key or its on-screen control to override take-up; release to keep the new length. The helm shows length, state and trim controls only for deployed ropes. Leaving 3D range pauses the boat without releasing the anchor or mooring. Both retain their attachment points and paid-out lengths when the shoreline reloads.

To tow another boat, fly within 15 m of open water near your workshop and choose **Spawn Boat**. You can board either end of a tow. Return to the winch owner to operate its drum or release its cable.

The automatic take-up is a gameplay aid, not real anchoring practice. Actual anchoring normally requires substantially more line than the distance to the bed; see the [BoatUS Foundation guide to anchor scope](https://boatus.org/study-guide/navigation-maneuvering/anchoring-mooring/).

[![Canal launch at the slipway with the Dock & Return button at upper right](docs/screenshots/boat-docking.png)](docs/screenshots/boat-docking.png)

To change the motor, open [the launch drawing](engines/canal-launch.xml) on the **Desk**, then choose **Propeller**. **Water Screw** selects a 114 mm diameter, 85 mm pitch, three-bladed bronze screw. Adjust the blades, pitch, material, hub and shaft. **Driveshaft** is the distance from the output bearing to the hub (50 mm per click, 5 mm with Shift). Leave enough shaft to reach the water: the pivot is 0.57 m above it. **Apply & Return** changes only the stand. **Apply & Fit to Boat** also installs an independent copy of the current design on the launch. This button is available for water screws without an electrical system or powered inertia starter. Save the edited engine XML to reuse it after restarting.

At the mooring, the launch gently rocks in place using sine waves instead of running the water grid. Boarding hands its current pitch, roll, heave and rates to the hull simulation. The engine, shaft and screw move together on the engine drawing’s spring-damped mounts. Piston reactions, shaft torque and thrust deflect the assembly, changing the screw’s position and inflow. At zero throttle the stock motor runs on the carburettor idle stop alone. The coupled screw still gives a little headway; **K** stops the motor but does not instantly stop a coasting hull.

The [launch hull](src/workshop/launch_hull.hpp) is a single closed mesh from the transom to the raised bow. The inner planking joins the floor, gunwales and bulkheads without a second overlapping hull. Timber panels, frames, outfitting, an operator, fuel, the engine layout and the fitted screw determine the centre of mass and rotational inertia. Boarding, fuel use and the motor’s steering, trim and elastic pose update the balance without re-integrating the timber panels. With the stock motor at initial trim the estimated loaded mass is **349 kg** and yaw inertia is **530 kg·m²**, before hydrodynamic added mass. These are construction estimates, not measured vessel specifications.

Blade-element theory applies to the **screw**, not the hull. The [boat dynamics](src/workshop/fishing_boat.cpp) subdivide and clip the rendered exterior triangles against the local water surface. Each wet element integrates normal pressure at its centre of pressure, form drag, skin friction and crossflow forces. Its swept volume enters the water continuity equation alongside the momentum transferred by drag, so an unpowered hull also generates a bow wave and drawdown. Incoming waves and the simulated wake load each side independently. Pitch, roll and heave in turn move the screw, changing immersion and inflow. Steering acts through the thrust line, and the hull can sideslip rather than changing direction instantly. The launch can capsize. When water reaches the gunwale the pressure solver closes the hull at the rail to approximate trapped air; it does not simulate gradual flooding of the cockpit.

The [incident waves](src/workshop/canal_waves.hpp) combine small residual harbour swell with short wind ripples. The wind speed and unobstructed distance over water (fetch) determine the target wave height and peak period using the [USACE fetch-limited estimates reproduced on p. 92](https://cambioclimatico.mop.gob.cl/archivos/sites/2/2024/12/36.-Living-Shorelines-Engineering-Guidelines-16-02-2024.pdf#page=92). These are approximate at such low winds. Energy shifts between travelling waves rather than changing the phase of a crest mid-flight.

The water grid advects the combined wave and wake field. It advances the dispersive waves analytically and solves pressure and continuity for the remaining disturbance, so it does not count the waves twice. Short ripples are averaged over each cell but evaluated at the hull, screw and fishing float at their actual positions.

The stand tests water screws submerged in still water. Aboard, [the local water solver](src/workshop/canal_water.hpp) follows the hull on a 57 × 57 grid with 0.25 m cells. It transports world-space currents, applies surface pressure and continuity, and absorbs waves at the moving patch edges. The screw samples the upstream current relative to its moving axis. The [blade elements](src/mechanics/propeller.hpp) resolve lift and drag with annular momentum induction, sampling inflow and immersed arc independently at each radius. The resulting torque loads the actual driveshaft. Thrust steers the hull and the opposite thrust and horizontal part of the swirl couple drive the visible prop wash. This is a shallow-water approximation with an estimated section polar, not a resolved 3D cavitation or spray simulation.

### Performance profiles

Choose **Console → Plots → Run Profile**. The test drives the installed engine, including edits and the live airflow simulation. Only the console and desk are locked during the sweep. The camera remains under your control; the bottom progress bar shows the setting and test phase. **Cancel** or **Esc** returns without saving a partial profile.

- The test covers every combination on a discrete grid: 0, 25, 50, 75 and 100% throttle; minimum, midpoint and maximum governor RPM on variable-pitch engines; and off, low and high blower settings for switchable blowers. The fixed-drive Allison and Continental blowers stay coupled throughout a sweep. Pressure points correspond to 0, 2,500 and 5,000 m, plus the selected pressure if different. Temperature and mixture stay fixed to isolate pressure effects (mixture cut-off uses 80% for the run).
- The stand enables ignition, power and fuel delivery, opens the radiator and assists starting if needed. Each point waits 4–15 simulated seconds for RPM and power to settle, then averages at least two seconds of solver data without starter assistance. A standard V12 run has 135 points and takes at least 13½ simulated minutes. Fuel is consumed and the engine warms up. Controls and atmosphere are restored on completion or cancellation.
- The paper charts open automatically. Switch the horizontal axis between throttle and pressure; use the arrows to change the other setting and blower state. Ink colours distinguish governor targets. Hover over points for actual crank and prop RPM, shaft power, fuel flow, thrust, manifold pressure and pitch. **X** means stalled and **+** means not settled; neither gets connected into a steady curve.
- **Plots → Profiles** opens saved runs. **Older / Newer** cycles through profiles across engines. **Delete** requires confirmation. Files are named with the engine and local date/time in the `profiles` directory under [user data](docs/installation.md#user-files-and-upgrades), with a `.dyno` extension.

**Workshop radio** — Open **Radio** and click the left knob for power. Drag or scroll the middle knob for volume. Click the **AM / FM** rocker on the receiver to change bands. Drag the right knob to tune continuously, or scroll it to seek the next live station. Each source remembers its own band and tuning. The radio has extra speaker gain for listening across the hangar, with linked stereo peak protection up close.

**Saved settings:** The application saves the master and ambience levels, mute, propeller sound switches, buffer size, chosen sample-rate ceiling, radio power, volume, source, receiver coordinates and both bands for each source to `audio-settings.cfg` in [user configuration](docs/installation.md#user-files-and-upgrades). Changes are saved after a short pause and on exit. Temporary automatic rate reductions are not saved. A powered live radio resumes streaming when you enter the workshop.

- **Audio → Radio Source → Simulated** (default, offline): Place `.wav`, `.ogg` or `.mp3` tracks under `music` in the user data directory. AM uses `music/650`, `music/950` and `music/1250` (kHz). Loose tracks in `music` also play on 950 kHz. FM uses `music/88100`, `music/97500` and `music/104300` (88.1, 97.5 and 104.3 MHz). Tracks loop in filename order. Power-cycle to rescan.
- **Audio → Radio Source → Live**: The powered receiver discovers working, geotagged, direct HTTPS MP3 streams from [Radio Browser](https://www.radio-browser.info/). Set the workshop latitude and longitude in Audio (default: Budapest, 47.50 N, 19.04 E). Drag for coarse positioning or scroll in 0.05-degree steps. Distances are calculated locally, not from your IP. The receiver contacts the directory and the selected stream provider; there is no recording or fallback to local music.
- Live reception starts on the nearest compatible station on first use and recalls your previous station on later launches, even if its virtual frequency changes. Red ticks mark stations. The dial shows the station name and distance to its directory coordinates, not necessarily its transmitter. Frequencies are inferred from station names when available; **VIRTUAL** marks assigned positions. AM-labelled services use the medium-wave dial; unlabelled internet stations use FM. These are online streams with simulated receiver characteristics, not over-the-air reception. Unavailable streams retry automatically. Switch to Simulated or turn off the radio to stop streaming.

Both modes use the spatial workshop speaker. AM has a narrow, noisy sound; FM is wider and cleaner. At rated voltage the heater and receiver draw 15 W plus up to 20 W of amplifier power proportional to squared gain. Heavy loads on the cart dim the lamp and add hum and noise to the radio.

**Workshop power** — Open **ELECTRIC** on the console. The **GRID POWER** dial shows total real power drawn from the mains, including converter losses, in watts or kilowatts. The bottom row is the only place to switch the ceiling lamp and adjust transformer tap, diode drop and regulator setpoint. Read line and winding currents, bridge, regulator and cart voltages, and radio power below the controls.

The wall feed supplies a 36 V secondary (20 V for low-voltage engines), full-wave bridge and linear regulator on top of the cart. The simulated supply is fixed at 230 V and 230 Hz. The model averages each cycle with continuous choke current, two conducting diodes, 95% transformer efficiency and 1 V regulator headroom. It retains the cart and cable resistances and blocks reverse current from the engine. AC bands reverse in slow motion. Individual ripple cycles, thermal limits and breaker trips are omitted.

The build creates the six local station folders but does not download recordings. Use files you have permission to use; the recording and the composition can have separate rights. **Camera**, **Smoke**, **Avatar**, **Obstacle**, **Audio** and **Atmosphere** open floating windows from the top strip at any station. **Audio → Master** and **Mute** control all sound, including the radio, engine, pumps, switches and room reflections. **Ambience** adjusts the harbor and workshop recordings together. The radio knob sets the receiver level independently before the master. Audio also controls tip vortex and propwash sounds, playback buffer and sample rate. In X-ray mode, the electrical group shows animated current along the engine ground-power cable, the ceiling lamp feed, and the radio cable. The radio cable runs behind the benches and around the rear of the stand. Both the radio and lamp have paired wires. In X-ray, bands travel in opposite directions on the supply and return wires and stop when the load is switched off.

### Drafting desk and engine files

**Desk** always shows the engine blueprint and component inspector. Opening the desk leaves X-ray unchanged. The drawing extends across the desk behind the grey inspector. Pan to bring covered components into view. Left-drag a card to move it, or double-left-click it and type a new label. **Enter** saves the label; click away to cancel, or save a blank label to restore the original. Positions and labels are part of the drawing; they do not change the simulated hardware. Scroll or right-drag to pan; use **Shift + scroll** to move sideways. In **Engine**, press **X** to enable X-ray, then click a component to select it in the desk inspector. With X-ray on, selecting a part in the cutaway or on the drawing prompts the engineer to explain it. She uses the actual component role and dimensions, so custom layouts and renamed parts work too. The subsystem buttons filter both views and rearrange the cards you haven't moved.

**Save Engine** writes the complete design to an XML file. **Load Engine** opens a file picker and builds a new engine before replacing the one on the stand. A cancelled dialog or invalid file leaves the current engine alone. The file is a cold-start configuration, not a recording of a running engine: it keeps the hardware, wiring, plumbing, drawing edits, propeller, gear ratio and control settings, not live RPM, temperatures or switch states. The loaded design becomes the new reset point.

**Propeller** opens a separate drawing with a front elevation, spinner profile and blade section at 75% radius. Set 2–8 blades, select a reference drawing or a legacy standard, paddle, tapered or thick profile, choose **Blade Material** (aluminium, composite, wood, duralumin or bronze), adjust the geometric pitch, choose a fixed or variable hub and choose **Ogive**, **Rounded**, **Tapered** or **None** for the spinner. Tapered has a long, rounded tip and replaces the sharp cone in older drawings. Set the fixed **Reduction / Crank : Prop** ratio here, not on the console. The V8 and 50 cc engine start at 1:1, the V12 at 2.381:1. For variable hubs, **Governor Max** sets the highest selectable crankshaft RPM target in 100 RPM steps (Shift-click for 10). Lowering it below the current target also lowers that target. **Apply & Return** updates the governor, blades, airflow obstacles, gearing and sound without restarting the engine or losing its operating state. **Cancel / Back** discards the draft.

Select any component on the desk or in X-ray, then press **Delete** or use **Delete** on the desk toolbar. Removing a cylinder takes its valves and connected runners with it. Deleting a device also removes its wires and workshop leads. Removing a pump, tank or other connected fitting removes the attached pipes, including unsupported hydraulic branches. The remaining parts keep their labels and connections.

**Undo** and **Redo** are on the desk toolbar and appear at the top of the X-ray view once there is edit history. **Ctrl+Z** undoes an edit; **Ctrl+Y** or **Ctrl+Shift+Z** redoes it. A deletion and its dependent parts count as one edit. History also covers layout and design changes, toolbox additions, applied propeller settings, card moves and renames. A new edit replaces the redo branch. Loading or switching engines clears the session history.

Electrical changes and valid oil or coolant circuit changes can run immediately. Removing a mechanical part, a gas or fuel component, or breaking a fluid circuit leaves an **incomplete design**. The simulation pauses rather than running the old assembly. You can continue editing, save and reload the dismantled layout as XML, or undo the removal. **Reset Design** returns to the layout originally loaded, while an ordinary engine reset keeps your edits.

**Reset Design** restores the original or loaded labels and positions. The oil gallery appears as faint passages in X-ray, joining the oil lines to their modeled drains and, on wet-sump engines, to the sump. Its position, span, and bore follow the connected pipe ends and sump geometry when the layout changes. It has no separate 3D selection target, but you can move and rename its schematic card.

The editor toolbox adds simulated hardware. **Add 60 W Load** places a resistive accessory; use **Connect Wire** and choose pin A or B on each electrical card. **Add Oil Cooler** and **Add Radiator** ask for two pipe cards and add the exchanger and both connecting pipes together, so an incomplete branch never reaches the running simulation. A wire or pipe has no fixed flow direction; its inspector lists the connected endpoints. **Reset Design** removes additions made since loading.

Every schematic card has a pictogram for its component type, including circuit junctions. Shared hardware such as pumps, generators, valves, and switches uses the same pictograms and 3D models across engines, with each engine retaining its own dimensions and operating parameters. Bands follow gas, fuel, oil, coolant, and electrical current along right-angle connectors; stationary bands indicate no net movement. Unmarked links show mechanical or shared-volume connections.

## Screenshots

[![Workshop welcome with the engineer's illustrated dialogue box](docs/screenshots/dialogue.png)](docs/screenshots/dialogue.png)

[![V12 in the Vulkan workshop, showing the rocker covers, six near-bank exhaust stubs and inspection doors](docs/screenshots/v12-workshop.png)](docs/screenshots/v12-workshop.png)

The V12 above is a capture from the workshop renderer. Slowly turning blades block smoke behind them without hiding smoke in front. The blades, hub, fasteners and spinner share the same motion blur and rolling shutter. X-ray mode samples moving engine internals just 12 times per blurred frame, independently of the propeller's 48 to 256 samples. After resolving the exposure, the renderer writes hub depth separately so smoke behind the hub stays hidden at every speed. Both static and spinning parts use interpolated normals, with hard edges on machined faces. The final pass uses scene depth to draw outlines and shade recesses before blending motion blur.

The console, recorder and switchboard are offscreen captures from one V8 run. Both desk pages show the V12 assembled from XML. The recorder shows a throttle increase followed by a reduction. Select an image for the full-size view.

| Engine console | Strip-chart recorder |
| :---: | :---: |
| [![V8 instruments at 1,883 rpm and 126.5 kW](docs/screenshots/instruments.png)](docs/screenshots/instruments.png) | [![Moving pens recording the speed, manifold pressure, output, temperatures, exhaust pulses and block motion](docs/screenshots/recorder.png)](docs/screenshots/recorder.png) |
| **Electrical switchboard** | **Drafting desk** |
| [![Live bus readings, grid wattmeter and converter controls](docs/screenshots/electrical.png)](docs/screenshots/electrical.png) | [![V12 schematic with component inspector and file controls](docs/screenshots/desk.png)](docs/screenshots/desk.png) |

[![V12 propeller design page with the front elevation, spinner profile and 75% blade section](docs/screenshots/propeller.png)](docs/screenshots/propeller.png)

[![Flat painted canal ripples and the opposite wharf, viewed from the slipway in a Vulkan test frame](docs/screenshots/canal.png)](docs/screenshots/canal.png)

## XML format

Startup and the desk's previous/next buttons read the selected XML file from the `engines` directory under the resource root printed by `--check-install`. The files are the only stock designs; there is no compiled-in engine fallback. Use the XML file picker to save and load a personal copy in a writable location. Reset keeps the current drawing and its edits. If a replacement cannot be loaded, the current engine keeps running.

For permanent changes, edit the [source drawings](engines/) and build the application. Even an XML-only build refreshes the deployed copies. Save custom drawings under different names to keep them separate from these copies.

The [V8](engines/v8.xml), [V12](engines/v12.xml) and [50 cc two-stroke](engines/two-stroke.xml) use the same loader as your own files. Each version-1 `<engine>` has a self-contained `<assembly>`. The model name selects the workshop stand, not an engine constructor. Gas volumes include their starting charge and wall properties. Passages, cams and instrument connections use zero-based indices. The layout lists cylinder positions, shafts, shell primitives and finishes, pipe routes, devices and wires. Component roles select shared symbols and 3D geometry. The drawing holds card positions and label overrides. The assembly's `hubX_m` and the output shaft endpoint locate the hub, `hubShaftInertia` is the bare rotating assembly and `bladeType="marine"` selects water loading. A positive `pullDuration_s` on the starter gives one recoil stroke per press instead of continuous electric cranking.

Scalar fields are attributes, lists use ordered `<item>` elements, and missing optional hardware is explicitly marked `absent="true"`. Units are indicated in field names. The [document model](src/editor/engine_document.hpp) and [assembly code](src/editor/engine_document.cpp) define the required fields and their interpretation.

## System overview

The controls and the drafting desk act on the same engine. The gauges, recorder, X-ray view and engine sound all read its state. The propeller also feeds loads into the airflow simulation, which returns the local inflow to the blades.

```mermaid
flowchart TB
    Controls[Console controls] --> Engine
    Controls --> Bench[Performance sweep]
    Bench -->|Test settings| Engine
    Engine -->|Integrated measurements| Bench
    Bench --> History[Saved profiles and paper charts]
    Atmosphere[Atmosphere] -->|Pressure and temperature| Gas
    Atmosphere -->|Density| Air
    Atmosphere -->|Cooling| Fluids
    Atmosphere -->|Blade loading| Drive
    XML[Stock or saved XML] --> Assembly[Engine assembly]
    Assembly --> Layout[Engine layout]
    Desk[Drafting desk and X-ray selection] --> Layout
    Desk -->|Save| XML
    Layout --> Engine
    subgraph Model[Simulation]
        Engine[Engine assembly and clock] --> Gas[Fuel, ignition and gas exchange]
        Gas -->|Cylinder pressure| Drive[Crankshaft, gears and propeller]
        Drive -->|Piston and valve motion| Gas
        Engine --> Electric[Battery, generator and grid supply]
        Electric -->|Pump and starter power| Drive
        Drive -->|Pump drive| Fluids[Oil and coolant circuits]
        Fluids -->|Friction and cooling| Engine
    end
    Drive -->|Blade loads| Air[Stand and hall airflow]
    Air -->|Inflow| Drive
    Air -->|Tracers and air forces| Scene[Vulkan workshop]
    Engine -->|Geometry and snapshots| Scene
    Engine -->|Measurements| Panels[Instruments and strip charts]
    Gas -->|Outlet mass flow| Sound[Engine sound]
    Drive -->|Speed and shaft load| Sound
    Electric -->|Supply voltage| Radio[Workshop radio]
```

[**UML package map**](docs/packages.svg) groups the main classes by source folder. The [class diagrams](docs/architecture.md) show ownership and dependencies across the engine, networks, sound, editor and workshop.

## Engine and systems

### Air, fuel, and combustion

The throttle controls airflow; the carburettor meters fuel according to airflow and mixture setting. The V12 can drive a two-stage supercharger, which raises charge pressure at the cost of shaft power. The four-stroke engines time intake and exhaust with cam-driven valves. The two-stroke uses a reed intake, crankcase scavenging, and a head exhaust valve. Cylinder pressure comes from compression, heat transfer, fuel phase change, combustion, and gas exchange. Combustion consumes available oxygen, and a hot enough charge can autoignite.

```mermaid
flowchart LR
    Air[Ambient air] --> Carb[Throttle and carburettor]
    Tank[Vented fuel tank] --> MP[Mechanical pump and check valve]
    Tank --> BP[Electric boost branch on V8/V12]
    MP --> Bowl[Float needle and bowl]
    BP --> Bowl
    Bowl --> Carb
    Carb --> Intake[Intake or two-stroke crankcase]
    Intake --> Cyl[Cylinders]
    Cyl --> Exhaust[Exhaust outlets]
```

The fuel circuit is a one-way feed, not a return loop. A full bowl closes the float needle and stops delivery; stored fuel can still feed the engine. In X-ray, flow rings stop in place when flow stops.

### Lubrication and liquid cooling

Oil lubricates journals and piston contact surfaces, carries heat away, and returns for recirculation. The V8 and V12 have oil and coolant plumbing; the two-stroke uses premix and cooling fins instead. Both liquid circuits balance pressure around closed paths and conserve flow at junctions. Dead ends can be pressurized but cannot sustain flow.

```mermaid
flowchart LR
    subgraph Oil
        OT[Oil reservoir] --> OP[Oil pump] --> G[Gallery and bearings]
        G --> OR[Return and cooler plumbing] --> OT
    end
    subgraph Coolant
        CP[Coolant pump] --> J[Cylinder jackets] --> T[Junction]
        T --> B[Bypass] --> CP
        T --> V[Manual radiator valves] --> RAD[Radiator cores] --> CP
    end
```

The **COOLANT** lever opens the radiator paths while progressively closing the bypass. The valves start shut, so a driven pump can circulate coolant through the jackets and bypass without radiator flow. The gauge shows radiator flow in L/min and marks **BOIL** at the modeled boiling point. Vapor reduces jacket heat transfer, hot oil loses film strength, and expanding pistons can contact their liners. The resulting friction can pull RPM down sharply without a programmed overheat shutdown.

### Electrical power

The battery and ground cart supply a DC bus; the V8 and V12 also have an engine-driven generator with a regulator and reverse-current cut-out. Loads have explicit supply and return wires. An open return can leave voltage on a wire without carrying current. The dashboard reports bus voltage, battery charge, generator state, and device current.

```mermaid
flowchart LR
    Battery[Battery master] --> Feed[Supply bus]
    Cart[Ground cart] --> Socket[Ground power socket] --> Feed
    Cart --> Lamp[Hangar lamp]
    Gen[Generator and cut-out] --> Feed
    Feed --> Loads[Starter, instruments and electric pumps]
    Loads --> Return[Wired return bus]
    Return --> Battery
    Return --> Socket
    Return --> Gen
```

The lamp draws from the cart, so it can dim when the connected engine winds the starter. In X-ray, all wires use the same neutral color, including both strands of the cart cable. Moving bands show the direction and strength of the solved current. Oil, coolant, and fuel lines keep distinct colors regardless of flow direction. Magnetos supply ignition separately from the instrument bus.

### Drivetrain and mounts

Cylinder pressure drives the crank through the connecting rods. Piston mass matters in both directions: the gas accelerates the pistons, and the crank must move and reverse them. The crank and propeller exchange torque through the clutch and gearing. Their changing reaction torque and the reciprocating forces rock the block on damped mounts. The block's mass and moments of inertia reflect its layout.

The desk drawing and the 3D hub use the same blade count and root dimensions. Each blade on a metal hub has a bearing arm and retaining collar. The spinner slides over the blades from the front through U-shaped slots open at its rear edge. A fixed wooden propeller can instead use a laminated centre and a bolted metal plate. The governor housing sits behind the rotating backplate.

Select **Desk → Propeller → Spinner Shape → None** to expose the mounting hardware. The bare drum is sized for the blade roots rather than the wider spinner. Variable-pitch hubs show the hydraulic pitch cylinder and bolted cover; fixed-pitch hubs show the retaining nut and shaft end. The side drawing and airflow obstacles change with the selection. Save Engine stores this as `spinner="none"`.

The desk reports the mass and polar moment of **all blades**, excluding the hub. The [propeller model](src/mechanics/propeller.hpp) integrates the profile area along each blade from shank to tip. It uses effective densities of 2,700 kg/m³ for aluminium, 2,780 kg/m³ for duralumin, 1,550 kg/m³ for composite, 650 kg/m³ for wood and 8,700 kg/m³ for bronze. The integration includes the chordwise mass distribution at design pitch. Length changes add or remove a solid steel shaft section at the output shaft’s drawn radius. These are engineering estimates, not measured historical propeller data. XML stores the material, geometry and bare hub/shaft inertia, not the derived blade load. The [driveshaft](src/mechanics/driveshaft.hpp) adds the blades' inertia to the hub and shaft. The [gearbox](src/mechanics/transmission.hpp) reflects that total divided by the square of the crank-to-prop speed ratio. The crankshaft's own inertia stays unchanged.

Inertia changes the rate of acceleration, not the steady speed at which engine torque balances drag. **0°** is the angle at 75% radius, not zero drag: the blade remains twisted. Fine pitch can let an ungoverned engine overspeed. Real installations use a [low-pitch stop](https://hartzellprop.com/EXP-AIRCRAFT/Man-193-Vol-02.pdf#page=65). The workshop allows experiments beyond rated speed; a 5,000 RPM governor setting is not a safe operating rating.

On a variable-pitch hub, toggle **GOV** on the console. With the governor on, the round **RPM −/+** buttons adjust target crankshaft RPM. Click for 10 RPM, Shift-click for 1 RPM, or hold to adjust continuously. With it off, **PITCH −/+** or `[` and `]` change the blade angle. Only the active pair works. Switching to manual starts from the current blade angle. The stored RPM stays visible, dimmed, ready for re-engagement. Save Engine retains the governor ceiling, mode, target RPM and manual pitch; Reset Design restores the settings from the loaded drawing. Fixed-pitch hubs have neither control.

**What powers the governor?** The V8 and V12 model a shaft-driven, oil-operated governor, not an electric pitch motor. The buttons represent remote setpoint controls. The [FAA Powerplant Handbook, chapter 7](https://www.faa.gov/documentlibrary/media/advisory_circular/ac_65-12a.pdf#page=348) describes the flyweights, pilot valve and oil pump behind this type of control. The model approximates those functions rather than reproducing a specific historical installation.

A stopped shaft cannot drive the pump, even with the electric oil primer on. The buttons still change the setting: **SET** shows a pending manual command above the actual angle. As the propeller turns, pump capacity rises with shaft speed and the hydraulic network limits delivery from the engine gallery. Actuator work loads the shaft. With no oil delivery the model holds pitch; it does not simulate spring return or an accumulator. A variable replacement hub on the premix engine uses its own oil reservoir.

Select **PROP GOVERNOR** in the drive schematic or click its housing in X-ray. The inspector shows the drive speed, target, actual angle, pump delivery and signed flow to the pitch ram. The oil overlay shows the gallery feed; the drive overlay shows the flyweights and ram connection. Fixed hubs have no governor.

| V8 governor in X-ray | V12 governor while cranking |
| :---: | :---: |
| [![Governor flyweights and oil pipes next to the spinner](docs/screenshots/governor-xray.png)](docs/screenshots/governor-xray.png) | [![Governor connected to the shaft, oil gallery and pitch ram with live delivery and angle](docs/screenshots/governor-desk.png)](docs/screenshots/governor-desk.png) |

Every propeller uses **0°–65° at 75% radius**. The desk sets the design angle in 0.5° steps and shows the corresponding geometric pitch in millimetres. A fixed hub stays at the design angle. With a variable hub, manual control and the governor use the same stops, regardless of the initial twist. At 0° the reference section is flat, but other sections can still have twist, so the propeller can still produce thrust and drag.

| Engine | Initial mode and target | Default governor range (crankshaft) | Red arc / overspeed lamp |
| --- | --- | --- | --- |
| V8 | Manual, 1,700 RPM stored | 900–5,000 RPM | 2,000 / 2,300 RPM |
| V12 | Governed, 2,850 RPM | 1,700–5,000 RPM | 3,000 / 3,050 RPM |

The upper stop is a selectable target, not a higher engine rating. At 5,000 crankshaft RPM the stock V8 drives the propeller directly at 5,000 RPM, while the V12 reduction targets 2,100 propeller RPM. The governor changes load, not ignition: the engine can fall below target at the fine stop or overspeed at the coarse stop.

The [Merlin 61 operating limits](https://airpages.ru/eng/mt/merlin01.shtml) give 2,850 RPM for climb and 3,000 RPM for short periods. The [Spitfire IX trials](https://wwiiaircraftperformance.com/org/spitcom/mk9/spitFMkIX_BS428.html) describe the four-blade installation and pitch range. The blade planform, hub response and simulated boost are approximations, not a reconstruction of that installation.

### What you hear

The recorder shows pressure **inside** the exhaust. Sound depends on changes in signed mass flow out of the tailpipes. Steady flow produces no exhaust pulses. All engines share the same gain and limiter. The propeller sound uses the fitted diameter and blade count, shaft speed and load. The supercharger’s blade tone follows impeller speed, but fades faster at low RPM. Air rush follows the work done on the charge.

**Listening position.** Use stereo headphones for binaural surround. Camera changes ease between anchors over 0.65 seconds. Switching again mid-move starts from the displayed view. The listener follows the camera with a short smoothing time (45 ms) for position, direction and elevation, including manual orbits and zooms. The two-stroke has one exhaust source. The V8 collectors and V12 banks radiate separately at their outlet centres. Each V12 bank shares one flow signal across six ejectors. The propeller, starter, blower, six pumps, switches and radio are placed independently. The simulation uses a one-metre pressure reference, not calibrated sound pressure levels.

Each source has a distance-dependent delay, attenuation and treble loss. The mixer interpolates measured ear responses and crossfades direction and travel-time changes. A sparse stereo room impulse and damped late reflections add a little hangar ambience. The ear measurements are from Bill Gardner and Keith Martin, [HRTF Measurements of a KEMAR Dummy-Head Microphone](https://sound.media.mit.edu/resources/KEMAR.html), copyright 1994 MIT Media Laboratory. The [import script](src/audio/import_kemar.py) reproduces the bundled table from the compact archive.

**Engineer dialogue.** The [dialogue controller](src/workshop/dialogue.hpp) triggers a greeting, gusts, stronger or prolonged winds and relief when the wind drops. With the propeller under load, try moving the engineer into the slipstream and then out of it. Four CFD samples at her shoulders and hips measure the local wind. Brief spikes are ignored, and a cooldown keeps a steady wind from repeating the same warning. The [voice synthesizer](src/audio/dialogue_voice.hpp) generates short pitched syllables as letters appear, with pauses for punctuation. The voice comes from the engineer and follows **Master**, not the radio or ambience controls.

**Waterfront.** Mapped water has wind ripples and screen-space reflections and a moving patch of small gravity waves around the launch. A [mild, varying breeze](src/workshop/breeze.hpp) changes the height and period of wind ripples. The boat generates its own wake. Only the component perpendicular to the open doors enters the hall and test-stand airflow simulations; the side walls shelter the workshop from crosswind. Depth-dependent attenuation lets the submerged hull and drive show through close to the surface while deeper water stays opaque. Water, rigging and dock sounds come from the quay; quieter industrial machinery comes from the workbench. The [two CC0 recordings](assets/ambience/README.md) loop independently of the radio. **Audio → Ambience** adjusts both recordings together before the master volume.

**Signal path.** The gas solver limits passive flow near equal pressure to prevent a false reversal on the next step. The audio thread averages adjacent flow samples, smooths them and differentiates the result to estimate radiated pressure. A 40 Hz high-pass removes drift. A windowed-sinc filter converts the exhaust to 48 kHz, keeping its history between chunks. The default 25 kHz simulation rate requires *upsampling*; settings above 48 kHz require *downsampling*. The displayed rate is the simulation rate, not the sound card rate.

Switches make a short spring-and-contact click. The fuel boost, oil priming and auxiliary coolant motors each have a separate hum that follows actual motor speed, including spin-up and coast-down. Shaft-driven pump tones follow crank speed. These effects use the engine volume and mute controls.

The propeller, starter and blower are generated at the output rate. The compressor and look-ahead limiter share their gain across both ears to preserve direction. The mild 1.2:1 RMS compressor has a −10 dBFS threshold and a 2.2 s release. The soft-knee peak limiter has a −1 dBFS ceiling and a 1.5 s release. With all magnetos off above 100 RPM, compression cannot release and amplify the windmilling engine. A small timing correction tracks the playback queue during conversion rather than resampling the finished mix. Sustained CPU overload can lower the simulation rate.

## Aerodynamic simulation

The propeller's blade sections respond to local airflow and blade pitch. Their loads drive the slipstream, and the resulting inflow changes propeller thrust and torque. The fine airflow region around the stand has open boundaries; a coarser field follows the wash through the open-ended hangar. Air loads push on the engine and spinner. Radiator cores let air through while imposing a pressure drop, and airflow through the cores affects heat rejection.

Use **SMOKE** to adjust **Lateral** travel and **Height** above the floor independently, whether the rake is upright or level. Height refers to the centre of the nozzle bank and is limited to keep its lowest nozzle clear of the deck. Use **OBSTACLE** to place a wing or another obstruction in the flow. The rake reveals how the propeller accelerates and twists the air and how the obstruction redirects it. At the stand's open faces the rake samples a smooth blend of hall and stand velocities. Only emitted puffs are transported. The renderer joins their positions with cubic splines without adding random turbulence or feeding interpolated points back into the solver. Real bends in the simulated wake remain visible.

The engineer's clothing responds to the local slipstream, not directly to engine RPM. Move her across the edge of the wake to see one sleeve catch the wind before the other. The [character rig](src/character/character_animation.cpp) identifies fabric from the avatar's materials and spring bones. Loose panels billow under air pressure, while shoulder seams and waistbands stay fitted. Mesh tension and collision checks against the animated body keep the cloth together as it moves. **J** controls the optional extra skirt; the avatar's own tagged garments respond without it.

Dust and exhaust also follow the airflow; the exhaust trails thin and fade instead of ending abruptly. The lamp, cables, and individual wall sheets respond to gusts. The airflow is resolved at test-stand scale; the smoke and displayed vortices are qualitative, not wind-tunnel measurements.

```mermaid
flowchart LR
    Pitch[Pitch, gear and shaft speed] --> Prop[Propeller blade loads]
    Prop --> Wash[Slipstream and wake]
    Wash -->|Local inflow| Prop
    Prop -->|Reaction torque| Drive[Drivetrain and mounts]
    Wash --> Rad[Air through radiator cores]
    Rad --> Cooling[Coolant heat rejection]
    Wash --> Scene[Smoke, wing, lamp and hangar]
```

## Simulated performance

These earlier 25 kHz runs used full throttle with the legacy parametric propellers (before the drawing-based blades) and factory gearing, 80% mixture, magnetos on, and the V12 blower off. Each engine was spun to 1,200 crankshaft RPM before stepping; the radiator valves were fully open where fitted. The runs used still-air propeller loading without the interactive CFD field. Each point averages one simulated second. These are transient operating points, not rated power, warm endurance results, or flight data.

```mermaid
xychart-beta
    title "Crankshaft speed (top to bottom: two-stroke, V12, V8)"
    x-axis "Simulated second (end of interval)" [1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12]
    y-axis "Crankshaft RPM" 0 --> 7000
    line [3228, 5393, 6053, 6221, 6262, 6271, 6273, 6274, 6274, 6274, 6274, 6274]
    line [1704, 2390, 2733, 2883, 2855, 2844, 2857, 2849, 2851, 2851, 2850, 2850]
    line [1470, 1830, 1992, 2060, 2090, 2106, 2115, 2121, 2126, 2129, 2132, 2134]
```

```mermaid
xychart-beta
    title "Aircraft-engine propeller power (upper: V12; lower: V8)"
    x-axis "Simulated second (end of interval)" [1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12]
    y-axis "Power absorbed by propeller (kW)" 0 --> 900
    line [140.4, 358.0, 530.3, 659.0, 721.9, 690.8, 708.9, 712.9, 712.0, 716.1, 717.0, 718.2]
    line [58.2, 115.8, 152.4, 170.6, 179.3, 183.9, 186.7, 188.5, 189.9, 191.0, 191.9, 192.6]
```

```mermaid
xychart-beta
    title "50 cc two-stroke propeller power"
    x-axis "Simulated second (end of interval)" [1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12]
    y-axis "Power absorbed by propeller (kW)" 0 --> 2.2
    line [0.32, 1.23, 1.75, 1.90, 1.94, 1.95, 1.95, 1.96, 1.96, 1.96, 1.96, 1.96]
```

| Model | Mean crankshaft RPM, seconds 11–12 | Mean propeller power, seconds 11–12 |
| --- | ---: | ---: |
| V8 | 2,134 | 192.57 kW |
| V12 | 2,850 | 718.24 kW |
| Two-stroke | 6,274 | 1.96 kW |

## Source layout

CMake uses [src/](src/) as the include root. Include project headers by subsystem, for example `#include "gas/gas_connection.hpp"`. The folders group responsibilities rather than build targets.

| Where to look | Responsibility |
| --- | --- |
| [app](src/app/) · [engine](src/engine/) | Application loop, engine profiles, assembly, simulation clock and scene snapshots |
| [gas](src/gas/) · [mechanics](src/mechanics/) | Fuel, combustion, flow and valves; pistons, shafts, transmission, starter and propeller |
| [electrical](src/electrical/) · [hydraulics](src/hydraulics/) · [common](src/common/) | Ignition and power distribution, oil and coolant plumbing, shared circuit solver and constants |
| [layout](src/layout/) · [editor](src/editor/) | Physical geometry and mass properties, design edits, component selection and schematic graph |
| [airflow](src/airflow/) · [workshop](src/workshop/) | CFD, test stand, hangar, airflow sampling, smoke rake and obstacles |
| [audio](src/audio/) | Sampling and playback threads, exhaust radiation, propeller, starter, blower, propagation and radio |
| [ui](src/ui/) · [render](src/render/) · [shaders](src/shaders/) | Dashboard and station canvases, scene meshes, Vulkan pipelines and GPU programs |
| [character](src/character/) | Engineer, VRM loading, rig animation and cloth |
| [tests](tests/) | Simulation, sound, airflow and workshop UI regressions |

## Editing the interface

Both editions use RmlUi. To preview changes without rebuilding, set `ENGINE_UI_DIR` to the absolute path of [assets/ui](assets/ui/) and restart the simulator after each edit. The [UI development guide](docs/ui.md) covers action bindings, repeated controls, and instrument placement.

## Editing workshop models

The workshop loads tagged FBX meshes from [assets/models](assets/models). See [Editing simulator models](docs/fbx-models.md) for Blender settings, live simulation bindings, file replacement and the optional stock exporter. CMake fetches a pinned ufbx reader for Vulkan builds.

## Upgrade an existing installation

Before the first launch of **Passing Through**, close the previous game and run the Python 3 importer from the project root. Supply the old folder containing `bookmarks.json` or downloaded edition CSVs and the folder containing `terrain-v1.sqlite`. Replace the example paths below with those folders. Omit either option if you only have one type of data.

```powershell
py -3 tools/import_player_data.py --bible "D:\Backup\Bible" --terrain "D:\Backup\Cache"
```

```sh
python3 tools/import_player_data.py --bible "$HOME/backup/Bible" --terrain "$HOME/backup/Cache"
```

On Windows, look under the previous game's folder in `%LOCALAPPDATA%`. On Linux, look under `$XDG_DATA_HOME` and `$XDG_CACHE_HOME` (defaults `~/.local/share` and `~/.cache`). On macOS, look under `~/Library/Application Support` and `~/Library/Caches`. The importer verifies each copy and keeps the originals for rollback. It skips existing destination folders to protect newer data. If a folder is skipped, back it up and move it aside before retrying.

See [User files and upgrades](docs/installation.md#user-files-and-upgrades) for transferring other settings, drawings and profiles.

## Build and test

Use a C++23 compiler and CMake 3.20 or newer. The 3D view requires the Vulkan SDK (`glslc`) and a Vulkan driver with a queue that supports graphics, compute and presentation. CMake fetches pinned versions of GLFW 3.4, stb, RmlUi 6.1, pugixml, Boost.PFR and magic_enum. Windows uses native file dialogs. Steam Linux builds use SDL3 and the desktop portal. Other builds use portable-file-dialogs. On standalone Linux, install Zenity or KDialog for the file picker. Use the [release packaging instructions](docs/releases.md) to move the program with its resources. On Linux, install the X11 and ALSA development headers. The workshop uses dr_libs for WAV and MP3, and stb for Ogg Vorbis, images and font rasterization. Windows uses WinHTTP for live radio and the Windows SDK's WinSQLite3 for terrain caching. Other platforms require libcurl and SQLite3 development headers.

**SimulatorSandbox** is the CMake project and the root namespace for the simulator. The game target is `PassingThrough` and the window title is **Passing Through**. Code that uses the shared scene includes [render/scene.hpp](src/render/scene.hpp) and names `SimulatorSandbox::Scene`. The Vulkan frontend is [SimulatorSandbox::VulkanView](src/render/vulkan_view.hpp). Types such as `SimulatorSandbox::EngineBlock` describe simulated machinery.

On Windows, run these commands from the repository root in PowerShell. Use a fresh build directory when switching between earlier source revisions and the namespaced API.

```powershell
$buildDir = 'build/stable'
cmake -S . -B "$buildDir"
cmake --build "$buildDir" --config Release
ctest --test-dir "$buildDir" -C Release --output-on-failure
.\Start-Predictive.cmd
```

For a shortcut, use the absolute path to `build\stable\Release\PassingThrough.exe`. The launcher falls back to `build\Release\PassingThrough.exe`. If you choose a different build directory, launch its executable directly. Run `& ".\build\stable\Release\PassingThrough.exe" --check-install` to verify the matching resources under `build\stable\share\PassingThrough`.

For the separate Windows route preview, build with testing enabled. This creates both `PassingThrough.exe` for tests and `PassingThrough-8.7.3.exe` for the preview launcher.

```powershell
cmake -S . -B build/route-verify -DBUILD_TESTING=ON -DENGINE_ROUTE_PREVIEW=ON
cmake --build build/route-verify --config Release --target PassingThrough
.\Start-Route-Preview.cmd
```

On Linux with a single-configuration generator, use `cmake -S . -B build -DCMAKE_BUILD_TYPE=Release`, `cmake --build build`, `ctest --test-dir build --output-on-failure`, then `./build/PassingThrough`.

The Vulkan workshop includes the RmlUi instrument panel. Tests cover thermodynamics, gas exchange, engine dynamics, circuit behavior, and scene data.

## Avatar credits

The default engineer is pixiv's **VRM1_Constraint_Twist_Sample**; **Seed-san** is by VirtualCast, Inc. Both use the [VRM Public License 1.0](https://vrm.dev/licenses/1.0/). **AvatarSample_A** and **AvatarSample_C** are pixiv's VRoid Studio samples, available under [pixiv's sample model conditions](https://vroid.pixiv.help/hc/en-us/articles/4402394424089). You can use **AVATAR** to switch models or drop a `.vrm` file into the 3D window. Check the license before sharing captures with a custom model.

### Delivery contracts

Each hangar board has twelve slots. Both stops are within 3 km by road from the local access point. If coverage is incomplete, slots can remain empty while the road network loads. The quote covers only pickup to destination by the shortest legal road route. The base is 10 Aurelles (Au) per km, adjusted by the sender's constant factor from 0.90 to 1.10. A 2 km trip at 1.05 pays 21.00 Au even if you take a longer route.

Choose **Jobs**, read a notice and accept it. Reopen it with **Tab** to track the shortest road route (red dashes) or resign. The paper map shows **P** at pickup and **D** at the destination. A separate **C** follows a crate off your current vehicle, including on another truck or boat. Pins work without tracking. Gaps in road coverage can temporarily hide the dashes.

Drive the T4 fully into the green pickup box. Stop and press **Space** to set the parking brake. Hold still for half a second and leave room on the bed for a 60 cm wooden crate. The service brake alone won't load it. The paper stays in your inventory until you deliver or resign.

Corner and brake gently. The crate can slide, tip, fall out and float away. To recover it with the T4 or launch, press **B**, select one of its two fittings within 20 m of the rear winch and hold **I** to haul or **O** to pay out. **X** releases the cable. A crate placed on the launch rides loose on its deck. A hook alone doesn't count as carrying it, so follow **C** if you lose sight of it.

Bring the matching crate fully inside the orange destination box. Let it rest for half a second on the vehicle or on the ground. The crate, cable attachment and paper disappear together and your wallet receives the quoted price. The balance slides in briefly and is always visible in item selection. Confirming **Cancel job** removes the load without payment and returns the original notice to its hangar.
