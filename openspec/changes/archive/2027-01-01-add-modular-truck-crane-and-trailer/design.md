# Design

## Context

The T4's structural members in `src/car/truck_structure.hpp` feed both mass estimates and `tools/models/truck_coachwork.inl`. The exporter currently folds the bed into `truck.fbx`'s `Body`. In `src/render/delivery.inl` both `cargoDecks` and `handovers` use `Car::hasWinch()` to identify a truck bed. The method also selects commercial running gear and vehicle geometry elsewhere. Changing its meaning would break a bare T4.

The T4 already wires an accessory motor into its predictive engine circuit. The recovery winch in `src/car/winch.hpp` treats a disconnected end as an idle line. Its attach operation initializes payout from the distance to the target. A crane needs a suspended endpoint even between lifts.

The implemented `add-procedural-deliveries` and `add-scheduled-railway-traffic` changes still own their delivery and rail deltas. Keep the existing pickup, payment, loose body and wagon contracts. The new equipment requirement makes explicit which truck has room on a bed. When integrating the delivery delta, cross-check its “Load one physical parcel” requirement against this condition.

## Goals / Non-Goals

**Goals**

- Preserve the timber T4 as a regression reference. Keep one physical representation for each moving vehicle, hook and parcel across camera and driver changes.
- Make the complete play sequence possible. Collect a parcel on a timber T4, change seats, hitch the trailer to the crane truck, load it, drive and unload at the recipient with the same hitch connection throughout.
- Keep working geometry editable through the stock FBX workflow and make attachment positions measurable in metres.

**Non-goals**

Passenger-car retrofits, powered trailers, trailer trains, automatic trailer pickup, a second contract system, AI towing and baked crane animation clips are outside this change. The T4 is fictional. Its period pintle is a design choice and makes no claim about factory options for the three real passenger cars.

## Decisions

### 1. Configure each truck in place

Add a single rear equipment choice to the T4's spawn order and vehicle state. In the hangar, open **Vehicle Bay** with **B** or its existing button and choose **Customize truck bed**. List T4s parked inside this hangar, identify each by its livery and parking location, and highlight the selected vehicle. Show its current equipment alongside **Wooden bed**, **Crane** and **Bare chassis**. If the list is empty, explain how to park a T4 inside. **Apply** refits the selected truck in place. **Cancel** discards the selection. Route Enter to the active action so customizing can never fall through to **Spawn Vehicle**.

Use the selected fleet identity across active and parked slot exchanges. Replacing the vehicle would reset the engine and invalidate references. In the hangar frame, test the oriented footprint of the truck against the interior floor bounds, excluding the ramp and doorway overhang. The existing `Car::nearBay()` checks distance to a fixed point and cannot establish containment. Allow a stationary driver inside the hangar to return to the workshop controls from any qualifying parking position without snapping the truck to its spawn point. Keep refuelling and vehicle spawning on their existing rules. Make towbar compatibility an independent vehicle specification.

Split permanent frame channels, springs, bumper, lamp brackets, winch and towbar from the bed bearers, planks, end boards, stakes and fittings. Use the same dimensions for export, collision, picking and mass. Partition `truck_structure::members` and the separate stake mass in `structure`. Rebuild dry and sprung contributions through `CarBody::load`, including the actual moving crane masses and deployed cable. Keep the rear lights supported on the frame. Compute the stowed and deployed clearance envelopes separately.

At confirmation, resolve the selected identity again and verify the same hangar, footprint, stopped engine, parking brake and stationary state. Check for incoming and outgoing connections, supported and dormant cargo, an outstanding delivery write and occupied installation space. Close the selection on a hangar change. Apply a complete swap at a physics boundary, retain vehicle identity, allow suspension to settle and invalidate cached draw and picking data. An invalid fit leaves the original state intact. Secure a broken empty hoist and reapply the crane in the parked Vehicle Bay to re-reeve it. Allow safe transport after securing the damaged boom.

Keep the running boards and all six channel supports in `truck.fbx` on `Body`. Each pressed channel meets a chassis plate with a triangular reinforcing web. Steel-grey bolt heads and washers distinguish fasteners from brass trim on the truck, crane and trailer. The two `Downpipe` runs use swept twelve-sided sections with tangent bends, separate bank bindings and matched open sockets at X = 0.69 m. Route them through an opening under the bonnet, ahead of the front crossmember, below the sump and clear of the driveshaft. The upper ends follow the OM352 collectors. The outlets and smoke origins remain fixed to the chassis.

### 2. Separate pickup from physical support

Use an explicit timber-bed predicate at both truck deck publication and pickup. Keep the full vehicle footprint, parking brake, low speed and yaw thresholds, half-second dwell, nine placement candidates and asynchronous exactly-once commit. Reset dwell on a configuration or active truck change. Show “Fit a wooden truck bed to collect this parcel” separately from “Truck bed full”. Recheck the occupied carrier and equipment before creating the job's crate. An attached trailer cannot substitute for that carrier.

Retain the existing body when lifted. Its support can change from truck to none to trailer while the hook remains attached. The crane applies a force at the eye and never becomes the parcel's carrier. A freely hanging crate has no ground or deck support. Preserve the existing completion check for a settled crate inside its destination on a carrier or on the ground, including when a slack hook is still connected. Cancellation, recovery and handover release every associated line before removing the body.

### 3. Use a truck-only input context

Proposed defaults apply in the focused driving view. Show them in the HUD and controls guide. Route events before `driveTruck` and `winch_hud.inl` consume keys. Suppress conflicting workshop, supercharger, anchor, inventory and editor shortcuts in this context.

| Input | Action |
|---|---|
| Z | Enter or leave crane mode on a stopped, parking-braked crane T4 |
| A / D | Slew left / right |
| W / S | Raise / lower the boom |
| Q / E | Retract / extend the sliding jib |
| I / O | Hoist / lower the hook |
| Space | Attach the indicated fitting or release the current one |
| H | Couple or park a trailer in ordinary driving mode |
| Right drag and wheel | Orbit and zoom to inspect hook and load |

Pass held axes and individual press edges through the current driving clock. A held key cannot repeat a latch operation or toggle the brake on mode exit. Preserve engine start, fuel cut and lights. Disable rear winch commands during crane operation. Show stroke, payout, load or overload, supply and limit feedback. Mark the folded travel position and hook cradle. Require a released load, nested boom, transport alignment and secured hook before driving. Cancelling control opens the contactors, sets the mechanical brakes and clears pending commands. Continue solving deployed equipment while the driver is away. Require neutral controls before rearming.

### 4. Drive real mechanisms from the shared bus

Mount a geared slewing ring, pinion-driven elevation quadrant, rack-driven sliding jib and braked hoist drum on the rear subframe. Give each axis travel, inertia, reduction ratio, efficiency, rated torque, current protection, speed and end stops. Size the mounting position, rearward slew arc, minimum and maximum boom reach, elevation and rope travel together with the pintle, drawbar and trailer deck. Keep the ability to lift a 35 kg crate clear of another T4's stakes.

For the design check, park the coupled rig straight on level ground. Map the usable deck into the crane base frame through the hitch and actual sprung trailer pose. Inset the deck edges by the crate footprint and allow for physical fittings. Check the nearest and farthest hook positions, both rear corners and intermediate placements using the offset crate eyes and the clearance required by the hook block. Verify a continuous path in both directions between each placement and clear ground alongside the rig. The boom must retract enough to reach the front as well as extend far enough to serve the rear under load.

Use the live hitch angle, deck attitude and suspension deflection during operation. Check the swept cab, boom, rope, hook, drawbar, deck hardware and crate. Allow intended crate-to-deck contact. On uneven ground or with the trailer turned, indicate any reduction in reach. Block motions that would overload or tip the truck while allowing the operator to move back into a safe position.

Reserve four distinct accessory devices on eligible T4s during engine installation alongside the winch wiring in `src/car/car.inl`. Leave these circuits open when unmounted. This avoids tearing down a running circuit at refit. At the existing electrical step, send the commanded direction, armature resistance, contact state and speed-dependent back EMF through `setAccessoryMotor`. Use solved `motorDraw` and gearing for torque. Include gravity, friction, rope load and travel stops in the mechanical step. Use a brake for assisted lowering and holding with open contacts. Never synthesize battery drain or credit unmodelled regeneration. Test stalled and simultaneous drives alongside lamps, starter and alternator. Exclude active motors and suspended loads from idle shortcuts.

The implemented hook path uses the outboard tangent of the head sheave. At elevation `a` and extension `s` its horizontal radius is `(2.46 + s) cos(a) − 0.156 sin(a) + 0.104` metres. Both the line solver and the FBX cable use this exit. A 13 m drum limit and 0.38 m minimum hanging length leave room for the block. The path guard checks the hook or parcel footprint against the cab, rear frame and drawbar before accepting a move. Raising the hook or moving clear remains possible. Power loss below 2 V opens the drives and requires neutral input before restart.

### 5. Keep the cable alive between lifts

Extract the winch line's translated node history, slack solver, guide contacts, axial tension, damping and break behavior into a reusable component. Preserve the truck and launch parameters, public commands and existing recovery behavior. Use a separate instance and drum for the crane. The tip endpoint includes chassis angular velocity and boom motion. The other end is a finite-mass hook block with gravity, angular motion and collision. A short constrained joint connects its throat to a selected eye. This avoids resetting the rope each time the hook changes target.

Track total payout from the drum and subtract the moving guided run to the tip to obtain free length. Include the guided length rate in the tension calculation. Limit extension when it would pull the block into the head. Conserve rope length, transfer reactions at the guides and drum, and include weight just once. Apply forces and moments to the chassis and target at the physics cadence, including rotation about the load's centre. Preserve previous and current cable nodes on rebases. A broken line releases the target and leaves no powered pull.

Share fitting enumeration and endpoint velocity from `src/render/winch.inl`, independent of rear fairlead distance and winch targeting UI. Include both crate bars, permitted truck and launch eyes, suitable fixed winch anchors and designated trailer lifting eyes. Reserve the drawbar eye for hitching. Exclude the owner, occupied or obstructed anchors and connections creating cycles. Exclude the coupled trailer itself from crane targets. Deck contact alone does not make a loose crate part of the hitch connection. Keep its eyes selectable, and let contact forces transfer weight progressively between hoist and deck without adding a second payload mass. Resolve a stable target identity and local fitting each tick. Start with a 0.20 m capture radius at the hook throat, sort by distance then stable identity, and revalidate the displayed choice on Space. Require a new press for release. Keep world velocities and payout continuous on both transitions.

### 6. Bind the independent crane model

Author `assets/models/truck-crane.fbx` in the offline exporter. Use the simulator's right-handed metre convention, +X forward on the truck, +Y left and +Z up. Mesh names are case-sensitive and each must match its `SimulationPart` custom property. Preserve split normals, linear `Paint` and signed `ShaderAndBinding`. Extend validation for the new asset because the current runtime indexes mesh names while the Blender check also inspects properties. Share one joint layout between physics, export and rendering. Export rigid meshes at the local pivot after importer transforms. Drive each tag from the current physical state.

| Required tags | Local pivot and motion |
|---|---|
| `Base` | Fixed to the chassis mounting plane at the slew centre |
| `Turntable`, `SlewPinion` | Vertical spindle and offset pinion shaft, signed slew and gear ratio. The counterweight rides on the turntable |
| `Boom`, `ElevationGear` | Heel pin and geared shaft about local Y. The +X boom rises toward +Z with positive elevation |
| `Extension`, `ExtensionPinion` | Inner jib translates on boom +X. The rack drives pinion rotation about its shaft |
| `Drum`, `BrakeLever` | Hoist shaft about local Y and lever about its own hinge. Use signed payout, winding radius and brake engagement |
| `Wrap`, `Cable` | Drum windings and reusable unit +Z rope segments following the winding layers, guide tangents and simulated free line |
| `GuideSheave`, `TipSheave` | Individual axle centres. Rotate each by rope travel relative to its moving guide divided by groove radius |
| `HookBlock`, `Hook`, `Latch` | Suspended block at the cable socket, swivelling forged hook and captive latch at the throat, driven by swing, swivel and attachment |

Use original interwar forms and the warm hand-painted aviation and maritime workshop aesthetic requested for the T4. Show riveted steel plates, enamel gear guards, brass oilers, a visible brake band, wound steel rope, worn timber, bolts and greased joints. Match the truck's edge detail and material response. Review close front, side, rear and underside views in stowed, extended and loaded poses. Check pivot coincidence and rope tangency throughout travel. Preserve editability without timeline playback.

Keep chassis and the tagged pintle and latch in `truck.fbx`. Split the present body into permanent `Body` and removable `Bed`. Author `flatbed-trailer.fbx` with separate frame, timber deck, drawbar eye, parking leg, axle, wheels, springs and damper sections. Preserve placement under suspension and wheel travel. Key distant vehicle captures by mount and hitch-compatible model and give the trailer its own pose. Keep actively operated equipment detailed. Include all assets in packaging, overrides, validation and artist documentation.

### 7. Solve a physical drawbar joint

Offer **Place flatbed trailer** in the Vehicle Bay with a clear, supported yard position. Give each trailer an independent stable identity, drawbar eye, wheel pair, parking restraint and folding support leg. Place the T4 pintle on a reinforced rear crossmember below the existing fairlead and verify clearance in every configuration. Block the rear recovery winch where the drawbar obstructs it. Keep the independent crane hoist available with the hitch locked. The uncoupled-trailer condition applies to changing mounts in the hangar, never to operating the installed crane. A pintle and ring allow the required articulation without treating the existing recovery winch eye as a rigid hitch.

Use a contextual prompt with an initial 0.15 m capture tolerance, compatible approach angles, near-zero relative velocity, parking brake, free fittings and valid support. Reject bad alignment and multi-vehicle loops. Close the latch and take up small error with bounded impulses before retracting the leg and freeing the trailer brake. On release apply parking restraint and lower the leg onto valid ground before opening the latch. A coupled trailer remains towable with any rear mount in travel position.

Advance tractor, hitch, trailer, hook and loads on common bounded physics substeps. Constrain the three translations at the pintle while allowing relative yaw, pitch and roll. Apply equal and opposite impulses using inverse mass and inertia at each anchor. Limit articulation with physical stops and chassis contacts. Avoid a camera-frame position correction or a second fleet integration of a coupled body. Check stability in reverse, on slopes and at a jackknife limit.

Use one passive beam axle, two sprung wheel contacts, leaf springs, damping, travel stops, rolling resistance and tyre slip. Reuse the truck's suspension, tyre and supported-level terrain queries with trailer-specific dimensions and rates. Omit the driven axle and steering. Include the trailer footprint in collision, traffic obstacles and crossing clearance through the rear edge. Keep detached trailers active under impact or loading, sleeping only once settled.

### 8. Track trailer support and recovery

Publish trailer deck boxes at the sprung body pose through `delivery::Deck`, with linear velocity and angular velocity about the deck origin. Include the front stop and open edges as modelled. Integrate the same loose `delivery::Body` in `stepCargo` and return contact impulses and torques to the trailer. Dispatch carrier types before decoding truck slots. Keep support identity independent of the tractor, including on detachment. Preserve local position, orientation and world release velocity. Rebase or suspend both halves of a coupled rig together when terrain changes.

Use a reserved trailer carrier tag separate from trucks, launches, `railTag` and the missing-carrier sentinel. Store a non-recycled trailer identity and the existing geographic checkpoint and local cargo pose. Keep delivery versions 1 and 2 readable. Emit a version 3 record only when trailer identity is required, including any simultaneous rail bindings. Validate carrier kinds, IDs and crate uniqueness. Use existing atomic writes, backup recovery and pending-transaction reconciliation. Restore a known trailer only by identity. If the fleet is session-only and the original trailer no longer exists, recover its crate at the last mapped safe ground checkpoint. Do not bind a new trailer by slot. Preserve the equipment choice for the lifetime of each vehicle and default older vehicles to timber.

If terrain coverage disappears under the active rig or its parcel, suspend advancement together. Preserve the hook target, deck binding, line history and parcel identity. A handover still requires supported, settled cargo on mapped terrain. Cancellation releases the attachment even while terrain is missing.

## Verification

See [verification.md](verification.md) for the automated trip, model comparisons, drawbar measurements, installation and save checks.

## Risks / Trade-offs

- **Large forces on a light crate** → bound substeps, solve the hook and fitting together and measure energy and constraint error at different presentation rates.
- **Hitch or winch interference** → sweep the full drawbar, fairlead and crane envelope with an actual trailer. Exercise both rear winch and crane independently.
- **Invisible or duplicate support** → share one equipment choice, distinguish contact from pickup eligibility, and test changes during save, seat swap and streaming.
- **Unusable pickup loop** → retain the timber T4 as the default. Demonstrate a second T4 transferring its load to a parked trailer before departure.
- **FBX origin drift** → verify local origins after Blender round trip, overlay physics anchors and compare hook, cable and joint positions at travel limits.

## Migration Plan

1. Establish timber geometry, suspension, pickup and winch reference tests. Introduce the configuration and new assets together with explicit installation diagnostics.
2. Add the powered crane and trailer behind their bay selections. Keep the existing timber configuration playable throughout. Document controls, loading sequence and upgrade behavior for edited models.
3. Enable trailer carrier writes only after the new reader, missing-carrier recovery and mixed rail saves pass. Retain the last readable backup. Before rollback, park and release equipment, move trailer parcels to supported ground and save in the appropriate earlier format. Refuse unsupported versions without overwriting progress. Restore the matching executable and asset catalogue together.
