# Tasks

## 1. Truck structure and equipment

- [x] 1.1 Record the timber T4 reference geometry, mass, centre of gravity, axle loads, fittings and pickup slots in model, scene and delivery tests. Verify the reference truck still passes before splitting it.
- [x] 1.2 Add mutually exclusive timber, bare and crane configurations to the T4 order and persistent fleet slot. Test defaults, seat changes, parked trucks and workshop transfers with two different configurations.
- [x] 1.3 Split permanent and removable structure in `truck_structure.hpp` and `CarBody::load`. Verify the timber assembly reproduces its reference mass properties and removing it unloads the appropriate axle without subtracting frame members.
- [x] 1.4 Split `truck.fbx` into permanent `Body`, removable `Bed` and chassis-mounted pintle and latch parts. Export and inspect all sides of the bare chassis, including rails, brackets, lamps and rear winch. Verify the timber assembly against the geometry reference.
- [x] 1.5 Allow a player to park and return to the hangar controls from any supported spot fully inside the hangar. Test the rotated truck footprint away from the marked bay, across the doorway, on the ramp and outside. Verify the truck stays in place and refuelling rules are unchanged.
- [x] 1.6 Add **Customize truck bed** to the hangar Vehicle Bay. Show parked T4s, highlight the selection and display its current mount. Test the empty list, selecting either of two trucks, Enter and Cancel. Verify no truck is spawned or replaced.
- [x] 1.7 Apply the refit to the selected fleet identity and update collision, picking and draw selection. Recheck hangar, parking, ignition, obstruction and connections at confirmation. Test stale selections after movement or a workshop transfer. Verify a successful refit preserves position, heading, fuel, charge, engine state and livery.
- [x] 1.8 Update the hangar controls guide and FBX editing notes. Reproduce the documented timber-to-bare swap outside the marked bay, inspect the exposed structure at both detail levels and confirm the passenger cars are unchanged.

## 2. Delivery eligibility

- [x] 2.1 Gate both truck deck publication and pickup on the timber mount in `delivery.inl`. Extend `delivery_trip` to check no hidden deck, no pickup without a bed, half-second dwell reset, nine clear slots, full bed refusal and one crate after refitting.
- [x] 2.2 Guard refits against active, unloaded and pending cargo and recheck identities when committing a pickup. Test alternating seats during dwell, an asynchronous save, a hidden crate and a cancelled attempt for lost or duplicated cargo.
- [x] 2.3 Distinguish the missing-bed HUD message from a full bed. Document collection on a wooden T4 and verify the paper stays at pickup through a rejected attempt.

## 3. Shared cable and attachment physics

- [x] 3.1 Extract the translated cable solver and guide sampling from `Winch` with configurable endpoints. Replay the existing truck and boat winch tests and compare sag, tension, payout, break and release with their reference behavior.
- [x] 3.2 Add an independent suspended hook body, free swing, collision, guided payout and line failure. Test free fall, slack on the ground, abrupt slew stops, tip travel with a locked drum, rebase and finite motion after a snap.
- [x] 3.3 Share anchor enumeration and endpoint velocity across recovery and crane tools. Test both crate eyes, vehicle and launch fittings, fixed anchors, obstructed targets, occupied eyes, self-links, cycles and deterministic ties at the capture boundary.
- [x] 3.4 Implement hook attachment and release with forces at the fitting and guide reactions at the crane. Test continuity of rope length and object velocity, off-centre rotation, target deletion, cancellation and safe bay repair after breakage.
- [x] 3.5 Document the cable endpoint and anchor conventions. Check the worked stationary and moving endpoint examples against solver traces.

## 4. Crane mechanics and power

- [x] 4.1 Define the mounting plane, pivot offsets, gear and winding radii, joint travel and working envelope in one shared layout. Verify that a stock 35 kg crate clears the stakes and reaches a detached trailer and the entire usable deck of the crane truck's own hitched trailer. Check minimum reach, maximum loaded reach, hook clearance and ground payout beside the rig.
- [x] 4.2 Install four individually switched accessory motors alongside the existing winch circuit. Test isolated contactors, shared bus current, lamp response, battery drain, charging and zero crane draw on a bare or timber T4.
- [x] 4.3 Integrate slew, elevation, extension and drum motion using solved motor current, back EMF, reduction, inertia and load. Test both directions, simultaneous commands, stalled drives, braking, loss of voltage and neutral restart.
- [x] 4.4 Apply moving mass, cable loads and overturning moments to the chassis on the vehicle clock. Verify changing axle loads and stable lift, lower and hold sequences at multiple frame rates without counting the payload twice.
- [x] 4.5 Enforce collision, end stop, overload, hook clearance and travel interlocks. Sweep through the cab, rear frame and drawbar limits and verify the safe retreat direction stays available. Document operating limits and motor sizing assumptions.

## 5. Standalone crane FBX and controls

- [x] 5.1 Author and export `assets/models/truck-crane.fbx` as its own asset with all 16 specified mesh names, matching `SimulationPart` properties, pivots, normals, `Paint` and `ShaderAndBinding`. Verify the complete tag inventory in `fbx_models` and Blender.
- [x] 5.2 Validate the crane bindings on model load and in `--check-install`. Test missing, duplicate, mistyped and mismatched tags and confirm diagnostics name the file and part.
- [x] 5.3 Animate the turntable, gearing, boom, sliding section, drum, brake lever and sheaves from the shared layout. Compare physical and rendered pivot positions under combined rotation, extension and chassis roll at both travel limits.
- [x] 5.4 Animate the winding, cable spans, hook block, swivel and latch. Check pulley tangency, direction reversal, slack and endpoint agreement through a complete lift, hold and release. Verify that an edited hook reloads without changing its anchor.
- [x] 5.5 Integrate crane-mode input and HUD before ordinary driving and winch handling. Verify the documented keys, one Space edge per action, highlighted target revalidation, parking brake isolation, and safe interruption by menus, camera changes and focus loss.
- [x] 5.6 Enable crane fitting through **Customize truck bed** in the hangar and add stowed and deployed rendering, shadows, picking and distance transitions. Inspect close-up views of the original painted-metal mechanisms alongside the T4. Confirm no duplicate bed, missing hardware or detached parts.
- [x] 5.7 Document the crane controls, travel lock, repair and all FBX tags with axes and drivers. Run the exporter round trip and Blender edit-and-reload procedure using the documented commands.

## 6. Towbar and sprung flatbed

- [x] 6.1 Add model-specific hitch compatibility, T4 pintle position, trailer drawbar geometry and stable trailer identities. Verify every T4 variant aligns and no unequipped car can use a recovery eye as a hitch.
- [x] 6.2 Author `flatbed-trailer.fbx` with separate deck, coupling, folding leg, beam, wheels, springs and dampers. Check required tags, material detail, physical dimensions and agreement between contact and visible geometry in the model tests.
- [x] 6.3 Add Vehicle Bay trailer placement, supported parking, collision and picking. Test clear yard placement, blocked ground, detached stability and retained identity after changing vehicles.
- [x] 6.4 Implement the passive axle, independent tyre contacts, damped suspension, wheel spin and travel limits. Test a one-wheel bump, unloaded and loaded sag, brake response and bridge level selection.
- [x] 6.5 Add contextual hitch and release commands, latch and leg movement and parking restraint sequencing. Test misalignment, excessive distance, motion, unsafe ground, duplicate couplings, obstructed rear winch use and loaded detachment.
- [x] 6.6 Solve the articulated drawbar with reciprocal forces and angular stops. Replay forward turns, reversing, jackknifing, braking and slopes. Record joint error, tongue load and energy drift at several presentation rates.
- [x] 6.7 Integrate trailer contact, moving barriers, crossing clearance, origin shifts and suspended terrain updates with the fleet. Verify a gate stays protected until the trailer clears and neither body advances twice.
- [x] 6.8 Pose the trailer FBX from the axle and hitch state at near and distant ranges. Inspect the coupling and suspension at full travel and verify the hitching and parking instructions in the driving guide.

## 7. Trailer cargo and compatibility

- [x] 7.1 Publish a trailer-local deck for parked and hitched trailers. Return contact impulses to the sprung trailer. Test stable resting loads, cornering slip, open-edge spills, angular release velocity and reattachment in `delivery_physics`.
- [x] 7.2 Add trailer carrier dispatch, map positions and atomic save recovery. Verify version 1 truck and boat, version 2 wagon and version 3 mixed trailer and rail saves, interrupted writes, missing trailers and reused slots with exactly one recoverable crate.
- [x] 7.3 Integrate crane and trailer attachment cleanup with resignation, handover, switching workshops and recovery. Confirm a suspended crate cannot complete delivery and a settled parcel on the trailer or ground can pay exactly once.
- [x] 7.4 Keep crate eyes selectable on the truck's own hitched trailer while excluding the coupled frame and hitch. Test hook prompts, deck support transitions, suspension and tongue load during pickup and set-down. Verify one physical payload throughout.
- [x] 7.5 Document the manual transfer workflow and upgrade and rollback steps. Verify an older reader refuses an unsupported record without overwriting it and a cleared trailer load permits a compatible save.

## 8. Integrated acceptance

- [x] 8.1 Run an end-to-end trip with two T4s. Collect on the wooden bed, lift with the crane, lower onto the parked flatbed, hitch, reverse, cross uneven terrain and deliver. Verify parcel identity, battery use, suspension response and one payment.
- [x] 8.2 Park the crane T4 straight on level ground with its own trailer hitched. At the front, middle and rear of the flatbed, test left, centre and right crate placements. For each, use the normal controls to lift a 35 kg crate from beside the truck, set it down, release, rehook and unload it to the ground. Verify both rear corners, uninterrupted hitch engagement, no repositioning, no clipping and no overload.
- [x] 8.3 Repeat a coupled transfer with interrupted power and a terrain reload. Confirm bare and crane trucks cannot collect a new parcel, including with an empty trailer, and verify stable recovery.
- [x] 8.4 Run the engine scene, workshop UI, boat, delivery, railway, route ground and FBX regression suites. Check a clean packaged installation with `PassingThrough --check-install` and reproduce the refit and towing sequence from the shipped assets.

## 9. Chassis finish and clearance

- [x] 9.1 Use grey steel fasteners on the truck, crane and trailer. Verify the exported Paint values in Blender.
- [x] 9.2 Sweep both downpipes around the sump and frame. Validate the moving collector seats, continuous sockets and clearance at rest and at ±25 mm displacement.
- [x] 9.3 Support both steps with three bolted, gusseted channels each. Verify rail and step contact on the bare and crane configurations and preserve the original running boards.
