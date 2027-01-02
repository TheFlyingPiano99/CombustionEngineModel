# Tasks

## 1. Capture the reference

- [x] 1.1 Add repeatable offline scenes for the workshop, night drive, dock and globe with fixed time, seed, camera and streaming inputs. Verify repeated captures agree within the [qualification tolerances](design.md#qualification).
- [x] 1.2 Add synthetic sparse and overlapping light sets and a small brute-force shading reference. Verify known point, cone, flame and six-face lantern contributions by hand-calculated samples.
- [x] 1.3 Record baseline CPU and GPU timings, memory, mask sizes and images. Document the commands, device, driver and skips in a benchmark report and reproduce the 4,503-light mask and 750-car collection tests.

## 2. Establish the renderer boundary

- [x] 2.1 Create independent render_api, render_core and render_vulkan targets with an include and link dependency check. Verify a standalone client builds without game, world or UI targets and a forbidden dependency fails CI.
- [x] 2.2 Define owned frame data, typed resource IDs, versions, device events and coordinate conventions. Document ownership and verify generation reuse and producer destruction in CPU tests.
- [x] 2.3 Extract displayed camera, dual projections, sky, clouds, water and terrain parameters in the application adapter. Compare values with the reference at a rebase, on the globe and during travel with separate preload and display cameras.
- [x] 2.4 Extract mesh and material handles, posed instances, caster bounds, dynamic geometry and overlay draws. Compare selection and transforms for vehicles, vegetation, characters, route prisms and inventory against the reference.
- [x] 2.5 Translate scene lighting into stable point and spot records with receiver masks, profiles and shadow eligibility. Extend engine_scene tests for lamp and flame ranges, AI billboards, truck beams, distance fades and lantern identity across reordering.
- [x] 2.6 Add a standalone frame capture reader with documented fixture format. Replay a sequence without producers and compare draw, light and resource revisions after releasing the source data.

## 3. Own resources and publication

- [x] 3.1 Implement versioned resource storage, transactional growth and fence retirement. Test failed allocations, simultaneous old and new storage, stale handles and delayed completion with a fake device.
- [x] 3.2 Adapt the three route upload lanes to fresh allocation tickets. Test out-of-order completion, view changes and failed transfers with route_ground and route_release, checking geometry, paint and contacts switch together.
- [x] 3.3 Handle zero extent, resize and device loss through generation changes and recovery events. Simulate loss during upload twice and verify worker shutdown, preserved fullscreen state and no duplicate simulation interval.
- [x] 3.4 Document the upload and recovery sequence and add checkpoint logging. Confirm a forced retry failure identifies the device, frame and operation and reaches the application's bounded recovery path.

## 4. Extract and validate passes

- [x] 4.1 Build the ordered pass plan with declared resource ranges, layout transitions and optional inputs. Unit-test missing producers, mismatched extents and skipped passes with named diagnostics.
- [x] 4.2 Move light compute, cloud work and existing depth recording behind the frame interface. Verify mask and shadow parity, empty bindings and compute-to-fragment visibility under Vulkan synchronization validation.
- [x] 4.3 Move far and near scene recording, scenery, animated geometry and character passes. Compare replay color and depth around the reversed-Z split and verify sleeper colour winding, exclude sleepers and at-grade routes from all shadow maps, and check mixed ground and elevated tiles after upload clipping.
- [x] 4.4 Move print and plant updates, glass, shutter exposures, water resolve, particles, inventory, UI and presentation. Compare reference captures with optional passes toggled and ensure offscreen replay starts no window.
- [x] 4.5 Document the pass dependencies and wire the application façade to the new backend. Verify the standalone replay matches live output and the dependency check still passes with all passes linked.
- [x] 4.6 Capture a live interface pass with bounded, versioned mesh, texture and material payloads. Test stale and truncated input and compare windowless Vulkan replay with the live output independently of full-scene verification.

## 5. Scale clustered lighting

- [x] 5.1 Separate culling bounds, shading records and optional shadow metadata. Validate host sizes, strides and offsets against compiled SPIR-V and rebuild all dependent shader variants through engine_view_shaders.
- [x] 5.2 Implement checked admission, stable priority and capacity diagnostics. Test invalid data, forced buffer and dispatch limits, failed growth, permuted inputs and return to normal capacity.
- [x] 5.3 Extend forward_plus CPU and Vulkan tests to 0, 1, 31, 32, 33, 1,023, 1,024, 1,025, 4,503 and 16,384 sources. Compare all masks and summaries at odd extents, near-plane crossings and the final depth slice.
- [x] 5.4 Add bounded summary traversal with a selectable linear reference. Compare candidate IDs and output on partial blocks, disjoint bits in the same word, helper invocations at triangle edges and thousands of coincident sources.
- [x] 5.5 Exercise all receiver paths in offscreen tests. Check opaque, glass, smoke, character, propeller and water contributions against the reference and verify cloud attenuation after removing all local lights.
- [x] 5.6 Extend and document --debug-fps with admission, bytes, coarse and fine tests and pass timings. Verify the sparse fixture skips empty groups and unavailable timestamps remain explicitly marked.

## 6. Schedule and cache local shadows

- [x] 6.1 Move projection and atlas placement out of EngineScene and remove workshop dependencies from cascade math. Verify tile bounds, face orientation, bias and existing fades against the fully funded reference.
- [x] 6.2 Implement conservative receiver coverage and light-space caster selection. Test a missed view, a camera inside the light, a transparent-only receiver and an off-screen caster shadowing a visible wall.
- [x] 6.3 Add stable priority, residency bonus and face, texel and memory budgets. Test equal scores, five remaining faces for a new lantern, layer exhaustion, zero budget and 4,500 shadow-free traffic lights.
- [x] 6.4 Track light, projection, slot, caster and spatial revisions. Compare against forced redraw during caster entry and removal, pose changes, animated foliage, material changes, rebase and device recreation.
- [x] 6.5 Implement preserved depth contents, bounded clears and valid layout transitions. Read back paired lantern tiles and the shared lamp and cascade atlas across partial updates, reassignment and allocation failure.
- [x] 6.6 Gate filtering on valid assignments and exact receiver tests. Verify denied lights keep their direct contribution, cube seams sample only their own face and Sun, Moon and cloud shadows survive a zero local budget.
- [x] 6.7 Document budget settings and log reuse, denial reasons, faces, updated texels and caster draws. Confirm static fully funded frames redraw no local depth after warm-up and moving scenes stay inside all limits.

## 7. Qualify and switch over

- [x] 7.1 Run the [paired replay protocol](design.md#qualification) on integrated and discrete GPUs. Deliver timings, images, memory peaks and validation results for linear versus summary traversal and forced redraw versus reuse.
- [x] 7.2 Enable optimizations independently where the qualification criteria pass. Verify the fallback modes still obey resource limits and reproduce the reference under identical admissions.
- [x] 7.3 Remove duplicate application packing and direct scene access from pass recording. Verify the dependency check, standalone replay and documented renderer integration from a clean build.
- [x] 7.4 Run the full CTest suite, shader validation, release packaging and native fullscreen recovery exercises. Record failures and skips separately and verify the installed build uses the expected shader set.

## 8. Outdoor performance (81c1caf)

- [x] 8.1 Cull terrain in each camera and shadow view, retain both water and bed bounds, and test partial shadow rows and returning workshop geometry.
- [x] 8.2 Reuse distant railway uploads between steps and test unchanged poses, revision invalidation, time limits and slot ownership.
- [x] 8.3 Overlap one graphics submission with CPU preparation and run the hidden Vulkan replay under synchronization validation.
- [x] 8.4 Set the default adaptive target to 70 FPS. Test recovery thresholds and the two outer shadow ranges while retaining close cascades and caster padding.
- [x] 8.5 Measure loaded moving cameras by day and night. Report average FPS and slow-frame percentiles separately from the paired qualification in section 7.
