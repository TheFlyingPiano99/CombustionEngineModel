# Tasks

## 1. Share camera-aware scheduling

- [x] 1.1 Rank by footprint distance band and camera visibility. Preserve independent admission, cancellation, single ownership and deterministic ties.
- [x] 1.2 Refresh pending priorities on movement and turns, including projected curve work, outline and geometry claims and GPU route transfers.
- [x] 1.3 Test near, visible, off-screen, projected and cancelled work.

## 2. Split the curve stage

- [x] 2.1 Schedule horizontal road and rail fits on a two-by-two elevation tile grid and reuse complete fits at seams.
- [x] 2.2 Split paint preparation across four child jobs and reconstruct each atlas page with original intervals, ordering, crossings and phase.
- [x] 2.3 Display child states in F8 and compare split and unsplit output on a seam-crossing fixture.

## 3. Prepare scenery incrementally

- [x] 3.1 Assign building and vegetation placement and selection to separate workers and drain borrowed work on failure.
- [x] 3.2 Use shared dispatch for map objects, grass preparation, sign and crossing tiles. Preserve deterministic publication.
- [x] 3.3 Reuse detail runs and support depths and invalidate them when terrain changes.
- [x] 3.4 Give models reserved Vulkan slices and write only changed blocks, retaining shadow and crown offsets. Skip unchanged layers on vehicle and skyline updates.
- [x] 3.5 Cover worker identity and failure, detail transitions, buffer reuse and overflow in tests.

## 4. Verify

- [x] 4.1 Run Release road placement, route ground, route release, engine scene and delivery regression tests.
- [x] 4.2 Measure the isolated road benchmark against the prior build and report frame pacing and CPU scenery cost.
- [x] 4.3 Validate the OpenSpec change and check the diff.

## 5. Restrict distant rendering

- [x] 5.1 Limit mesh selection by the camera split and restrict far colour draws to terrain, mapped water and billboards.
- [x] 5.2 Keep route paint visible across the split without changing contacts or upload ownership.
- [x] 5.3 Preserve the single cloud grid and skip distant receiver shadow maps and canopy depth sampling.
- [x] 5.4 Check billboard selection and pass eligibility, run Release regressions and compare clear and cloudy GPU timings.
