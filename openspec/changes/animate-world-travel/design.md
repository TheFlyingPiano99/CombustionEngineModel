# Design

## Context

`GUI::readWorkshopMenus` already distinguishes a confirmed place, a workshop index change and a return to the current hangar. Today `VulkanEngineView::flyTo` assigns a new eye at 120 local metres and a fixed northward heading. In `src/app/main.cpp`, the hangar branch separately swaps stands, vehicles, airflow, audio and editor state. The same loop invalidates terrain deliveries on travel input.

`EngineScene::locationAt` reconstructs horizontal position and sets height to zero. The renderer tracks local Z and `terrainDatum_m()` separately. `changeFlightFrame` retains geographic data across ordinary rebases, while `setFlightOrigin` clears the scene's geographic windows and datum. These distinctions determine how to move the eye and when to reset deliveries.

## Goals / Non-Goals

- Give the view one source of camera motion per frame and the application sole responsibility for committing a workshop change.
- Keep position independent of frame rate, tile latency and the number of rebases. Terrain safety may adjust the vertical path.
- Preserve manual travel, search, menu visibility, engine scheduling and cache budgets. Exclude general autopilot controls, route-wide terrain downloads, building collision planning and changes to saved data.

## Decisions

### 1. Separate flight from the workshop transaction

Resolve the menu input once into an absolute target, display name and optional workshop index. Resolve Previous and Next with the existing wraparound. Close the menu as today. For the active hangar inside the workshop, retain the local return behavior without a world tour. From the globe or a displaced vehicle, fly to the active stand before returning control there.

```text
selection --> turn --> travel --> present 50 m view --> free flight (place)
                   |                                 |
                   +--> cancel or retarget            +--> commit once --> interior (hangar)
```

Keep a single optional flight in the view with a unique request ID. Advance it after handling input and before streaming, using monotonic active time independent of engine time. Suspend elapsed time while paused in the main menu or while the window lacks focus. Manual movement, mouse look, orbit, camera exit and taking control of a vehicle invalidate pending arrival before their normal action. A replacement samples the last displayed pose. Clear stale orbit bookmarks, movement residuals and prediction velocity. Keep the destination name through the initial local portion of the trip.

For a hangar, emit a one-shot completion only after presenting the endpoint. Consume it in the application on the next iteration after checking cancellation. Reuse the current validate-before-leaving sequence, including preparation of the destination stand, airflow and berth before mutating live state. Save the departure state at commit time. A preparation failure leaves the original stand active, reports the error and releases the camera at the arrival pose. Avoid repeating a failed transfer.

On success, re-express the outdoor pose in the new workshop frame, including its vertical datum. Seed `workshop::CameraMotion` and the listener from that pose as `glideToSelection` does, then blend to the normal interior view. Use a short fade through opaque roof or wall crossings on exit and entry. The interior transition follows the 5–15 s outdoor flight. Switching the stand at selection would make mid-flight cancellation require rolling back live engine and vehicle state.

### 2. Sample a geodesic in metres

Use the standalone GeographicLib C geodesic routines, pinned by release and checksum with CMake FetchContent for the 3D view and associated tests. Retain the license notice. Compute the WGS-84 inverse line once and sample position and forward azimuth by distance in double precision. This handles near-antipodal cases where an iterative Vincenty solution can fail. The existing spherical `bearingTo` remains useful for streaming heuristics but approximates long ellipsoidal routes. Linear interpolation of longitude also takes the long way across the date line.

Capture the displayed eye, forward and up before changing mode. In local views use `locationAt` for the ground point and local Z in metres plus the datum for altitude. The overview globe has a radius of 50 scene units. Map the eye direction to geographic coordinates and scale its radial distance by Earth's radius, preserving apparent size and orientation at the transition. Never treat overview coordinates as workshop metres.

Turn in place toward the initial tangent, easing the shortest wrapped yaw and pitch. Convert clockwise-from-north azimuth to the view's east-based yaw. Follow the forward tangent in the local basis, keeping a stable up vector and easing the gaze downward for arrival. Carry orientation in Earth-centred coordinates through pole crossings to avoid a spurious half-turn. Use the line's final tangent at the endpoint. For coincident points retain heading and ease just the height over a short local transition, or complete immediately if already there.

### 3. Tune time and height independently

Proposed defaults for surface distance `d` in metres use a logarithmic duration so regional flights remain distinguishable. A saturating lift gives long trips a stratospheric view without pushing normal flights into the renderer's 80 km space mode.

```text
T = 5 + 10 * min(1, log1p(d / 10000) / log1p(1000)) seconds
turn = 0.6 + 0.6 * abs(wrapped yaw change) / pi seconds
lift = 45000 * d / (d + 500000) metres
ease(t) = 6t^5 - 15t^4 + 10t^3     for t clamped to [0, 1]
```

| Surface distance | Total time | Lift above higher endpoint |
| --- | ---: | ---: |
| 1 km | 5.1 s | 90 m |
| 100 km | 8.5 s | 7.5 km |
| 1,000 km | 11.7 s | 30 km |
| 10,000 km | 15.0 s | 42.9 km |

After the turn, set `t = (elapsed - turn) / (T - turn)`. Sample the line at `d * ease(t)` and derive horizontal velocity from its derivative for lookahead. Use the same easing separately for the turn, the climb to the midpoint and the descent. This gives zero velocity and acceleration at joins. For low departures, peak at the higher endpoint altitude plus lift. Taper extra climb to zero as starting clearance approaches the planned height above local ground. If already above that height, ease directly down to the target. Clamp the final sample to the exact destination.

Use a prefetched elevation sample as an early endpoint estimate, falling back through coarser data to the existing level surface. Blend revised estimates into the remaining descent. Once covered by the local scene, use `terrainHeightAt` plus 50 m, including the water surface. The manual `cameraFloor` alone permits submersion. Keep safety clearance above known terrain in transit, smoothing corrections where safe. If detail is late, finish on time and track surface refinement at the stationary endpoint until settled or the player intervenes. Never hold the flight waiting for network data.

### 4. Move the frame with the camera

Project each geographic sample into the current tangent frame and subtract its current datum for local Z. Large time steps can span many frame radii. Recenter directly on the geographic sample before converting to float when outside the safe local range, using the geographic-data-preserving rebase path and the existing workshop proximity rules. Include the full Earth-centred separation in that decision. An antipode can project to nearly zero east and north. Reconcile the rendered eye after scene build and floor correction. Use the same pose for audio, weather, the streaming centre and the next manual frame.

Replace travel-input and origin-difference guesses in the application reset block with an explicit signal for a destructive scene reset. Ordinary flight rebases must not clear delivery flags, reset weather or empty map windows. Preserve genuine resets for workshop changes, explicit returns and other paths that actually discard scene data. On workshop commit, redeliver cached tiles into the new local frame without flushing the streams.

### 5. Request the destination without drawing it early

Expose the optional destination and request ID on `StreamingView`. In `streamTerrain`, treat changes to this hint as a reason to bypass poll throttling and replan even if the eye is stationary. Keep the current view's elevation, map, skyline, depth and aerial plans authoritative for rendering. Preserve normal high-speed lookahead.

- Start with a bounded destination set of the centre zoom-15 elevation tile, its zoom-13 parent, and centre zoom-13 and zoom-14 ground maps. Derive levels from the existing policy. Reuse the normal disk lookup, workers, retries and shared `TileMemory`.
- Merge unique keys into **download** priorities on every retarget and retry, including during space mode. Schedule essential visible centre and fallback first, then destination work before the long peripheral queue. Retain in-flight ownership across replans. The `warm` argument only retains handles and a one-off request would be cancelled on the next retarget.
- Keep **delivery** limited to current-view keys. Filter `residency::handoff`'s cached-map iteration to the local and skyline plans to prevent distant keys aliasing atlas slots. If a delivered key becomes preload-only, clear its delivery marker when its visible slot retires so it can be delivered again. Keep eviction, collection, disk publication and progress counters tied to actual view keys.
- Remove only the obsolete demand on cancellation or replacement. On arrival, promote shared keys directly into the visible set before withdrawing the hint. Let ordinary stream retirement park decoded tiles or evict them under pressure. No departure pin, purge, separate cache or extra worker pool is needed.

## Risks / Trade-offs

- **Slow tiles or steep relief** → Test with delayed and missing elevation, prioritize clearance and allow a corrected final height. Unknown terrain cannot be guaranteed clear before data arrives.
- **Rapid rebases and expensive terrain work** → Check long flights for stalls, stale mesh publication and repeated cancellation of still-needed downloads. Measure frame times and audio continuity during workshop entry.
- **Camera transitions through buildings** → Review both directions visually, including a globe departure and an arrival with late scene detail. Keep fades local to the obstruction.
- **New build input** → Verify the pinned C source and license on supported builds, including a cached offline rebuild. Keep non-3D targets independent.

## Migration Plan

Ship the menu, flight, handoff and streaming changes together after automated and visual checks. No save or cache migration is required. Reverting the integration restores the instantaneous path and removes the geodesic build dependency.
