# Proposal

## Why

World menu travel jumps directly to a new view, giving the player little sense of direction or distance. A continuous flight can show the route and give terrain workers time to prepare the destination.

## What Changes

- Start a guided free-camera flight when the player chooses a **Fly to** result or a **Teleport** hangar. Apply the same behavior to **Previous** and **Next**.
- Turn toward the destination in place, then accelerate and decelerate along a WGS-84 geodesic. Allow about 5–15 seconds from selection to arrival, including the turn.
- Climb higher on longer trips, reaching the stratosphere on long routes. Descend to 50 m above the local land or water surface.
- Leave the player in free flight at a searched place. For a hangar, finish the fly-in before switching workshops and easing into the interior. An interrupted trip must never switch workshops later.
- Start bounded terrain requests during the turn. Keep the existing rules for retiring geometry, reusing cached tiles and evicting data under memory pressure.

## Capabilities

### New Capabilities
- `world-travel` covers guided camera travel, destination terrain preloading and the handoff to free flight or a workshop.

### Modified Capabilities

## Impact

- The World controls, application loop, Vulkan camera and scene will share the travel request and completion state. Existing engine scheduling, audio continuity and per-workshop state guarantees still apply.
- Terrain scheduling will distinguish the current view from destination downloads within the existing worker pools and cache budgets.
- The plan adds a pinned geodesic calculation dependency for the 3D view and tests. It includes camera, UI, workshop and cache tests plus updates to the travel instructions in the README.
