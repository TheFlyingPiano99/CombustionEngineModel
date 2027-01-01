# Design

## Context

`src/delivery/client.hpp` is an empty class. The useful starting points are the traffic network, the workshop stations and the existing vehicle simulation. A stand owns workshop state, fleet selection swaps vehicle objects, and extra trucks currently survive only for the session. The renderer can be rebuilt during play. A contract therefore needs a lifetime independent of any stand, scene pointer, vehicle object or GPU buffer.

## Goals / Non-Goals

**Goals**

Keep a single authoritative record of each assignment, preserve a loose load across changes of frame and use the same legal roads for quotes and guidance. Keep generation and saves off the driving and rendering paths.

**Non-goals**

No global vehicle save system, new shop, new road generator, automatic boat pickup or replacement of the engine solver. The wallet supports debits without adding a purchase mechanic. Vehicles with real load surfaces can carry loose cargo. The stock T4 provides automatic pickup and the launch can take a physically placed load.

## Decisions

### 1. Own contracts at player scope

Create a delivery service in `src/delivery`, owned by the application alongside the workshop sessions. UI actions carry a contract ID and attempt number. Simulation events carry the same identifiers plus a stable crate ID. Advance state at one simulation boundary and publish immutable views to the board, carousel, scene and map. Separate mutable lists in those views could resurrect papers during a station change.

| Starting state | Trigger | Result |
| --- | --- | --- |
| Advertised | Accept | Reserve the original board slot, issue one paper and mark pickup |
| Awaiting pickup | Park successfully | Create one crate for this attempt and switch the stop |
| In transit | Drop, hook, transfer or change driver | Keep phase and update support and position only |
| Either active phase | Confirm resignation | Release lines, remove cargo and guidance, restore the original posting |
| In transit | Correct cargo settles in destination | Retire the assignment, credit the quote and request a replacement |

Derive papers from active contracts in acceptance order. Allow multiple papers and one tracked paper, so a dashed line has an unambiguous meaning. Reserve board space during acceptance so resignation always has a place. A new attempt gets a fresh token. Reject duplicate or late events, including callbacks arriving after removal. Keep a completed assignment key of sender, recipient, package and purpose with the fixed stops. A new ID or different wording alone cannot make that job eligible again. Introduce new residents if local combinations run out.

### 2. Generate residents before pairing them

Load `assets/delivery/catalogue.xml` through the existing pugixml target. Validate stable keys, references, required lists, ranges and template fields. Seed independent choices by player seed, locality and persistent resident ID. Store resolved values for published residents and notices so XML reordering cannot change a promise. Reuse local residents frequently, with new identities generated on demand. Generating both parties afresh per paper would break recurring households.

Use family IDs and a shared surname for relatives. Store romantic links once per unordered pair of unrelated adults of opposite sex. Select a work item from the sender's trade or an eligible family or romantic gift. Use matching note and dialogue templates. For example, a baker might send rye loaves to an innkeeper and a parcel of childhood recipes to a sister. Persist a portrait recipe with the face, hair, colours, accessories and work clothing. Compose original warm, hand-painted layers with fine outlines and expressive features in the existing portrait slot. Follow the requested Studio Ghibli aesthetic with original designs.

### 3. Use published road connections for quotes and directions

Expose a read-only, revisioned road view from the district and local routing work in `route_capture.cpp` and `route_product.hpp`. Preserve the directed exits in `world/route_graph.hpp` and source intervals, with resolved local geometry taking precedence. The ambient trip selector in `car/traffic.hpp` can choose a random reachable lane and includes whole endpoint lanes. Deliveries need exact endpoints.

- Anchor a home to a dry truck-sized area adjoining a legal road. Check approach, slope, clearance, level, obstacles and separation from intersections against available surface data before posting. Keep the geographic position, bearing, elevation reference and road access point. Use chart labels where present and fill missing address parts from local XML pools, including house numbers. Store the complete original address. Reproject from geography when the terrain frame changes.
- Use Dijkstra by road metres with temporary cuts at projected start and finish stations, including two points on one directed segment. Respect access, turn restrictions, one-way streets and separate levels. Return distance and the ordered curve samples in one result. Require both stops within a proposed 3 km road distance from hangar access and a positive pickup-to-recipient path. Give each hangar 12 slots and fill unreserved slots with eligible jobs. Retry missing coverage asynchronously using ordinary streaming and cache limits.
- Propose the **Aurelle** (100 centimes), with a base rate of 10 Aurelles/km. Give each resident a stable integer factor from 900 to 1100 thousandths. Quote in integer centimes using checked arithmetic, rounding once to the nearest centime with a one-centime minimum. A 2,000 m road trip at 1,050 thousandths pays 2,100 centimes. Store this value at posting.
- For tracking, project the player or occupied vehicle onto plausible nearby road access at the correct height. Recompute on deviation, stop change or new relevant coverage. Check request, paper, phase, origin and revision before publishing. Without a legal route keep the pins. Draw clipped dashes and icons in the map print coordinates before cloth deformation. Use geographic pins for the crate whenever its supporting vehicle differs from the occupied one or it is unsupported.

### 4. Share a physical paper and the existing dialogue controls

Extend `workshop::Station`, the Vulkan station anchors, hit testing and camera motion with a wall-mounted surface that has no tabletop hit area. Use four columns of three slots as guides. Vary sheet positions and angles deterministically within each slot so all 12 summaries stay readable and each sheet has an exposed click target. Resolve clicks front to back in board space. Animate the selected sheet from its projected corners into the inventory pass. Keep the summary separate from the full print so no private details appear on the board.

Replace enum-only carousel entries and picker results with item kind plus optional contract ID. Reuse the map and book print pipeline with a dedicated pinned cloth grid and rest mesh for the paper. Keep text and controls aligned through the sheet's UVs, isolate print resources across frames and consume modal input before driving or station handling. Preserve shortcuts, rotation and focus on removal. Bind balance visibility to item selection and a right-edge transaction animation of about three seconds.

Extend `workshop::Dialogue` and `dialogue_ui::Panel` with speaker data in place of assuming the engineer on every line. Retain the engineer fallback, portrait timing, letter sounds and skip controls. Trigger one relevant greeting per site visit, debounce boundary jitter and keep receipt acknowledgement independent of the payment event. Finish the current line from copied data even after the paper closes.

### 5. Detect handovers in the marked surface frame

Use one oriented box definition for translucent ground rendering and containment on the correct surface. Size it from the T4 footprint plus clearance. Proposed pickup tolerances are all footprint corners inside, speed below 0.1 m/s for 0.5 s and actual parking brake set. Search the rear bed for a clear resting pose with matching point velocity. If full, explain why and retry. Serialize simultaneous pickups in acceptance order and reserve each footprint.

For delivery require the matching crate's footprint inside the box at ground or bed height on that level, supported and settled for the same interval. A loose recovered crate can qualify. The brief specifies the brake for pickup only. Testing the truck at both ends would reward arriving without the parcel.

### 6. Solve support in carrier coordinates

Use a six-degree-of-freedom rigid box with mass, inertia, friction and low restitution, initially 0.6 m per side and 35 kg. Share dimensions with a tagged `delivery-crate.fbx` centred on the body, with painted timbers, braces, corner hardware and local eyes. Keep contact shapes independent of cosmetic edits as documented in `docs/fbx-models.md`. Build local bed floor, sides and ends from `truck_structure::members` and launch sole, benches and gunwales from `LaunchHull`. A solid chassis bounding box would fill the load space.

Integrate contact groups on the existing vehicle clock around `advancePair`, including unattended vehicles, with bounded substeps and one owner per body per interval. Schedule unsupported crates even without an occupied vehicle. Share immutable previous and current poses with presentation. A truck presentation worker must never race a second scene step. Use swept contact tests for thin walls, gravity, normal impulses, friction and angular reactions, passing equal and opposite impulses into the chassis or hull. Avoid counting crate weight again in dry mass.

For a carrier origin P, orientation R, velocity V and angular velocity W, keep supported position r, relative velocity u and relative angular velocity w in the carrier frame. Reconstruct inertial values at the start of each substep.

```text
x = P + R r
v = V + W cross (R r) + R u
omega = W + R w
```

Advance free motion in a nearby inertial frame, solve contacts against the moving surfaces and invert these relations using the end pose. Compose and invert orientations in the same order. This captures braking and turning without adding fictitious acceleration twice. Select support from persistent upward contacts with a small hysteresis. On release keep the world velocities including rotational motion. Interpolate the carrier and relative pose at the same time. Apply coordinate rebases and pavement corrections to both together without introducing velocity.

Free crates use the published ground and road contacts, with water height, wave velocity and current sampled at distributed submerged volumes. Apply displaced-water lift, drag and torque, masking water inside the dry hull. Keep a geographic fallback for distant sleeping bodies. Suspend integration where support data is missing.

### 7. Treat crate fittings as moving winch endpoints

Add a crate kind and stable handle to `Winch::Anchor`. Distinguish local fittings from world points in `translate`. A crate has no drum or vehicle tow slot. Resolve its eye position and point velocity for targeting, cable rendering and each solve. Extend both `truck.inl` and `boat_lines.inl` to apply the other end's impulse and moment to the crate on the shared clock. A fixed post target would absorb the pull. Release both references on detach, break, reset, delivery or cancellation.

### 8. Persist one consistent player snapshot

Use a versioned file under `SimulatorSandbox::paths::data()` with seed, IDs, residents, relationships, board slots, issued terms, attempts, tracking, completed keys, wallet and crate snapshots. Save transitions as one unit through a serial writer with temporary file, flush, atomic replacement and last-good backup. Publish durable transaction results once, keyed by attempt, before showing success. Keep the previous state on failure, surface a retry and prevent a competing transition. Checkpoint moving bodies periodically and flush on transfer and clean exit. Separate wallet and inventory saves could lose a payment or allow a replay.

Store geographic body pose and optional carrier-relative pose with stable carrier identity. Restore relative support only for a matching carrier at the saved location. If the vehicle no longer exists, place the same crate safely at the saved site on resolved ground or water and mark it for recovery. Never bind a reused fleet slot by index alone. Wait for coverage before materialising a distant crate. Graphics recovery rebuilds only views.

## Risks / Trade-offs

- **Sparse road data** → Test all stock hangars with cached and partial maps. Defer unverifiable slots and preserve existing terms across updates.
- **Contact jitter or double stepping** → Replay identical substeps at 30, 60 and 144 Hz, compare release velocity and require less than 1 cm of relative drift over 60 seconds of steady travel on a level carrier.
- **Content repetition and unreadable text** → Exercise long accented addresses, crowded boards and many generated families. Review portrait diversity and wood detail alongside existing assets.
- **Write interruption** → Inject failures before and after snapshot replacement. Preserve unreadable or newer files for recovery and never silently reset money.

## Migration Plan

Ship the catalogue, models, portrait resources and UI through `cmake/Resources.cmake` and validate installed assets. Initialise only when no delivery snapshot exists. Leave existing player directories, maps and preferences intact. A rollback to a prior binary ignores the separate file. Preserve it for a later upgrade.
