# Tasks

## 1. Player state and payment

- [x] 1.1 Define resident, household, relationship, stop, offer, attempt and crate identities under `src/delivery`. Register a CTest target and verify two papers from one sender remain independently addressable.
- [x] 1.2 Implement the state table in design section 1, reserving slots and deriving inventory and tracking views. Test double acceptance, both cancellation phases, reacceptance and stale events.
- [x] 1.3 Add checked centime credits and debits, promised-price settlement and completed assignment history. Test rounding, overflow, replay and competing cancellation and completion.
- [x] 1.4 Add versioned snapshots, serialised atomic saves and backup recovery under the player data path. Test missing, corrupt and newer files and interrupt a payout before and after replacement.
- [x] 1.5 Own the service across workshop sessions and graphics recovery. Document lifetime and save location in `docs/architecture.md` and verify a stand swap preserves both papers and one wallet.

## 2. Residents and catalogue

- [x] 2.1 Load and validate the XML catalogue with pugixml. Test duplicate keys, missing goods, malformed templates and invalid payment ranges with actionable diagnostics.
- [x] 2.2 Populate and package varied names, address fragments, trades, goods, personal and romantic gifts, appearance options, descriptions, notes and handover lines. Document an example trade and verify adding it works from an installed resource tree.
- [x] 2.3 Generate and persist residents, portrait recipes, rates, family groups and eligible mutual pairs. Run seeded tests beyond the name pool and verify identity stability after restart and catalogue reordering.
- [x] 2.4 Select work, family and romantic parcels with matching copy. Test both directions for a couple, shared family surnames, unrelated strangers, self-exclusion and ordinary professional orders.

## 3. Road access and local offers

- [x] 3.1 Expose immutable compatible district and resolved road data. Extend route fixtures to check local precedence, stale revisions and continued traffic operation during queries.
- [x] 3.2 Implement directed shortest paths returning clipped curve samples and metres. Test partial edges, reverse direction, one-way loops, forbidden turns, rail crossings, overpasses and unreachable roads.
- [x] 3.3 Find usable oriented parking sites, resolve full geographic addresses and bind them to residents. Test slopes, overlapping sites, water, obstacles, missing labels and coordinate rebases.
- [x] 3.4 Generate local postings asynchronously with configurable range and 12 slots per hangar. Verify 12 eligible jobs fill an empty board, both stops are local, disconnected candidates are excluded and missing data retries without a foreground wait.
- [x] 3.5 Freeze the pickup-to-recipient price using the sender factor. Verify the river detour and 19/21 Aurelle examples, unchanged terms on reroute, same-job returns and distinct replacements after exhaustion.
- [x] 3.6 Document locality, route availability and price calculation in the player guide. Compare an example against a seeded road fixture.

## 4. Board, paper and wallet presentation

- [x] 4.1 Add the wooden board model, wall surface, selection anchor and camera target. Extend workshop UI tests for physical hits, misses and smooth transitions from existing stations.
- [x] 4.2 Render stable scattered summaries and pick the front visible sheet. On a full board, check that all 12 notices show only readable distance and pay and that each can be clicked, inspected and closed without acceptance.
- [x] 4.3 Give carousel entries and inventory picking stable paper IDs. Extend rotation, hover, Enter, removal, map and compass shortcut tests with several papers present.
- [x] 4.4 Add the sheet rest mesh, cloth simulation, print surface and foreground transition. Validate grid bindings and inspect long accented addresses, names, price, notes and description while flexing and resizing.
- [x] 4.5 Wire Accept, Track, stop tracking and Cancel with a modal Yes/No prompt. Test both choices, Escape, repeated clicks, action capture and closing a removed paper without selecting its neighbour.
- [x] 4.6 Display the balance in item selection and briefly slide it in from the right on credits and debits. Verify timeout, rapid transactions, overlap with selection and hidden state during inspection.
- [x] 4.7 Update `docs/ui.md` with the board and paper controls and follow them through a two-paper acceptance and resignation.

## 5. Handover dialogue and navigation

- [x] 5.1 Create original layered portrait art and compose it from saved traits. Check a seeded portrait gallery for variety, consistent returning speakers and the requested Studio Ghibli-inspired treatment.
- [x] 5.2 Extend the engineer dialogue panel and speech events for both parties. Test arrival, lingering, skip, letter cues, closing after completion and regression of engineer comments.
- [x] 5.3 Project the active pickup or destination and separate cargo onto the map. Render the translucent world box from the same stop definition. Verify phase changes, wrong-level rejection, vehicle swaps and moving crate pins using fixture poses.
- [x] 5.4 Connect tracked papers to route requests and dashed map print geometry. Test deviation, pan, zoom, folds, late results, offline gaps, untracking and switching between contracts.
- [x] 5.5 Document the stop and recovery symbols in `README.md` and confirm each matches the in-game chart.

## 6. Physical cargo and support

- [x] 6.1 Author and package the editable wooden crate FBX with named parts and fittings. Document scale and bindings in `docs/fbx-models.md`, run model tests and inspect an edited paint override beside the T4.
- [x] 6.2 Add rigid-body state, carrier adapters and world-to-local pose and velocity conversions. Test rotating offsets, release velocity, changing support and origin rebases.
- [x] 6.3 Derive bed, sides, end boards, cockpit, seats and gunwale contact shapes from vehicle geometry. Verify a crate fits in each open space and cannot pass through a side during a swept impact.
- [x] 6.4 Solve crate contacts with carriers, other loads, ground and raised roads. Test friction, tipping, falls, weight and impact reactions, bridge clearance and recovery of resting contact.
- [x] 6.5 Integrate once per shared interval for driven, unattended and unsupported bodies, including the presentation worker. Replay acceleration, braking and turns at 30/60/144 Hz and check the steady-travel drift budget on both carriers.
- [x] 6.6 Render synchronised carrier and crate poses, handle pavement corrections and suspend distant loads safely. Verify no jumps through a camera rebase, a traffic update or an occupied vehicle change.
- [x] 6.7 Apply partial-volume buoyancy, drag and torque with local waves and current. Extend boat tests for dry decks, falling overboard, floating equilibrium, shoreline contact and transfer onto the launch.

## 7. Winch recovery and physical handovers

- [x] 7.1 Add stable crate eyes, reach tests, targeting rings, hit selection and moving endpoints. Extend winch tests for both drums, local eye rebasing and existing vehicle, post and tree targets.
- [x] 7.2 Route cable force and torque through truck and launch substeps. Test hauling on land and water, payout, snap, detach, cancelled and delivered loads and stale handles.
- [x] 7.3 Connect the pickup box to the controlled truck's parking state and clear bed poses. Test partial entry, rolling, service brake, full bed, simultaneous jobs and one-time loading.
- [x] 7.4 Connect supported crate containment to atomic settlement and cleanup. Test a wrong crate, empty truck, drive-through, loose recovered crate and a hooked load with the destination occupied for multiple ticks.
- [x] 7.5 Checkpoint and restore cargo on the same carrier or at its geographic fallback. Test a missing spawned truck, slot reuse, distant water, incomplete terrain, hangar transfer and reload without duplicate spawns.
- [x] 7.6 Document pickup, loss, boat carriage, recovery, delivery and payment in `README.md`. Follow the instructions with both winches and verify the resulting wallet and inventory.

## 8. Integrated acceptance

- [x] 8.1 Run a seeded trip from board to payment with two contracts, a restart, a vehicle switch, a lost crate, recovery and one resignation. Confirm one credit, one restored notice, one distinct replacement and no stale pins or lines after another restart.
- [x] 8.2 Visit every stock hangar with cached and partial coverage. Check board usability, valid reachable stops where available, graceful retries and responsive driving during route updates.
- [x] 8.3 Run the configured CTest suite with failure output and installed `--check-install` checks. Record results for delivery, road placement, workshop UI, Bible, engine scene, boat, FBX, release install and upgrade coverage.

## Verification

- Built Passing Through on Linux with Clang 19, the FBX exporter enabled and the optional VRM downloads disabled. The engineer used the procedural fallback. The simulation and road targets used compiler optimization after unoptimized runs exceeded test time limits.
- All 23 configured tests passed with `ctest --test-dir build/jobs --output-on-failure --timeout 1200 -j3`. Coverage included delivery state, physics and trip, road placement, route ground and release, workshop and RmlUi, Bible, engine scene, boat, FBX models and round trip, release installation and upgrade. The relocated installation passed `--check-install`.
- After refining board searches and dialogue, all 12 selected regression tests passed again. The install test also checks that removing either the catalogue or crate causes an error.
- The seeded scene test used synthetic cached vector tiles and directed lanes at all seven stock workshop coordinates. It exercised absent and partial coverage, 12 notices, two accepted jobs, a resignation, reload, recovery and a single payment. A separate full-bed case filled nine positions and left a tenth pickup waiting until space became available.
- Inspected CPU renderings of the board, waybill, portrait gallery and a repainted FBX crate on the T4. Live map downloads and a manual Vulkan playthrough were outside this automated run.
