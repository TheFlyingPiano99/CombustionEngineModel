# Tasks

## 1. Player state and payment

- [ ] 1.1 Define resident, household, relationship, stop, offer, attempt and crate identities under `src/delivery`. Register a CTest target and verify two papers from one sender remain independently addressable.
- [ ] 1.2 Implement the state table in design section 1, reserving slots and deriving inventory and tracking views. Test double acceptance, both cancellation phases, reacceptance and stale events.
- [ ] 1.3 Add checked centime credits and debits, promised-price settlement and completed assignment history. Test rounding, overflow, replay and competing cancellation and completion.
- [ ] 1.4 Add versioned snapshots, serialised atomic saves and backup recovery under the player data path. Test missing, corrupt and newer files and interrupt a payout before and after replacement.
- [ ] 1.5 Own the service across workshop sessions and graphics recovery. Document lifetime and save location in `docs/architecture.md` and verify a stand swap preserves both papers and one wallet.

## 2. Residents and catalogue

- [ ] 2.1 Load and validate the XML catalogue with pugixml. Test duplicate keys, missing goods, malformed templates and invalid payment ranges with actionable diagnostics.
- [ ] 2.2 Populate and package varied names, address fragments, trades, goods, personal and romantic gifts, appearance options, descriptions, notes and handover lines. Document an example trade and verify adding it works from an installed resource tree.
- [ ] 2.3 Generate and persist residents, portrait recipes, rates, family groups and eligible mutual pairs. Run seeded tests beyond the name pool and verify identity stability after restart and catalogue reordering.
- [ ] 2.4 Select work, family and romantic parcels with matching copy. Test both directions for a couple, shared family surnames, unrelated strangers, self-exclusion and ordinary professional orders.

## 3. Road access and local offers

- [ ] 3.1 Expose immutable compatible district and resolved road data. Extend route fixtures to check local precedence, stale revisions and continued traffic operation during queries.
- [ ] 3.2 Implement directed shortest paths returning clipped curve samples and metres. Test partial edges, reverse direction, one-way loops, forbidden turns, rail crossings, overpasses and unreachable roads.
- [ ] 3.3 Find usable oriented parking sites, resolve full geographic addresses and bind them to residents. Test slopes, overlapping sites, water, obstacles, missing labels and coordinate rebases.
- [ ] 3.4 Generate local postings asynchronously with configurable range and 12 slots per hangar. Verify 12 eligible jobs fill an empty board, both stops are local, disconnected candidates are excluded and missing data retries without a foreground wait.
- [ ] 3.5 Freeze the pickup-to-recipient price using the sender factor. Verify the river detour and 19/21 Aurelle examples, unchanged terms on reroute, same-job returns and distinct replacements after exhaustion.
- [ ] 3.6 Document locality, route availability and price calculation in the player guide. Compare an example against a seeded road fixture.

## 4. Board, paper and wallet presentation

- [ ] 4.1 Add the wooden board model, wall surface, selection anchor and camera target. Extend workshop UI tests for physical hits, misses and smooth transitions from existing stations.
- [ ] 4.2 Render stable scattered summaries and pick the front visible sheet. On a full board, check that all 12 notices show only readable distance and pay and that each can be clicked, inspected and closed without acceptance.
- [ ] 4.3 Give carousel entries and inventory picking stable paper IDs. Extend rotation, hover, Enter, removal, map and compass shortcut tests with several papers present.
- [ ] 4.4 Add the sheet rest mesh, cloth simulation, print surface and foreground transition. Validate grid bindings and inspect long accented addresses, names, price, notes and description while flexing and resizing.
- [ ] 4.5 Wire Accept, Track, stop tracking and Cancel with a modal Yes/No prompt. Test both choices, Escape, repeated clicks, action capture and closing a removed paper without selecting its neighbour.
- [ ] 4.6 Display the balance in item selection and briefly slide it in from the right on credits and debits. Verify timeout, rapid transactions, overlap with selection and hidden state during inspection.
- [ ] 4.7 Update `docs/ui.md` with the board and paper controls and follow them through a two-paper acceptance and resignation.

## 5. Handover dialogue and navigation

- [ ] 5.1 Create original layered portrait art and compose it from saved traits. Check a seeded portrait gallery for variety, consistent returning speakers and the requested Studio Ghibli-inspired treatment.
- [ ] 5.2 Extend the engineer dialogue panel and speech events for both parties. Test arrival, lingering, skip, letter cues, closing after completion and regression of engineer comments.
- [ ] 5.3 Project the active pickup or destination and separate cargo onto the map. Render the translucent world box from the same stop definition. Verify phase changes, wrong-level rejection, vehicle swaps and moving crate pins using fixture poses.
- [ ] 5.4 Connect tracked papers to route requests and dashed map print geometry. Test deviation, pan, zoom, folds, late results, offline gaps, untracking and switching between contracts.
- [ ] 5.5 Document the stop and recovery symbols in `README.md` and confirm each matches the in-game chart.

## 6. Physical cargo and support

- [ ] 6.1 Author and package the editable wooden crate FBX with named parts and fittings. Document scale and bindings in `docs/fbx-models.md`, run model tests and inspect an edited paint override beside the T4.
- [ ] 6.2 Add rigid-body state, carrier adapters and world-to-local pose and velocity conversions. Test rotating offsets, release velocity, changing support and origin rebases.
- [ ] 6.3 Derive bed, sides, end boards, cockpit, seats and gunwale contact shapes from vehicle geometry. Verify a crate fits in each open space and cannot pass through a side during a swept impact.
- [ ] 6.4 Solve crate contacts with carriers, other loads, ground and raised roads. Test friction, tipping, falls, weight and impact reactions, bridge clearance and recovery of resting contact.
- [ ] 6.5 Integrate once per shared interval for driven, unattended and unsupported bodies, including the presentation worker. Replay acceleration, braking and turns at 30/60/144 Hz and check the steady-travel drift budget on both carriers.
- [ ] 6.6 Render synchronised carrier and crate poses, handle pavement corrections and suspend distant loads safely. Verify no jumps through a camera rebase, a traffic update or an occupied vehicle change.
- [ ] 6.7 Apply partial-volume buoyancy, drag and torque with local waves and current. Extend boat tests for dry decks, falling overboard, floating equilibrium, shoreline contact and transfer onto the launch.

## 7. Winch recovery and physical handovers

- [ ] 7.1 Add stable crate eyes, reach tests, targeting rings, hit selection and moving endpoints. Extend winch tests for both drums, local eye rebasing and existing vehicle, post and tree targets.
- [ ] 7.2 Route cable force and torque through truck and launch substeps. Test hauling on land and water, payout, snap, detach, cancelled and delivered loads and stale handles.
- [ ] 7.3 Connect the pickup box to the controlled truck's parking state and clear bed poses. Test partial entry, rolling, service brake, full bed, simultaneous jobs and one-time loading.
- [ ] 7.4 Connect supported crate containment to atomic settlement and cleanup. Test a wrong crate, empty truck, drive-through, loose recovered crate and a hooked load with the destination occupied for multiple ticks.
- [ ] 7.5 Checkpoint and restore cargo on the same carrier or at its geographic fallback. Test a missing spawned truck, slot reuse, distant water, incomplete terrain, hangar transfer and reload without duplicate spawns.
- [ ] 7.6 Document pickup, loss, boat carriage, recovery, delivery and payment in `README.md`. Follow the instructions with both winches and verify the resulting wallet and inventory.

## 8. Integrated acceptance

- [ ] 8.1 Run a seeded trip from board to payment with two contracts, a restart, a vehicle switch, a lost crate, recovery and one resignation. Confirm one credit, one restored notice, one distinct replacement and no stale pins or lines after another restart.
- [ ] 8.2 Visit every stock hangar with cached and partial coverage. Check board usability, valid reachable stops where available, graceful retries and responsive driving during route updates.
- [ ] 8.3 Run the configured CTest suite with failure output and installed `--check-install` checks. Record results for delivery, road placement, workshop UI, Bible, engine scene, boat, FBX, release install and upgrade coverage.
