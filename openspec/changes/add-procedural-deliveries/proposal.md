# Proposal

## Why

Passing Through already lets players drive, sail, read a paper map and operate a winch. Delivery contracts give these activities a shared purpose, with clients the player can recognise on later trips and cargo that can be lost and recovered.

## What Changes

- Generate local jobs from a varied XML catalogue. Residents keep their names, portraits, addresses, occupations, family ties, romantic relationships and individual pay rates. Quote the shortest legal road distance between stops.
- Add a selectable wooden noticeboard with room for 12 notices in every hangar. Inspect a loose paper in the inventory layer, accept it, carry several papers, track a job or confirm resignation. Return cancelled notices and replace completed jobs with fresh ones.
- Mark the current stop on the paper map and on the ground. Show a dashed shortest road route on request and mark separated cargo independently.
- Have the sender and recipient speak through the engineer's dialogue system with original procedural portraits. Use a Studio Ghibli-inspired hand-painted look for the portraits and editable wooden crate.
- Load a crate when the truck parks in the pickup box with its parking brake engaged. Simulate loose cargo on moving vehicles, on land and in water, including transfer to a boat, buoyancy and recovery with either winch.
- Pay the agreed amount once the matching crate reaches the delivery box. Persist papers, progress and a fictional Belle Époque currency. Show the balance in item selection and briefly on transactions.

## Capabilities

### New Capabilities

- `delivery-offers` covers residents, relationships, package selection, locality, road distances and quotes.
- `contract-papers` covers the board station, cloth papers, inventory selection and contract actions.
- `delivery-navigation` covers stop markers, parking boxes, optional directions and lost cargo pins.
- `cargo-physics` covers editable crates, moving support frames, collisions, floating and winch forces.
- `delivery-progress` covers handovers, dialogue, cancellation, replacement, payment and continuity across sessions.

### Modified Capabilities

## Impact

Add delivery logic under `src/delivery` and integrate it with workshop UI, Vulkan inventory and chart rendering, vehicle simulation, route snapshots, player data and the FBX catalogue. Ship new assets through CMake and extend CTest coverage. Reuse existing route connectivity, model bindings and player paths. Existing saves without delivery data start with an empty wallet and inventory of contracts. No external portrait service, new store or changes to world travel are required.
