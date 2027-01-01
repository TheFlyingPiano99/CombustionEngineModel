# Proposal

## Why

The Danube T4's wooden body is currently permanent, and delivery pickup assumes every winch-equipped truck has a bed. Swappable equipment would let the player expose the chassis, lift an existing load with a truck-mounted crane and transport it on a separate flatbed.

## What Changes

- From the hangar, choose **Customize truck bed**, select a T4 parked inside that hangar and fit the wooden bed or electric cable crane, or remove both to expose the chassis. The truck stays where it is parked and keeps its identity, engine and charge. No dedicated parking spot or replacement vehicle is required.
- Require the wooden bed for automatic delivery pickup and truck deck support. A crane or bare truck leaves the pickup pending even with a trailer attached. Players can lift existing parcels from the ground or another T4.
- Size the crane to load and unload its own rear-hitched flatbed across the usable deck. The player can complete both transfers with the truck parked and the trailer coupled throughout.
- Add a dedicated crane mode with slew, elevation, extension and cable controls. Power the geared drives from the vehicle circuit. Simulate a swinging hook using the winch cable solver and show a contextual Space prompt to attach or release at a fitting.
- Give the T4 a chassis-mounted pintle towbar in its FBX. Let the player hitch a compatible single-axle trailer, manoeuvre it in either direction and park it independently. Give it sprung wheels and a moving deck that supports loose cargo.
- Supply a standalone `truck-crane.fbx` with validated part tags and animated pivots, plus editable, original interwar FBX models with the same hand-painted mechanical detail as the truck, including visible mounting hardware, rigging and working linkages. Preserve the existing rear recovery winch.

- Finish the permanent chassis with three reinforced supports per running board, grey steel fasteners and continuous rounded exhaust elbows. Keep the exhaust seated as the engine moves.

## Capabilities

### New Capabilities

- `truck-equipment` covers fitting, removal, physical configuration and eligibility for pickup.
- `vehicle-cranes` covers powered crane operation, cable mechanics, hook targeting and load transfer.
- `trailer-towing` covers towbar compatibility, coupling, articulated dynamics and cargo on an independent deck.

### Modified Capabilities

- `simulation-models` gains binding, appearance and motion requirements for interchangeable equipment, towing hardware and the trailer.

## Impact

Touches vehicle configuration and controls, chassis mass and suspension, electrical accessories, winch endpoints, collision and terrain contact, delivery storage, workshop state, HUD, FBX export and packaging. Existing trucks default to timber beds. Trailer carriers need backward-compatible delivery save handling.

The delivery change is implemented but has not been archived into the main spec tree. This plan adds the bed condition under `truck-equipment` and preserves the existing contract and physical cargo rules. It requires no change to railway generation, scheduling or the engine solver and introduces no new external dependency.
