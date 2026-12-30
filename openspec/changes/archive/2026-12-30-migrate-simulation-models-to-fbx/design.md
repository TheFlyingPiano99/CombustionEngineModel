# Design

## Context

The renderer consumes flat triangle streams. It uses signed material values for shading, compressed inventory data for polish and print, and instance data for vegetation. Hall placement depends on the selected engine and terrain.

## Goals / Non-Goals

Preserve the editable rest mesh and simulation attachment frames. Keep physical constraints, XML machinery, changing cable paths, site grading, lighting and live print in their current systems. Animation clip playback and avatar replacement are separate concerns.

## Decisions

- Use standard FBX meshes with stable node names and per-corner attributes. A single merged scene would lose wheel, lens and hinge boundaries.
- Load through ufbx and cache immutable parts. Keep the reference builders in an offline tool so edits survive a normal build.
- Drive rigid nodes from the existing transforms. Apply simulation deformation to local vertices before world placement. Baked keyframes could never cover arbitrary steering, impacts or page turns.
- Preserve the ordered leaf instance data and normalized root frame. This lets the same wind and impact equations drive both the branch mesh and its leaves.

## Risks / Trade-offs

- Editors may clamp signed attributes or rename nodes. Document the required channels and reject missing parts with a diagnostic.
- Per-frame parsing would stall simulation. Load once and exercise the resulting data through the existing scene tests.
- A capture at one floor height would detach props at other sites. Store local offsets and apply the current stand and site transforms.

## Migration Plan

Generate the reference assets offline, reload and compare them, then deploy the files with the matching renderer. Revert the renderer and assets together to roll back.
