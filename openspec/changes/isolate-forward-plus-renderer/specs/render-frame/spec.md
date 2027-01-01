# Render frame

## Purpose

Allow the game, streaming services and renderer to evolve independently while presenting a consistent frame during updates and graphics recovery.

## ADDED Requirements

### Requirement: Render from independent inputs

The renderer SHALL consume immutable visual data and explicit resource versions. Its public contract and implementation SHALL be buildable without simulation, gameplay, UI toolkit or world loader dependencies. Rendering SHALL neither query producer state nor drive simulation or loading.

#### Scenario: Replay without a world

- **WHEN** a standalone test supplies recorded resources and frames with the same initial render history and settings as a live scene
- **THEN** it obtains the same draw selection, lighting and output within the documented image tolerance without starting any game or streaming service

#### Scenario: A producer changes after submission

- **WHEN** a producer mutates or releases its working data immediately after submitting a frame
- **THEN** every pass for that frame still observes its submitted transforms, materials, lights, camera and environment
- **AND** later changes appear only in subsequent submissions

### Requirement: Publish compatible resources atomically

The renderer SHALL accept completed resources only for their intended device, coordinate system and content revision. It SHALL retain resources through their last GPU use, expose readiness to the adapter and continue rendering compatible data without waiting for world workers.

#### Scenario: Replacement is delayed or fails

- **WHEN** an upload is incomplete, fails or arrives after a newer version
- **THEN** the previous compatible geometry and its matching coverage remain together until a valid replacement can publish
- **AND** no pending result suppresses fallback paint or changes contact ownership

#### Scenario: Travel changes the origin

- **WHEN** the display origin changes during a transfer and remote preload finishes
- **THEN** only resources compatible with the new display frame and authorized for the rendered view may appear
- **AND** an old resource still referenced by an earlier submission stays alive through its final use

### Requirement: Make pass dependencies explicit

A frame SHALL validate its required inputs and order all writes before dependent reads. Optional passes SHALL provide a valid fallback or remove their consumers when skipped. A rejected frame SHALL report the failed dependency without submitting partial work.

#### Scenario: A required attachment is missing

- **WHEN** a composition pass would read an attachment that was neither imported nor produced
- **THEN** the renderer rejects the plan before submission and names the pass and attachment

#### Scenario: Optional work disappears

- **WHEN** a frame with local lights, shadow maps and overlays is followed by one with none
- **THEN** the new frame uses valid bindings and reads no obsolete masks, maps or overlay content

### Requirement: Rebuild without advancing the game

The renderer SHALL rebuild extent-dependent state after resize and discard invalid device resources on loss. It SHALL expose failures and checkpoints to the application for bounded recovery under the existing fullscreen contract.

#### Scenario: Resize through zero extent

- **WHEN** the drawable extent becomes zero and later returns at another size
- **THEN** rendering suspends while empty and resumes with matching projections, attachments and light grid

#### Scenario: Recreate the device mid-transfer

- **WHEN** a device is lost during an upload and the application retries the same frame
- **THEN** old device work cannot publish, required resources are restored from compatible inputs and the renderer can replay the frame without another simulation tick
- **AND** a failed retry returns a diagnostic to the existing recovery policy
