# Proposal

## Why

Artists currently need a C++ build to change a vehicle, plant or workshop prop. The simulator also relies on mesh attributes and local coordinate frames that a static scene snapshot would lose.

## What Changes

- Export the original workshop, equipment, vehicles, launch, vegetation and inventory meshes into editable FBX assets.
- Load named mesh parts and their vertex data at runtime, retaining the existing simulation as the source of pose and deformation.
- Provide an offline exporter and repeatable checks for fidelity and missing bindings.

## Capabilities

### New Capabilities

- `simulation-models` covers FBX asset exchange and binding to live simulation state.

### Modified Capabilities

None.

## Impact

Affects the Vulkan scene and inventory renderers, CMake dependencies, asset deployment and tests. Existing engine XML, avatar files and physics data remain compatible.
