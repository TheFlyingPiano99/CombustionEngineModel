# Proposal

## Why

The game’s title is **Passing Through**. The former engineering name still appears in the application, build outputs, documentation and model metadata, and switching views can hide the game title entirely.

## What Changes

- Use **Passing Through** in every game window, dialog caption, Vulkan application label, guide and FBX creator field.
- **BREAKING** Use `SimulatorSandbox` for the CMake project and root C++ namespace. Rename the game target to `PassingThrough` and the executable to `PassingThrough` with its platform extension. Update both launchers, process checks and command examples together.
- Use the new identity in radio requests and storage paths. Preserve existing bookmarks, downloaded editions and offline terrain through a documented upgrade.

## Capabilities

### New Capabilities

- `game-identity` defines how players, build tools and external services identify the game across modes and upgrades.

### Modified Capabilities

## Impact

The change touches CMake, GUI and renderer code, editor dialogs, radio clients, user directories, model tooling and assets, scripts, tests and documentation. Existing shortcuts need retargeting. The application scene and view lose their historic engine prefix. Gameplay, physical engine terminology and file formats remain unchanged.
