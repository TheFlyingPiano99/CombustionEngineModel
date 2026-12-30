# Proposal

## Why

Players need a simulator that can move from a build machine to a clean desktop or Steam library with its stock models intact. This change records the packaging already implemented on the release branch and tracks the remaining platform checks before distribution.

## What Changes

- Generate separate Vulkan workshop and OpenGL dashboard releases with checksums, portable archives and native installers where available.
- Locate required assets relative to the application, validate the deployed catalogue and exclude authoring files, tests and personal data.
- Keep saves and settings in per-user directories. Allow the player to relocate disposable cache files.
- Document CPU and graphics requirements, installation, upgrades and known limitations.
- Prepare verified SteamPipe depots and preview scripts without publishing from the packaging workflow.

## Capabilities

### New Capabilities

- `release-packaging` covers the contents, installation, portability and verification of native packages and Steam depots.

### Modified Capabilities

None. The existing simulation model, engine runtime and presentation requirements continue to apply.

## Impact

This change covers CMake installation and CPack, runtime paths and hardware selection, the release workflow, Steam tools, tests and user guides. Existing users may need to copy data from older installations. Store submission, Steam Cloud and new model formats are outside this change.
