# Design

## Context

The release branch already contains native packaging (`3421dd0`), SteamPipe support (`2def56c`) and the FBX integration (`74d73cb`). A Linux build can verify package contents, but cannot demonstrate native installer behavior on Windows or macOS.

## Goals / Non-Goals

Keep one runtime layout per platform across delivery channels and make the packages testable away from the build machine. Keep publication credentials and live branch selection outside the build. Simulator performance qualification and asset authoring remain separate.

## Decisions

- **One install component.** CPack and Steam staging consume the CMake Runtime component. Copying an entire build directory would include intermediate files and stale assets. The resource rules preserve the nested FBX catalogue, and the compiled inventory lets a moved executable detect missing files without a checkout.
- **Executable-relative reads and per-user writes.** Launchers can choose different working directories, and an installation can be read-only. Windows and Linux use `bin` and `share/CombustionEngineModel`. macOS uses the app bundle's `Contents/MacOS` and `Contents/Resources`. Resolve configuration, data and cache through the platform paths in [installation.md](../../../docs/installation.md).
- **Separate editions.** A missing Vulkan loader can prevent startup before the application can choose a renderer. Ship a separate OpenGL dashboard and keep the workshop's AVX acceleration behind CPU and OS checks.
- **Native builds and Steam depots.** Distribution-specific builds limit Linux library mismatches. The Steam Linux job uses Valve's pinned SDK and checks the extracted files in the matching player runtime. Loose per-OS files allow Steam to patch individual assets. Keep inventories and generated scripts outside player content.

## Risks / Trade-offs

- A valid archive can still lack a driver or runtime library. Run installation and launch checks on clean target hosts, including the Linux desktop portal for Steam XML dialogs.
- macOS builds currently use ad hoc signing by default and have silent engine audio. Verify signing and document the audio limitation before public distribution.
- A successful software Vulkan test demonstrates loading. Hardware compatibility and performance need separate measurements.

## Migration Plan

Back up existing saves and settings and copy legacy files from the old installation to the documented user directories. Verify checksums and run `--check-install` before normal use. To roll back, reinstall the previous matching edition or select the previous tested Steam build. Preserve user data and restore the backup if needed.
