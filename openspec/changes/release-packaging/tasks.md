# Tasks

## 1. Runtime and assets

- [x] 1.1 Stage the Runtime component for both editions and verify relocation from an unrelated working directory with `release_install`.
- [x] 1.2 Include the FBX catalogue and ufbx notice in the workshop. Compare all 75 shipped meshes against the source, run `fbx_models` and verify that the dashboard omits workshop assets.
- [x] 1.3 Add `--check-install` and verify that a missing drawing or corrupt installed hangar fails with the affected path.
- [x] 1.4 Separate user data, settings and cache paths. Check the reported paths with an isolated home and a custom `ENGINE_CACHE_DIR`.
- [x] 1.5 Save a drawing and profile, change a setting, upgrade the installation and confirm that all three survive after clearing the disposable cache.

## 2. Native packages and compatibility

- [x] 2.1 Configure per-platform CPack formats, installer detection and SHA-256 files. Verify archive, DEB and RPM generation on the Debian build host.
- [x] 2.2 Provide the Vulkan workshop and scalar OpenGL dashboard. Document hardware, native build and installation steps in `docs/releases.md` and `docs/installation.md`.
- [x] 2.3 Launch the extracted Linux workshop with software Vulkan and verify the truck and 14 engine checks using `--check-road-host`.
- [ ] 2.4 Verify both Windows x64 ZIP and NSIS releases on a clean Windows host, including launch, resource lookup and uninstall.
- [ ] 2.5 Verify both macOS editions from ZIP, DMG and PKG on Apple Silicon. Check bundle signatures, library resolution and launch.
- [x] 2.6 Install the current FBX-enabled release and dashboard from native DEBs on Debian 13 and Ubuntu 24.04. Confirm launch, checksums and removal.
- [x] 2.7 Build and install both RPMs on Fedora 43 and verify library dependencies, launch and removal.
- [ ] 2.8 Exercise the scalar path without AVX, the dashboard without Vulkan and the workshop on integrated and discrete GPUs. Record the selected paths and startup results.

## 3. Steam distribution

- [x] 3.1 Stage one depot per OS and edition. Test inventory verification, invalid IDs, mixed editions and preview defaults with `steam_scripts`. Document preparation in `docs/steam.md`.
- [x] 3.2 Verify locally built Linux depot archives and checksums for both editions. Confirm that SteamPipe scripts and inventories stay outside the installed files.
- [x] 3.3 Run the pinned Steam Runtime 4 SDK build for both editions and check the extracted depots read-only in the matching player runtime.
- [ ] 3.4 Assemble matching Windows, macOS and Linux artifacts for each edition. Verify each combined kit and inspect a SteamCMD preview with assigned IDs for correct file mappings.
- [ ] 3.5 Test launch and XML open/save from a private Steam installation on each target, including Linux desktop portal dialogs. Verify that Steam file repair preserves user data.

## Verification notes for 0.1.0

- Linux verification used x86-64 Release builds with `-O1 -DNDEBUG`. The checks below cover startup and installed files. Performance and frame rates remain unqualified.
- **1.5** Both editions restored a modified stock V8 drawing, a 15-point profile and the master volume after replacing the install tree and deleting the custom cache. A second run started with the previous packaged files. Both runs used the current save code, so these checks do not establish compatibility with every older file format.
- **2.6 and 2.7** Both editions passed checksum, native package installation, shared library resolution, `--check-install` from `/tmp` and removal in disposable Debian 13, Ubuntu 24.04 and Fedora 43 containers. All six native tarballs and both Steam archives passed checksum verification. Every workshop archive matched all 75 source FBX files byte for byte. The dashboard archives omitted assets and shaders.
- **2.8 (partial)** The gas transport comparison selected AVX on the host and scalar execution under QEMU with a Nehalem CPU. Both packaged executables passed `--check-install` under emulation. The dashboard opened a visible X11 window under Xvfb with software OpenGL and exited cleanly with an unusable Vulkan loader. The workshop failed to load under the same conditions. Integrated and discrete GPU runs remain outstanding.
- **3.3** Both Steam Runtime 4 SDK builds passed installation, upgrade and Steam script tests. The workshop also passed the FBX tests. The extracted archives passed SHA-256 and inventory checks (146 workshop files and 22 dashboard files). Both passed `--check-install` offline as an unprivileged user in the read-only Valve Platform image, version `4.0.20261110.268882`.
