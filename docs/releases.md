# Building release packages

Run **Release packages** in GitHub Actions with a numeric version such as `0.1.0`. It builds the Vulkan workshop on Windows x64, macOS Apple Silicon, Debian 13, Ubuntu 24.04 and Fedora 43. The jobs upload their packages and SHA-256 files as workflow artifacts. Publishing a release is a separate step.

Windows packages are unsigned by default. After enrollment, select **Request SignPath Foundation signatures** on the default branch and approve both requests. See the [Code signing policy](code-signing.md) for setup, renaming and verification. Only distribute the final `windows-workshop` files after the installer tests pass. The `unsigned-*` artifacts are temporary signing inputs.

For [Steam publication](steam.md), use the separate `steam-*` artifacts from the same workflow. These contain loose runtime files and offline SteamPipe tools. Steam handles installation and updates.

## Native builds

CMake generates the `SimulatorSandbox` project. Build its `PassingThrough` target. Package scripts use that target for executable names and the shared resource directory. Windows product metadata and the macOS bundle display **Passing Through**.

Use a fresh build directory per platform and architecture. Use CMake 3.28 or newer for packaging, a C++23 toolchain with `std::format`, `std::jthread` and `std::ios::noreplace`, and GitHub access for the pinned dependencies. Use current graphics drivers for interactive testing. The [workflow](../.github/workflows/packages.yml) gives the build package names for each runner.

| Host | Build prerequisites | Outputs under `build/release/packages` |
| --- | --- | --- |
| Windows x64 | Visual Studio 2022 Desktop development with C++, recent Windows SDK, LunarG Vulkan SDK, NSIS on PATH or in Program Files | ZIP and NSIS setup EXE |
| Debian / Ubuntu | GCC 13+, X11, ALSA, Vulkan, glslc, curl and SQLite development packages, dpkg-dev | tar.gz and DEB |
| Fedora | Same libraries, GCC, libatomic and rpm-build | tar.gz and RPM |
| macOS | Xcode command line tools, Homebrew GCC 15, vulkan-headers, vulkan-loader, molten-vk and shaderc | ZIP containing the app, drag-to-Applications DMG and productbuild PKG |

On Linux, libstdc++ automatically selects oneTBB for parallel algorithms when its headers are visible. In that case the matching development library must be installed. Steam Runtime 4 provides both the build and runtime dependencies.

Use the host's compiler defaults for the target architecture. Avoid `-march=native`, global AVX flags and build-host-specific optimizations. On macOS set `export CXX="$(brew --prefix gcc@15)/bin/g++-15"` before configuring. Compile natively on each Mac architecture with matching Homebrew libraries. On Windows add `-G "Visual Studio 17 2022" -A x64` to the configure command.

```sh
cmake -S . -B build/release -DCMAKE_BUILD_TYPE=Release -DENGINE_VERSION=0.1.0
cmake --build build/release --config Release --target PassingThrough release_data_tests --parallel 2
ctest --test-dir build/release -C Release -R "^(release_install|release_upgrade)$" --no-tests=error --output-on-failure
cpack --config build/release/CPackConfig.cmake -C Release
```

To omit the optional sample avatars in a workshop build use `-DENGINE_AVATARS=OFF`. Missing downloads use the procedural engineer. A mismatched digest stops configuration.

Installer generators are enabled when their tools are detected at configure time. Reconfigure after installing tools. To generate only one format, append e.g. `-G DEB` to the CPack command. Produce Linux packages on the intended base distribution. Package format alone cannot ensure binary compatibility across C libraries or compiler runtimes. Native packages install under `/usr`. Archives can be extracted anywhere. See [installation and hardware](installation.md) for user requirements.

## Contents and acceptance checks

Only the CMake `Runtime` component ships. Inspect a staging tree with `cmake --install build/release --config Release --component Runtime --prefix build/stage`. The app looks up resources from the physical executable, independent of the working directory. Windows and Linux use `bin` and `share/PassingThrough`. macOS uses the app's `Contents/MacOS` and `Contents/Resources`, with non-system libraries copied into the bundle before ad hoc signing.

- The resource root contains stock `engines/*.xml`, their `engines/inputs/*.xml` companions, RmlUi documents and stylesheets under `ui/`, installation instructions and license notices. It also contains station and F8 controls, compiled `shaders/*.spv` including the route prism shader, required fonts, sky data, audio and verified VRMs.
- The workshop packages the [tagged FBX catalogue](fbx-models.md) under `assets/models/`, including nested vegetation variants, and the ufbx license. Keep authoring files and personal content elsewhere. The [resource rules](../cmake/Resources.cmake) list allowed formats and license names. The optional exporter and test fixtures stay out of release packages.
- Run `--check-install` to decode the installed FBX files and avatars. For the stock binding checks, build the `fbx_model_tests` target and run `ctest --test-dir build/release -C Release -R "^fbx_models$" --output-on-failure`. Set `ENGINE_MODEL_DIR` to the installed model directory to test a specific package.
- The installation test relocates the staged tree and uses an unrelated working directory and isolated user paths. It checks the manifest, loads the RmlUi documents and parses the stock engines. It also verifies diagnostics for missing drawings and UI files, including the F8 panel and route prism shader in the workshop.
- The upgrade test saves an edited V8, a dynamometer profile and a changed volume setting in temporary user directories. It replaces the installation, deletes the disposable cache and reopens those files with the application's readers. Run it against a previous unpacked release with the command below. Supply its installation root containing `bin` and `share` or the macOS app bundle's parent directory.
- Before distribution, verify the checksums, test install and uninstall in a clean user account, open the UI on the intended GPU, save and reload an XML drawing, and confirm the cache override and settings survive an update. Check licenses for any added content. Use appropriate signing and notarization for public distribution. A package smoke test does not qualify simulator performance.

## Testing an upgrade

Run from the configured build directory after building the application and `release_data_tests`. This example uses a single-configuration Linux build.

```sh
cd build/release
cmake -Dconfig=Release "-Dprogram=bin/PassingThrough" \
  -Ddata=share/PassingThrough -Dhelper="$PWD/release_data_tests" \
  -Dprevious=/path/to/unpacked-release -P ../../tests/upgrade.cmake
```

The test uses the current serializers to create the player files from the earlier stock drawing. For older file formats, also test files saved by that earlier version.

## Verifying installer artifacts

The workflow's `verify-installers` job uses fresh runners and disposable containers. It downloads the packaged artifacts, checks their SHA-256 files and launches the installed application with `--check-install`. Windows checks the ZIP, NSIS installation and removal. Apple Silicon checks code signatures and launches the ZIP, mounted DMG and installed PKG copies. Linux resolves dependencies with the target package manager, checks shared libraries and verifies removal of the executable and resources.

To reproduce the Debian check, place just the DEBs and matching checksum files in `dist/` under the repository root and run

```sh
docker run --rm --mount "type=bind,src=$PWD/dist,dst=/packages,readonly" \
  --mount "type=bind,src=$PWD/tests/linux_install.sh,dst=/verify.sh,readonly" \
  debian:13 bash -ec 'bash /verify.sh /packages/*.deb'
```

Use `ubuntu:24.04` for Ubuntu packages. For Fedora use `fedora:43` and `*.rpm`. These checks exercise startup and asset loading. Verify graphics and interactive dialogs separately on target hardware.
