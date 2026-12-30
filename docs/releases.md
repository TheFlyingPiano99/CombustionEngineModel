# Building release packages

Run **Release packages** in GitHub Actions with a numeric version such as `0.1.0`. It builds the workshop and a scalar OpenGL dashboard on Windows x64, macOS Apple Silicon, Debian 13, Ubuntu 24.04 and Fedora 43. The jobs upload their packages and SHA-256 files as workflow artifacts. They do not publish a release or sign it with a publisher certificate.

For [Steam publication](steam.md), use the separate `steam-*` artifacts from the same workflow. These contain loose runtime files and offline SteamPipe tools. Steam handles installation and updates.

## Native builds

Use a fresh build directory per platform, architecture and edition. Use CMake 3.28 or newer for packaging, a C++23 toolchain with `std::format`, `std::jthread` and `std::ios::noreplace`, and GitHub access for the pinned dependencies. Use current graphics drivers for interactive testing. The [workflow](../.github/workflows/packages.yml) gives the build package names for each runner.

| Host | Build prerequisites | Outputs under `build/release/packages` |
| --- | --- | --- |
| Windows x64 | Visual Studio 2022 Desktop development with C++, recent Windows SDK, LunarG Vulkan SDK, NSIS on PATH or in Program Files | ZIP and NSIS setup EXE |
| Debian / Ubuntu | GCC 13+, X11, OpenGL, ALSA, Vulkan, glslc, curl and SQLite development packages, dpkg-dev | tar.gz and DEB |
| Fedora | Same libraries, GCC and rpm-build | tar.gz and RPM |
| macOS | Xcode command line tools, Homebrew GCC 15, vulkan-headers, vulkan-loader, molten-vk and shaderc | ZIP containing the app, drag-to-Applications DMG and productbuild PKG |

Use the host's compiler defaults for the target architecture. Avoid `-march=native`, global AVX flags and build-host-specific optimizations. On macOS set `export CXX="$(brew --prefix gcc@15)/bin/g++-15"` before configuring. Compile natively on each Mac architecture with matching Homebrew libraries. On Windows add `-G "Visual Studio 17 2022" -A x64` to the configure command.

```sh
cmake -S . -B build/release -DCMAKE_BUILD_TYPE=Release -DENGINE_VERSION=0.1.0 -DENGINE_BUNDLED_RAYLIB=ON
cmake --build build/release --config Release --target CombustionEngineModel --parallel 2
ctest --test-dir build/release -C Release -R "^release_install$" --no-tests=error --output-on-failure
cpack --config build/release/CPackConfig.cmake -C Release
```

For the dashboard, change the build directory throughout and add `-DENGINE_VULKAN_VIEW=OFF -DENGINE_AVX=OFF` when configuring. It omits workshop assets and the Vulkan, curl and SQLite requirements. To omit the optional sample avatars in a workshop build use `-DENGINE_AVATARS=OFF`. Missing downloads use the procedural engineer. A mismatched digest stops configuration.

Installer generators are enabled when their tools are detected at configure time. Reconfigure after installing tools. To generate only one format, append e.g. `-G DEB` to the CPack command. Produce Linux packages on the intended base distribution. Package format alone cannot ensure binary compatibility across C libraries or compiler runtimes. Native packages install under `/usr`. Archives can be extracted anywhere. See [installation and hardware](installation.md) for user requirements.

## Contents and acceptance checks

Only the CMake `Runtime` component ships. Inspect a staging tree with `cmake --install build/release --config Release --component Runtime --prefix build/stage`. The app looks up resources from the physical executable, independent of the working directory. Windows and Linux use `bin` and `share/CombustionEngineModel`. macOS uses the app's `Contents/MacOS` and `Contents/Resources`, with non-system libraries copied into the bundle before ad hoc signing.

- The resource root contains stock `engines/*.xml`, their `engines/inputs/*.xml` companions, installation instructions and license notices. The workshop adds compiled `shaders/*.spv`, required fonts, sky data, audio and verified VRMs.
- The workshop packages the [tagged FBX catalogue](fbx-models.md) under `assets/models/`, including nested vegetation variants, and the ufbx license. Keep authoring files and personal content elsewhere. The [resource rules](../cmake/Resources.cmake) list allowed formats and license names. The dashboard omits the catalogue and reader. The optional exporter and test fixtures stay out of both packages.
- Run `--check-install` to decode the installed FBX files and avatars. For the stock binding checks, build the `fbx_model_tests` target and run `ctest --test-dir build/release -C Release -R "^fbx_models$" --output-on-failure`. Set `ENGINE_MODEL_DIR` to the installed model directory to test a specific package.
- The installation test relocates the staged tree, uses an unrelated working directory and isolated user paths, checks the manifest and parses the stock engines. It also checks that a missing drawing fails. Run the broader test suite after building all targets.
- Before distribution, verify the checksums, test install and uninstall in a clean user account, open the UI on the intended GPU, save and reload an XML drawing, and confirm the cache override and settings survive an update. Check licenses for any added content. Use appropriate signing and notarization for public distribution. A package smoke test does not qualify simulator performance.
