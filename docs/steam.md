# Publishing Combustion Engine Model on Steam

Steam installs and patches loose files. Use the **steam-combined-workshop** or **steam-combined-dashboard** artifact from the **Release packages** workflow. Each contains a three-platform archive and a SHA-256 file. Desktop installers and CPack archives stay separate. No Steam account, AppID, Steamworks library or credentials are needed to build these kits.

## Prepare a build

1. Choose one version and edition from one workflow run. Use **workshop** for the Vulkan simulator. **dashboard** is a smaller OpenGL alternative with the same install paths. Use a separate beta branch or app for it. Never mount both editions together.
2. Unzip the combined workflow download. To ship a subset of platforms, use only the individual `steam-<os>-<edition>` downloads for those platforms instead. Put their `.tar.gz` and `.sha256` files in a new empty directory. Use Linux or macOS with Python 3.9+ for assembly to preserve permissions and case.
3. Verify and extract the archives together. Each adds its OS directory to the same kit. Use `shasum -a 256 -c` on macOS in place of `sha256sum -c`.

```sh
set -e
sha256sum -c *.sha256
for archive in *.tar.gz; do tar -xzf "$archive"; done
cd *-SteamPipe
python3 steampipe.py
```

The check compares each depot to its file inventory, checks launch permissions and rejects changes, mixed releases and duplicate paths differing only in case. Only files under `content/<os>/` go to players. All paths inside that folder map directly to the install root. Keep the helper, templates, manifests, scripts, checksums and SteamPipe output outside the depots. Always re-stage after changing a binary or asset.

## Configure Steamworks

Create one depot per OS for the AppID, set its platform filter and grant it to the developer and appropriate store packages. In **Installation → General Installation** set an install folder and matching OS-specific launch options. Leave arguments and working directory empty. Enter paths relative to the install root without a leading slash or dot.

| Depot folder | Workflow target | Executable |
| --- | --- | --- |
| `content/windows` | Windows x64 | `bin/CombustionEngineModel.exe` |
| `content/linux` | Linux x86-64 | `bin/CombustionEngineModel` |
| `content/macos` | macOS Apple Silicon | `CombustionEngineModel.app` |

After adding the Linux launch, select **Steam Linux Runtime 4** under **Installation → Linux Runtime**. Verify availability for your app before enabling Linux. Use the corresponding SDK if targeting another runtime. The Steam Linux build uses SDL3's file dialog support and needs a desktop portal. The Windows build includes the MSVC runtime. The workshop requires current Vulkan drivers. macOS uses bundled libraries and currently has silent engine audio. Advertise only tested architectures and features. Use the included `installation.md` in the resource directory for hardware and user storage details.

## Preview and upload

Use the assigned numeric IDs from Steamworks. Set the shell variables below locally and omit switches for absent platforms. The helper requires one distinct depot ID per staged OS. With no flags it only verifies files.

```sh
python3 steampipe.py --app-id "$APP_ID" --windows "$WINDOWS_DEPOT" \
    --linux "$LINUX_DEPOT" --macos "$MACOS_DEPOT"
steamcmd +login "$BUILD_ACCOUNT" +run_app_build "$PWD/preview/app_build.vdf" +quit
```

Use the Steamworks SDK ContentBuilder version of SteamCMD and a build account with the required app permissions. Authenticate interactively with Steam Guard. Keep passwords, tokens and sentry files outside the project. The default script sets `Preview 1`. Review the logs and file lists in `output/` for correct OS mappings, licenses, executables and resources. No installer, `steam_appid.txt`, cache, save, settings or developer scripts should appear.

When ready, repeat the Python command with `--with-upload` to generate `upload/app_build.vdf`. **Running SteamCMD with that script uploads the build.** No script sets a live branch. Assign the uploaded build to a private test branch in Steamworks, check the installed files and launch through the Steam client on each supported system. Test the overlay, graphics, audio, XML open/save, settings, cache override, offline launch, updates and Steam file verification. Confirm personal data survives. Complete store and build review before public release.

This pipeline implements SteamPipe distribution only. It adds no DRM, achievements, Steam Cloud sync or Steam Deck certification. User data is per OS account. If enabling Auto-Cloud later, scope it to intended saves and test account switching. Exclude caches, logs, machine-specific settings and user media.

## Build from source

Use Python 3.9+ at CMake configure time and the prerequisites in `docs/releases.md`. Build from a clean checkout. For Windows and macOS, configure the native Release build with `-DENGINE_BUNDLED_RAYLIB=ON`, then run

```sh
cmake --build build/release --config Release --target steam_depot release_data_tests --parallel 2
ctest --test-dir build/release -C Release -R '^(steam_scripts|release_install|release_upgrade)$' --output-on-failure
```

The target installs only the Runtime component in a temporary directory, runs `--check-install` and writes the kit under `build/release/steam/`. On an x86-64 Linux host with Docker, Bash, curl, tar, sha256sum and Python 3, run `tools/steam/linux.sh 0.1.0 workshop` or replace `workshop` with `dashboard`. This downloads checksum-pinned Valve SDK and Platform images, builds with `-DENGINE_STEAM_LINUX=ON` and tests the extracted depot read-only without network access. Outputs go under `build/steam-linux-<edition>/steam/`. The SDK build needs network access to fetch source dependencies.

Before distribution, verify rights and credits for all bundled assets, including optional avatars and models. For a signed build set `ENGINE_STEAM_SIGNER` to the absolute path of a trusted local executable. It receives the staged Windows EXE or macOS app path as its only argument and must finish in place or return a failure. Use it for Authenticode or for Developer ID signing of nested code and the app, notarization and stapling before hashing. Verify the final signature and overlay compatibility on the target OS. By default Windows is unsigned and macOS uses an ad hoc signature for testing.

See Valve's [SteamPipe guide](https://partner.steamgames.com/doc/sdk/uploading), [Linux guidance](https://partner.steamgames.com/doc/store/application/platforms/linux) and [release process](https://partner.steamgames.com/doc/store/releasing).
