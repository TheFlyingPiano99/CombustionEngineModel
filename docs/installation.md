# Installing Combustion Engine Model

Choose a package matching your operating system, CPU architecture and graphics support. Use one edition at a time. Both install the same application and share user files. Check the adjacent SHA-256 file before installing. On Linux run `sha256sum -c FILE.sha256`, on macOS run `shasum -a 256 -c FILE.sha256`, or compare `Get-FileHash FILE` with the checksum in Windows PowerShell.

## Hardware and drivers

| | Workshop | Dashboard |
| --- | --- | --- |
| Display | Fullscreen at the primary display's native resolution | Standalone instrument panel, without the 3D world |
| Graphics | Vulkan 1.0 or later, a swapchain, and one queue supporting graphics, compute and presentation. macOS uses Metal through MoltenVK. | OpenGL 3.3 core or later. No Vulkan loader needed. |
| CPU | 64-bit x86-64 or ARM64, matching the package. AVX is optional. | Same architectures. The automated build uses the scalar solver. |
| Memory planning | Start with 16 GB system RAM and a modern multicore CPU. Prefer a discrete GPU for high resolutions. | Start with 8 GB system RAM. |

These memory figures are recommendations. Actual usage depends on scene complexity, display resolution and shared GPU memory. The terrain streamer targets 4.8 GB of process memory. Windows enforces a 6 GB private commit limit at startup. No specific frame rate or minimum VRAM has been qualified. Leave room for the unpacked program, user files and up to 2 GB of terrain and water cache plus weather snapshots and logs.

On x86-64 the workshop checks CPU and OS AVX support before entering accelerated code. Other CPUs use scalar code. The renderer prefers a suitable discrete GPU, then integrated and other adapters, with software Vulkan last. Software rendering can be very slow. Use the dashboard if your graphics driver lacks Vulkan or the workshop is too demanding. A missing Vulkan loader can prevent the workshop executable from starting at all.

## Install and start

**Steam.** Install and launch from the Steam Library. Steam manages updates and file verification. Keep your GPU driver current. On Linux use the native Steam Linux Runtime 4 launch with X11 or XWayland and a working XDG desktop portal for XML dialogs. To move the cache on Linux, put `ENGINE_CACHE_DIR="/absolute/path/to/cache" %command%` in Steam launch options. Back up your local files yourself. This build does not enable Steam Cloud.

**Windows 10 or 11 x64.** Update the graphics driver from the GPU vendor. It supplies the Vulkan runtime for the workshop. Run the NSIS installer and use the Start menu shortcut, or extract the entire ZIP and run `bin\CombustionEngineModel.exe`. The MSVC build includes its redistributable runtime. Use Installed apps to uninstall the installer version.

**Debian 13 and Ubuntu 24.04.** Choose the build for your distribution. From the download directory run `sudo apt install ./FILE.deb`. Install `zenity` or `kdialog` for the XML file chooser. Launch `CombustionEngineModel` from a graphical session. Remove with `sudo apt remove combustionenginemodel`.

**Fedora.** Use the RPM built on your Fedora release. Run `sudo dnf install ./FILE.rpm` and install `zenity` or `kdialog` for XML open and save. Start `CombustionEngineModel`. Remove with `sudo dnf remove combustionenginemodel`.

**Other Linux systems.** Extract a compatible `.tar.gz` with `tar -xzf FILE.tar.gz` and run `./bin/CombustionEngineModel` inside the extracted folder. Keep `bin` and `share` together. These builds need glibc and libstdc++ compatible with the build distribution, X11 or XWayland, Xrandr, Xcursor, Xinerama, Xi, OpenGL and ALSA. The workshop also needs libcurl, SQLite 3, a Vulkan loader and a graphics driver. Use `ldd bin/CombustionEngineModel` to check for missing libraries. Build on the target distribution if its runtime is older. Delete the extracted folder to uninstall.

**macOS.** Use a build matching your Mac's architecture and OS version. Run the PKG installer, drag the app from the DMG into Applications, or extract the ZIP and move the whole app to Applications. Open Combustion Engine Model from Finder. These developer builds lack Developer ID signing and notarization. Gatekeeper may block them. Use a trusted build or compile locally. Remove the app from Applications to uninstall. The current native engine audio backend is silent on macOS.

Live world data, downloaded book editions and live radio use the network. The stock engine definitions and workshop artwork ship with the application.

## User files and upgrades

Append `CombustionEngineModel` to each base location below, except where included explicitly.

| System | Configuration | Data | Disposable cache |
| --- | --- | --- | --- |
| Windows | `%APPDATA%` | `%LOCALAPPDATA%` | `%LOCALAPPDATA%\CombustionEngineModel\Cache` |
| Linux | `$XDG_CONFIG_HOME` or `~/.config` | `$XDG_DATA_HOME` or `~/.local/share` | `$XDG_CACHE_HOME` or `~/.cache` |
| macOS | `~/Library/Application Support/CombustionEngineModel/Config` | `~/Library/Application Support` | `~/Library/Caches` |

Configuration contains `audio-settings.cfg` and `radio-*.cfg`. Data contains `profiles/*.dyno`, `Bible` (editions and bookmarks), `music` (your own tracks), `avatars` (your VRM files) and the suggested `saves` directory for XML drawings. The file chooser lets you select another location. Back up these files before upgrading. When upgrading an older build, copy settings and data from beside the old executable to the directories above. No automatic migration or removal of user data is performed.

To move the workshop cache, set **ENGINE_CACHE_DIR** to the absolute directory itself before launching. The app creates it as needed. For example, in PowerShell run `$env:ENGINE_CACHE_DIR = 'D:\Simulator cache'` then start the executable in that shell. On Linux or macOS run `export ENGINE_CACHE_DIR="$HOME/Simulator cache"` then start the executable in that terminal. Use a dedicated writable directory. Changing the setting leaves the old files in place. Close the app before deleting the cache. It includes `terrain-v1.sqlite`, weather snapshots and diagnostics such as `last-error.txt`.

The workshop includes its FBX models. To test compatible edits, copy the complete `assets/models` directory from the resource root to a writable location, set `ENGINE_MODEL_DIR` to that copy and restart. Leave the packaged files intact so updates and Steam verification preserve your edits.

Run the executable with `--check-install` to verify the resource files, load all stock engines and print the active directories without opening a window. On macOS use `/Applications/CombustionEngineModel.app/Contents/MacOS/CombustionEngineModel --check-install`. Use `--debug-fps` during gameplay to inspect the selected adapter and frame times.

## Workshop credits

The optional default engineer is pixiv's VRM1_Constraint_Twist_Sample. Seed-san is by VirtualCast, Inc. Both use the [VRM Public License 1.0](https://vrm.dev/licenses/1.0/). AvatarSample_A and AvatarSample_C are pixiv's VRoid Studio samples under [pixiv's sample model conditions](https://vroid.pixiv.help/hc/en-us/articles/4402394424089). Font licenses and field recording credits accompany the assets. Library notices are in `licenses`.
