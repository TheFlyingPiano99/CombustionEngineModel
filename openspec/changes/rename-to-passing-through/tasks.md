# Tasks

## 1. Build and launch

- [x] 1.1 Rename the CMake project, target and all references, use the target name for the executable and verify a clean build produces the executable with its adjacent resources.
- [x] 1.2 Update both CMD launchers and PowerShell tests. Exercise release fallback, the versioned preview and busy-process checks from a path containing spaces.
- [ ] 1.3 Update README, guides, test instructions and shortcut examples. Run the documented build and launch commands as written.

## 2. Game identity

- [x] 2.1 Share the title across GUI defaults, renderer, Vulkan metadata and editor prompts. Test each title update branch and verify controls and error messages survive view changes.
- [x] 2.2 Update both radio clients and verify the product token with a local HTTP test server.
- [x] 2.3 Update the FBX creator field in the writer and bundled models. Check a fresh export and compare all imported geometry, bindings and materials with the originals.

## 3. Storage and upgrades

- [x] 3.1 Update Bible and terrain paths. Test clean profiles with Windows, XDG and HOME fallback roots.
- [x] 3.2 Implement and document the one-time import before first launch. Test offline reading, bookmarks, cached terrain, interrupted copies and repeated imports with occupied destinations.

## 4. Integration

- [x] 4.1 Search tracked text and binary files for compact, spaced and separator variants of the former name. Replace remaining project references, including archived prose, and verify zero matches.
- [ ] 4.2 Run CTest and smoke-test both launchers, confirming the new game title persists through mode switches and graphics recovery.

## Verification notes

- Built the game with Clang 19 and Ninja in a clean Linux build directory containing a space. Verified the executable, adjacent resources and new identity strings. The build used cached dependencies and disabled optimization.
- Checked the Windows launcher paths, fallback order and process patterns against temporary directories. Native CMD and PowerShell execution still needs Windows.
- Verified all four view captions and storage paths in an isolated C++ harness. A local HTTPS server confirmed the Linux radio user agent. Imported all 75 updated FBX models and compared every part and vertex with the originals.
- All four Python migration tests passed. Run them with `python3 -B -m unittest discover -s tests -p test_import_player_data.py`.
- CTest passed 11 of 17 suites. Engine replay, fuel composition, route ground, route release and engine scene reached the 150-second limit. The engine document test was stopped after 11 minutes. The hidden startup check opened a window but could not find a dedicated Vulkan GPU. Live recovery and Windows launch checks remain open.
