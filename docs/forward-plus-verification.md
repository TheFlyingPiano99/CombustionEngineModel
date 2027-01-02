# Forward+ verification

The renderer migration is active. The game and the [offscreen comparison](../tools/forward_plus/README.md) share the Vulkan light dispatch and the new split storage layout. Application-specific draw passes, route publication and the live device lifecycle still need migration to the [frame API](../src/render/pipeline/README.md).

## Environment

The Linux build used Debian 13, Clang 19, Release with `-O1 -DNDEBUG`, `ENGINE_AVATARS=OFF` and Mesa llvmpipe with LLVM 19.1.7. The procedural engineer was used. Vulkan reported driver 1. This host has no physical GPU. The summary traversal remains opt-in.

## Checks

All 23 CTests passed. CPack produced a Linux workshop TGZ. Its SHA-256 checksum passed and all 20 packaged SPIR-V files matched the built modules byte for byte. All 20 production modules and the 19 summary-enabled shader builds passed SPIR-V validation. The separate route prism vertex shader has no local lighting variant.

- The independent pipeline build passed the frame, resource, pass, admission, scheduling, replay and forbidden-dependency checks. The truncated capture was rejected. The resource test retained the old allocation through its last fence and rejected stale device, origin and generation references.
- The Vulkan mask test matched the CPU reference at 1919 × 1079 for 0, 1, 31, 32, 33, 1,023, 1,024, 1,025, 4,503 and 16,384 lights. The largest mask occupied 667,392 bytes. The engine scene suite exercised 750 cars, distant billboards, the workshop, trucks and paired launch lanterns.
- Synchronization validation caught a missing dependency between the offscreen color pass's final layout transition and readback. The corrected subpass dependency passed the validation rerun. The 1,025-source reference draw matched the analytic RGB and the brute-force shader. All six linear and summary workloads matched bit for bit.
- On the sparse plane, the diagnostic reported 16 coarse and 7.124 fine word tests per pixel on average against 512 linear words. With all 16,384 lights coincident, the same probe reported 16 coarse and 512 fine tests. The probe counts logical tests. It cannot predict execution time.
- The native application ran under Xvfb with xfwm4. The 640 × 480 run exceeded the test timeout. At 320 × 240, the startup fault restarted the predictive solver. Simulated device losses at frames 27 and 40 restored the renderer at 146.0 and 728.4 rpm. The final sample reached 1,950.2 rpm after 3.134 simulation seconds. The window handle, fullscreen flag and visibility survived both rebuilds. The initial window diagnostic reported 320 × 216 during window manager setup and both rebuilds reported 320 × 240. This run does not establish exact initial size parity.
- A separate hidden run set `ENGINE_TEST_REBUILD_FAILURE=1` during the recovery benchmark. The failed retry logged the llvmpipe adapter, driver 1, frame 28, the create-renderer operation and the injected error. The process exited once with status 1 as expected. The debug probe reported one coarse test, zero fine tests and no candidates for the sampled unlit cluster.

## Reproduction

```sh
cmake -S . -B build/lights-release -G Ninja -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_CXX_FLAGS_RELEASE="-O1 -DNDEBUG" -DENGINE_AVATARS=OFF
cmake --build build/lights-release
ctest --test-dir build/lights-release --output-on-failure -j3
cpack -G TGZ --config build/lights-release/CPackConfig.cmake -B build/light-packages
ENGINE_TEST_STARTUP_FAULT=1 ENGINE_TEST_REPEAT_LOSS=1 \
  build/lights-release/PassingThrough --engine-road-recover --visible-benchmark --debug-fps
```

The last command requires a display. For the lighting-only runs use the comparison guide, including `--verify`. Run `spirv-val --target-env vulkan1.0` on each compiled module. The `forward_plus_layout` CTest checks the uniform prefix, storage strides and beam offsets from actual SPIR-V.

## Still unverified

Physical monitor behavior, real driver resets, integrated and discrete GPU timing gates, full-scene image parity and local shadow reuse remain unverified. The current scheduler redraws funded local depth. Full-scene replay and cached depth need implementation before paired hardware qualification.
