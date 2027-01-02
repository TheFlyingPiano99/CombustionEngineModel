# Offline Vulkan reference

The [per-run measurements](reference.csv) and linked PNGs capture the linear Forward+ renderer before extracting camera and environment data. The application was built on top of `81c1caf` with the offline reference driver. The measured copy used the same Release executable and assets as the local summary build, with every shader that includes `lighting.glsl` rebuilt without `FORWARD_PLUS_SUMMARY`. The two builds had different scene fragment shader hashes.

## Reproduction

From the repository root, use a Windows Release build with the Vulkan SDK, the game dependencies, and Python 3. Use a fresh build directory so an existing shader cache cannot select the other traversal.

```powershell
cmake -S . -B build/reference -DENGINE_FORWARD_PLUS_SUMMARY=OFF -DBUILD_TESTING=ON
cmake --build build/reference --config Release --target PassingThrough scene_tests forward_plus_tests
ctest --test-dir build/reference -C Release -R '^(scene|forward_plus)$' -V
python tools/forward_plus/reference.py build/reference/Release/PassingThrough.exe build/reference/baseline --timings
python tools/forward_plus/reference.py build/reference/Release/PassingThrough.exe build/reference/check --compare tools/forward_plus/results/reference
```

The timing command compares runs two and three to the first on the same machine. The last command does two short runs against the saved PNGs. For another device or driver, capture a local baseline first and use its `run-1` directory for comparisons. Use `--scene dock` to isolate one fixture.

Each scene starts in a separate hidden Vulkan window at 1920 × 1080 with FIFO presentation. The packaged catalogue supplies 9,096 stars. Clock, weather, camera and traffic inputs stay fixed on 20 March 2026 with seed 24301. The game skips live streams. The workshop uses the default camera at noon. Night traffic uses 64 frozen poses at 22:00 across the mesh and card ranges. The dock uses two lantern-equipped launches at 19:00 with 5 m/s wind. The globe uses the overview camera at noon. All three captures of each scene matched byte for byte. The runner permits a maximum absolute difference of one code value per RGBA channel.

## Results

Windows Release on an NVIDIA GeForce RTX 3050 Ti Laptop GPU, Vulkan driver value 2588573696. After initial texture preparation each run discarded 120 warm-up frames, measured 600 frames, then captured one additional frame. Each pair below gives the median of the three run medians and the median of the three run p95 values, in milliseconds.

| Scene | CPU scene build | CPU draw including waits | GPU cull | GPU shadow | GPU scene | GPU total |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| [Workshop](workshop.png) | 6.646 / 7.580 | 9.219 / 11.031 | 0.024 / 0.025 | 0.613 / 0.624 | 2.256 / 2.276 | 3.549 / 3.600 |
| [Night drive](night-drive.png) | 0.744 / 0.894 | 8.293 / 8.630 | 0.036 / 0.039 | 0.011 / 0.011 | 2.502 / 2.528 | 3.548 / 3.577 |
| [Dock](dock.png) | 4.212 / 4.740 | 8.301 / 8.699 | 0.027 / 0.030 | 0.987 / 1.004 | 1.378 / 1.412 | 4.845 / 4.976 |
| [Globe](globe.png) | 0.997 / 1.294 | 8.296 / 8.580 | 0.002 / 0.003 | 0.013 / 0.025 | 0.027 / 0.183 | 0.843 / 1.720 |

GPU scene combines far, near and scenery intervals. GPU total includes post-processing. CPU scene covers the existing scene build interval. CPU and GPU work overlap. Memory is the highest sampled device-local heap usage reported by the Vulkan memory budget extension over all runs. Mask bytes exclude cloud storage.

| Scene | Local lights | Mask bytes | Vehicle shadow faces | Peak local bytes |
| --- | ---: | ---: | ---: | ---: |
| Workshop | 2 | 41,712 | 0 | 1,025,048,576 |
| Night drive | 300 | 41,712 | 0 | 1,076,494,336 |
| Dock | 2 | 41,712 | 12 | 1,076,494,336 |
| Globe | 0 | 0 | 0 | 1,025,048,576 |

## Scope and skips

Both the AMD Radeon 660M and NVIDIA RTX 3050 Ti passed the 4,503-light CPU versus GPU mask comparison with 316 slabs and 208,560 bytes. The 16,384-light case used 667,392 bytes. The scene test collected 4,500 unshadowed sources from 750 cars with head, tail and brake lights enabled. The measured simulation tick plus transforms took 2.473 ms in that test.

No fixture, timestamp, memory reading or targeted test was skipped. In this original baseline the integrated GPU ran mask verification only. These fixed-camera timings omit validation layers, paired shadow reuse, detailed counter runs and moving outdoor workloads. See the [subsequent hardware comparison](../../../../docs/forward-plus-comparison.md) for paired measurements.
