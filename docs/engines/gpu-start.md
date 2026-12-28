# T4 startup on the dedicated GPU

The interactive run on 2026-12-27 ended during cranking. Windows logged
two NVIDIA events (153) at 23:41:38 and 23:41:48 local time. At 23:41:49
the application reported `vk::Device::waitForFences: ErrorDeviceLost`.
Windows also recorded a graphics watchdog event (141). These records
identify the failed wait and the watchdog event. They do not identify
the offending draw, driver behavior or a fault in the engine solver.

Windows separately recorded a window hang at 23:51:19 during a launch
that overlapped a hidden test. That launch is excluded from measurements.
The window thread now handles events while a worker builds the graphics
pipelines for the display. The first frame still waits for completion.

## Current behavior

- Both launch and recovery require a discrete Vulkan GPU. If none can
  render and present, the application reports an error. On this laptop
  the dedicated adapter is the NVIDIA GeForce RTX 3050 Ti Laptop GPU.
- Vulkan buffer access checks are enabled where supported. The renderer
  makes one recovery attempt on the same GPU model in a window up to
  1280 × 720. A second loss or a failed rebuild remains fatal. The scene
  and driving clocks survive the rebuild. The new window starts with
  released keys. Press and hold **P** again if the engine is still starting.
- During live truck driving, a device loss appends the adapter, driver,
  frame count, rpm and operation to `truck-render.log` in the same cache
  as `last-error.txt`. On drivers with NVIDIA diagnostic checkpoints the
  file also reports the last GPU markers returned for each stage. These
  markers can help narrow the search to a rendering pass.
- While **P** is held below 450 rpm, interactive driving targets 65% of
  the previous frame for engine and chassis work, bounded to 12–80 ms.
  This is a scheduling choice. Cold cranking still uses 20 µs steps and
  the chassis still exchanges loads every 2 ms. Releasing **P** restores
  the usual budget. Protected tests retain all elapsed demand.

## NVIDIA startup checks

In the [rendered trials](gpu-start.csv) both trucks used the predictive
OM 352. The normal run reached 695.5 rpm at the first sample after 1.8 s
of engine motion, before shifting into first. No validation errors were
reported with Vulkan synchronization validation requested. In the
recovery run both adapter records identified the same NVIDIA GPU and
driver. The renderer restarted at 104.0 rpm and the truck subsequently
started and drove.

| Run | First crank frame (s) | First frame above 500 rpm (s) | Difference (s) | Peak rpm |
| --- | ---: | ---: | ---: | ---: |
| Normal | 4.521 | 10.355 | 5.834 | 2,398.3 |
| Simulated device loss | 3.501 | 21.489 | 17.988 | 1,224.5 |

The previous [live trial](truck-entry.md) took 11.304 s between these
two samples. The input procedure and frame costs differed between
runs. These single observations do not establish a repeatable speedup.
The normal run still skipped 27.146 s of wall demand during driving.

## Reproduce

In a separate source copy, use the [dedicated GPU candidate](gpu-candidate.tsv), a configured x64
Release build and the local world cache. Close other simulator sessions
and finish compiling before running graphics checks.

```powershell
git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-driving.patch
git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-gpu.patch
tests/Test-EngineCandidate.ps1 -Gpu
cmake --build build --config Release --target CombustionEngineModel engine_scene_tests --parallel 3
ctest --test-dir build -C Release -R '^engine_scene$' --output-on-failure
tests/Test-LiveRoad.ps1 -World -Recovery
```

The two live diagnostics are `--engine-road-live` and
`--engine-road-recover`. Recovery injects a Vulkan device loss exception
after crossing 100 rpm. It exercises application recovery without
triggering a driver reset. The tests use hidden windows and set the
local **P** key state through the normal driving input handler. Actual
fullscreen play, OS keyboard delivery and a real GPU reset remain
unverified. These trials allow time skipping and are excluded from
the protected real-time workload matrix.
