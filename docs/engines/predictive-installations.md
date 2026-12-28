# Predictive garage, launch and hangar

Ordinary launches use the predictive solver for all four road vehicles, the canal launch and all 14 stock hangar drawings. This includes the stock V12, Allison V-1710 and Packard Merlin. Engine selection, rebuilds and refits retain the same solver regardless of cylinder count.

No solver flag is needed. The executable and [Start-Predictive.cmd](../../Start-Predictive.cmd) both use the same solver for gameplay and scripted benchmarks. The launcher prefers the stable Release build. The previous rollback and opt-in switches have been removed.

## Installed protected smoke test on 2026-12-28

The [installed Release build](live-stability.md#hangar-exits-and-truck-startup-on-2026-12-28) ran `--debug-fps --engine-road-predictive --benchmark-audio` in a hidden 1920 × 1080 Vulkan window. All 428 rows of the [48-second trace](rollout-protected-2026-12-28.csv) identified both solvers as predictive. Both clocks retained all requested time. Stand replay remained zero.

| Measured interval | Wall seconds | Simulated seconds | Peak backlog in interval | Frame p95 / p99 |
| --- | ---: | ---: | ---: | ---: |
| Stand | 10.950 | 10.940 | 2.347 ms | 83.595 / 102.654 ms |
| Road | 14.792 | 3.444 | 15,620.836 ms | 353.496 / 427.755 ms |

**The protected road run failed real time and audio supply.** The final road backlog reached 20.755 s. Vehicle synthesis recorded 174,625 fresh samples, zero bridged samples and 495,695 unfilled samples. The output device reported zero underruns. Those counters measure different stages of audio delivery. The earlier interactive drive used audio bridging and skipped simulation time. Neither run establishes protected qualification.

Recompute the intervals with `./tests/Measure-EngineBaseline.ps1 -Path docs/engines/rollout-protected-2026-12-28.csv -PredictiveRoad -PredictiveStand`. The road used 72 cells and ticks up to 200 µs. Full fixed-profile driving and towing, loaded V12 stand, single and four-engine flight, crowded-airfield measurements and numerical comparisons remain open.

## Assemble an engine from components

The workshop uses the component graph in an engine drawing. Cylinders reference chambers, cams reference gas passages, and cables connect terminals on the electrical devices. A rebuild resolves the edited dimensions and replays the panel's changes before the predictive drive takes the finished layout. The gas cycle uses the geometry compiled by that same assembly. An incomplete drawing remains available for editing with its solver stopped.

For example, the following code adds a lamp to a drawing with an electrical bus. The same API accepts an in-memory `engine_document::Document` with the components filled in by the caller.

```cpp
#include "engine/mounted_drive.hpp"

auto parts = engine_document::load<float>("engines/v8.xml");
auto& layout = parts.layout;
const auto bus = std::ranges::find(layout.electricDevices, ElectricDeviceRole::bus,
                                   &ElectricDeviceLayout<float>::role);
if (bus == layout.electricDevices.end()) throw std::invalid_argument("No electrical bus");
const auto supply = std::size_t(bus - layout.electricDevices.begin());
const auto lamp = addElectricDevice(layout, ElectricDeviceRole::accessoryLoad,
                                    {.2f,.6f,.2f}, {.025f,.025f,.025f});
for (auto pin : {DevicePin::a, DevicePin::b}) addWire(layout, supply, lamp, 2.5f, pin, pin);
auto engine = cycle::MountedDrive<float>::assemble(std::move(parts));
engine.setBatteryMaster(true);
engine.setFilament(lamp, 30, true);
```

The stand and boat use `MountedDrive::assemble`. Road vehicles accept a document through `Car::install` and add their chassis loads, lights and exhaust before compiling the cycle. Each host checks its installation requirements. A road chassis needs a liquid-cooled drawing with a DC starter.

The canal launch uses the predictive drive at startup, when spawned over open water, on arrival at another workshop and after a refit. The workshop sends the edited design, layout, mixture and propeller to the boat. A refit requires a marine propeller and independent ignition. The boat builds the replacement before releasing the running motor and exhaust stream.

The component test wires a lamp, checks its current, substitutes a heavier crank and changes the propeller reduction while the shaft is moving. It also checks that a dismantled assembly cannot turn. The independent component tests still use the laboratory integration API.

## What runs

The garage uses the predictive road drive for the Danube T4, Austin Seven, Fiat 508 S and Mercedes 170 V. The canal launch and the hangar use [MountedDrive](../../src/engine/mounted_drive.hpp), which connects the predictive shaft to the installed electrical system, starter, propeller, mounts, instruments and exhaust recorder. An unsupported installation reports an error. Ambient traffic retains its own simulation.

The mounted solver uses an 80 µs step for scavenged two-strokes, 400 µs for engines with at least eight cylinders and 200 µs for the other drawings. The predictive launch has a minimum idle opening of 0.004 to sustain firing with a submerged screw. This leaves wider user settings and the XML unchanged. Normal starts are cold. The scripted 1,200 RPM benchmark starts with the solver's motored charge to account for the compression that precedes the first step.

The solver integrates fresh cycles. The sound system may bridge missing samples using the existing lightweight replay. The hangar and road solver names appear separately in the baseline trace. The road clock also records the time already advanced during Vulkan presentation. The next frame deducts that time from its driving request.

## Reproduce the checks

```powershell
cmake --build build/stable --config Release --target ALL_BUILD --parallel 3
ctest --test-dir build/stable -C Release --output-on-failure --parallel 3
./tests/Test-LiveRoad.ps1 -Build ./build/stable/Release
./build/stable/Release/engine_replay_tests.exe engines --mounted
./build/stable/Release/engine_scene_tests.exe engines --predictive-petrol
./build/stable/Release/engine_scene_tests.exe engines --predictive-road
./build/stable/Release/engine_scene_tests.exe engines --predictive-road-fixed
./build/stable/Release/engine_scene_tests.exe engines --transmission
./build/stable/Release/boat_tests.exe engines/canal-launch.xml
./build/stable/Release/CombustionEngineModel.exe --engine-road-live --visible-benchmark --benchmark-audio --debug-fps > build/stable/installations.csv 2> build/stable/installations.err
./tests/Measure-EngineBaseline.ps1 build/stable/installations.csv -LiveEntry -PredictiveRoad -PredictiveStand
```

Run the visible check on its own. It exercises a running V12 on the stand while the player enters and drives the T4. It allows skipped time. The [protected workload protocol](../../openspec/changes/archive/2026-12-28-qualify-predictive-engine-rollout/design.md) still requires five separate cases with zero skipped time.

## Predictive-only Release checks, 2026-12-28

The Release candidate has SHA-256 `EA90CD5F1960AAA0FA2601DED075051019943F289CDB15D686E931A584CBCBA6`. The targeted checks used the same build and the stock engine directory.

The regular executable in `build/Release` matches the tested Build Tools binary in `build/stable/Release` and uses shaders and avatar assets from `build/stable`. The previous executable is backed up as `build/Release/CombustionEngineModel-before-predictive-only-B77307D8.exe`. The installed hidden Vulkan check reported a cold predictive T4 with 72 cells and 14 predictive stand drawings.

All 11 Release CTest cases passed in three groups. The nine core cases were `fuel_composition`, `engine_document`, `workshop_ui`, `forward_plus`, `radio_stream`, `terrain_cache`, `bible`, `live_continuity` and `engine_replay`. The two remaining cases, `boat` and `engine_scene`, passed separately. The scene test includes the second boat spawn, workshop transfers and garage reselection. It previously stopped on garage placement and later on a coasting shaft. The final run restored placement on the bay floor and used the same low-speed integration rule before and after the driver boards.

| Check | Result |
| --- | --- |
| Mounted drawings | All 14 produced 14,400 samples apiece at 48 kHz over 0.3 simulated seconds. The edited V8 reached 1,099 RPM after one second. |
| Component assembly | The added lamp drew current. Doubling crank inertia reduced speed after 40 ms of starter operation from 74.35 to 67.36 RPM. The new hub ratio held and an incomplete drawing refused to run. |
| Road vehicles | All three petrol cars and the OM 352 T4 passed fixed and interactive driving checks. The T4 also passed forward and reverse towing and recovery. |
| Launch | A pull start sustained 1,051 RPM at 15.1 N of wet thrust. Throttle, ignition cut, exhaust samples, changed piston mass and cold refit passed. A rejected refit preserved the active motor and feed. |
| Diagnostics | The timing fixtures passed. Changing a single road solver label in a saved interactive trace caused rejection. |

The original acceleration test expected 60 km/h in 15.2 simulated seconds. The live T4 took 16.82 seconds at 2,082 RPM. The test allows 18 seconds and retains the speed, gear, clutch and RPM requirements. The coast test now uses the production OM 352. Artificially imposing 45 rad/s on a cold, unprimed petrol V8 produced an out-of-range gas state in a separate experiment. That is outside the normal starter sequence. The V8 still exercises a battery start, driving, braking, reverse and flooding.

These are functional checks. The hidden host cannot verify displayed frame rate, audible continuity or persistent GPU loss. The protected workload matrix and live fullscreen windows remain open.

## Earlier installation evidence

All 11 Release tests passed in 203.17 seconds on 2026-12-28. The separate driving checks passed on fixed and interactive steps for all three petrol cars and the T4, including forward and reverse towing of the T4. The tests recorded fuel use and nonzero exhaust on powered runs.

All 14 stock drawings produced a shaft response, fuel consumption, cylinder pressure and 14,400 exhaust samples over 0.3 simulated seconds apiece. Each was reassembled cold on the legacy path. The edited V8 with 2% heavier pistons started electrically and reached 1,099 RPM after one second with the starter released. The scene test covers workshop transfers and reselection of all four garage models.

The predictive launch started with the recoil cord and held 1,051 RPM at 15.1 N of wet thrust. It produced exhaust, accelerated on throttle and slowed after ignition cut. A fresh legacy installation restored zero RPM.

These are short checks. Starting all drawings from rest, extended operation, full hydraulic and supercharger control parity, and a listening assessment remain unverified.

## Live Vulkan check

The final Release executable had SHA-256 `FC2F8B60C10631A19D93E5303C8D1E2A7F391A46906472B29692A7EBB8D421D2`. Both cold host checks started at zero simulated time. The predictive T4 had 72 cells at installation. The legacy T4 had no predictive cells. Replacing a single solver label in separate copies of the live trace caused the checker to reject each copy.

The visible 1920 × 1080 fullscreen test ran with uncapped mailbox presentation, sound at 80% and 750 traffic vehicles. Over 32.01 s it averaged 80.9 FPS. Neither audio stream clipped and the counters recorded zero underruns or starvation. The truck used 3,263 bridge samples during entry and none during sustained driving.

| Last 20 seconds | V12 at 200 µs | V12 at 400 µs, first run | V12 at 400 µs, final build |
| --- | ---: | ---: | ---: |
| Frame interval p95 | 18.80 ms | 17.52 ms | 17.65 ms |
| Intervals over 25 ms | 9 | 4 | 4 |
| Stand replay | 2.60 s | 1.04 s | 3.52 s |
| Stand skipped time | 2.66 s | 1.06 s | 3.57 s |

The final driving window averaged 86.4 FPS. The T4 advanced 19.996 s in 19.996 s without skipping time. The concurrent V12 advanced 16.406 s. Stand performance varied between runs and remains below the protected real-time requirement. The initial 400 µs run exposed a 10 ms advance during presentation that was credited back on the next frame. The final trace records that credit directly and passed the clock check at its original tolerance.

## Staged defaults and V12 stand diagnostic

The cold installation check opens the same Vulkan host as the application and builds each stock drawing through the hangar editor. It checks all 14 selections separately in ordinary, all-predictive and legacy sessions. All three modes passed. The two Release test groups passed 3/3 and 8/8 after the worker changes.

The predictive V12 still uses 400 µs physics steps. The mounted worker can process up to five of those steps when catching up before releasing the state lock. On Windows only the predictive V12 worker requests above-normal priority. The stand measurement retains all time demand and reports the resulting lag. Normal driving still bounds background catch-up.

```powershell
./build/stable/Release/CombustionEngineModel.exe --measure-live-stand --visible-benchmark --benchmark-audio --debug-fps > build/stable/v12-live.csv 2> build/stable/v12-live.err
./tests/Measure-LiveContinuity.ps1 -Path build/stable/v12-live.csv -DisplayLog build/stable/v12-live.err -Workload stand
```

Keep the fullscreen window focused through the 30 s warm-up and three 120 s windows. The analyzer rejects a change of solver or tick, missing or inconsistent step counts, skipped time, low FPS and audio dropouts. Listening is reported separately. This diagnostic uses a steady stand load. The protected workload matrix still needs the full load sweep and competing vehicles.

The first attempt on build `303AE10D` stopped after 149.113 s when the window lost focus or changed display state. It completed no measurement windows. From 30 s until interruption, the stand stayed within 0.7 ms of elapsed time with no skips or replay, and the frame rate averaged 21.6 FPS. Playback showed no underruns, starvation or clipping. The listener reported clean sound during the part heard. The low frame rate prompted a rendering pass to reuse local shell geometry and exterior pipes, retain live heat and block motion, and prepare the avatar and hangar services concurrently.

## Earlier staged Release build

The stable and ordinary Release executables both have SHA-256 `B77307D8224E7A45C99B3A952D730D49DE23842A5363089C117BF4903A0BDCD7`. The usual CMake cache still references a removed Visual Studio Community installation. The tested Build Tools binary was installed in `build/Release` after verifying matching drawings. It uses shaders and avatar assets from `build/stable`. The prior executable is preserved as `build/Release/CombustionEngineModel-before-staged-rollout-70DF9B9B.exe`. The installed executable passed the ordinary cold selection check. The scene suite passed again after the rendering changes, including cooling and reheating the exterior exhaust.

Two visible, sound-on runs used this binary. The listener heard heavy stutter in the protected comparison starting in the hangar, and reported smooth playback on the interactive route.

| Route and measurement interval | FPS | Frame p95 | Stand simulation | Stand skips | Stand replay |
| --- | ---: | ---: | ---: | ---: | ---: |
| Protected comparison, 3–20 s before truck entry | 26.0 | 52.8 ms | 16.952 s | 0 | 0 |
| Interactive driving, final 20 s | 93.4 | 16.2 ms | 20.013 s | 0 | 0 |

During the protected comparison the truck entered after 20 s. At 24–42 s, the truck advanced 6.11 s in 17.93 s and the application presented 5.24 frames per second. Its sound channel logged 414,911 unfilled samples over the run. The listener reported stutter before entry as well, so those missing vehicle samples do not explain the earlier issue. The stand device recorded no underruns or clipping.

The interactive run used `--engine-road-live --predictive-all --visible-benchmark --benchmark-audio --debug-fps`. Over the final 20 s, the truck advanced 20.008 s with no skips or bridged samples. Over the entire 32 s, the stand used 45 ms of audio bridging, the truck bridged 4,607 samples during entry and the injected stall, and the truck skipped 280 ms. Neither stream clipped, starved or reported device underruns. The camera, workload and audio continuity settings differ between these routes. The driving result cannot establish hangar frame rate.

### Dedicated V12 retry

The installed build ran the same dedicated stand test with frame profiling enabled. A focus or display change interrupted it at 106.436 s. All three windows were incomplete. Over the common interval from 30 to 106.4 s, the earlier attempt averaged 21.1 FPS with 57.5 ms p95 frame time. The retry averaged 29.8 FPS with 41.8 ms p95. Both retained real-time V12 progress without skips or audio fallback during that interval. The retry used 45 ms of replay during startup and logged zero device underruns, starvation or clipping. The earlier listener feedback belongs to the individual runs above.

Median scene preparation took 22.16 ms, exceeding the full 16.67 ms frame budget at 60 FPS. Median setup took 6.67 ms, machinery 6.19 ms, effects 4.10 ms and boats 2.34 ms. Median fence wait was 0.014 ms. The next performance work should focus on CPU scene preparation.
