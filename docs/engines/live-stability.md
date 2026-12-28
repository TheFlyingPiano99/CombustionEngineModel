# Live simulation and recovery

See the [V12 timing and player engine checks](live-v12-budget.md) for the adaptive worker and the [scene and vehicle sound trials](live-scene-audio.md) for the later fullscreen measurements.

## Hangar exits and truck startup on 2026-12-28

The installed Release executable had SHA-256 `C13DA5580A72D49239FBC6E03F3D0A6FE9FB56597F5ABFF23171A0D02EF4AC11`. It loads shaders separately. The tested `engine_scene.frag.spv` had SHA-256 `66728D1296DD028FE98E54C39C0535974326EF465620622972C812E76268D1CF`. The process reported a 6,000,000,000-byte private memory limit. The installation checks found the predictive T4 and all 14 predictive stand drawings.

The [hangar route](../../tests/Test-HangarExit.ps1) flies through both doors with the truck stopped. It holds the initial terrain through the first turn and repeats the route with streamed terrain. Use `-Visible` for native fullscreen or `-Validate` for Vulkan synchronization validation. The 48-second timer starts after the first frame. The first turn must show terrain revision 1 and zero traffic. Loading the detailed terrain earlier hid the failure in two preliminary runs.

| Renderer tested | Surface | Last recorded time | Outcome |
| --- | --- | ---: | --- |
| Original | Hidden | 5.526 s | Device lost |
| Separate water and ground draws | Hidden | 5.531 s | Device lost with no water or native terrain indices |
| Counted light mask loops | Hidden | 5.861 s | Device lost |
| Separate terrain pipeline alone | Fullscreen | 10.063 s | Device lost on return |
| Separate pipeline, bounded light indexing and empty map checks | Hidden | 48.026 s | 920 frames |
| Same shaders | Fullscreen | 48.009 s | 1,218 frames |
| Same shaders with validation | Hidden | 48.024 s | 757 frames, no validation errors |
| Installed release | Hidden | 48.025 s | 865 frames |

The RTX 3050 Ti reported 0.97–1.06 GB in use against a 3.53 GB budget at the failed turns. Checkpoints put the failure around the near geometry and terrain draws. The observations do not establish memory exhaustion or identify a single faulty instruction. All four final runs finished without device loss, reported audio underruns or clipped PCM samples. The fullscreen run at 1920 × 1080 averaged about 25 FPS. Adaptive scenery remained enabled. These runs do not establish fixed full-detail stability, audible continuity or the 60 FPS target.

The installed hidden `--engine-road-live --benchmark-audio --debug-fps` run presented 1,631 frames over 32.008 s. The predictive truck reached 2,944 RPM at the final sample. Vehicle synthesis recorded 680,209 fresh samples, 6,911 bridged samples and zero unfilled samples. The road solver skipped 0.471242 s. This interactive drive cannot qualify as a protected run.

### Full-detail retest

The follow-up Release benchmark `4DF7A37C42F74F3BA59281D427F1405ABABFE4E1E0E7A027799414092B308788` added a test-only switch to hold the configured scenery ranges at 100%. Run `./tests/Test-HangarExit.ps1 -Build ./build/stable/Release -Validate -FullDetail` to repeat it. Hidden Vulkan synchronization validation at 1920 × 1080 completed both laps in 48.001 s over 644 frames. All eleven detail samples read 1.0000. The first turn used startup terrain without traffic. The second used streamed terrain. GPU memory peaked at 1,092,149,248 bytes. The run logged no validation errors, device loss, underruns or clipped samples. This closes the full-detail reproduction check. Visible sustained performance and listening tests remain separate.

## Recovery controls

If a controlled truck step throws, the renderer waits for the vehicle worker and offers **Retry** or **Cancel**. Retry installs the same drawing and solver cold at the spawn point. It releases tow connections and resets vehicle state. Cancel exits. The failed interval is never retried on a partially advanced engine. A cold restart discards the failed state. This does not provide transactional rollback for a coupled fleet.

On graphics device loss the renderer keeps the GLFW window, monitor and scene. It reconstructs GPU resources on the selected adapter and restores the chase view. A third loss within 30 seconds or an unsuccessful automatic rebuild prompts for retry or exit. A hidden benchmark fails instead of opening a dialog. Check `%LOCALAPPDATA%\CombustionEngineModel\Cache\truck-render.log` for the session, frame, simulation time, engine speed and available GPU checkpoints. Hidden tests write to standard error. The last completed GPU checkpoint cannot identify the cause of a device loss by itself.

## Timing and sound

The renderer records a frame before handing off the vehicle state to a single worker during queue submission and presentation. One sampled input is in flight. Held controls can advance in 10 ms increments for up to 100 ms during a blocked presentation. Edge-triggered controls are consumed once. Additional progress is credited against the next frame. The main thread joins the work before inspecting live scene data. This bounds concurrent access but still leaves simulation dependent on CPU scene construction and fence waits.

The default scenery target is 60 FPS. At that setting the controller checks a two-second window every second, with a neutral band from 59 to 62 FPS. It changes the mesh transition scale by at most five percentage points downward and 2.5 upward per adjustment. The user can set a lower floor. Protected engine workloads retain their own integration policy.

WinMM primes six of eight blocks. With the default 100 ms buffer this is about 75 ms queued, capped at about 100 ms plus device latency. Only submitted blocks count towards the reserve. The stand mixer checks for fresh samples every millisecond while empty. Below 75% of the primed target it can supply 5 ms of recent exhaust at a time until fresh samples return. Both banks stay aligned. A three-millisecond ramp smooths pressure at replay boundaries, and a five-millisecond transition corrects output stream boundaries. Replay never changes recorder pressure or simulated time. Protected runs disable replay. Monitor the minimum queue, producer starvation, vehicle mixer statistics and device underruns separately. Listening checks should include camera changes, cranking, pausing, a rate switch and device recovery.

## Baseline and comparison protocol

The pre-change Windows Release executable had SHA-256 `70DF9B9BE8CC0C6653945AE736B416343D45625566D43AB8A8849E4D4BBAA9C5`. The host was a Ryzen 5 6600H with an RTX 3050 Ti Laptop GPU, Vulkan driver value 2588573696, Balanced power profile and a 1920 by 1080 display. Use the same stock workshop location and drawings, traffic, airflow and terrain settings for comparison. The normal terrain service and disk cache were active on online runs. The tile set was not frozen. X-Plane and compilation were competing for resources during these diagnostics.

| Pre-change run | Observation | Interpretation |
| --- | --- | --- |
| [Hidden predictive entry](stability-before.csv) | First presentation took 111.06 s with network errors. The trace ended at 0 RPM. | Incomplete |
| Online predictive entry | Process returned 0xC0000409 before the first timing sample. | Incomplete, cause unknown |
| [Stand and legacy road](stability-before-stand.csv) | 5.661 s stand progress over 48.840 s, 76 underruns. Legacy truck enters after 20 s. | Failed real time |

Use the Release targets from the same build directory. The short regression command injects an engine error and two graphics losses without resetting the operating system's GPU.

```powershell
ctest --test-dir build/stable -C Release -R '^live_continuity$' --output-on-failure
./tests/Test-LiveContinuity.ps1 -Build build/stable/Release
./tests/Test-LiveContinuity.ps1 -Build build/stable/Release -Visible
./build/stable/Release/CombustionEngineModel.exe --measure-live-road --visible-benchmark --benchmark-audio > build/road.csv 2> build/road.err
./build/stable/Release/CombustionEngineModel.exe --measure-live-stand --visible-benchmark --benchmark-audio > build/stand.csv 2> build/stand.err
./tests/Measure-LiveContinuity.ps1 -Path build/road.csv -Workload road -DisplayLog build/road.err
./tests/Measure-LiveContinuity.ps1 -Path build/stand.csv -Workload stand -DisplayLog build/stand.err
```

The road runner enters the predictive T4 after one second, cranks after camera handoff, engages first after two seconds of active engine time and requests 75% throttle. The stand starts at 1200 RPM with 75% throttle, mixture 0.8, fuel pump and magnetos on, and radiator fully open. Each extended trace includes startup, a 30 s warm-up and three consecutive 120 s windows. Parsers use end-of-frame sample times and preserve cumulative skips. Input dispatch measures sampling to submission. Queue depth estimates playback reserve. Neither measures end-to-end user latency. The hidden, muted runs cannot certify visible fullscreen operation or audible continuity. A real-time pass still requires matched hardware, controlled workload and a live listening check.

Use `--visible-benchmark` for the monitor-bound GLFW window. The benchmark checks the monitor, framebuffer dimensions, visibility, focus and iconification on each input poll. Escape stops the script. A hidden run still submits Vulkan work to a swapchain, but the display system can schedule it differently. Both modes count successful or suboptimal presents. Physical scanout and audible continuity require separate observation. Keep each display log with its matching trace. The analyzer requires the reference 1920 × 1080 fullscreen log before reporting a diagnostic pass.

The two extended runs above play sound. Add `-Listening clean` to the corresponding analyzer command only after listening to the complete run without hearing jumps, clicks or gaps. Use `-Listening clicks` if you hear a discontinuity. Omit the verdict for unattended runs. See the [sound-on comparison](live-presentation.md) for the audio measurements and presentation options.

## Short runs with X-Plane closed

The following 32 s road diagnostics include startup and an intentional 150 ms delay. FPS uses counted presents divided by elapsed time. The frame percentiles use consecutive sample times after the first frame. The terrain cache and traffic counts changed between runs, so these results cannot isolate the effect of fullscreen or establish a sustained pass.

| Release build prefix | Display | Presents | Elapsed s | FPS | p95 / p99 ms | Road skipped s | Traffic at end | Producer starvations / device underruns |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 1C3BAFE8 | Hidden | 1061 | 32.053 | 33.10 | 83.20 / 114.88 | 0.670 | 565 | 1 / 1 |
| 1C3BAFE8 | Fullscreen | 1646 | 32.013 | 51.42 | 56.74 / 64.20 | 0.409 | 609 | 1 / 3 |
| F615A910 | Fullscreen | 1602 | 32.073 | 49.95 | 59.44 / 70.50 | 0.230 | 596 | 0 / 1 |
| EFF99559 | Hidden | 1421 | 32.057 | 44.33 | 66.39 / 79.40 | 0.559 | 570 | 0 / 0 |

Build 1C3BAFE8 kept the same visible fullscreen window at 1920 × 1080 during the stand, a predictive cold restart and two injected graphics losses. The renderer resumed at 115.3 and 662.2 RPM. The separate hidden recovery on F615A910 kept the window hidden through both rebuilds with Khronos synchronization validation enabled. That run reported zero starvation and underrun events. These injections test recovery. The cause of the earlier real device losses remains open.

The three fullscreen device underruns on 1C3BAFE8 occurred as the exhaust rate dropped from 25 to 10 kHz during the first 1.54 s. F615A910 switched live rate control to sustained low queue readings. The exhaust stream retained 25 kHz, but one device underrun remained at 4.93 s. The exhaust queue alone cannot identify the affected stream. The next build reports per-stream underruns at close, gives the two dedicated mixers above-normal priority on Windows and uses a 100 ms workshop buffer. All scripted tests use muted output.

The mixer diagnostics on EEA15CF3 revealed a late 48 kHz submission after the last frame in both hidden runs. On shutdown EFF99559 discards a stale partial block when playback has drained and tapers a pending partial block when still playing. The analyzer rejects closing device logs with underruns. All 11 Release CTest cases passed with the original numerical assertions. Both the 32 s hidden drive and the separate hidden recovery completed without reported producer starvation or device underruns through teardown. Minimum sampled exhaust reserve was 50 ms during the drive. The truck advanced 30.500 s and the stand 19.052 s. The drive missed the frame and timing targets. A visible retest of this build and an audible check remain outstanding.

## Development measurements

The intermediate Release build `176F9366C9A8DF69A63DA21A270CC9604113ADB868121C2BD65994DC320F055F` completed both hidden runs under competing load. These measurements preceded the extension of cycle refill to the foreground stand and the correction to count only submitted audio blocks. Each row gives the elapsed interval between actual samples. The initial stand frame overran the warm-up, leaving the first stand window incomplete.

| Workload | Window end (s) | Mean FPS | Frame p95 (ms) | Simulated time deficit (s) | Cumulative device underruns |
| --- | ---: | ---: | ---: | ---: | ---: |
| [Stand](stability-stand-windows.csv) | 150 | 2.24 | 771.6 | 29.81 | 389 |
| Stand | 270 | 2.05 | 821.5 | 78.22 | 716 |
| Stand | 390 | 1.65 | 1042.3 | 82.84 | 1011 |
| [Predictive truck](stability-road-windows.csv) | 150 | 3.12 | 563.4 | 96.45 | 288 |
| Predictive truck | 270 | 3.70 | 487.5 | 92.56 | 545 |
| Predictive truck | 390 | 3.09 | 640.1 | 98.91 | 651 |

All six checks failed. The truck advanced 76.714 s over 390.215 s. The scenery controller reached its lower bound and road steps reached 500 microseconds. Further frame losses remained visible in the skip counters. Competing work and different terrain availability prevent attributing the difference from earlier runs to the code changes alone.

The fixed-grid truck test in `engine_scene_tests.exe engines --predictive-road` completed two vehicle intervals during a 100 ms delay and matched synchronous replay for crank angle, RPM, speed, elapsed steps, fuel and work. Forward driving and both towing directions passed. The separate `live_continuity` test covers a synthetic waveform discontinuity, bank alignment, worker failure propagation and frame controller recovery. `tests/Test-LiveMeasurements.ps1` checks the analyzer with synthetic adaptive, skipped-time, starved, clicking and incomplete traces.

## Recovery verification

The updated Release build `E20CBAC1D9B8817B98C11F8B8D95847456EAB674A13605F447B94A26A8F94E04` passed the hidden injection script. A starter input at frame 25 triggered the simulated engine fault before the first active engine tick. The replacement retained the predictive solver. At frames 31 and 57 the graphics fault handler rebuilt the renderer at 141.4 and 701.0 RPM respectively. All three display records had the same window handle, 1920 by 1080 dimensions and hidden visibility. Engine speed subsequently reached 1896.5 RPM. This verifies recovery from injected failures. The underlying device loss, visible monitor behavior and persistent-failure dialog remain unverified.

The first frame took 94.750 seconds. The recovery script measured a further 65.261 seconds including rebuilding graphics resources and reported 42 cumulative audio underruns. This failed audio continuity. The script resets its test clock after preload to allow injection on slow machines. The extended measurement runs keep preload debt.

The [recovery log](stability-recovery.txt) and [short road profile](stability-final-profile.csv) cover the updated build. The latter used `--engine-road-live --debug-fps` with X-Plane still running. It completed 82 samples in 32.474 s, about 2.53 FPS, with 5.158 s of road progress and 26.866 s discarded. All seven device underruns had occurred by the first sample above 500 RPM. The first frame took 2.328 s in this run. The two-frame interval at the end averaged 220.46 ms building the CPU scene, 16.15 ms on scenery, 111.93 ms waiting on the GPU fence and 49.52 ms advancing the truck. GPU timestamps reported 106.31 ms for shadows, 112.54 ms for the far pass and 85.41 ms for post-processing. CPU and GPU intervals can overlap. Repeat without a competing 3D application before deciding which changes improve the reference workload.
