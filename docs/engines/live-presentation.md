# Sound-on fullscreen and Vulkan presentation

The scripted road route now accepts `--benchmark-audio`. It starts the application with the default 0.80 master fader, giving a gain of 0.64 after the application's volume curve. It leaves Windows volume and saved workshop settings unchanged. Scripted runs stay muted without the flag. On Windows the sound-on run reports aggregate output levels after gain and boundary smoothing. It does not record microphone input or store audio.

Run from the repository root in PowerShell. This opens a fullscreen window and plays the simulator through the default output device.

```powershell
& "./build/stable/Release/PassingThrough.exe" --engine-road-live --visible-benchmark --debug-fps --benchmark-audio > build/stable/audible.csv 2> build/stable/audible.err
./tests/Measure-SceneStages.ps1 -Path build/stable/audible.csv -DisplayLog build/stable/audible.err -Vulkan
```

The long road and stand measurements also accept the audio flag. The live analyzer requires a sound-on log and a separate listening verdict before a diagnostic pass. A nonzero signal at the Windows output boundary cannot verify speaker playback or rule out an audible jump.

## How to read the timing

The [analyzer](../../tests/Measure-SceneStages.ps1) matches the frame N fence with GPU timestamps from frame N−1. It reads completed timestamps through the existing fence. The first frame has no preceding timestamp, and the final GPU submission has no subsequent wait in the route. Timestamp ranges measure the recorded commands. Queue delays before the first timestamp can still affect wall time. CPU and GPU intervals overlap.

The comparison uses successful Vulkan present calls per second. The 60 Hz panel can display at most 60 distinct frames a second. Mailbox mode can replace pending images, so a higher call rate cannot establish the number of images actually displayed. These 32-second scripted runs include cranking, terrain streaming and a deliberate 150 ms delay. Sustained statistics use complete intervals after 12 s. World loads varied across runs.

## Sound-on results

Each run used a visible 1920 × 1080 fullscreen window on the RTX 3050 Ti Laptop GPU, the predictive T4 and the adaptive workshop stand. Each row represents one run. The [stage timings](live-vulkan-stages.csv) summarize sustained intervals by mean, percentiles and maximum.

| Trace | Calls / s overall | Overall p95 / p99 ms | Sustained mean ms | Sustained p95 / p99 ms | Final traffic / detail |
| --- | ---: | ---: | ---: | ---: | ---: |
| scene-audible (FIFO) | 55.65 | 47.00 / 54.70 | 16.71 | 48.93 / 52.60 | 627 / 0.881 |
| scene-mailbox | 76.62 | 23.88 / 43.33 | 12.42 | 21.25 / 26.46 | 750 / 1.100 |
| scene-paced (60 Hz mailbox) | 55.05 | 29.02 / 41.30 | 16.71 | 25.15 / 29.62 | 587 / 0.851 |

During the slowest 5% of sustained FIFO frames, the CPU waited an average 40.02 ms at the fence out of 51.80 ms total. The prior GPU commands averaged 8.22 ms. With pacing, those figures fell to 0.02 ms waiting and 27.95 ms total, with 8.03 ms of prior GPU commands. On those paced frames, road preparation averaged 7.34 ms and scenery work 9.31 ms. These are candidates for the next round of profiling. The measurements cannot isolate driver or display scheduling from the rest of the queue.

| Mode | Road / stand skipped s | Min stand reserve ms | Stand replay s | Fresh vehicle samples | Replay samples at 24 kHz |
| --- | ---: | ---: | ---: | ---: | ---: |
| FIFO | 0.170 / 1.823 | 50 | 1.840 | 683,569 | 2,831 (0.41%) |
| Mailbox | 0.225 / 4.380 | 37.5 | 4.025 | 684,865 | 3,215 (0.47%) |
| Paced | 0.233 / 3.718 | 50 | 3.365 | 682,561 | 5,279 (0.77%) |

All runs reported zero producer starvations, device underruns, overwritten or unfilled vehicle samples and full-scale samples. The table shows both Windows output streams. Steps are the largest absolute change in one channel between adjacent samples, in signed 16-bit PCM units.

| Mode | Rate kHz | RMS relative to full scale | Peak | Max step at block join / inside block |
| --- | ---: | ---: | ---: | ---: |
| FIFO | 24 | 0.024327 | 4,586 | 707 / 1,410 |
| FIFO | 48 | 0.035707 | 18,691 | 488 / 2,449 |
| Mailbox | 24 | 0.024461 | 4,484 | 553 / 1,481 |
| Mailbox | 48 | 0.029827 | 18,691 | 366 / 2,274 |
| Paced | 24 | 0.024453 | 4,756 | 840 / 1,322 |
| Paced | 48 | 0.029985 | 18,691 | 355 / 1,945 |

No run meets the live criteria. All skipped active time and had sustained p95 above the 16.67 ms frame budget. The two mailbox modes reduced long intervals but increased the stand's reliance on replay. Uncapped mailbox is now the default for supported fullscreen displays because it gave the shortest sustained p95 and p99 intervals in this comparison. The predictive rollout remains gated separately.

## Repeating the comparison

Leave `ENGINE_PRESENT_MODE` unset for uncapped mailbox. Set `$env:ENGINE_PRESENT_MODE = 'fifo'` before launch to force FIFO or use `'paced'` for refresh-paced mailbox. Set `$env:ENGINE_PRESENT_MODE = 'mailbox'` to select the default explicitly. Check the actual mode and refresh rate in the stderr swapchain line. Hidden windows default to FIFO. Explicitly select `mailbox` to benchmark the live presentation mode on a hidden window. Surfaces without mailbox support retain FIFO. The pacer's sleep is included in `outsideDraw`.

The three Release executable SHA-256 values in run order were

- FIFO `B2F7F22E78DE1CEAF924D9AB4DD9B34F05B9089C7CE6E391BC64BFEF8502B1E5`
- Mailbox `8212628FB9BE3D824FB3BDA782766A628AD0EEBAFD557D0A5C342B611DF91D5F`
- Paced `26C50904479C4001B3F897161F0DC9F4964366C8B22BFA405F4BF33A06CF0D43`

The first build used fixed FIFO. The second enabled mailbox for the experiment. The final build exposes all three choices through the environment variable.

All 11 Release CTest cases passed in 189.85 s. `Test-LiveMeasurements.ps1` verified that a muted log cannot qualify even when the supplied listening verdict is clean. `Test-SceneStages.ps1` verified previous-frame GPU pairing and rejection of duplicate timestamps by frame ID.

## Default mailbox and longer background recordings

The follow-up Release build `A18913BC9941AC7EE676C0C2A1DAA5EAB87E7BF5BA66710DDAA72905116027B8` added [longer background exhaust playback](live-scene-audio.md) and selected mailbox with `ENGINE_PRESENT_MODE` unset. The visible 1920 × 1080 run reported three swapchain images, 60 Hz and no application pacing. It made 2,427 present calls in 32.022 s (75.79/s). Sustained intervals averaged 12.64 ms with p95 of 22.14 ms and p99 of 28.89 ms. The road skipped 0.312 s and the stand skipped 3.679 s.

The stand used 3.660 s of replay in total and retained at least 50 ms of sampled reserve. The vehicle used 681,697 fresh and 4,703 fallback samples. Both streams reported zero full-scale samples, with no producer starvation, device underruns, overwritten samples or unfilled samples. These counters do not measure perceived repetition. The separate loop test used a ramp with opposite endpoints and verified peak bounds, bank alignment, multiple wraps across block boundaries, timeout and resumption.

## Recurrent stalls while driving

The original default mailbox trace had 81 intervals above 22 ms during sustained driving. All 81 spent more than 4 ms preparing roads and more than 5 ms on scenery in the same frame. The median spacing of the road spikes was 225 ms. The frame monitor logged every 504 ms. These timings identify a repeatable source of visual stalls without establishing that every reported sound interruption shares that cause.

The application collects distant footprints approximately every 200 ms. Each completed batch used to discard the traffic obstacle index and force a scenery upload. Even a small movement of the observer could change building heights because nearby wheels use a smoothed contact surface. Buildings on the native mesh now follow the rendered triangles. The worker prepares an immutable obstacle index with the footprint data and retains a read-only reference to the resident forest for that job. A change of local frame replaces the forest and obsolete jobs are rejected before publication. The renderer compares old and new building patches against the cached view. It can select CPU batches while the previous frame is in flight. GPU buffer writes still wait for the fence.

Use the sound-on launch above, then pair consecutive frame times with the cumulative replay counters. New traces report vehicle replay as samples at 24 kHz. Older traces leave that field empty. The 22 ms cutoff describes the observed spikes. The frame budget remains 16.67 ms.

```powershell
$intervals = ./tests/Measure-SceneStages.ps1 -Path build/stable/audible.csv -DisplayLog build/stable/audible.err -Intervals
$intervals | Where-Object Frame_ms -gt 22 | Format-Table
$intervals | Where-Object { $_.VehicleReplay_ms -gt 0 -or $_.StandReplay_ms -gt 0 } | Format-Table
```

Each row covers the final 20 seconds of a separate 32-second fullscreen run with sound and uncapped mailbox. All ended at 750 traffic vehicles and quality 1.100. Tile arrivals and CPU load varied. The first three rows describe development builds, with the last row showing the combined change.

| Trace and build prefix | Intervals | Above 16.67 ms | Above 22 ms | Above 25 ms | p95 / p99 ms | Maximum ms | Stand / vehicle replay ms |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| Original default A18913BC | 1,584 | 128 | 81 | 53 | 22.14 / 28.89 | 35.98 | 120 / unavailable |
| Reuse unchanged patches 115E8E37 | 1,596 | 110 | 71 | 44 | 21.46 / 27.96 | 39.32 | 5 / 0 |
| Anchor buildings 132EABEF | 1,632 | 88 | 40 | 10 | 17.97 / 24.41 | 34.73 | 95 / 0 |
| Prepare obstacles on worker D6B3EBFC | 1,621 | 90 | 11 | 1 | 17.37 / 21.46 | 26.11 | 5 / 0 |

In the final sustained interval the road stage peaked at 1.85 ms. No interval above 22 ms coincided with replay or a frame monitor report. Neither engine skipped active time in that interval. Scenery selection and upload still took up to 17.03 ms. The interval timings measure presents at the application boundary and the audio counters measure mixer activity. They do not measure display scanout or perceived sound at the speakers.

Across the complete final route, including startup and the intentional stall, 2,444 presents took 32.026 s. The road skipped 0.181 s and the stand skipped 3.054 s. The stand replayed 3.015 s and the vehicle used 3,071 fallback samples (128 ms), all before the sustained window. The minimum stand reserve was 37.5 ms overall and 50 ms during sustained driving. The stream logs showed zero device underruns, producer starvation events, clipped samples, overwritten samples or unfilled samples. These results still fall short of the full live criteria.

Release executable SHA-256 `D6B3EBFC6D6B24CF23020FF93643B29E47734618D5092EBA3E7B7AF503A43678`.

## Outdoor frame budget

The World menu's minimum FPS slider now runs from 15 to 70. Its default of 70 targets 14.29 ms per frame. The adaptive controller adjusts scenery distances while retaining the configured limits. At a 70 FPS target it holds the current detail level between 69 and 72 FPS and recovers above 72 FPS. A slower display can still limit visible updates.

Above a 60 FPS target, the outer sunlight shadow map fades between 192 m and 240 m. Select 60 FPS or below for the original 480–600 m fade. Both modes retain the 24 m and 120 m maps, low-angle caster padding and cloud shadows.

During ordinary unpaced inspection the graphics queue can submit and present on a worker while the main thread builds the next scene. The renderer collects the result before waiting for the frame fence, reusing resources or acquiring another swapchain image. Only one graphics submission can be outstanding. Driving physics, journey acknowledgements, explicit pacing, capture and detailed frame diagnostics keep their synchronous presentation path.

Use the [loaded railway comparison](../railway.md) to measure both a fixed camera and a moving outdoor camera. The diagnostic run adds GPU readbacks and per-frame logging, so compare normal game performance using the aggregate run.
