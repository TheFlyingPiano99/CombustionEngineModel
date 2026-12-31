# Road replacement reference run

On 29 December 2026 the existing pavement renderer at `f867504a6c311591a6ababc466807e3ca0483494` ran in the stable Release build. Executable SHA-256 was `14BB3A8AB40BC22AC7689FE221E60951B1979F5A8D399D61615C2DAA9944EF84`. This includes the workshop rendering optimisations.

```powershell
cmake --build build/stable --config Release --target CombustionEngineModel --parallel 3
./tests/Measure-WorkshopViews.ps1 -Trace -Name curve-baseline | Tee-Object -FilePath build/stable/curve-baseline-report.txt
```

Use a new name for each comparison. The script saves the per-frame CSV and stderr under `build/stable/<name>-trace` and checks focus, fullscreen, noon and live audio. The run used native 1920 × 1080 visible fullscreen on the RTX 3050 Ti Laptop GPU, 60 Hz, mailbox with three images and no pacing. FPS measures submissions that successfully presented, including frames that mailbox can replace before scanout. Both windows held 750 traffic residents and open 48 kHz waveOut audio. Local time began at noon on 20 March 2026.

- Workshop, seconds [4, 19). The baseline selects the stock V12 at index 1. Use the engine anchor looking at the block centre with azimuth −1.22 radians, elevation 0.55 radians and initial distance 8.1 metres. Leave panel cycling off.
- Outside, seconds [28, 43). The script switches at 22 s to the fixed free camera at (−203.48, −13.88) metres, 2.5 m above terrain, looking along (1, 0.06, −0.12) normalized.

| Window | Frames | FPS | Mean / p95 / p99 / max frame ms | Dynamic vertex bytes | Panel bytes/frame¹ | Underrun counter |
| --- | ---: | ---: | --- | ---: | ---: | --- |
| Workshop | 576 | 38.389 | 26.05 / 32.492 / 43.181 / 59.121 | 13,535,834,664 | ≈526,000 | 1 → 12 |
| Outside | 1,248 | 83.187 | 12.02 / 15.266 / 19.599 / 33.955 | 6,999,223,440 | ≈80,000 | 16 → 21 |

¹ Panel averages include only whole 120-frame blocks within each interval. Vertex bytes sum the corresponding `stream-ms` byte column, excluding static allocations. Frame percentiles use nearest ranks on `frame_ms` in the matching CSV rows. The audio counter reached 21 in the last frame and **22 at shutdown**.

| Mean ms | Scene build | Setup | Traffic and roads | Machinery | Effects | Panel and copy | Record and upload | GPU |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| Workshop | 17.77 | 4.77 | 0.53 | 6.37 | 1.12 | 0.56 | 3.95 | 12.08 |
| Outside | 3.00 | 0.02 | 0.47 | 0.02 | 0.02 | 0.70 | 0.57 | 10.07 |

Peak process paged memory was 2,084,794,368 bytes and peak working set was 1,048,825,856 bytes from Windows process counters polled every 250 ms. Peak sampled Vulkan local use was 1,051,115,520 bytes against a reported budget of 3,531,289,396 bytes. The workshop missed 60 FPS and audio underruns occurred before replacing the renderer. These traced windows establish a comparison only. Sustained driving, loaded stand and panel handoff checks remain separate.
