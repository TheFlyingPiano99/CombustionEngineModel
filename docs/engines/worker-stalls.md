# Single V12 stall measurements

The [earlier input-response trials](worker-latency.md) included a single
111 ms backlog. The slowest exchange in that episode lasted 57 ms.
Two long Vulkan frames and a device underrun coincided with it. The
original trace timed solver work and exhaust submission together.
It cannot distinguish a slow solve from a blocked submission or identify
a system-wide stall after the fact.

## Experiment

Use one executable and alternate the order of the normal and protected
workers across two completed pairs. Only the dedicated V12 thread requests
Windows above-normal priority in the protected mode. Playback, the
renderer, CFD, the application process, CPU affinity and the power
profile retain their existing settings. The worker exits at the end of
the trial. The trace records both the request and its outcome. Platforms
without the priority hook continue on the normal scheduler.

Both modes use the same rendered [flight fixture](single-flight.md),
[adaptive solver and fuel correction](worker-latency.md). The first 30 s
of each 150 s run warm the system up. The timing gate counts releases
over the next 120 s and retains earlier lag. Each exchange advances 2 ms.
The phase clocks and the audio queue are independent of the renderer.

## Reading the counters

* Solve time covers adapting and advancing the shaft. Thread cycles
  record work during that interval. Compare them with other fresh
  solves at the same mesh and similar tick count. Clock frequency,
  cache effects and thread scheduling can all affect this comparison.
  Cycle counts alone cannot determine time preempted.
* CPU seconds sum kernel and user time sampled around each solve.
  The Windows thread clock can advance in large increments. Use the
  aggregate as a cross-check. A single exchange can show zero or
  more CPU time than wall time. Unavailable counters stay blank in
  the corresponding totals.
* Audio submission includes queue locking, publishing and signaling.
  Full-queue wait time is the portion spent waiting for space once
  the producer observes all 32 slots occupied. Device rendering
  continues on the playback thread.
* Snapshot publication happens after release. It is included in the
  gap before the next start. Late release measures additional elapsed
  time after both the work and the intended deadline have passed.
  Pacing ahead of a deadline does not count as a late release.
* The event list captures exchanges over 4 ms, gaps or late releases
  over 2 ms and queue waits over 1 ms. These are diagnostic filters.
  The full timing analyzer counts every overrun of the 2 ms budget.
  A change of flight inputs normally requires one full solve on 180
  cells. Fresh minimum-mesh statistics exclude those and all replay.

## Results

The [four completed traces](stall-results.csv) cover two pairs on the
Ryzen 5 6600H with hidden Vulkan rendering, 750 peak traffic entities,
a 12,096-cell wake, terrain signature 15308813183863026811 and muted
device playback. The third pair was stopped early to wrap up and is
excluded. These are exploratory measurements. The table uses the
completed 2 ms releases in each 120 s window. All four started 2 ms
behind. Engine timestamps remained contiguous, airflow reported zero
skipped time and all submitted exhaust samples were rendered.

| Run order | Simulated s | Mean exchange ms | p95 ms | Peak lag ms | End lag ms | Full queue waits |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Normal 1 | 120.000 | 1.697 | 2.204 | 125.08 | 2 | 0 |
| Protected 1 | 120.000 | 1.609 | 2.068 | 14.79 | 2 | 0 |
| Protected 2 | 120.000 | 1.664 | 2.151 | 14.75 | 2 | 0 |
| Normal 2 | 119.948 | 1.760 | 2.353 | 249.70 | 54 | 177 |

Normal 2 peaked at 133.574 s. Its first measured full-queue wait
ended at 134.687 s and lasted 5.63 ms. Those waits consumed 717 ms
in total during recovery. They began after the peak. Normal 1 had no
such waits. Its longest fresh 48-cell solve took 20.74 ms while
using 5.43 million cycles, close to the run median of 5.48 million.
This is consistent with time away from the CPU. Other stalls involved
more computation. The longest fresh 48-cell solve in protected run 1
used 44.23 million cycles against a median of 5.32 million.
Snapshot publication stayed under 0.43 ms in all four windows.

Keep above-normal priority as the default for this single-engine Windows
rig. Both pairs showed lower peak lag and both protected runs sustained
real time. Individual exchanges still exceeded 2 ms. The two pairs
cannot establish a hard deadline guarantee or identify the exact cause
of the earlier 111 ms stall. Live hosts and the qualification gates
remain unchanged. The CSV is a compact direct summary of the traces.
The analyzer below produces additional fields and checks.

## Reproduce

Use a separate source copy and the [source manifest](stalls-candidate.tsv) with the same cached map
tiles, an x64 Release build and PowerShell 7. Finish building and testing
before launching each timed workload. Keep the four runs sequential.

```powershell
git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-driving.patch
git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-gpu.patch
git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-pacing.patch
git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-live.patch
git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-stalls.patch
tests/Test-EngineCandidate.ps1 -Stalls
cmake --build build --config Release --parallel 5
ctest --test-dir build -C Release --parallel 3 --output-on-failure
tests/Test-FlightStalls.ps1
$trials='normal-1','protected-1','protected-2','normal-2'
foreach ($trial in $trials) {
    $mode=if ($trial.StartsWith('normal')) { '--engine-flight-rig-single-long-normal' } else { '--engine-flight-rig-single-long' }
    build/Release/CombustionEngineModel.exe $mode > "build/stalls-$trial.csv"
    if ($LASTEXITCODE) { throw "Run $trial failed" }
}
$paths=foreach ($trial in $trials) { "build/stalls-$trial.csv" }
tests/Measure-SingleFlight.ps1 -Long -Path $paths -StallPath build/stall-events.csv | Export-Csv build/stall-analysis.csv
```

The 20 s diagnostic modes are `--engine-flight-rig-single` and
`--engine-flight-rig-single-normal`. Leave off `-Long` to analyze those
captures. Recover earlier trace formats in a separate copy using the
[previous report](worker-latency.md).
