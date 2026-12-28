# Truck entry, reverse rotation and frame pacing

See [GPU recovery and cranking](gpu-start.md) for the subsequent fix.

The [live T4](live-road.md) uses predictive physics. The tests below use the Windows x64
Release build on the Ryzen 5 6600H with a GeForce RTX 3050 Ti Laptop GPU.

## Two different failures

The first application error was `Unresolved crank reversal`. A stationary
crank in neutral was integrating small pressure imbalances before the driver
touched the starter. Near zero speed, subtracting nearly equal chamber
volumes and accumulated work can lose more precision than the kinetic
energy available. A direction correction based on dividing work by a
vanishing signed displacement can also fail to converge.

In a [pressure sweep](truck-pressure.csv), the prior truck failed in
18 of 51 cases at 15 °C. Eight threw the recorded error and ten exhausted
the reversal iteration. At 100.075 kPa, initial speed on the failing step
was −1.37 × 10⁻⁹ rad/s. These are simulated inputs. The user's weather
at the time of the error was not recorded. The fixed-tick road probe
completed the sweep before adding the final convergence check. The replay
test also checks the standalone diesel without the truck exhaust plumbing.

The solver now compares rotational energy and the precision required
for the reversal iteration with the numerical resolution of pressure
work. When the work calculation has insufficient resolution, the signed
torque impulse determines the endpoint. The crank can cross zero in
either direction. The thermal and gas trajectory still runs over the
interval. A stopped, unpowered and unloaded interactive truck in
neutral advances passive heat transfer and its electrical circuit.
The starter, shaft torque or selecting a gear excludes this rest path.
The trace counts rest separately from integrated ticks and skipped time.

The second error was `vk::Device::waitForFences: ErrorDeviceLost`.
Windows recorded NVIDIA driver errors and a graphics watchdog event.
The cause of the driver failure is unresolved. The chase camera now
draws the workshop machinery at its current physical pose without
repeating the workshop's shutter exposures. On a device loss during
interactive truck driving the app rebuilds the window and Vulkan device
once. The same scene owns the vehicle, its engine, the terrain and the
other parked vehicles throughout recovery. The view returns to the
truck camera. A second loss or a failed rebuild remains fatal. Protected
runs propagate the failure.

## Interactive time policy

The truck uses recent measured vehicle cost to choose its next request.
The target CPU time is one third of the frame interval, limited to
12–40 ms. The initial simulation limit is 12 ms and falls to 2 ms on
starter engagement after neutral rest. It can grow by up to 25% per
frame, to a maximum of 65 ms. Requests are limited before the chassis,
so coupled parts always advance together. The HUD shows discarded
wall time for the driving session. Physics can run slower than wall
time. The workshop separately discards overdue whole ticks beyond
its 20 ms catch-up allowance.

The initial fixed 12 ms CPU budget was too small in a loaded 20 s
trial. After 0.134 s resting, the starter only advanced 0.540 s and
the crank was at 171.5 rpm at cutoff. The revised diagnostic runs for
32 s with an injected 150 ms presentation delay. It checks per-frame
wall accounting, positive rest time, fuel delivery and a start above
500 rpm. The recovery variant deliberately throws a Vulkan device loss
exception as the starter passes 100 rpm. It exercises application
recovery without resetting the operating system's graphics driver.

## Results

The unpowered truck in third gear reached −439.175 rpm at −2.232 m/s
after 0.8 s of backward towing. Forward towing gave +437.264 rpm at
+2.228 m/s. Neither used fuel. These tests exercise the clutch and
crank in both directions. They do not test combustion in reverse.

Both [rendered starts](truck-entry.csv) used the predictive diesel.
Elapsed time starts at the beginning of each diagnostic and includes
boarding and the initial wait in neutral. The normal run first exceeded
500 rpm at 13.325 s. The simulated loss run rebuilt the renderer at
107.8 rpm and first exceeded 500 rpm at 24.393 s. Each had advanced
0.808 s of engine motion by that point, excluding neutral rest. The
recovery test checks that crank integration and the session clocks
continue across recreation of the window.

| Trial | Wall s | Truck s including rest | Skipped s while driving | Peak rpm | Frame p95 ms |
| --- | ---: | ---: | ---: | ---: | ---: |
| Normal | 32.102 | 3.652 | 27.517 | 2,074.7 | 223.5 |
| Simulated device loss | 32.091 | 2.214 | 29.876 | 701.1 | 222.1 |

These are single scripted starts. The application still falls well
behind wall time. Neither run counts toward real-time qualification.

The [protected smoke test](pacing-world.csv) advanced the predictive
truck 3.250 s in a 14.521 s window and the legacy stand 5.423 s in
10.992 s. Both skipped zero time. Peak truck backlog was 16.427 s
and the road window recorded 39 audio underruns. The 332.773 ms
stall frame advanced the truck by 66 ms and deferred the balance.
The analyzer rejected the trace after a single road frame was
relabeled as legacy. The protected scenarios remain below real time.

## Reproduce

In a separate source copy, use the [source manifest](pacing-candidate.tsv) with the local map cache
and PowerShell 7. Finish building and testing before timing the app.

```powershell
git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-driving.patch
git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-gpu.patch
git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-pacing.patch
tests/Test-EngineCandidate.ps1 -Pacing
cmake --build build --config Release --target CombustionEngineModel engine_scene_tests engine_replay_tests --parallel 3
ctest --test-dir build -C Release -R '^engine_(scene|replay)$' --output-on-failure
tests/Test-LiveRoad.ps1 -World -Recovery
```

The test runs the hidden Vulkan diagnostics `--engine-road-recover`,
`--engine-road-live` and `--engine-road-predictive` separately. The
first two allow time skipping. Only the last uses the protected
road and stand clocks. The analyzer rejects mixed solver traces and
live policies in protected reports. The full qualification workload
requires the [integrated protocol](../../openspec/changes/archive/2026-12-28-qualify-predictive-engine-rollout/design.md).
