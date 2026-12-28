# Control changes and fuel convergence

See [worker stall measurements](worker-stalls.md) for the next version.

The [previous single V12](worker-cost.md) met the sustained timing
criterion. Its worst backlog in each trial occurred just after a change
of altitude, inflow and blade pitch. The host restored all 180 duct cells
and 20 µs ticks immediately. It then spent seven exchanges rediscovering
an operating resolution it had already measured.

## Budget response

The independent adaptive propeller shaft remembers the last mesh level
and tick controller when a physical input changes. The first 2 ms still
run at full resolution and the disturbance discards old phase samples.
Only if that complete exchange overruns its budget can the next exchange
go straight back to the previous level. Current speed still limits crank
travel. Spare capacity, a changed owner, an off-grid event or a switch to
full integration prevents that shortcut. Cranking and fuel cuts remain
on the base tick. The initial ramp on a new shaft is unchanged.

At a phase barrier, float gas recovery now fills unused AVX lanes by
duplicating an existing cell when at least three are waiting. All lanes
are read before results are scattered. If a batch fails, only the real
cells are retried individually. The regression checks every tail length
against scalar recovery in both temperature ranges.

## Numerical experiment

The fixed reference integrates the three 2.5 s flight stages at 20 µs
with 180 cells and no replay. Its entire 3,750-row trace matched the
previous reference byte for byte. The adaptive comparison uses a fixed
overload signal so timings cannot bias which physics is compared.
All quantities below come from simulation. They are differences from
the reference solver, with no adjustments to measured output.

The pilot varied the fraction a finite volume may donate in one
gas substep. At the two-cell floor a 12% maximum produced about
−0.61% metered fuel error, 10% produced −0.43%, 8% produced −0.24%
and 7.5% produced −0.19%. In a separate experiment, accounting for
simultaneous flows in the compressor pressure estimate reduced fuel
error to −0.10% but increased work error to +0.23%.

Tightening every donor step at the floor to 7.3% cut the aggregate
fuel difference to −0.172%. In the active world this version advanced
only 138.622 s by the 150 s cutoff. It was rejected.

The selected version preserves the 12% aggregate donor limit and 0.6
Courant cap. It addresses a local time integration error. During the
same substep, adjacent links can fill the compressor inlet chamber or
drain the discharge chamber. Bounding the compressor transfer using
only its initial pressure head misses this effect. A first pass predicts
the net signed transfers under the original limits from one shared
snapshot. For each forward compressor, remove its own contribution and
estimate the pressure change caused by the other flows using local
adiabatic compressibility. Apply this to the available pressure head
before posting the actual transfer. The rate and inventory bounds still
apply. No predicted parcel is committed. This runs only on fresh
adaptive float steps of at least 20 µs at the minimum mesh. Fixed and
replayed gas integrations use the previous calculation.

A numerical sweep on the three flight stages varied the fraction of
the predicted pressure change used in that estimate. These are solver
parameters, not measured engine properties. Selection used the smaller
maximum absolute error across integrated work and fuel. This comparison
is in-sample, so it cannot establish accuracy on another engine or
replace independent physical validation.

| Prediction fraction | Shaft work change | Fuel change |
| ---: | ---: | ---: |
| 0 | −0.149% | −0.612% |
| 0.400 | +0.158% | −0.196% |
| 0.420 | +0.172% | −0.180% |
| 0.425 | +0.174% | −0.177% |
| 0.440 | +0.186% | −0.160% |
| 0.500 | +0.227% | −0.106% |

These exploratory runs used a double running sum of float fuel doses
and the 0.500 pilot excluded the exact 20 µs boundary. The delivered
worker keeps the previous float counter. The separate chamber regression
compares one 40 µs step against two 20 µs steps. The uncorrected 2.975 mg
and corrected 4.279 mg compare with 4.511 mg for the split step. Reversing
link order gave the same predicted transfer. Mass and shaft work were
checked independently.

## Numerical comparison

Each run uses its own full float reference under identical input commands.
The alternate run was chosen after the solver parameters were selected.
It uses 60% throttle, 80% mixture, 25/35/45 m/s inflow, 500/1500/2500 m
altitude and 0.02/0.06/0.10 rad pitch offsets. The original run uses
45% throttle and 85% mixture. Both start motored at 180 rad/s.

| 7.5 s profile | Shaft work | Metered fuel | Thrust impulse | Max rpm difference |
| --- | ---: | ---: | ---: | ---: |
| Original, previous | −0.149% | −0.613% | −0.095% | 2.94 |
| [Original, revised](latency-comparison.csv) | +0.177% | −0.173% | +0.076% | 3.45 |
| Alternate, previous | −0.049% | −0.791% | −0.026% | 3.14 |
| [Alternate, revised](latency-alternate.csv) | +0.255% | −0.274% | +0.154% | 3.95 |

The largest aggregate error across work, fuel and thrust decreased
in both comparisons. The correction improved fuel delivery while
increasing absolute work and peak speed deviations. The original
profile's aggregate work and fuel differences fell below 0.2%, with
individual stages still reaching 0.238% work and 0.223% fuel error.
The alternate profile exceeded 0.2% on both totals. The measured deviations are accepted for this interactive V12 configuration.
The original numerical qualification criteria and live deployment gates remain in place.

## Active-world comparison

The [earlier measurements](worker-recovery.csv) were reanalyzed using
the same rules as the new trials. Recovery time measures elapsed wall
time from the scheduled change until the first completed exchange within
2 ms of the simulation clock. Changes that never recover before the next
change or cutoff are counted separately. The early peak covers the first
100 simulated milliseconds of every stage. All 30 s warm-up backlogs
stay on the clock. Each 120 s measured window covers 48 changes if the
engine keeps pace. The sustained timing checks are unchanged.

All [three revised trials](latency-flight.csv) sustained real time
on the Ryzen 5 6600H with the Balanced power scheme, the same terrain
signature, 750 peak traffic entities, a 12,096-cell one-way wake,
muted device playback and hidden Vulkan rendering. Each 120 s window
began with 2 ms of lag. The first run recovered that interval, advancing
120.002 s. Runs 2 and 3 advanced 120.000 s. No engine or airflow time
was skipped. Mean exchange costs were 1.617, 1.652 and 1.595 ms.
There was one measured audio underrun in run 2.

Across the [144 changes per version](latency-events.csv), the
nearest-rank median of the event peaks decreased from 29.95 to 11.35 ms.
The 95th percentile decreased from 37.55 to 17.53 ms. Median recovery
time fell from 165.39 to 53.70 ms and p95 from 309.56 to 183.69 ms.
These recovery statistics include 144 previous and 143 revised changes
that recovered before the next change. The missing value in the CSV is
the 75 s event of run 2. Its lag persisted into the next stage.
A complete full-resolution exchange preceded every return to the
measured resolution, which was 48 cells in 143 cases and 60 cells once.

| Run | Median recovery, previous → revised (ms) | p95 recovery, previous → revised (ms) | Peak lag in first 100 ms (ms) | Overall peak lag (ms) |
| --- | ---: | ---: | ---: | ---: |
| 1 | 178.0 → 55.7 | 289.4 → 123.3 | 31.36 | 32.13 |
| 2 | 149.6 → 57.8 | 301.9 → 921.9 | 45.94 | 110.83 |
| 3 | 165.4 → 49.8 | 363.9 → 89.6 | 18.17 | 27.31 |

The largest overall lag increased from 50.04 ms to 110.83 ms.
In run 2 a 57.07 ms exchange completed at 75.273 s wall time while
the engine was already at 48 cells. Two rendered frames spanning
that period took 80.12 and 78.16 ms, and the audio underrun count
increased. The available timings do not establish which thread
initiated the stall. This is a remaining latency risk.

## Reproduce

Use a separate source copy. Run PowerShell 7 from the project root using the [source manifest](latency-candidate.tsv).
Use the same [local terrain and rig](single-flight.md) and complete the
build, tests and profile before timing the three sequential Vulkan runs.

```powershell
git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-driving.patch
git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-gpu.patch
git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-pacing.patch
git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-live.patch
git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-stalls.patch
git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-latency.patch
tests/Test-EngineCandidate.ps1 -Latency
cmake --build build --config Release --parallel 5
ctest --test-dir build -C Release --parallel 3 --output-on-failure
tests/Measure-EngineCost.ps1 -Interactive -Instrument -CompareFull
tests/Measure-EngineCost.ps1 -Interactive -Alternate -CompareFull
foreach ($i in 1..3) {
    build/Release/CombustionEngineModel.exe --engine-flight-rig-single-long > "build/response-final-$i.csv"
    if ($LASTEXITCODE) { throw "Run $i failed" }
}
tests/Measure-SingleFlight.ps1 -Long -Path build/response-final-1.csv,build/response-final-2.csv,build/response-final-3.csv
```

For the previous version, use the [worker reproduction steps](worker-cost.md)
in a separate copy. Run the new analyzer on both sets of raw traces.
