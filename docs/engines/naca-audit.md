# Packard cylinder and shaft audit

**The revised simulation delivers 402–403 kW at the two normal-rated settings. The measured brake powers were 820–821 kW.** The gap narrowed after two corrections. Neither correction uses rated power, and the normal-rated points are now diagnostic. Reserve the unused maximum-cruise points for a separate evaluation.

[Original comparison](naca-results.md) · [Revised comparisons](naca-revised.tsv) · [Original cylinder records](naca-audit-before.tsv) · [Revised cylinder records](naca-audit-after.tsv)

## The two corrections

**Open duct ends.** A constant 80 m/s stream entering an unrestricted outlet at the same static pressure as its surroundings stopped discharging at the face. The simulated last cell slowed to 63.73 m/s in 10 µs. The network chose direction from static pressures before considering the stream's velocity. It also reflected momentum over the entire cross section and then posted the separate nozzle transfer.

The [network](../../src/gas/exchange_network.hpp) now considers the stagnation pressure of a stream approaching the exit. It retains the static pressure force across the opening and [reflects](../../src/gas/duct.hpp) only the remaining area. At an outgoing supersonic face, carry the incident density and velocity through the opening. Treating the moving gas as a second sonic nozzle withdrew too much mass compared with momentum during the diesel blowdown. The [supersonic outlet condition](https://ansyshelp.ansys.com/public/Views/Secured/corp/v271/en/cfx_mod/i1301219.html) uses upstream data. No temperature clamp or extension of property tables was applied.

The [isolated check](../../tests/duct_outlet.hpp) now transfers the analytical mass ρ A u Δt in both directions at 5, 80, 600 and 610 m/s. It checks speed, pressure and energy in the end cell. The 610 m/s case also increases the receiving pressure. Closed, reversing and reed-valve checks remain in the replay suite.

**Skirt clearance.** The [lubrication parameters](../../src/hydraulics/lubrication.hpp) specify radial cold clearance. The predictive loss calculation used the change in diameter. With increased cylinder filling the model predicted premature contact and the thermal iteration ran away. That intermediate run failed the settling check and is excluded from all scores. The [revised model](../../src/engine/contact_loss.hpp) starts the skirt at bore radius minus cold clearance. It expands each radius about 293.15 K and subtracts the expanded skirt radius from the expanded bore radius. The test independently expands both diameters at four temperatures and divides their difference by two. The legacy solver remains available for rollback and retains its previous clearance convention.

## Where the change comes from

These are averages of cycles 33–35 over twelve cylinders at 189 US gal/min and 2,699 rpm. Only measurement settings from [table I](https://ntrs.nasa.gov/api/citations/20090026298/downloads/20090026298.pdf#page=14) changed the test inputs. See the [predeclared protocol](naca-protocol.md) for all limitations.

| Quantity | Original | Revised |
|---|---:|---:|
| Net inlet air per engine cycle, g | 20.13 | 25.81 |
| Fresh charge per cylinder at inlet closure, g | 1.801 | 2.310 |
| Total trapped charge per cylinder, g | 1.997 | 2.504 |
| Residual fraction at closure | 9.80% | 7.74% |
| Pressure at closure, kPa absolute | 104.8 | 128.2 |
| Fuel at closure per cylinder, mg | 125.3 | 160.2 |
| Fuel reacted per cylinder per cycle, mg | 110.0 | 141.1 |
| Total chemical energy released per second, kW | 1,315 | 1,687 |
| Net indicated power, kW | 391.2 | 521.5 |
| Pumping loop included in indicated power, kW | −54.0 | −52.3 |
| Supercharger gas work per second, kW | 44.6 | 57.2 |
| Other accessories and drive losses, kW | 3.8 | 3.8 |
| Mechanical friction, kW | 41.9 | 58.5 |
| Crank brake power, kW | 301.0 | 402.1 |

At 151 US gal/min and 2,695 rpm, net inlet air rose from 20.17 to 25.87 g per cycle and brake power rose from 301.4 to 402.7 kW. The larger trapped charge explains the increase in indicated work. The relatively small change in pumping work alone cannot explain the increase. Both points still predict a fuel/air ratio of 0.07381 compared with the reported 0.078. The data do not establish which unresolved property accounts for the remaining discrepancy.

The [audit](../../tests/naca_audit.hpp) samples each cylinder at its first sealed step, sums all burns and independently integrates the gauge pressure–volume diagram. Pumping covers the exhaust and intake strokes between the two bottom dead centers. The engine totals from `air_g` onward repeat on each cylinder row and must be counted only once per cycle. The six revised cycles closed the gas energy balance within 10⁻⁶ J, gas mass within 10⁻¹² kg and crank work within 10⁻⁷ J. The independently sampled diagrams agreed with solver work to within 1%. A balanced energy ledger cannot establish agreement with a real engine.

## Reproduce the current runs

Use PowerShell 7 in a separate clean copy. Apply the patches below in order to restore the [revised solver](reproduce-revised.patch) before checking its [manifest](revised-candidate.tsv). For the current build omit the patches and both `-Revised` switches.

```powershell
git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-driving.patch
git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-gpu.patch
git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-pacing.patch
git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-live.patch
git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-stalls.patch
git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-latency.patch
git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-worker.patch
git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-single.patch
git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-tick.patch
git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-road.patch
git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-interactive.patch
git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-scaling.patch
git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-mesh.patch
git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-adaptive.patch
git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-precision.patch
git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-batch.patch
git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-performance.patch
git -c core.autocrlf=false apply --no-index docs/engines/reproduce-revised.patch
tests/Test-EngineCandidate.ps1 -Revised
cmake -S . -B build
cmake --build build --config Release --target engine_replay_tests naca_observations
ctest --test-dir build -C Release -R '^engine_replay$' --output-on-failure
build/Release/engine_replay_tests.exe engines --naca-bench > build/bench-run.tsv
build/Release/naca_observations.exe engines > build/observations.tsv
build/Release/naca_observations.exe engines --audit > build/naca-audit.tsv
tests/Measure-NacaBench.ps1 -Revised
```
