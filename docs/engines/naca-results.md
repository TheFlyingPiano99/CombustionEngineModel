# Packard brake and cooling results

This page records the original candidate. See the [subsequent audit and corrections](naca-audit.md) for the current model.

**The frozen candidate underpredicts crank power by 63% in both normal-rated runs.** Normal-rated power and fuel were never imposed on the shaft. The recorded controls brought manifold pressure within 0.002 kPa of the prescribed value. Pressure tracking checks the controller only. Neither run qualifies the engine.

[Protocol](naca-protocol.md) · [Frozen candidate](candidate.tsv) · [Nominal cycles](naca-nominal.tsv) · [Recorded settings replay](naca-recorded.tsv) · [Individual differences](naca-comparison.tsv)

## Test sequence

1. Set the engineering limits, simulate the published commands and freeze the candidate before transcribing the individual test results. The 189 and 151 US gal/min runs produced 301.60 and 301.70 kW respectively in cycles 33–35.
2. Keep the same solver, drawing and limits. In a separate [driver](../../tests/naca_observations.cpp), use the actual speed, advance, inlet air temperature, block outlet temperature, oil inlet temperature and manifold conditions from [NACA RM E7E02, table I](https://ntrs.nasa.gov/api/citations/20090026298/downloads/20090026298.pdf#page=14). The table gives 2,699 and 2,695 rpm, with 46.4° spark advance in both cases. This follow-up reproduces the recorded controls after opening the table. It is not a second blind sample.
3. Compare only after both simulations finish. [Observations](../../tests/data/naca-e7e02.tsv) remain separate from the solver. The [measurement script](../../tests/Measure-NacaBench.ps1) checks the source manifest, the two distinct flows, speed, control tracking, fixed controls, complete repeating cycles and thermal balance before calculating errors.

| Quantity | 189 US gal/min, predicted / observed | Error | 151 US gal/min, predicted / observed | Error | Screen |
|---|---:|---:|---:|---:|---:|
| Brake power, kW | 301.0 / 821.0 | −63.3% | 301.4 / 819.5 | −63.2% | 3% |
| Fuel/air mass ratio | 0.07381 / 0.078 | −5.4% | 0.07381 / 0.078 | −5.4% | 3% |
| Engine coolant, kW | 200.8 / ≈336 | −40% | 201.1 / ≈331 | −39% | 6% |
| Oil, kW | 42.9 / ≈51 | −16% | 42.9 / ≈49 | −13% | 6% |
| Aftercooler, kW | 19.4 / ≈42 | −54% | 19.2 / ≈40 | −52% | 6% |
| Fuel flow, kg/h | 120.28 / unavailable | — | 120.36 / unavailable | — | — |
| Cylinder 1 peak absolute pressure, kPa | 2,937 / unavailable | — | 2,947 / unavailable | — | — |

The thermal observations are approximate readings from the cooling-water side of [figure 20](https://ntrs.nasa.gov/api/citations/20090026298/downloads/20090026298.pdf#page=34), using the circle for high flow and plus for low flow. Allow about ±250 Btu/min (±4.4 kW) for reading a marker on the scan. The oil readings overlap within this allowance. The table shows central differences only. Use 0.7456998716 kW per mechanical hp and 1,055.05585 J per international-table Btu. Experimental uncertainty and the averaging duration are unavailable. The comparison assumes steady heat rejection across each conditioning loop. Losses between the engine and cooling-water measurement stations remain unresolved.

The fuel ratio divides metered fuel by net intake air recovered from the complete gas boundary and signed exhaust flows. The source gives this ratio without absolute fuel flow. Applying the fuel screen to this ratio is a diagnostic. In particular, the ratio cannot establish how much mixture each cylinder traps. The largest absolute thermal residual in the six measured cycles was below 5 × 10⁻⁸ J. Conditioning was off and the magnitude of the thermal storage rate stayed below 0.11 kW.

These are operating-point comparisons with 560 unverified drawing inputs, uncertain fluid properties and the [installation approximations](naca-protocol.md#thermal-boundaries). No independent validation pass is claimed. The two normal-rated points are now reserved for diagnosis. A modified solver must be evaluated against fresh observations.

## Reproduction

Use PowerShell 7 in a separate clean copy of this revision. First [restore the revised solver](naca-audit.md#reproduce-the-current-runs), then apply the [original reproduction patch](reproduce-original.patch) with `git -c core.autocrlf=false apply --no-index docs/engines/reproduce-original.patch`. Run the [nominal protocol](naca-protocol.md#freeze) there using `tests/Test-EngineCandidate.ps1 -Original` to verify the original 95-file manifest.

```powershell
cmake --build build --config Release --target naca_observations
build/Release/naca_observations.exe engines > build/observations.tsv
tests/Measure-NacaBench.ps1 -Original
```

The standard replay test also halves the numeric horsepower rating and reduces rated speed by 10% on a copy of the Packard reference sheet. Over 4,000 steps the twelve cylinder pressures, brake work, spark count, fuel and heat totals and final gas inventories agreed exactly. This test leaves both saved drawings untouched.
