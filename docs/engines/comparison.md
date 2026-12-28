# Brake comparison

See the [independent Packard dynamometer runs](naca-results.md) for the frozen candidate and its operating-point errors. The [subsequent audit](naca-audit.md) explains the revised solver results below.

[Recorded results](brake-comparison.tsv) · [Test and reporting code](../../tests/engine_comparison.hpp) · [Evidence rules](physics-baseline.md#calibration-and-held-out-evidence)

Run from the repository root in PowerShell with a configured Release build.

```powershell
cmake --build build --config Release --target engine_replay_tests
build/Release/engine_replay_tests.exe engines --compare > build/brake-report.tsv
ctest --test-dir build -C Release -R '^engine_replay$' --output-on-failure
```

## OM 352

Both runs use the [truck drawing](../../engines/om352.xml) with its initial fluid and wall temperatures. Each starts separately at 540° with a motored charge, full rack, fuel pump on, 20 m/s cooling air and controlled crank speed. Use the full solver in double precision with 25 mm nominal cell spacing, at most 20 µs per step and 2 ms thermal updates. Discard five 720° cycles and integrate the next five. This short interval includes warm-up. It does not establish a steady thermal state.

| Calibration point | Predicted | Target | Signed difference | Relative difference |
| --- | ---: | ---: | ---: | ---: |
| Crank torque at 1,600 rpm | 325.75 N·m | 363 N·m | −37.25 N·m | −10.26% |
| Crank power at 2,800 rpm | 46.30 kW | 96 kW | −49.70 kW | −51.77% |

The [OM 352 source notes](om352.md#what-came-from-the-drawings) give peak torque and rated power. Full rack and the 1,600 rpm torque check are the project's calibration convention. The source does not establish the full test history, uncertainty or averaging interval. The legacy solver used these targets for tuning. The differences above are diagnostic and neither point counts as an independent test.

Divide brake work by total crank angle for torque and by elapsed time for power. Fuel is total metered mass per hour. Pressure is the highest absolute pressure in cylinder 1 during the window. Heat is mean net transfer from all cylinder gases to their walls. It includes heat stored in the metal. There is no matching reference here for fuel, pressure or heat.

## Interpreting the table

The tab-separated report records each prediction and its comparison conditions separately. Signed error is prediction minus reference. Percentage divides by the magnitude of the reference and is undefined for zero. `NA` denotes unavailable data. An unknown reference window is allowed only for a calibration difference. Incompatible locations, units, conditions or windows suppress the difference. Estimates and unsupported dependencies in the resolved drawing count toward `unverified_inputs` (146 for the truck and 560 for the Packard). These counts describe the drawings as a whole. They are neither error bars nor counts of independent parameters.

The [Packard stand record](packard-v1650-7.md#release-stand-check) comes from an earlier legacy run. Its 1,121 kW is absorbed at the propeller over seconds 13–16 after engagement. The published 1,111 kW rating is at the crank brake. The report rejects this pair before computing an error. Reference values live only in the comparison code and are read separately from the simulated quantities.
