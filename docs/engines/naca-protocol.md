# Packard dynamometer protocol

This protocol precedes reading the individual observations. Use [NACA RM E7E02, 1947](https://ntrs.nasa.gov/citations/20090026298), [installation and procedure, pp. 3–8](https://ntrs.nasa.gov/api/citations/20090026298/downloads/20090026298.pdf#page=4). Keep the [aircraft drawing](../../engines/packard-v1650-7.xml) intact. Use its low blower gear and its existing 0.8 mixture control as a proxy for automatic rich. The available carburetor model lacks a measured mixture schedule. Neither the published power rating nor any measured fuel or heat rate is a control input.

## Predeclared test

- Select both normal-rated runs at 2,700 rpm, with independently imposed coolant flows of 189 and 151 US gal/min. Use the commanded 46 inHg absolute and 138 °F at the manifold. Servo throttle and charge coolant during settling only. Require mean pressure within 1% and temperature within 1 K of command in every recorded cycle. The pressure fitting and thermocouple downstream of the aftercooler are approximated by the intake plenum. Report tracking errors separately.
- Hold carburetor inlet and exhaust boundary pressure at one atmosphere, inlet air at 80 °F, block outlet at 247 °F and oil inlet at 173 °F. The report gives control bands of ±3, ±1 and ±6 °F respectively. These are control bands, not measurement uncertainties on the outputs. The 30 psig block pressure selects the drawing's liquid regime. No boiling or pressure-drop prediction is attempted.
- Measure at the crank with a fixed-speed brake and no propeller. Count the shaft's share of pump work at the imposed flow. Exclude external pumping and tank conditioning. Track fuel metered, brake work and the three fluid heat rates independently. Sample peak absolute cylinder pressure separately from manifold pressure. Never substitute liner bulk temperature for a head thermocouple or a rating for a dynamometer reading.
- Run the full double-precision solver on the 25 mm mesh. Use 2,223 equal steps per 720° cycle and cooling updates every 2 ms or at cycle end. Start with motored charges. During 32 settling cycles, accelerate the metal equilibrium calculation using half of the previous lap's stored power divided by conductance, capped at ±30 K. Account for the applied conditioning heat separately. Use the next three complete cycles with fixed controls and no added heat. Record lap means, then average the three equal intervals.
- Require less than or equal to 0.5% change per cycle in fuel, brake power, three fluid heat rates, peak pressure and manifold conditions. Stored thermal power must be below 1% of the combined fluid heat rates. Changes in total gas and liquid inventory and the fuel film must each be below 1% of metered fuel mass. Reject thermal imbalance of 10⁻⁶ J or more.
- Set an engineering screen of 3% of the observed magnitude for independent pressure, power and fuel using the [existing numerical budget](petrol-combustion.md). Allow 6% for heat, assigning one 3% budget each to flow and specific enthalpy rise. These screens do not estimate experimental uncertainty. Never expand them after seeing the results. Keep unavailable quantities, incompatible locations, unspecified intervals, controls and unverified inputs out of any validation pass. A diagnostic difference alone cannot qualify the engine.

## Thermal boundaries

Use the engine pump's linear head curve at the selected flow with a lower limit of zero head. An auxiliary pump supplies additional head. Use the midpoint of block inlet and outlet temperatures in the jacket balance. If the flow heat capacity rate is C and the outlet temperature is To, solve for Q in the equation Q = pump power + Σ Gᵢ (Tᵢ − To + Q/(2C)). The conductances integrate each metal capacity over the cooling interval. Reject flows outside this approximation's range. The external oil circuit returns conditioned oil to the gallery. The two delivery walls exchange heat with the controlled charge cooling circuit. Each fluid leaves through its own heat exchanger.

The installation represents controlled boundaries. It retains the drawing's estimated liquid properties, individual exhaust paths, bulk coolant distribution and mixed delivery volumes. The 12-inch laboratory headers, partial exhaust water jackets and local temperature gradients around the valves are unresolved. The source specifies a 30% glycol mixture, Navy 1120 oil and AN-F-28 fuel. No measured property curves for those specific test fluids are supplied to this model. These discrepancies limit what the comparison can establish.

## Freeze

[Candidate manifest](candidate.tsv) covers both stock drawings, any companion inputs, local model sources and the replay harness. Use the Release x64 MSVC build. Verify the manifest before rebuilding and comparing. Never update a manifest to make an existing score pass. A changed candidate needs a new data split.

```powershell
tests/Test-EngineCandidate.ps1
cmake --build build --config Release --target engine_replay_tests
ctest --test-dir build -C Release -R '^engine_replay$' --output-on-failure
build/Release/engine_replay_tests.exe engines --naca-bench > build/bench-run.tsv
```
