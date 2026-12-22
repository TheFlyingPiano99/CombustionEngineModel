# Packard Merlin V-1650-7

Choose **Desk → Load Engine** and open [packard-v1650-7.xml](../../engines/packard-v1650-7.xml), cycle to it, or use `--engine packard-v1650-7`. This is the US -7, not the -3, the British Merlin 69, or the generic V12. Hold **Shift** when loading to inspect seven original plates. Their page numbers refer to the original scans, not the shorter extracts.

Start in low gear with fuel, the starter supply and both magnetos on. Wind the stand's inertia starter, engage, then release when it catches. The two-stage supercharger is permanently driven. **H** changes between moderate and full supercharge; there is no neutral. The governor defaults to 3,000 crank RPM. Open the radiator as the engine warms. The coolant plate shows the lower of the two liquid levels and refills both circuits.

## Drawing and data register

- [NACA RM E8C01, 20 September 1948](https://ntrs.nasa.gov/api/citations/19930085389/downloads/19930085389.pdf) · [local extract](packard-v1650-7.pdf). Povolny, Bogdan and Chelko tested two production -7 engines. Scan p. 4 specifies 5.4 × 6 in, 6:1, 12 and 10.1 in impellers, 5.802 and 7.349 drive ratios, 43° overlap and simultaneous dual ignition advancing from 29° to approximately 45° BTDC by half throttle. Scan pp. 5–7 describe the circuits. Figures 1–6 (pp. 32, 34–37) show the test installation, coolant branch tubes and head flow, oil return, and separate supercharger cooling. The test stand's water-jacketed exhaust collectors are **not** the aircraft exhausts.
- [Royal Canadian Air Force EO 10A-20A-2, Description and Maintenance Instructions, Packard Merlin V1650-3,-7](https://www.scribd.com/document/347666343/Packard-Merlin-Engine-rcaf-01). Section II, fig. 7 and paras. 1–3, 18–21, 24–26: bank arrangement, 14 long studs per bank, four valves per cylinder, wheelcase magnetos, gear train, cooling and induction. Figures 33–36 give a 21-tooth pinion and 44-tooth wheel. The simulation uses **44/21 crank turns per propeller turn**; the reported .479 speed multiplier differs slightly from the tooth count (.47727). The 21/50 set belongs to other variants. Drive entries in the reference refer to fig. 36, not a NACA page.
- [USAAF AN 01-60JE-1, P-51D-5](https://www.wwiiaircraftperformance.org/mustang/P-51D-manual-5april44.pdf#page=34) · [local extract](packard-v1650-7-ratings.pdf). Figure 28, printed p. 30, sets the sea-level takeoff target: 3,000 RPM, 61 inHg absolute, 1,490 bhp in low gear. The 1,720 bhp emergency point is at 6,200 ft and 67 inHg, not sea-level takeoff. The oil and fuel operating limits in the reference come from this chart.
- [AAF P-51D 44-15342 flight test](https://www.wwiiaircraftperformance.org/mustang/p51d-15342.html), installation description: PD-18-A1 injection carburetor, wet compression in both stages, and a four-blade Hamilton Standard K6523A-24. [P-51B 43-24777 test](https://www.wwiiaircraftperformance.org/mustang/p51b-24777.html) gives the 11 ft 2 in installation diameter. The stand uses a [NACA duralumin blade](../propellers/README.md) at that diameter, **not** a digitized Hamilton blade.
- [Merlin family engine data](https://airpages.ru/eng/mt/merlin02.shtml) supplies the firing sequence and early 31°/52° and 72°/12° valve events. These give the measured 43° overlap but are not independent proof of this engine's exact cam profiles. The -7 NACA ignition schedule takes precedence over British magneto timing. [General Packard dimensions and photos](https://cyberaerobreton.fr/moteur/pdf-anglais/v1650.pdf) are secondary visual references.

## What runs

The document uses ordinary version-1 fields. The name is not a physics switch. Cylinder numbers 1–6 denote A, 7–12 denote B. From the propeller end the paired stations run 1 to 6. The firing sequence is **1A 6B 4A 3B 2A 5B 6A 1B 3A 4B 5A 2B**. Each pair shares a throw; `forkBank` selects which eye straddles the other. Each poppet has a gas connection and cam. The two distributor circuits and 24 routed `ignitionLeads` follow the same cylinder identifiers. Changing the throttle moves both the breaker and plug windows.

The `permanentDrive` blower retains two gears. The density-compensated carburettor estimates metering by air mass; a pressure feedback servo can close the butterfly but cannot add pressure. The `chargeCooling` system takes heat from the interstage and delivery volume walls, drives its own pump and radiator and vents at 20 psi gauge. Its `coolingLoop` polyline shows the serial path in X-ray. The main 30 psi steam-separating circuit feeds six parallel jacket branches on each bank and collects at the front. Main pump displacement corresponds to about 190 US gal/min free flow at 3,000 RPM, the midpoint of the NACA installation estimate; the network still imposes losses.

## Accuracy and limits

This is a running engineering reconstruction, not manufacturing geometry. No complete revision-matched set of dimensioned production drawings was available. The [AirCorps drawing catalog](https://app.aircorpslibrary.com/aircraft/packard-v-1650) is a lead for further work, not a source of dimensions used here.

- Estimated: 162.2 mm cylinder pitch, 259.08 mm rod centres, 6 mm reduction gear module, journal widths, port areas, valve lifts, pump and accessory locations, case profiles, cable bends and clamps. Fork and blade rods have distinct meshes but do not solve independent bearing-shell deformation.
- The workshop power cart, starter, battery, radiators, tank volumes and auxiliary pumps are stand equipment. Ignition leads show plug discharge, not simulated cable capacitance. Pump curves, magneto voltage, thermal conductances, inertias, fuel jets, blower efficiency and governor response are estimates. Oil scavenging is a combined return, not three separately resolved pump stages. The charge cooler has a lumped thermal circuit, not a second branched pressure solver.
- The governor, ignition, fuel, boost and heat flows are simulated; no rating is imposed on the shaft. The stand does not reproduce aircraft ram recovery, automatic altitude gear change, an exact PD-18 fuel schedule, or a full propeller performance map.

## Release stand check

Using the saved assembly at its initial air and fluid conditions, low blower, mixture 0.8, 3,000 RPM governor and stand propeller, integrate at 50 kHz. Enable power, pumps and both magnetos, wind for 10 s, engage for 1 s, release, and move the lever from 13% to 35% at second 2, 65% at second 4 and 91% at second 7 (time from engagement). Average seconds 13–16 after engagement. No CFD field or dyno speed clamp was used.

| Quantity | Simulated | USAAF takeoff reference |
| --- | ---: | ---: |
| Crank speed | 3,000.5 RPM | 3,000 RPM |
| Manifold absolute pressure | 203.7 kPa (60.2 inHg) | 206.6 kPa (61 inHg) |
| Power | 1,121 kW absorbed by the propeller | 1,111 kW brake power |
| Fuel | 339 kg/h (124 US gal/h at the model's 720 kg/m³) | 161 US gal/h |
| Gallery pressure | 480 kPa (69.7 psi) | 70–80 psi operating |

This short calibration run is not an independent power-curve validation. The propeller load and brake rating are not identical measurement points. The charge circuit received about 43 kW near the end. Fuel use is roughly 23% below the chart and the governor briefly overshot 3,000 RPM during acceleration. The test does not establish steady-state cooling, high-altitude or emergency-power accuracy.
