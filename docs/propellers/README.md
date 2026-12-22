# Propeller drawing register

On the **Desk → Propeller** page, use **Blade type** to select a drawing. This fits the blade to the current disc diameter, restores its source material, chord scale and reference setting, and leaves blade count, hub, spinner and reduction alone. **Use drawing diameter** changes the disc to the original size. Before applying, **Restore fitted size** reverses that change. The scale below the front view is installed diameter divided by drawing diameter. A 1:1 diameter does not guarantee original pitch, hardware or blade count.

**Blade count** accepts 2–8. Select **Fixed** or **Variable** under **Hub control**. A fixed wooden prop can use a laminated one-piece centre or separate sockets; click the mounting button to switch. A variable hub always uses independent roots. **Spinner shape** changes the fairing without changing the blades. **None** exposes the hardware. **Apply & Return** preserves engine state; changing disc diameter starts a new CFD wake. A much larger disc may overload a small engine or extend outside its stand.

## Source drawings

All four reference propellers were tested with two blades. The table gives *drawing dimensions*, not measurements of the workshop installation. The local PDFs reproduce the selected original sheets, in source order. Page numbers below refer to the full NASA scans.

| Desk label / XML | Diameter | Reference setting | Source |
| --- | ---: | --- | --- |
| VE-7 B′ / `navyB` | 102 in (2.5908 m) | P/D 0.6, 14.40° at 75% R | [NACA TR 301](https://ntrs.nasa.gov/citations/19930091370), fig. 3 |
| VE-7 I / `navyI` | 98 in (2.4892 m) | P/D 0.7, 16.60° at 75% R | Same report, fig. 4 |
| VE-7 D′ / `navyD` | 94 in (2.3876 m) | P/D 0.8, 18.83° at 75% R | Same report, fig. 5 |
| 10-(3)(08)-03 / `naca10` | 120 in (3.048 m) | 30° at 75% R, one of the tested settings | [NACA RM L8E11](https://ntrs.nasa.gov/citations/19930085368), table I and fig. 2; [NACA TN 2859](https://ntrs.nasa.gov/citations/19930083637), table II |

### Navy wood blades

[TR 301 drawing sheets and ordinates](19930091370.pdf) — F. E. Weick, *Full Scale Tests of Wood Propellers on a VE-7 Airplane in the Propeller Research Tunnel*, 1929. PDF pp. 7–8 and 14. Figures 3–5 dimension the elevation, blade sections, leading edge and central boss. Table I gives upper surface ordinates for six radii and lower ordinates for the inner two. The outer sections have a flat pressure face. The reference blade uses the drawing, not the slightly larger fabric-covered dimensions discussed in the report.

The leading edge crosses the shaft datum near the tip: the tip must sweep back, not simply taper about a straight line. The loft locates each section using the projected offsets on the drawing. The integral boss starts at 9 inches in diameter and 6⅛ inches thick at 1:1, and grows if needed for additional roots. The original specifies wood, not the density or grain of each blank. The simulator uses 650 kg/m³; the grain colour, lamination pattern and fasteners are illustrative.

### Solid duralumin blade

* [RM L8E11 physical description and blade-form drawing](19930085368.pdf), PDF pp. 4, 12, 14. The blade is solid dural, not hollow steel or modern composite. Nine stations from 0.30 to 0.95 R specify chord, design lift coefficient, thickness ratio and twist relative to 0.75 R. Inner and outer extensions at 0.20 and 0.98 R are estimates read from the plotted curves.
* [TN 2859 design description and settings](19930083637.pdf), PDF pp. 11–12, 26, 59. The designation describes a 10-foot propeller with nominal design lift coefficient 0.3, thickness ratio 0.08 and solidity per blade 0.03 at 0.70 R. This is a wind-tunnel design, not an Allison production installation.
* [NASA Memorandum 6-1-59L](https://ntrs.nasa.gov/citations/19980228147), [section table](19980228147.pdf), PDF p. 6. The 16-series profile uses the 16-009 half-thickness scaled by local thickness ratio, and unit-lift mean-line ordinates and slopes scaled by local design lift. Offsets are normal to the mean line. The metal finish and 2,780 kg/m³ density are representative; the scan does not identify a specific alloy temper or paint.

## Fitted workshop loads

| Stock engine | Blade | Fitted diameter | Count | Setting at 75% R | Hub |
| --- | --- | ---: | ---: | ---: | --- |
| [Ford GAA](../../engines/ford-gaa.xml) | I | 2.4892 m | 2 | 16.60° | Fixed |
| [Continental R975-C4](../../engines/continental-r975-c4.xml) | D′ | 2.3876 m | 3 | 18.83° | Fixed |
| [Allison F3R](../../engines/allison-v1710-f3r.xml) | NACA | 3.048 m | 4 | 30° | Variable |
| [Jacobsen](../../engines/jacobsen-ge12b.xml) | B′ | 0.716 m | 2 | 14.40° | Fixed |
| [V8](../../engines/v8.xml) | NACA | 2.1 m | 3 | 18.75° | Variable |
| [V12](../../engines/v12.xml) | NACA | 3.3 m | 4 | 29.99° | Variable |
| [50 cc](../../engines/two-stroke.xml) | B′ | 0.56 m | 2 | 9.87° | Fixed |

These are interchangeable **test loads**, not claims that a tank or generator used an aircraft propeller. See the [stand results](../engines/README.md#stand-check). Pitch settings are design values before governor action. The Navy drawing pitch ratios are nominal: interpolating the section angles at 75% R does not give exactly the same number as a constant-pitch helix.

## How the drawing becomes a working blade

The [station and ordinate tables](../../src/layout/propeller_drawings.hpp) are shared by the [loft and section sampler](../../src/layout/propeller_geometry.hpp), [3D renderer](../../src/render/engine_scene.cpp), [desk](../../src/ui/gui.cpp) and [blade-element model](../../src/mechanics/propeller.hpp). The XML selects the shared drawing by name. Old standard, paddle, tapered and thick profiles remain available.

* At a given radius fraction interpolate the drawing, scale the chord by installed diameter / drawing diameter, then apply any explicit chord multiplier. Changing design pitch adds a uniform angular offset relative to the 75% station. The live actuator adds a second collective offset. Neither operation overwrites local twist.
* The solver uses local chord, thickness and angle to compute annular forces for the CFD exchange. The section polar is still an engineering approximation, not measured performance maps for each airfoil. The program integrates cross-sectional area to estimate blade mass and integrates radius squared against mass for polar inertia. Count multiplies both. The hub and shaft have a separate inertia.
* Intermediate stations, the root below the first dimensioned foil, round tip closure, thin trailing edges and the transition to the common mounting are reconstructed. The mass model extends the innermost section to 0.10 R rather than modelling the exact hidden ferrule geometry. The universal pitch mechanism, fasteners, spinner and other hub adaptations are not historical production drawings. Custom combinations are simulation experiments, not flight-rated configurations.
