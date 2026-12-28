# Physical inputs on a cold drawing

The resolver runs at assembly. It uses component indices from the assembly and
the stamped number of each cylinder. Resizing a drawing resolves the dependency
graph again. Screen coordinates, pipe artwork, gauge ranges and historical
plates never supply measurements.

## Resolution rules

Use the design dimensions for bore, stroke, rod ratio, compression and piston
mass. A matching observation can supply evidence. A subsequent change of value
invalidates that evidence. Edit those dimensions on the design itself. A
conflicting second override is an error. For cam diameter and lift the original
cam values apply unless an explicit override replaces them. Every supplied
optional dimension replaces its estimate, including valid zeroes. A blank
source cannot qualify a measured or documented value. User-defined inputs and
estimates remain unverified. Derived results require support for every parent.

The stored units must match the SI unit below, with alternatives mm or in for m,
mm2 for m2 and g for kg. Ratios use `1`. All lengths are positive except signed
plug coordinates, nonnegative plug depth and nonnegative roughness. A sourced
measurement supersedes an estimate with the same ID in either order. Other
conflicts, unknown component IDs, incompatible units and impossible dimensions
prevent assembly. The resolver never saves a computed value over the source.

## Exploratory construction assumptions

These are provisional sizing assumptions for incomplete drawings. They provide
no measurement evidence. Override them with part data before comparison.

| Input | Default and dependencies |
|---|---|
| Piston area, displacement and clearance | π bore²/4, area × stroke × cylinder count, and area × stroke / (compression − 1) per cylinder |
| Duct length | Matching model-space route length in metres, otherwise three bores per candidate passage |
| Inlet area | Matching route bore. Without a matching route, use port area at a cam or one quarter of piston area elsewhere. Instantaneous valve opening does not size a runner. |
| Outlet area and volume | Integrate the complete bore profile when supplied. Otherwise use a linear area taper, uniform by default. |
| Wall thickness and roughness | 2 mm tube wall, 0.05 mm surface roughness |
| Port area | Circular section of valve diameter |
| Missing valve lift | 20% of valve diameter. An explicit zero lift is invalid. |
| Chamber head surface | Flat face equal to piston area |
| Plug X, Y, depth | Flush tips on the cylinder-local X axis, one per circuit at the midpoints of equal divisions of the middle half of the bore. Depth increases toward the crown. |
| Liner material | Iron estimate of 7200 kg/m3, 460 J/(kg K), 45 W/(m K) |
| Ring width, journal radius, radial clearance | 2% of bore, 25% of stroke and 0.1% of journal radius respectively |

The legacy assembly uses resolved valve diameter and lift. Candidate duct
dimensions do not add gas inventory to that assembly. The legacy model does
not use plug offsets, liner data or detailed loss inputs for its predictions.

## Shared intake and exhaust volumes

The [V12](../../engines/v12.xml) assigns 12 L to intake volume 2. That is
the total space represented by this part of the old model. Its twelve
40 mm branches each have an estimated centreline length of 195.69 mm.
Their combined volume is 12 × π × (0.020 m)² × 0.19569 m ≈ 2.951 L.
The remaining 9.049 L belongs to the common intake. These are construction
estimates. Neither number is the engine's swept displacement.
For the scene, scale the unmeasured common trunk areas together to contain
that remainder, keeping their centreline paths and relative bores. This
preserves the shared capacity when a single runner changes. This calculation
integrates the tube sections and neglects local junction overlaps.

The initial estimate uses the cold drawing's metre-based route, never a
screen measurement. Match by volume and role in drawing order, separating
narrow branches from wider trunks. Parallel valves on a cylinder use the
first passage's runner. A shared connection without a unique branch group
stays lumped. Explicit physical dimensions supersede route estimates.
The 3D scene uses the resolved bore plus wall thickness on each side.
Length edits bow the centreline between fixed ports. A bend is a routing
estimate, without a guarantee of clearance from neighbouring hardware.

The predictive network partitions gas, energy and fresh tracer in proportion
to volume at assembly. The crankcase retains its full piston travel.
Intakes, crankcases and incomplete groups still reject branches that use
all the available space. The legacy path retains the original XML capacities.

### Exhaust capacity from the complete profile

For complete exhaust groups the tube geometry takes precedence over
the old lumped capacity. The following stock groups illustrate why. Integrate
each centreline segment of length L and end diameters a and b as a frustum
with volume π L (a² + ab + b²) / 12. Sum exhaust paths by gas volume ID.
No allowance for an additional collector appears in these tube totals.

| Drawing | Gas volume ID | Stored volume, L | Drawn tubes, L |
|---|---:|---:|---:|
| Two-stroke | 0 | 0.500 | 0.653561 |
| Canal launch | 0 | 0.500 | 0.653561 |
| Continental R-975-C4 | 0 | 4.000 | 5.235331 |
| Continental R-975-C4 | 1 | 4.000 | 4.188265 |

Each Continental stub vents directly to air. Split the drawing's aggregate
outlet restriction by exit area and retain its discharge coefficient.
The two-stroke and canal launch both use the same nine stations with
diameters of 16, 22, 24, 26, 28, 68, 68, 24 and 14 mm. Neither arrangement
has a separate collector. The OM 352 has distinct collectors. Its two
groups contain 1.553813 and 2.500539 L including 0.954969 and 1.703133 L
of collector volume respectively.

The [resolver](../../src/editor/resolve_physics.inl) counts each branch
once, including branches shared by parallel valves. The predictive model
initializes this capacity at the XML density, composition and temperature.
It replaces the original inventory. The same [station profile](../../src/engine/duct_profile.hpp)
drives the scene, mass calculation and the integral over each gas cell.
Length edits preserve fractional station locations and both sockets.
End bore edits preserve the intermediate bores. These model-space dimensions
remain estimates for strict qualification. The original XML stays unchanged.

## Premix oil and bearings

The resolver reads optional observations from `inputs/<drawing filename>`
next to the legacy engine files. The assembly name must match. Copies
saved through the editor embed those fields in the drawing. A sourced
measurement replaces an estimate for the same quantity and component.
The resolver accepts kinematic viscosity in cSt or mm²/s and temperatures
in degrees Celsius using the XML unit `degC`. Internally it uses m²/s
and kelvin. The editor keeps each field's origin and dependencies visible.

The [Jacobsen input file](../../engines/inputs/jacobsen-ge12b.xml) carries
the 16 to 1 gasoline-to-oil volume ratio and SAE 10 grade from
[TM 11-945, scan page 20](jacobsen-ge12b.pdf#page=7).
The manual gives no viscosity curve for the actual batch. The exploratory
proxy uses 31.71 and 5.34 cSt at 40 and 100 °C from
[Exol Classic Monogrades, 10W column](https://www.exol-lubricants.com/wp-content/uploads/2022/08/Classic-Monogrades.pdf#page=1).
The density estimate of 881 kg/m³ approximates its listed specific gravity
of 0.881 with water at 1000 kg/m³. The substitute has no claim to be the
wartime lubricant.

For unidentified two-stroke oils the exploratory curve uses 55 and
8.8 cSt at the same temperatures and 867 kg/m³ at 15 °C from
[Mobil Extra 2T](https://www.mobil.com/en/sap/our-products/products/mobil-extra-2t).
The 50 to 1 volume ratio is a placeholder for synthetic drawings with
no premix specification, based on a [two-stroke example](https://us-support.husqvarna.com/en/petrol-chainsaw/Ratio-of-fuel-mix-e07f).
These inputs are simulation assumptions only. Neither product sheet
identifies oil in a particular engine. Product substitutions and the
constant-density conversion from kinematic to dynamic viscosity remain
estimates. The 150 K Vogel constant and 2000 J/(kg K) specific heat
come from the existing oil model.

The bearing metal inherits estimated liner density, specific heat and
conductivity until replaced. Journal length defaults to one radius.
For N cylinders the model uses N rod journals and N+1 mains. Given
radius r, length L and radial clearance g, each bearing has solid volume
πr²L and film volume πg(2r+g)L. Heat capacity sums each volume times
its density and specific heat. The estimated axial heat path to the
crankcase is half a journal long, with conductance 2kπr²/L per bearing.
An observation can directly replace the effective conductance or capacity.
Initial journal temperature defaults to the crankcase wall temperature.
Case capacity, case-to-air conductance and case gas exchange rate start
from the crankcase volume in the drawing. These fields are all editable.

Bearing temperature, casing temperature and frictional heating evolve
in [the simulation](thermal-feedback.md). Neither a calculated temperature
nor a match to a shaft rating establishes a measured clearance, oil
grade or contact conductance.

## Editing a version-1 drawing

Open a copy of [the V8](../../engines/v8.xml) on the desk. In **Physical inputs**
use the input arrows to reach **duct length 0**. Its initial estimate is
0.3429 m. The edit arrows change the SI value by 5% with a small minimum step
near zero. An edit rebuilds the cold engine. **Restore loaded value** removes
the edit or restores the original entry. Save under a new name. Reopen to
inspect the override and its source. Unedited estimates recalculate on load.

Select **Review strict inputs**. The arrows beside **Exploratory** jump between
unverified entries. **Uses** cycles through a calculation's parents. Inspect the
named inputs to follow their sources. Long sources have page arrows. Changing
review mode has no effect on engine state. To provide evidence, record the
observed value, unit, origin and citation in the saved XML and reload. Only cite
a source that supports this component under the recorded conditions. Eligibility
for comparison does not imply that observed performance agrees with predictions.

The optional `physical` element goes directly inside `assembly`. The outer
`engine` stays version 1. Leave its sibling `measuredAssembly` untouched.
For example, the following replaces the length estimate for passage zero with
a 310 mm trial dimension. It remains unverified.

```xml
<physical version="1">
  <inputs>
    <item>
      <value value="310" unit="mm" origin="userDefined" source="trial runner" overrideValue="true">
        <id quantity="ductLength" component="0" slot="0" />
      </value>
    </item>
  </inputs>
</physical>
```

Use the exact [quantity and origin names](../../src/editor/physical_input.hpp).
Use zero-based passage indices for duct properties, cam indices for valve and
port data, and stamped cylinder numbers for heads and plugs. Plug slots are
zero-based magneto indices. Other slots and global component IDs are zero.
Supply one entry per ID. The loader accepts `measured`, `documented`,
`estimated` and `userDefined` inputs. The resolver alone creates `derived`
values. Omit a cam's `lift_m` attribute for the estimate. Older drawings with
no extension keep their original required fields and historical inspection.

## Geometry check

Run `build/Release/engine_document_tests.exe engines --physical` from the
project root. Each geometry row gives the engine name, peak absolute volume
error divided by swept volume, peak absolute opening error divided by throat
area, cold assembly in µs and mean µs per legacy tick. Sample all 2048 interval
midpoints plus both sides of wrap against direct double-precision geometry.
Limits are 5e-6 and 0.003 respectively. Clipping the valve curtain at the
throat introduces a kink, hence the separate area budget.

In the 2026-12-27 Windows Release run all 14 drawings passed. Maximum errors
were 1.016e-6 for volume and 0.000805 for valve area. With a concurrent
application build, assembly / tick times were 28.8 ms / 15.1 µs for the
single, 79.0 ms / 49.0 µs for the OM 352 and 207.9 ms / 45.5 µs for the V12.
These are elapsed costs for one assembly and 2000 steps of 20 µs starting at
160 rad/s. They include contention and exclude XML parsing. The legacy tick
still uses direct geometry during migration.
