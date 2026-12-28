# Predictive OM 352 road tests

This report covers the original fixed 20 µs road implementation.
For current results see [automatic tick scaling](tick-scaling.md).

The [road candidate](road-candidate.tsv) connects the cold OM 352 to the
truck's existing chassis, manual gearbox controls, suspension and tyre
contacts. Ordinary driving still uses legacy physics. The predictive
installation keeps the original unstepped assembly for drawing geometry
and mass properties. Both tests check that its simulation time stays zero.

## Load exchange

The [road drive](../../src/car/predictive_drive.hpp) owns the installed
drawing with its silencers and wiring. Each 2 ms chassis step advances
100 full 20 µs float ticks. The coupled engine stays on the original mesh.
The same solver handles ignition off and compression during a tow. Output
speed drives the differentials. In neutral the free output retains its own
speed. Locking the clutch conserves generalized angular momentum, reflecting
output inertia through the square of the signed gear ratio.

Each tick computes the change in piston momentum along each bank axis using
the slider velocity and piston mass. Axial cylinder positions give pitching
and yawing moments. Roll uses the crank and output shaft angular momenta
at their actual speeds. Wheel and brake torque enter the external balance.
Clutch torques act internally. The implicit spring and damper use the layout
mass and inertia and the drawing's mount frequency and damping. The chassis
receives integrated force and moment about the mount origin. The 3D block
pose follows the same integration. Chassis weight already includes the
engine. The model omits flexible crankshaft modes and individual gearbox
gear inertias beyond the existing lumped drivetrain.

## Starting and numerical checks

The direct starter draws current from the installed battery and wiring,
with ground power disconnected. Its torque follows the drawing's motor
curve and calculated terminal voltage. The starter control releases above
450 rpm. The test holds the fuel stop through the first 720° of cranking,
then enables the normal injection rack. I chose this procedure for the road
test. The pump delay has not been measured. Immediate injection during the initial slow
compression left unburned fuel in a charge that cooled below the mixture
model's 200 K range. That procedure remains unresolved. No temperature
floor or supplied crank speed is used.

During slow cranking, accumulated float rounding let the fresh tracer reach
1.000015 times the species mass. Completed float transfers now remove only
upper overshoot within the existing tolerance. Species, gas energy and
momentum are unchanged by this correction. The separate unloaded float
start reached 684.067 rpm at 550 ms, compared with 684.069 rpm previously.

A stationary tow also exposed a negative energy of about −2.9 × 10⁻¹⁸ J
from cancellation of opposing cylinder work. At speeds whose squared
magnitude in rad²/s² is no larger than double machine epsilon, both before
and after the predicted step, the shaft integrates torque directly. The
ordinary work balance handles larger movements and reversals.

The shared tracer correction changed the 72 ms float flight outputs
slightly. Across 144 records, maximum absolute changes from the previous
default were 0.00036 rpm, 0.00490 mg metered fuel and 0.00061 J absorbed
work per record. For fixed full float the corresponding bounds were
0.00027 rpm, 0.00257 mg and 0.00023 J. The strict comparison with the
earlier default first differed in absorbed work at record 28 (zero based).
Two new default runs agreed at printed precision, excluding timing and
presentation counters. Full double matched its historical reference.
These checks do not establish drift over longer runs.

## Flat-road tests

These are simulated outputs under prescribed inputs. The truck starts
from rest on level pavement. The powered run requests the starter until
1.8 s, releases the parking brake and selects first at 2 s, then holds
75% pedal through 3 s. The tow applies a horizontal 12 kN force at the
front tow eye for 0.8 s with no driver, ignition off, third gear selected
and clutch engaged. The two runs use independent cold assemblies.

| Case | Ticks | Final rpm | Speed m/s | Travel m | Tank draw g | Output work J |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Drive | 150,000 | 1,947 | 2.549 | 1.366 | 2.777 | 7,900 |
| Tow | 40,000 | 438 | 2.228 | 0.902 | 0 | −2,983 |

The negative work means the wheels supplied energy. The tow metered
zero fuel and kept the clutch locked. In a separate first-gear trial the
same pull moved the truck about 0.16 m while the crank rocked back against
compression. It did not sustain forward rotation. Third gear reduces the
engine resistance reflected at the wheels. The front eye is used in the
reported third-gear run. Neither pull is a measured winch rating.

The test also checks the roll impulse from a 240 N·m input over one 20 µs
step at a 3:1 ratio. It compares applied impulse with the sum of crank,
output shaft and block angular momentum and transmitted mount impulse.
The tolerance is 10⁻⁹ N·m·s.

## Active-world measurement

The [48 s Vulkan diagnostic](predictive-road-world.csv) ran on a Ryzen 5
6600H with MSVC x64 Release. The hidden window exercised the same live
terrain, traffic, airflow and muted audio device as the [legacy baseline](physics-baseline.md).
The V12 stand still used legacy physics. At 20 s wall time the script took
control of the truck and used its simulation clock for cranking and shifting.
The host applied the brakes at 42 s wall time and injected a stall after
44 s. No concurrent build or test ran during the capture.

| Window | Wall s | Simulated s | Frame p95 / p99 ms | Peak backlog s | Audio underruns |
| --- | ---: | ---: | ---: | ---: | ---: |
| Legacy stand, 8–19 s | 10.984 | 5.300 | 113.88 / 145.30 | 10.661 | 30 |
| Predictive road, 26–41 s | 14.466 | 2.144 | 590.13 / 605.79 | 17.615 | 38 |

The truck processed 221,700 engine ticks over the complete run. All 72 duct
cells stayed active. Peak speed was 3.12 m/s. During the measured road
window the tank supplied 3.873 g of fuel and the shaft delivered 12.29 kJ.
The signed roll impulse was −903.64 N·m·s. Mean engine time was 88.72 µs
per 20 µs tick. The clock discarded no time and finished with 23.84 s of
backlog. This fails the real-time target.

The trace checker rejects changes in solver identity, mesh size, skipped
time or engine clock. It rejected a legacy trace and a mixed copy with
only the final solver label changed. The displayed traffic count peaked
at 677. The active-world run covered driving only. The tow used a prescribed
force in the headless scene test. The complete road qualification still
requires an integrated tow, repeatable world and full timing protocol.

## Reproduce

To reproduce the historical build in a separate clean copy, apply
`git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-driving.patch`, then
`git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-gpu.patch`, then
`git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-pacing.patch`, then
`git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-live.patch`, then
`git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-stalls.patch`, then
`git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-latency.patch`, then
`git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-worker.patch`, then
`git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-single.patch`, then
`git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-tick.patch` followed by
`git -c core.autocrlf=false apply --no-index --ignore-space-change docs/engines/reproduce-road.patch` and
use `tests/Test-EngineCandidate.ps1 -Road` in place of the first command.
Use PowerShell 7 from the project root and an x64 Release build. Run the
hidden Vulkan diagnostic separately from other tests and builds.

```powershell
tests/Test-EngineCandidate.ps1
cmake --build build --config Release --target engine_scene_tests engine_replay_tests CombustionEngineModel
build/Release/engine_scene_tests.exe engines --predictive-road
ctest --test-dir build -C Release --output-on-failure
build/Release/CombustionEngineModel.exe --engine-road-predictive > build/road-world.csv
tests/Measure-EngineBaseline.ps1 -Path build/road-world.csv -PredictiveRoad
```
