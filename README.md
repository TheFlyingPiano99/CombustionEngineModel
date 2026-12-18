# Combustion Engine Model

An interactive engine test stand with a vintage instrument panel, a Vulkan cutaway, and a simulated propeller slipstream. The same running engine drives the gauges, exhaust sound, moving parts, and flow visualizations. These are exploratory simulation models, not validated replicas or predictions of real aircraft performance.

| Engine | Configuration | Test-stand equipment |
| --- | --- | --- |
| V8 | 8.2 L liquid-cooled four-stroke; Curtiss OX-5 size reference | Direct-drive variable-pitch propeller, inertia starter |
| V12 | 27 L liquid-cooled four-stroke; Merlin size reference | Reduction gear, variable-pitch propeller, inertia starter, selectable two-stage supercharger |
| Two-stroke | 50 cc air-cooled single | Fixed-pitch wooden propeller, small inertia starter, premix lubrication |

## Running the stand

The simulator opens with the V8 cold, ignition and electrics off, and the throttle slightly open. Use the dashboard's nameplate arrows or **E / Shift+E** to change engines, or launch with `--engine v8`, `--engine v12`, or `--engine two-stroke`.

1. Open **ELECTRIC**, connect the battery or ground power, and enable the starter and instruments.
2. Turn on the magnetos (**M**). Hold **S** to wind the starter flywheel, then hold **D** to engage it and crank.
3. Adjust **THROTTLE** and **MIXTURE** as the engine catches. On liquid-cooled engines, use **COOLANT** to send flow through the radiators as the engine warms. Watch the oil pressure, cylinder-head temperature, and coolant flow.
4. Use **PLOTS** to watch trends, **Space** to pause, and **R** to reset. **OVERSPEED** warns without cutting ignition.

The dashboard shows crankshaft and propeller RPM, manifold pressure, propeller power, fuel flow, air/fuel ratio, temperatures, and fuel reserve. Switching **INSTRUMENTS** off zeroes only the powered gauges; the tachometer and pressure and temperature gauges remain available. The pitch and gear controls change the propeller load, not just how fast it appears to turn.

In the 3D view, drag to orbit, scroll to zoom, and press **X** for a cutaway. Isolate groups to follow a circuit or watch the pistons, valves, shafts, and gears. Exhaust metal changes color as it heats, and flame bursts require combustion in gas flowing out of the exhaust. The **EDITOR** can inspect and change the layout; invalid plumbing arrangements are rejected.

In **EDITOR**, the dashboard dials give way to a force-directed schematic and a component inspector. Connected hardware clusters together instead of occupying fixed rows. Left-drag a card to move it, or right-click it and type a new label. **Enter** saves the label, **Esc** cancels, and saving a blank label restores the original. Positions and labels are kept separately for each engine until you close the app; they do not change the simulated hardware. Scroll or middle-drag to pan; use **Shift + scroll** to move sideways. Select a component in either view to highlight it in both. The subsystem buttons filter both views and rearrange the cards you haven't moved.

**Reset Design** also clears the current engine's custom labels and positions. The oil gallery appears as faint passages in X-ray, joining the oil lines to their modeled drains and, on wet-sump engines, to the sump. Its position, span, and bore follow the connected pipe ends and sump geometry when the layout changes. It has no separate 3D selection target, but you can move and rename its schematic card.

The editor toolbox adds simulated hardware. **Add 60 W Load** places a resistive accessory; use **Connect Wire** and choose pin A or B on each electrical card. **Add Oil Cooler** and **Add Radiator** ask for two pipe cards and add the exchanger and both connecting pipes together, so an incomplete branch never reaches the running simulation. A wire or pipe has no fixed flow direction; its inspector lists the connected endpoints. **Reset Design** removes toolbox additions.

Every schematic card has a pictogram for its component type, including circuit junctions. Shared hardware such as pumps, generators, valves, and switches uses the same pictograms and 3D models across engines, with each engine retaining its own dimensions and operating parameters. Bands follow gas, fuel, oil, coolant, and electrical current along right-angle connectors; stationary bands indicate no net movement. Unmarked links show mechanical or shared-volume connections.

## Engine and systems

### Air, fuel, and combustion

The throttle controls airflow; the carburettor meters fuel according to airflow and mixture setting. The V12 can drive a two-stage supercharger, which raises charge pressure at the cost of shaft power. The four-stroke engines time intake and exhaust with cam-driven valves. The two-stroke uses a reed intake, crankcase scavenging, and a head exhaust valve. Cylinder pressure comes from compression, heat transfer, fuel phase change, combustion, and gas exchange. Combustion consumes available oxygen, and a hot enough charge can autoignite.

```mermaid
flowchart LR
    Air[Ambient air] --> Carb[Throttle and carburettor]
    Tank[Vented fuel tank] --> MP[Mechanical pump and check valve]
    Tank --> BP[Electric boost branch on V8/V12]
    MP --> Bowl[Float needle and bowl]
    BP --> Bowl
    Bowl --> Carb
    Carb --> Intake[Intake or two-stroke crankcase]
    Intake --> Cyl[Cylinders]
    Cyl --> Exhaust[Exhaust outlets]
```

The fuel circuit is a one-way feed, not a return loop. A full bowl closes the float needle and stops delivery; stored fuel can still feed the engine. In X-ray, flow rings stop in place when flow stops.

### Lubrication and liquid cooling

Oil lubricates journals and piston contact surfaces, carries heat away, and returns for recirculation. The V8 and V12 have oil and coolant plumbing; the two-stroke uses premix and cooling fins instead. Both liquid circuits balance pressure around closed paths and conserve flow at junctions. Dead ends can be pressurized but cannot sustain flow.

```mermaid
flowchart LR
    subgraph Oil
        OT[Oil reservoir] --> OP[Oil pump] --> G[Gallery and bearings]
        G --> OR[Return and cooler plumbing] --> OT
    end
    subgraph Coolant
        CP[Coolant pump] --> J[Cylinder jackets] --> T[Junction]
        T --> B[Bypass] --> CP
        T --> V[Manual radiator valves] --> RAD[Radiator cores] --> CP
    end
```

The **COOLANT** lever opens the radiator paths while progressively closing the bypass. The valves start shut, so a driven pump can circulate coolant through the jackets and bypass without radiator flow. The gauge shows radiator flow in L/min and marks **BOIL** at the modeled boiling point. Vapor reduces jacket heat transfer, hot oil loses film strength, and expanding pistons can contact their liners. The resulting friction can pull RPM down sharply without a programmed overheat shutdown.

### Electrical power

The battery and ground cart supply a DC bus; the V8 and V12 also have an engine-driven generator with a regulator and reverse-current cut-out. Loads have explicit supply and return wires. An open return can leave voltage on a wire without carrying current. The dashboard reports bus voltage, battery charge, generator state, and device current.

```mermaid
flowchart LR
    Battery[Battery master] --> Feed[Supply bus]
    Cart[Ground cart] --> Socket[Ground power socket] --> Feed
    Cart --> Lamp[Hangar lamp]
    Gen[Generator and cut-out] --> Feed
    Feed --> Loads[Starter, instruments and electric pumps]
    Loads --> Return[Wired return bus]
    Return --> Battery
    Return --> Socket
    Return --> Gen
```

The lamp draws from the cart, so it can dim when the connected engine winds the starter. In X-ray, all wires use the same neutral color, including both strands of the cart cable. Moving bands show the direction and strength of the solved current. Oil, coolant, and fuel lines keep distinct colors regardless of flow direction. Magnetos supply ignition separately from the instrument bus.

### Drivetrain, mounts, and sound

Cylinder pressure drives the crank through the connecting rods. Piston mass matters in both directions: the gas accelerates the pistons, and the crank must move and reverse them. The crank and propeller exchange torque through the clutch and gearing. Their changing reaction torque and the reciprocating forces rock the block on damped mounts. The block's mass and moments of inertia reflect its layout. Exhaust pressure pulses drive the engine sound; propwash, blade-tip vortices, the starter, and the supercharger add distinct sounds.

## Aerodynamic simulation

The propeller's blade sections respond to local airflow and blade pitch. Their loads drive the slipstream, and the resulting inflow changes propeller thrust and torque. The fine airflow region around the stand has open boundaries; a coarser field follows the wash through the open-ended hangar. Air loads push on the engine and spinner. Radiator cores let air through while imposing a pressure drop, and airflow through the cores affects heat rejection.

Use **SMOKE** to position the smoke rake and **OBSTACLE** to place a wing or another obstruction in the flow. The rake reveals how the propeller accelerates and twists the air and how the obstruction redirects it. Dust and exhaust also follow the airflow; the exhaust trails thin and fade instead of ending abruptly. The lamp, cables, and individual wall sheets respond to gusts. The airflow is resolved at test-stand scale; the smoke and displayed vortices are qualitative, not wind-tunnel measurements.

```mermaid
flowchart LR
    Pitch[Pitch, gear and shaft speed] --> Prop[Propeller blade loads]
    Prop --> Wash[Slipstream and wake]
    Wash -->|Local inflow| Prop
    Prop -->|Reaction torque| Drive[Drivetrain and mounts]
    Wash --> Rad[Air through radiator cores]
    Rad --> Cooling[Coolant heat rejection]
    Wash --> Scene[Smoke, wing, lamp and hangar]
```

## Simulated performance

Short full-throttle runs with the factory propellers and gearing, 80% mixture, magnetos on, and the V12 blower off. Each engine was spun to 1,200 crankshaft RPM before stepping; the radiator valves were fully open where fitted. The runs used still-air propeller loading without the interactive CFD field. Each point averages one simulated second. These are transient operating points, not rated power, warm endurance results, or flight data.

```mermaid
xychart-beta
    title "Crankshaft speed (top to bottom: two-stroke, V12, V8)"
    x-axis "Simulated second (end of interval)" [1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12]
    y-axis "Crankshaft RPM" 0 --> 7000
    line [3172, 5365, 6044, 6217, 6259, 6269, 6272, 6273, 6273, 6273, 6273, 6273]
    line [1807, 2726, 3261, 3536, 3665, 3725, 3755, 3771, 3780, 3787, 3791, 3794]
    line [1471, 1835, 1997, 2065, 2095, 2111, 2120, 2126, 2131, 2134, 2137, 2139]
```

```mermaid
xychart-beta
    title "Aircraft-engine propeller power (upper: V12; lower: V8)"
    x-axis "Simulated second (end of interval)" [1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12]
    y-axis "Power absorbed by propeller (kW)" 0 --> 900
    line [79.8, 274.6, 491.9, 650.0, 738.8, 783.8, 807.1, 819.9, 827.7, 832.8, 836.6, 839.0]
    line [58.4, 116.6, 153.7, 172.0, 180.7, 185.4, 188.2, 190.0, 191.5, 192.5, 193.4, 194.1]
```

```mermaid
xychart-beta
    title "50 cc two-stroke propeller power"
    x-axis "Simulated second (end of interval)" [1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12]
    y-axis "Power absorbed by propeller (kW)" 0 --> 2.2
    line [0.31, 1.21, 1.74, 1.90, 1.94, 1.95, 1.95, 1.95, 1.95, 1.95, 1.95, 1.95]
```

| Model | Mean crankshaft RPM, seconds 11–12 | Mean propeller power, seconds 11–12 |
| --- | ---: | ---: |
| V8 | 2,139 | 194.11 kW |
| V12 | 3,794 | 838.96 kW |
| Two-stroke | 6,273 | 1.95 kW |

## Build and test

Use a C++23 compiler and CMake 3.20 or newer. The 3D view requires the Vulkan SDK (`glslc`) and a Vulkan-capable driver. CMake uses installed raylib 5.5 or downloads it. If that raylib package does not provide GLFW, install a GLFW 3.3+ CMake package. On Linux, raylib needs the X11 and OpenGL development packages; install ALSA development headers for audio.

```text
cmake -S . -B build
cmake --build build --config Release
ctest --test-dir build -C Release --output-on-failure
```

Set `-DENGINE_VULKAN_VIEW=OFF` to build without the separate Vulkan view. Tests cover thermodynamics, gas exchange, engine dynamics, circuit behavior, and scene data.

## Avatar credits

The default engineer is pixiv's **VRM1_Constraint_Twist_Sample**; **Seed-san** is by VirtualCast, Inc. Both use the [VRM Public License 1.0](https://vrm.dev/licenses/1.0/). **AvatarSample_A** and **AvatarSample_C** are pixiv's VRoid Studio samples, available under [pixiv's sample model conditions](https://vroid.pixiv.help/hc/en-us/articles/4402394424089). You can use **AVATAR** to switch models or drop a `.vrm` file into the 3D window. Check the license before sharing captures with a custom model.
