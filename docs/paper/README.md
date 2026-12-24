# Visibility before filtering

**Surface identity, depth and coverage in a planet-scale vehicle simulator** · 24 December 2026

Graphics systems study of CombustionEngineModel. 20 A4 pages, 18 figures, 6 tables and 63 cited references. Not a claim of peer review or priority.

## Rebuild and reanalyze

Work in this directory (the directory containing [paper.tex](paper.tex)). Three historical captures, a new false-color atlas plate and all plotted data are already included. No simulator, online services or shell escape are needed to compile.

```text
pdflatex -interaction=nonstopmode -halt-on-error paper.tex
pdflatex -interaction=nonstopmode -halt-on-error paper.tex
```

Tested with MiKTeX 25.3, pdfTeX, txfonts, PGFPlots 1.18 compatibility. The entry point lists the required packages. The two-column article uses deliberate page breaks. The compact, linked [reference list](references.tex) is built directly by LaTeX; [literature.bib](literature.bib) is a separate UTF-8 library with the same keys and expanded author lists for reuse. Do not run BibTeX on this layout.

To reproduce the numerical analyses from the included inputs (Node 24, built-ins only), run in this order:

```text
node analyze.mjs
node prisms.mjs
node support.mjs
node support.mjs 256
node planes.mjs
node canopy.mjs
```

The first two scripts regenerate [masks.csv](data/masks.csv) and [prisms.csv](data/prisms.csv). The 128² support run rewrites [support.csv](data/support.csv) and [aspect.csv](data/aspect.csv); the 256² convergence run only prints results. [planes.mjs](planes.mjs) reads the 128² poses and rewrites [planes.csv](data/planes.csv). The last command prints canopy and season statistics without replacing the plate. None of these commands times the GPU. Tables in the paper use rounded values.

### Recreate the simulator-derived data (optional)

The archive is self-contained for typesetting and numerical analysis. The next step additionally requires the simulator checkout and its corresponding x64 Release libraries, not included. From an x64 MSVC developer prompt in this directory, run [probe.cmd](probe.cmd). It compiles [atlas_probe.cpp](atlas_probe.cpp) as a standalone research probe against the existing scene library and calls [canopy.mjs](canopy.mjs) with the temporary raw atlas. Tested with MSVC 18.7 developer tools and Node 24.22. It overwrites [canopy.csv](data/canopy.csv), [phenology.csv](data/phenology.csv), [pacing.csv](data/pacing.csv) and [canopy.png](figures/canopy.png). Temporary executable, object and 101,710,320-byte atlas are under the checkout's build/paper directory. These files are not included. The probe does not run the Vulkan display or fetch map tiles.

## What is and is not measured

- **Section 5 — masks.** [analyze.mjs](analyze.mjs) uses the two smooth elevation gates from the fragment shader. The controls are mathematical experiments, *not* reverse-engineered images from the old build. The independent midpoint sum checks both closed forms. The analytic column is zero by definition for an ideal flat slab. Equal-angle mean errors: 0.14278262 and 0.09895319. The test does not model an observer trajectory or weight by solid angle.
- **Section 5 — geometry.** [prisms.mjs](prisms.mjs) compares double-precision slab classification to an unculled, nearest ray-triangle test on twelve triangles. Parallel cases in the slab path use the renderer's explicit reciprocal guard. Each pose has a 128 × 128 midpoint grid covering a square of side 3.6 at distance 3 from the origin. Seven azimuths (0 to 45° at 7.5° spacing) and nine elevations (5 to 85° at 10° spacing) give 1,032,192 rays. Directions point from the sensor to the cube. For view direction n the visible face areas are proportional to |n_x|, |n_y| and |n_z|, hence the predicted roof fraction. Zero mismatches is a test of a geometric primitive, not a bound for finite-precision shaders, general roofs, depth bias or overdraw.
- **Sections 6–7, Table 1.** [support.mjs](support.mjs) independently intersects slabs and emulates the vertex depth rule in double precision. Grid coordinates are uniform on the expanded center plane. Mean leads are averages of per-pose hit means, not averages over all rays. The CSV's “behind” column counts how often the *center plane* is behind entry. “maxDeficit” tests the three supported alternatives. “over” columns use the 5 m hypothetical occluder. “area” is a rectangle multiplier, not overdraw or execution time.
- **Section 8, Table 2.** [planes.mjs](planes.mjs) integrates projection and reciprocal depth over visible triangles. Each pose has a zero and a grounded allowance row. The comparator tests endpoints and component roots; a 1,025-slope grid is a cross-check. Columns ending in Pct are 100 times the relative excess of mean reciprocal depth. They are **not** the distances in Table 1. This comparator is a paper experiment, not renderer code.
- **Sections 9–13.** The grading, bridge and drying plots evaluate the displayed mathematical cases directly in PGFPlots. Neither these nor the explanatory diagrams are field measurements. The grade and crossing regression descriptions refer to repository tests, not a new city survey.
- **Sections 15–17, Table 3.** A production CPU bake with grass span argument 0.36 yields 64 woody forms × 17 views × 7 logical levels = 7,616 rows. Full and wood columns are quantized alpha sums or texel counts; the wood test requires both cutoffs. The analysis uses the same keys for the 20 deciduous forms as the reviewed code. No camera blend, spatial filtering between texels, live lighting, GPU timing or perceptual evaluation is implied. Figure 17 remaps material channels for display; Figure 16 samples the palette daily from 2024-01-01 UTC (day zero). The wind column is the expected, uncapped wind release rate at 8 m/s.
- **Section 18, Table 4.** [pacing.csv](data/pacing.csv) comes from three independent production pacing states with 60 warm-up intervals each. Units are milliseconds. Elapsed is the input for the isolated stall; step and periodic inputs are defined in the figure and probe. The measured values are policy outputs, **not** frame times. All time above 65 ms per interval is discarded before backlog accounting.
- **Figures 1 and 4.** [Flight](figures/flight.png), [earlier](figures/before.png) and [revised](figures/after.png) are genuine simulator captures, not photographic or generated replacements. The source images are full 1920 × 1080 frames. LaTeX clips the same region from each comparison image. This is a qualitative comparison; the earlier and revised implementations differ in several respects. Map data: OpenFreeMap, OpenMapTiles, © [OpenStreetMap contributors](https://www.openstreetmap.org/copyright), ODbL. Elevation: [Terrarium](https://github.com/tilezen/joerd/blob/master/docs/use-service.md).
- **Table 5.** [flight.csv](data/flight.csv) preserves all 55 successive debug windows from the revised diagnostic flight, including startup, captures and pose changes. The executable predated persistent terrain caching. The timing trace is not a fresh run of the current tree. Window numbers are one-based; presentation IDs are zero-based. The frame counts come from the denominator of the scenery reselection counters. Their cumulative sum is 2,791 and each recorded capture lands at a window end. FPS, mean and worst times are the logged window values. Residency is process memory, not VRAM. Scene, scenery selection, fence and GPU columns are milliseconds; reported zeros do not mean zero work. The flight changed view orientation as well as local height. Do not infer frame percentiles or a shader speedup from this table.
- **Selection.** Heights in metres: 68, 160, 360, 1200, 8500, 22000, 51000. First presentation IDs: 0, 650, 980, 1300, 1700, 2120, 2480. Captures: 15, 605, 941, 1250, 1640, 2070, 2420, 2790. Exclude windows 1–7 for startup, windows containing captures, and those crossing a pose boundary. This retrospective rule keeps windows 8–14, 17–20, 23–26, 29–33, 36–41, 44–47 and 50–54. Their 2,087 presentations include the 121.08 ms spike. The cutoff is a diagnostic choice, not a pre-registered test. Adjacent windows are correlated.
- **Table 6.** [cache.csv](data/cache.csv) contains all five measurements from the separate headless `--check-terrain-cache` probe. Each row identifies one zoom-15 elevation address plus its implicitly shared surface and detail parents. Online came first, not in randomized order. Reopening the database does not guarantee a cold filesystem cache. Repeating the probe involves live endpoints, so timings will differ. A failed online attempt may add a timeout to the fallback cost.

## Implementation record

The 24 December revision reviews the working tree based on `406fb20294bfbda6694f9b5da15e78d7f8795858`, including local changes. [Current manifest](data/snapshot-2026-12-24.sha256) identifies 201 source, shader and test files by raw byte digest, including local line endings. [Earlier manifest](data/snapshot.sha256) preserves the first article's review snapshot based on `5fae67160dd608711d6cbb1017681c8e4b44ad39`. Neither identifies the historical flight executable. These manifests are not a substitute for source. The standalone article archive does not redistribute the simulator, private session transcript or third-party assets beyond the captured frames.

Paths below are relative to the project root and describe the implementation reviewed, not every design request in the conversation.

| Topic | Main source paths under `src/` |
|---|---|
| Geodesy, map and task planning | `world/global_coordinates.hpp`, `world/planet_world.hpp`, `world/map_tile.hpp`, `world/terrain_lod.hpp`, `world/aerial.hpp`, `app/main.cpp` |
| Residency and fallback | `world/terrain_cache.hpp`, `world/terrain_cache.cpp`, `world/bathymetry.hpp` |
| Surface construction and transport | `render/terrain_spline.hpp`, `render/native_terrain.inl`, `render/road_grade.hpp`, `render/bridges.inl`, `render/level_crossings.inl`, `render/bridge_junctions.hpp`, `render/stone_bridge.inl`, `render/railway.hpp`, `render/railways.inl`, `world/airport.hpp` |
| Object generation and visibility | `render/architecture.hpp`, `render/foliage.hpp`, `render/trees.inl`, `render/leaf_art.inl`, `render/leaf_fall.inl`, `render/grass.inl`, `render/engine_scene.cpp` |
| Directional atlas and classifier | `render/engine_scene.hpp`, `render/plant_atlas.inl`, `shaders/scenery.vert` (card expansion), `shaders/engine_scene.frag` (capture coordinates, weights, half-spaces, slab and wall footprint) |
| Depth, shadows and temporal filtering | `render/scene_depth.hpp`, `render/sun_shadows.hpp`, `render/shutter_sampling.hpp`, `render/vulkan_engine_view.cpp`, `shaders/lighting.glsl`, `shaders/motion_blur.frag` |
| Time, weather and sky | `world/world_clock.hpp`, `world/celestial.hpp`, `world/star_catalog.hpp`, `world/weather_service.hpp`, `render/sky_lighting.hpp` |
| Boat, water and contact | `workshop/canal_waves.hpp`, `workshop/canal_water.hpp`, `workshop/launch_hull.hpp`, `workshop/fishing_boat.cpp` (wet triangles), `mechanics/planar_contact.hpp` |
| Truck, axles and substrate | `car/car.inl`, `car/frame_pacing.hpp`, `car/manual_gear.hpp`, `suspension/tire.hpp`, `offroad/mud.hpp` |
| Prime mover, circuits and air | `engine/combustion_engine.hpp`, `gas/gas_connection.hpp`, `mechanics/cylinder.hpp`, `mechanics/propeller.hpp`, `airflow/CFD_simulation.hpp`, `electrical/electrical_system.hpp`, `hydraulics/hydraulic_network.hpp` |
| Acoustic signal path and timing | `audio/engine_audio_synthesis.hpp`, `audio/exhaust_resampler.hpp`, `audio/spatial_audio.hpp`, `audio/tire_sound.hpp`, `common/frame_monitor.hpp` |

For follow-up validation, the relevant repository tests are in `tests/engine_scene_tests.cpp`, `tests/boat_tests.cpp`, `tests/terrain_cache_tests.cpp` and `tests/workshop_ui_tests.cpp`. They are distinct from the numerical experiments shipped here.
