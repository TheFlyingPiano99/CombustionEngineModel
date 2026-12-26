# Procedural Road and Railway Placement Specification

## 1. Purpose & Scope

This specification defines a deterministic, tile-based pipeline for generating smooth, drivable 3D road and railway meshes, unified traffic routing graphs, deformed terrain, bridges, and tunnel portals from **OpenFreeMap / OpenMapTiles (`z14` MVT)** vector tiles and a separate **raster DEM** elevation source.

The output targets close-up ground and rail driving (0.5–2.0 m camera height), requiring continuous curvature, exact seam matching across junctions and tile borders, physically valid grades and banking/cant, non-destructive terrain cut-and-fill, and strict separation between road and rail traffic networks.

---

## 2. Coordinate Frames, Precision & State Model

* **Working Frame:** Convert all vector coordinates and DEM samples for an active build tile into a local right-handed **ENU (East-North-Up)** metric coordinate system anchored at the active tile origin, with unit gravity-up vector $\mathbf{G} = (0, 0, 1)$.
* **Precision:** Perform all curve fitting, vertical solving, intersection math, and spline storage in **64-bit `double` precision**. Cast vertex positions to tile-relative 32-bit `float` only when uploading GPU buffers.
* **Immutable vs. Derived Terrain State:**
  * `z_raw(x, y)`: Read-only continuous terrain surface interpolated from raster DEM tiles. Never mutate in place.
  * `z_mod(x, y)` and `hole_mask`: Deterministically derived runtime terrain height and portal-cut mask recomputed from `z_raw` plus all overlapping solved corridor modifiers.

---

## 3. Default Attribute Fallback Table (OpenMapTiles `z14`)

Because OpenMapTiles omits raw OSM tags such as `width`, `lanes`, `maxspeed`, `gauge`, and `maxheight`, populate missing physical dimensions from the following fallback table (adjusting width using `oneway`, `ramp`, and `service`):

| OpenMapTiles `class` / `subclass` | Width (2-way / 1-way) | Shoulder | Design Speed | Max Grade $g_{\max}$ | Min Vertical Radius $R_v$ |
| :--- | :--- | :--- | :--- | :--- | :--- |
| `motorway` (non-ramp / `ramp=1`) | 7.5–10.5 m per carriageway / 4.5 m | 2.5 m / 1.0 m | 110–130 / 60 km/h | 6% | 3,000 m |
| `trunk`, `primary` (`ramp=1` $\to$ 4.2 m) | 7.0–9.0 m / 4.5 m | 1.5 m | 80–100 km/h | 7–8% | 2,000 m |
| `secondary`, `tertiary` | 6.5 m / 4.0 m | 1.0 m | 60–80 km/h | 8–10% | 1,000 m |
| `minor`, `busway`, `raceway` | 5.5 m / 3.5 m | 0.5 m | 30–50 km/h | 12% | 400 m |
| `service` (`driveway`, `alley`, `parking_aisle`) | 3.0–4.0 m | 0.3 m | 15–30 km/h | 15% | 250 m |
| `track` (`surface=unpaved` default) | 2.8–3.2 m | 0.3 m | 20–30 km/h | 15% | 250 m |
| `rail` (`subclass=rail`, `preserved`) | 1.435 m gauge (3.0 m ballast crown) | 0.8 m | 80–120 km/h (`service`: 30) | 2.5% (branch: 4%) | 5,000 m (yard: 1,500 m) |
| `transit` (`light_rail`, `tram`, `subway`) | 1.435 m gauge (2.6 m bed) | 0.5 m | 40–70 km/h | 6–8% | 1,000 m |

### Additional Geometric Constants

| Parameter | Railways / Trams | Roads |
| :--- | :--- | :--- |
| **Cross-slope / cant $\theta_{\max}$** | $0^\circ$ on straights/switches/crossings; up to 150 mm cant on curves | 2–2.5% crown (1.1–1.4$^\circ$); max banking 6–8% (hard cap 10%) |
| **Roll / cant transition rate** | Cant ramp slope $\le 1\text{–}2.5$ mm/m (1:1000 to 1:400) | $\le 0.015$ rad/m ($\approx 0.9^\circ$/m) |
| **Minimum clearance under soffit $H_{\text{clear}}$** | 5.0–6.2 m (6.2 m when electrified) | 4.8 m |
| **Bore height $H_{\text{bore}}$ (inner + lining)** | 7.2 m | 6.2 m |
| **Longitudinal mesh sample step** | 1.0–2.0 m curves/switches; 4–5 m straights | 0.5–1.5 m curves/fillets; 2–5 m straights |
| **Curb fillet radius** | N/A (use parametric turnout lead lengths) | 2–4 m urban; 6–12 m arterial (clamped to edge length) |

---

## 4. Pipeline Stages

### Stage 1: Tile Window Loading, Caching & Datum Alignment
1. Resolve the active OpenFreeMap tile URL dynamically from the TileJSON at `https://tiles.openfreemap.org/planet` on startup (paths rotate on weekly rebuilds). Cache downloaded tiles on disk using a unique `User-Agent` and at most 4 concurrent requests.
2. For each target `z14` build tile, load a **3$\times$3 tile neighborhood** (providing a full 1-tile halo margin around every border) along with raster DEM tiles covering the same footprint plus one extra DEM border pixel for boundary interpolation.
3. Project vector coordinates and DEM samples into the active tile's local ENU metric frame, reconciling vertical datum offsets once at ingest.
4. Record the DEM's native horizontal pixel spacing `dx_m` so downstream solver weights adapt to terrain resolution (e.g., 1–5 m LiDAR vs. 30 m global DEM).

### Stage 2: Continuous Terrain Interpolation (`z_raw`) & Water Layer Extraction
1. **Terrain interpolation:** Interpolate discrete DEM samples with a $C^1$-continuous, overshoot-free interpolator—**Fritsch-Carlson monotone bicubic** or **Akima spline**. Preserve every original sample height exactly while avoiding bilinear grid creases and unclamped bicubic ringing spikes at cliffs.
2. **Water extraction:** Read both the `water` polygon layer and the `waterway` line layer across the 3$\times$3 window:
   * Clip each feature strictly to its tile's `[0, extent]` interior before unioning adjacent water polygons (using nonzero winding) so overlapping tile buffers never duplicate edges.
   * Exclude water features tagged `brunnel=tunnel` (culverts/underground streams) or `brunnel=bridge` (aqueducts) from triggering road/rail bridges.
   * Buffer `waterway` centerlines into approximate channel corridors by `class` (e.g., `river`: 12 m, `canal`: 8 m, `stream`: 3 m) wherever no overlapping `water` polygon already defines the banks.
   * Compute baseline water surface elevation $z_{\text{water}}$ for each water polygon or buffered reach as the **10th-percentile** of `z_raw` inside its footprint to suppress baked-in riverbank trees or bridge decks.

### Stage 3: Vector Extraction, Filtering & Normalization
1. Read the `transportation` layer across the 3$\times$3 window, clipping each polyline strictly to its own tile's `[0, extent]` interior to remove duplicate buffer geometries.
2. **Drop non-driving features:** Filter out `class=ferry`, all `*_construction` classes, `subclass=platform`, `steps`, `footway`, `cycleway`, `bridleway`, `corridor`, `pedestrian` (optionally rendered as flat ground decals), and unsupported rail gauges/types (`narrow_gauge`, `monorail`, `funicular`).
3. **Retain attributes:** Store `mode` (`road`, `rail`, `tram`), `class`, `subclass`, `brunnel` (`bridge`, `tunnel`, `ford`, `none`), `layer` (default `0`), `oneway` (`1`, `-1`, `0`), `ramp` (`0`/`1`), `service`, `surface` (`paved`/`unpaved`), `access`, and `expressway`. Normalize `oneway=-1` by reversing the vertex array and setting `oneway=1`.

### Stage 4: Tile-Edge Stitching & Pre-Cleaning
1. **Stitch clipped edges:** For every open endpoint within `0.005 * extent` of a shared tile boundary, find a matching open endpoint on the neighbor tile satisfying:
   * Horizontal distance $\le 1.2$ m (accommodates two rounded `z14` grid steps).
   * Identical `mode`, `layer`, `brunnel` (and matching `class`/`subclass` and `ramp`).
   * Compatible heading: $|\mathbf{T}_A \cdot \mathbf{T}_B| > \cos(35^\circ)$.
   * Merge matched chains into single continuous polylines prior to curve fitting so bridge spans and curves stay unbroken across tile boundaries.
2. **Clean degenerate geometry:** Remove consecutive vertices closer than `0.5` m (preserving terminal junction vertices), and merge adjacent degree-2 segments with identical attributes.

### Stage 5: Topological Junction Discovery & Mode-Safe Clustering
Perform connectivity discovery in **2D plan space** gated strictly by vertical metadata (`layer`, `brunnel`):
1. Partition segments into vertically compatible groups keyed by `(layer, is_tunnel)`. A `brunnel=bridge` segment may connect to `brunnel=none` at the same `layer` at abutments; crossing segments with different `layer` values or mid-span `bridge`-over-`none` crossings are grade-separated and must not merge.
2. Within each compatible group, classify interactions:
   * **Graph Junctions (same `mode`):** Endpoints snapping within `1.2` m of another segment's endpoint or interior vertex (check self-intersections only when arc-length separation $|s_1 - s_2| > 3W$). Merge snapped points within $\max(2.0\text{ m}, 0.5W)$ via **union-find** into a single **junction cluster** $J$ to guarantee order-independent solving for 3-way, 4-way, and multi-way junctions.
   * **Level Crossings (`road` $\times$ `rail`/`tram`):** Any 2D intersection at identical `layer` and compatible `brunnel` state creates a `crossing_conflict` node—never a drivable transition from road to rail.
3. **Parallel corridor safeguard:** Two distinct lines with $|\mathbf{T}_A \cdot \mathbf{T}_B| > \cos(15^\circ)$ running side-by-side represent separate carriageways or rail tracks. Keep them independent unless they meet at an endpoint cluster or overlap within `< 0.8` m centerline distance over `> 2W` length with identical attributes.
4. **Rail turnout classification:** At any degree-3+ rail junction cluster, identify the incident edge pair with the largest $(-\mathbf{T}_i \cdot \mathbf{T}_j)$ (straightest alignment) as the **through track**, and remaining edge(s) as **diverging branch(es)**. Snap diverging endpoints exactly onto the through-track anchor point.

### Stage 6: De-Quantized 2D Horizontal Alignment $(x, y)$
Pin every junction cluster center $(x_J, y_J)$ in 2D first so later vertical/roll adjustments cannot separate seams. Because `z14` integer coordinates quantize to ~0.6 m at the equator (~0.4 m at 48$^\circ$N), use approximating fits rather than strict vertex interpolation:
* **General roads (`minor`, `service`, `track`, `secondary`, `tertiary`):** Fit a low-tension **approximating cubic B-spline** with weighted least-squares deviation capped at $\le 0.45$ m from raw points, clamped strictly to cluster endpoints.
* **High-speed roads (`motorway`, `trunk`, `primary`) & all `rail`/`transit`:** Fit **tangent–circular-arc–tangent** alignments (with **clothoid / Euler spiral** transitions where design speed $\ge 60$ km/h), allowing `0.6–0.8` m horizontal slack inside quantized spans. At rail turnouts, constrain each diverging branch's starting tangent strictly collinear with the through-track tangent at the switch point.
* **Resampling:** Sample uniformly by arc length $s$ (`0.5–1.5` m on curves/fillets/turnouts; `2.0–4.0` m on straights) and store signed horizontal curvature $\kappa(s)$.

### Stage 7: Constrained Vertical Profile Solver $z(s)$
Solve elevations $z(s)$ simultaneously across all curves in the 3$\times$3 window as a **constrained weighted least-squares (QP)** or damped alternating projection problem:

1. **Per-point elevation targets and hard bounds:**
   * **Ground segments (`none` / `ford`):** Soft target $z(s) \approx z_{\text{raw}}(x(s), y(s))$ with weight $w_{\text{DEM}}$ scaled inversely with `dx_m` (strong on 1–2 m LiDAR, softer on 30 m DEM to reject baked-in surface noise). Allow symmetric cut-and-fill deviation around the target.
   * **Bridges (`brunnel=bridge`) & elevated layers:** Group contiguous bridge-flagged segments (including bridge stubs meeting at a junction over water) into a single **bridge component**. Enforce the hard lower bound:
     $$z_{\text{upper}}(s) \ge z_{\text{ref}}(s) + d_{\text{deck}} + H_{\text{clear}}$$
     where $d_{\text{deck}}$ is girder/slab thickness (`0.8` m short road/culvert; `1.2–2.0` m long bridge/rail) and $z_{\text{ref}}(s)$ is either $z_{\text{water}}$ (using $H_{\text{clear}} = 2.0$ m for narrow streams and `5.0–8.0` m for river chord crossings $> 40$ m) or the solved elevation of any lower crossed edge ($H_{\text{clear}} = 4.8$ m road, `6.2` m rail).
   * **Tunnels (`brunnel=tunnel`):** If another edge passes overhead (`layer_upper > layer_tunnel`), enforce $z_{\text{tunnel}}(s) \le z_{\text{upper}}(s) - d_{\text{deck}} - H_{\text{bore}}$. Otherwise enforce $z_{\text{tunnel}}(s) \le z_{\text{raw}}(s) - H_{\text{bore}} - c_{\min}$ over interior bored spans ($c_{\min} = 2.5$ m cover).
   * **Un-tagged deep ravines (optional):** Bridge an un-tagged dip only when sag curvature exceeds $1 / R_v$ and zero ground-level junction clusters lie inside the span.
2. **Hard kinematic constraints:**
   * Longitudinal grade: $|z'(s)| \le g_{\max}$.
   * Vertical curvature: $|z''(s)| \le 1 / R_v$ (produces smooth parabolic crests on short bridges and flat/crowned decks with sag–tangent–crest transitions on long bridges automatically).
   * At-grade junctions: Equality constraint $z_i(s_J) = z_J$ for all curves meeting at cluster $J$.
3. **Level-crossing priority:** Solve all `rail`/`transit` curves first (or assign them $100\times$–$1000\times$ weight). Pin each crossing road's elevation at the crossing node to the railhead plane and clamp road grade to $\le 3\%$ within $\pm 6$ m of the crossing.

### Stage 8: Decoupled Roll / Cant $\theta(s)$ & Unified Node Planes
From the solved 3D unit tangent $\mathbf{T}(s)$, construct the gravity-referenced level frame (always orthogonal to $\mathbf{T}$):
$$\mathbf{R}_0(s) = \operatorname{normalize}(\mathbf{T}(s) \times \mathbf{G}), \qquad \mathbf{U}_0(s) = \mathbf{R}_0(s) \times \mathbf{T}(s)$$

1. **Railways & trams:** Ignore terrain cross-slope. Compute cant from signed curvature $\kappa(s)$, design speed $v$ (m/s), and track gauge $G_{\text{track}}$, clamped to `0.15` m:
   $$\Delta h_c(s) = \operatorname{clamp}\!\left(0.65 \cdot \frac{G_{\text{track}} v^2}{9.81}\,\kappa(s),\ -0.15,\ +0.15\right), \qquad \theta(s) = \arcsin\!\left(\frac{\Delta h_c(s)}{G_{\text{track}}}\right)$$
   Clamp roll rate to $|\theta'(s)| \le \frac{0.002}{G_{\text{track}}}$ rad/m (`1:500` ramp). Force $\theta = 0^\circ$ inside turnout zones ($\pm 20$ m) and level crossings ($\pm 10$ m).
2. **Roads:** Apply a subtle crown (`2%`, i.e., $1.15^\circ$ falling from centerline to curbs) on straights and inward banking on curves clamped to $[-\theta_{\max}, +\theta_{\max}]$ ($\pm 6^\circ$ highway, $\pm 4.5^\circ$ urban) with roll rate $|\theta'(s)| \le 0.015$ rad/m.
3. **Unified junction planes:** For each cluster $J$, fit one shared plane normal $\mathbf{N}_J$ as the weighted average of incident $\mathbf{U}(s_J)$ vectors (locking strictly to the rail plane at road–rail crossings). Match each incident curve's endpoint vertical slope $z'(s_J)$ and roll $\theta(s_J)$ tangentially to plane $(\mathbf{p}_J, \mathbf{N}_J)$ while keeping $z_J$ fixed. Blend back to the unperturbed profile using a quintic smootherstep:
   $$w(t) = 1 - \left(6t^5 - 15t^4 + 10t^3\right), \qquad t = \operatorname{clamp}\!\left(\frac{d}{L}, 0, 1\right)$$
   over transition length $L = \max\!\left(10\text{ m},\ \frac{|\Delta \theta|}{0.015}\right)$. Reconstruct the final orthogonal up-vector everywhere as:
   $$\mathbf{U}(s) = \cos(\theta(s))\,\mathbf{U}_0(s) + \sin(\theta(s))\,\mathbf{R}_0(s)$$

### Stage 9: Tunnel Portal Resolution & Structure Classification
For each `brunnel=tunnel` span, evaluate overburden:
$$\Delta h_{\text{cover}}(s) = z_{\text{raw}}(x(s), y(s)) - z(s) - H_{\text{bore}}$$

* **Bored tunnel:** If interior samples achieve $\Delta h_{\text{cover}}(s) \ge 2.5$ m, walk from each tunnel endpoint until $\Delta h_{\text{cover}} \ge 2.5$ m to set `s_portal_start` and `s_portal_end`. Mark exterior transitions as `approach_cut` (U-trough retaining walls).
* **Urban underpass:** If another curve passes overhead with `< 2.5` m cover, classify as `underpass_box` (open trench, overhead road slab, retaining side walls).
* **Low-relief fallback:** If a `tunnel=yes` span has neither overhead geometry nor positive overburden, reclassify it as `cut_retaining` (open trench) rather than generating a floating arch on flat terrain.

### Stage 10: Non-Destructive Terrain Cut-and-Fill & Portal Holes
Evaluate terrain vertices strictly inside the **center tile** against solved curves from the full 3$\times$3 window so border vertices agree identically across adjacent tiles. Accumulate modifiers order-independently from `z_raw`:

1. Skip `bridge` and `bored_tunnel` spans so rivers, ravines, and mountain ridges stay intact.
2. For each nearby `surface`, `approach_cut`, or `underpass_box` corridor with signed lateral offset $d$ and half-formation width $W_{\text{half}} = \frac{W}{2} + W_{\text{shoulder}}$:
   * **Roadbed (`|d| <= W_half`):** $z_{\text{bed}} = z(s) + d \tan\theta(s) - d_{\text{subbase}}$, with $d_{\text{subbase}} \approx 0.10\text{–}0.15$ m so terrain never pokes through asphalt or ballast.
   * **Cut/fill apron (`|d| > W_half`):** Let $\Delta z = z_{\text{raw}} - z_{\text{bed}}$. Compute runout $L = \frac{\Delta z}{1.0}$ for cuts (1V:1H soil; up to 2.0–4.0 on rock) or $L = \frac{|\Delta z|}{0.67}$ for fills (1V:1.5H embankment). Cap $L$ at $L_{\max}$ (`18` m rural, `3` m urban) or truncate early where the slope meets another corridor's inner roadbed (prevents upper mountain switchbacks from burying lower terraces). Flag truncated edges as `needs_retaining_wall`.
   * Weight $w_i = \left[1 - (6t^5 - 15t^4 + 10t^3)\right]^2$ for $t = \operatorname{clamp}\!\left(\frac{|d| - W_{\text{half}}}{L}, 0, 1\right)$.
3. Blend heights:
   $$z_{\text{mod}} = z_{\text{raw}} + \frac{\sum w_i \left(z_{\text{bed}, i} - z_{\text{raw}}\right)}{\max\!\left(1, \sum w_i\right)}$$
   giving inner roadbed footprints priority weight `1.0` over any higher corridor's fill apron. Recompute vertex normals from `z_mod` and store $|z_{\text{mod}} - z_{\text{raw}}|$ as a shader mask to blend cut slopes from grass to dirt/rock.
4. **Local terrain refinement:** If the base heightmap grid spacing exceeds `2.0` m, subdivide quads overlapping surface corridors down to `1.0–2.0` m (with stitched LOD skirts) to prevent sawtooth edges clipping skewed roads.
5. **Portal holes:** Mark triangles inside bored portal openings in `hole_mask`. Skip masked triangles in both rendering and physics heightfield collision queries.

### Stage 11: Procedural 3D Mesh Generation
Emit geometry strictly inside the **center tile** using seam-locked endpoints from the 3$\times$3 solve:

* **Roads & CDT junctions:**
  * Sort incident roads radially around each junction cluster centroid, intersect adjacent outer curb lines, and insert **circular fillet arcs** (`R = 2–4` m urban, `6–12` m arterial; fall back to sharp wedges where the interior angle is $< 20^\circ$).
  * Trim incoming road ribbons back to the exact junction polygon boundary. Triangulate the polygon interior via **Constrained Delaunay Triangulation (CDT)** and interpolate interior heights smoothly across boundary endpoints (mean-value or transfinite coordinates). Suppress lane centerlines inside the polygon to eliminate Z-fighting.
  * Extrude curbs (`0.13` m high on urban classes), shoulders, guardrails on steep fill edges, and markings derived from `oneway`, `class`, and `surface`.
* **Railways, turnouts & level crossings:**
  * Sweep flat-bottom rail profiles (`70` mm head width spaced by `gauge`), instance sleepers every `0.60` m along arc length $s$, and extrude trapezoidal ballast (`1:1.5` slope) except on bridges (slab/trough deck) and level crossings.
  * At rail switch clusters, generate a parametric **turnout** over lead length `18–35` m (outer stock rails, tapered movable blades, exact **frog** at the inner-rail crossing, opposite check/guard rails, and extended continuous bearer sleepers).
  * At road–rail level crossings, suppress ballast and standard ties inside the road width, place flush crossing panels level with railhead top, and carve `65` mm $\times$ `45` mm **flangeway grooves** along the gauge side of each rail.
* **Tunnel bores & headwalls:**
  * Sweep closed inward-facing arches widened dynamically on tight curves for **mid-ordinate throw** $\frac{L_{\text{pivot}}^2}{8R_h}$ plus vehicle overhang margin.
  * Wrap with an outer double-sided light-blocking shell, place solid masonry **headwall collars** overlapping `hole_mask` edges by `1.5` m, and attach interior lighting/fog attenuation volumes. Group parallel same-`layer` tunnels `< 8` m apart into twin or wider vaults; vault underground junction nodes with CDT caverns.
* **Retaining walls, abutments & piers:**
  * Extrude concrete/masonry retaining walls down to `z_mod` along `needs_retaining_wall`, `approach_cut`, and `underpass_box` edges.
  * On `bridge` components, generate end abutments and piers spaced every `20–45` m extending down to `z_mod` (or riverbed bathymetry below $z_{\text{water}}$). Test every pier's OBB against lower corridor clearances (`+1.5` m lateral buffer) and shift or widen spans if obstructed.

### Stage 12: 3D Clearance Validation Pass
Sweep vehicle clearance gauges (`W × 4.5` m road, `3.6 × 5.2` m rail) along all solved curves strictly as a QA check to catch rare bad map tags (such as an un-tagged overpass crossing at `layer=0`) and pier intrusions. Log violations or locally adjust deck clearance without modifying traffic topology.

### Stage 13: Edge-to-Edge Turn-Transition Traffic Graph
Maintain a persistent 1-to-1 link between each graph edge and its `double`-precision spline and lane index:
* Build a **directed edge-to-edge transition graph** weighted by travel time $L / v_{\text{design}}$ and enforcing `oneway`.
* **Mode isolation:** Maintain strictly separate road and rail graphs. Model `crossing_conflict` nodes as shared interlocking state machines (gates/signals) so road traffic yields safely instead of routing onto tracks.
* **Rail no-reversal rule:** Allow transition from edge $e_{\text{in}}$ to $e_{\text{out}}$ only when $\mathbf{T}_{\text{in}} \cdot \mathbf{T}_{\text{out}} > 0$.
* **Road acute-turn filter:** Disallow turn transitions sharper than $45^\circ$ unless flagged as a roundabout loop.

---

## 5. Known OpenMapTiles `z14` Data Constraints

Implementations consuming exclusively OpenMapTiles `z14` vector tiles must account for three source-level limits:
1. **No turn-restriction relations:** OSM `type=restriction` rules (e.g., no left turn, no U-turn) are absent from vector tiles; traffic routing relies on `oneway`, `ramp`, and geometry-angle rules.
2. **Fallback physical dimensions:** Exact `lanes`, `width`, `turn:lanes`, `maxheight`, `electrified`, and regional track gauges fall back to the defaults in Section 3.
3. **Sub-meter quantization:** Even after approximating B-spline/clothoid smoothing, densely packed station tracks or tight urban slip-lanes can exhibit up to ~0.5 m positional error from `z14` integer grid rounding.