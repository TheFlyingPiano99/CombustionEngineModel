# Vegetation field guide for the renderer

Use this when tuning a crown, adding a species or diagnosing a mesh-to-card change. The simulator has **32 asset types**, each with **two structural variants**. A type is a visual and ecological proxy, not a local species inventory. For instance, *Pistacia lentiscus* supplies the scale for "maquis", which is a whole vegetation community. Grass uses a separate renderer.

## What to measure

- **L × W means visible blade length × maximum full width, in millimetres.** Exclude the stalk, clear sprite border and any entire branch or frond. A conifer instance represents one needle or scale. For a compound leaf it represents a single leaflet; the supporting shoot stands in for its axis. A banana blade is a single large leaf, not a row of palm leaflets.
- The links in each row are botanical references for the chosen examples. **The numerical intervals are working ranges used by the program**, not claimed wild extremes or exact quotations. They favour mature foliage; widths not given by a source are estimates from the leaf form. The bark, habit, site and seasonal notes are design targets. For example, the model does not resolve every needle in a pine fascicle or every split in a banana blade.
- Use the site descriptions to choose plausible companions, not as absolute elevation limits. A spruce forest can be near sea level at high latitude and montane farther south. The actual elevation and geographic rules are given [below](#placement-and-elevation).

## Species and shapes

### Temperate, boreal and Mediterranean forms

| ID · asset | Example and source | L × W (mm) | Leaf and seasonal cues | Trunk, crown and bark | Climate, elevation and site |
|---|---|---|---|---|---|
| 0 · `oak` | [English oak](https://www.arbolesyarbustos.com/en/fichas-especies/quercus-robur/)<br>*Quercus robur* | 60–140 × 35–78 | Blunt rounded lobes; mid green → russet | Short massive trunk; deep grey-brown fissures, spreading heavy limbs | Temperate lowlands and lower hills; moist deep soils, seasonally wet valleys |
| 1 · `birch` | [Silver birch](https://www.treesandshrubsonline.org/articles/betula/betula-pendula/)<br>*Betula pendula* | 38–72 × 26–56 | Triangular, serrated, tapered tip; light green → yellow | Slender and often leaning; cream-white papery bark, dark horizontal scars | Light-demanding pioneer; temperate to boreal lowlands and lower mountains |
| 2 · `maple` | [Norway maple](https://www.treesandshrubsonline.org/articles/acer/acer-platanoides/)<br>*Acer platanoides* | 105–165 × 89–145 | Palmate, pointed lobes; rich green → yellow or orange-red | Upright shaft, rounded crown; grey-brown plates | Cool temperate lowlands and foothills, mesic fertile soils; also urban |
| 3 · `spruce` | [Norway spruce](https://landscapeplants.oregonstate.edu/plants/picea-abies)<br>*Picea abies* | 12–25 × 1–1.6 | Stiff four-sided radial needles; deep green | Straight taper, narrow cone, downturned secondary branches; red-brown scales | Cool humid boreal lowlands or montane belts; avoid prolonged hot drought |
| 4 · `fir` | [Silver fir](https://landscapeplants.oregonstate.edu/plants/abies-alba)<br>*Abies alba* | 15–30 × 1.5–2 | Flat blunt needles, pale undersides; dark green | Straight column, regular tiers; silver-grey, plate cracks with age | Moist cool mountains, sheltered slopes below treeline; shade tolerant |
| 5 · `larch` | [European larch](https://www.naturespot.org/species/european-larch)<br>*Larix decidua* | 12–30 × 0.7–1.3 | Soft needles in tufts; lime → gold → bare | Slender taper, open cone, drooping twigs; reddish-brown fissures | Sunny cold uplands to subalpine, well-drained; dislikes deep shade |
| 6 · `cedar` | [Lebanon cedar](https://landscapeplants.oregonstate.edu/plants/cedrus-libani)<br>*Cedrus libani* | 20–40 × 1–1.7 | Stiff needles in rosettes; blue-green | Strong central leader, broad tiered limbs; grey-brown ridged bark | Winter-wet Mediterranean mountains, rocky well-drained slopes |
| 7 · `juniper` | [Common juniper](https://www.treesandshrubsonline.org/articles/juniperus/juniperus-communis/)<br>*Juniperus communis* | 6–15 × 1–1.6 | Prickly awl, white band; grey-green | Low spreading or ascending multi-stem; reddish shredded fibres | Open sunny heath and dry rocky soils, sea level to alpine scrub |
| 8 · `cypress` | [Italian cypress](https://www.rhs.org.uk/plants/5079/cupressus-sempervirens/details)<br>*Cupressus sempervirens* | 2–5 × 0.9–1.7 | Overlapping scales; dark olive green | Straight shaft, narrow upright crown; fibrous grey-brown | Mediterranean lowlands and hills; summer drought, good drainage |
| 9 · `stonePine` | [Stone pine](https://landscapeplants.oregonstate.edu/plants/pinus-pinea)<br>*Pinus pinea* | 100–150 × 1.6–2 | Long paired needles; bright green | Clear bole, umbrella crown; reddish-grey plated bark | Sunny warm Mediterranean coastal sands and low hills |
| 10 · `olive` | [Olive](https://plantnet.rbgsyd.nsw.gov.au/cgi-bin/NSWfl.pl?lvl=sp&name=Olea~europaea&page=nswfl)<br>*Olea europaea* | 35–72 × 9–21 | Leathery lanceolate blade; olive above, silver below | Short, twisted and often hollow; grey-tan furrows | Dry sunny Mediterranean lowlands and terraces; frost and waterlogging sensitive |

### Tropical, riparian and other canopy forms

| ID · asset | Example and source | L × W (mm) | Leaf and seasonal cues | Trunk, crown and bark | Climate, elevation and site |
|---|---|---|---|---|---|
| 11 · `palm` | [Coconut palm](https://plantuse.plantnet.org/en/Cocos_nucifera_%28PROSEA%29)<br>*Cocos nucifera* | 520–1050 × 22–47 | Linear folded leaflet on a long arching frond; medium green | Tall leaning unbranched stem; grey-tan leaf rings | Frost-free humid tropical coastal plains, sandy well-drained sites |
| 12 · `banana` | [Banana](https://www.efloras.org/florataxon.aspx?flora_id=2&taxon_id=200028236)<br>*Musa acuminata* | 1900–2200 × 500–700 | One large oblong blade with strong midrib and split margin; lime green | Not wood: layered green pseudostem with peeling brown sheaths | Sheltered humid tropical lowland and warm foothill sites; plentiful water, no frost |
| 13 · `acacia` | [Umbrella acacia](https://apps.worldagroforestry.org/treedb2/AFTPDFS/Acacia_tortilis.PDF#page=1)<br>*Vachellia tortilis* | 1.5–4 × 0.5–1 | Tiny oblong leaflet on bipinnate leaf; muted green, dry-season thinning | Forked dark fissured trunk, spreading flat thorny canopy | Hot semi-arid savanna, low plains and dry washes |
| 14 · `baobab` | [African baobab](https://www.angolaflora.com/speciesdata/species.php?species_id=139770)<br>*Adansonia digitata* | 58–145 × 30–66 | Palmate compound, obovate leaflet; green, dry-season shedding | Huge bottle trunk, sparse stout limbs; smooth pinkish grey-brown | Frost-free seasonally dry tropical lowlands; avoid poorly drained soils |
| 15 · `kapok` | [Kapok](https://www.efloras.org/florataxon.aspx?flora_id=2&taxon_id=200013784)<br>*Ceiba pentandra* | 65–178 × 22–54 | Palmate, elongated pointed leaflet; deep green | Tall straight trunk, buttress roots, smooth green-grey, thorny when young | Warm humid tropical lowlands, floodplain and forest gaps |
| 16 · `beech` | [European beech](https://landscapeplants.oregonstate.edu/plants/fagus-sylvatica)<br>*Fagus sylvatica* | 50–100 × 30–65 | Oval, undulating margin; dark green → copper | Straight shaft; smooth silver-grey, broad dense crown | Cool moist temperate hills and mountains; shade tolerant, not stagnant wetlands |
| 17 · `willow` | [Weeping willow](https://vicflora.rbg.vic.gov.au/flora/taxon/1142574f-4f29-4f7b-9021-cbd4d1ed6009)<br>*Salix babylonica* | 80–150 × 10–20 | Long narrow finely toothed blade; pale green → yellow | Low fork, trailing branchlets; grey-brown furrows | Temperate and warm lowland streams, pond margins; wet roots |
| 18 · `scotsPine` | [Scots pine](https://landscapeplants.oregonstate.edu/plants/pinus-sylvestris)<br>*Pinus sylvestris* | 30–78 × 1.2–2 | Paired twisted needles; glaucous blue-green | Upright trunk, irregular upper crown; dark lower plates, orange upper bark | Sunny boreal lowlands and cool mountains; tolerant of poor soils |
| 19 · `dawnRedwood` | [Dawn redwood](https://portals.iucn.org/library/sites/library/files/documents/1999-024.pdf#page=114)<br>*Metasequoia glyptostroboides* | 8–20 × 1–2 | Opposite flat needles on deciduous shoots; fresh green → bronze → bare | Tall fluted taper with broad foot; cinnamon longitudinal fibres | Humid temperate valleys, alluvial soils near streams; central China analogue |
| 20 · `coastRedwood` | [Coast redwood](https://landscapeplants.oregonstate.edu/plants/sequoia-sempervirens)<br>*Sequoia sempervirens* | 10–20 × 1.6–2.4 | Flat two-ranked shade needles; dark green, evergreen | Very tall straight trunk, flared roots; thick red-brown fibrous bark | Mild humid Pacific fog belt, low coastal hills; not an alpine tree |
| 21 · `eucalyptus` | [Blue gum](https://apps.lucidcentral.org/euclid/pdf/entities/eucalyptus_globulus_subsp._globulus.pdf#page=1)<br>*Eucalyptus globulus* | 125–265 × 17–30 | Adult sickle-shaped lanceolate blade; glossy grey-green | Tall, often curved; pale peeling strips over grey-tan patches | Mild maritime lowlands and lower slopes; avoid hard frost |
| 22 · `mangrove` | [Red mangrove](https://ask.ifas.ufl.edu/publication/fp502)<br>*Rhizophora mangle* | 60–145 × 27–64 | Thick oval blade with midrib; glossy dark green | Low branching, stilt roots; irregular grey-brown bark | Tropical sheltered intertidal fringe at sea level, saline or brackish sediment |
| 23 · `teak` | [Teak](https://powo.science.kew.org/taxon/urn%3Alsid%3Aipni.org%3Anames%3A864923-1/general-information)<br>*Tectona grandis* | 205–440 × 150–310 | Large rough ovate blade; green → dry brown | Straight tall bole, high broad crown; grey-brown longitudinal fissures | Warm seasonal monsoon lowlands and hills, deep well-drained soils |
| 24 · `datePalm` | [Date palm](https://www.nparks.gov.sg/florafaunaweb/flora/3/4/3414)<br>*Phoenix dactylifera* | 205–400 × 15–29 | Stiff linear leaflet; dull blue-green | Straight unbranched stem; brown diamond-shaped leaf bases | Hot arid lowland oases and irrigated sites with root water |
| 25 · `alder` | [Black alder](https://landscapeplants.oregonstate.edu/plants/alnus-glutinosa)<br>*Alnus glutinosa* | 45–100 × 34–81 | Round to obovate, notched tip; dark glossy green | Often multi-stemmed; dark grey-brown plates | Temperate lowland and foothill stream margins; tolerates saturated soil |

### Bushes and low scrub

| ID · asset | Example and source | L × W (mm) | Leaf and seasonal cues | Trunk, crown and bark | Climate, elevation and site |
|---|---|---|---|---|---|
| 26 · `hazel` | [Common hazel](https://www.treesandshrubsonline.org/articles/corylus/corylus-avellana/)<br>*Corylus avellana* | 55–118 × 45–105 | Broad heart base, pointed tip, double teeth; mid green → yellow | Many upright slender canes, tan-brown with horizontal lenticels | Temperate woodland edges and slopes, mesic soils, partial shade |
| 27 · `hawthorn` | [Hawthorn](https://vicflora.rbg.vic.gov.au/flora/taxon/89ce8787-657a-4a79-b9fe-035acb2d3d95)<br>*Crataegus monogyna* | 19–53 × 16–48 | Deeply cut pointed lobes; green → ochre | Thorny crooked stems, dense forks; rough grey-brown plates | Temperate sunny hedges and open slopes, lowlands to hills |
| 28 · `heather` | [Heather](https://hosho.ees.hokudai.ac.jp/tsuyu/top/plt/heath/calluna/vul.html)<br>*Calluna vulgaris* | 1.5–3 × 0.6–1 | Tiny overlapping scale pairs; olive green, winter bronze | Low woody mat with many wiry brown stems | Open acidic heath and moors, cool lowlands through subalpine scrub |
| 29 · `maquis` | [Maquis / mastic](https://www.treesandshrubsonline.org/articles/pistacia/pistacia-lentiscus/)<br>*Pistacia lentiscus* | 19–38 × 6.5–12.5 | Leathery narrow oval leaflet; dark olive green | Dense branching from base; grey to reddish scaly bark | Frost-light Mediterranean coastal scrub and dry rocky hills |
| 30 · `thorn` | [Sweet thorn](https://www.cpbr.gov.au/jmiller/factsheets/Vachellia/karroo.htm)<br>*Vachellia karroo* | 4–9 × 1.2–2.5 | Small oblong bipinnate leaflet; green, dry-season thinning | Spiny branching shrub form; dark brown fissures | Open southern African savanna, dry lowland and interior grassland margins |
| 31 · `hibiscus` | [Chinese hibiscus](https://efloras.org/florataxon.aspx?flora_id=2&taxon_id=200013716)<br>*Hibiscus rosa-sinensis* | 44–90 × 25–50 | Ovate pointed blade, irregular teeth; glossy green | Dense branching shrub; smooth grey-tan stems | Frost-free warm humid lowlands, sunny sheltered edges |

The shrub path also includes **juniper (7)** above. In this model hazel, hawthorn and sweet thorn use bush forms even though they can also grow as trees. **Dawn redwood is deciduous; coast redwood is evergreen.** Neither is a true pine.

## Asset dimensions and colour keys

These are the **generated** heights, not species record heights. The radius column is horizontal crown radius divided by height, not diameter. Hex values are approximate sRGB swatches converted from the **linear** summer and bark bases in [foliage.hpp](../src/render/foliage.hpp) and [engine_scene.frag](../src/shaders/engine_scene.frag). Do not copy the hex components back as linear floats. Weather, sun, self-shadow, altitude, season, bark relief and variation change the displayed result.

| Asset | Height (m) | Radius / height | Summer | Bark or pseudostem |
|---|---:|---:|---|---|
| `oak` | 6.00–15.00 | 0.34 | `#6FA84D` | `#80644E` |
| `birch` | 5.76–14.40 | 0.23 | `#97BF61` | `#D8D1C0` |
| `maple` | 5.22–13.05 | 0.39 | `#7CB151` | `#85705E` |
| `spruce` | 6.00–15.00 | 0.215 | `#468566` | `#735848` |
| `fir` | 6.00–15.00 | 0.25 | `#50906D` | `#817266` |
| `larch` | 5.70–14.25 | 0.23 | `#89B55D` | `#835E47` |
| `cedar` | 5.88–14.70 | 0.39 | `#5B9579` | `#8E6045` |
| `juniper` | 1.74–4.35 | 0.61 | `#73977E` | `#936A53` |
| `cypress` | 5.88–14.70 | 0.12 | `#56855D` | `#725E50` |
| `stonePine` | 5.28–13.20 | 0.48 | `#6F9E65` | `#92674E` |
| `olive` | 3.12–7.80 | 0.56 | `#99AE85` | `#897D67` |
| `palm` | 6.00–15.00 | 0.33 | `#5EA767` | `#A48764` |
| `banana` | 2.40–6.00 | 0.54 | `#7EC25E` | `#9BA163` |
| `acacia` | 4.32–10.80 | 0.68 | `#99AE5B` | `#74563D` |
| `baobab` | 5.28–13.20 | 0.51 | `#89A758` | `#948273` |
| `kapok` | 6.00–15.00 | 0.43 | `#4D9B69` | `#89856B` |
| `beech` | 7.44–18.60 | 0.36 | `#6AA045` | `#968D83` |
| `willow` | 5.58–13.95 | 0.52 | `#90B673` | `#7A6753` |
| `scotsPine` | 8.22–20.55 | 0.29 | `#5D9573` | `#A37453` |
| `dawnRedwood` | 12.60–31.50 | 0.19 | `#77AC5E` | `#9D6950` |
| `coastRedwood` | 21.60–54.00 | 0.145 | `#3F8967` | `#97573D` |
| `eucalyptus` | 9.90–24.75 | 0.29 | `#76A289` | `#BFAF97` |
| `mangrove` | 3.66–9.15 | 0.59 | `#549E58` | `#735D50` |
| `teak` | 8.10–20.25 | 0.38 | `#86B654` | `#907559` |
| `datePalm` | 7.20–18.00 | 0.29 | `#7EAB76` | `#97764F` |
| `alder` | 6.72–16.80 | 0.29 | `#69A85B` | `#776356` |
| `hazel` | 1.62–4.05 | 0.58 | `#7EAF4F` | `#917760` |
| `hawthorn` | 1.44–3.60 | 0.68 | `#76A645` | `#7F6351` |
| `heather` | 0.51–1.28 | 0.91 | `#8E9E69` | `#77513A` |
| `maquis` | 0.99–2.48 | 0.72 | `#80995C` | `#976D51` |
| `thorn` | 1.08–2.70 | 0.76 | `#97A864` | `#7F5E49` |
| `hibiscus` | 0.96–2.40 | 0.61 | `#65AE62` | `#8E795D` |

## Placement and elevation

1. **Start from the map**, not a uniform global scatter. [engine_scene.cpp](../src/render/engine_scene.cpp) uses the land cover, a stable location seed, site elevation and bank proximity. At the gravel edge only willow, alder and mangrove pass the root check. A bank is not a salinity map.
2. **Blend climate regions.** [foliage.hpp](../src/render/foliage.hpp) uses latitude plus soft geographic masks for Mediterranean, savanna, arid, tropical, boreal and regional flora. Coastal California favours coast redwood, central China dawn redwood, Australia eucalyptus and the monsoon mask teak. These are probabilistic overrides, not exclusive ranges. They do not measure soil pH, winter minima, salinity or rainfall history.
3. **Compute a local reference snow line** from [planet_world.hpp](../src/world/planet_world.hpp). For absolute latitude φ in degrees, let `t = clamp((φ − 18) / 55, 0, 1)` and `S = 4800 − 4000 t²(3 − 2t)` metres. The highland mix eases from 0 to 1 between **0.17 S** and **0.58 S**. The highest belt shifts toward heather and juniper; terrain suppresses woody cover gradually from **1.38 to 1.76 times the upper highland knot**. This is a rendering heuristic, not a measured treeline.

| Absolute latitude | Reference S | Start of highland blend | Full highland blend |
|---:|---:|---:|---:|
| 0° | 4800 m | 816 m | 2784 m |
| 35° | 3890 m | 661 m | 2256 m |
| 47.5° | 2582 m | 439 m | 1498 m |
| 60° | 1365 m | 232 m | 792 m |
| 73° | 800 m | 136 m | 464 m |

4. **Mix communities, then species.** Temperate lowlands combine oak, maple, birch, beech, Scots pine, hazel and hawthorn. Cold slopes favour spruce, fir and larch. Mediterranean foliage mixes olive, umbrella pine, cypress, cedar and low scrub. Savanna and tropical masks distinguish dry acacia/baobab sites from humid kapok, palm, banana and hibiscus sites. Aridity reduces population away from water.
5. **Season changes colour and retention separately.** Use the simulation date; shift the Southern Hemisphere by half a year, blending near the equator. Cold sites green up later and fade earlier. Deciduous types stagger leaf-out and autumn loss. Tropical seasonality is weaker; dry-season thinning is separate for baobab, teak, thorn and acacia. Colour endpoints are blended, not switched on calendar days.

### Where the model differs from a field survey

Selection is ordered. An accepted regional or wet-bank draw returns before the general climate mixture. These checks are useful when a species appears in a surprising place:

| Candidate | Geographic or site trigger | Elevation behaviour in the simulator |
|---|---|---|
| Coast redwood | Pacific mask centred on coastal northern California | Regional preference fades between 450 and 950 m |
| Dawn redwood | Central China mask, with a bank bonus | Fades between 1,200 and 1,900 m |
| Blue gum | Australian mask, attenuated by aridity | Fades between 1,500 and 2,100 m |
| Mangrove / coconut | Tropical bank draw | Below 8 m choose mangrove, otherwise coconut. The final gravel-edge filter can reject coconut. Inland low lakes can be false positives for mangrove. |
| Willow / alder / date palm | Non-tropical bank draw | As the highland weight rises this draw weakens. Dry climates favour date palm; away from the savanna the remaining draw is 55% alder and 45% willow. |
| Heather / juniper | Upper mountain scrub draw | Mix rises from the full highland knot to 1.52 times that height. The draw splits 45% juniper and 55% heather. |
| Spruce / fir / larch / Scots pine / juniper / heather | Cool highland, outside the scrub draw | Weights 35 / 30 / 13 / 11 / 6 / 5%. Hot highlands instead use cedar, juniper and heather; the savanna branch uses juniper and heather. |

For a new biome, first choose the water and temperature constraints, then the altitude blend and finally the canopy mixture. Use a soft fade on the **probability** of selection rather than rescaling blades as a substitute for switching species. Keep the site seed unchanged across LOD and clock changes.

## Implementation and checks

- **Scale:** [foliage.hpp](../src/render/foliage.hpp) stores the ranges in species order. Length samples the interval with a stable draw; width uses 76% of that same draw and 24% independent variation. Divide by 1000 to obtain metres. [leaf_art.inl](../src/render/leaf_art.inl) draws three vector variations in normalized coordinates. The cutout fills about 93% along and 94% across. Divide by those fractions when building a quad, and halve the width for the vector from the centre to one edge.
- **Attachment:** [trees.inl](../src/render/trees.inl) stores the stem position relative to tree height but both blade vectors in metres. [scenery.vert](../src/shaders/scenery.vert) scales the attachment with the crown, not the blade. A taller birch does not acquire maple-sized leaves. Wind bends the branch and flutters the tip; [leaf_fall.inl](../src/render/leaf_fall.inl) copies the chosen blade dimensions to transient particles and keeps drift separate.
- **Structure:** grow connected tapered limbs with overlapping sockets and downward roots. Start bark coordinates around each stem and carry the length coordinate along its growth direction. [bark_art.inl](../src/render/bark_art.inl) generates the grain and relief. Keep the centreline, grain direction and taper continuous through elbows; start a new chart at forks.
- **Distance:** full trees are retained to a nominal 300 m, with a 250 m minimum before billboards. The final tree visibility limit is separate. [plant_atlas.inl](../src/render/plant_atlas.inl) builds eight level views, eight elevated views and one overhead view per variant at the midpoint height in the table. These are shared captures, not a new bake for every tree. They approximate individual trees at either end of the height range. Retain the bark mask under the foliage for winter.
- **Subpixel detail:** keep the same physical size on a large and a small tree. The atlas deposits a sample at the midpoint of unresolved blades before its 2× downsample. In the colour pass, only blades projecting below a pixel blend toward a small screen-space sample. This avoids enlarging a visible needle into a broad leaf. The light pass uses the actual geometry.
- **Regression checks:** compare neighbouring variants at both ends of the height interval. Inspect a birch beside a maple, fir beside stone pine, and palm beside banana. Check leaf loss and autumn tint in both hemispheres; look for bare crowns, shifted roots and density jumps at the mesh transition from ground level and from above. See [engine_scene_tests.cpp](../tests/engine_scene_tests.cpp) and [workshop_ui_tests.cpp](../tests/workshop_ui_tests.cpp).
- **Extending the table:** keep species IDs stable. Update the form, blade size, summer colour, climate selection, retention, silhouette, bark and shader palette together. The atlas and shaders currently assume 32 species and two variants; adding a 33rd entry requires changing the indexing and capacity as well.
