# Clipper2 2.0.1

This subset of Angus Johnson's [Clipper2](https://github.com/AngusJohnson/Clipper2) comes from the locally cached C++ distribution. It includes the original headers, Boolean engine and constrained triangulator. The files were checked byte for byte against the cache. See [LICENSE](LICENSE) for the Boost Software License 1.0. Keep the notice and license with redistributed sources.

The terrain worker needs polygon union with holes, differences for containment checks and triangulation in offline builds. These operations share a single signed integer grid. Only the adapter in `src/world/route_plan.cpp` uses this library. Offset and rectangle clipping implementations are unused. The triangulator is labelled beta upstream. The adapter checks coordinates, operation status, winding and area. Keep geometry in local metres and pass only disjoint contours with consistent winding to triangulation.

`road_placement` exercises a 20 micrometre overlap, a central island, a millimetre-wide return, invalid coordinates and 2,048 overlapping strips. A contour with more than 262,144 samples must preserve both its own area and a separate neighbouring component. Worker memory accounting must also cover temporary buffers and output growth.
