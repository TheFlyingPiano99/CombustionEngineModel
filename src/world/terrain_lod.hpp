#pragma once

namespace SimulatorSandbox {

namespace terrain {
// A fixed ground lattice. The frame-rate controller only moves object
// mesh/card transitions; it never resizes the terrain or its atlas.
struct Lod {
    static constexpr float core_m=560;
    static constexpr float fine_m() { return 1000; }
    // Multiples of eight, including 120 m for recentring and 80 m for
    // the join between the 10 m lattice and the outer triangles.
    static constexpr int inner() { return 120; }
    static constexpr int middle() { return 32; }
    static constexpr int outer() { return 56; }
    struct Band { float start,end; };
    static constexpr Band regional(float radius) { return {.8f*radius,radius}; }
};
}

} // namespace SimulatorSandbox
