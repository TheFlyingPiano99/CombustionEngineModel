#pragma once
#include <algorithm>
#include <cmath>

namespace terrain {
// The GPU can follow every small FPS adjustment. Quantize mesh changes
// separately so a stationary camera does not keep rebuilding the terrain.
struct Lod {
    int step=10;
    static Lod forQuality(float q) { return {std::clamp(int(std::round(q*10)),2,11)}; }
    // Prefetch through the upper edge of this mesh band, so continuous
    // GPU range changes never outrun a stationary tile plan.
    float preloadScale() const { return std::min(1.1f,step*.1f+.05f); }
    // Leave room for the chase camera and the spline's neighbour taps.
    static constexpr float core_m=560;
    float fine_m() const { return std::max(core_m,step*100.f); }
    float blend_m() const { return float(std::max(200,step*80)); }
    // The projected UV lattice needs a multiple of eight cells. Include
    // 120 m for recentring and 80 m for the join to the outer triangles.
    int inner() const { return 8*int(std::ceil((fine_m()+200)/80)); }
    int middle() const { return 8*std::max(2,(4*step+5)/10); }
    int outer() const { return 8*std::max(4,(7*step+5)/10); }
    struct Band { float start,end; };
    static Band regional(float radius,float q) {
        // Never sample outside the resident atlas. At high FPS widen
        // the full-resolution portion instead of wrapping to stale tiles.
        const float end=std::min(radius,std::max(1200.f,radius*q));
        return {std::min(.92f*end,std::max(.8f*end,.8f*radius*q)),end};
    }
};
}
