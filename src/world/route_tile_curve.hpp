#pragma once
#include "world/map_tile.hpp"
#include "world/route_curve.hpp"

namespace SimulatorSandbox {

namespace world::routes {
inline mvt::Path tilePath(TileKey key,std::span<const PlanSample> plan) {
    constexpr double scale=1<<(elevationZoom-generalZoom);
    mvt::Path path;
    path.reserve(plan.size());
    for(const auto& sample:plan) {
        const auto p=sample.mercator;
        path.push_back({float((p.x/scale-key.x)*MapTile::side),float((p.y/scale-key.y)*MapTile::side)});
    }
    return path;
}

// First paint can precede neighbourhood assembly. Keep the source bytes
// intact so joining tile seams never fits a curve through sampled strokes.
inline void projectTileCurve(TileKey key,mvt::Path& path,bool rail) {
    if(key.zoom!=generalZoom || path.size()<3) return;
    constexpr double scale=1<<(elevationZoom-generalZoom);
    Way way{};
    way.attributes.mode=rail?Mode::rail:Mode::road;
    way.points.reserve(path.size());
    for(auto p:path) {
        XY q{(key.x+double(p.x)/MapTile::side)*scale,(key.y+double(p.y)/MapTile::side)*scale};
        if(way.points.empty() || way.points.back()!=q) way.points.push_back(q);
    }
    if(way.points.size()>2) path=tilePath(key,planCurve(way,LocalFrame(tileCenter(key))));
}
}

} // namespace SimulatorSandbox
