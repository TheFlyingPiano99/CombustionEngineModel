#include "render/shadow_probe.hpp"
#include <iostream>
#include <string>

using namespace SimulatorSandbox;
using namespace SimulatorSandbox::render;

int main() try {
    ShadowProbe probe;
    probe.storage=1;
    RenderFrame frame{};
    frame.device=1;
    auto& g=frame.geometry;
    g.depth.reset(1,1,1);
    auto& view=g.depth.begin({},{0,0,2,0},0,0);
    std::array<Rig,1> rigs{};
    rigs[0].count=1;
    rigs[0].faces[0].reach=8;
    std::vector<SceneVertex> vertices(3);
    std::array<uint32_t,4> sample{};
    const auto observe=[&](bool unchanged) {
        ++frame.id;
        const auto report=probe.track(frame,vertices,rigs,{},1,1,1);
        if(report.local!=1 || report.unchanged!=uint32_t(unchanged))
            throw std::runtime_error("Wrong reuse decision at step "+std::to_string(frame.id));
    };
    // Timing runs must publish completed history without any pixel snapshots.
    observe(false);
    probe.completeTimed();
    observe(true);
    probe.completeTimed();
    if(probe.texels || !probe.trials.empty() || !probe.baseline.empty())
        throw std::runtime_error("Timing run retained readback state");
    ++frame.origin;
    // Each event supplies a different forced-redraw tile. The unchanged
    // successor must also compare that tile against its completed predecessor.
    const auto changed=[&] {
        ++sample[3];
        observe(false);
        probe.complete(sample);
        observe(true);
        probe.complete(sample);
    };
    changed();
    g.depth.add(0,3);
    changed();
    vertices[2].position.z=4;
    changed();
    g.depth.draws.clear();
    view.casters.count=0;
    changed();
    g.skin.resize(3);
    view.character=true;
    changed();
    g.skin[1].position.x=5;
    changed();
    g.scenery[2].push_back({{2,1},InstanceDraw::Kind::plant,{0,1}});
    changed();
    view.camera.grassWind.z+=.125f;
    changed();
    frame.environment.impacts[0].z=1;
    changed();
    frame.environment.impactAge[0]=.2f;
    changed();
    frame.environment.plants[1].w=.5f;
    changed();
    ++probe.alpha;
    changed();
    ++probe.scenery;
    changed();
    ++frame.origin;
    changed();
    ++frame.device;
    changed();
    ++probe.storage;
    changed();
    rigs[0].faces[0].position.z=1;
    changed();
    view.camera.viewProjection.v[0]=1;
    changed();
    // A changed colour camera does not affect a stable light-space view.
    frame.camera.nearProjection.m0=2;
    observe(true);
    probe.complete(sample);
    // Ensure an actual depth discrepancy cannot pass on key equality alone.
    observe(true);
    ++sample[0];
    try { probe.complete(sample); }
    catch(const std::runtime_error&) {return 0;}
    throw std::runtime_error("Accepted a false shadow cache hit");
} catch(const std::exception& e) {
    std::cerr<<e.what()<<'\n';
    return 1;
}
