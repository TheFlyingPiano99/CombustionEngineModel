#include "ui/primitives.hpp"
#include "release_case.hpp"
#include "render/route_frame_probe.hpp"

namespace SimulatorSandbox {

// Only the isolated preview links the offline cameras. Use the same
// packed meshes, details, publication and Vulkan draws as the worker.
void RouteFrameProbe::loadCases(const std::filesystem::path& root) {
    constexpr float u=test_stand::unitsPerMeter;
    constexpr float datum=200; // translate each flat fixture above the live city
    for(const std::string name:{"dense-junction","riverside-fork","parallel-rail-bridges","grade-separated-loop"}) {
        auto data=route_replay::load(root/(name+".route"));
        auto& snapshot=*data.snapshot;
        route_inspection::packDetails(snapshot);
        for(auto* vertices:{&snapshot.drawing.vertices,&snapshot.details})
            for(auto& v:*vertices) v.position.z+=datum*u;
        for(const auto& face:data.fixture.ground) for(const auto& p:face)
            snapshot.details.push_back({{float(p.x)*u,float(p.y)*u,(datum+float(p.z))*u},
                                        {0,0,1},{.29f,.42f,.22f,0}});
        // The extra fixture terrain replaces the game's solid ground.
        snapshot.detailCasters.resize(snapshot.details.size()/3,1);
        const auto add=[&](std::string suffix,float x,float y,float z,Vector3 direction) {
            views.push_back({data.snapshot,{x*u,y*u,(datum+z)*u},direction,name+"-"+suffix});
        };
        const float altitude=name=="dense-junction"?260.f:465.f;
        add("overhead",0,-altitude*.01f,altitude,{0,.01f,-1});
        if(name=="dense-junction") {
            add("west",-30,0,1.8f,{1,0,-.08f});
            add("east",42,2.7f,1.8f,{-1,-.1f,-.08f});
        } else if(name=="riverside-fork") {
            add("deck",-5,0,12.55f,{-1,0,-.08f});
            add("below",-53,-30,1.8f,{0,1,.04f});
        } else if(name=="parallel-rail-bridges") {
            add("deck",-35,-3,12.76f,{1,0,-.07f});
            add("below",-90,-30,1.8f,{0,1,.04f});
        } else {
            add("deck",0,35,12.55f,{0,-1,-.08f});
            add("below",-30,0,1.8f,{1,0,.04f});
        }
    }
}

} // namespace SimulatorSandbox
