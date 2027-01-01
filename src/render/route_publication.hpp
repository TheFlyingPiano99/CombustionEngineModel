#pragma once
#include "render/route_capture.hpp"
#include "render/route_product.hpp"

namespace SimulatorSandbox {

namespace route_draw {
// A frame takes one reference for all its consumers. The upload owner
// keeps its source alive until the exact same object is ready to draw.
class Publication {
public:
    using Revision=std::shared_ptr<const route_inspection::Snapshot>;
    enum class Result { pending, stale, unavailable, unchanged, installed };
    struct Probe { XY position; Wheel wheel; };

    const Revision& current() const {return active;}
    Result present(const Revision& candidate,const Revision& uploaded,Car* truck) {
        if(!candidate || !uploaded) return Result::pending;
        if(candidate!=uploaded) return Result::stale;
        if(active==candidate) return Result::unchanged;
        if(!candidate->product || !candidate->product->traffic || candidate->drawing.indices.empty() ||
           !candidate->reason.empty() || !candidate->productFailure.empty()) return Result::unavailable;
        // Resolve all four hubs against the same incoming mesh before
        // translating once. A lower road never pulls the truck down.
        if(truck) {
            float rise=0;
            const auto wheels=probes(*truck);
            for(int i=0;i<4;++i) {
                const auto& probe=wheels[i];
                if(candidate->cell && world::routes::geometryTileCentre(probe.position)!=candidate->centre) continue;
                const auto hit=candidate->drawing.contact(probe.position,probe.wheel);
                if(!hit) continue;
                const auto hub=truck->hubPosition(i/2,i%2);
                rise=std::max(rise,float(hit->height)+truck->rideRadius()-hub.z);
            }
            if(rise>0 && std::isfinite(rise)) truck->translateGround(rise);
        }
        active=candidate;
        return Result::installed;
    }

    // A completed empty window needs no GPU upload. Keep the old
    // window while any wheel still uses its surface.
    void withdraw(std::span<const Probe> wheels) {
        if(!active) return;
        for(const auto& probe:wheels)
            if(active->drawing.contact(probe.position,probe.wheel)) return;
        active.reset();
    }

    static std::array<Probe,4> probes(const Car& truck) {
        std::array<Probe,4> out;
        for(int a=0;a<2;++a) for(int w=0;w<2;++w) {
            const auto hub=truck.hubPosition(a,w);
            out[2*a+w]={{hub.x,hub.y},{truck.body.z+1.2,truck.axles[a].wheels[w].groundZ}};
        }
        return out;
    }
private:
    Revision active;
};
}

} // namespace SimulatorSandbox
