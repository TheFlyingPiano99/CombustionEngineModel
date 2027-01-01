#pragma once
#include "pipeline/lighting.hpp"

namespace SimulatorSandbox {

// Scene adapter. Keep producer-specific traversal outside the renderer.
namespace forward_plus {
template<class Lighting>
void collect(std::vector<Light>& out,const Lighting& lights,float unit) {
    out.clear();
    uint32_t rig=0;
    for(const auto* group:{&lights.vehicles,&lights.unshadowed}) for(const auto& v:*group) {
        if(v.lantern) {
            out.push_back({{v.center.x,v.center.y,v.center.z,v.radius},{},8*rig});
        } else for(uint32_t j=0;j<v.count;++j) {
            const auto& b=v.faces[j];
            out.push_back({spotBounds(b.position,b.axis,b.reach,b.halfAngle,unit),{},8*rig+j});
        }
        ++rig;
    }
    // toonStep is exactly zero at and below .02. Bound even an aligned
    // receiver: 1/(1+r²) for the lamp, 1/(1+2r²) for a flame.
    const auto& lamp=lights.lamp;
    const auto p=lamp.position;
    if(Vector3LengthSqr(lamp.color)>0)
        out.push_back({{p.x,p.y,p.z,7*lamp.range},lamp.color,Light::workshop});
    for(const auto& f:lights.flames)
        out.push_back({{f.position.x,f.position.y,f.position.z,5*f.range},f.color,Light::flame});
}
} // namespace forward_plus

} // namespace SimulatorSandbox
