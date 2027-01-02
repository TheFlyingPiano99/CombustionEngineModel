#pragma once
#include "pipeline/shadows.hpp"

namespace SimulatorSandbox::forward_plus {
// Application domains keep producer IDs disjoint without sacrificing any
// bits of a traffic, fleet or railway service identifier.
enum class Domain : uint32_t {fleet,traffic,railway,workshop,exhaust};

template<class Lighting>
void collect(std::vector<render::LocalLight>& out,const Lighting& lights,float unit) {
    using render::Profile;
    out.clear();
    uint32_t rig=0;
    for(const auto* group:{&lights.vehicles,&lights.unshadowed}) for(const auto& v:*group) {
        if(v.lantern) {
            // The six cameras belong to a single omnidirectional emitter.
            out.push_back({{v.id,v.domain,0},{v.center.x,v.center.y,v.center.z,v.radius},v.center,{},
                           v.faces[0].color,v.radius,0,v.shadowStrength,Profile::lantern,8*rig});
        } else for(uint32_t j=0;j<v.count;++j) {
            const auto& b=v.faces[j];
            out.push_back({{v.id,v.domain,b.mount},spotBounds(b.position,b.axis,b.reach,b.halfAngle,unit),
                           b.position,b.axis,b.color,b.reach,b.halfAngle,v.shadowStrength,
                           b.headlight ? Profile::lowBeam : Profile::spot,8*rig+j});
        }
        ++rig;
    }
    // toonStep vanishes at .02. Keep the physical falloff range separate
    // from the conservative cutoff for an aligned receiver.
    const auto& lamp=lights.lamp;
    const auto p=lamp.position;
    if(Vector3LengthSqr(lamp.color)>0)
        out.push_back({{0,uint32_t(Domain::workshop),0},{p.x,p.y,p.z,7*lamp.range},p,
                       Vector3Normalize(lights.lampAxis),lamp.color,lamp.range,std::acos(.34f),
                       lights.lampShadow,Profile::lamp,Light::workshop});
    for(const auto& f:lights.flames)
        out.push_back({{f.id,uint32_t(Domain::exhaust),0},{f.position.x,f.position.y,f.position.z,5*f.range},
                       f.position,{},f.color,f.range,0,0,Profile::flame,Light::flame});
}
} // namespace SimulatorSandbox::forward_plus
