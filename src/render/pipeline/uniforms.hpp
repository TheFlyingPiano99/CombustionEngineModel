#pragma once
#include "admission.hpp"
#include "frame.hpp"
#include <algorithm>

namespace SimulatorSandbox::render {

// Binding 0 in lighting.glsl (std140). Keep the capture format and the
// application and standalone clients on the same layout.
struct SunUniform {
    float16 viewProjection;
    Vector4 tile; // xy: pixel origin, z: side in pixels, w: radius in scene units
};
struct LightingUniform {
    forward_plus::View clusters;
    float16 lampViewProjection;
    Vector4 lampPosition;    // w: range
    Vector4 lampColor;       // w: a shadow map texel
    Vector4 lampAxis;        // w: shadow strength
    Vector4 skyDirection;
    Vector4 skyColor;
    Vector4 ambient;
    Vector4 hallMin;
    Vector4 hallMax;         // w: how much of the sky reaches under the roof
    Vector2 wetness; // surface film, retained soil moisture
    float fadeStart, farMeters;
    std::array<Vector4,8> canalWaves;
    Vector4 equatorX, equatorY, pole, moon, lunarNorth, wakeBounds;
    Vector4 rooms;
    Vector4 terrainRange; // xy: coarse fade, z: snowline, w: active mud atlas word offset
    Vector4 fleet; // xy: mud track centre (m), z: farthest local light depth, w: lit vehicle rigs
    Vector4 sunEye; // w: additional light-space depth for offscreen casters
    std::array<SunUniform,3> sun;
    Vector4 source; // xyz direction to the shadow caster's light, w total cloud cover
    Vector4 clouds; // low, middle, high cover and low cloud base in metres
    Vector4 wind;   // xy horizontal cloud drift in metres
    Vector4 immersion; // surface m, depth m (zero in air), east/north grade
    decltype(Environment::plants) plants;
    std::array<Vector4,4> impacts;
    std::array<float,4> impactAge;
    Vector4 ranges; // xy detail atlas fade, z split (m), w depth at split
    decltype(Environment::arrivals) arrivals;
    Vector4 aerial; // latitude, longitude (rad), cone radius and building cutoff (m)
    Vector4 flight; // atlas word offsets, altitude above datum, globe blend
    Vector4 lod; // aerial scale, horizontal cloud reach (m), local weather, synoptic drift
    std::array<uint32_t,4> tileMask; // two 64-bit masks: horizon and detailed ground
    CloudField globalClouds,regionalClouds;
    Vector4 roadPatch; // published mesh centre and radius, in scene units
    std::array<Vector4,256> routeCoverage;
};
static_assert(sizeof(SunUniform)==80 && sizeof(CloudField)==17*16);
static_assert(sizeof(LightingUniform)==11408 && offsetof(LightingUniform,skyDirection)==208 &&
              offsetof(LightingUniform,plants)==896 && offsetof(LightingUniform,flight)==6704);

inline LightingUniform packEnvironment(const Environment& env) {
    LightingUniform u{};
    u.equatorX=env.equatorX;
    u.equatorY=env.equatorY;
    u.pole=env.pole;
    u.moon=env.moon;
    u.lunarNorth=env.lunarNorth;
    u.skyDirection=env.skyDirection;
    u.skyColor=env.skyColor;
    u.ambient=env.ambient;
    u.source=env.source;
    u.clouds=env.clouds;
    u.wind=env.wind;
    u.globalClouds=env.globalClouds;
    u.regionalClouds=env.regionalClouds;
    u.hallMin=env.hallMin;
    u.hallMax=env.hallMax;
    u.rooms=env.rooms;
    u.immersion=env.immersion;
    u.wakeBounds=env.wakeBounds;
    u.canalWaves=env.canalWaves;
    u.wetness=env.wetness;
    u.fadeStart=env.fadeStart;
    u.farMeters=env.farMeters;
    u.ranges=env.ranges;
    u.lod=env.lod;
    u.aerial=env.aerial;
    u.flight=env.flight;
    u.terrainRange=env.terrainRange;
    u.tileMask=env.tileMask;
    u.arrivals=env.arrivals;
    u.plants=env.plants;
    u.impacts=env.impacts;
    u.impactAge=env.impactAge;
    return u;
}

inline void packLamp(LightingUniform& u,const Point& lamp,Vector3 lampAxis,float strength,uint32_t shadowMapSize) {
    const Vector3 bulb = lamp.position;
    const Vector3 axis = Vector3Normalize(lampAxis);
    const Vector3 up = std::abs(axis.x) > 0.9f ? Vector3{0, 1, 0} : Vector3{1, 0, 0};
    const auto lampView = MatrixLookAt(bulb, Vector3Add(bulb, axis), up);
    const auto lampProjection = MatrixPerspective(140.0 * DEG2RAD, 1.0, 0.3, 120.0);
    u.lampViewProjection = MatrixToFloatV(MatrixMultiply(lampView, lampProjection));
    u.lampPosition = {bulb.x, bulb.y, bulb.z, lamp.range};
    u.lampColor = {lamp.color.x, lamp.color.y, lamp.color.z, 1.0f / float(shadowMapSize)};
    u.lampAxis = {axis.x, axis.y, axis.z, strength};
}

inline void packRigs(std::vector<forward_plus::VehicleUniform>& vehicles,std::span<const Rig> eligible,
                     std::span<const Rig> direct,float unit) {
    vehicles.resize(eligible.size()+direct.size());
    const auto writeBeam=[unit](forward_plus::BeamUniform& out,const Beam& beam) {
        const auto p=beam.position;
        // Both the caster and receiver use this exact [0,w] projection.
        // Translate before projecting to avoid subtracting kilometre-scale
        // coordinates in two independently rounded depth calculations.
        out.viewProjection=scene_depth::shadow(MatrixToFloatV(beam.projection(unit,true)));
        out.position={p.x,p.y,p.z,beam.reach};
        out.color={beam.color.x,beam.color.y,beam.color.z,beam.headlight?1.f:0.f};
        out.tile=beam.shadowTile;
    };
    for(size_t i=0;i<vehicles.size();++i) {
        const auto& rig=i<eligible.size() ? eligible[i] : direct[i-eligible.size()];
        auto& out=vehicles[i];
        out.lantern=int32_t(rig.lantern);
        // Direct-only records never inherit a prior frame's atlas address.
        out.shadowStrength=i<eligible.size() ? rig.shadowStrength : 0.f;
        for(uint32_t j=0;j<rig.count;++j) {
            writeBeam(out.faces[j],rig.faces[j]);
            if(!out.shadowStrength) out.faces[j].tile={0,0,rig.faces[j].headlight ? 512.f : 256.f,-1};
        }
    }
}

inline void packClusters(LightingUniform& u,forward_plus::View view,uint32_t width,uint32_t height,
                         std::span<const LocalLight> lights) {
    const Vector3 rayEye{view.eye.x,view.eye.y,view.eye.z};
    const Vector3 rayForward{view.forward.x,view.forward.y,view.forward.z};
    u.fleet.z=0;
    // Distant terrain and scenery need not read even the mask summaries.
    for(const auto& source:lights) {
        const auto s=source.sphere;
        const auto delta=Vector3Subtract({s.x,s.y,s.z},rayEye);
        u.fleet.z=std::max(u.fleet.z,Vector3DotProduct(delta,rayForward)+s.w);
    }
    u.fleet.z+=.025f*view.unit;
    u.clusters=view;
    u.clusters.grid=forward_plus::Grid(width,height,uint32_t(lights.size()));
}
} // namespace SimulatorSandbox::render
