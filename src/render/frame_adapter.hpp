#pragma once
#include "render/pipeline/frame.hpp"
#include "render/scene.hpp"
#include "render/scene_depth.hpp"
#include "render/sky_lighting.hpp"
#include "render/foliage.hpp"
#include "world/terrain_lod.hpp"

namespace SimulatorSandbox::frame_adapter {
inline constexpr float unit=test_stand::unitsPerMeter;

inline scene_depth::LocalView localView(const Scene& scene,Vector3 eye) {
    return {eye.z/unit,scene.terrainDatum_m(),scene.terrainRadius()/unit};
}

// Use the displayed pose after build() has applied terrain and origin
// corrections. The streaming lookahead and travel destination stay separate.
inline render::DisplayCamera camera(const Scene& scene,Vector3 eye,Vector3 forward,Vector3 up,
                                    Vector3 target,float halfFov,uint32_t width,uint32_t height,
                                    scene_depth::Partition base,bool globe) {
    using Grid=forward_plus::Grid;
    render::DisplayCamera out{};
    auto right=Vector3Normalize(Vector3CrossProduct(forward,up));
    if(Vector3Length(right)<1e-4f) right={1,0,0};
    const auto vertical=Vector3CrossProduct(right,forward);
    const float tangent=std::tan(halfFov),aspect=float(width)/height;
    out.clusters={Grid(width,height,0),{eye.x,eye.y,eye.z,float(Grid::tile)},
                  {right.x,right.y,right.z,tangent*aspect},
                  {-vertical.x,-vertical.y,-vertical.z,tangent},
                  {forward.x,forward.y,forward.z,float(Grid::slices)},
                  {1.f/width,1.f/height},unit,int32_t(scene.workshopVisible())};
    out.globe=globe;
    out.boundary=base.boundary;
    if(globe) {
        out.nearPlane=.10f;
        out.split=out.farPlane=Vector3Distance(eye,target)+1400.f;
        out.splitMeters=out.split/unit;
    } else {
        const auto planes=localView(scene,eye).planes(base,unit);
        out.nearPlane=planes.near_m*unit;
        out.splitMeters=planes.split_m;
        out.split=planes.split_m*unit;
        out.farPlane=planes.far_m*unit;
        out.cloudRadiusMeters=planes.cloudRadius_m;
    }
    const auto view=MatrixMultiply(MatrixTranslate(-eye.x,-eye.y,-eye.z),MatrixLookAt({},forward,up));
    out.selection=MatrixMultiply(view,MatrixPerspective(2*halfFov,aspect,out.nearPlane,out.farPlane));
    out.nearProjection=scene_depth::projection(out.selection,out.nearPlane,out.split);
    out.nearRelative=scene_depth::eyeRelative(out.selection,out.nearPlane,out.split);
    // The globe has just one depth range. Never form a zero-width far frustum.
    out.farProjection=globe ? out.selection : scene_depth::projection(out.selection,out.split,out.farPlane);
    out.farRelative=globe ? out.nearRelative : scene_depth::eyeRelative(out.selection,out.split,out.farPlane);
    return out;
}

inline render::Environment environment(const Scene& scene,const Scene::Lighting& light,
        const render::DisplayCamera& view,const view_settings::Scenery& ranges,
        Vector2& cloudDrift,float elapsed,float plantUp,const auto& transport,const auto& forecast) {
    render::Environment u{};
    const auto eye=view.clusters.eye;
    const Vector3 rayEye{eye.x,eye.y,eye.z};
    const bool planetMode=view.globe;
    if(!planetMode) u.immersion=scene.immersion(rayEye);
    auto location=scene.locationAt(rayEye);
    float altitude=localView(scene,rayEye).altitude_m;
    if(planetMode) {
        // The overview trackball uses Earth-fixed coordinates, 50 units
        // per radius. Use the same physical sky as orbital free flight.
        location={std::atan2(double(rayEye.z),std::hypot(rayEye.x,rayEye.y))*RAD2DEG,
                  std::atan2(double(rayEye.y),double(rayEye.x))*RAD2DEG,
                  6371000.*(Vector3Length(rayEye)/50.-1.)};
        altitude=float(location.height_m);
    }
    const auto sky=planetMode ? world::skyAt(location,scene.worldClock().now()) : scene.sky();
    const auto direction=[](world::Axis3 a) { return Vector4{float(a[0]),float(a[1]),float(a[2]),0}; };
    u.equatorX=direction(sky.equatorX);
    u.equatorY=direction(sky.equatorY);
    u.pole=direction(sky.pole);
    u.pole.w=planetMode ? 0.f : scene.terrainDatum_m(); // Local z=0 in metres above sea level
    if(!planetMode) u.plants=foliage::palette(foliage::climateAt(location),scene.worldClock().unixSeconds());
    u.impacts=scene.treeImpulses();
    u.impactAge=scene.impulseAge();
    u.moon=direction(sky.moon);
    u.moon.w=float(sky.angularRadius);
    u.lunarNorth=direction(sky.lunarNorth);
    const auto& source = light.lightDirection;
    if(planetMode) {
        // The globe camera rotates in Earth-fixed axes, while its
        // sky is evaluated in the local frame directly below the eye.
        const auto body=sky_light::evaluate(sky,0);
        const auto d=body.direction;
        const world::LocalFrame local(location);
        const auto axis=local.toEcef(world::LocalPosition{d.x,d.y,d.z})-local.originEcef();
        u.itemDirection={float(axis.x),float(axis.y),float(axis.z)};
        u.itemColor=body.direct;
    } else {
        u.itemDirection=source;
        u.itemColor=light.skyColor;
    }
    // The sky and lunar phase always need the Sun, even when the
    // shadow cascades follow the Moon.
    u.skyDirection = {float(sky.sun.east),float(sky.sun.north),float(sky.sun.up),
                      planetMode ? 0.f : scene.cameraRadius()};
    u.source = {source.x,source.y,source.z,0};
    const auto& weather=scene.getWeather();
    if (weather.valid && !planetMode) {
        u.source.w=weather.cloudCover;
        // Approximate lifting condensation level from dew point depression.
        const float base=std::clamp(125.f*(weather.temperature_C-weather.dewPoint_C),250.f,1900.f);
        u.clouds={weather.lowCover,weather.midCover,weather.highCover,base};
        cloudDrift.x+=weather.windEast_m_s*elapsed;
        cloudDrift.y+=weather.windNorth_m_s*elapsed;
        u.wind={cloudDrift.x,cloudDrift.y,0,0};
    }
    u.wind.z=plantUp;
    u.wind.w=std::sqrt(std::max(0.f,1-plantUp*plantUp));
    u.fadeStart = planetMode ? 0.f : scene.fadeStart();
    const auto band=terrain::Lod::regional(scene.loadRadius()/unit);
    u.ranges={band.start*unit,band.end*unit,
              view.splitMeters,view.boundary};
    u.arrivals=scene.buildingFades();
    u.lod={1.f,planetMode ? altitude+6371000.f : view.cloudRadiusMeters,
           weather.valid && !planetMode ? 1.f : 0.f,
           float(std::fmod(scene.weatherSeconds(),2000000.)*(2*std::numbers::pi/2000000.))};
    const auto& horizonMaps=scene.getHorizonWindow();
    for(size_t i=0;i<horizonMaps.size();++i) {
        if(horizonMaps[i]) u.tileMask[i/32]|=1u<<(i%32);
        if(scene.getMapWindow()[i] || transport[i]) u.tileMask[2+i/32]|=1u<<(i%32);
    }
    if(altitude>2000)
        u.globalClouds=forecast(location,true);
    if(altitude>1000 && altitude<600000)
        u.regionalClouds=forecast(location,false);
    const float horizonRatio=planetMode ? 1.f : localView(scene,rayEye).horizonRatio();
    u.aerial={float(location.latitude_deg*DEG2RAD),float(location.longitude_deg*DEG2RAD),horizonRatio,
              std::min(ranges.buildingReach(),scene.buildingRadiusLimit()/unit)};
    u.flight={0,0,altitude,std::clamp((altitude-55000)/20000,0.f,1.f)};
    u.terrainRange = {scene.terrainRadius()/world::StreamPolicy::fadeScale,scene.terrainRadius(),
                      scene.localSnowLine_m(),0};
    u.farMeters = view.farPlane/unit;
    u.skyColor = {light.skyColor.x, light.skyColor.y, light.skyColor.z, unit};
    u.ambient = {light.ambient.x, light.ambient.y, light.ambient.z, scene.rainIntensity()};
    u.wetness={scene.groundWetness().film,scene.groundWetness().soil};
    u.hallMin = {light.hallMin.x, light.hallMin.y, light.hallMin.z - 1, float(std::fmod(scene.weatherSeconds(),1000.))};
    const bool ford=scene.truck.driving && scene.truck.water && scene.truckInFrame();
    const auto& water = ford ? *scene.truck.water : scene.boat.water;
    const float quay = ford ? 0.f : light.hallMax.x + 2 * unit;
    static_assert(std::tuple_size_v<decltype(water.waves.modes)> == std::tuple_size_v<decltype(u.canalWaves)>);
    for (size_t i = 0; i < water.waves.modes.size(); ++i) {
        const auto& m = water.waves.modes[i];
        const float kx = m.kx/unit;
        u.canalWaves[i] = {kx, m.ky/unit,
                           water.phaseAt(m) - kx*quay, m.amplitude};
    }
    u.hallMax = {light.hallMax.x, light.hallMax.y, light.hallMax.z + 20, 0.62f};
    u.wakeBounds=scene.wakeBounds();
    u.rooms={light.rooms.hour,light.rooms.darkness,light.rooms.evening,light.rooms.day};
    return u;
}
}
