#include "editor/engine_document.hpp"
#include "render/engine_scene.hpp"
#include "render/pipe_joints.hpp"
#include <iostream>

namespace {
    constexpr float u = test_stand::unitsPerMeter;

    void require(bool condition, const char* message) {
        if (!condition) throw std::runtime_error(message);
    }

    // Look for a continuous shaft wall in the opaque hub geometry. The case,
    // a cap at either end or the X-ray selection highlight must not count.
    bool hasShaft(const EngineScene& scene, const ShaftLayout<float>& shaft) {
        const auto& mesh = scene.getPropellerVertices();
        const float start = std::min(shaft.from_m[0], shaft.to_m[0]);
        const float end = std::max(shaft.from_m[0], shaft.to_m[0]);
        for (std::size_t i = 0; i < scene.getHubVertexCount(); i += 3) {
            float lo = end, hi = start;
            bool wall = true;
            for (int j = 0; j < 3; ++j) {
                const auto p = mesh[i+j].position;
                lo = std::min(lo, p.x / u);
                hi = std::max(hi, p.x / u);
                wall &= std::abs(std::hypot(p.y, p.z) / u - shaft.radius_m) < 1e-5f;
            }
            if (wall && lo <= start + 1e-5f && hi >= end - 1e-5f) return true;
        }
        return false;
    }

    void checkStand(const EngineLayout<float>& layout, bool radial) {
        const auto mount = test_stand::radialMount(layout);
        require(bool(mount) == radial, "Wrong stand adapter for cylinder layout");
        if (!mount) return;
        require(shellContains(layout.shell, {mount->rearX_m, 0, mount->caseRadius_m}, 1e-5f),
                "Rear adapter must meet the crankcase");
        for (const auto& c : layout.cylinders) {
            require(mount->rearX_m < c.axialPosition_m - .5f*c.bore_m, "Ring overlaps a cylinder");
            require(mount->clearance_m > -c.point(c.headDistance_m())[2] + c.bore_m,
                    "Beam must clear the lower heads");
        }
    }
}

int main(int argc, char** argv) try {
    require(argc == 2, "Expected engine directory");
    world::PlanetWorld planet;
    require(std::abs(planet.location().latitude_deg - 47.4318) < 1e-9,
            "The default workshop must be at the Budapest Danube shipyard");
    const auto weather = world::parseOpenMeteo(
        R"({"current":{"temperature_2m":18.5,"relative_humidity_2m":71,"surface_pressure":1012.4,
           "wind_speed_10m":5,"wind_direction_10m":90,"cloud_cover":62,"precipitation":1.2,
           "snowfall":0,"weather_code":61}})", 1234.0);
    require(weather.valid && std::abs(weather.temperature_C - 18.5f) < 1e-4f,
            "Weather JSON temperature must be parsed");
    require(std::abs(weather.relativeHumidity - .71f) < 1e-4f
                && std::abs(weather.pressure_kPa - 101.24f) < 1e-3f,
            "Weather humidity and pressure must use simulation units");
    require(weather.windEast_m_s < -4.99f && std::abs(weather.windNorth_m_s) < 1e-4f,
            "Meteorological wind direction must become an ENU wind-to vector");
    require(std::abs(weather.cloudCover - .62f) < 1e-4f && weather.precipitation_mm_h > 1.19f,
            "Cloud and precipitation fields must be retained");
    require(std::abs(world::terrariumElevation(128, 0, 0) + 0.0f) < 1e-4f,
            "Terrarium RGB elevation decoding must preserve the zero datum");
    const auto localTiles = world::TileStreamPlanner{}.visibleTiles(planet.location(), 0);
    require(localTiles.size() == 9 && localTiles.front() == world::tileFor(planet.location(), 15),
            "Local terrain must preload only the centred 3x3 bubble");
    const auto globalTiles = world::TileStreamPlanner{}.visibleTiles(planet.location(), 10'000'000);
    require(globalTiles.size() == 1 && globalTiles.front().zoom == 3,
            "Planet view must retain only one coarse tile instead of downloading the whole globe");
    const auto budapestTile = world::tileFor(planet.location(), 15);
    require(world::tileCenter(budapestTile).valid(), "A streamed tile must have a valid globe centre");
    for (std::size_t i = 0; i < world::workshopLocations.size(); ++i) {
        planet.teleportTo(i);
        require(planet.workshopIndex() == i && planet.location().valid(),
                "Workshop teleport must preserve a valid WGS-84 location");
        const auto local = planet.localFrame().toLocal(world::LocalFrame::toEcef(planet.location()));
        require(std::hypot(local.east_m, local.north_m, local.up_m) < 0.01f,
                "The local frame must keep its origin numerically stable");
    }
    const auto farAway = world::LocalFrame::toEcef(world::Geodetic{-33.8688, 151.2093, 0});
    require(planet.rebaseIfNeeded(farAway, 2048), "Long-distance travel must rebase the floating origin");
    require(std::hypot(planet.floatingOrigin().frame().toLocal(farAway).east_m,
                       planet.floatingOrigin().frame().toLocal(farAway).north_m,
                       planet.floatingOrigin().frame().toLocal(farAway).up_m) < 0.01f,
            "Rebasing must keep the active camera near the float origin");
    PipeRoute<float> a{PipeRole::oil,{},{{0,0,0},{.1f,0,0}},.01f};
    PipeRoute<float> b{PipeRole::oil,{},{{.1f,0,0},{.1f,.1f,0}},.01f};
    PipeRoute<float> elbow{PipeRole::oil,{},{{.08f,0,0},{.1f,0,0},{.1f,.02f,0}},.01f};
    pipe_mesh::seat(a,elbow);
    pipe_mesh::seat(b,elbow);
    require(a.path_m.back()[0]>.08f && a.path_m.back()[0]<.09f &&
            b.path_m.front()[1]>.01f && b.path_m.front()[1]<.02f,"Elbow must replace both square ends");
    auto scene = std::make_unique<EngineScene>();
    scene->boat.install(std::filesystem::path(argv[1]) / "canal-launch.xml");
    scene->setEngineerEnabled(false);
    scene->setSmokeLines(false);
    scene->setWing(false);
    for (auto name : engine_document::stockNames) {
        std::cout << name << std::endl;
        const auto doc = engine_document::load<float>(std::filesystem::path(argv[1]) / (std::string(name) + ".xml"));
        auto engine = doc.assemble(doc.design);
        auto state = engine.getEngineSceneState(doc.exhaustPipes, doc.tailpipes, true);
        state.model = doc.model;
        const auto& layout = *state.layout;
        const auto shaft = std::ranges::find(layout.shafts, ShaftRole::propeller, &ShaftLayout<float>::role);
        require(shaft != layout.shafts.end(), "Missing stock output shaft");
        checkStand(layout, name == "continental-r975-c4");

        state.propellerAngle_rad = 1.2f;
        const Vector3 hub{state.propellerHubX_m * u, 0, 0};
        const auto mount = doc.propeller.hubGeometry();
        if (name == "continental-r975-c4") {
            // The direct-drive hub sits just beyond the tapered nose, not at the V12 stand datum.
            float nose = 0;
            for (const auto& part : layout.shell)
                nose = std::max({nose, part.a_m[0], part.b_m[0]});
            const float gap = state.propellerHubX_m - mount.rear * state.propellerDiameter_m * .5f - nose;
            require(gap > 0 && gap < .06f, "Radial hub must clear the nose without a long extension");
        }
        require(shaft->to_m[0] >= state.propellerHubX_m - mount.rear * state.propellerDiameter_m * .5f,
                "Stock shaft must reach the hub back plate");
        require(Vector3Distance(Vector3Transform(hub, scene->getPropellerTransform(state)), hub) < 1e-5f,
                "The shutter must place the hub on the output axis, even above a lowered crank");
        state.block.orientation_rad = {.004f, -.002f, .001f};
        state.block.position_m = {.001f, 0, -.002f};
        for (bool xray : {false, true}) {
            scene->setXRay(xray);
            scene->build(state);
            if (name == "v8" && !xray) {
                const auto eye = Vector3Scale({-3.5f,1,.6f}, u);
                const auto pick = [&](Vector3 offset) {
                    const auto point = Vector3Add(scene->boatPosition(), Vector3Scale(offset, u));
                    return scene->pickBoat(eye, Vector3Normalize(Vector3Subtract(point, eye))).has_value();
                };
                require(pick({0,0,.30f}), "Clicking the visible hull should board the launch");
                require(pick({0,.6f,1.8f}), "Clicking the striped canopy should board the launch");
                require(!pick({0,-1.45f,1.6f}), "Empty space above the stern must not board the launch");
            }
            require(hasShaft(*scene, *shaft), "Output shaft missing from rotor");
            std::vector<Matrix> transforms;
            scene->getMovingPartTransforms(state, transforms);
            const auto pose = scene->getPropellerTransform(state);
            for (Vector3 p : {hub, Vector3{0,1,0}, Vector3{0,0,1}})
                require(Vector3Distance(Vector3Transform(p, transforms.front()), Vector3Transform(p, pose)) < 1e-5f,
                        "Shutter and opaque rotor disagree under block motion");
        }

        view_settings::XRayGroups groups;
        groups[view_settings::XRayGroup::drive] = false;
        scene->setXRayGroups(groups);
        scene->build(state);
        require(!hasShaft(*scene, *shaft), "Hidden drive still visible");
        scene->setXRayGroups({});

        if (doc.propeller.bladeType==BladeType::marine) {
            scene->boat.board();
            scene->boat.advance(.02f,{});
            const auto& view=scene->build(state);
            const auto first=view.begin()+scene->getGlassVertexStart();
            const auto end=view.begin()+scene->getSortedGlassStart();
            require(first<end && std::none_of(view.begin(),first,[](const auto& v){return v.material.w<=-4;}),
                    "Opaque geometry must not hide the submerged shaft");
            const auto surface=std::find_if(first,end,[](const auto& v){return v.material.w==-5;});
            require(surface!=end && std::any_of(surface,end,[&](const auto& v){
                return std::abs(v.position.z-surface->position.z)>.01f*u;
            }),"Depth-aware water surface must contain wave relief");
            scene->boat.dock();
        }
        const auto removed = *shaft;
        auto stripped = std::make_shared<EngineLayout<float>>(layout);
        std::erase_if(stripped->shafts, [](const auto& s) { return s.role == ShaftRole::propeller; });
        state.layout = stripped;
        scene->setXRay(false);
        scene->build(state);
        require(!hasShaft(*scene, removed), "A removed shaft must not be redrawn as hub hardware");
    }
} catch (const std::exception& e) {
    std::cerr << e.what() << std::endl;
    return 1;
}
