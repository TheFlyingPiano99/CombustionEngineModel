#include "editor/engine_document.hpp"
#include "app/propeller_controls.hpp"
#include "app/performance_run.hpp"
#include "app/edit_history.hpp"
#include "audio/workshop_sound.hpp"
#include "audio/master_volume.hpp"
#include "editor/engine_toolbox.hpp"
#include "workshop/test_stand.hpp"
#include <fstream>
#include <iostream>

using namespace engine_document;
using Engine = CombustionEngine<float>;

void require(bool ok, const char* message) {
    if (!ok) throw std::runtime_error(message);
}

void checkMasterVolume() {
    MasterVolume engine(48000), workshop(44100);
    MasterVolume::setGain(.25f);
    for (auto* stream : {&engine, &workshop}) {
        std::int16_t stereo[]{12000, -8000};
        stream->apply(stereo, 1);
        require(stereo[0] == 3000 && stereo[1] == -2000, "Both devices need the same stereo master gain");
    }
    MasterVolume::setGain(0);
    for (auto* stream : {&engine, &workshop}) {
        std::array<std::int16_t, 1000> block;
        block.fill(10000);
        stream->apply(block.data(), block.size() / 2);
        require(block.front() > 0 && block.back() == 0, "Mute must ramp both devices to silence");
    }
    MasterVolume::setGain(1);
}

void checkWorkshopSound() {
    WorkshopSound sound;
    constexpr double dt = 1.0 / 48000;
    require(sound.process(dt) == 0, "Resting voices should be silent");
    sound.click();
    double peak = 0;
    for (int i = 0; i < 2000; ++i) peak = std::max(peak, std::abs(sound.process(dt)));
    require(peak > .01 && peak < .1 && sound.process(dt) == 0, "Contact must be mild and brief");

    std::array<int, 6> crossings{};
    for (std::size_t active = 0; active < crossings.size(); ++active) {
        WorkshopSound voice;
        WorkshopSound::Speeds speeds{};
        speeds[active] = 1;
        voice.setSpeeds(speeds);
        for (int i = 0; i < 12000; ++i) voice.process(dt);
        double previous = 0;
        for (int i = 0; i < 48000; ++i) {
            const double value = voice.process(dt);
            require(std::abs(value) < .03, "Pump level out of range");
            if (previous < 0 && value >= 0) ++crossings[active];
            previous = value;
        }
        require(crossings[active] > 50, "Running pump is silent");
        voice.setSpeeds({});
        for (int i = 0; i < 12000; ++i) voice.process(dt);
        require(voice.process(dt) == 0, "Pump did not stop");
    }
    std::ranges::sort(crossings);
    require(std::ranges::adjacent_find(crossings) == crossings.end(), "Pump voices must differ");
}

void checkPumpDrive(Engine& engine) {
    engine.switchOffElectricalSystems();
    using R = ElectricDeviceRole;
    for (auto role : {R::fuelPump, R::primingPump, R::coolantPump}) engine.setElectricLoadSwitch(role, true);
    for (int i = 0; i < 250; ++i) engine.evolveState(.00002f);
    const auto unpowered = engine.pumpSoundSpeeds();
    require(unpowered[0] == 0 && unpowered[1] == 0 && unpowered[2] == 0, "Unpowered motors must not spin");
    // The gas solver can rock the shaft a fraction of a revolution per hour.
    WorkshopSound voices;
    voices.setSpeeds(unpowered);
    for (int i = 0; i < 4800; ++i)
        require(voices.process(1.0 / 48000) == 0, "Unpowered pumps should be silent");
    engine.setBatteryMaster(true);
    for (int i = 0; i < 2500; ++i) engine.evolveState(.00002f);
    const auto running = engine.pumpSoundSpeeds();
    for (int i = 0; i < 3; ++i) require(running[i] > 0, "Powered electric pump did not spin up");
    engine.setElectricLoadSwitch(R::primingPump, false);
    for (int i = 0; i < 500; ++i) engine.evolveState(.00002f);
    const auto after = engine.pumpSoundSpeeds();
    require(after[1] < running[1] && after[0] > running[0] && after[2] > running[2],
            "Opening the primer switch should only slow the oil motor");
}

void checkGovernor(Document d) {
    namespace controls = propeller_controls;
    auto engine = d.assemble(d.design);
    const controls::Setup original(d);
    const auto prefix = "governor-" + std::to_string(int(d.model));
    const auto manualFile = std::filesystem::current_path() / (prefix + "-manual.xml");
    const auto governedFile = std::filesystem::current_path() / (prefix + "-automatic.xml");
    const auto start = controls::reading(engine);
    require(engine.getEngineLayout()->governor.has_value() == d.propeller.variablePitch,
            "Only variable hubs should install a governor");
    if (!d.propeller.variablePitch) {
        controls::apply(engine, {.toggleGovernor = true}, d);
        require(!controls::reading(engine), "A fixed hub must ignore the governor");
        // The same engine can be fitted with a variable hub at the desk.
        d.propeller.variablePitch = true;
        engine.reconfigurePropeller(d.propeller);
        engine.setPropellerGovernorEngineRPM(d.governorRPM);
    }
    const auto snapshot = engine.getEngineSceneState(d.exhaustPipes, d.tailpipes, true);
    require(snapshot.layout->governor && snapshot.governor && snapshot.governor->pumpFlow_m3_s == 0,
            "A stopped hub cannot drive the governor pump");
    const auto& mount = *snapshot.layout->governor;
    const auto back = d.hubX_m - .5f * d.propeller.diameter_m * d.propeller.hubGeometry().rear;
    require(mount.centre_m[0] + mount.radius_m < back, "Governor intersects the rotating backplate");
    if (d.model == EngineSceneModel::v8) {
        for (const auto& route : snapshot.layout->pipes) {
            if (!isCoolantPipe(route.role)) continue;
            for (std::size_t i = 0; i < route.path_m.size(); ++i)
                require(route.path_m[i][0] + .5f * route.diameterAt_m(i) < back, "Coolant pipe enters propeller sweep");
        }
    }
    for (unsigned count = 2; count <= 8; ++count) {
        auto blades = d.propeller;
        blades.bladeCount = count;
        const auto hub = blades.hubGeometry();
        require(hub.bore < hub.radius * std::sin(std::numbers::pi_v<float> / count)
                && hub.rootRadius() < hub.bore && hub.bore < hub.halfWidth
                && hub.halfWidth < hub.rear && hub.rootStation() < hub.shoulderStation(),
                "Blade sockets must fit within separate sectors of the barrel");
        require(hub.drumRadius < hub.radius && hub.drumRadius*std::sin(std::numbers::pi_v<float>/count)
                    > .8f*hub.bore, "Bare hub must clear the blade arms without filling the cover");
        blades.material = BladeMaterial::wood;
        blades.variablePitch = false;
        require(blades.hubGeometry().integralWood, "Fixed wood blades must share a solid centre");
    }
    const auto graph = engine_schematic::makeGraph(snapshot);
    const auto gov = engine_editor::PartRef{engine_editor::PartKind::governor, 0};
    const auto node = std::ranges::find(graph.nodes, std::optional{gov}, &engine_schematic::Node::part);
    require(node != graph.nodes.end(), "Missing governor card");
    const auto control = std::size_t(node - graph.nodes.begin());
    bool shaft = false, feed = false, ram = false;
    for (const auto& link : graph.links) {
        if (link.to == control) {
            const auto part = graph.nodes[link.from].part;
            shaft |= part && part->kind == engine_editor::PartKind::shaft;
            feed |= link.signal == engine_schematic::Signal::governorFeed;
        }
        ram |= link.from == control && link.signal == engine_schematic::Signal::pitchRam;
    }
    require(shaft && ram && feed == d.oil.has_value(), "Expected drive, oil supply and ram connections");
    const auto initial = *controls::reading(engine);
    require(initial.governorEnabled == (d.pitchMode == PropellerPitchMode::constantSpeed),
            "Wrong initial governor mode");
    if (!initial.governorEnabled) controls::apply(engine, {.toggleGovernor = true}, d);
    const bool v12 = d.model == EngineSceneModel::v12;
    const bool aircraft = v12 || d.model == EngineSceneModel::v8;
    const float target = aircraft ? 5000.f : initial.governorRPM - 50;
    controls::apply(engine, {.governorRPMChange = aircraft ? 6000.f : -50.f}, d);
    if (aircraft) {
        const auto limit = *controls::reading(engine);
        require(std::abs(limit.governorRPM - 5000) < .01f && d.ranges.tachometerMaximum_rpm >= 5000
                && d.ranges.tachometerRedFrom_rpm == (v12 ? 3000 : 2000)
                && d.ranges.overspeedWarning_rpm == (v12 ? 3050 : 2300),
                "Aircraft governors need a 5000 RPM stop independent of the original warnings");
        const auto shaft = engine.getPropellerPitchStatus()->governorSpeed_rad_s;
        require(std::abs(shaft * 30 / std::numbers::pi_v<float> - (v12 ? 2100 : 5000)) < .1f,
                "Governor must apply the factory reduction to crank RPM");
    }
    controls::apply(engine, {.pitchChange_deg = 4}, d);
    require(std::abs(d.governorRPM - target) < .01f && d.commandedOffset_rad == 0,
            "RPM control must not accept manual pitch input");
    // Disengage while the blades are away from their previous manual target.
    engine.setPropellerPitchOffset_rad(5 * controls::degree);
    controls::apply(engine, {.toggleGovernor = true}, d);
    const auto manual = *controls::reading(engine);
    require(!manual.governorEnabled && std::abs(manual.commanded_deg - manual.bladeAngle_deg) < .001f,
            "Disengaging the governor must pick up the current blade angle");
    controls::apply(engine, {.governorRPMChange = 100}, d);
    controls::apply(engine, {.pitchChange_deg = 2}, d);
    require(std::abs(d.commandedOffset_rad / controls::degree - 7) < .001f
            && std::abs(d.governorRPM - target) < .01f, "Manual pitch must preserve the RPM setting");
    save(d, manualFile);
    auto loaded = load(manualFile);
    std::filesystem::remove(manualFile);
    auto restored = loaded.assemble(loaded.design);
    const auto reading = *controls::reading(restored);
    require(!reading.governorEnabled && std::abs(reading.bladeAngle_deg - manual.bladeAngle_deg - 2) < .001f
            && std::abs(reading.governorRPM - target) < .01f, "Manual governor settings lost in XML");
    require(std::abs(reading.fineStop_deg) < .001f && std::abs(reading.coarseStop_deg - 65) < .001f,
            "Every variable hub must report the same absolute stops");
    controls::apply(restored, {.pitchChange_deg = -180}, loaded);
    require(std::abs(controls::reading(restored)->commanded_deg) < .001f, "Manual fine stop must be zero degrees");
    controls::apply(restored, {.pitchChange_deg = 180}, loaded);
    require(std::abs(controls::reading(restored)->commanded_deg - 65) < .001f, "Manual coarse stop must be 65 degrees");
    controls::apply(restored, {.toggleGovernor = true}, loaded);
    save(loaded, governedFile);
    loaded = load(governedFile);
    std::filesystem::remove(governedFile);
    const auto governed = *controls::reading(loaded.assemble(loaded.design));
    require(governed.governorEnabled && std::abs(governed.governorRPM - target) < .01f,
            "Re-engagement must restore the saved crank RPM, including with a reduction gear");
    controls::setGovernorMaximum(restored, loaded, target - 100);
    controls::apply(restored, {.governorRPMChange = 500}, loaded);
    require(std::abs(controls::reading(restored)->governorRPM - (target - 100)) < .01f,
            "Reducing the ceiling must clamp the active target and subsequent adjustments");
    const auto limitFile = std::filesystem::current_path() / (prefix + "-limit.xml");
    save(loaded, limitFile);
    loaded = load(limitFile);
    std::filesystem::remove(limitFile);
    require(loaded.ranges.governorMaximum_rpm == target - 100
            && std::abs(loaded.governorRPM - (target - 100)) < .01f, "Custom governor limit lost in XML");
    original.restore(loaded);
    require(loaded.ranges.governorMaximum_rpm == d.ranges.governorMaximum_rpm, "Reset must restore governor ceiling");
    const auto reset = controls::reading(loaded.assemble(loaded.design));
    require(reset.has_value() == start.has_value() && (!start ||
            (reset->governorEnabled == start->governorEnabled && std::abs(reset->governorRPM - start->governorRPM) < .01f
             && std::abs(reset->commanded_deg - start->commanded_deg) < .001f)), "Reset Design lost the original hub settings");
}

void checkBareHub(Document d) {
    d.propeller.spinner = SpinnerShape::none;
    const auto path = std::filesystem::current_path() / "bare-hub-test.xml";
    save(d, path);
    const auto copy = load(path);
    std::filesystem::remove(path);
    const auto engine = copy.assemble(copy.design);
    const auto scene = engine.getEngineSceneState(copy.exhaustPipes, copy.tailpipes, true);
    require(scene.spinner == SpinnerShape::none && scene.variablePitch == d.propeller.variablePitch
            && scene.layout->governor.has_value() == scene.variablePitch,
            "An exposed hub must survive XML without changing pitch hardware");
    const auto hub = copy.propeller.hubGeometry();
    const float diameter = copy.propeller.diameter_m;
    const auto bare = test_stand::spinnerObstacles(copy.hubX_m, diameter, scene.spinner, hub);
    const auto covered = test_stand::spinnerObstacles(copy.hubX_m, diameter, SpinnerShape::ogive, hub);
    require(hub.integralWood ? bare.front().radius_m == covered.front().radius_m
                             : bare.front().radius_m < covered.front().radius_m,
            "Only the laminated centre retains its full radius when exposed");
    require(bare.front().a == covered.front().a && bare.back().b[0] < covered.back().b[0]
            && bare.back().radiusB_m > 0 && bare.back().b[0] > bare.front().b[0],
            "CFD must retain the mounting hardware but remove the spinner nose");
}

void checkRemoval(Document d) {
    using namespace engine_editor;
    auto engine = d.assemble(d.design);
    const auto original = engine.getEngineLayout();
    Panel panel(d.design);
    EditHistory history;
    const auto checkpoint = [&]() {
        return Checkpoint{Checkpoint::Kind::layout, panel, propeller_controls::Setup(d),
                          engine.getEngineLayout(), d.drawing, false};
    };
    for (auto kind : partKinds) {
        for (std::size_t i = 0; i < count(*original, kind); ++i) {
            auto layout = *original;
            const auto part = PartRef{kind, i};
            panel.follow(layout, part);
            auto before = checkpoint();
            const auto action = *panel.deletion();
            const auto removed = apply(layout, action);
            const auto gone = std::ranges::count(removed,kind,&PartRef::kind);
            require(removed.front() == part && count(layout, kind) + gone == count(*original, kind),
                    "Every selectable component must be removable");
            if (kind == PartKind::electricDevice) {
                const auto leads = std::ranges::count_if(original->wires, [&](const auto& wire) {
                    return wire.from == i || wire.to == i;
                });
                require(layout.wires.size() + leads == original->wires.size(), "Detached electrical leads");
            }
            if (kind == PartKind::cylinder && original->cylinders.size() > 1)
                require(layout.pipes.size() + 2 <= original->pipes.size(), "Intake and exhaust still hanging");
            if (kind == PartKind::supercharger ||
                (kind == PartKind::vessel && original->vessels[i].role == VesselRole::carburettor))
                require(layout.pipes.size() < original->pipes.size(), "Detached induction pipes");
            // Exercise the full solver/history round trip once per role, not for each identical wire or cylinder.
            if (action.part.ordinal > 0) continue;
            engine.setLayout(layout);
            panel.record(action);
            history.commit(std::move(before));
            const auto scene = engine.getEngineSceneState(d.exhaustPipes, d.tailpipes, true);
            require(count(*scene.layout, kind) + gone == count(*original, kind), "Deletion must reach the scene");
            for (const auto& v : scene.layout->valves)
                require(v.cylinder < scene.layout->cylinders.size(), "Dangling valve after deletion");
            const auto graph = engine_schematic::makeGraph(scene);
            for (const auto& link : graph.links)
                require(link.from < graph.nodes.size() && link.to < graph.nodes.size(), "Dangling schematic link");
            for (int step : {-1, 1, -1}) {
                const auto* target = history.target(step);
                require(target, "Expected undo or redo state");
                auto current = checkpoint();
                engine.setLayout(*target->layout);
                panel = target->panel;
                history.commit(std::move(current), step);
                require(count(*engine.getEngineLayout(), kind) == count(*original, kind) - (step > 0 ? gone : 0),
                        "Undo and redo must restore the exact component count");
            }
            require(panel.relocate(*engine.getEngineLayout()) == part, "Undo must restore selection");
        }
    }
    history.commit(checkpoint());
    require(!history.target(1), "New edit must discard the previous redo branch");
    history.clear();
    require(!history.target(-1), "Engine changes must clear history");

    d.layout = *original;
    const auto file = std::filesystem::current_path() / "disassembled-test.xml";
    if (d.layout.valves.size() > 1) {
        apply(d.layout, DeleteEdit{keyOf(d.layout, {PartKind::valve, 0})});
        const auto valveFile = std::filesystem::current_path() / "valve-removal-test.xml";
        save(d, valveFile);
        auto test = load(valveFile);
        std::filesystem::remove(valveFile);
        auto rebuilt = test.assemble(test.design);
        const auto scene = rebuilt.getEngineSceneState(d.exhaustPipes, d.tailpipes, true);
        require(scene.layout->valves.size() + 1 == original->valves.size() &&
                scene.layout->valves.front().source == original->valves[1].source, "Removed valve returned on reload");
        require(std::ranges::any_of(scene.gasLinks, [](auto& link) { return link.valve.has_value(); }),
                "Dismantling one valve must not erase the other gas connections");
    }
    while (!d.layout.cylinders.empty())
        apply(d.layout, DeleteEdit{keyOf(d.layout, {PartKind::cylinder, 0})});
    save(d, file);
    auto loaded = load(file);
    std::filesystem::remove(file);
    auto draft = loaded.assemble(loaded.design);
    const auto layout = draft.getEngineLayout();
    require(layout->incomplete && layout->cylinders.empty() && layout->valves.empty() &&
            layout->shafts.size() == original->shafts.size(), "Save/load must preserve a stripped block");
    bool blocked = false;
    try { draft.evolveState(.00002f); } catch (const std::logic_error&) { blocked = true; }
    require(blocked, "A dismantled engine must not run stale solver parts");
}

void checkAtmosphere(const Document& d) {
    auto engine = d.assemble(d.design);
    const auto thin = Atmosphere::altitude(5000);
    require(std::abs(thin.pressure_kPa-54.02f) < .1f && std::abs(thin.density()-.736f) < .002f &&
            std::abs(thin.pressureAltitude()-5000) < .1f, "Troposphere conversion");
    engine.setAtmosphere(thin);
    auto prop = engine.getPropellerParameters();
    require(prop && prop->airDensity_kg_m3 == thin.density() && prop->speedOfSound_m_s == thin.soundSpeed(),
            "Blade loading must follow atmospheric conditions");
    for (std::size_t i = 0; i < d.volumes.size(); ++i) if (d.volumes[i].reservoir) {
        const auto inlet = engine.getPipeComponentState(i);
        require(std::abs(inlet.getPressure_kPa()-thin.pressure_kPa) < .01f &&
                std::abs(inlet.getTemperature_Kelvin()-thin.kelvin()) < .01f, "Ambient intake pressure and temperature");
    }
    const auto throttle = engine.getThrottle();
    performance::Run run;
    Atmosphere air = thin;
    run.begin(engine, air, d.name, d.ranges, d.intake);
    require(run.progress().total == 15*(d.propeller.variablePitch ? 3 : 1)*(d.blower ? 3 : 1), "Sweep dimensions");
    run.restore(engine, air);
    require(air == thin && throttle == engine.getThrottle() && !run.active(), "Cancel restores settings");
}

void checkDyno(const Document& d, bool full) {
    const auto dir = std::filesystem::current_path() / ("bench-" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    performance::Archive archive(dir);
    auto engine = d.assemble(d.design);
    engine.switchOffElectricalSystems();
    Atmosphere air;
    performance::Run run;
    run.begin(engine, air, d.name, d.ranges, d.intake);
    for (int step = 0; run.active() && step < (full ? 3100 : 210); ++step) {
        for (int i = 0; i < 5000; ++i) engine.evolveState(.00002f);
        run.advance(engine, air, archive);
        if (!full && run.progress().done) break;
    }
    if (full) {
        require(!run.active() && archive.current(), "Full sweep did not complete");
        for (const auto& p : archive.current()->points)
            std::cout << p.pressure << " kPa " << p.throttle << " throttle " << p.rpm << " RPM "
                      << p.power << " kW " << p.fuel << " kg/h quality " << p.quality << std::endl;
        require(archive.current()->points.front().power > 0 && archive.current()->points.front().fuel > 0,
                "Powered point must show fuel and shaft work");
    } else {
        require(run.progress().done == 1, "Advance after settling and measurement");
        const auto& p = run.measurements().points.front();
        std::cout << d.name << " first point: " << p.rpm << " RPM " << p.power << " kW " << p.fuel << " kg/h" << std::endl;
        require(p.power > 0 && p.fuel > 0 && p.rpm > 300, "Cold start to powered point");
        run.restore(engine, air);
        archive.save({d.name, performance::timestamp(), 15, .8f, performance::grid({},0,0,false)});
    }
    performance::Archive reopened(dir);
    require(reopened.current() && reopened.current()->points.size() == 15 && reopened.current()->engine == d.name,
            "Profile round trip");
    reopened.eraseSelected();
    require(!performance::Archive(dir).current(), "Profile deletion");
    std::filesystem::remove(dir);
}

void checkHistoricalStart(const std::filesystem::path& path, unsigned count) {
    auto d = std::get<Document>(loadDrawing(path));
    require(d.reference && d.reference->cylinders.size() == count, "Expected live assembly with matching plates");
    const auto copy = path.filename().replace_extension(".live.xml");
    save(d, copy);
    auto loaded = load(copy);
    std::filesystem::remove(copy);
    require(loaded.reference && loaded.reference->plates.front().pngHex == d.reference->plates.front().pngHex,
            "Saving a running design lost its plates");

    auto e = loaded.assemble(loaded.design);
    const auto layout = e.getEngineLayout();
    {
        using namespace engine_editor;
        auto stripped = *layout;
        apply(stripped, DeleteEdit{keyOf(stripped, {PartKind::cylinder, 0})});
        require(stripped.pipes.size() + 2 <= layout->pipes.size(), "Detached historical ports");
    }
    require(!layout->incomplete && layout->cylinders.size() == count, "Wrong number of working cylinders");
    for (const auto& c : layout->cylinders) {
        require(std::abs(c.bore_m - d.reference->bore_in * .0254) < 1e-6 &&
                std::abs(c.stroke_m - d.reference->stroke_in * .0254) < 1e-6, "Wrong live cylinder dimensions");
    }
    if (loaded.blower && loaded.blower->parameters.permanentDrive) {
        const auto points = performance::grid({}, 0, 0, true, false, true);
        require(points.size() == 30 && std::ranges::all_of(points, [](auto& p) { return p.boost == 1 || p.boost == 2; }),
                "A permanent two-speed drive has no neutral");
        e.setSuperchargerEngaged(false);
        e.setSuperchargerHighGear(true);
        require(e.getSuperchargerStatus()->engaged && e.getSuperchargerStatus()->highGear, "High range unavailable");
        e.setSuperchargerHighGear(false);
        e.setThrottle(.5f);
        require(std::abs(e.getAdditionalAdvance_rad() - 16.f*std::numbers::pi_v<float>/180) < 1e-5,
                "Spark linkage must reach full advance at half lever");
        e.setThrottle(d.throttleOpening);
        require(layout->valves.size() == 48 && layout->ignitionLeads.size() == 24 && layout->forkBank == -1 &&
                layout->reductionGear && std::abs(layout->reductionGear->ratio() - d.ratio) < 1e-5 &&
                e.getChargeCoolingState() && e.getChargeCoolingState()->inventory.capacity_kg !=
                    e.getCoolantState()->inventory.capacity_kg, "Missing drive, ignition or independent cooler");
        auto detached = *layout;
        using namespace engine_editor;
        apply(detached, DeleteEdit{keyOf(detached, {PartKind::cylinder, 0})});
        require(detached.ignitionLeads.size() == 22, "Cylinder deletion must disconnect both magnetos");
    } else if (loaded.blower) {
        const auto points = performance::grid({}, 0, 0, true, true);
        require(points.size() == 15 && std::ranges::all_of(points, [](auto& p) { return p.boost == 3; }),
                "Fixed drive must not sweep unavailable gears");
        e.setSuperchargerEngaged(false);
        require(e.getSuperchargerStatus()->engaged && loaded.blower->parameters.stageCount == 1,
                "Geared blower must stay coupled");
    }
    e.switchOffElectricalSystems();
    e.setBatteryMaster(true);
    e.setGroundPower(true);
    e.setElectricLoadSwitch(ElectricDeviceRole::starterMotor, true);
    e.setFuelPumpEnabled(true);
    for (std::size_t i = 0; i < e.getMagnetoCount(); ++i) e.setMagnetoEnabled(i, true);
    const auto advance = [&](int seconds) {
        for (int step = 0; step < 50000 * seconds; ++step) e.evolveState(.00002f);
    };
    if (e.hasInertiaStarter()) {
        e.setInertiaStarterSwitch(InertiaStarterSwitch::wind);
        advance(10);
        e.setInertiaStarterSwitch(InertiaStarterSwitch::engage);
    } else {
        e.setElectricLoadSwitch(ElectricDeviceRole::starterMotor, false);
        e.setStarterEngaged(true);
        e.evolveState(.00002f);
        require(e.getStarterTorque_Nm() == 0, "Disconnected motor delivered starting torque");
        e.setElectricLoadSwitch(ElectricDeviceRole::starterMotor, true);
        e.evolveState(.00002f);
        require(e.getElectricalStatus()->starterCurrent_A > 0, "Direct starter drew no current");
    }
    advance(1);
    if (e.hasInertiaStarter()) e.setInertiaStarterSwitch(InertiaStarterSwitch::neutral);
    else e.setStarterEngaged(false);
    advance(1);
    e.recordPerformance(d.intake);
    e.setThrottle(.35f);
    const auto before = e.performanceTotals();
    advance(1);
    const auto after = e.performanceTotals();
    const auto scene = e.getEngineSceneState(d.exhaustPipes, d.tailpipes, true);
    require(scene.layout && after.work > before.work && after.fuel > before.fuel && e.getCranckshaftRPM() > 400,
            "Engine must burn fuel and turn a load with the starter released");
    std::cout << d.name << " unassisted: " << e.getCranckshaftRPM() << " RPM" << std::endl;
}

void checkRunnerScene(const std::filesystem::path& dir) {
    using enum Quantity;
    auto d = load(dir / "v12.xml");
    const auto resolved = d.resolve(d.design);
    double runners = 0;
    std::size_t count = 0, route = 0;
    for (const auto& r : resolved.runners) if (r.owner == d.intake) {
        ++count;
        const auto id = r.passages.front();
        if (id == 2) route = r.route;
        runners += resolved.value({ductVolume,id});
        require(resolved.at({ductLength,id}).input.origin == Origin::estimated, "Unverified dimensions qualified");
    }
    require(count == 12 && std::abs(runners-.00295097) < 1e-7 &&
            std::abs(d.volumes.at(d.intake).volume_m3-runners-.00904903) < 1e-7,
            "V12 shared intake split changed");
    const auto original = d.layout.pipes.at(route);
    d.physical.inputs = {
        {{ductLength,2},240,"mm",Origin::measured,"test runner"},
        {{inletArea,2},1000,"mm2",Origin::documented,"test inlet"},
        {{outletArea,2},800,"mm2",Origin::documented,"test outlet"},
        {{wallThickness,2},1.5,"mm",Origin::documented,"test wall"}
    };
    const auto verify = [&](const Document& doc) {
        auto engine = doc.assemble(doc.design);
        const auto state = engine.getEngineSceneState(doc.exhaustPipes,doc.tailpipes,true);
        const auto& pipe = state.layout->pipes.at(route);
        const auto geometry = engine.getCycleGeometry();
        const auto& duct = geometry->ducts.at(2);
        double intake = 0;
        for (const auto& p : state.layout->pipes) if (p.pipeId == doc.intake && p.role == PipeRole::intake) {
            // Integrate the actual piecewise-linear bore at the two ends
            // and midpoint of every span, including the blower transitions.
            for (std::size_t k = 1; k < p.path_m.size(); ++k) {
                const auto& a = p.path_m[k-1];
                const auto& b = p.path_m[k];
                const auto areaAt = [&](double f) {
                    const double diameter = std::lerp(double(p.diameterAt_m(k-1)),double(p.diameterAt_m(k)),f);
                    return std::numbers::pi*diameter*diameter/4;
                };
                const double span = std::hypot(b[0]-a[0],b[1]-a[1],b[2]-a[2]);
                intake += span*(areaAt(0)+4*areaAt(.5)+areaAt(1))/6;
            }
        }
        require(std::abs(intake-doc.volumes[doc.intake].volume_m3) < 1e-8, "Scene intake volume drift");
        const auto area = [&](std::size_t i) { return std::numbers::pi*std::pow(pipe.diameterAt_m(i),2)/4; };
        require(pipe.path_m.front() == original.path_m.front() && pipe.path_m.back() == original.path_m.back() &&
                std::abs(pipe.length_m()-duct.length_m) < 1e-6 && std::abs(duct.length_m-.24) < 1e-6 &&
                std::abs(area(0)-duct.inlet_m2) < 1e-9 &&
                std::abs(area(pipe.path_m.size()-1)-duct.outlet_m2) < 1e-9 &&
                std::abs(pipe.outerDiameterAt_m(0)-pipe.diameterAt_m(0)-.003) < 1e-7,
                "Rendering and physical runner disagree");
    };
    verify(d);
    const auto file = std::filesystem::current_path() / "runner-scene-test.xml";
    save(d,file);
    verify(load(file));
    std::filesystem::remove(file);
    d.physical.inputs.front().value = 1;
    bool rejected = false;
    try { d.assemble(d.design); } catch (const std::invalid_argument& e) {
        rejected = std::string_view(e.what()).contains("port separation");
    }
    require(rejected,"Impossible runner silently stretched");
    auto paired = load(dir / "packard-v1650-7.xml");
    const auto multi = paired.resolve(paired.design);
    require(multi.runners.size() == 24 && std::ranges::all_of(multi.runners,
            [](const auto& r){ return r.passages.size() == 2; }),"Parallel valves duplicated a runner");
}

void checkInputReview(const std::filesystem::path& dir) {
    using Panel = engine_editor::Panel;
    using Action = Panel::PhysicsAction;
    using enum Quantity;
    auto d = loadStock(dir, 0);
    d.cams[0].lift_m.reset();
    const auto report = d.resolve(d.design);
    Panel panel(d.design, d.physical);
    panel.setResolution(report);
    auto experiment = d.assemble(d.design), control = d.assemble(d.design);
    require(!panel.physicsAction(Action::page, 1) && !panel.physicsAction(Action::strict, 1),
            "Review requested a rebuild");
    const auto review = panel.read(experiment, nullptr);
    require(std::ranges::any_of(review.rows, [](const auto& row) { return row.label == "EXPLORATORY"; }),
            "Unqualified design eligible in strict mode");
    for (auto& engine : {&experiment, &control}) {
        engine->getCrankshaft()->setSpeed_rad_s(160);
        for (int step = 0; step < 1000; ++step) engine->evolveState(.00002f);
    }
    require(experiment.getCranckshaftRPM() == control.getCranckshaftRPM() &&
            experiment.getPipeComponentState(d.intake).getPressure_kPa() == control.getPipeComponentState(d.intake).getPressure_kPa(),
            "Strict review changed physics");
    for (std::size_t i = 0; i < report.index.at({valveLift,0}); ++i) panel.physicsAction(Action::field, 1);
    const auto reading = panel.read(experiment, nullptr);
    require(std::ranges::any_of(reading.rows, [](const auto& row) { return row.value == "valve lift 0"; }),
            "Valve estimate not identified");
    require(panel.physicsAction(Action::value, 1), "Estimate not editable");
    d.physical = panel.getPhysical();
    const auto changed = d.resolve(d.design);
    require(changed.value({valveLift,0}) > report.value({valveLift,0}) && !changed.at({valveLift,0}).supported,
            "Adjustment lost or counted as evidence");
    auto& evidence = d.physical.inputs.front();
    evidence.origin = Origin::measured;
    evidence.source.clear();
    require(!d.resolve(d.design).at(evidence.id).supported, "Uncited observation accepted");
    evidence.source = "fixture indicator reading 1";
    const auto qualified = d.resolve(d.design);
    for (const auto& f : changed.fields)
        require(qualified.at(f.input.id).supported == (f.supported || f.input.id == evidence.id),
                "Evidence changed unrelated findings");
    require(panel.physicsAction(Action::restore, 1) && panel.getPhysical().inputs.empty(), "Restore failed");
}

void checkResolution(const std::filesystem::path& dir) {
    using enum Quantity;
    auto d = loadStock(dir, 0);
    auto adjusted = d.design;
    const auto initial = d.resolve(adjusted);
    const auto& volume = initial.at({ductVolume,0});
    require(volume.input.origin == Origin::derived && !volume.supported &&
            volume.dependencies.front() == InputId{ductLength,0} &&
            initial.at({ductLength,0}).input.origin == Origin::estimated,
            "Duct volume lost its indirect estimate");
    d.physical.inputs = {
        {{ductLength,1}, 240, "mm", Origin::userDefined, "trial", true},
        {{roughness,0}, 0, "mm", Origin::measured, "sample A"},
        {{valveLift,0}, 9, "mm", Origin::documented, "fixture p.3", true}
    };
    adjusted.bore_m *= 1.1f;
    const auto edited = d.resolve(adjusted);
    require(std::abs(edited.value({displacement})/initial.value({displacement}) - 1.21) < 1e-6 &&
            edited.value({ductLength,0}) > initial.value({ductLength,0}) &&
            edited.value({ductLength,1}) == .24 && edited.value({roughness,0}) == 0 &&
            std::abs(edited.value({valveLift,0}) - .009) < 1e-12, "Dependency or SI conversion error");
    const auto rejected = [&](const char* reason) {
        try { d.assemble(adjusted); }
        catch (const std::invalid_argument& error) {
            return std::string_view(error.what()).contains(reason);
        }
        return false;
    };
    adjusted.stroke_m = 0;
    require(rejected("stroke"), "Explicit zero stroke accepted");
    adjusted = d.design;
    d.physical.inputs[0].value = 0;
    require(rejected("duct length"), "Explicit zero length treated as missing");
    d.physical.inputs[0].value = 240;
    d.physical.inputs[0].unit = "kg";
    require(rejected("unit"), "Wrong unit accepted");
    d.physical.inputs[0].unit = "mm";
    d.physical.inputs.push_back({{plugX, d.layout.cylinders.front().number}, 100, "mm", Origin::measured, "test"});
    require(rejected("Plug"), "Out-of-bore plug accepted");
    d.physical.inputs.clear();
    d.cams[0].lift_m.reset();
    const auto file = std::filesystem::current_path() / "estimated-cam.xml";
    save(d, file);
    auto copy = load(file);
    std::filesystem::remove(file);
    require(!copy.cams.front().lift_m &&
            copy.resolve(copy.design).at({valveLift,0}).input.origin == Origin::estimated,
            "Missing lift was frozen into the XML");
    copy.assemble(copy.design);
    d.cams[0].lift_m = 0.f;
    require(rejected("valve lift"), "Explicit zero lift treated as missing");
}

void checkGeometry(const Document& d) {
    using Clock = std::chrono::steady_clock;
    const auto start = Clock::now();
    auto engine = d.assemble(d.design);
    const auto built = Clock::now();
    const auto tables = engine.getCycleGeometry();
    require(tables && tables->volume_m3.size() == d.layout.cylinders.size()
            && tables->valveArea_m2.size() == d.cams.size() && tables->ducts.size() == d.passages.size(),
            "Incomplete geometry tables");
    const double area = std::numbers::pi * d.design.bore_m * d.design.bore_m / 4;
    const double swept = area * d.design.stroke_m;
    const double clearance = swept / (d.design.compressionRatio-1);
    double volumeError = 0, valveError = 0;
    constexpr int count = CycleGeometry<float>::samples;
    for (std::size_t i = 0; i < d.layout.cylinders.size(); ++i) {
        const auto& c = d.layout.cylinders[i];
        PipeComponent<double> chamber({}, 300, clearance);
        Cylinder<double> piston(chamber, d.design.stroke_m, area, clearance);
        Crankshaft<double> crank(1);
        CrankshaftConnection<double> rod(piston, crank, c.crankOffset_rad, d.design.rodRatio,
                                        c.bankAngle_rad, c.axialPosition_m, c.knuckleRadius_m);
        for (int k = -1; k <= count; ++k) {
            const float theta = (k+.5f)*2*std::numbers::pi_v<float>/count;
            crank.setAngle_rad(theta);
            const double direct = clearance + swept*rod.getNormalizedPistonDrop();
            volumeError = std::max(volumeError, std::abs(tables->volume_m3[i].at(theta)-direct)/swept);
            require(tables->wallArea_m2[i].at(theta) > 0, "Invalid wall area");
        }
    }
    for (std::size_t i = 0; i < d.cams.size(); ++i) {
        const auto& cam = d.cams[i];
        ValveConnection<double> valve(cam.diameter_m, cam.lift_m.value(), cam.opening_rad,
                                      cam.duration_rad, cam.offset_rad, cam.ratio);
        const double throat = std::numbers::pi*cam.diameter_m*cam.diameter_m/4;
        for (int k = -1; k <= count; ++k) {
            const float theta = float((k+.5)*valve.getCycleLength_rad()/count);
            valve.applyCrankshaftAngle_rad(theta);
            valveError = std::max(valveError, std::abs(tables->valveArea_m2[i].at(theta)-valve.getFlowArea_m2())/throat);
        }
    }
    engine.getCrankshaft()->setSpeed_rad_s(160);
    const auto stepping = Clock::now();
    for (int i = 0; i < 2000; ++i) engine.evolveState(.00002f);
    const auto finished = Clock::now();
    using Microseconds = std::chrono::duration<double, std::micro>;
    std::cout << "geometry," << d.name << ',' << volumeError << ',' << valveError << ','
              << Microseconds(built-start).count() << ',' << Microseconds(finished-stepping).count()/2000 << std::endl;
    // Error relative to swept volume and throat area. A clipped curtain
    // has a slope discontinuity, so use a separate area tolerance.
    require(volumeError < 5e-6 && valveError < .003, "Profile interpolation exceeded budget");
}

void checkPhysicalDrawings(const std::filesystem::path& dir) {
    const auto path = std::filesystem::current_path() / "physical-roundtrip.xml";
    for (std::size_t i = 0; i < stockNames.size(); ++i) {
        auto d = loadStock(dir, i);
        if (stockNames[i] == "jacobsen-ge12b") {
            const auto resolved = d.resolve(d.design);
            require(resolved.value({Quantity::premixRatio}) == 16 &&
                    resolved.at({Quantity::premixRatio}).supported &&
                    !resolved.at({Quantity::oilViscosity40}).supported,
                    "Premix documentation and estimated lubricant properties confused");
        } else require(d.physical.inputs.empty(), "Legacy drawing acquired physical observations");
        save(d, path);
        const auto legacy = load(path);
        require(legacy.physical == d.physical && legacy.design == d.design && legacy.name == d.name,
                "Stock drawing changed on reload");
        checkGeometry(legacy);
    }

    auto d = load(dir / "packard-v1650-7.xml");
    const auto cylinder = d.layout.cylinders.front().number;
    d.physical.inputs = {
        {{Quantity::ductLength, 0}, 310, "mm", Origin::measured, "test bench A & B"},
        {{Quantity::inletArea, 0}, 0.002, "m2", Origin::documented, "fixture p. 1"},
        {{Quantity::outletArea, 0}, 0.003, "m2", Origin::userDefined, "", true},
        {{Quantity::valveLift, 0}, 8, "mm", Origin::userDefined, "trial", true},
        {{Quantity::headArea, cylinder}, .018, "m2", Origin::estimated, "flat head"},
        {{Quantity::plugX, cylinder, 1}, 0, "m", Origin::measured, "centreline"},
        {{Quantity::conductivity}, 40, "W/(m K)", Origin::documented, "sample"},
        {{Quantity::ringWidth}, 1.5, "mm", Origin::estimated, "nominal", true}
    };
    save(d, path);
    require(load(path).physical == d.physical && load<double>(path).physical == d.physical,
            "Physical dimension, explicit zero or provenance lost");
    const auto inspected = std::get<MeasuredAssembly>(loadDrawing(path, true));
    require(inspected.ratedHP == d.reference->ratedHP && inspected.plates.front().pngHex == d.reference->plates.front().pngHex,
            "Physical inputs affected inspection");
    save(inspected, path);
    require(std::holds_alternative<MeasuredAssembly>(loadDrawing(path)), "Reference-only load changed");
    const auto original = std::filesystem::current_path() / "physical-original-plates.xml";
    save(*d.reference, original);
    const auto contents = [](const auto& file) {
        std::ifstream input(file, std::ios::binary);
        if (!input) throw std::runtime_error("Missing reference file");
        return std::string(std::istreambuf_iterator<char>(input), {});
    };
    require(contents(original) == contents(path), "Historical assembly changed during physical edit");
    std::filesystem::remove(original);
    std::filesystem::remove(path);
}

void checkMeasuredDrawings(const std::filesystem::path& dir) {
    // Differentiate the linkage independently of the torque/inertia equations.
    for (double angle = 0; angle < 6.28; angle += .17) {
        const auto pose = [&](double t) { return ArticulatedRod<double>::solve(t, t - 2.094, 1.84, .385); };
        const double h = .00001;
        const auto a = pose(angle-h), b = pose(angle), c = pose(angle+h);
        require(std::abs(b.dropSlope + (c.wrist-a.wrist)/(2*h)) < 1e-8 &&
                std::abs(b.dropCurvature - (c.dropSlope-a.dropSlope)/(2*h)) < 1e-8, "Master rod derivatives");
    }
    const auto loadMeasured = [&](const char* file, unsigned count, double computedCubicInches) {
        checkHistoricalStart(dir / file, count);
        auto m = std::get<MeasuredAssembly>(loadDrawing(dir / file, true));
        require(m.cylinders.size() == count && std::abs(m.displacementLitres()/.016387064-computedCubicInches) < .00001,
                "Bore and stroke must reproduce geometric displacement");
        require(m.plates.size() >= 2 && !m.limits.empty() && !m.details.empty(), "Missing equipment or sections");
        auto path = std::filesystem::path(file).replace_extension(".roundtrip.xml");
        save(m,path);
        auto copy = std::get<MeasuredAssembly>(loadDrawing(path));
        std::filesystem::remove(path);
        require(copy.plates.size() == m.plates.size() && copy.plates.back().png() == m.plates.back().png() &&
                copy.drives.front().turnsPerCrank == m.drives.front().turnsPerCrank, "Document lost drawing data");
        return m;
    };
    require(std::holds_alternative<Document>(loadDrawing(dir/"v8.xml")), "Normal engine load dispatch");
    auto packard = loadMeasured("packard-v1650-7.xml",12,1648.959152016);
    require(packard.cylinders[1].id == "6B" && packard.ratedRPM == 3000, "Incorrect Merlin reference");
    auto ford = loadMeasured("ford-gaa.xml",8,1099.306101);
    require(ford.cylinders[1].phase_deg == 120 && ford.cylinders[2].phase_deg == 180,
            "Do not replace 60-degree flat-plane sequence with evenly spaced sparks");
    const auto allison = loadMeasured("allison-v1710-f3r.xml",12,1710.597200);
    const auto& c = allison.cylinders[1];
    const auto overlap = allison.events(c,c.phase_deg-360);
    require(c.id == "2R" && overlap.inlet && overlap.exhaust && !allison.events(c,c.phase_deg+386).exhaust &&
            allison.drives.front().turnsPerCrank*allison.ratedRPM == 1300, "F3R timing and reduction");
    const auto radial = loadMeasured("continental-r975-c4.xml",9,971.930227);
    require(radial.cylinders[5].id == "2" && radial.cylinders[5].axis_deg == 40 &&
            radial.cylinders[5].phase_deg == 400, "Physical and firing order differ");
    require(radial.throwAzimuth(radial.cylinders[2],44) == radial.throwAzimuth(radial.cylinders[8],44) &&
            std::abs(std::sin(*ford.throwAzimuth(ford.cylinders.front(),0))-.5) < 1e-8 &&
            std::abs(std::sin(*allison.throwAzimuth(allison.cylinders.front(),90))+std::sqrt(.75)) < 1e-8,
            "Crank rotation and shared radial throw");
    const auto ge = loadMeasured("jacobsen-ge12b.xml",1,4.712389);
    require(ge.period() == 360 && !ge.timing && std::abs(ge.meanPistonSpeed(3000)-3.81)<1e-6,
            "Two-stroke must not inherit poppet timing");
    require(ford.distributors[0].outputs == std::vector<unsigned>{1,3,5,7} &&
            ford.distributors[1].outputs == std::vector<unsigned>{2,4,6,8}, "Independent ignition banks");
    const auto dropAngle = ge.distributors.front().advanceRadians(.0381,2);
    require(std::abs(2.5-.5*std::cos(dropAngle)-std::sqrt(4-.25*std::pow(std::sin(dropAngle),2)) - .125/1.5) < 1e-8,
            "Piston-travel spark datum must respect rod length");
    auto running = loadStock(dir,0);
    running.ignition.distributors = {{"A",DistributorCircuit::Datum::degreesBTDC,28,12,{1,4,6,7}},
                                     {"B",DistributorCircuit::Datum::degreesBTDC,34,12,{8,3,5,2}}};
    const auto circuitFile = std::filesystem::path("ignition.roundtrip.xml");
    save(running,circuitFile);
    running = load(circuitFile);
    std::filesystem::remove(circuitFile);
    require(running.ignition.distributors.size() == 2 && running.assemble(running.design).getMagnetoCount() == 2,
            "Running assemblies must accept distinct timing and output banks");
    running.ignition.distributors[0].outputs[1] = 3;
    bool rejected = false;
    try { running.assemble(running.design); } catch (const std::invalid_argument&) { rejected = true; }
    require(rejected,"A lead connected to a cylinder out of phase must be rejected");
    const auto rejects = [](const MeasuredAssembly& bad) {
        try { bad.validate(); } catch (const std::invalid_argument&) { return true; }
        return false;
    };
    ford.cylinders[1].phase_deg = 0;
    require(rejects(ford), "Ambiguous firing sequence accepted");
    ford.cylinders[1].phase_deg = 120;
    ford.plates[0].pngHex.replace(32,8,"7fffffff");
    require(rejects(ford), "Unbounded drawing size accepted");
}

void checkPropellerDrawings() {
    PropellerParameters<double> p{.diameter_m = 3.048};
    p.bladeCount = 2;
    p.selectBlade(BladeType::naca10);
    const auto mid = bladeSection(p.bladeType, .70f);
    const auto foil = bladeProfile(mid, .5f);
    require(std::abs(mid.chordFraction * 5 - .657) < 1e-6 &&
            std::abs(2*foil.halfThickness - .08) < 1e-6 &&
            std::abs(foil.camber - .05516*.297) < 1e-6, "NACA RM L8E11 table I and 16-series ordinates");
    const auto inboard = bladeSection(p.bladeType, .30f);
    const auto tip = bladeSection(p.bladeType, .95f);
    for (double beta : {0., 30., 65.}) {
        const double ratio = p.pitchRatioAt75(beta*p.pitchControl.degree);
        require(std::abs((bladeAngle(inboard,ratio)-bladeAngle(tip,ratio))/p.pitchControl.degree - 30.12) < .0001,
                "Collective must not flatten the published twist distribution");
    }
    const auto navy = bladeSection(BladeType::navyI, 10.89f/49);
    const auto surface = bladeProfile(navy, .3f);
    require(std::abs(navy.chordFraction*49 - 7.19) < 1e-5 &&
            std::abs((surface.camber+surface.halfThickness)*7.19 - 1.742) < 1e-5 &&
            std::abs((surface.halfThickness-surface.camber)*7.19 - 1.040) < 1e-5,
            "VE-7 I figure 4 and table I ordinates");
    for (auto type : {BladeType::navyI, BladeType::navyB, BladeType::navyD, BladeType::naca10}) {
        p.selectBlade(type);
        p.bladeCount = 2;
        const auto pair = p.bladeMass();
        require(pair.mass_kg > 0 && pair.polar_kgm2 > 0, "Empty reference blade");
        for (auto spinner : {SpinnerShape::none, SpinnerShape::ogive, SpinnerShape::rounded, SpinnerShape::tapered})
            for (bool variable : {false,true}) for (unsigned n = 2; n <= 8; ++n) {
                p.spinner = spinner;
                p.variablePitch = variable;
                p.bladeCount = n;
                p.validate();
                const auto hub = p.hubGeometry();
                require(hub.bore < hub.radius*std::sin(std::numbers::pi/n) &&
                        std::abs(p.bladeMass().polar_kgm2 - n*.5*pair.polar_kgm2) < 1e-7,
                        "Blade count and mounting must be independent of drawing selection");
            }
    }
}

void checkInjection(const Document& d) {
    const auto& spec = *d.diesel;
    PipeComponent<float> inlet, manifold;
    GasConnection<float> duct(inlet, manifold, 0);
    InjectionSystem<float> pump(duct, d.carburettor);
    constexpr float cycle = 4 * std::numbers::pi_v<float>;
    pump.configureDiesel(spec, cycle - .5f);
    const auto air = FuelComposition<float>::createEnvironmentAir(298, .001f);
    PipeComponent<float> chamber(air);
    pump.addInjector(chamber, 0);
    pump.setThrottle(1);
    pump.deliverDiesel(cycle - .4f, 1600);
    require(pump.getTotalFuelConsumed_kg() == 0, "Injection before the pump window");
    pump.deliverDiesel(0, 1600);
    const auto partial = pump.getTotalFuelConsumed_kg();
    require(partial > 0 && partial < spec.fullDose_kg, "Injection should span TDC");
    pump.deliverDiesel(.3f, 1600);
    pump.deliverDiesel(.3f, 1600);
    pump.deliverDiesel(.1f, -100);
    require(std::abs(pump.getTotalFuelConsumed_kg() - spec.fullDose_kg) < 1e-9f &&
            std::abs(chamber.getComposition().mass_kg - air.mass_kg - spec.fullDose_kg) < 1e-9f,
            "One metered dose across wrap; no delivery at rest or in reverse");
    chamber.setSpark(true);
    chamber.evolveDiesel(.005f, spec);
    require(chamber.getTotalFuelBurned_kg() == 0, "A cold diesel must not fire from a spark");
    chamber.changeVolume_m3(.001f / d.design.compressionRatio);
    chamber.evolveDiesel(.005f, spec);
    require(chamber.getTotalFuelBurned_kg() > 0, "Hot compressed air must ignite the spray");
}

void checkDiesel(const std::filesystem::path& dir) {
    auto d = load<float>(dir / "om352.xml");
    require(d.diesel && d.layout.cylinders.size() == 6, "Missing inline diesel");
    checkInjection(d);
    const auto precise = load<double>(dir / "om352.xml");
    require(precise.assemble(precise.design).getMagnetoCount() == 0, "Double precision diesel assembly");
    auto invalid = d;
    invalid.diesel->cutoff_rpm = invalid.diesel->rated_rpm;
    bool rejected = false;
    try { invalid.assemble(invalid.design); } catch (const std::invalid_argument&) { rejected = true; }
    require(rejected, "Zero-width governor band must be rejected");
    const auto file = std::filesystem::current_path() / "diesel-test.xml";
    save(d, file);
    auto saved = load<float>(file);
    std::filesystem::remove(file);
    require(saved.diesel && saved.diesel->fullDose_kg == d.diesel->fullDose_kg, "Lost diesel calibration");
    auto e = saved.assemble(saved.design);
    const auto inlet = e.getGasConnection(d.throttle).getOpeningArea_m2();
    e.setThrottle(1);
    require(inlet > .004f && e.getGasConnection(d.throttle).getOpeningArea_m2() == inlet,
            "Diesel rack must not throttle the air");
    e.setThrottle(0);
    require(e.getMagnetoCount() == 0, "Diesel has spark ignition");
    e.switchOffElectricalSystems();
    e.setGroundPower(false);
    e.setBatteryMaster(true);
    e.setGeneratorField(true);
    e.setFuelPumpEnabled(true);
    e.setElectricLoadSwitch(ElectricDeviceRole::starterMotor, true);
    e.setElectricLoadSwitch(ElectricDeviceRole::primingPump, true);
    e.setStarterEngaged(true);
    auto advance = [&](int steps) {
        for (int i=0; i<steps; ++i) e.evolveState(.00002f);
        std::cout << "OM352 " << e.getCranckshaftRPM() << " rpm, " << e.getTotalFuelConsumed_kg()
                  << " kg, block " << e.getBlockMassProperties()->mass_kg << std::endl;
    };
    advance(50000);
    e.setElectricLoadSwitch(ElectricDeviceRole::primingPump, false);
    e.setStarterEngaged(false);
    advance(50000);
    require(e.getCranckshaftRPM() > 450 && e.getCranckshaftRPM() < 900, "Diesel failed to idle");
    for (const auto& c : d.layout.cylinders)
        require(e.getPipeComponent(c.chamberPipe).getTotalFuelBurned_kg() > 0, "Dead injector");
    e.setThrottle(1);
    advance(100000);
    require(e.getDriveshaftLoadPower_W() > 10000, "Diesel cannot pull the stand propeller");
    e.setClutchEngaged(false);
    advance(75000);
    require(e.getCranckshaftRPM() > 2800 && e.getCranckshaftRPM() < 3150, "Diesel speed governor");
    // A speed-controlled brake: restore shaft speed each step and sum
    // reaction impulses over complete cycles, after clearing transients.
    auto* crank = e.getCrankshaft();
    bool inRange = true;
    for (float rpm : {1600.f, 2800.f}) {
        const float omega = rpm * std::numbers::pi_v<float> / 30;
        constexpr int perCycle = 3000;
        const float dt = 120 / (rpm * perCycle);
        double torque = 0;
        for (int i = 0; i < 10 * perCycle; ++i) {
            crank->setSpeed_rad_s(omega);
            const auto inertia = crank->getEffectiveMomentOfInertia_kgm2();
            e.evolveState(dt);
            if (i >= 5 * perCycle) torque += (crank->getSpeed_rad_s() - omega) * inertia / dt;
        }
        torque /= 5 * perCycle;
        const double reference = rpm == 1600 ? 363 : 96000 / omega;
        inRange &= std::abs(torque / reference - 1) < .12;
        std::cout << "OM352 brake at " << rpm << " rpm: " << torque << " Nm, " << torque*omega/1000 << " kW" << std::endl;
    }
    require(inRange, "OM352 brake curve outside reference range");
    e.setFuelPumpEnabled(false);
    const auto fuel = e.getTotalFuelConsumed_kg();
    advance(10000);
    require(e.getTotalFuelConsumed_kg() == fuel, "Diesel stop lever must cut fuel immediately");
}

int main(int argc, char** argv) try {
    checkPropellerDrawings();
    const auto slender = spinnerProfile(SpinnerShape::tapered);
    const auto normal = spinnerProfile(SpinnerShape::ogive);
    const auto round = spinnerProfile(SpinnerShape::rounded);
    require(slender.aspect > normal.aspect && normal.aspect > round.aspect && round.aspect > 1
            && slender.radius(.7f) < normal.radius(.7f) && normal.radius(.7f) < round.radius(.7f)
            && slender.normalX(0) == 0 && slender.normalX(1) > 0 && slender.radius(1) == 0,
            "Spinner profiles must be distinct, smoothly joined and round at the tip");
    checkMasterVolume();
    checkWorkshopSound();
    const std::filesystem::path dir(argv[1]);
    checkPhysicalDrawings(dir);
    checkRunnerScene(dir);
    checkResolution(dir);
    checkInputReview(dir);
    if (argc > 2 && std::string_view(argv[2]) == "--physical") return 0;
    checkDiesel(dir);
    checkMeasuredDrawings(dir);
    CFD_simulation flow({.targetCellCount = 1000});
    const auto air = Atmosphere::altitude(3000);
    flow.setAtmosphere(air);
    flow.step({}, .003f);
    const auto field = flow.getField();
    require(field && field->density_kg_m3 == air.density() && field->ambientPressure_Pa == 1000*air.pressure_kPa,
            "CFD pressure reference and cell density");
    if (argc > 2 && std::string_view(argv[2]) == "--cold-starts") {
        checkDyno(loadStock(dir,0), false);
        checkDyno(loadStock(dir,1), false);
    }
    checkDyno(loadStock(dir,2), argc > 2 && std::string_view(argv[2]) == "--sweep");
    const auto check = [&](std::size_t index, std::size_t cylinders) {
        auto d = loadStock(dir, index);
        checkAtmosphere(d);
        checkRemoval(d);
        auto stock = d.assemble(d.design);
        const auto saved = std::filesystem::current_path() / "cold-start-test.xml";
        save(d, saved);
        d = load(saved);
        std::filesystem::remove(saved);
        std::cout << d.name << std::endl;
        checkGovernor(d);
        checkBareHub(d);
        auto fresh = d.assemble(d.design);
        const auto layout = fresh.getEngineLayout();
        const auto original = stock.getEngineLayout();
        require(layout->cylinders.size() == cylinders && layout->cylinders.size() == original->cylinders.size() && layout->pipes.size() == original->pipes.size()
                && layout->wires.size() == original->wires.size() && layout->shell.size() == original->shell.size()
                && fresh.getGasConnectionCount() == stock.getGasConnectionCount(), "Incomplete assembly");
        for (auto* engine : {&stock, &fresh}) {
            engine->setCrankingDrive(25.f, 4000.f);
            for (int i = 0; i < 2500; ++i) engine->evolveState(.00002f);
        }
        require(std::abs(stock.getCranckshaftRPM() - fresh.getCranckshaftRPM()) < .1f, "Different cranking speed");
        for (std::size_t i = 0; i < d.volumes.size(); ++i)
            require(std::abs(stock.getPipeComponentState(i).getPressure_kPa()
                           - fresh.getPipeComponentState(i).getPressure_kPa()) < .1f, "Different gas pressure");

        if (d.propeller.variablePitch) {
            const auto turning = fresh.getEngineSceneState(d.exhaustPipes, d.tailpipes, true);
            require(turning.governor && turning.governor->pumpFlow_m3_s > 0,
                    "Cranking a lubricated shaft must supply the governor without electrical power");
            if (d.pitchMode == PropellerPitchMode::constantSpeed)
                require(turning.governor->ramFlow_m3_s < 0, "Underspeed must drive the ram toward fine pitch");
        }
        if (d.model == EngineSceneModel::v8) {
            auto cold = d.assemble(d.design);
            checkPumpDrive(cold);
        }
        require(fresh.pumpSoundSpeeds()[3] > 0, "Cranking should drive the mechanical fuel pump");
        engine_editor::apply(d.layout, engine_editor::ToolboxEdit{engine_editor::Tool::load});
        const auto deviceKey = [&](std::size_t id) {
            return engine_editor::keyOf(d.layout, {engine_editor::PartKind::electricDevice, id});
        };
        engine_editor::apply(d.layout, engine_editor::ToolboxEdit{engine_editor::Tool::wire, deviceKey(0),
                             deviceKey(d.layout.electricDevices.size() - 1)});
        d.name = "Custom A & B";
        d.propeller.material = BladeMaterial::wood;
        d.propeller.socketedWood = true;
        d.propeller.bladeCount = 5;
        d.propeller.variablePitch = false;
        d.propeller.spinner = SpinnerShape::tapered;
        d.propeller.bladeType = BladeType::paddle;
        d.propeller.pitchToDiameter = .75f;
        d.drawing.push_back({{engine_editor::PartRef{engine_editor::PartKind::cylinder, 0},
                              engine_schematic::Group::crank, "CYL"}, engine_schematic::Point{32, 54}, "B<1>"});
        const auto temp = std::filesystem::current_path() / "roundtrip-test.xml";
        save(d, temp);
        save(d, temp); // replace an existing file
        const auto copy = load(temp);
        auto rebuilt = copy.assemble(copy.design);
        require(rebuilt.getEngineLayout()->wires.size() == original->wires.size() + 1
                && rebuilt.getEngineLayout()->electricDevices.back().role == ElectricDeviceRole::accessoryLoad,
                "Toolbox edits should survive without the original editor");
        const auto prop = *rebuilt.getPropellerParameters();
        require(prop.material == BladeMaterial::wood && std::abs(rebuilt.getDriveshaft()->getMomentOfInertia_kgm2()
                    - (d.hubShaftInertia + d.propeller.bladeMass().polar_kgm2)) < 1e-5f, "Reload must derive blade inertia once");
        require(copy.name == d.name && copy.drawing.at(0).label == "B<1>" && copy.drawing[0].position == d.drawing[0].position
            && prop.socketedWood && !prop.hubGeometry().integralWood
            && prop.bladeCount == 5 && prop.bladeType == BladeType::paddle && prop.spinner == SpinnerShape::tapered
            && prop.pitchToDiameter == .75f && !prop.variablePitch, "Edited drawing lost in XML");
        std::ifstream input(temp);
        std::string xml((std::istreambuf_iterator<char>(input)), {});
        input.close();
        const auto shape = xml.find("spinner=\"tapered\"");
        require(shape != std::string::npos, "Expected a tapered spinner in saved XML");
        xml.replace(shape, 17, "spinner=\"pointed\"");
        std::ofstream(temp) << xml;
        require(load(temp).propeller.spinner == SpinnerShape::tapered, "Legacy cones must load as tapered");
        std::ofstream(temp) << "<engine version='1'><assembly/></engine>";
        bool rejected = false;
        try { load(temp); } catch (const std::invalid_argument&) { rejected = true; }
        std::filesystem::remove(temp);
        require(rejected, "Incomplete XML accepted");
    };
    check(0, 8);
    check(1, 12);
    check(2, 1);

    // Revisit a stock slot after replacing its file. Neither its previous contents
    // nor its filename may decide which engine is assembled.
    const auto folder = std::filesystem::current_path() / "engine-cycle-test";
    std::filesystem::create_directories(folder);
    const auto file = folder / "v8.xml";
    save(loadStock(dir, 0), file);
    require(loadStock(folder, 0).layout.cylinders.size() == 8, "Unexpected first selection");
    save(loadStock(dir, 2), file);
    const auto changed = loadStock(folder, 0);
    require(changed.assemble(changed.design).getEngineLayout()->cylinders.size() == 1, "Cached stock design");
    std::filesystem::remove(file);
    std::filesystem::remove(folder);
    bool missing = false;
    try { loadStock(folder, 0); } catch (const std::runtime_error&) { missing = true; }
    require(missing, "Missing file must not fall back to a built-in engine");
} catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
}
