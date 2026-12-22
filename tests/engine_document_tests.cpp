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
            require(removed.front() == part && count(layout, kind) + 1 == count(*original, kind),
                    "Every selectable component must be removable");
            // Exercise the full solver/history round trip once per role, not for each identical wire or cylinder.
            if (action.part.ordinal > 0) continue;
            engine.setLayout(layout);
            panel.record(action);
            history.commit(std::move(before));
            const auto scene = engine.getEngineSceneState(d.exhaustPipes, d.tailpipes, true);
            require(count(*scene.layout, kind) + 1 == count(*original, kind), "Deletion must reach the scene");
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
                require(count(*engine.getEngineLayout(), kind) == count(*original, kind) - (step > 0),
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
        save(d, file);
        auto test = load(file);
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

int main(int argc, char** argv) try {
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
