#include "editor/engine_document.hpp"
#include "app/propeller_controls.hpp"
#include "audio/workshop_sound.hpp"
#include "audio/master_volume.hpp"
#include "editor/engine_toolbox.hpp"
#include <fstream>
#include <iostream>

using namespace engine_document;
using Engine = CombustionEngine<float>;

void require(bool ok, const char* message) {
    if (!ok) throw std::runtime_error(message);
}

// The old constructors are reference fixtures only. --export regenerates the
// three portable workshop drawings; normal tests always read the checked-in XML.
template<class Parameters>
Document capture(Engine& engine, const Parameters& p) {
    Document d{};
    d.layout = *engine.getEngineLayout();
    d.design = engine_editor::designOf(p);
    for (std::size_t i = 0; i < engine.getPipeComponentCount(); ++i) {
        const auto& v = engine.getPipeComponent(i);
        d.volumes.push_back({v.getComposition(), v.getVolume_m3(), v.getWallTemperature_Kelvin(),
            v.getWallHeatCapacity_J_K(), v.getExternalHeatTransfer_W_K(), v.getExternalTemperature_Kelvin(),
            v.hasFixedState()});
    }
    const auto index = [&](const auto& pipe) {
        for (std::size_t i = 0; i < d.volumes.size(); ++i)
            if (&pipe == &engine.getPipeComponent(i)) return i;
        throw std::runtime_error("Missing volume");
    };
    for (std::size_t i = 0; i < engine.getGasConnectionCount(); ++i) {
        const auto& g = engine.getGasConnection(i);
        d.passages.push_back({index(g.getFirstComponent()), index(g.getSecondComponent()),
                              g.getOpeningArea_m2(), g.getDischargeCoefficient()});
    }
    d.throttleOpening = p.throttle;
    d.mixture = p.mixture;
    d.block = p.block;
    d.starter = p.starter;
    d.inertiaStarter = p.inertiaStarter;
    d.crankAngle_rad = engine.getCrankshaftAngle_rad();
    d.crankSpeed_rad_s = p.initialSpeed_rad_s;
    d.crankFriction = p.frictionCoefficient_Nms;
    d.propeller = *engine.getPropellerParameters();
    d.hubX_m = p.propellerHubX_m;
    d.electrical = p.electrical;
    d.ignition = {unsigned(engine.getMagnetoCount()), 4 * std::numbers::pi_v<float>, p.ignitionAdvance_rad,
        p.sparkDuration_rad, p.magnetoMaxVoltage_V, p.magnetoCornerSpeed_rad_s, p.magnetoPeakDragTorque_Nm};
    if constexpr (requires { p.bankAngle_rad; }) {
        d.crankInertia = p.crankshaftInertia_kgm2;
        d.hubShaftInertia = p.hubShaftInertia_kgm2;
        d.shaftFriction = p.propellerBearingFriction_Nms;
        d.ratio = p.reductionGearRatio;
        d.carburettor = p.carburettor;
        d.pitchMode = p.propellerPitchMode;
        d.governorRPM = p.propellerGovernorEngineRPM;
        d.oil = p.oilSystem;
        d.coolant = p.coolantSystem;
        d.exhaustPipes = {0, 1};
        d.tailpipes = {0, 1};
        d.intake = 2;
        for (const auto& v : d.layout.valves)
            d.cams.push_back({2 + 2 * v.cylinder + v.exhaust, v.diameter_m, v.maxLift_m, v.opening_rad,
                              v.duration_rad, v.crankOffset_rad, v.camToCrankRatio});
        if constexpr (requires { p.supercharger; }) {
            d.name = "V12 AIRCRAFT ENGINE";
            d.model = EngineSceneModel::v12;
            d.throttle = V12Connection::throttle;
            d.blower = Blower{p.supercharger, V12Connection::firstStage, V12Connection::secondStage};
            d.ranges = {5500, 500, 1700, 2650, 3000, 3050, 1600, 200, 250, 50, 5000};
        } else {
            d.name = "V8 AIRCRAFT ENGINE";
            d.model = EngineSceneModel::v8;
            d.throttle = V8Connection::throttle;
        }
    } else {
        d.name = "50 CC TWO-STROKE";
        d.model = EngineSceneModel::singleTwoStroke;
        d.ranges = {8000, 1000, 3000, 6500, 7000, 7600, 2, .5f, 2, .5f, 7000};
        d.tailpipes.fill(TwoStrokeConnection::tailpipe);
        d.exhaustPipes.fill(TwoStrokePipe::exhaust);
        d.intake = TwoStrokePipe::intake;
        d.throttle = TwoStrokeConnection::throttle;
        d.carburettor = *p.carburettor;
        d.crankInertia = p.flywheelInertia_kgm2;
        d.hubShaftInertia = p.driveshaftInertia_kgm2;
        d.shaftFriction = p.driveshaftFrictionCoefficient_Nms;
        d.ratio = p.transmissionGearRatio;
        d.governorRPM = 6000;
        d.ignition.cycle_rad /= 2;
        d.scavenging = Scavenging{TwoStrokePipe::crankcase, TwoStrokeConnection::transferPort,
            p.crankcaseCompressionRatio, p.transferPortWidth_m, p.transferPortEdgeDrop};
        d.cams = {{TwoStrokeConnection::exhaustValve, p.exhaustValveDiameter_m, p.exhaustValveMaxLift_m,
                   p.exhaustValveOpening_rad, p.exhaustValveDuration_rad, 0, 1},
                  {TwoStrokeConnection::intakeValve, p.intakeValveDiameter_m, p.intakeValveMaxLift_m,
                   p.intakeValveOpening_rad, p.intakeValveDuration_rad, 0, 1}};
    }
    return d;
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

int main(int argc, char** argv) try {
    checkMasterVolume();
    checkWorkshopSound();
    const std::filesystem::path dir(argv[1]);
    const bool exporting = argc == 3 && std::string_view(argv[2]) == "--export";
    const auto check = [&](auto p, auto create, const char* file) {
        auto stock = create(p);
        if (exporting) save(capture(stock, p), dir / file);
        auto d = load(dir / file);
        std::cout << d.name << std::endl;
        checkGovernor(d);
        auto fresh = d.assemble(d.design);
        const auto layout = fresh.getEngineLayout();
        const auto original = stock.getEngineLayout();
        require(layout->cylinders.size() == original->cylinders.size() && layout->pipes.size() == original->pipes.size()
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
        d.propeller.spinner = SpinnerShape::pointed;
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
            && prop.bladeCount == 5 && prop.bladeType == BladeType::paddle && prop.spinner == SpinnerShape::pointed
            && prop.pitchToDiameter == .75f && !prop.variablePitch, "Edited drawing lost in XML");
        std::ofstream(temp) << "<engine version='1'><assembly/></engine>";
        bool rejected = false;
        try { load(temp); } catch (const std::invalid_argument&) { rejected = true; }
        std::filesystem::remove(temp);
        require(rejected, "Incomplete XML accepted");
    };
    V8AircraftEngineParameters<float> v8;
    v8.throttle = .1f;
    check(v8, createV8AircraftEngine<float>, "v8.xml");
    V12AircraftEngineParameters<float> v12;
    v12.throttle = .02f;
    check(v12, createV12AircraftEngine<float>, "v12.xml");
    auto single = twoStrokePropellerEngineParameters<float>();
    single.throttle = .1f;
    check(single, createTwoStrokeEngine<float>, "two-stroke.xml");
} catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
}
