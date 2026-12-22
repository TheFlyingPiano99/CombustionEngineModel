#include "editor/engine_document.hpp"

namespace engine_document {
namespace {
    void require(bool valid, const char* message) {
        if (!valid) throw std::invalid_argument(message);
    }

    template<class T>
    void validate(const BasicDocument<T>& d) {
        const auto count = d.layout.cylinders.size();
        require(!d.name.empty() && (count > 0 || d.layout.incomplete) && count <= 32 && d.ignition.magnetos <= 4
                && d.ignition.cycle_rad > 0 && d.volumes.size() <= 256 && d.passages.size() <= 512,
                "Invalid engine assembly");
        require(d.propeller.bladeCount >= 2 && d.propeller.bladeCount <= 8 && d.propeller.stationCount <= 256
                && d.propeller.diameter_m >= .1f && d.propeller.diameter_m <= 6.f, "Unsupported propeller size");
        d.propeller.validate();
        require(d.ranges.tachometerGreenFrom_rpm > 0
                && d.ranges.governorMaximum_rpm >= d.ranges.tachometerGreenFrom_rpm,
                "Invalid governor speed range");
        const auto gauge = [](float maximum, float step) {
            return step > 0 && maximum > 0 && maximum / step <= 200;
        };
        require(gauge(d.ranges.tachometerMaximum_rpm, d.ranges.tachometerStep_rpm)
             && gauge(d.ranges.powerMaximum_kW, d.ranges.powerStep_kW)
             && gauge(d.ranges.fuelFlowMaximum_kg_h, d.ranges.fuelFlowStep_kg_h), "Invalid dial scale");
        require(d.intake < d.volumes.size() && d.throttle < d.passages.size()
            && std::ranges::max(d.exhaustPipes) < d.volumes.size()
            && std::ranges::max(d.tailpipes) < d.passages.size(), "Invalid instrument connection");
        for (const auto& valve : d.layout.valves)
            require(valve.cylinder < count && valve.source < d.cams.size() &&
                    valve.camToCrankRatio > 0 && valve.duration_rad > 0, "Invalid valve");
        if (d.layout.governor && d.layout.governor->shaft)
            require(*d.layout.governor->shaft < d.layout.shafts.size(), "Invalid governor drive");
        for (const auto& gear : d.layout.gears)
            require(gear.teeth > 0 && gear.teeth <= 512 && gear.radius_m > 0, "Invalid timing gear");
        if (const auto& g = d.layout.reductionGear)
            require(g->planetCount > 0 && g->planetCount <= 32 && g->ringRadius_m > g->sunRadius_m
                && g->sunRadius_m > 0, "Invalid reduction gear");
        if (const auto& b = d.layout.supercharger)
            require(b->bladeCount > 0 && b->bladeCount <= 256, "Invalid impeller");
        for (const auto& route : d.layout.pipes)
            require(route.path_m.size() >= 2 && (route.diameters_m.empty() || route.diameters_m.size() == route.path_m.size()),
                    "Invalid route geometry");
        for (const auto& wire : d.layout.wires)
            require(wire.from < d.layout.electricDevices.size() && wire.to < d.layout.electricDevices.size()
                && wire.path_m.size() >= 2, "Invalid wire");
        for (const auto& card : d.drawing)
            if (card.position) for (int v : *card.position) require(v >= 0 && v < 100000, "Invalid drawing position");
    }
}

// Build the solver graph in dependency order. No lookup of a stock engine,
// factory, layout generator or previously running machine is involved.
template<class T>
CombustionEngine<T> BasicDocument<T>::assemble(const engine_editor::Design<T>& dimensions) const {
    validate(*this);
    require(dimensions.bore_m > 0 && dimensions.stroke_m > 0 && dimensions.rodRatio > .5f
            && dimensions.compressionRatio > 1 && dimensions.pistonMass_kg > 0, "Invalid cylinder dimensions");
    CombustionEngine<T> engine(std::size_t(0));
    for (const auto& v : volumes) {
        PipeComponent<T> pipe(v.charge, v.wall_K, v.volume_m3);
        pipe.setWallThermalProperties(v.capacity_J_K, v.conductance_W_K, v.ambient_K);
        pipe.setFixedState(v.reservoir);
        engine.addPipeComponent(std::move(pipe));
    }
    GasConnection<T>* port = nullptr;
    for (std::size_t i = 0; i < passages.size(); ++i) {
        const auto& p = passages[i];
        auto& connection = engine.connecttPipeComponents(p.from, p.to, p.area_m2, p.discharge);
        if (scavenging && scavenging->transfer == i) port = &connection;
    }
    auto& metering = engine.configureInjectionSystem(throttle, carburettor);
    metering.setThrottle(throttleOpening);
    metering.setMixture(mixture);
    if (blower) engine.configureSupercharger(blower->parameters, blower->first, blower->second);
    auto& crank = engine.addCrankshaft(crankInertia, crankFriction);
    engine.addEngineBlock(block);
    crank.setAngle_rad(crankAngle_rad);
    crank.setSpeed_rad_s(crankSpeed_rad_s);
    if (starter) engine.configureStarter(*starter);
    if (inertiaStarter) engine.configureInertiaStarter(*inertiaStarter);

    std::vector<unsigned> numbers;
    std::vector<std::size_t> jackets;
    std::vector<T> firing;
    const T area = std::numbers::pi_v<T> * dimensions.bore_m * dimensions.bore_m / 4;
    const T swept = area * dimensions.stroke_m;
    for (const auto& c : layout.cylinders) {
        std::optional<std::size_t> crankcase;
        T caseClearance = 0;
        if (scavenging) {
            require(port && scavenging->compression > 1, "Invalid scavenging port");
            crankcase = scavenging->crankcase;
            caseClearance = swept / (scavenging->compression - 1);
        }
        auto& cylinder = engine.addCylinder(c.chamberPipe, dimensions.stroke_m, area,
            swept / (dimensions.compressionRatio - 1), crankcase, caseClearance, dimensions.pistonMass_kg);
        if (port) cylinder.addPort(*port, scavenging->width_m, scavenging->edgeDrop, true);
        const T bank = dimensions.bankAngle_rad && design.bankAngle_rad
            ? c.bankAngle_rad + std::copysign(T(.5), c.bankAngle_rad) * (*dimensions.bankAngle_rad - *design.bankAngle_rad)
            : c.bankAngle_rad;
        engine.connectPiston(cylinder, c.crankOffset_rad, dimensions.rodRatio, bank, c.axialPosition_m);
        numbers.push_back(c.number);
        jackets.push_back(c.chamberPipe);
        firing.push_back(-c.crankOffset_rad - ignition.advance_rad);
        // Initial charges are specified at the stored volume. Preserve density
        // rather than mass when resizing a chamber on the drawing board.
        const auto fill = [&](std::size_t index) {
            auto& pipe = engine.getPipeComponent(index);
            auto charge = volumes[index].charge;
            charge.mass_kg *= pipe.getVolume_m3() / volumes[index].volume_m3;
            pipe.setComposition(charge);
        };
        fill(c.chamberPipe);
        if (crankcase) fill(*crankcase);
    }
    engine.setCylinderNumbers(numbers);
    for (const auto& v : cams)
        engine.addValve(v.passage, v.diameter_m, v.lift_m, v.opening_rad, v.duration_rad, v.offset_rad, v.ratio);
    const auto wrap = [](T angle, T period) {
        const T phase = std::fmod(angle, period);
        return phase < 0 ? phase + period : phase;
    };
    for (unsigned side = 0; !firing.empty() && side < ignition.magnetos; ++side) {
        auto& m = engine.addMagneto(wrap(firing.front(), ignition.cycle_rad), ignition.duration_rad,
            ignition.voltage_V, ignition.corner_rad_s, ignition.drag_Nm, firing.size(), ignition.cycle_rad);
        for (std::size_t i = 0; i < firing.size(); ++i)
            engine.addSparkplug(jackets[i], wrap(firing[i], 2 * std::numbers::pi_v<T>),
                                ignition.duration_rad, &m, m.getDistributorOutput(firing[i]));
    }
    auto& drive = engine.addDriveshaft(hubShaftInertia, shaftFriction, ratio);
    drive.setPropeller(propeller);
    drive.getPropeller()->setHubPosition_m(hubX_m);
    if (propeller.variablePitch) {
        engine.setPropellerPitchMode(pitchMode);
        engine.setPropellerGovernorEngineRPM(governorRPM);
        engine.setPropellerCommandedPitchOffset_rad(commandedOffset_rad);
        // A saved manual hub starts at its selected angle, not at the design
        // angle with an unsolicited actuator movement on the first step.
        if (pitchMode == PropellerPitchMode::manual)
            engine.setPropellerPitchOffset_rad(engine.getPropellerPitchStatus()->commandedPitchOffset_rad);
    }
    engine.setClutchEngaged(true);
    if (oil) engine.addLubricationSystem(*oil);
    if (coolant && !jackets.empty()) engine.addCoolantSystem(*coolant, jackets);
    if (electrical) engine.addElectricalSystem(*electrical);
    if (layout.incomplete) {
        auto draft = layout;
        // A bore/stroke edit to a saved draft still changes its remaining pistons.
        draft.cylinders = engine.getEngineLayout()->cylinders;
        engine.setLayout(std::move(draft));
    } else engine.setLayout(layout);
    return engine;
}

template struct BasicDocument<float>;
template struct BasicDocument<double>;
}
