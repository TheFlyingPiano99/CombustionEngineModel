#include "editor/engine_document.hpp"

namespace SimulatorSandbox {

#include "editor/resolve_physics.inl"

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
            require(b->bladeCount > 0 && b->bladeCount <= 256 && b->stageCount > 0 && b->stageCount <= 2 &&
                    (!d.blower || b->stageCount == d.blower->parameters.stageCount), "Invalid impeller");
        if (const auto& g = d.layout.reductionGear; g && (g->pinionTeeth || g->drivenTeeth)) {
            require(g->pinionTeeth >= 6 && g->drivenTeeth > g->pinionTeeth && g->drivenTeeth <= 512 &&
                    std::abs(g->ratio() - g->ringRadius_m / g->sunRadius_m) < .001, "Invalid spur reduction");
        }
        if (d.layout.supercharger && d.layout.supercharger->coolingLoop) {
            const auto& loop = *d.layout.supercharger->coolingLoop;
            require(d.blower && d.blower->chargeCooling && loop.role == PipeRole::coolant &&
                    loop.path_m.size() >= 3 && loop.path_m.front() == loop.path_m.back() && loop.diameter_m > 0 &&
                    loop.diameters_m.empty(), "Invalid charge coolant path");
        }
        require(d.layout.forkBank >= -1 && d.layout.forkBank <= 1, "Invalid connecting rod bank");
        for (const auto& lead : d.layout.ignitionLeads)
            require(lead.magneto < d.ignition.magnetos && lead.path_m.size() >= 2 &&
                    std::ranges::count(d.layout.cylinders, lead.cylinderNumber, &CylinderLayout<T>::number) == 1,
                    "Invalid magneto lead");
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

std::vector<unsigned char> MeasuredAssembly::Plate::png() const {
    // Embedded media are bounded and cannot reference arbitrary local paths.
    require(pngHex.size() >= 66 && pngHex.size() <= 4 * 1024 * 1024 && pngHex.size() % 2 == 0,
            "Invalid plate size");
    const auto digit = [](char c) {
        if (c >= '0' && c <= '9') return c - '0';
        if (c >= 'a' && c <= 'f') return c - 'a' + 10;
        if (c >= 'A' && c <= 'F') return c - 'A' + 10;
        throw std::invalid_argument("Invalid plate encoding");
    };
    std::vector<unsigned char> bytes(pngHex.size() / 2);
    for (std::size_t i = 0; i < bytes.size(); ++i)
        bytes[i] = static_cast<unsigned char>(16 * digit(pngHex[2*i]) + digit(pngHex[2*i+1]));
    constexpr unsigned char header[]{137,80,78,71,13,10,26,10,0,0,0,13,73,72,68,82};
    require(std::equal(std::begin(header), std::end(header), bytes.begin()), "Expected PNG plate");
    for (int i : {16, 20}) {
        const int dimension = 256 * bytes[i+2] + bytes[i+3];
        require(!bytes[i] && !bytes[i+1] && dimension > 0 && dimension <= 3072, "Invalid plate dimensions");
    }
    return bytes;
}

void MeasuredAssembly::validate() const {
    const auto positive = [](double x) { return x > 0 && x <= 100000; };
    require(!name.empty() && !source.empty() && dataPage && orderPage && (strokes == 2 || strokes == 4)
            && positive(bore_in) && positive(stroke_in) && positive(ratedRPM) && positive(ratedHP)
            && !cylinders.empty() && cylinders.size() <= 32 && !plates.empty() && plates.size() <= 32,
            "Invalid measured engine");
    require((arrangement == Arrangement::single) == (cylinders.size() == 1) &&
            (arrangement != Arrangement::vee || cylinders.size() % 2 == 0), "Invalid cylinder arrangement");
    double previous = -1;
    for (const auto& c : cylinders) {
        require(c.number && std::ranges::count(cylinders, c.number, &Cylinder::number) == 1 &&
                !c.id.empty() && std::abs(c.axis_deg) <= 360 && c.phase_deg >= 0 && c.phase_deg < period()
                && c.phase_deg > previous && std::ranges::count(cylinders, c.id, &Cylinder::id) == 1,
                "Invalid firing sequence");
        previous = c.phase_deg;
    }
    require(cylinders.front().phase_deg == 0, "Firing sequence must start at zero");
    if (timing) {
        require(strokes == 4 && timing->page, "Expected four-stroke checking angles");
        for (auto v : {timing->inletBeforeTDC, timing->inletAfterBDC, timing->exhaustBeforeBDC, timing->exhaustAfterTDC})
            require(v >= 0 && v < 180, "Invalid valve timing");
    }
    for (const auto& circuit : distributors) {
        require(circuit.page && circuit.setting >= 0 && (circuit.datum == DistributorCircuit::Datum::degreesBTDC
                ? circuit.setting < 180 : circuit.setting <= stroke_in), "Invalid distributor setting");
        circuit.checkOrder(period(), [&](unsigned n) {
            const auto c = std::ranges::find(cylinders,n,&Cylinder::number);
            require(c != cylinders.end(), "Missing measured cylinder");
            return c->phase_deg;
        });
    }
    for (const auto& d : drives)
        require(d.page && !d.name.empty() && positive(d.turnsPerCrank), "Invalid accessory drive");
    for (const auto& l : limits)
        require(l.page && !l.part.empty() && !l.unit.empty() && l.low <= l.high, "Invalid component limits");
    for (const auto& d : details)
        require(d.page && !d.part.empty() && !d.specification.empty(), "Invalid component specification");
    for (const auto& p : plates) {
        require(p.page && !p.label.empty() && p.quarterTurns >= 0 && p.quarterTurns <= 3, "Invalid drawing reference");
        p.png();
    }
}

// The same SI dimensions drive the mesh, pipe mass and gas cells. Keep the
// two sockets fixed. Length edits bow the centreline in its original bend
// plane, or away from the bank for a straight run.
template<class T>
static void placeRunner(PipeRoute<T>& pipe, const ResolvedDrawing& inputs, std::size_t id) {
    using enum Quantity;
    const T length = T(inputs.value({ductLength,id}));
    const T inlet = T(inputs.value({inletArea,id})), outlet = T(inputs.value({outletArea,id}));
    const auto a = pipe.path_m.front(), b = pipe.path_m.back();
    const T chord = std::hypot(b[0]-a[0], b[1]-a[1], b[2]-a[2]);
    const T tolerance = T(16)*std::numeric_limits<T>::epsilon()*length;
    if (length+tolerance < chord)
        throw std::invalid_argument(inputName({ductLength,id})+" shorter than port separation");
    const T oldLength = pipe.length_m();
    if (std::abs(length-oldLength) > tolerance) {
        const auto centre = pipe.pointAt_m(oldLength/2);
        LayoutPoint<T> normal{};
        for (int j = 0; j < 3; ++j) normal[j] = centre[j]-(a[j]+b[j])/2;
        if (std::hypot(normal[0],normal[1],normal[2]) < T(1e-6)) {
            normal = {0, a[2]-b[2], b[1]-a[1]};
            if (std::hypot(normal[1],normal[2]) < T(1e-6)) normal = {0,0,1};
        }
        const T norm = std::hypot(normal[0],normal[1],normal[2]);
        for (auto& x : normal) x /= norm;
        constexpr int segments = 32;
        pipe.path_m.resize(segments+1);
        pipe.path_m.back() = b;
        const auto bow = [&](T height) {
            for (int i = 1; i < segments; ++i) {
                const T f = T(i)/segments;
                for (int j = 0; j < 3; ++j)
                    pipe.path_m[i][j] = std::lerp(a[j],b[j],f) + normal[j]*(4*f*(1-f)*height);
            }
        };
        T lo = 0, hi = length;
        for (int i = 0; i < std::numeric_limits<T>::digits; ++i) {
            const T mid = (lo+hi)/2;
            bow(mid);
            if (pipe.length_m() < length) lo = mid;
            else hi = mid;
        }
    }
    pipe.wallThickness_m = T(inputs.value({wallThickness,id}));
    if (const auto found = inputs.profiles.find(id); found != inputs.profiles.end()) {
        const auto& profile = found->second;
        if (std::abs(length-oldLength) <= tolerance) {
            // End edits must not erase the expansion chamber between them.
            pipe.diameters_m.front() = T(profile.stations.front().diameter_m);
            pipe.diameters_m.back() = T(profile.stations.back().diameter_m);
            return;
        }
        // A length edit changed the path. Preserve the new bends and
        // reinsert each original bore station at its fractional distance.
        const auto path = pipe;
        const double total = path.length_m();
        pipe.path_m.clear();
        pipe.diameters_m.clear();
        double station = 0;
        std::size_t next = 1;
        for (std::size_t k = 0; k < path.path_m.size(); ++k) {
            const auto& point = path.path_m[k];
            if (k) {
                const auto& prev = path.path_m[k-1];
                station += std::hypot(point[0]-prev[0],point[1]-prev[1],point[2]-prev[2]);
            }
            const double fraction = k+1 == path.path_m.size() ? 1 : station/total;
            while (next+1 < profile.stations.size() && profile.stations[next].fraction <= fraction) {
                const auto& s = profile.stations[next++];
                const auto pos = path.pointAt_m(T(s.fraction*total));
                if (pos == point || pos == pipe.path_m.back()) continue;
                pipe.path_m.push_back(pos);
                pipe.diameters_m.push_back(T(s.diameter_m));
            }
            pipe.path_m.push_back(point);
            pipe.diameters_m.push_back(T(profile.diameter(fraction)));
        }
        return;
    }
    pipe.diameter_m = std::sqrt(4*inlet/std::numbers::pi_v<T>);
    pipe.diameters_m.clear();
    if (inlet == outlet) return;
    // Sample a linear *area* taper, preserving every bend and both sockets.
    const auto path = pipe.path_m;
    pipe.path_m.resize(1);
    pipe.diameters_m.push_back(pipe.diameter_m);
    T station = 0;
    for (std::size_t i = 1; i < path.size(); ++i) {
        const auto& from = path[i-1];
        const auto& to = path[i];
        const T span = std::hypot(to[0]-from[0],to[1]-from[1],to[2]-from[2]);
        const int steps = std::max(1,int(std::ceil(16*span/length)));
        for (int k = 1; k <= steps; ++k) {
            const T f = T(k)/steps;
            auto& point = pipe.path_m.emplace_back();
            for (int j = 0; j < 3; ++j) point[j] = std::lerp(from[j],to[j],f);
            const T section = std::lerp(inlet,outlet,std::min(T(1),(station+span*f)/length));
            pipe.diameters_m.push_back(std::sqrt(4*section/std::numbers::pi_v<T>));
        }
        station += span;
    }
}

// Fit the common intake trunks to the capacity left after the runners.
// Preserve the original axes and relative bores of the unmeasured trunks.
template<class T>
static void placeIntake(const BasicDocument<T>& d, EngineLayout<T>& layout, const ResolvedDrawing& inputs) {
    std::vector<bool> branch(layout.pipes.size());
    double used = 0;
    for (const auto& runner : inputs.runners) if (runner.owner == d.intake) {
        branch[runner.route] = true;
        used += inputs.value({Quantity::ductVolume,runner.passages.front()});
    }
    if (!used || d.volumes.at(d.intake).reservoir) return;
    const double remaining = d.volumes[d.intake].volume_m3-used;
    if (!(remaining > 0)) throw std::invalid_argument("Runners exceed shared intake volume");
    const auto trunk = [&](std::size_t i) {
        const auto& p = layout.pipes[i];
        return !branch[i] && p.role == PipeRole::intake && p.pipeId == d.intake;
    };
    double modelVolume = 0;
    for (std::size_t i = 0; i < layout.pipes.size(); ++i) if (trunk(i)) {
        const auto& p = layout.pipes[i];
        for (std::size_t k = 1; k < p.path_m.size(); ++k) {
            const auto& a = p.path_m[k-1];
            const auto& b = p.path_m[k];
            const double x = p.diameterAt_m(k-1), y = p.diameterAt_m(k);
            modelVolume += std::hypot(b[0]-a[0],b[1]-a[1],b[2]-a[2])*std::numbers::pi*(x*x+x*y+y*y)/12;
        }
    }
    if (!(modelVolume > 0)) return; // no separate common trunk in this drawing
    const T scale = T(std::sqrt(remaining/modelVolume));
    for (std::size_t i = 0; i < layout.pipes.size(); ++i) if (trunk(i)) {
        auto& pipe = layout.pipes[i];
        pipe.diameter_m *= scale;
        for (auto& diameter : pipe.diameters_m) diameter *= scale;
    }
}

template<class T>
static CycleGeometry<T> compileGeometry(const BasicDocument<T>& d, const EngineLayout<T>& layout,
                                        const ResolvedDrawing& inputs) {
    using enum Quantity;
    const auto get = [&](Quantity q, std::size_t id = 0) { return T(inputs.value({q,id})); };
    CycleGeometry<T> data;
    const auto count = layout.cylinders.size();
    data.volume_m3.resize(count);
    data.wallArea_m2.resize(count);
    data.valveArea_m2.resize(d.cams.size());
    data.ducts.resize(d.passages.size());
    constexpr T turn = T(2)*std::numbers::pi_v<T>;
    const T footprint = get(pistonArea), minimum = get(clearanceVolume);
    for (std::size_t i = 0; i < count; ++i) {
        const auto& c = layout.cylinders[i];
        const auto drop = [&](T angle) {
            return c.rodLength_m + c.crankRadius_m() - c.pistonPinDistance_m(angle);
        };
        data.volume_m3[i].compile(turn, [&](T angle) { return minimum + footprint*drop(angle); });
        const T faces = get(headArea,c.number) + footprint;
        data.wallArea_m2[i].compile(turn, [&](T angle) {
            return faces + std::numbers::pi_v<T>*c.bore_m*(minimum/footprint + drop(angle));
        });
    }
    for (std::size_t i = 0; i < d.cams.size(); ++i) {
        const auto& v = d.cams[i];
        const T period = turn/v.ratio;
        const T diameter = get(valveDiameter,i);
        const T curtain = std::numbers::pi_v<T>*diameter*get(valveLift,i);
        const T limit = std::min(get(portArea,i), std::numbers::pi_v<T>*diameter*diameter/4);
        data.valveArea_m2[i].compile(period, [&](T angle) {
            T elapsed = std::fmod(angle + v.offset_rad - v.opening_rad, period);
            if (elapsed < 0) elapsed += period;
            if (elapsed >= v.duration_rad) return T(0);
            const T s = std::sin(std::numbers::pi_v<T>*elapsed/v.duration_rad);
            return std::min(limit, curtain*s*s);
        });
    }
    for (std::size_t i = 0; i < data.ducts.size(); ++i)
        data.ducts[i] = {get(ductLength,i),get(inletArea,i),get(outletArea,i),get(wallThickness,i),get(roughness,i)};
    return data;
}

// Build the solver graph in dependency order. No lookup of a stock engine,
// factory, layout generator or previously running machine is involved.
template<class T>
CombustionEngine<T> BasicDocument<T>::assemble(const engine_editor::Design<T>& dimensions) const {
    validate(*this);
    const auto resolved = resolve(dimensions);
    CombustionEngine<T> engine(std::size_t(0));
    for (const auto& v : volumes) {
        PipeComponent<T> pipe(v.charge, v.wall_K, v.volume_m3);
        pipe.setWallThermalProperties(v.capacity_J_K, v.conductance_W_K, v.ambient_K);
        pipe.setGasWallRate(v.gasWallRate_per_s);
        pipe.setFixedState(v.reservoir);
        engine.addPipeComponent(std::move(pipe));
    }
    GasConnection<T>* port = nullptr;
    GasConnection<T>* exhaust = nullptr;
    if (scavenging) {
        require((!scavenging->exhaustPort || *scavenging->exhaustPort < passages.size()) &&
                (!scavenging->reed || *scavenging->reed < passages.size()), "Invalid two-stroke passage");
    }
    for (std::size_t i = 0; i < passages.size(); ++i) {
        const auto& p = passages[i];
        auto& connection = engine.connecttPipeComponents(p.from, p.to, p.area_m2, p.discharge);
        if (scavenging && scavenging->transfer == i) port = &connection;
        if (scavenging && scavenging->exhaustPort == i) exhaust = &connection;
        if (scavenging && scavenging->reed == i) connection.setOneWay(true);
    }
    auto& metering = engine.configureInjectionSystem(throttle, carburettor);
    if (diesel) {
        require(!ignition.magnetos && ignition.distributors.empty() && !scavenging &&
                !cams.empty() && std::ranges::all_of(cams, [](const auto& cam) { return cam.ratio == T(.5); }),
                "Direct injection requires four-stroke cams and no magnetos");
        require(carburettor.floatBowlCapacity_kg > 0 && carburettor.fullBoost_kPa == 0,
                "Diesel requires a fuel gallery and an unthrottled intake");
        const auto& inlet = volumes.at(passages.at(throttle).from).charge;
        require(inlet.liquidFuelFraction == 0 && inlet.vaporisedFuelFraction == 0 && inlet.gasFuelFraction == 0,
                "Diesel inlet must supply air, not premixed fuel");
        for (const auto& c : layout.cylinders) {
            require(std::ranges::count(layout.cylinders, c.chamberPipe, &CylinderLayout<T>::chamberPipe) == 1 &&
                    c.chamberPipe != intake && c.chamberPipe != passages[throttle].to,
                    "Each injector needs its own combustion chamber");
        }
        metering.configureDiesel(*diesel, crankAngle_rad);
    }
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
        if (exhaust) cylinder.addPort(*exhaust,scavenging->exhaustWidth_m,scavenging->exhaustEdgeDrop,true);
        if (port) cylinder.addPort(*port, scavenging->width_m, scavenging->edgeDrop, true);
        const T bank = dimensions.bankAngle_rad && design.bankAngle_rad
            ? c.bankAngle_rad + std::copysign(T(.5), c.bankAngle_rad) * (*dimensions.bankAngle_rad - *design.bankAngle_rad)
            : c.bankAngle_rad;
        engine.connectPiston(cylinder, c.crankOffset_rad, dimensions.rodRatio, bank, c.axialPosition_m, c.knuckleRadius_m);
        numbers.push_back(c.number);
        if (diesel) metering.addInjector(engine.getPipeComponent(c.chamberPipe), c.crankOffset_rad);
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
    for (std::size_t i = 0; i < cams.size(); ++i) {
        const auto& v = cams[i];
        engine.addValve(v.passage, T(resolved.value({Quantity::valveDiameter,i})),
                        T(resolved.value({Quantity::valveLift,i})), v.opening_rad, v.duration_rad, v.offset_rad, v.ratio);
    }
    const auto wrap = [](T angle, T period) {
        const T phase = std::fmod(angle, period);
        return phase < 0 ? phase + period : phase;
    };
    require(ignition.distributors.empty() || ignition.distributors.size() == ignition.magnetos,
            "Expected one circuit per magneto");
    for (unsigned side = 0; !firing.empty() && side < ignition.magnetos; ++side) {
        if (!ignition.distributors.empty()) {
            // A dismantled layout cannot run. Keep its original terminal IDs for undo/repair.
            if (layout.incomplete) continue;
            const auto& circuit = ignition.distributors[side];
            const T advance = T(circuit.advanceRadians(dimensions.stroke_m,dimensions.rodRatio));
            const auto indexOf = [&](unsigned n) {
                require(std::ranges::count(numbers,n) == 1, "Missing or ambiguous magneto terminal");
                return std::size_t(std::ranges::find(numbers,n) - numbers.begin());
            };
            const auto phase = [&](unsigned n) { return -layout.cylinders[indexOf(n)].crankOffset_rad - advance; };
            circuit.checkOrder(ignition.cycle_rad,phase);
            auto& m = engine.addMagneto(wrap(phase(circuit.outputs.front()),ignition.cycle_rad), ignition.duration_rad,
                ignition.voltage_V, ignition.corner_rad_s, ignition.drag_Nm, circuit.outputs.size(), ignition.cycle_rad);
            for (std::size_t k = 0; k < circuit.outputs.size(); ++k) {
                const auto n = circuit.outputs[k];
                engine.addSparkplug(jackets[indexOf(n)], wrap(phase(n),2*std::numbers::pi_v<T>),
                                    ignition.duration_rad, &m, k);
            }
            continue;
        }
        auto& m = engine.addMagneto(wrap(firing.front(), ignition.cycle_rad), ignition.duration_rad,
            ignition.voltage_V, ignition.corner_rad_s, ignition.drag_Nm, firing.size(), ignition.cycle_rad);
        for (std::size_t i = 0; i < firing.size(); ++i)
            engine.addSparkplug(jackets[i], wrap(firing[i], 2 * std::numbers::pi_v<T>),
                                ignition.duration_rad, &m, m.getDistributorOutput(firing[i]));
    }
    auto& drive = engine.addDriveshaft(hubShaftInertia, shaftFriction, ratio);
    drive.setPropeller(propeller);
    engine.configureIgnitionAdvance(ignition.additionalAdvance_rad, ignition.fullAdvanceThrottle);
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
    if (blower && blower->chargeCooling) engine.addChargeCooling(*blower->chargeCooling);
    if (electrical) engine.addElectricalSystem(*electrical);
    if (layout.incomplete) {
        auto draft = layout;
        // A bore/stroke edit to a saved draft still changes its remaining pistons.
        draft.cylinders = engine.getEngineLayout()->cylinders;
        engine.setLayout(std::move(draft));
    } else {
        auto assembled = layout;
        for (const auto& runner : resolved.runners)
            placeRunner(assembled.pipes[runner.route],resolved,runner.passages.front());
        placeIntake(*this,assembled,resolved);
        engine.setLayout(std::move(assembled));
    }
    if (!layout.incomplete) engine.setCycleGeometry(compileGeometry(*this, *engine.getEngineLayout(), resolved));
    return engine;
}

template struct BasicDocument<float>;
template struct BasicDocument<double>;
}

} // namespace SimulatorSandbox
