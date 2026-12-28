// Included once by engine_document.cpp. Resolution occurs only on a cold build.
namespace engine_document {
std::string inputName(InputId id) {
    static constexpr std::string_view names[]{
        "bore", "stroke", "rod ratio", "compression", "piston mass",
        "duct length", "inlet area", "outlet area", "wall thickness", "roughness",
        "valve diameter", "valve lift", "port area",
        "head area", "plug X", "plug Y", "plug depth",
        "density", "specific heat", "conductivity", "ring width", "journal radius", "bearing clearance",
        "piston area", "displacement", "clearance volume", "duct volume",
        "gasoline / oil volume", "premix oil density", "oil viscosity 40 C", "oil viscosity 100 C",
        "oil specific heat", "oil Vogel temperature", "journal length", "journal density",
        "journal specific heat", "journal conductivity", "journal initial temperature",
        "journal heat capacity", "journal to case", "case heat capacity", "case to air", "case gas rate"
    };
    static_assert(std::size(names) == std::size_t(Quantity::caseGasRate) + 1);
    if (std::size_t(id.quantity) >= std::size(names)) throw std::invalid_argument("Unknown physical quantity");
    auto label = std::string(names[std::size_t(id.quantity)]);
    using enum Quantity;
    const auto q = id.quantity;
    if ((q >= ductLength && q <= plugDepth) || q == ductVolume)
        label += " " + std::to_string(id.component);
    if (q >= plugX && q <= plugDepth) label += "/" + std::to_string(id.slot);
    return label;
}

namespace {
// Link only cylinder branches (and the inlet reed) to a runner. Group
// parallel poppets before matching. Wider trunks stay in the shared volume.
template<class T>
std::vector<ResolvedDrawing::Runner> runnerBindings(const BasicDocument<T>& d) {
    using Runner = ResolvedDrawing::Runner;
    std::vector<Runner> result;
    if (d.layout.incomplete) return result;
    std::map<std::pair<std::size_t,PipeRole>, std::vector<Runner>> groups;
    const auto chamber = [&](std::size_t id) {
        return std::ranges::any_of(d.layout.cylinders,[&](const auto& c) { return c.chamberPipe == id; });
    };
    for (std::size_t i = 0; i < d.passages.size(); ++i) {
        const auto& p = d.passages[i];
        const bool exhaust = chamber(p.from);
        const bool transfer = d.scavenging && d.scavenging->transfer == i;
        if (!exhaust && !chamber(p.to) && !(d.scavenging && p.to == d.scavenging->crankcase)) continue;
        const auto owner = exhaust ? p.to : p.from;
        const auto role = exhaust ? PipeRole::exhaust : transfer ? PipeRole::transfer : PipeRole::intake;
        auto& branches = groups[{owner,role}];
        const auto same = std::ranges::find_if(branches,[&](const Runner& r) {
            const auto& first = d.passages[r.passages.front()];
            return first.from == p.from && first.to == p.to;
        });
        if (same == branches.end()) branches.push_back({owner,0,{i}});
        else same->passages.push_back(i);
    }
    for (auto& [key,branches] : groups) {
        std::vector<std::size_t> routes;
        const auto& pipes = d.layout.pipes;
        for (std::size_t i = 0; i < pipes.size(); ++i)
            if (pipes[i].pipeId == key.first && pipes[i].role == key.second && pipes[i].length_m() > 0)
                routes.push_back(i);
        if (routes.size() > branches.size()) {
            std::stable_sort(routes.begin(),routes.end(),[&](auto a,auto b) {
                return pipes[a].diameter_m < pipes[b].diameter_m;
            });
            if (pipes[routes[branches.size()-1]].diameter_m == pipes[routes[branches.size()]].diameter_m)
                continue; // ambiguous route, do not consume its inventory
            routes.resize(branches.size());
            std::ranges::sort(routes);
        }
        if (routes.size() != branches.size()) continue;
        for (std::size_t i = 0; i < routes.size(); ++i) {
            branches[i].route = routes[i];
            result.push_back(std::move(branches[i]));
        }
    }
    return result;
}

template<class T>
DuctProfile boreProfile(const PipeRoute<T>& pipe) {
    DuctProfile profile;
    double distance = 0;
    for (std::size_t k = 0; k < pipe.path_m.size(); ++k) {
        const double diameter = pipe.diameterAt_m(k);
        if (!(diameter > 0 && std::isfinite(diameter))) throw std::invalid_argument("Invalid tube bore");
        if (k) {
            const auto& a = pipe.path_m[k-1];
            const auto& b = pipe.path_m[k];
            const double span = std::hypot(double(b[0])-a[0],double(b[1])-a[1],double(b[2])-a[2]);
            if (!span && diameter == profile.stations.back().diameter_m) continue;
            if (!(span > 0 && std::isfinite(span))) throw std::invalid_argument("Invalid bore station");
            distance += span;
        }
        profile.stations.push_back({distance,diameter});
    }
    if (!(distance > 0)) throw std::invalid_argument("Empty tube profile");
    for (auto& s : profile.stations) s.fraction /= distance;
    return profile;
}

// A matched set of independent open stubs has no common gas inventory.
// Closed branches instead feed the separately drawn collector, counted once.
template<class T>
void resolveExhaust(const BasicDocument<T>& d, ResolvedDrawing& out) {
    const auto& pipes = d.layout.pipes;
    for (auto tail : d.tailpipes) {
        const auto owner = d.passages.at(tail).from;
        if (out.exhaust.contains(owner) || d.volumes.at(owner).reservoir) continue;
        ResolvedDrawing::Exhaust group{tail};
        std::vector<bool> used(pipes.size()), connected(d.passages.size());
        connected[tail] = true;
        std::size_t open = 0;
        for (const auto& runner : out.runners) {
            if (runner.owner != owner || pipes[runner.route].role != PipeRole::exhaust) continue;
            used[runner.route] = true;
            for (auto id : runner.passages) connected[id] = true;
            const auto first = runner.passages.front();
            group.volume_m3 += out.value({Quantity::ductVolume,first});
            group.outletArea_m2 += out.value({Quantity::outletArea,first});
            ++group.branches;
            if (pipes[runner.route].outlet) ++open;
        }
        if (!group.branches) continue;
        bool complete = true;
        for (std::size_t i = 0; i < d.passages.size(); ++i) {
            const auto& p = d.passages[i];
            if ((p.from == owner || p.to == owner) && !connected[i]) complete = false;
        }
        bool outlet = false;
        for (std::size_t i = 0; i < pipes.size(); ++i) {
            const auto& pipe = pipes[i];
            if (used[i] || pipe.pipeId != owner || pipe.role != PipeRole::exhaust) continue;
            group.collector_m3 += boreProfile(pipe).volume(pipe.length_m());
            outlet |= pipe.outlet;
        }
        const bool stubs = open == group.branches && group.collector_m3 == 0;
        const bool manifold = !open && outlet;
        if (!complete || !(stubs || manifold)) continue;
        group.volume_m3 += group.collector_m3;
        out.exhaust.emplace(owner,group);
    }
}

double toSI(const PhysicalInput& supplied, std::string_view unit) {
    if (supplied.unit == unit) return supplied.value;
    if (unit == "m" && supplied.unit == "mm") return supplied.value * .001;
    if (unit == "m" && supplied.unit == "in") return supplied.value * .0254;
    if (unit == "m2" && supplied.unit == "mm2") return supplied.value * 1e-6;
    if (unit == "m2/s" && (supplied.unit == "cSt" || supplied.unit == "mm2/s")) return supplied.value * 1e-6;
    if (unit == "K" && supplied.unit == "degC") return supplied.value + 273.15;
    if (unit == "kg" && supplied.unit == "g") return supplied.value * .001;
    throw std::invalid_argument("Invalid unit for " + inputName(supplied.id));
}
}

template<class T>
ResolvedDrawing BasicDocument<T>::resolve(const engine_editor::Design<T>& d) const {
    using Q = Quantity;
    using enum Origin;
    ResolvedDrawing out;
    std::map<InputId, const PhysicalInput*> supplied;
    for (const auto& entry : physical.inputs) {
        const auto [it,inserted] = supplied.emplace(entry.id, &entry);
        if (inserted) continue;
        const auto measuredWithSource = [](const PhysicalInput& v) {
            return v.origin == Origin::measured && v.source.find_first_not_of(" \t\r\n") != std::string::npos;
        };
        if (it->second->origin == estimated && measuredWithSource(entry)) it->second = &entry;
        else if (!(entry.origin == estimated && measuredWithSource(*it->second)))
            throw std::invalid_argument("Duplicate " + inputName(entry.id));
    }
    const auto add = [&](InputId id, double value, std::string unit, Origin origin,
                         std::string source, std::vector<InputId> deps = {}) {
        bool overridden = false;
        if (const auto it = supplied.find(id); it != supplied.end()) {
            const auto& entry = *it->second;
            const auto si = toSI(entry, unit);
            if (entry.origin == derived || origin == derived)
                throw std::invalid_argument("Cannot supply a derivation for " + inputName(id));
            // The editable design owns core dimensions. Evidence for an old
            // dimension must never reinstate it or qualify its replacement.
            const bool designField = id.quantity <= Q::pistonMass;
            const bool same = T(si) == T(value);
            if (designField && entry.overrideValue && !same)
                throw std::invalid_argument("Conflicting design " + inputName(id));
            if (origin == estimated || (!designField && entry.overrideValue) || same) {
                if (!designField) value = si;
                origin = entry.origin;
                source = entry.source;
                overridden = entry.overrideValue;
                deps.clear();
            } else if (!designField) {
                throw std::invalid_argument("Override required for " + inputName(id));
            }
            supplied.erase(it);
        }
        const bool signedValue = id.quantity == Q::plugX || id.quantity == Q::plugY;
        const bool zeroAllowed = id.quantity == Q::roughness || id.quantity == Q::plugDepth
                              || id.quantity == Q::caseConductance || id.quantity == Q::caseGasRate
                              || id.quantity == Q::journalConductance || id.quantity == Q::oilVogelTemperature
                              || (id.quantity == Q::displacement && layout.incomplete);
        if (!std::isfinite(value) || !std::isfinite(T(value)) ||
            (!signedValue && (zeroAllowed ? T(value) < 0 : T(value) <= 0)))
            throw std::invalid_argument("Invalid " + inputName(id));
        const bool supported = origin == derived
            ? std::ranges::all_of(deps, [&](auto key) { return out.at(key).supported; })
            : (origin == measured || origin == documented) && source.find_first_not_of(" \t\r\n") != std::string::npos;
        if (!out.index.emplace(id, out.fields.size()).second)
            throw std::invalid_argument("Duplicate component for " + inputName(id));
        out.fields.push_back({{id,value,std::move(unit),origin,std::move(source),overridden}, std::move(deps),supported});
        return value;
    };
    const auto bore = add({Q::bore}, d.bore_m, "m", userDefined, "design");
    const auto stroke = add({Q::stroke}, d.stroke_m, "m", userDefined, "design");
    if (add({Q::rodRatio}, d.rodRatio, "1", userDefined, "design") <= .5)
        throw std::invalid_argument("Rod shorter than crank radius");
    if (add({Q::compression}, d.compressionRatio, "1", userDefined, "design") <= 1)
        throw std::invalid_argument("Invalid compression ratio");
    add({Q::pistonMass}, d.pistonMass_kg, "kg", userDefined, "design");
    const double area = add({Q::pistonArea}, std::numbers::pi*bore*bore/4, "m2", derived,
                            "pi bore^2 / 4", {{Q::bore}});
    add({Q::displacement}, area*stroke*layout.cylinders.size(), "m3", derived,
        "area x stroke x count", {{Q::pistonArea},{Q::stroke}});
    const auto clearance = add({Q::clearanceVolume}, area*stroke/(d.compressionRatio-1), "m3", derived,
        "swept / (CR - 1)", {{Q::pistonArea},{Q::stroke},{Q::compression}});
    add({Q::density}, 7200, "kg/m3", estimated, "iron liner");
    add({Q::specificHeat}, 460, "J/(kg K)", estimated, "iron liner");
    add({Q::conductivity}, 45, "W/(m K)", estimated, "iron liner");
    const auto ring = add({Q::ringWidth}, .02*bore, "m", estimated, "0.02 bore", {{Q::bore}});
    const auto journal = add({Q::journalRadius}, .25*stroke, "m", estimated, "0.25 stroke", {{Q::stroke}});
    const auto gap = add({Q::bearingClearance}, .001*journal, "m", estimated,
                         "0.001 journal radius", {{Q::journalRadius}});
    if (gap >= journal || ring >= stroke) throw std::invalid_argument("Bearing clearance or ring exceeds assembly");
    if (scavenging && !oil && !layout.cylinders.empty()) {
        const auto& crankcase = volumes.at(scavenging->crankcase);
        const EngineOil<double> base;
        // Proxy oil data remain estimates until the installed lubricant
        // is identified. Never infer viscosity from a reference rating.
        const std::string proxy = "Mobil Extra 2T product sheet, proxy for unidentified oil";
        const double ratio = add({Q::premixRatio},50,"1",estimated,"generic two-stroke ratio, see physical-inputs.md");
        const double rho = add({Q::oilDensity},867,"kg/m3",estimated,proxy);
        const double v40 = add({Q::oilViscosity40},55e-6,"m2/s",estimated,proxy);
        const double v100 = add({Q::oilViscosity100},8.8e-6,"m2/s",estimated,proxy);
        const double cp = add({Q::oilSpecificHeat},base.specificHeat_J_kgK,"J/(kg K)",estimated,"oil model default");
        const double vogel = add({Q::oilVogelTemperature},base.vogelTemperature_K,"K",estimated,"oil model default");
        if (!(ratio > 1 && T(v40) > T(v100) && vogel < 250 && carburettor.fuelDensity_kg_m3 > 0))
            throw std::invalid_argument("Invalid premix ratio, fuel density or oil viscosity curve");
        const double length = add({Q::journalLength},journal,"m",estimated,"one journal radius",{{Q::journalRadius}});
        const auto metal = [&](Q key,Q reference) {
            const auto& f = out.at({reference}).input;
            return add({key},f.value,f.unit,estimated,"liner material proxy",{{reference}});
        };
        const double density = metal(Q::journalDensity,Q::density);
        const double specific = metal(Q::journalSpecificHeat,Q::specificHeat);
        const double k = metal(Q::journalConductivity,Q::conductivity);
        const double start = add({Q::journalStart},crankcase.wall_K,"K",estimated,"initial crankcase metal");
        if (!(start >= 100 && start <= 6000)) throw std::invalid_argument("Invalid journal initial temperature");
        const double count = 2*layout.cylinders.size()+1;
        const double section = std::numbers::pi*journal*journal*count;
        const double film = count*std::numbers::pi*gap*(2*journal+gap)*length;
        add({Q::journalCapacity},section*length*density*specific+film*rho*cp,"J/K",estimated,
            "solid journals and annular films, one rod journal per cylinder and one extra main",
            {{Q::journalRadius},{Q::journalLength},{Q::bearingClearance},{Q::journalDensity},
             {Q::journalSpecificHeat},{Q::oilDensity},{Q::oilSpecificHeat}});
        add({Q::journalConductance},2*k*section/length,"W/K",estimated,"axial conduction over half a journal",
            {{Q::journalConductivity},{Q::journalRadius},{Q::journalLength}});
        add({Q::caseCapacity},crankcase.capacity_J_K,"J/K",estimated,"drawing crankcase metal");
        add({Q::caseConductance},crankcase.conductance_W_K,"W/K",estimated,"drawing crankcase to air");
        add({Q::caseGasRate},crankcase.gasWallRate_per_s,"1/s",estimated,"drawing crankcase gas contact");
    }

    for (std::size_t i = 0; i < cams.size(); ++i) {
        const auto& cam = cams[i];
        const double diameter = add({Q::valveDiameter,i}, cam.diameter_m, "m", userDefined, "cam");
        if (cam.lift_m) add({Q::valveLift,i}, *cam.lift_m, "m", userDefined, "cam");
        else add({Q::valveLift,i}, .2*diameter, "m", estimated, "0.2 valve diameter", {{Q::valveDiameter,i}});
        if (diameter > bore) throw std::invalid_argument("Valve diameter exceeds bore");
        add({Q::portArea,i}, std::numbers::pi*diameter*diameter/4, "m2", estimated,
            "full valve throat", {{Q::valveDiameter,i}});
    }
    out.runners = runnerBindings(*this);
    std::map<std::size_t, const PipeRoute<T>*> routes;
    std::map<std::size_t, std::size_t> shared;
    for (const auto& runner : out.runners) {
        routes.emplace(runner.passages.front(), &layout.pipes[runner.route]);
        for (auto p : runner.passages) if (p != runner.passages.front()) shared.emplace(p,runner.passages.front());
    }
    for (std::size_t i = 0; i < passages.size(); ++i) {
        if (shared.contains(i)) {
            for (auto q : {Q::ductLength,Q::inletArea,Q::outletArea,Q::ductVolume,Q::wallThickness,Q::roughness}) {
                const InputId owner{q,shared.at(i)};
                const auto& original = out.at(owner).input;
                add({q,i},original.value,original.unit,derived,"shared runner",{owner});
            }
            continue;
        }
        const auto* route = routes.contains(i) ? routes.at(i) : nullptr;
        const auto length = route ? add({Q::ductLength,i}, route->length_m(), "m", estimated, "route centreline")
                                  : add({Q::ductLength,i}, 3*bore, "m", estimated, "3 bores", {{Q::bore}});
        const auto cam = std::ranges::find(cams, i, &Cam::passage);
        const InputId section = cam == cams.end() ? InputId{Q::pistonArea}
                                                  : InputId{Q::portArea,std::size_t(cam-cams.begin())};
        const auto sectionArea = [](double diameter) { return std::numbers::pi*diameter*diameter/4; };
        const auto inlet = route ? add({Q::inletArea,i}, sectionArea(route->diameterAt_m(0)), "m2", estimated,"route bore")
            : add({Q::inletArea,i}, out.value(section)*(cam == cams.end() ? .25 : 1),
                  "m2", estimated, cam == cams.end() ? "0.25 piston area" : "port area", {section});
        const auto outlet = route && !route->diameters_m.empty()
            ? add({Q::outletArea,i}, sectionArea(route->diameters_m.back()), "m2", estimated,"route end bore")
            : add({Q::outletArea,i}, inlet, "m2", estimated, "uniform duct", {{Q::inletArea,i}});
        const bool profiled = route && !route->diameters_m.empty();
        double volume = length*(inlet+outlet)/2;
        if (profiled) {
            auto profile = boreProfile(*route);
            profile.stations.front().diameter_m = std::sqrt(4*inlet/std::numbers::pi);
            profile.stations.back().diameter_m = std::sqrt(4*outlet/std::numbers::pi);
            volume = profile.volume(length);
            out.profiles.emplace(i,std::move(profile));
        }
        add({Q::ductVolume,i}, volume, "m3", derived,
            profiled ? "conical segments, estimated intermediate bores" : "linear area taper",
            {{Q::ductLength,i},{Q::inletArea,i},{Q::outletArea,i}});
        if (profiled && out.profiles.at(i).stations.size() > 2) out.fields.back().supported = false;
        add({Q::wallThickness,i}, .002, "m", estimated, "tube wall");
        add({Q::roughness,i}, .00005, "m", estimated, "tube surface");
    }
    resolveExhaust(*this,out);
    for (const auto& c : layout.cylinders) {
        const auto n = c.number;
        add({Q::headArea,n}, area, "m2", estimated, "flat head", {{Q::pistonArea}});
        for (unsigned j = 0; j < ignition.magnetos; ++j) {
            const double offset = (.5*(j+.5)/ignition.magnetos - .25)*bore;
            const auto x = add({Q::plugX,n,j}, offset, "m", estimated, "symmetric row", {{Q::bore}});
            const auto y = add({Q::plugY,n,j}, 0, "m", estimated, "centreline");
            const auto depth = add({Q::plugDepth,n,j}, 0, "m", estimated, "flush");
            if (std::hypot(x,y) >= bore*.5 || depth >= clearance/area)
                throw std::invalid_argument("Plug outside chamber " + std::to_string(n));
        }
    }
    if (!supplied.empty()) throw std::invalid_argument("Unknown component for " + inputName(supplied.begin()->first));
    return out;
}
}
