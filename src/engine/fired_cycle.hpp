#pragma once
#include "editor/engine_document.hpp"
#include "engine/cycle_events.hpp"
#include "engine/phase_history.hpp"
#include "gas/petrol_flame.hpp"
#include "gas/diesel_spray.hpp"
#include "gas/cylinder_wall.hpp"
#include "gas/runner_network.hpp"

namespace SimulatorSandbox {

namespace cycle {
template<class T> class ShaftCycle;
template<class T> class ThermalCircuit;
// Crank-driven full gas path. The imposed shaft speed and inputs belong to
// the host. Each interval is split before changing a valve or firing a plug.
template<class T>
class FiredCycle {
    using Id = std::size_t;
    using Drawing = engine_document::BasicDocument<T>;
    struct Cylinder {
        Id number, chamber;
        CylinderWall<T> wall;
        std::optional<PetrolFlame<T>> flame;
        DieselSpray<T> spray;
        std::vector<Id> in, out;
        std::optional<TwoZone<T>> zones;
        T induction{}, residual{}, jetMass{}, jetImpulse{}, jetSpeed{};
        T burned_kg{}, peak_Pa{};
        double linerHeat_J{}, rejected_J{};
        bool sparked{}, spontaneous{};
    };
public:
    struct Controls {
        T throttle, mixture;
        bool ignition = true, pump = true;
        unsigned gear = 0;
        bool generator = true;
        bool operator==(const Controls&) const = default;
    };
    struct Totals {
        Parcel<T> boundary; // external gas only, positive in
        T metered_kg{}, fuelEnergy_J{}, burned_kg{};
        double work_J{}, caseWork_J{}, ventWork_J{}, compressor_J{};
        double pumped_kg{}, fuelPump_J{}, lift_J{};
        double indicated_J() const { return work_J+caseWork_J+ventWork_J; }
        T exhaustFuel_kg{}, freshExhaust_kg{}, reactedFresh_kg{};
        double wallHeat_J{}, linerHeat_J{}, rejected_J{}, chargeHeat_J{};
        unsigned sparks{}, autoIgnitions{}, extrapolated{};
    } totals;

    // The immutable drawing must outlive the cycle.
    enum class Initial { cold, motored };
    enum class Walls { conducting, insulated };
    FiredCycle(const Drawing& drawing, T dx, Initial initial = Initial::cold, Walls walls = Walls::conducting,
               std::shared_ptr<const CycleGeometry<T>> compiled = {})
        : d(drawing), geometry(compiled ? std::move(compiled) : d.assemble(d.design).getCycleGeometry()), schedule(d),
          phase(d.crankAngle_rad), tank(d.carburettor.initialTankFuel_kg),
          bowl(d.carburettor.floatBowlCapacity_kg), thermal(walls) {
        if (!geometry || d.layout.incomplete || geometry->volume_m3.size()!=d.layout.cylinders.size() ||
            geometry->valveArea_m2.size()!=d.cams.size() || geometry->ducts.size()!=d.passages.size())
            throw std::invalid_argument("Incomplete or mismatched cycle components");
        if (d.diesel) d.diesel->validate();
        else if (!d.ignition.magnetos) throw std::invalid_argument("Expected petrol ignition");
        const auto inputs = d.resolve(d.design);
        using Q = engine_document::Quantity;
        area = T(inputs.value({Q::pistonArea}));
        minimum = T(inputs.value({Q::clearanceVolume}));
        swept = area*d.design.stroke_m;
        if (d.scavenging) caseMinimum = swept/(d.scavenging->compression-1);
        std::vector<Id> ids;
        std::vector<bool> fixed(d.volumes.size());
        // A vehicle can add silencers downstream of the stand outlets.
        // Only the terminal air volume may supply or absorb unlimited gas.
        std::array<Id,2> terminal = d.tailpipes;
        for (auto& pipe : terminal) {
            auto node = d.passages.at(pipe).to;
            for (Id depth = 0; !d.volumes.at(node).reservoir; ++depth) {
                if (depth >= d.volumes.size()) throw std::invalid_argument("Exhaust outlet cycle");
                std::optional<Id> next;
                for (Id i = 0; i < d.passages.size(); ++i) if (d.passages[i].from == node) {
                    if (next) throw std::invalid_argument("Ambiguous exhaust termination");
                    next = d.passages[i].to;
                    pipe = i;
                }
                if (!next) break;
                node = *next;
            }
            fixed[node] = true;
        }
        for (Id i = 0; i < d.volumes.size(); ++i) {
            const auto& v = d.volumes[i];
            const auto& s = v.charge;
            fixed[i] = fixed[i] || v.reservoir;
            const T fuel = s.gasFuelFraction+s.vaporisedFuelFraction;
            const T products = s.exhaustGasFraction;
            const T co2 = products*T(8*44.0094/(8*44.0094+9*18.01528));
            Masses<T> m{s.inertGasFraction,s.oxygenFraction,co2,products-co2,fuel,0,s.liquidFuelFraction};
            T volume = v.volume_m3, fill = 0;
            if (const auto group = inputs.exhaust.find(i); group != inputs.exhaust.end())
                volume = T(group->second.volume_m3);
            for (Id j = 0; j < d.layout.cylinders.size(); ++j)
                if (d.layout.cylinders[j].chamberPipe == i) {
                    volume = geometry->volume_m3[j].at(T(phase));
                    if (initial == Initial::motored && !d.scavenging)
                        fill = trappedVolume(i,j);
                }
            if (d.scavenging && d.scavenging->crankcase == i)
                volume = caseMinimum+swept+minimum-geometry->volume_m3.front().at(T(phase));
            const T mass = s.mass_kg*(fill ? fill : volume)/v.volume_m3;
            const T factor = mass/std::accumulate(m.begin(),m.end(),T{});
            for (auto& x : m) x *= factor;
            Charge<T> charge(m,fill ? fill : volume,s.oxidizerTemperature_Kelvin);
            if (fill) charge.displace(volume);
            ids.push_back(network.gas.volume(charge,fixed[i],1-products));
        }
        network.connect(d,inputs,*geometry,ids,dx);
        for (Id i = 0; i < terminal.size(); ++i) {
            if (i && terminal[i] == terminal.front()) continue;
            outlets[i].push_back(linkId(terminal[i]));
            for (const auto& [passage,id] : network.extraOutlets)
                if (terminal[i] == passage) outlets[i].push_back(id);
        }
        for (const auto& [passage,id] : network.extraOutlets)
            if (fixed[d.passages[passage].to]) boundaries.emplace_back(id,-1);
        for (Id i = 0; i < d.passages.size(); ++i) {
            const auto& p = d.passages[i];
            if (fixed[p.from] != fixed[p.to]) boundaries.emplace_back(linkId(i),fixed[p.from] ? 1 : -1);
        }
        for (const auto& c : d.layout.cylinders) {
            const auto& v = d.volumes[c.chamberPipe];
            const auto& profile = geometry->wallArea_m2.at(cylinders.size()).values;
            Cylinder cylinder{c.number,c.chamberPipe,
                CylinderWall<T>(v.wall_K,v.capacity_J_K,*std::max_element(profile.begin(),profile.end()),
                                T(inputs.value({Q::density})),T(inputs.value({Q::specificHeat})),
                                T(inputs.value({Q::conductivity})))};
            if (!d.diesel) cylinder.flame.emplace(PetrolFlame<T>::assemble(inputs,c.number,d.ignition.magnetos));
            for (Id i = 0; i < d.passages.size(); ++i) {
                if (d.passages[i].to == c.chamberPipe) cylinder.in.push_back(linkId(i));
                if (d.passages[i].from == c.chamberPipe) cylinder.out.push_back(linkId(i));
            }
            cylinders.push_back(std::move(cylinder));
        }
        const T rating = T(d.carburettor.octaneRating);
        delayScale = T(.01768)*std::pow(std::max(T(.5),rating/100),T(3.402))
                              *std::exp(T(3.402)*std::min(T(0),rating-50)/50);
    }
    FiredCycle(Drawing&&,T,Initial = Initial::cold,Walls = Walls::conducting,
               std::shared_ptr<const CycleGeometry<T>> = {}) = delete;
    double angle() const { return phase; }
    double replaySeconds() const { return replayed; }
    T underside_Pa() const {
        return network.gas.cell(d.scavenging ? d.scavenging->crankcase : d.passages[d.throttle].from).gas.pressure;
    }
    void startWindow() {
        totals = {};
        for (auto& c : cylinders) {
            c.burned_kg = c.peak_Pa = 0;
            c.linerHeat_J = 0;
            c.rejected_J = 0;
        }
    }
    T fuelSupply_kg() const { return T(tank+bowl); }
    double availableFuel_kg(bool pump) const { return bowl+(pump ? tank : 0); }
    struct Exhaust {
        double pressure_kPa{};
        std::array<double,2> discharged_kg{};
    };
    // Outlet pressure is area-weighted just upstream of the free-air
    // boundary. Integrate every independent stub, including reversals.
    Exhaust exhaust() const {
        Exhaust sample;
        double area = 0;
        for (Id bank = 0; bank < outlets.size(); ++bank) for (auto id : outlets[bank]) {
            const auto& link = network.gas.link(id);
            sample.discharged_kg[bank] += link.transferred_kg;
            area += link.area_m2;
            sample.pressure_kPa += double(link.area_m2)*network.gas.cell(link.a).gas.pressure;
        }
        if (area) sample.pressure_kPa /= area*1000;
        return sample;
    }
    T liquid_kg() const {
        T total = film;
        if (d.diesel) for (const auto& c : cylinders) total += c.spray.liquid_kg();
        return total;
    }
    T wallImpulse_Ns() const { return network.gas.wallImpulse_Ns(); }
    const auto& cylinder(Id i) const { return cylinders.at(i); }
    const auto& volume(Id i) const { return network.gas.cell(i); }
    double transferred_kg(Id passage) const {
        const auto id=network.links.at(passage);
        return id ? network.gas.link(*id).transferred_kg : 0.;
    }
    T gasTemperature_K(Id i) const { return network.gas.cell(cylinders.at(i).chamber).gas.kelvin; }
    double wallEnergy_J() const {
        double energy = 0;
        for (const auto& c : cylinders) energy += c.wall.energy_J();
        return energy;
    }
    T pressure_Pa(Id i) const {
        const auto& c = cylinders.at(i);
        return c.zones ? c.zones->pressure_Pa() : network.gas.cell(c.chamber).gas.pressure;
    }
    Parcel<T> inventory() const {
        auto stock = network.gas.inventory();
        const T liquid = liquid_kg();
        stock.kg[d.diesel ? liquidHeptane : liquidIsoOctane] += liquid;
        stock.fresh_kg += liquid;
        stock.energy_J += liquid*fuelEnthalpy();
        return stock;
    }
    void advance(double dt, double w0, double w1, const Controls& input) {
        if (!(input.throttle >= 0 && input.throttle <= 1 && input.mixture >= 0 && input.mixture <= 1 &&
              input.gear < 2)) throw std::invalid_argument("Invalid cycle controls");
        const auto& ignition = d.ignition;
        const double advance = ignition.additionalAdvance_rad*std::min(T(1),input.throttle/ignition.fullAdvanceThrottle);
        phase = schedule.advance(phase,dt,w0,w1,advance,
            [&](double time,double a,double b) { step(time,a,b,T((b-a)/time),input); },
            [&](const Event& e,int direction) {
                if (direction > 0 && e.kind == Boundary::sparkBegin && input.ignition)
                    for (auto& c : cylinders) if (c.number == e.component) {
                        c.flame->spark(e.circuit);
                        c.sparked = true;
                        ++totals.sparks;
                    }
            });
    }
private:
    friend class ShaftCycle<T>;
    friend class ThermalCircuit<T>;
    // Reuse preallocated storage for a trial across zero speed. Immutable
    // drawing, event schedule and geometry are shared by both states.
    void restore(const FiredCycle& other) {
        network = other.network;
        cylinders = other.cylinders;
        phase = other.phase;
        replayed = other.replayed;
        tank = other.tank;
        tankCorrection = other.tankCorrection;
        bowl = other.bowl;
        film = other.film;
        totals = other.totals;
    }
    const Drawing& d;
    std::shared_ptr<const CycleGeometry<T>> geometry;
    EventSchedule schedule;
    RunnerNetwork<T> network;
    std::optional<PhaseHistory<T>> history;
    double replayed{};
    bool multirate{}, freeShaft{};
    std::vector<Cylinder> cylinders;
    std::vector<std::pair<Id,int>> boundaries;
    std::array<std::vector<Id>,2> outlets;
    double phase, tank, bowl, tankCorrection{};
    std::optional<T> impellerSpeed; // supplied by the clutch when a shaft is fitted
    Walls thermal;
    T area{}, minimum{}, swept{}, caseMinimum{}, delayScale{}, film{};

    Id linkId(Id passage) const { return *network.links.at(passage); }
    // At imposed running speed a sealed cylinder has already compressed
    // its trapped charge since intake closing. Reconstruct that history
    // before recording the initial inventory, without assuming a prior fire.
    T trappedVolume(Id chamber, Id cylinder) const {
        T last = std::numeric_limits<T>::max(), fill = 0;
        for (const auto& cam : d.cams) {
            const auto& p = d.passages[cam.passage];
            if (p.from != chamber && p.to != chamber) continue;
            const T period = 2*std::numbers::pi_v<T>/cam.ratio;
            T age = std::fmod(T(phase)+cam.offset_rad-cam.opening_rad,period);
            if (age < 0) age += period;
            if (age < cam.duration_rad) return 0;
            age -= cam.duration_rad;
            if (age < last) {
                last = age;
                fill = p.to == chamber ? geometry->volume_m3[cylinder].at(T(phase)-age) : T(0);
            }
        }
        return fill;
    }
    T fuelEnthalpy() const { return T(d.diesel ? 2240 : 2120)*(d.carburettor.fuelTemperature_Kelvin-T(298.15)); }
    T draw(T requested) {
        const T dose = T(std::min(bowl,double(requested)));
        bowl -= dose;
        totals.metered_kg += dose;
        totals.fuelEnergy_J += dose*fuelEnthalpy();
        return dose;
    }
    void refill(T dt, T speed) {
        const auto& p = d.carburettor;
        // Mechanical branch of InjectionSystem::solveFeed. The float
        // needle throttles the flow as the bowl or gallery fills.
        const double capacity = p.pumpMaxFlowRate_kg_s*dt*std::min(1.,std::abs(double(speed))/(40*std::numbers::pi));
        if (capacity <= 0) return;
        const double lift = std::max(0.,p.fuelDensity_kg_m3*9.81*p.tankToCrankLift_m);
        const double head = p.mechanicalShutoffHead_Pa;
        if (lift >= head) return;
        const double mass = std::min({tank,capacity*(1-lift/head),double(p.floatBowlCapacity_kg)-bowl});
        if (mass <= 0) return;
        // A pump stroke can be millions of times smaller than a full
        // tank. Carry the rounding remainder between withdrawals.
        const double debit = mass == tank ? tank : mass+tankCorrection;
        const double next = tank-debit;
        tankCorrection = (next-tank)+debit;
        tank = next;
        bowl += mass;
        totals.pumped_kg += mass;
        totals.fuelPump_J += head*(1-mass/capacity)*mass/p.fuelDensity_kg_m3;
        totals.lift_J += lift*mass/p.fuelDensity_kg_m3;
    }
    void meter(T dt, const Controls& control) {
        const auto& p = d.carburettor;
        auto& gas = network.gas;
        const auto& throttle = gas.link(linkId(d.throttle));
        const T density = p.densityCompensated ? T(1.225) : gas.cell(throttle.a).gas.density;
        const T ratio = p.mainJetDiameter_m/p.venturiDiameter_m;
        const T fuel = control.mixture*p.jetDischargeCoefficient*ratio*ratio*
                       std::sqrt(p.fuelDensity_kg_m3/density)*throttle.forward_kg;
        film += draw(fuel);
        if (!film) return;
        // Stationary spray inventory on the wet side of the throttle. Only
        // vapor enters the flow. Its latent heat comes from the inlet gas.
        const auto& inlet = gas.cell(throttle.b);
        const T t = inlet.gas.kelvin;
        const T psat = T(101325)*std::exp(T(30790/8.314462618)*(T(1/372.39)-1/t));
        const T capacity = psat*inlet.volume/(T(8314.462618/114.2285)*t)-inlet.parcel.kg[isoOctane];
        const T vapor = std::min(film,std::max(T(0),capacity))*-std::expm1(-dt/T(.01));
        if (!vapor) return;
        auto next = inlet.parcel;
        next.kg[isoOctane] += vapor;
        next.fresh_kg += vapor;
        next.energy_J += vapor*fuelEnthalpy();
        gas.chamber(throttle.b,next,inlet.volume);
        film -= vapor;
    }
    using Heat = typename CylinderWall<T>::Heat;
    Heat heatTransfer(Id i, T mid, T dt, T omega, bool exchanging) const {
        if (thermal == Walls::insulated) return {};
        const auto& c = cylinders[i];
        const auto& state = network.gas.cell(c.chamber);
        const bool divided = c.zones && !exchanging;
        const T pressure = divided ? c.zones->pressure_Pa() : state.gas.pressure;
        const T speed = d.design.stroke_m*std::abs(omega)/std::numbers::pi_v<T>;
        const T factor = CylinderWall<T>::coefficient(state.volume,pressure,speed);
        const T surface = geometry->wallArea_m2[i].at(mid);
        if (!divided)
            return c.wall.exchange(c.wall.contact(state.parcel.kg,state.gas.kelvin,surface,factor,dt));
        const auto contact = [&](const auto& zone) {
            return c.wall.contact(zone.kg,zone.kelvin,surface*(zone.volume_m3/state.volume),factor,dt);
        };
        return c.wall.exchange(contact(c.zones->unburned()),contact(c.zones->burned()));
    }
    double volumeChange(Id cylinder, double start, double finish) const {
        if constexpr (std::is_same_v<T,double>) return 0;
        // Keep travel in shaft precision even when the profile and
        // parcel are stored in float. This matters when starting at rest.
        const auto& profile = geometry->volume_m3[cylinder];
        const auto sample = [&](double angle) {
            const double bin = angle/profile.period_rad*profile.values.size();
            const double i = std::floor(bin);
            const auto index = std::size_t(std::int64_t(i))%profile.values.size();
            return std::lerp(double(profile.values[index]),
                             double(profile.values[(index+1)%profile.values.size()]),bin-i);
        };
        return sample(finish)-sample(start);
    }
    void step(double seconds, double start, double finish, T omega, const Controls& control) {
        const T dt = T(seconds);
        auto& gas = network.gas;
        const T mid = T((start+finish)/2);
        const T drop = (geometry->volume_m3.front().at(mid)-minimum)/swept;
        network.openings(d,*geometry,mid,drop);
        const auto& carb = d.carburettor;
        const T r = carb.throttleBoreDiameter_m/2;
        const T opening = d.diesel ? T(1) : std::lerp(carb.idleThrottleOpening,T(1),control.throttle);
        gas.opening(linkId(d.throttle),std::numbers::pi_v<T>*r*r*opening);
        if (const auto& s = d.scavenging) {
            const T volume = caseMinimum+swept+minimum-geometry->volume_m3.front().at(T(finish));
            totals.caseWork_J += gas.displace(s->crankcase,volume-network.allocated_m3[s->crankcase],
                                              0,-volumeChange(0,start,finish));
        }
        if (const auto& blower = d.blower) {
            const auto& p = blower->parameters;
            for (unsigned j = 0; j < p.stageCount; ++j) {
                const T tip = impellerSpeed.value_or(omega*p.gearRatios[p.fixedDrive ? 0 : control.gear])*p.tipRadius_m[j];
                gas.compressor(linkId(j ? blower->second : blower->first),p.workCoefficient*tip*tip,p.efficiency);
            }
        }
        for (Id i = 0; i < cylinders.size(); ++i) {
            auto& c = cylinders[i];
            const T volume = geometry->volume_m3[i].at(T(finish));
            const double change = std::is_same_v<T,float> ? volumeChange(i,start,finish) :
                                  volume-gas.cell(c.chamber).volume;
            if (!d.scavenging) totals.ventWork_J -= double(underside_Pa())*change;
            const auto open = [&](Id id) { return gas.link(id).area_m2 > 0; };
            const bool exchanging = std::any_of(c.in.begin(),c.in.end(),open) || std::any_of(c.out.begin(),c.out.end(),open);
            if (multirate) c.wall.sample(seconds);
            const Heat heat = heatTransfer(i,mid,dt,omega,exchanging);
            if (d.diesel) {
                totals.work_J += gas.displace(c.chamber,volume,heat.unburned_J,change);
                const auto& cell = gas.cell(c.chamber);
                const T rpm = omega*30/std::numbers::pi_v<T>;
                const auto& p = *d.diesel;
                const T rack = DieselSpray<T>::rack(p,rpm,control.throttle,control.mixture,control.pump);
                const T dose = draw(DieselSpray<T>::request(p,start,finish,d.layout.cylinders[i].crankOffset_rad,
                                                           rack,cell.parcel.kg[oxygen]));
                auto next = cell.parcel;
                const auto result = c.spray.advance(p,next,volume,cell.gas.kelvin,dt,dose,fuelEnthalpy(),!exchanging);
                if (result.ignited) ++totals.autoIgnitions;
                if (result.evaporated_kg || result.burned_kg) gas.chamber(c.chamber,next,volume);
                totals.burned_kg += result.burned_kg;
                c.burned_kg += result.burned_kg;
                totals.reactedFresh_kg += result.fresh_kg;
            } else if (exchanging) {
                // Blowdown mixes the zones at conserved energy. Unreacted
                // fuel remains available to the exhaust and following cycle.
                if (c.zones) {
                    c.zones.reset();
                    c.flame->reset();
                    c.induction = c.jetMass = c.jetImpulse = 0;
                    c.sparked = c.spontaneous = false;
                }
                totals.work_J += gas.displace(c.chamber,volume,heat.unburned_J,change);
            } else fire(c,dt,omega,volume,heat,change);
            c.wall.receive(heat);
            totals.wallHeat_J -= double(heat.unburned_J)+double(heat.burned_J);
            c.peak_Pa = std::max(c.peak_Pa,pressure_Pa(i));
        }
        auto shape = history ? history->at(start,finish,omega) : DuctPhase<T>{};
        shape.combineTransfers = multirate;
        shape.fastNozzles = freeShaft;
        if (!gas.advance(dt,shape)) history->invalidate(PhaseHistory<T>::Rejection::field);
        else if (shape) replayed += seconds;
        for (const auto& [id,sign] : boundaries)
            totals.boundary.add(gas.link(id).net,T(sign));
        if (const auto& blower = d.blower) {
            totals.compressor_J += gas.link(linkId(blower->first)).shaft_J;
            if (blower->parameters.stageCount > 1)
                totals.compressor_J += gas.link(linkId(blower->second)).shaft_J;
        }
        for (auto& c : cylinders) {
            for (auto id : c.in) {
                c.jetMass += gas.link(id).forward_kg;
                c.jetImpulse += gas.link(id).forwardImpulse_Ns;
            }
            for (auto id : c.out) {
                totals.exhaustFuel_kg += gas.link(id).net.kg[d.diesel ? heptane : isoOctane];
                totals.freshExhaust_kg += gas.link(id).net.fresh_kg;
            }
        }
        if (!d.diesel) meter(dt,control);
        if (control.pump) refill(dt,omega);
    }
    void fire(Cylinder& c, T dt, T omega, T volume, Heat heat, double change) {
        auto& gas = network.gas;
        const auto& cell = gas.cell(c.chamber);
        if (!c.zones) {
            c.zones.emplace(Charge<T>(cell.parcel.kg,cell.volume,cell.gas.kelvin));
            c.residual = std::clamp(1-cell.parcel.fresh_kg/cell.parcel.mass(),T(0),T(1));
            c.jetSpeed = c.jetMass > 0 ? c.jetImpulse/c.jetMass : T(0);
        }
        auto& zones = *c.zones;
        const auto& u = zones.unburned();
        const T gap = (cell.volume+volume)/(2*area);
        T share = 0;
        if (u.kg[isoOctane] && u.kg[oxygen] && (c.sparked || c.spontaneous || u.kelvin >= 650)) {
            const T meanSpeed = d.design.stroke_m*std::abs(omega)/std::numbers::pi_v<T>;
            const auto speed = FlameSpeed<T>::estimate(u,zones.pressure_Pa(),c.residual,
                                                       meanSpeed,c.jetSpeed,gap,d.design.bore_m);
            const T rpm = std::abs(omega)*30/std::numbers::pi_v<T>;
            if (speed.extrapolated || rpm < 1000 || rpm > 3200 || d.carburettor.octaneRating < 80)
                ++totals.extrapolated;
            if (speed.laminar_m_s && !c.sparked && !c.spontaneous) {
                const T delay = delayScale*std::pow(zones.pressure_Pa()/T(101325),T(-1.7))*std::exp(T(3800)/u.kelvin);
                const T remaining = (1-c.induction)*delay;
                c.induction += dt/delay;
                if (remaining <= dt) {
                    c.spontaneous = true;
                    ++totals.autoIgnitions;
                    dt -= remaining;
                }
            }
            if (c.spontaneous) share = -std::expm1(-dt*speed.laminar_m_s/speed.eddy_m);
            else if (c.sparked) share = c.flame->advance(dt,gap,speed);
        }
        const T reacted = (1-c.residual)*share*u.mass();
        const auto result = zones.advance(volume,share*u.mass(),heat.unburned_J,heat.burned_J,change);
        totals.work_J += result.work_J;
        totals.burned_kg += result.fuel_kg;
        c.burned_kg += result.fuel_kg;
        totals.reactedFresh_kg += reacted;
        Parcel<T> next{zones.species_kg(),0,zones.energy_J(),(1-c.residual)*zones.unburned().mass()};
        gas.chamber(c.chamber,next,volume);
    }
};
}

} // namespace SimulatorSandbox
