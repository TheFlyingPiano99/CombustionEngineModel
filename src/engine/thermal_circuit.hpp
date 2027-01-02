#pragma once
#include "engine/fired_cycle.hpp"
#include "engine/accessory_drive.hpp"
#include "common/atmosphere.hpp"
#include <utility>

namespace SimulatorSandbox {

namespace cycle {
struct CoolingSetup {
    double interval_s = .002;
    double oilFill = 1, coolantFill = 1, chargeFill = 1;
};

// Energies relative to assembly are accumulated in double even when
// the fast gas state is in float. No subtraction of hot tank totals.
template<class T>
class ThermalCircuit {
    using Drawing = engine_document::BasicDocument<T>;
    using Water = CoolantSystemParameters<T>;
    using Gas = FiredCycle<T>;
    struct Node {
        double initial{}, capacity{}, energy{};
        double kelvin() const { return capacity ? initial+energy/capacity : initial; }
    };
    struct Delivery {
        std::size_t id;
        Node wall;
    };
    const Drawing& d;
    CoolingSetup setup;
    std::optional<Atmosphere> airBoundary;
    double ambient(double original) const { return airBoundary ? airBoundary->kelvin() : original; }
    Node oil, water, cooler;
    struct Premix {
        Node journal, metal;
        std::size_t crankcase;
        double journal_W_K, air_W_K, gasRate, oilPerFuel, oilCp;
    };
    std::optional<Premix> premix;
    std::vector<Delivery> delivery;
    struct Bench {
        double flow_m3_s{};
        std::vector<double> energies;
    };
    std::optional<Bench> bench;
    struct Pending {
        double elapsed{}, airflow{}, oil_J{}, water_J{}, cooler_J{}, water_m3{}, cooler_m3{}, gallery_m3{};
        double journal_J{}, premix_kg{};
    } pending;

    // At a regulated block outlet, bulk coolant is approximately the
    // midpoint of inlet and outlet. Solve Q = sum(G*(Tw-To+Q/(2*C))) + P
    // for the load across this interval, using each wall's exact exchange.
    double jacketMean(const Gas& gas, double dt) const {
        const auto& p = *d.coolant;
        const double capacity = pending.water_m3*p.coolantDensity_kg_m3*p.coolantSpecificHeat_J_kgK;
        double conductance = 0, heat = pending.water_J;
        for (const auto& c : gas.cylinders) {
            const double g = exchange(1,c.wall.capacity_J_K(),dt*d.volumes[c.chamber].conductance_W_K);
            conductance += g;
            heat += g*(c.wall.temperature_K()-water.initial);
        }
        if (!(2*capacity > conductance)) throw std::runtime_error("Insufficient bench coolant flow");
        return water.initial-heat/(2*capacity-conductance);
    }

    static Node jacket(const Water& p, double fill) {
        return {p.initialTemperature_K,p.blockHeatCapacity_J_K+fill*p.coolantMass_kg*p.coolantSpecificHeat_J_kgK};
    }
    // Exact two-capacity exchange with frozen conductance. Inverse
    // receiving capacity is zero for an external ambient reservoir.
    static double exchange(double delta, double capacity, double conductanceTime, double inverseSink = 0) {
        if (!capacity || !conductanceTime) return 0;
        const double inv = 1/capacity+inverseSink;
        return delta*(-std::expm1(-conductanceTime*inv))/inv;
    }
    static double wet(const Water& p, const Node& n, double fill) {
        const double t = std::clamp((n.kelvin()-p.boilingTemperature_K)/10.,0.,1.);
        return fill*std::lerp(1.,double(p.boilingJacketConductance),t*t*(3-2*t));
    }
    void radiator(const Water& p, Node& n, double volume, double& rejected) {
        const double dt = pending.elapsed;
        const double speed = std::max(double(p.minimumAirSpeed_m_s),pending.airflow/dt);
        const double density = airBoundary ? airBoundary->density() : p.airDensity_kg_m3;
        const double air = density*p.radiatorFaceArea_m2*speed*p.airSpecificHeat_J_kgK;
        const double liquid = volume*p.coolantDensity_kg_m3*p.coolantSpecificHeat_J_kgK/dt;
        const double low = std::min(air,liquid);
        if (low > 0) {
            const double ratio = low/std::max(air,liquid);
            const double ntu = p.radiatorConductance_W_K*std::pow(speed/p.referenceAirSpeed_m_s,.8)/low;
            const double effectiveness = -std::expm1(std::pow(ntu,.22)/ratio*std::expm1(-ratio*std::pow(ntu,.78)));
            const double heat = exchange(n.kelvin()-ambient(p.ambientTemperature_K),n.capacity,dt*low*effectiveness);
            n.energy -= heat;
            rejected += heat;
        }
        const double surface = exchange(n.kelvin()-ambient(p.ambientTemperature_K),n.capacity,dt*p.surfaceConductance_W_K);
        n.energy -= surface;
        totals.air_J += surface;
    }
    // At fixed volume the exchanged heat is the change in stored U.
    // Debit exactly the representable change, including in float runs.
    void caseContact(Gas& gas, Node& source, double conductanceTime) {
        if (!(conductanceTime > 0)) return;
        auto& net = gas.network.gas;
        const auto id = premix->crankcase;
        const auto& cell = net.cell(id);
        const Mixture<T> mix(cell.parcel.kg);
        const T t = cell.gas.kelvin, metal = T(source.kelvin());
        const double capacity = cell.parcel.mass()*(std::abs(t-metal) < 1 ? mix.cv(t) :
                                                       (mix.u(t)-mix.u(metal))/(t-metal));
        auto next = cell.parcel;
        next.energy_J = T(double(next.energy_J)-exchange(t-metal,capacity,conductanceTime,1/source.capacity));
        const double given = double(cell.parcel.energy_J)-next.energy_J;
        net.chamber(id,next,cell.volume);
        source.energy += given;
        gas.totals.chargeHeat_J += given;
        totals.charge_J += given;
        totals.received_J += given;
    }

    void coolPremix(Gas& gas, double dt) {
        auto& p = *premix;
        p.journal.energy += pending.journal_J;
        const double toCase = exchange(p.journal.kelvin()-p.metal.kelvin(),p.journal.capacity,
                                       dt*p.journal_W_K,1/p.metal.capacity);
        p.journal.energy -= toCase;
        p.metal.energy += toCase;
        totals.journalToCase_J += toCase;
        // The carried oil is a sensible heat path within the incoming
        // charge. It supplies neither an extra fuel dose nor a second tank.
        caseContact(gas,p.journal,pending.premix_kg*p.oilCp);
        const auto& cell = gas.network.gas.cell(p.crankcase);
        const double gasCapacity = cell.parcel.mass()*Mixture<T>(cell.parcel.kg).cv(cell.gas.kelvin);
        caseContact(gas,p.metal,dt*p.gasRate*gasCapacity);
        const double toAir = exchange(p.metal.kelvin()-ambient(d.volumes[p.crankcase].ambient_K),
                                      p.metal.capacity,dt*p.air_W_K);
        p.metal.energy -= toAir;
        totals.air_J += toAir;
    }
    void coolCharge(Gas& gas, double dt) {
        auto& net = gas.network.gas;
        for (auto& [id,wall] : delivery) {
            const auto& cell = net.cell(id);
            const Mixture<T> mix(cell.parcel.kg);
            const T t = cell.gas.kelvin, metal = T(wall.kelvin());
            const double capacity = cell.parcel.mass()*(std::abs(t-metal) < 1 ? mix.cv(t) :
                                                       (mix.u(t)-mix.u(metal))/(t-metal));
            const double heat = exchange(t-metal,capacity,dt*capacity*d.volumes[id].gasWallRate_per_s,1/wall.capacity);
            auto next = cell.parcel;
            next.energy_J -= T(heat);
            const double given = double(cell.parcel.energy_J)-next.energy_J;
            net.chamber(id,next,cell.volume);
            wall.energy += given;
            gas.totals.chargeHeat_J += given;
            totals.charge_J += given;
            totals.received_J += given;
        }
    }
public:
    struct Ledger {
        double received_J{}, radiator_J{}, chargeRadiator_J{}, air_J{}, charge_J{}, oilCooler_J{};
        double journal_J{}, journalToCase_J{}, premix_kg{};
        double benchOil_J{}, benchWater_J{}, benchCharge_J{}, conditioning_J{};
        double rejected_J() const {
            return radiator_J+chargeRadiator_J+air_J+benchOil_J+benchWater_J+benchCharge_J;
        }
        unsigned updates{};
    } totals;
    ThermalCircuit(const Drawing& drawing, CoolingSetup config) : d(drawing), setup(config) {
        if (!(setup.interval_s > 0 && std::isfinite(setup.interval_s)))
            throw std::invalid_argument("Invalid thermal interval");
        for (double fraction : {setup.oilFill,setup.coolantFill,setup.chargeFill})
            if (!(fraction >= 0 && fraction <= 1)) throw std::invalid_argument("Invalid initial fluid level");
        if (d.oil) oil = {d.oil->initialTemperature_K,setup.oilFill*d.oil->oilMass_kg*d.oil->oil.specificHeat_J_kgK};
        if (!d.oil && d.scavenging) {
            using Q = engine_document::Quantity;
            const auto resolved = d.resolve(d.design);
            const auto value = [&](Q id) { return resolved.value({id}); };
            const auto id = d.scavenging->crankcase;
            premix = Premix{{value(Q::journalStart),value(Q::journalCapacity)},
                            {d.volumes.at(id).wall_K,value(Q::caseCapacity)},id,
                            value(Q::journalConductance),value(Q::caseConductance),value(Q::caseGasRate),
                            value(Q::oilDensity)/(value(Q::premixRatio)*d.carburettor.fuelDensity_kg_m3),
                            value(Q::oilSpecificHeat)};
        }
        if (d.coolant) water = jacket(*d.coolant,setup.coolantFill);
        if (d.blower && d.blower->chargeCooling) {
            cooler = jacket(*d.blower->chargeCooling,setup.chargeFill);
            for (unsigned j = 0; j < d.blower->parameters.stageCount; ++j) {
                const auto id = d.passages[j ? d.blower->second : d.blower->first].to;
                const auto& v = d.volumes[id];
                if (!(v.capacity_J_K > 0 && v.conductance_W_K > 0 && v.gasWallRate_per_s >= 0))
                    throw std::invalid_argument("Invalid charge cooler jacket");
                delivery.push_back({id,{v.wall_K,v.capacity_J_K}});
            }
        }
    }
    void setAtmosphere(Atmosphere air) { airBoundary = air; }
    double benchFlow_m3_s() const { return bench ? bench->flow_m3_s : 0; }
    void conditionBench(const Gas& gas, double flow_m3_s) {
        if (bench || totals.updates || !oil.capacity || !water.capacity || delivery.empty() ||
            !(flow_m3_s > 0 && std::isfinite(flow_m3_s)) || setup.coolantFill != 1 ||
            setup.oilFill != 1 || setup.chargeFill != 1 || water.initial >= d.coolant->boilingTemperature_K)
            throw std::invalid_argument("Expected a fresh, filled liquid-cooled bench assembly");
        double conductance = 0;
        for (const auto& c : gas.cylinders) {
            const double g = d.volumes[c.chamber].conductance_W_K;
            if (!(g > 0)) throw std::invalid_argument("Missing bench jacket conductance");
            conductance += g;
        }
        if (!(2*flow_m3_s*d.coolant->coolantDensity_kg_m3*d.coolant->coolantSpecificHeat_J_kgK > conductance))
            throw std::invalid_argument("Insufficient flow for the regulated jacket model");
        bench.emplace();
        bench->flow_m3_s = flow_m3_s;
        for (const auto& c : gas.cylinders) bench->energies.push_back(c.wall.energy_J());
        for (const auto& cell : delivery) bench->energies.push_back(cell.wall.energy);
    }
    // Offline steady-state iteration between settling laps only. Record
    // the external preconditioning energy separately from measured heat.
    void settleBench(Gas& gas, double seconds, double chargeCoolant_K) {
        if (!bench || !(seconds > 0 && std::isfinite(seconds) && chargeCoolant_K >= 273.15 &&
                         chargeCoolant_K < d.blower->chargeCooling->boilingTemperature_K))
            throw std::invalid_argument("Invalid bench preconditioning");
        std::size_t i = 0;
        const auto correction = [&](double energy, double capacity, double conductance) {
            const double watts = (energy-bench->energies[i])/seconds;
            const double heat = capacity*std::clamp(.5*watts/conductance,-30.,30.);
            bench->energies[i++] = energy+heat;
            totals.conditioning_J += heat;
            return heat;
        };
        for (auto& c : gas.cylinders)
            c.wall.deposit(correction(c.wall.energy_J(),c.wall.capacity_J_K(),d.volumes[c.chamber].conductance_W_K));
        for (auto& [id,wall] : delivery)
            wall.energy += correction(wall.energy,wall.capacity,d.volumes[id].conductance_W_K);
        cooler.initial = chargeCoolant_K;
    }
    double oil_K() const { return oil.kelvin(); }
    bool hasPremix() const { return premix.has_value(); }
    double journal_K() const { return premix ? premix->journal.kelvin() : oil_K(); }
    double case_K() const { return premix ? premix->metal.kelvin() : 0; }
    double coolant_K() const { return water.kelvin(); }
    double chargeCoolant_K() const { return cooler.kelvin(); }
    double waterPickup() const { return std::min(1.,setup.coolantFill/.30); }
    double coolerPickup() const { return std::min(1.,setup.chargeFill/.30); }
    double stored_J(const Gas& gas) const {
        double result = gas.wallEnergy_J()+oil.energy+water.energy+cooler.energy+
                        pending.oil_J+pending.water_J+pending.cooler_J;
        for (const auto& cell : delivery) result += cell.wall.energy;
        if (premix) result += premix->journal.energy+premix->metal.energy+pending.journal_J;
        return result;
    }
    double residual_J(const Gas& gas) const {
        return totals.received_J+totals.conditioning_J-totals.rejected_J()-stored_J(gas);
    }

    void advance(Gas& gas, double dt, double airSpeed, double galleryVolume,
                 double fromGas, double liner, double toOil, const Services& s,
                 double toJournal = 0, double metered_kg = 0) {
        coolCharge(gas,dt);
        if (premix) {
            pending.journal_J += toJournal;
            pending.premix_kg += metered_kg*premix->oilPerFuel;
            totals.journal_J += toJournal;
            totals.received_J += toJournal;
            totals.premix_kg += metered_kg*premix->oilPerFuel;
        }
        pending.elapsed += dt;
        pending.airflow += dt*std::abs(airSpeed);
        pending.oil_J += toOil+s.oilPump_J;
        pending.water_J += s.waterPump_J;
        pending.cooler_J += s.coolerPump_J;
        pending.gallery_m3 += galleryVolume;
        pending.water_m3 += s.water_m3;
        pending.cooler_m3 += s.cooler_m3;
        totals.received_J += fromGas+liner+toOil+s.oilPump_J+s.waterPump_J+s.coolerPump_J;
        if (pending.elapsed >= setup.interval_s*(1-1e-12)) flush(gas);
    }

    void flush(Gas& gas) {
        const double dt = pending.elapsed;
        if (!dt) return;
        ++totals.updates;
        if (premix) coolPremix(gas,dt);
        const double jacket_K = bench ? jacketMean(gas,dt) : 0;
        oil.energy += pending.oil_J;
        water.energy += pending.water_J;
        cooler.energy += pending.cooler_J;
        const double oilFlowCapacity = oil.capacity ?
            pending.gallery_m3*d.oil->oil.density_kg_m3*d.oil->oil.specificHeat_J_kgK : 0;
        for (auto& c : gas.cylinders) {
            const auto& v = d.volumes[c.chamber];
            auto& wall = c.wall;
            const double capacity = wall.capacity_J_K();
            const double out = bench ?
                exchange(wall.temperature_K()-jacket_K,capacity,dt*v.conductance_W_K) : d.coolant ?
                exchange(wall.temperature_K()-water.kelvin(),capacity,
                         dt*v.conductance_W_K*wet(*d.coolant,water,setup.coolantFill),1/water.capacity) :
                exchange(wall.temperature_K()-ambient(v.ambient_K),capacity,dt*v.conductance_W_K);
            if (d.coolant) water.energy += out;
            else totals.air_J += out;
            wall.deposit(-out);
            double jet = 0;
            if (oilFlowCapacity > 0) {
                const auto& q = d.oil->piston;
                jet = exchange(wall.temperature_K()-(bench ? oil.initial : oil.kelvin()),capacity,
                               oilFlowCapacity*q.oilShare*q.jetCoolingEffectiveness,bench ? 0 : 1/oil.capacity);
                oil.energy += jet;
                wall.deposit(-jet);
            }
            c.rejected_J += out+jet;
            gas.totals.rejected_J += out+jet;
        }
        if (bench) {
            // The stand returns oil and jacket liquid through distinct
            // external heat exchangers. No aircraft oil-to-water cooler.
            const auto& p = *d.oil;
            const double air = dt*p.crankcaseConductance_W_K*(oil.initial-ambient(p.ambientTemperature_K));
            totals.air_J += air;
            totals.benchOil_J += std::exchange(oil.energy,0.)-air;
            totals.benchWater_J += std::exchange(water.energy,0.);
        } else if (oil.capacity) {
            const auto& p = *d.oil;
            const double conductanceTime = std::min(dt*p.coolerConductance_W_K,oilFlowCapacity);
            const double heat = d.coolant ?
                exchange(oil.kelvin()-water.kelvin(),oil.capacity,conductanceTime*setup.coolantFill,1/water.capacity) :
                exchange(oil.kelvin()-p.coolerTemperature_K,oil.capacity,conductanceTime);
            totals.oilCooler_J += heat;
            if (d.coolant) water.energy += heat;
            else totals.air_J += heat;
            const double air = exchange(oil.kelvin()-ambient(p.ambientTemperature_K),oil.capacity,
                                        dt*p.crankcaseConductance_W_K);
            totals.air_J += air;
            oil.energy -= heat+air;
        }
        if (d.coolant && !bench) radiator(*d.coolant,water,pending.water_m3,totals.radiator_J);
        if (!delivery.empty()) {
            const auto& p = *d.blower->chargeCooling;
            for (auto& [id,wall] : delivery) {
                const double heat = exchange(wall.kelvin()-(bench ? cooler.initial : cooler.kelvin()),wall.capacity,
                    dt*d.volumes[id].conductance_W_K*wet(p,cooler,setup.chargeFill),bench ? 0 : 1/cooler.capacity);
                wall.energy -= heat;
                cooler.energy += heat;
            }
            if (bench) totals.benchCharge_J += std::exchange(cooler.energy,0.);
            else radiator(p,cooler,pending.cooler_m3,totals.chargeRadiator_J);
        }
        pending = {};
    }
};
}

} // namespace SimulatorSandbox
