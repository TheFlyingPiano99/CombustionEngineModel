#include "editor/engine_document.hpp"
#include "naca_audit.hpp"
#include <iostream>

using namespace SimulatorSandbox;

// Replay recorded control deviations in a separate driver. The nominal
// fixture, its frozen solver and its thresholds remain unchanged.
namespace {
struct Setting {
    double gpm, rpm, inlet_F, outlet_F, oil_F, boost_inHg, manifold_F, spark_deg;
};
// NACA RM E7E02 table I, normal rated. No observation used for scoring
// (bhp, mixture ratio or heat rate) enters these controls.
constexpr Setting readings[] = {
    {189,2699,82,246.9,174,46.20,135,46.4},
    {151,2695,83,248.0,174,46.25,136,46.4}
};

void replay(const std::filesystem::path& dir, Setting s, bool trace) {
    auto d = engine_document::load<double>(dir/"packard-v1650-7.xml");
    const auto unknown = comparison::unverified(d);
    const double period = 120/s.rpm, pressure = s.boost_inHg*3.386389;
    const int steps = int(std::ceil(period/.00002));
    double throttle = .3, cooler = naca::kelvin(100);
    naca::prepare(d,cooler);
    d.oil->initialTemperature_K = naca::kelvin(s.oil_F);
    d.coolant->initialTemperature_K = naca::kelvin(s.outlet_F);
    for (auto& circuit : d.ignition.distributors) {
        if (circuit.datum != DistributorCircuit::Datum::degreesBTDC)
            throw std::runtime_error("Expected distributor advance in crank degrees");
        circuit.setting = s.spark_deg;
    }
    d.ignition.additionalAdvance_rad = 0;
    naca::Motor motor(d,.025,s.rpm*std::numbers::pi/30,false,cycle::FiredCycle<double>::Initial::motored);
    motor.setAtmosphere({101.325f,float(naca::kelvin(s.inlet_F)-273.15)});
    motor.conditionBench(naca::cubicMetresPerSecond(s.gpm));
    const auto& gas = motor.charge();
    const auto& t = motor.temperatures();
    naca::Cycle last;
    int stable = 0;
    for (int lap = 1; lap <= 35; ++lap) {
        const auto start = gas.angle(), mass = gas.inventory().mass(), film = gas.liquid_kg();
        const auto prior = gas.exhaust().discharged_kg;
        const double stored = t.stored_J(gas);
        const auto before = t.totals;
        motor.startWindow();
        std::optional<naca::Audit> audit;
        if (trace && lap > 32) audit.emplace(d,gas);
        naca::Cycle r;
        for (int i = 0; i < steps; ++i) {
            const auto w = motor.hold(period/steps,{throttle,d.mixture,true,true,0});
            if (audit) audit->observe(w);
            r.power += w.brake_J/(1000*period);
            r.flow += w.services.water_m3/period;
            const auto& manifold = gas.volume(d.intake).gas;
            r.p += manifold.pressure/(1000*steps);
            r.temperature += manifold.kelvin/steps;
        }
        motor.flushCooling();
        const auto post = gas.exhaust().discharged_kg;
        // The only non-exhaust external gas boundary is the inlet.
        const double air = gas.totals.boundary.mass()+(post[0]-prior[0])+(post[1]-prior[1]);
        r.fuel = gas.totals.metered_kg*3600/period;
        r.pressurePeak = gas.cylinder(0).peak_Pa/1000;
        r.coolant = (t.totals.benchWater_J-before.benchWater_J)/(1000*period);
        r.oil = (t.totals.benchOil_J-before.benchOil_J)/(1000*period);
        r.charge = (t.totals.benchCharge_J-before.benchCharge_J)/(1000*period);
        r.storage_kW = (t.stored_J(gas)-stored)/(1000*period);
        r.massChange_kg = gas.inventory().mass()-mass;
        r.filmChange_kg = gas.liquid_kg()-film;
        if (!(std::abs(gas.angle()-start-motor.period_rad()) < 1e-8 &&
              std::abs(t.residual_J(gas)) < 1e-6 && before.conditioning_J == t.totals.conditioning_J &&
              std::abs(r.flow-naca::cubicMetresPerSecond(s.gpm)) < 1e-12 &&
              t.coolant_K() == naca::kelvin(s.outlet_F) && t.oil_K() == naca::kelvin(s.oil_F) &&
              !t.totals.radiator_J && !t.totals.chargeRadiator_J && !t.totals.oilCooler_J &&
              gas.totals.burned_kg > 0 && air > 0))
            throw std::runtime_error("Invalid controlled replay window");
        const bool controlled = std::abs(r.p-pressure) <= .01*pressure &&
                                std::abs(r.temperature-naca::kelvin(s.manifold_F)) <= 1;
        stable = r.repeats(last) && std::abs(r.massChange_kg) < .01*gas.totals.metered_kg &&
                 std::abs(r.filmChange_kg) < .01*gas.totals.metered_kg ? stable+1 : 0;
        last = r;
        if (lap <= 32) {
            throttle = std::clamp(throttle+.003*(pressure-r.p),.01,1.);
            cooler = std::clamp(cooler+.55*(naca::kelvin(s.manifold_F)-r.temperature),273.15,375.);
            motor.settleBench(period,cooler);
            continue;
        }
        if (audit) {
            if (!controlled || !stable) throw std::runtime_error("Unstable audit point");
            audit->write(std::cout,s.gpm,lap,period,air,r.power);
            continue;
        }
        std::cout << s.gpm << '\t' << lap << '\t' << s.rpm << '\t' << unknown << '\t' << throttle
                  << '\t' << cooler << '\t' << r.p << '\t' << r.temperature << '\t' << r.power
                  << '\t' << r.fuel << '\t' << air*3600/period << '\t' << r.coolant << '\t' << r.oil
                  << '\t' << r.charge << '\t' << r.pressurePeak << '\t' << stable << '\t' << controlled
                  << '\t' << t.residual_J(gas) << '\t' << r.storage_kW << '\t' << r.massChange_kg
                  << '\t' << r.filmChange_kg << std::endl;
    }
}
}

int main(int argc, char** argv) try {
    const bool trace = argc == 3 && std::string_view(argv[2]) == "--audit";
    if (argc != 2 && !trace) throw std::invalid_argument("Expected drawings directory and optional --audit");
    std::cout << std::setprecision(12);
    if (trace) naca::Audit::header(std::cout);
    else std::cout
              << "gpm\tcycle\trpm\tunverified\tthrottle\tcharge_coolant_K\tmanifold_kPa\tmanifold_K"
                 "\tbrake_kW\tfuel_kg_h\tair_kg_h\twater_kW\toil_kW\tcharge_kW\tpeak_kPa\tstable\tcontrolled"
                 "\tresidual_J\tstorage_kW\tmass_change_kg\tfilm_change_kg\n";
    for (auto s : readings) replay(argv[1],s,trace);
} catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
}
