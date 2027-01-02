#pragma once
#include "engine/shaft_cycle.hpp"
#include <filesystem>
#include <iomanip>
#include <ostream>
#include <string>

namespace SimulatorSandbox {

// This header is compiled into the replay executable only. No observation
// or error budget is an input to a shaft, controller or assembly.
namespace comparison {
using Number = std::optional<double>;
struct Reading {
    std::string quantity, unit, location, condition, window;
    Number value;
};
struct Reference {
    Reading reading;
    std::string source;
    bool calibration{};
    Number uncertainty, absoluteLimit;
};
struct Result {
    std::string status;
    Number difference, percent;
};

inline Result compare(const Reading& prediction, const Reference& ref, std::size_t unsupported) {
    const auto& observed = ref.reading;
    if (!observed.value) return {"missing reference"};
    if (!prediction.value) return {"missing prediction"};
    if (!std::isfinite(*prediction.value) || !std::isfinite(*observed.value) ||
        (ref.uncertainty && !(*ref.uncertainty >= 0 && std::isfinite(*ref.uncertainty))) ||
        (ref.absoluteLimit && !(*ref.absoluteLimit >= 0 && std::isfinite(*ref.absoluteLimit))))
        throw std::invalid_argument("Invalid comparison data");
    if (observed.quantity.empty() || observed.quantity != prediction.quantity) return {"quantity mismatch"};
    if (observed.unit.empty() || observed.unit != prediction.unit) return {"unit mismatch"};
    if (observed.location.empty() || observed.location != prediction.location) return {"location mismatch"};
    if (observed.condition.empty() || observed.condition != prediction.condition) return {"condition mismatch"};
    if (!observed.window.empty() && observed.window != prediction.window) return {"window mismatch"};
    if (ref.source.find_first_not_of(" \t\r\n") == std::string::npos) return {"missing source"};
    // A fitted target with no averaging interval permits a diagnostic
    // difference only. It can never count as a validation observation.
    if (!ref.calibration && observed.window.empty()) return {"missing window"};
    const double delta = *prediction.value-*observed.value;
    Result result{"calibration only",delta};
    if (*observed.value != 0) result.percent = 100*delta/std::abs(*observed.value);
    if (!ref.calibration) {
        if (unsupported) result.status = "unqualified inputs";
        else if (!ref.absoluteLimit) result.status = "no declared limit";
        else result.status = std::abs(delta) <= *ref.absoluteLimit ? "pass" : "fail";
    }
    return result;
}

inline void checkComparison() {
    // All values here are synthetic. Report generation uses distinct
    // records supplied below, after simulating both operating points.
    const Reading p{"power","kW","crank brake","controlled point","five cycles",101};
    Reference r{p,"test fixture",false,0.2,1.};
    const auto expect = [&](const std::string& expected, std::size_t unknown = 0) {
        const auto result = compare(p,r,unknown);
        if (result.status != expected || (expected.ends_with("mismatch") && result.difference))
            throw std::runtime_error("Incorrect comparison status for "+expected);
    };
    r.reading.value = 100;
    expect("pass");
    expect("unqualified inputs",1);
    r.absoluteLimit = .99;
    expect("fail");
    r.calibration = true;
    expect("calibration only");
    r.reading.location = "propeller";
    expect("location mismatch");
    r.reading = p;
    r.reading.unit = "hp";
    expect("unit mismatch");
    r.reading = p;
    r.reading.window = "one cycle";
    expect("window mismatch");
    r.reading = p;
    r.reading.condition = "different gear";
    expect("condition mismatch");
    r.reading.value.reset();
    expect("missing reference");
    r.reading = p;
    r.calibration = false;
    r.reading.value = 0;
    if (compare(p,r,0).percent) throw std::runtime_error("Relative error at zero reference");
    r.reading.window.clear();
    expect("missing window");
    r.reading = p;
    r.absoluteLimit.reset();
    expect("no declared limit");
    r.source.clear();
    expect("missing source");
}

inline void write(std::ostream& out, std::string_view model, std::string_view file,
                  std::size_t unsupported, const Reading& p, const Reference& r) {
    const auto result = compare(p,r,unsupported);
    const auto& o = r.reading;
    const auto number = [&](Number n) {
        if (n) out << *n;
        else out << "NA";
        out << '\t';
    };
    out << model << '\t' << file << '\t' << unsupported << '\t' << p.quantity << '\t'
        << p.unit << '\t' << p.location << '\t' << p.condition << '\t' << p.window << '\t';
    number(p.value);
    out << o.unit << '\t' << o.location << '\t' << o.condition << '\t'
        << (o.window.empty() ? "unknown" : o.window) << '\t';
    number(o.value);
    number(r.uncertainty);
    number(r.absoluteLimit);
    number(result.difference);
    number(result.percent);
    out << (r.calibration ? "calibration" : "unused") << '\t' << result.status << '\t' << r.source << '\n';
}

// Perturb only the independent reference sheet carried alongside the
// physical drawing. Run two complete firing cycles with the same controls.
inline void checkRatingIsolation(const std::filesystem::path& dir) {
    using namespace engine_document;
    using Motor = cycle::ShaftCycle<double>;
    const auto original = load<double>(dir/"packard-v1650-7.xml");
    if (!original.reference) throw std::runtime_error("Missing Packard reference sheet");
    auto modified = original;
    auto plate = std::make_shared<MeasuredAssembly>(*original.reference);
    plate->ratedHP *= 0.5;
    plate->ratedRPM *= 0.9;
    plate->validate();
    modified.reference = plate;
    if (original.reference->ratedTorqueNm() == modified.reference->ratedTorqueNm())
        throw std::runtime_error("Packard reference was not perturbed");

    constexpr double rpm = 3000, dt = .00002;
    const auto simulate = [&](const auto& model) {
        return Motor(model,.025,rpm*std::numbers::pi/30,false,cycle::FiredCycle<double>::Initial::motored);
    };
    auto base = simulate(original), changed = simulate(modified);
    const auto& a = base.charge();
    const auto& b = changed.charge();
    const double start = a.angle();
    double work = 0;
    for (int step = 0; step < 4000; ++step) {
        const auto first = base.hold(dt,{.7,.85},{0,0,20});
        const auto second = changed.hold(dt,{.7,.85},{0,0,20});
        work += first.brake_J;
        if (first.brake_J != second.brake_J || a.totals.metered_kg != b.totals.metered_kg ||
            a.totals.burned_kg != b.totals.burned_kg || a.totals.wallHeat_J != b.totals.wallHeat_J ||
            a.totals.chargeHeat_J != b.totals.chargeHeat_J || a.totals.sparks != b.totals.sparks)
            throw std::runtime_error("Changing a rating affected the fired cycle");
        for (std::size_t i = 0; i < original.layout.cylinders.size(); ++i)
            if (a.pressure_Pa(i) != b.pressure_Pa(i))
                throw std::runtime_error("Changing a rating affected cylinder pressure");
    }
    const auto x = a.inventory(), y = b.inventory();
    if (x.kg != y.kg || x.energy_J != y.energy_J || !std::isfinite(work) ||
        std::abs(a.angle()-start-2*base.period_rad()) > 1e-8 ||
        !(a.totals.metered_kg > 0 && a.totals.burned_kg > 0 && a.totals.sparks))
        throw std::runtime_error("Incomplete Packard rating isolation replay");
}

struct BrakePoint {
    double rpm, torque, power, fuel, pressure, heat;
};
inline BrakePoint brake(const engine_document::BasicDocument<double>& d, double rpm) {
    const double speed = rpm*std::numbers::pi/30;
    cycle::ShaftCycle<double> motor(d,.025,speed,false,cycle::FiredCycle<double>::Initial::motored);
    const double seconds = 5*120/rpm;
    const int steps = int(std::ceil(seconds/.00002));
    const auto run = [&] {
        double work = 0;
        for (int i = 0; i < steps; ++i)
            work += motor.hold(seconds/steps,{1,1,false,true},{0,0,20}).brake_J;
        return work;
    };
    run();
    motor.flushCooling();
    motor.startWindow();
    const double start = motor.charge().angle();
    const auto& gas = motor.charge();
    const double work = run();
    motor.flushCooling();
    if (std::abs(gas.angle()-start-5*motor.period_rad()) > 1e-8 ||
        std::abs(motor.temperatures().residual_J(gas)) > 1e-6 || !(gas.totals.burned_kg > 0))
        throw std::runtime_error("Incomplete brake window");
    return {rpm,work/(speed*seconds),work/(1000*seconds),gas.totals.metered_kg*3600/seconds,
            gas.cylinder(0).peak_Pa/1000,gas.totals.wallHeat_J/(1000*seconds)};
}

inline std::size_t unverified(const auto& d) {
    const auto resolved = d.resolve(d.design);
    return std::ranges::count(resolved.fields,false,&engine_document::ResolvedInput::supported);
}
inline void report(std::ostream& out, const std::filesystem::path& dir) {
    auto diesel = engine_document::load<double>(dir/"om352.xml");
    diesel.crankAngle_rad = 3*std::numbers::pi;
    const auto missing = unverified(diesel);
    const std::array predictions{brake(diesel,1600),brake(diesel,2800)};
    out << std::setprecision(10)
        << "model\tdrawing\tunverified_inputs\tquantity\tunit\tlocation\tcondition\twindow\tprediction\t"
           "ref_unit\tref_location\tref_condition\tref_window\treference\tuncertainty\tlimit\t"
           "signed_error\terror_percent\tuse\tstatus\tsource\n";
    for (const auto& point : predictions) {
        const auto setting = "full rack "+std::to_string(int(point.rpm))+" rpm";
        const auto row = [&](std::string quantity, std::string unit, std::string location,
                             double predicted, Number target = {}) {
            Reading p{quantity,unit,location,setting,"cycles 6-10",predicted};
            Reference ref{{quantity,unit,location,setting,{},target},
                          target ? "docs/engines/om352.md | Unimog 435 ratings" : "unavailable",true};
            write(out,"predictive","om352.xml",missing,p,ref);
        };
        row("torque","N m","crank brake",point.torque,point.rpm == 1600 ? Number(363) : Number{});
        row("power","kW","crank brake",point.power,point.rpm == 2800 ? Number(96) : Number{});
        row("fuel","kg/h","injection",point.fuel);
        row("absolute peak pressure","kPa","cylinder 1",point.pressure);
        row("heat rate","kW","gas to liners",point.heat);
    }
    // Historical legacy replay from the local stand report. Never
    // present it as a new predictive run or a matched brake measurement.
    const auto packard = engine_document::load<double>(dir/"packard-v1650-7.xml");
    write(out,"legacy stand record","packard-v1650-7.xml",unverified(packard),
          {"power","kW","propeller","3000.5 rpm low gear","13-16 s after engagement",1121},
          {{"power","kW","crank brake","3000 rpm sea level takeoff",{},1111},
           "docs/engines/packard-v1650-7.md | USAAF figure 28",true});
}
}

} // namespace SimulatorSandbox
