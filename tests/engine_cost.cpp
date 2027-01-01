#include <chrono>
#include <array>
#include <iostream>
#include <iomanip>
#include <fstream>
#include <filesystem>
#include <stdexcept>
#include <string_view>
using Clock = std::chrono::steady_clock;
using namespace std::chrono_literals;
#ifdef PROFILE_ENGINE_PHASES
// Used by the optional phase probes in a temporary instrumented build.
struct Meter {
    std::array<double,8> ns{};
    Clock::time_point start{};
    int active{};
    void enter(int next) {
        const auto now = Clock::now();
        ns[active] += std::chrono::duration<double,std::nano>(now-start).count();
        active = next;
        start = now;
    }
} meter;
#endif
#include "editor/engine_document.hpp"
#include "engine/timed_shaft.hpp"

using namespace SimulatorSandbox;

// One full-detail engine on one thread. Repeat the first engine's
// prescribed flight disturbances. Never include assembly in tick time.
int main(int argc, char** argv) try {
    const bool hold = argc == 4 && std::string_view(argv[3]) == "--hold";
    if (argc != 3 && !hold) throw std::invalid_argument("Expected drawings directory, output trace and optional --hold");
#ifdef ENGINE_COST_FLOAT
    using T = float;
#else
    using T = double;
#endif
    const auto d = engine_document::load<T>(std::filesystem::path(argv[1])/"v12.xml");
    std::ofstream trace;
    trace.exceptions(std::ios::badbit | std::ios::failbit);
    trace.open(argv[2]);
    trace << std::setprecision(17) << "frame,rpm,pressure_Pa,fuel_kg,burned_kg,wall_J,propeller_Nms,work_J\n";
    std::cout << "trial,ms,us_per_tick";
#ifdef PROFILE_ENGINE_PHASES
    std::cout << ",other_ms,cylinders_ms,limits_ms,nozzles_ms,ducts_ms,posting_ms,states_ms";
#endif
    std::cout << '\n';
    // The longer trace checks drift. Exclude it from the timed trials.
    for (int trial = 0; trial <= (hold ? 0 : 5); ++trial) {
        cycle::TimedShaft<T> motor(d,T(.025),180,true,20us,cycle::FiredCycle<T>::Initial::motored,true);
        const auto owner = motor.handoff(motor.owner(),cycle::Owner::vehicle);
        double ms = 0;
#ifdef PROFILE_ENGINE_PHASES
        meter = {};
#endif
        for (int frame = 0; frame < (hold ? 500 : 36); ++frame) {
            const int stage = std::min(frame/12,2);
            const double flow = 20+10*stage;
            const auto time = 2ms*frame;
            motor.submit(owner,time,{{T(.45),T(.85),true,true},{0,0,flow},T(flow),false,
                         Atmosphere::altitude(1000.f*stage),T(.04*stage)});
            const auto start = Clock::now();
#ifdef PROFILE_ENGINE_PHASES
            meter.enter(1);
#endif
            const auto w = motor.advanceTo(owner,time+2ms);
#ifdef PROFILE_ENGINE_PHASES
            meter.enter(0);
#endif
            ms += std::chrono::duration<double,std::milli>(Clock::now()-start).count();
            if (motor.averaged() != 0ns || w.steps != 100 || motor.simulated() != time+2ms)
                throw std::runtime_error("Incomplete full-detail interval");
            if (!trial) {
                const auto& s = motor.state();
                const auto& g = s.charge();
                trace << frame << ',' << s.speed_rad_s()*30/std::numbers::pi << ',' << g.pressure_Pa(0)
                      << ',' << g.totals.metered_kg << ',' << g.totals.burned_kg << ',' << g.totals.wallHeat_J
                      << ',' << w.propeller_Nms << ',' << w.work_J << '\n';
            }
        }
        if (!trial) continue;
        std::cout << trial << ',' << ms << ',' << ms/3.6;
#ifdef PROFILE_ENGINE_PHASES
        for (int i=1; i<=7; ++i) std::cout << ',' << meter.ns[i]*1e-6;
#endif
        std::cout << std::endl;
    }
} catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
}
