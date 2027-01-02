#include "editor/engine_document.hpp"
#include "engine/stand_budget.hpp"
#include <chrono>
#include <cmath>
#include <cstdio>
#include <numbers>
#include <stdexcept>
#include <thread>

using namespace SimulatorSandbox;

namespace {
using namespace std::chrono_literals;
struct Sample {
    double rpm{},work{},fuel{},pressure{},wall{};
};
using History=std::array<Sample,6>;

auto loadedStand(const engine_document::Document& drawing,int tick) {
    auto engine=drawing.assemble(drawing.design);
    engine.switchOffElectricalSystems();
    engine.setHostInterval(std::chrono::microseconds(tick));
    engine.setFuelPumpEnabled(true);
    engine.setThrottle(.75f);
    engine.setMixture(.8f);
    engine.setRadiatorOpening(1);
    for(std::size_t i=0;i<engine.getMagnetoCount();++i) engine.setMagnetoEnabled(i,true);
    const float omega=1200.f*std::numbers::pi_v<float>/30;
    engine.getCrankshaft()->setSpeed_rad_s(omega);
    engine.getDriveshaft()->setSpeed_rad_s(omega/drawing.ratio);
    engine.startExhaustRecording({drawing.exhaustPipes[0],drawing.exhaustPipes[1]},
                                 {drawing.tailpipes[0],drawing.tailpipes[1]},1./25000);
    return engine;
}

void protectedStand(const engine_document::Document& drawing) {
    auto engine=loadedStand(drawing,40);
    engine.enableWorkerTiming();
    // Even an explicit request to scale must leave a no-skip run fixed.
    engine.startWorkThread(.00004f,.020f,false,true);
    const auto deadline=std::chrono::steady_clock::now()+30s;
    while(engine.isWorkThreadRunning() && engine.getSimulatedTime_s()<3.5 &&
          std::chrono::steady_clock::now()<deadline)
        std::this_thread::sleep_for(10ms);
    engine.stopWorkThread();
    const auto t=engine.workerTiming();
    if(t.simulated_s<3.5 || t.skipped_s || t.scaledSteps || t.changes || t.tick_us!=40 ||
       engine.takeStandExchange().longestTick!=40us)
        throw std::runtime_error("Protected V12 step or clock changed");
}

History run(const engine_document::Document& drawing,int tick) {
    const bool adaptive=tick==0;
    auto engine=loadedStand(drawing,adaptive ? 40 : tick);
    cycle::StandBudget budget;
    History history;
    using Clock=std::chrono::steady_clock;
    for(int second=0;second<int(history.size());++second) {
        auto& sample=history[second];
        const auto start=Clock::now();
        const auto fuel=engine.getTotalFuelConsumed_kg();
        engine.setThrottle(second<3 ? .75f : second<5 ? .55f : .85f);
        for(int i=0;i<100;++i) {
            const auto dt=adaptive ? 40us*budget.stride() : std::chrono::microseconds(tick);
            for(auto left=10000us;left>0us;) {
                const auto step=std::min(dt,left);
                engine.evolveState(std::chrono::duration<float>(step).count());
                sample.work+=engine.getDriveshaftLoadPower_W()*std::chrono::duration<double>(step).count();
                left-=step;
            }
            if(adaptive) budget.observe(10ms,12ms,engine.getCranckshaftRPM());
            sample.rpm+=engine.getCranckshaftRPM()/100.;
            sample.pressure+=engine.getExhaustPressure(int(drawing.exhaustPipes[0]))/100.;
        }
        sample.fuel=engine.getTotalFuelConsumed_kg()-fuel;
        sample.wall=std::chrono::duration<double>(Clock::now()-start).count();
        if(!std::isfinite(sample.work+sample.rpm+sample.pressure+sample.fuel) ||
           sample.rpm<=0 || sample.fuel<=0 || sample.pressure<=0)
            throw std::runtime_error("Invalid loaded stand state");
    }
    return history;
}
}

int main(int argc,char** argv) try {
    if(argc!=2) throw std::invalid_argument("Provide the engine directory");
    const auto drawing=engine_document::loadStock(argv[1],1);
    protectedStand(drawing);
    std::puts("tick_us,second,wall_s,rpm,work_J,fuel_kg,pressure_kPa,rpm_error,work_error,fuel_error,pressure_error,within_limits");
    History reference{};
    bool adaptivePassed=true;
    // Tick zero exercises the governor under sustained synthetic load.
    // Fixed alternatives are exploratory and may legitimately fail.
    for(const int tick:{40,0,80,100,125,200}) {
        try {
            const auto trial=run(drawing,tick);
            if(tick==40) reference=trial;
            for(unsigned i=0;i<trial.size();++i) {
                const auto& a=trial[i];
                const auto& b=reference[i];
                const double rpm=a.rpm/b.rpm-1,work=a.work/b.work-1,
                             fuel=a.fuel/b.fuel-1,pressure=a.pressure/b.pressure-1;
                const bool valid=std::abs(rpm)<=.02 && std::abs(work)<=.05 &&
                                 std::abs(fuel)<=.05 && std::abs(pressure)<=.05;
                if(tick==0 && !valid) adaptivePassed=false;
                std::printf("%d,%u,%.6f,%.4f,%.6f,%.9f,%.5f,%.7f,%.7f,%.7f,%.7f,%d\n",
                    tick,i+1,a.wall,a.rpm,a.work,a.fuel,a.pressure,rpm,work,fuel,pressure,int(valid));
            }
            std::fflush(stdout);
        } catch(const std::exception& e) {
            if(tick==40 || tick==0) throw;
            std::fprintf(stderr,"%d us rejected: %s\n",tick,e.what());
        }
    }
    return adaptivePassed ? 0 : 1;
} catch(const std::exception& e) {
    std::fprintf(stderr,"%s\n",e.what());
    return 1;
}
