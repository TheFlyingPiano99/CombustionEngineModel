// Repeatable single-shaft profile. The controller sees sustained demand
// so measurement overhead cannot change the workload. CFD consumes the
// published blade loads only in the integrated Vulkan benchmark.
#include <array>
#include <chrono>
#include <fstream>
#include <iomanip>
#include <iostream>
using Clock = std::chrono::steady_clock;
using namespace std::chrono_literals;

struct Meter {
    std::array<double,14> us{};
    std::array<int,14> calls{};
    Clock::time_point start{};
    int active{};
    void enter(int next) {
        const auto now = Clock::now();
        if (active) us[active] += std::chrono::duration<double,std::micro>(now-start).count();
        active=next;
        ++calls[next];
        start=now;
    }
} meter;

#include "engine/engine_scheduler.hpp"
#include "audio/engine_audio_synthesis.hpp"

using namespace SimulatorSandbox;

struct Summary {
    double time{};
    int count{};
    std::uint64_t ticks{};
    Meter sum;
};

int main(int argc,char** argv) try {
    using namespace cycle;
    using Motor=TimedShaft<float>;
    if (argc!=3 && argc!=4) throw std::invalid_argument("Expected drawings, output trace and optional --full, --fixed-live, --fixed-250 or --fixed-400");
    const std::string_view mode=argc==4 ? argv[3] : "";
    const bool full=mode=="--full";
    const bool fixed=mode=="--fixed-live" || mode=="--fixed-250" || mode=="--fixed-400";
    if (argc==4 && !full && !fixed) throw std::invalid_argument("Unknown mode");
    const auto d=engine_document::load<float>(std::filesystem::path(argv[1])/"v12.xml");
    const auto tick=mode=="--fixed-400" ? 400us : mode=="--fixed-250" ? 250us : fixed ? 200us : 20us;
    Motor motor(d,fixed ? .25f : .025f,180,true,tick,FiredCycle<float>::Initial::motored,true);
    const auto lease=motor.handoff(motor.owner(),Owner::vehicle);
    auto blades=std::make_shared<PropellerAirflowCoupling>();
    motor.connectPropeller(lease,blades,d.hubX_m);
    PropellerAirflowCoupling coupling;
    PropellerAirflowCoupling::DiscLoads loads;
    std::uint64_t version=0;
    constexpr double period=1./25000;
    motor.record(period);
    EngineAudioSynthesis::Settings settings;
    settings.enablePlayback=false;
    EngineAudioSynthesis audio(settings);
    audio.configurePropeller(d.propeller.diameter_m,d.propeller.bladeCount);
    ExhaustRadiation left(period),right(period);
    std::vector<float> first,second;
    std::array<Summary,6> sums{};
    if (!full && !fixed) motor.adaptive(lease);
    std::ofstream trace;
    trace.exceptions(std::ios::badbit | std::ios::failbit);
    trace.open(argv[2]);
    trace<<std::setprecision(16)<<"ms,rpm,fuel_kg,work_J,thrust_Ns,battery,volts,cells,tick_us,replay_us,pressure_kPa,cost_us\n";
    double work=0,thrust=0;
    for (int i=0;i<3750;i++) {
        const int stage=i/1250;
#ifdef ALTERNATE_FLIGHT_STAGES
        // Independent of the three stages used for numerical selection.
        const float speed=25+10*stage;
        const float throttle=.60f, mixture=.80f, altitude=500+1000*stage, pitch=.02f+.04f*stage;
#else
        const float speed=20+10*stage;
        const float throttle=.45f, mixture=.85f, altitude=1000.f*stage, pitch=.04f*stage;
#endif
        if (i%1250==0)
            motor.submit(lease,i*2ms,{{throttle,mixture,true,true},{0,0,speed},speed,false,
                                      Atmosphere::altitude(altitude),pitch});
        const auto replay=motor.averaged();
        meter={};
        const auto start=Clock::now();
        meter.enter(1);
        const auto x=motor.advanceTo(lease,(i+1)*2ms);
        meter.enter(1);
        if (!full && !fixed) motor.meshBudget(lease,3ms,2ms,2ms);
        meter.enter(12);
        if (blades->readLoads(loads,version)) coupling.publishLoads(loads);
        meter.enter(13);
        first.clear();
        second.clear();
        motor.takeExhaust().render([&](ExhaustPoint p) {
            first.push_back(left.pressure_kPa(p.firstBank_kg_s));
            second.push_back(right.pressure_kPa(p.flow_kg_s-p.firstBank_kg_s));
        });
        const double rpm=motor.state().speed_rad_s()*30/std::numbers::pi;
        audio.setPropellerOperatingPoint(float(rpm/d.ratio),float(x.work_J/.002));
        audio.synthesizeAudio(first,period,rpm,second);
        meter.enter(0);
        const double cost=std::chrono::duration<double,std::micro>(Clock::now()-start).count();
        if (x.elapsed!=2ms || motor.simulated()!=(i+1)*2ms || ((full || fixed) && x.steps!=2ms/tick))
            throw std::runtime_error("Incomplete profile interval");
        const auto cells=motor.state().ductCells();
        const auto reused=motor.averaged()-replay;
        const int group=cells==180 ? 1 : cells!=48 ? 2 : reused==0ns ? 3 : reused==2ms ? 4 : 5;
        work+=x.work_J;
        thrust+=x.thrust_Ns;
        for (int j : {0,group}) {
            auto& s=sums[j];
            ++s.count;
            s.time+=cost;
            s.ticks+=x.steps;
            for (int k=1;k<14;k++) {
                s.sum.us[k]+=meter.us[k];
                s.sum.calls[k]+=meter.calls[k];
            }
        }
        const auto status=motor.state().electrical()->getStatus();
        trace<<(i+1)*2<<','<<rpm<<','<<motor.state().charge().totals.metered_kg<<','<<work<<','<<thrust
             <<','<<status.batteryCharge<<','<<status.busVoltage_V<<','<<cells<<','
             <<x.longestTick.count()/1000<<','<<motor.averaged().count()/1000<<','
             <<motor.state().charge().exhaust().pressure_kPa<<','<<cost<<'\n';
    }
    const char* names[]={"all","original","intermediate","minimum","replay","mixed"};
    std::cout<<"group,intervals,us,ticks,segments,substeps,other,cylinders,limits,nozzles,ducts,posting,"
               "states,blades,shaft,services,history,air,audio\n";
    for (int j=0;j<6;j++) {
        const auto& s=sums[j];
        if (!s.count) continue;
        std::cout<<names[j]<<','<<s.count<<','<<s.time/s.count<<','<<double(s.ticks)/s.count
                 <<','<<double(s.sum.calls[2])/s.count<<','<<double(s.sum.calls[3])/s.count;
        for (int k=1;k<14;k++) std::cout<<','<<s.sum.us[k]/s.count;
        std::cout<<'\n';
    }
} catch (const std::exception& e) {
    std::cerr<<e.what()<<std::endl;
    return 1;
}
