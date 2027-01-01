#include "audio/playback_seam.hpp"
#include "audio/stand_exhaust_loop.hpp"
#include "car/presentation_worker.hpp"
#include "common/frame_monitor.hpp"
#include "engine/stand_budget.hpp"
#include <atomic>
#include <cstdio>
#include <stdexcept>

using namespace SimulatorSandbox;

namespace {
void check(bool value,const char* message) {
    if(!value) throw std::runtime_error(message);
}
void sound() {
    PlaybackSeam seam(48000);
    std::array<std::int16_t,960> block;
    block.fill(12000);
    seam.apply(block.data(),480);
    check(block[0]==0 && block.back()==12000,"Missing initial ramp");
    block.fill(-12000);
    const auto peak=[](const auto& data) {
        int maximum=0,previous=12000;
        for(std::size_t i=0;i<data.size();i+=2) {
            maximum=std::max(maximum,std::abs(int(data[i])-previous));
            previous=data[i];
        }
        return maximum;
    };
    check(peak(block)==24000,"Injected step went undetected");
    seam.restart();
    seam.apply(block.data(),19);
    seam.apply(block.data()+38,461);
    check(peak(block)<160 && block.back()==-12000,"Boundary correction discontinuity");
    StandExhaustLoop loop(.001);
    std::vector<float> a(100,1),b(100,-1);
    loop.fresh(a,b,2400);
    check(!loop.bridge(a,b,50),"Replay replaced fresh pressure");
    a.clear(); b.clear();
    check(loop.bridge(a,b,50) && a.size()==50 && b.size()==50 && a.back()==-b.back(),
          "Bridge lost bank alignment");
    loop.clear();
    a.clear(); b.clear();
    check(!loop.bridge(a,b,5),"Stale bridge after a reset");
}
void backgroundSound() {
    constexpr unsigned rate=24000, length=2*rate;
    StandExhaustLoop loop(1./rate);
    // Fill past the ring boundary. Opposite endpoints would cause a
    // nearly full-scale jump if the recording simply restarted.
    std::vector<float> a(500,.25f),b(500,-.25f);
    loop.fresh(a,b,2400);
    a.clear(); b.clear();
    for(unsigned block=0;block<201;++block) {
        for(unsigned i=0;i<240;++i) {
            const float v=std::clamp(2.f*(int(block*240+i)-240)/(length-1)-1.f,-1.f,1.f);
            a.push_back(v);
            b.push_back(-v);
        }
        loop.fresh(a,b,2400);
        a.clear(); b.clear();
    }
    float previous=1,largest=0;
    // Use blocks which straddle both ends of the overlap.
    for(unsigned start=0;start<2*length+500;start+=137) {
        check(loop.bridge(a,b,137,true) && a.size()==137 && b.size()==137,"Short background block");
        for(unsigned i=0;i<a.size();++i) {
            const unsigned pos=(start+i)%length;
            check(std::abs(a[i])<=1 && a[i]==-b[i],"Replay overshoot or misaligned exhaust banks");
            if(start+i>100) largest=std::max(largest,std::abs(a[i]-previous));
            if(pos==500) check(a[i]<-.95f,"Missing beginning of long recording");
            if(pos==length/2) check(std::abs(a[i])<.001f,"One cycle replaced the longer take");
            if(pos==length-300) check(a[i]>.98f,"Missing end of long recording");
            previous=a[i];
        }
        a.clear(); b.clear();
    }
    check(largest<.014f,"Click at the end of the recording");
    a.assign(960,.75f); b.assign(960,-.75f);
    loop.fresh(a,b,3000);
    check(a.front()==previous && a.back()==.75f,"Bad return from replay to fresh exhaust");
    a.clear(); b.clear();
    check(loop.bridge(a,b,2000,true,1200) && a.size()==1200 && a[500]==.75f &&
          a.back()==0 && b.back()==0,"Old RPM leaked through or finite replay ended abruptly");
    a.assign(100,-1); b.assign(100,1);
    loop.fresh(a,b,3000);
    check(a.front()==0 && a.back()==-1,"Restart after fallback timeout clicked");
}
void standTiming() {
    using namespace std::chrono_literals;
    cycle::StandBudget budget;
    for(int i=0;i<50;++i) budget.observe(20ms,25ms,300);
    check(budget.stride()==1,"Changed the cranking grid");
    for(int i=0;i<30;++i) budget.observe(20ms,25ms,1300+40*i);
    check(budget.stride()==1,"Changed the grid during acceleration");
    for(int i=0;i<7;++i) budget.observe(20ms,25ms,2850);
    check(budget.stride()==3,"Sustained cost did not reduce stand work");
    for(int i=0;i<24;++i) budget.observe(20ms,3ms,2850);
    check(budget.stride()==3,"Brief headroom caused oscillation");
    budget.observe(20ms,3ms,2850);
    check(budget.stride()==2,"Did not restore one level after half a second");
    for(int i=0;i<25;++i) budget.observe(20ms,3ms,2850);
    check(budget.stride()==1,"Did not restore the reference grid");
    for(int i=0;i<10;++i) budget.observe(20ms,25ms,2850);
    budget.observe(20ms,25ms,3100);
    check(budget.stride()==1,"Overspeed did not restore the reference grid");
}
void presentation() {
    using namespace std::chrono_literals;
    truck_view::PresentationWorker worker;
    std::atomic<int> steps=0,edges=0;
    worker.begin(.01f,[&](float dt,bool first) {
        steps+=int(std::lround(1000*dt));
        if(first) ++edges;
    });
    std::this_thread::sleep_for(100ms);
    const int during=steps;
    const float extra=worker.finish();
    check(during>10 && steps==10+int(std::lround(1000*extra)) && edges==1,
          "Stall froze physics or duplicated an input");
    worker.begin(.01f,[](float,bool){throw std::runtime_error("injected");});
    bool caught=false;
    try {worker.finish();} catch(const std::runtime_error&) {caught=true;}
    check(caught,"Worker swallowed a simulation error");
    worker.begin(.01f,[&](float,bool first){if(first) ++edges;});
    worker.finish();
    check(edges==2,"Worker could not resume after an error");
    performance::AdaptiveRange range;
    auto now=std::chrono::steady_clock::now();
    for(int i=0;i<101;++i) range.presented(60,now+=20ms);
    const auto reduced=range.quality();
    check(reduced<1 && reduced>=.95f,"Bad initial response to a frame deficit");
    for(int i=0;i<600;++i) range.presented(60,now+=10ms);
    check(range.quality()>reduced,"No recovery after sustained headroom");
}
}
int main() {
    sound();
    backgroundSound();
    standTiming();
    presentation();
    std::puts("Playback seams, stereo reserves, worker stall, recovery and frame pacing passed");
}
