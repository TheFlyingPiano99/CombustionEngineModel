#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <mutex>
#include <vector>

namespace SimulatorSandbox {

namespace vehicle_audio {
// The engine owner publishes signed outlet flow, never a synthesizer or
// a reference to a live solver. A cold start creates a new feed.
class Feed {
public:
    static constexpr unsigned rate=24000;
    static constexpr double period=1./rate;
    static constexpr unsigned capacity=rate/5; // absorb a burst after a stalled present
    const double cycleRevolutions;
    explicit Feed(double revolutions) : cycleRevolutions(revolutions) {}

    // Predictive shaft observations arrive at variable physics intervals.
    // Retain fractional sample time across every host exchange.
    void observe(double dt,double kg_s) {
        if(!primed) previous=kg_s;
        primed=true;
        for(;until<dt;until+=period)
            pending.push_back(float(std::lerp(previous,kg_s,until/dt)));
        until-=dt;
        previous=kg_s;
    }

    // Legacy hosts already record both outlet banks on the workshop clock.
    template<class Engine>
    void collect(Engine& engine) {
        pressure.clear();
        engine.takeRecordedPressureSamples(pressure,&pending);
        publish();
    }
    void publish() {
        if(pending.empty()) return;
        std::scoped_lock lock(mutex);
        for(float sample:pending) {
            if(size==capacity) { --size; ++dropped; }
            ring[end]=sample;
            end=(end+1)%capacity;
            ++size;
        }
        pending.clear();
    }
    // Take the oldest fresh samples. Keep about two frames in reserve
    // before initial playback so ordinary frame jitter needs no replay.
    unsigned read(std::vector<float>& flow,unsigned count,bool starting,unsigned& lost) {
        std::scoped_lock lock(mutex);
        lost=dropped;
        dropped=0;
        if(starting && size<rate/30) return 0;
        count=std::min(count,size);
        for(unsigned i=0;i<count;++i) flow.push_back(ring[(end+capacity-size+i)%capacity]);
        size-=count;
        return count;
    }
private:
    double until{},previous{};
    bool primed=false;
    std::vector<float> pending,pressure;
    std::mutex mutex;
    std::array<float,capacity> ring{};
    unsigned end{},size{},dropped{};
};
}

} // namespace SimulatorSandbox
