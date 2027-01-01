#pragma once
#include "audio/engine_audio_synthesis.hpp"
#include "audio/stand_exhaust_loop.hpp"
#include "audio/vehicle_exhaust.hpp"

namespace SimulatorSandbox {

namespace vehicle_audio {
// One spatial exhaust source on the existing vehicle/ambience mixer.
// Workshop filters, propagation, compressor and stereo limiter run here,
// never on the chassis or rendering thread.
class Mixer {
    std::shared_ptr<Feed> source;
    std::unique_ptr<EngineAudioSynthesis> synth;
    ExhaustRadiation radiation{Feed::period};
    StandExhaustLoop loop{Feed::period};
    std::vector<float> flow,extra,unused;
    spatial::Stereo last{};
    bool starting=true;
    unsigned gap=0;
public:
    static constexpr unsigned frames=Feed::rate/100;
    std::array<spatial::Stereo,frames> output{};
    std::uint64_t measured{},replayed{},overwritten{},unfilled{};

    void render(const spatial::Listener& listener,const spatial::LaunchSound& vehicle,bool frameSuspended=false) {
        const bool changed=source!=vehicle.exhaust;
        if(changed) {
            source=vehicle.exhaust;
            radiation=ExhaustRadiation(Feed::period);
            loop.clear();
            starting=true;
            gap=0;
            if(source) {
                EngineAudioSynthesis::Settings settings;
                settings.sampleRate_Hz=Feed::rate;
                settings.gain_per_kPa=100.f;
                settings.enablePlayback=false;
                settings.enablePropeller=settings.enableStarter=settings.enableSupercharger=false;
                synth=std::make_unique<EngineAudioSynthesis>(settings);
            } else synth.reset();
        }
        output.fill({});
        unsigned lost=0;
        flow.clear();
        if(source) {
            const auto count=source->read(flow,frames,starting,lost);
            overwritten+=lost;
            if(lost) loop.clear();
            if(count) {
                starting=false;
                gap=0;
                measured+=count;
                for(auto& sample:flow) sample=radiation.pressure_kPa(sample);
                loop.fresh(flow,unused,vehicle.rpm,source->cycleRevolutions);
            }
            if(!starting) {
                // Fill only the missing tail. Never insert an old cycle in
                // front of a fresh block or replay a stopped engine forever.
                const auto missing=frames-count;
                extra.clear();
                const unsigned limit=vehicle.unattended ? 2*Feed::rate : Feed::rate/4;
                const unsigned available=limit-std::min(limit,gap);
                const unsigned take=std::min(missing,available);
                if(take && vehicle.allowBridge && vehicle.rpm>=1 &&
                   loop.bridge(extra,unused,take,vehicle.unattended,available)) {
                    flow.insert(flow.end(),extra.begin(),extra.end());
                    replayed+=take;
                    unfilled+=missing-take;
                } else unfilled+=missing;
                // A renderer rebuild stops control updates as well as gas
                // samples. Resume the normal cutoff when frames return.
                if(!frameSuspended) gap=std::min(gap+missing,2*Feed::rate);
                flow.resize(frames,0.f);
                spatial::Positions positions;
                positions.fill(vehicle.position);
                synth->placeSources(listener,positions);
                const auto& pcm=synth->synthesizeStereoSamples(flow,Feed::period);
                for(unsigned i=0;i<frames && 2*i+1<pcm.size();++i)
                    output[i]={pcm[2*i],pcm[2*i+1]};
            }
        }
        if(changed || lost) {
            constexpr unsigned fade=Feed::rate/200;
            for(unsigned i=0;i<fade;++i) {
                const float f=float(i)/fade;
                output[i]={std::lerp(last.left,output[i].left,f),std::lerp(last.right,output[i].right,f)};
            }
        }
        last=output.back();
    }
};
}

} // namespace SimulatorSandbox
