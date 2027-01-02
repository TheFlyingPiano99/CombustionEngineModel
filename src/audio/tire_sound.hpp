#pragma once
#include "audio/spatial_audio.hpp"
#include "offroad/mud.hpp"
#include <filesystem>

namespace SimulatorSandbox {

namespace tire_audio {
// A value snapshot, never references to live physics or streamed tiles.
struct Contact {
    spatial::Point position{};
    Mud::Ground ground{};
    float treadSpeed=0, travelSpeed=0, slip=0; // m/s
    float load_N=0, coating=0, sink_m=0, immersion_m=0, verticalSpeed=0;
};
using Frame=std::array<Contact,4>;
// Transient water impacts have their own voices, independent of sustained
// tire churn, engine ignition and which vehicle the player is driving.
struct Splash { spatial::Point position{}; float strength=0; };
using SplashFrame=std::array<Splash,2>; // launch and truck

enum Layer { asphalt, concrete, grass, dirt, gravel, rail, wet, mud, skid, slide, water, count };
inline constexpr std::array<const char*,count> files{
    "asphalt.wav","concrete.wav","grass.wav","dirt.wav","gravel.wav","rail.wav",
    "wet.wav","mud.wav","skid.wav","slide.wav","water.wav"
};
inline constexpr unsigned sampleRate=24000;

struct Mix {
    std::array<float,count> gain{};
    float rollingRate=1,slidingRate=1,splashRate=1;
};

inline Mix levels(const Contact& c) {
    using Ground=Mud::Ground;
    const auto unit=[](float v){return std::clamp(v,0.f,1.f);};
    const auto motion=[&](float v){return std::sqrt(unit((v-.12f)/15.f));};
    const auto& g=c.ground;
    const float spin=std::abs(c.treadSpeed),travel=std::abs(c.travelSpeed);
    const float speed=std::max(spin,travel);
    const float load=std::sqrt(std::clamp(c.load_N/7500.f,0.f,1.8f));
    // Suppress elastic creep in ordinary rolling, but keep locked brakes,
    // lateral scrub and stationary wheelspin audible.
    const float slip=unit((c.slip-.28f-.035f*speed)/(.95f+.22f*speed));
    const float sliding=load*slip*motion(c.slip*2);
    const float rolling=load*motion(spin)*(1-.68f*slip);
    const float stones=unit(g.gravel),soil=g.paved ? 0.f : 1-stones;
    const float soft=soil*unit((g.saturation-.4f)*1.5f+3*c.sink_m);
    const float sticky=std::max(soft,unit(c.coating));
    const float depth=std::max(c.immersion_m,load>0 ? soil*g.puddleDepth : 0.f);
    const float submerged=unit((depth-.45f)/.55f);
    const float spray=std::sqrt(unit(depth/.16f))*(1-.92f*submerged);
    const float dry=1-.86f*unit(depth/.13f);
    const float tread=rolling*dry*(1-.65f*sticky);
    const float film=g.paved ? unit(g.saturation) : 0.f;
    Mix m;
    const auto base=g.finish==Ground::rail ? rail : g.finish==Ground::concrete ? concrete :
                    g.paved ? asphalt : g.finish==Ground::grass ? grass : dirt;
    m.gain[base]=tread*(1-stones)*(1-.32f*film);
    m.gain[gravel]=1.25f*tread*stones;
    m.gain[wet]=.78f*film*load*motion(travel)*dry;
    m.gain[mud]=1.35f*sticky*(rolling+sliding)*dry;
    const float hard=(g.paved ? 1-stones : 0.f)*(1-.65f*sticky)*(1-.45f*film);
    m.gain[skid]=1.7f*sliding*hard*dry;
    m.gain[slide]=1.25f*sliding*(1-hard)*(1-.6f*soft)*dry;
    // A tire can churn water while floating clear of the bed.
    const float churn=.7f*travel+.3f*spin+1.6f*std::abs(c.verticalSpeed);
    m.gain[water]=1.95f*spray*motion(1.7f*churn);
    m.rollingRate=.5f+.82f*unit(spin/21);
    m.slidingRate=.73f+.58f*unit(c.slip/15);
    m.splashRate=.68f+.61f*unit(churn/15);
    return m;
}

// The WAVs are mono, pre-crossfaded loops of different lengths. Share
// the bank, not playback cursors or spatial delay lines, across wheels.
class Mixer {
    using Samples=std::vector<std::int16_t>;
    std::array<Samples,count> bank;
    struct Channel {
        spatial::Voice voice{sampleRate};
        Mix target;
        std::array<float,count> cursor{},gain{},rate{};
        bool active=false;
    };
    std::array<Channel,Frame{}.size()+SplashFrame{}.size()> channels;
public:
    Mixer(const std::filesystem::path& directory,auto decode) {
        for(int i=0;i<count;++i) {
            auto& pcm=bank[i];
            pcm=decode(directory/files[i]);
            if(pcm.size()<2) { pcm.clear(); continue; }
            for(size_t w=0;w<channels.size();++w)
                channels[w].cursor[i]=float(pcm.size())*std::fmod(.241f*w+.137f*i,1.f);
        }
    }

    void update(const spatial::Listener& listener,const Frame& frame,const SplashFrame& splashes={}) {
        for(size_t w=0;w<frame.size();++w) {
            auto& ch=channels[w];
            const auto& c=frame[w];
            ch.target=levels(c);
            if(std::ranges::none_of(ch.target.gain,[](float g){return g>0;})) continue;
            const float reach=listener.proximity(c.position,28,95);
            for(auto& gain:ch.target.gain) gain*=reach;
            if(reach>0) {
                ch.voice.place(listener,c.position);
                ch.active=true;
            }
        }
        for(size_t i=0;i<splashes.size();++i) {
            auto& ch=channels[frame.size()+i];
            const auto& hit=splashes[i];
            ch.target={};
            if(hit.strength<=0) continue;
            const float level=hit.strength*listener.proximity(hit.position,20,75);
            if(level<=0) continue;
            // Faster, finer spray for light impacts; deeper rush for a
            // large displacement. The droplet cloud supplies the envelope.
            ch.target.gain[water]=3.8f*level;
            ch.target.splashRate=1.38f-.73f*hit.strength;
            ch.voice.place(listener,hit.position);
            ch.active=true;
        }
    }

    spatial::Stereo process() {
        spatial::Stereo ears;
        for(auto& ch:channels) {
            float sum=0;
            if(ch.active) {
                ch.active=false;
                for(int i=0;i<count;++i) {
                    const auto& pcm=bank[i];
                    auto& gain=ch.gain[i];
                    const float target=ch.target.gain[i];
                    if(pcm.empty() || (gain<.0001f && target==0)) continue;
                    ch.active=true;
                    const float rate=i==skid || i==slide ? ch.target.slidingRate :
                                     i==water || i==wet ? ch.target.splashRate : ch.target.rollingRate;
                    // Ease material and speed changes between simulation frames.
                    auto& step=ch.rate[i];
                    if(gain<.0001f) step=rate;
                    step+=.002f*(rate-step);
                    gain+=(target>gain ? .004f : .0015f)*(target-gain);
                    auto& p=ch.cursor[i];
                    const size_t j=size_t(p);
                    const float sample=std::lerp(float(pcm[j]),float(pcm[j+1==pcm.size()?0:j+1]),p-j);
                    sum+=gain*sample;
                    p+=step;
                    if(p>=pcm.size()) p-=float(pcm.size());
                }
            }
            // About .035 RMS per normally loaded tire at reference speed.
            // Keep draining the HRTF delay after contact ends.
            ears+=ch.voice.process(sum*(.33f/32768.f));
        }
        return ears;
    }
};
} // namespace tire_audio

} // namespace SimulatorSandbox
