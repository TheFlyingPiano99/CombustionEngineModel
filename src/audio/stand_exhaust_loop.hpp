#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <vector>

namespace SimulatorSandbox {

// The recorder and solver see only real samples. Mixer history is read
// exclusively when fresh pressure runs out. Both banks use one cursor.
class StandExhaustLoop {
    struct Bank {
        float last{},from{};
        unsigned left{};
        float join(float value,bool boundary,unsigned fade) {
            if(boundary) { from=last; left=fade; }
            if(left) {
                const float t=float(left--)/fade;
                // A decaying additive correction can exceed both peaks.
                value=std::lerp(value,from,t*t*(3-2*t));
            }
            return last=value;
        }
    };
    Bank first,second;
    double dt;
    std::size_t overlap;
    unsigned fade;
    std::vector<std::array<float,2>> history;
    std::size_t end{},size{},stable{},cursor{},period{},loopLength{},blend{};
    double referenceRPM{};
    bool bridging=false,stereo=false;
public:
    explicit StandExhaustLoop(double seconds)
        : dt(seconds),overlap(std::size_t(std::ceil(.010/dt))),fade(std::max(1u,unsigned(.003/dt))),
          history(std::size_t(std::ceil(2./dt))+overlap) {}

    void clear() {
        end=size=stable=0;
        referenceRPM=0;
        first.left=second.left=0;
        cursor=period=0;
        bridging=false;
    }

    // Only the transition back from a gap touches fresh audio. Cache the
    // unmodified measurements before applying the short boundary ramp.
    void fresh(std::vector<float>& main,std::vector<float>& other,double rpm,double revolutions=2) {
        if(main.empty() || !(rpm>=1 && rpm<=12000) || (!other.empty() && other.size()!=main.size())) {
            clear();
            return;
        }
        const bool twoBanks=!other.empty();
        if(size && stereo!=twoBanks) clear();
        stereo=twoBanks;
        // Keep only consecutive running samples near the same speed for
        // longer loops. Do not replay cranking or an earlier gear at idle.
        if(rpm<400 || std::abs(rpm-referenceRPM)>.06*referenceRPM) {
            stable=0;
            referenceRPM=rpm<400 ? 0 : rpm;
        }
        const auto count=std::min(history.size(),main.size());
        for(std::size_t i=main.size()-count;i<main.size();++i) {
            history[end]={main[i],stereo ? other[i] : 0.f};
            if(++end==history.size()) end=0;
        }
        size=std::min(history.size(),size+count);
        if(rpm>=400) stable=std::min(size,stable+count);
        period=std::size_t(std::round(60*revolutions/(rpm*dt)));
        const auto finish=[&](Bank& bank,std::vector<float>& samples) {
            for(std::size_t i=0;i<samples.size() && (bank.left || (!i && bridging));++i)
                samples[i]=bank.join(samples[i],!i && bridging,fade);
            bank.last=samples.back();
        };
        finish(first,main);
        if(stereo) finish(second,other);
        // A starter can take seconds per cycle. Use a short measured
        // fragment until there is a whole cycle, never an invented firing.
        if(rpm<400 || size<period)
            period=std::min(size,std::size_t(std::ceil(.020/dt)));
        cursor=0;
        bridging=false;
    }

    bool bridge(std::vector<float>& main,std::vector<float>& other,std::size_t count,bool background=false,
                std::size_t available=std::size_t(-1)) {
        count=std::min(count,available);
        if(!count || !period || !main.empty() || !other.empty()) return false;
        if(!bridging || (!background && blend)) {
            cursor=blend=0;
            loopLength=period;
            if(background && stable>=period+overlap) {
                // Leave a lead-in before the first full cycle. Mix the tail
                // into that lead-in so the wrap continues at its next sample.
                loopLength=((stable-overlap)/period)*period;
                blend=std::min(overlap,loopLength);
            }
            bridging=false;
        }
        const auto back=[&](std::size_t age) -> const auto& {
            return history[end>=age ? end-age : history.size()-(age-end)];
        };
        for(std::size_t i=0;i<count;++i) {
            const auto remaining=loopLength-cursor;
            auto sample=back(remaining);
            if(remaining<=blend) {
                const auto& head=back(remaining+loopLength);
                const float t=float(blend-remaining+1)/blend;
                const float w=t*t*(3-2*t);
                for(int c=0;c<2;++c) sample[c]=std::lerp(sample[c],head[c],w);
            }
            const bool boundary=!bridging || (!cursor && !blend);
            first.join(sample[0],boundary,fade);
            if(stereo) second.join(sample[1],boundary,fade);
            // End a finite fallback at silence. The next fresh block must
            // start from this tapered value, even after a partial block.
            if(available-i<=fade) {
                const float t=float(available-i-1)/fade;
                const float w=t*t*(3-2*t);
                first.last*=w;
                second.last*=w;
            }
            main.push_back(first.last);
            if(stereo) other.push_back(second.last);
            bridging=true;
            if(++cursor==loopLength) cursor=0;
        }
        return true;
    }
};

} // namespace SimulatorSandbox
