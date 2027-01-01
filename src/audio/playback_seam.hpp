#pragma once
#include <algorithm>
#include <array>
#include <cstdint>

namespace SimulatorSandbox {

// Correct only known stream boundaries. Ordinary blocks pass unchanged.
class PlaybackSeam {
    std::array<int,2> last{}, offset{};
    unsigned length, left=0;
    bool pending=true;
public:
    explicit PlaybackSeam(unsigned hz) : length(std::max(1u,hz/200)) {}
    void restart() { pending=true; }
    void apply(std::int16_t* stereo,std::size_t frames) {
        if(!frames) return;
        if(pending) {
            for(int c=0;c<2;++c) offset[c]=last[c]-stereo[c];
            left=length;
            pending=false;
        }
        for(std::size_t i=0;i<frames && left;++i,--left) {
            const double x=double(left)/length;
            const double weight=x*x*(3-2*x);
            for(int c=0;c<2;++c) {
                auto& s=stereo[2*i+c];
                s=std::int16_t(std::clamp(int(s)+int(weight*offset[c]),-32768,32767));
            }
        }
        last={stereo[2*frames-2],stereo[2*frames-1]};
    }
};

} // namespace SimulatorSandbox
