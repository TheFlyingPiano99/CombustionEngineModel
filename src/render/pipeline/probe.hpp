#pragma once
#include "lighting.hpp"

namespace SimulatorSandbox::forward_plus {
struct Probe {
    uint32_t linear=0,coarse=0,fine=0,candidates=0;
};
inline Probe probe(const Grid& grid,const uint32_t* x,const uint32_t* y,const uint32_t* z) {
    Probe work{grid.count/32+(grid.count%32!=0),grid.blocks};
    for(uint32_t block=0;block<grid.blocks;++block) {
        const auto base=size_t(block)*Grid::words;
        const auto summary=x[base]&y[base]&z[base];
        work.fine+=std::popcount(summary);
        for(unsigned word=0;word<32;++word) if(summary&(1u<<word)) {
            const auto at=base+1+word;
            work.candidates+=std::popcount(x[at]&y[at]&z[at]);
        }
    }
    return work;
}
}
