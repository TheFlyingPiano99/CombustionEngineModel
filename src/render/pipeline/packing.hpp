#pragma once
#include "shadows.hpp"
#include <span>

namespace SimulatorSandbox::forward_plus {
// Binding 9 has two tightly packed 16-byte streams. The culler only needs
// the first half. The shader indexes the second half by grid.count + ID.
// Keep the integer source address bit-exact (including reserved sentinels).
using Word4=std::array<uint32_t,4>;
struct Shading { Vector3 color; uint32_t source; };
static_assert(sizeof(Word4)==16 && sizeof(Shading)==16 && offsetof(Shading,source)==12);
static_assert(offsetof(View,eye)==16 && offsetof(View,right)==32 && offsetof(View,down)==48 &&
              offsetof(View,forward)==64 && offsetof(View,pixelSize)==80 && offsetof(View,unit)==88 &&
              offsetof(View,workshop)==92);
static_assert(offsetof(BeamUniform,position)==64 && offsetof(BeamUniform,color)==80 &&
              offsetof(VehicleUniform,shadowStrength)==4);
template<class Source>
inline void packSources(std::vector<Word4>& out,std::span<const Source> lights) {
    out.resize(2*lights.size());
    for(size_t i=0;i<lights.size();++i) {
        const auto& light=lights[i];
        out[i]=std::bit_cast<Word4>(light.sphere);
        out[lights.size()+i]=std::bit_cast<Word4>(Shading{light.color,light.source});
    }
}
inline void pack(std::vector<Word4>& out,std::span<const Light> lights) { packSources(out,lights); }
inline void pack(std::vector<Word4>& out,std::span<const render::LocalLight> lights) { packSources(out,lights); }
}
